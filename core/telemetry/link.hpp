#pragma once
// Main-loop side of the telemetry link: turns received bytes into ControlLoop commands and
// builds outgoing STATE / TIMING frames. Runs in the main context (never in the control ISR).
// This is a TRUST BOUNDARY: every command is length-checked and value-checked before use.
//
// ACK means "valid and handed to the control loop". NACK kRejected is a pre-check against the
// last published state (e.g. ARM while not IDLE); the state machine stays authoritative and the
// outcome is always visible in the next STATE frames.
#include <cmath>
#include <cstdint>

#include "config/robot_config.hpp"
#include "core/math/scalar.hpp"
#include "core/safety/fault_monitor.hpp"
#include "core/safety/state_machine.hpp"
#include "core/telemetry/protocol.hpp"

namespace core::telemetry {

template <class Loop>
class TelemetryLink {
 public:
  explicit TelemetryLink(Loop& loop) : loop_(loop) {}

  // Feed one received byte. Returns the length of a reply frame written to `reply`, or 0.
  size_t on_rx_byte(uint8_t b, FrameBuffer& reply) {
    Frame f{};
    if (!parser_.feed(b, f)) return 0;
    return handle(f, reply);
  }

  // STATE frame from the latest published status (0 if the seqlock read kept colliding).
  size_t make_state(uint32_t t_ms, FrameBuffer& out) const {
    typename Loop::Status st{};
    if (!loop_.status(st)) return 0;
    const StateMsg m{t_ms,
                     static_cast<uint8_t>(st.state),
                     st.active_faults,
                     st.latched_faults,
                     st.pitch_rad,
                     st.pitch_rate_rad_s,
                     st.pitch_sp_rad,
                     st.velocity_mps,
                     st.velocity_sp_mps,
                     st.wheel_left_rad_s,
                     st.wheel_right_rad_s,
                     st.duty_left,
                     st.duty_right,
                     st.battery_v};
    return encode_state(m, out);
  }

  size_t make_timing(FrameBuffer& out) const {
    return encode_timing(config::kCpu_hz, loop_.timing_stats(), out);
  }

  [[nodiscard]] const FrameParser& parser() const { return parser_; }

 private:
  static bool finite_and_bounded(float v, float limit) {
    return std::isfinite(v) && std::fabs(v) <= limit;
  }

  bool state_is(safety::State want, uint32_t* active_faults = nullptr) const {
    typename Loop::Status st{};
    if (!loop_.status(st)) return false;
    if (active_faults != nullptr) *active_faults = st.active_faults;
    return st.state == want;
  }

  size_t handle_set_gains(const Frame& f, FrameBuffer& reply) {
    control::BalanceGains g{};
    if (!decode_gains(f, g)) return encode_nack(f.id, NackReason::kBadLength, reply);
    for (const float v : {g.angle.kp, g.angle.ki, g.angle.kd, g.velocity.kp, g.velocity.ki,
                          g.velocity.kd, g.yaw.kp, g.yaw.ki, g.yaw.kd, g.velocity_ff}) {
      if (!finite_and_bounded(v, config::kMaxGainMagnitude)) {
        return encode_nack(f.id, NackReason::kBadValue, reply);
      }
    }
    loop_.set_gains(g);
    return encode_ack(f.id, reply);
  }

  size_t handle_drive(const Frame& f, FrameBuffer& reply) {
    DriveMsg d{};
    if (!decode_drive(f, d)) return encode_nack(f.id, NackReason::kBadLength, reply);
    if (!std::isfinite(d.velocity_mps) || !std::isfinite(d.yaw_rate_rad_s)) {
      return encode_nack(f.id, NackReason::kBadValue, reply);
    }
    const float v_lim = config::kMaxDriveVelocity_mps;
    const float w_lim = config::kMaxDriveYawRate_rad_s;
    loop_.set_drive({std::fmin(std::fmax(d.velocity_mps, -v_lim), v_lim),
                     std::fmin(std::fmax(d.yaw_rate_rad_s, -w_lim), w_lim)});
    return encode_ack(f.id, reply);
  }

  size_t handle(const Frame& f, FrameBuffer& reply) {
    const auto nack = [&](NackReason why) { return encode_nack(f.id, why, reply); };
    const auto ack = [&] { return encode_ack(f.id, reply); };
    const bool empty = f.len == 0;

    switch (f.id) {
      case MsgId::kSetGains:
        return handle_set_gains(f, reply);
      case MsgId::kGetGains:
        if (!empty) return nack(NackReason::kBadLength);
        return encode_gains(MsgId::kGains, loop_.gains(), reply);
      case MsgId::kArm: {
        if (!empty) return nack(NackReason::kBadLength);
        uint32_t faults = 0;
        if (!state_is(safety::State::kIdle, &faults) || (faults & ~safety::kFaultFall) != 0u) {
          return nack(NackReason::kRejected);
        }
        loop_.request_arm();
        return ack();
      }
      case MsgId::kDisarm:
        if (!empty) return nack(NackReason::kBadLength);
        loop_.request_disarm();  // always allowed: it only ever turns motors off
        return ack();
      case MsgId::kClearFault:
        if (!empty) return nack(NackReason::kBadLength);
        if (!state_is(safety::State::kFault)) return nack(NackReason::kRejected);
        loop_.request_clear_fault();
        return ack();
      case MsgId::kCalibrateLevel:
        if (!empty) return nack(NackReason::kBadLength);
        if (!state_is(safety::State::kIdle)) return nack(NackReason::kRejected);
        loop_.request_calibrate_level();
        return ack();
      case MsgId::kDrive:
        return handle_drive(f, reply);
      default:  // unknown id, or a device->host message sent to the device
        return nack(NackReason::kUnknown);
    }
  }

  Loop& loop_;
  FrameParser parser_{};
};

}  // namespace core::telemetry
