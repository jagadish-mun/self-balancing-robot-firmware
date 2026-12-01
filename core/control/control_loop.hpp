#pragma once
// The 500 Hz control ISR body (CLAUDE.md section 6). Identical code runs on target (called from
// the TIM2 ISR) and in the host sim (called from the scenario runner). Hal: see hal/hal.hpp.
//
// Per tick: deadline begin -> swap gains/drive -> IMU read + remap -> gyro calibration ->
// estimate -> faults -> state machine -> [balance controller + mixer | motors off] ->
// publish status -> deadline end -> watchdog kick (only if the tick did not fault).
#include <atomic>
#include <cmath>
#include <cstdint>
#include <type_traits>

#include "config/default_gains.hpp"
#include "config/robot_config.hpp"
#include "core/control/balance_controller.hpp"
#include "core/control/motor_mixer.hpp"
#include "core/estimation/complementary_filter.hpp"
#include "core/estimation/imu_calibration.hpp"
#include "core/estimation/kalman_pitch.hpp"
#include "core/math/scalar.hpp"
#include "core/safety/fault_monitor.hpp"
#include "core/safety/state_machine.hpp"
#include "core/sync/handoff.hpp"
#include "core/timing/deadline_monitor.hpp"
#include "hal/hal.hpp"

namespace core::control {

struct DriveCmd {
  float velocity_mps = 0.0f;
  float yaw_rate_rad_s = 0.0f;
};

struct LoopStatus {
  safety::State state;
  uint32_t active_faults;
  uint32_t latched_faults;
  float pitch_rad;
  float pitch_rate_rad_s;
  float pitch_sp_rad;
  float velocity_mps;      // filtered ground speed
  float velocity_sp_mps;   // drive setpoint in use (0 after comms loss)
  float wheel_left_rad_s;  // wheel relative to body, wiring sign applied
  float wheel_right_rad_s;
  float duty_left;  // as applied, before wiring sign; 0 when motors are disabled
  float duty_right;
  float battery_v;
  float level_offset_rad;    // current balance-point offset (persist when level_cal_count changes)
  uint32_t level_cal_count;  // increments each time CALIBRATE_LEVEL completes
  timing::DeadlineVerdict deadline;
  bool command_rejected;
};

template <class Hal>
class ControlLoop {
 public:
  using Status = LoopStatus;
  using Estimator = std::conditional_t<config::kEstimator == config::Estimator::kKalman,
                                       estimation::KalmanPitch, estimation::ComplementaryFilter>;

  // level_offset_rad: balance-point offset loaded from flash at boot (0 if never calibrated).
  explicit ControlLoop(Hal& hal, const BalanceGains& gains = config::kDefaultGains,
                       float level_offset_rad = 0.0f)
      : hal_(hal),
        controller_(gains),
        gains_buf_(gains),
        drive_buf_(DriveCmd{}),
        gains_mirror_(gains),
        level_offset_rad_(level_offset_rad) {
    prev_count_left_ = hal_.encoder_left.count();
    prev_count_right_ = hal_.encoder_right.count();
  }

  // ---- ISR context ---------------------------------------------------------------------------
  void tick();

  // ---- Main context (ISR-safe hand-offs) -----------------------------------------------------
  void request_arm() { arm_req_.store(true, std::memory_order_release); }
  void request_disarm() { disarm_req_.store(true, std::memory_order_release); }
  void request_clear_fault() { clear_req_.store(true, std::memory_order_release); }
  void set_drive(const DriveCmd& cmd) { drive_buf_.write(cmd); }
  void set_gains(const BalanceGains& gains) {
    gains_mirror_ = gains;
    gains_buf_.write(gains);
  }
  // Only meaningful in IDLE with the robot held at its balance point; cancelled on leaving IDLE.
  void request_calibrate_level() { level_req_.store(true, std::memory_order_release); }
  // Last gains handed to set_gains() (main-context mirror; the ISR swaps them in next tick).
  [[nodiscard]] const BalanceGains& gains() const { return gains_mirror_; }
  bool status(LoopStatus& out) const { return status_.read(out); }

  // Test/telemetry access to the deadline stats (stats() computes on the caller's side).
  [[nodiscard]] timing::TimingStats timing_stats() const { return deadline_.stats(); }

 private:
  static constexpr float kDt_s = config::kControlDt_s;
  static constexpr float kCountsToRad = math::kTwoPi / config::kEncoderCountsPerWheelRev;
  static constexpr float kOuterDt_s = kDt_s * static_cast<float>(config::kOuterLoopDivider);

  Hal& hal_;
  Estimator estimator_;
  estimation::GyroCalibration gyro_cal_;
  safety::FaultMonitor faults_;
  safety::StateMachine state_machine_;
  timing::DeadlineMonitor deadline_;
  safety::CommsWatchdog comms_;
  BalanceController controller_;
  sync::DoubleBuffer<BalanceGains> gains_buf_;
  sync::DoubleBuffer<DriveCmd> drive_buf_;
  sync::Seqlock<LoopStatus> status_;
  std::atomic<bool> arm_req_{false};
  std::atomic<bool> disarm_req_{false};
  std::atomic<bool> clear_req_{false};
  std::atomic<bool> level_req_{false};
  BalanceGains gains_mirror_;  // main context only

  DriveCmd drive_{};
  estimation::PitchEstimate estimate_{0.0f, 0.0f};
  float level_offset_rad_;
  estimation::LevelCalibration level_cal_;
  bool level_cal_active_ = false;
  uint32_t level_cal_count_ = 0;
  float velocity_mps_ = 0.0f;
  float wheel_left_rad_s_ = 0.0f;
  float wheel_right_rad_s_ = 0.0f;
  int32_t prev_count_left_ = 0;
  int32_t prev_count_right_ = 0;
  uint32_t tick_count_ = 0;
  timing::DeadlineVerdict last_verdict_ = timing::DeadlineVerdict::kOk;
};

template <class Hal>
void ControlLoop<Hal>::tick() {
  deadline_.begin(hal_.clock.cycles());

  // 1. Hand-offs from the main context, swapped once at the start of the tick.
  BalanceGains gains{};
  if (gains_buf_.consume(gains)) controller_.set_gains(gains);
  DriveCmd drive{};
  if (drive_buf_.consume(drive)) {
    drive_ = drive;
    comms_.feed(hal_.clock.micros());
  }
  if (comms_.stale(hal_.clock.micros())) drive_ = DriveCmd{};  // decelerate to zero, no fault

  // 2. IMU: remap to the body frame, calibrate, estimate.
  hal::ImuSample sample{};
  const bool imu_ok = hal_.imu.read(sample) && sample.valid;
  const math::Vec3 accel = math::mul(config::kImuToBody, sample.accel_mps2);
  const math::Vec3 gyro_raw = math::mul(config::kImuToBody, sample.gyro_rad_s);
  if (imu_ok && state_machine_.state() == safety::State::kCalibrating && !gyro_cal_.done() &&
      gyro_cal_.add(gyro_raw) == estimation::CalStatus::kDone) {
    estimator_.reset();  // re-seed from the accel now that the gyro bias is known
  }
  const math::Vec3& bias = gyro_cal_.bias_rad_s();  // zero until calibrated
  const math::Vec3 gyro{gyro_raw[0] - bias[0], gyro_raw[1] - bias[1], gyro_raw[2] - bias[2]};
  if (imu_ok) estimate_ = estimator_.update(accel, gyro, kDt_s);  // else hold the last estimate
  const float pitch_rad = estimate_.angle_rad - level_offset_rad_;

  // 3. Safety.
  const float battery_v = hal_.battery.voltage_v();
  const uint32_t active =
      faults_.update({imu_ok, accel, gyro, pitch_rad, battery_v, last_verdict_});
  const safety::Commands cmd{arm_req_.exchange(false, std::memory_order_acq_rel),
                             disarm_req_.exchange(false, std::memory_order_acq_rel),
                             clear_req_.exchange(false, std::memory_order_acq_rel)};
  safety::StateInputs sin{};
  sin.init_ok = true;  // the platform constructs the loop only after hardware init succeeded
  sin.calibration_done = gyro_cal_.done();
  sin.pitch_rad = pitch_rad;
  sin.active_faults = active;
  sin.cmd = cmd;
  const safety::StepResult sm = state_machine_.step(sin);
  if (sm.changed) controller_.reset();  // fresh integrators on entering any state

  // Level calibration: robot held still at its balance point in IDLE; offset = mean accel pitch.
  if (level_req_.exchange(false, std::memory_order_acq_rel) && sm.state == safety::State::kIdle) {
    level_cal_.restart();
    level_cal_active_ = true;
  }
  if (level_cal_active_) {
    if (sm.state != safety::State::kIdle) {
      level_cal_active_ = false;  // cancelled
    } else if (imu_ok && level_cal_.add(accel) == estimation::CalStatus::kDone) {
      level_offset_rad_ = level_cal_.offset_rad();
      ++level_cal_count_;
      level_cal_active_ = false;
    }
  }

  // 4. Encoders -> ground speed at the outer-loop rate.
  const bool outer_tick = (++tick_count_ % config::kOuterLoopDivider) == 0u;
  if (outer_tick) {
    const int32_t cl = hal_.encoder_left.count();
    const int32_t cr = hal_.encoder_right.count();
    // Unsigned subtraction then cast: correct across counter wrap.
    const auto dl =
        static_cast<int32_t>(static_cast<uint32_t>(cl) - static_cast<uint32_t>(prev_count_left_)) *
        config::kEncoderDirLeft;
    const auto dr =
        static_cast<int32_t>(static_cast<uint32_t>(cr) - static_cast<uint32_t>(prev_count_right_)) *
        config::kEncoderDirRight;
    prev_count_left_ = cl;
    prev_count_right_ = cr;
    // Encoders measure the wheel relative to the body; ground speed adds the body rotation.
    wheel_left_rad_s_ = static_cast<float>(dl) * kCountsToRad / kOuterDt_s;
    wheel_right_rad_s_ = static_cast<float>(dr) * kCountsToRad / kOuterDt_s;
    const float wheel_rel_rad_s = 0.5f * (wheel_left_rad_s_ + wheel_right_rad_s_);
    velocity_mps_ = config::kWheelRadius_m * (wheel_rel_rad_s + estimate_.rate_rad_s);
  }

  // 5. Actuation. Motors run ONLY in BALANCING; every other state disables them this tick.
  MotorDuty duty{0.0f, 0.0f};
  BalanceOutput out{0.0f, 0.0f, 0.0f, velocity_mps_};
  if (state_machine_.motors_enabled()) {
    out = controller_.step({pitch_rad, estimate_.rate_rad_s, velocity_mps_, gyro[2],
                            drive_.velocity_mps, drive_.yaw_rate_rad_s},
                           outer_tick, kDt_s);
    duty = mix(out.balance_duty, out.steer_duty, battery_v);
    hal_.motor_left.set_duty(config::kMotorDirLeft * duty.left);
    hal_.motor_right.set_duty(config::kMotorDirRight * duty.right);
  } else {
    hal_.motor_left.disable();
    hal_.motor_right.disable();
  }

  // 6. Publish, close the deadline, kick the watchdog only after a good cycle.
  LoopStatus st{};
  st.state = sm.state;
  st.active_faults = active;
  st.latched_faults = state_machine_.latched_faults();
  st.pitch_rad = pitch_rad;
  st.pitch_rate_rad_s = estimate_.rate_rad_s;
  st.pitch_sp_rad = out.pitch_sp_rad;
  st.velocity_mps = out.velocity_filtered_mps;
  st.velocity_sp_mps = drive_.velocity_mps;
  st.wheel_left_rad_s = wheel_left_rad_s_;
  st.wheel_right_rad_s = wheel_right_rad_s_;
  st.duty_left = duty.left;
  st.duty_right = duty.right;
  st.battery_v = battery_v;
  st.level_offset_rad = level_offset_rad_;
  st.level_cal_count = level_cal_count_;
  st.deadline = last_verdict_;
  st.command_rejected = sm.command_rejected;
  status_.write(st);
  const timing::DeadlineVerdict verdict =
      deadline_.end(hal_.clock.cycles(), sm.state == safety::State::kBalancing);
  if (verdict != timing::DeadlineVerdict::kFault) hal_.watchdog.kick();
  last_verdict_ = verdict;  // a deadline fault trips the state machine on the next tick
}

}  // namespace core::control
