#include "sim/scenario.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "core/control/control_loop.hpp"
#include "core/math/scalar.hpp"
#include "platform/host_sim/sim_hal.hpp"

namespace sim {

namespace {
using core::math::deg_to_rad;
using core::math::kPi;
using core::math::rad_to_deg;

constexpr float kDt = config::kControlDt_s;
constexpr float kArm_s = 1.02f;         // gyro calibration finishes at ~1.002 s
constexpr float kRelease_s = 1.1f;      // hand lets go (upright scenarios)
constexpr float kTiltStart_s = 1.1f;    // initial_tilt: hand tilts the robot...
constexpr float kTiltEnd_s = 1.35f;     // ...to 10 deg over 0.25 s...
constexpr float kTiltRelease_s = 1.4f;  // ...and lets go
constexpr float kPushStart_s = 2.0f;    // spec: impulse at t = 2 s
constexpr float kPushDuration_s = 0.1f;
constexpr float kPushForce_n = 10.0f;  // 1.0 N*s: hard but recoverable
constexpr float kFallForce_n = 20.0f;  // 2.0 N*s: too large, must fall and FAULT
constexpr float kStepAt_s = 2.5f;
constexpr float kStopAt_s = 5.5f;  // velocity_step: back to 0, then watch for reversing
constexpr float kStepVelocity_mps = 0.3f;
constexpr float kDriveInterval_s = 0.02f;   // remote sends DRIVE at 50 Hz
constexpr float kBiasRamp_rad_s2 = 0.001f;  // 0.057 dps per second of uncalibrated drift

struct Plan {
  float duration_s;
  float release_s;
  bool tilt;
  float push_n;
  bool drive;
  float bias_ramp;
};

Plan plan_for(Scenario sc) {
  switch (sc) {
    case Scenario::kUprightHold:
      return {kRelease_s + 30.0f, kRelease_s, false, 0.0f, false, 0.0f};
    case Scenario::kInitialTilt10Deg:
      return {6.0f, kTiltRelease_s, true, 0.0f, false, 0.0f};
    case Scenario::kPushDisturbance:
      return {6.0f, kRelease_s, false, kPushForce_n, false, 0.0f};
    case Scenario::kVelocityStep:
      return {9.0f, kRelease_s, false, 0.0f, true, 0.0f};
    case Scenario::kSensorBiasDrift:
      return {kRelease_s + 30.0f, kRelease_s, false, 0.0f, false, kBiasRamp_rad_s2};
    case Scenario::kFallDetect:
      return {4.0f, kRelease_s, false, kFallForce_n, false, 0.0f};
  }
  return {1.0f, kRelease_s, false, 0.0f, false, 0.0f};
}

// Smooth 0 -> target pose profile for the hand (cosine), with its rate and acceleration.
void tilt_profile(float t, float& th, float& w, float& a) {
  const float target = deg_to_rad(10.0f);
  const float T = kTiltEnd_s - kTiltStart_s;
  const float u = std::clamp((t - kTiltStart_s) / T, 0.0f, 1.0f);
  const bool moving = u > 0.0f && u < 1.0f;
  th = 0.5f * target * (1.0f - std::cos(kPi * u));
  w = moving ? 0.5f * target * (kPi / T) * std::sin(kPi * u) : 0.0f;
  a = moving ? 0.5f * target * (kPi / T) * (kPi / T) * std::cos(kPi * u) : 0.0f;
}
}  // namespace

const char* scenario_name(Scenario s) {
  switch (s) {
    case Scenario::kUprightHold:
      return "upright_hold";
    case Scenario::kInitialTilt10Deg:
      return "initial_tilt_10deg";
    case Scenario::kPushDisturbance:
      return "push_disturbance";
    case Scenario::kVelocityStep:
      return "velocity_step";
    case Scenario::kSensorBiasDrift:
      return "sensor_bias_drift";
    case Scenario::kFallDetect:
      return "fall_detect";
  }
  return "?";
}

bool parse_scenario(const std::string& name, Scenario& out) {
  for (const Scenario s : kAllScenarios) {
    if (name == scenario_name(s)) {
      out = s;
      return true;
    }
  }
  return false;
}

// A linear scenario script plus metric bookkeeping; splitting it would scatter one timeline.
// NOLINTNEXTLINE(readability-function-cognitive-complexity)
RunResult run_scenario(Scenario sc, const core::control::BalanceGains& gains, bool keep_rows,
                       const PendulumParams& plant, uint32_t seed) {
  const Plan plan = plan_for(sc);
  SimOptions opt;
  opt.seed = seed;
  opt.gyro_bias_ramp_rad_s2 = plan.bias_ramp;
  SimHal hal(opt, plant);
  core::control::ControlLoop<SimHal> loop(hal, gains);

  RunResult res;
  Metrics& m = res.metrics;
  m.release_s = plan.release_s;
  const int steps = static_cast<int>(std::lround(plan.duration_s / kDt));
  if (keep_rows) res.rows.reserve(static_cast<size_t>(steps));

  float x_release = 0.0f;
  float sq_sum = 0.0f;
  int sq_n = 0;
  float last_unsettled_s = -1.0f;
  float vel_sum = 0.0f;
  int vel_n = 0;
  float step_pitch_sum = 0.0f;
  int step_pitch_n = 0;
  int first_45_tick = -1;
  int fault_tick = -1;
  float next_drive_s = 0.0f;

  for (int k = 0; k < steps; ++k) {
    const float t = static_cast<float>(k) * kDt;

    // --- scenario actions ---
    if (t < plan.release_s) {
      float th = 0.0f;
      float w = 0.0f;
      float a = 0.0f;
      if (plan.tilt) tilt_profile(t, th, w, a);
      hal.hold(th, w, a);
    } else if (hal.held()) {
      hal.release();
      x_release = hal.model().state().wheel_pos_m;
    }
    if (std::fabs(t - kArm_s) < 0.5f * kDt) loop.request_arm();
    const bool pushing =
        plan.push_n > 0.0f && t >= kPushStart_s && t < kPushStart_s + kPushDuration_s;
    // Push scaled with body mass: every plant variant gets the same velocity kick (J / m).
    hal.set_push_force(pushing ? plan.push_n * plant.body_mass_kg / config::kBodyMass_kg : 0.0f);
    if (plan.drive && t >= next_drive_s) {
      const bool cruising = t >= kStepAt_s && t < kStopAt_s;
      loop.set_drive({cruising ? kStepVelocity_mps : 0.0f, 0.0f});
      next_drive_s += kDriveInterval_s;
    }

    // --- one control tick against the true state at this instant ---
    const PendulumState truth = hal.model().state();
    loop.tick();
    core::control::LoopStatus st{};
    loop.status(st);  // single-threaded: always succeeds

    const float pitch_deg = rad_to_deg(truth.pitch_rad);
    // Ground speed of the axle (what the controller estimates from encoders + gyro).
    const float vel_true = truth.wheel_vel_mps;
    if (keep_rows) {
      res.rows.push_back({t, pitch_deg, rad_to_deg(st.pitch_rad), rad_to_deg(st.pitch_sp_rad),
                          rad_to_deg(st.pitch_rate_rad_s), truth.wheel_pos_m, vel_true,
                          st.velocity_mps, st.duty_left, st.duty_right, static_cast<int>(st.state),
                          st.latched_faults | st.active_faults});
    }

    // --- metrics ---
    const bool is_fault = st.state == core::safety::State::kFault;
    if (is_fault && fault_tick < 0) {
      fault_tick = k;
      m.faulted = true;
      m.fault_time_s = t;
      m.latched_faults = st.latched_faults;
      m.duty_zero_at_fault = st.duty_left == 0.0f && st.duty_right == 0.0f &&
                             !hal.motor_left.enabled && !hal.motor_right.enabled;
    }
    if (std::fabs(truth.pitch_rad) > config::kFallPitch_rad && first_45_tick < 0) {
      first_45_tick = k;
      m.crossed_45 = true;
    }
    if (t >= plan.release_s && !hal.held()) {
      const float a = std::fabs(pitch_deg);
      m.max_abs_pitch_deg = std::max(m.max_abs_pitch_deg, a);
      sq_sum += pitch_deg * pitch_deg;
      ++sq_n;
      if (a >= 1.0f) last_unsettled_s = t;
      m.max_drift_m = std::max(m.max_drift_m, std::fabs(truth.wheel_pos_m - x_release));
    }
    // Cruise speed: last second before the stop (velocity_step) or of the run (others).
    const float vel_window_end = plan.drive ? kStopAt_s : plan.duration_s;
    if (t >= vel_window_end - 1.0f && t < vel_window_end) {
      vel_sum += vel_true;
      ++vel_n;
    }
    if (plan.drive && t >= kStopAt_s)
      m.min_velocity_after_stop_mps = std::min(m.min_velocity_after_stop_mps, vel_true);
    if (plan.drive && t >= kStepAt_s && t < kStepAt_s + 0.5f) {
      step_pitch_sum += pitch_deg;
      ++step_pitch_n;
    }

    hal.advance(kDt);
  }

  core::control::LoopStatus end{};
  loop.status(end);
  m.ended_balancing = end.state == core::safety::State::kBalancing;
  m.pitch_rms_deg = sq_n > 0 ? std::sqrt(sq_sum / static_cast<float>(sq_n)) : 0.0f;
  if (last_unsettled_s < 0.0f) {
    m.settle_time_s = 0.0f;  // never above 1 deg after release
  } else if (last_unsettled_s >= plan.duration_s - 2.0f * kDt) {
    m.settle_time_s = -1.0f;  // still above 1 deg at the end
  } else {
    m.settle_time_s = last_unsettled_s + kDt - plan.release_s;
  }
  m.final_velocity_mps = vel_n > 0 ? vel_sum / static_cast<float>(vel_n) : 0.0f;
  m.mean_pitch_after_step_deg =
      step_pitch_n > 0 ? step_pitch_sum / static_cast<float>(step_pitch_n) : 0.0f;
  m.ticks_45_to_fault = (first_45_tick >= 0 && fault_tick >= 0) ? fault_tick - first_45_tick : 0;
  return res;
}

std::string format_metrics(Scenario sc, const Metrics& m) {
  char buf[512];
  std::snprintf(buf, sizeof buf,
                "%-19s settle=%.3fs max|pitch|=%.2fdeg rms=%.3fdeg drift=%.3fm v_end=%.3fm/s "
                "step_pitch=%.2fdeg v_min_after_stop=%.3fm/s faulted=%d fault_t=%.3fs latched=0x%x "
                "45->fault=%d ticks "
                "duty0=%d balancing_at_end=%d",
                scenario_name(sc), static_cast<double>(m.settle_time_s),
                static_cast<double>(m.max_abs_pitch_deg), static_cast<double>(m.pitch_rms_deg),
                static_cast<double>(m.max_drift_m), static_cast<double>(m.final_velocity_mps),
                static_cast<double>(m.mean_pitch_after_step_deg),
                static_cast<double>(m.min_velocity_after_stop_mps), m.faulted ? 1 : 0,
                static_cast<double>(m.fault_time_s), m.latched_faults, m.ticks_45_to_fault,
                m.duty_zero_at_fault ? 1 : 0, m.ended_balancing ? 1 : 0);
  return buf;
}

}  // namespace sim
