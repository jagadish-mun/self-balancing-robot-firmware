#pragma once
// Closed-loop scenarios (CLAUDE.md section 10). Host-only: uses std::vector / std::string.
//
// Every scenario starts the same way, like a real power-on: the robot is held still and upright
// (sim "hand" fixture) through BOOT and gyro calibration, ARM is sent, the state machine enters
// BALANCING (|pitch| < 5 deg), and then the hand lets go at release_s. All metrics use the TRUE
// plant state, not the estimate.
#include <cstdint>
#include <string>
#include <vector>

#include "core/control/balance_controller.hpp"
#include "sim/pendulum_model.hpp"

namespace sim {

enum class Scenario : uint8_t {
  kUprightHold,
  kInitialTilt10Deg,
  kPushDisturbance,
  kVelocityStep,
  kSensorBiasDrift,
  kFallDetect,
};

inline constexpr Scenario kAllScenarios[] = {
    Scenario::kUprightHold,  Scenario::kInitialTilt10Deg, Scenario::kPushDisturbance,
    Scenario::kVelocityStep, Scenario::kSensorBiasDrift,  Scenario::kFallDetect,
};

const char* scenario_name(Scenario s);
bool parse_scenario(const std::string& name, Scenario& out);

struct Row {
  float t_s;
  float pitch_true_deg;
  float pitch_est_deg;
  float pitch_sp_deg;
  float pitch_rate_dps;
  float wheel_pos_m;
  float vel_true_mps;
  float vel_est_mps;
  float duty_left;
  float duty_right;
  int state;
  uint32_t faults;
};

struct Metrics {
  float release_s = 0.0f;
  float settle_time_s = -1.0f;      // after release, |pitch| < 1 deg from here on; -1 = never
  float max_abs_pitch_deg = 0.0f;   // after release
  float pitch_rms_deg = 0.0f;       // after release
  float max_drift_m = 0.0f;         // max |x - x_release|
  float final_velocity_mps = 0.0f;  // mean over the last 1 s (velocity_step: before the stop)
  float mean_pitch_after_step_deg = 0.0f;    // velocity_step: mean pitch, 0.5 s after the step
  float min_velocity_after_stop_mps = 0.0f;  // velocity_step: < 0 means it reversed
  bool faulted = false;
  float fault_time_s = -1.0f;
  uint32_t latched_faults = 0;
  int ticks_45_to_fault = 0;  // fall: FAULT tick - first tick with |pitch| > 45 deg
  bool crossed_45 = false;
  bool duty_zero_at_fault = false;  // both duties exactly 0 on the FAULT tick
  bool ended_balancing = false;
};

struct RunResult {
  Metrics metrics;
  std::vector<Row> rows;
};

// `plant` and `seed` let tests check robustness against wrong placeholder parameters and noise.
RunResult run_scenario(Scenario sc, const core::control::BalanceGains& gains, bool keep_rows = true,
                       const PendulumParams& plant = {}, uint32_t seed = 1);

std::string format_metrics(Scenario sc, const Metrics& m);

}  // namespace sim
