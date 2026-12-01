#pragma once
// Physical constants, rates and limits. All constexpr; units in every name.
#include <array>
#include <cstdint>

namespace config {

// ---- Axis convention (the ONE definition; CLAUDE.md section 5) ---------------------------------
// Body frame, right-handed: x = forward, y = left (along the wheel axle), z = up.
// Pitch = rotation about +y. Positive pitch = top of the robot leaning FORWARD (+x).
// So gyro_rad_s[1] > 0 while falling forward, and at rest accel = g * (-sin(pitch), 0, cos(pitch)).
//
// IMU mounting: body_vector = kImuToBody * sensor_vector. Must be a signed permutation (0/+1/-1).
// Example: chip rotated 180 deg about z -> {{-1,0,0},{0,-1,0},{0,0,1}}.
inline constexpr std::array<std::array<float, 3>, 3> kImuToBody{{
    {1.0f, 0.0f, 0.0f},
    {0.0f, 1.0f, 0.0f},
    {0.0f, 0.0f, 1.0f},
}};

inline constexpr float kGravity_mps2 = 9.80665f;

// ---- Rates -----------------------------------------------------------------------------------
inline constexpr float kControlRate_hz = 500.0f;
inline constexpr float kControlDt_s = 1.0f / kControlRate_hz;

// ---- Timing / deadlines (CLAUDE.md section 6) ------------------------------------------------
inline constexpr uint32_t kCpu_hz = 100'000'000;  // STM32F411 @ 100 MHz; DWT->CYCCNT rate
inline constexpr uint32_t kControlPeriod_cycles = kCpu_hz / 500u;
inline constexpr uint32_t kControlBudget_us = 400;
inline constexpr uint32_t kControlBudget_cycles = kControlBudget_us * (kCpu_hz / 1'000'000u);
inline constexpr uint32_t kOverrunFaultCount = 3;  // consecutive overruns -> FAULT
// A missed period is an inter-arrival gap > 1.5 x period (fixed in DeadlineMonitor).

// ---- Safety (CLAUDE.md section 8) -------------------------------------------------------------
inline constexpr float kArmMaxPitch_rad = 0.0872665f;     // 5 deg: ARMED -> BALANCING below this
inline constexpr float kFallPitch_rad = 0.785398f;        // 45 deg: fall detected above this
inline constexpr uint32_t kImuInvalidMaxConsecutive = 3;  // FAULT on the 4th invalid sample
// IMU full-scale ranges (PLACEHOLDER until the MPU-6050 driver config, step 8). Readings at
// >= 99% of full scale are treated as implausible (saturated or garbage).
inline constexpr float kImuAccelFullScale_mps2 = 4.0f * 9.80665f;  // +-4 g
inline constexpr float kImuGyroFullScale_rad_s = 17.4533f;         // +-1000 deg/s
// Battery (PLACEHOLDER: 3S Li-ion, 3.5 V/cell). Debounced so load sag does not trip it.
inline constexpr float kBatteryCutoff_v = 10.5f;
inline constexpr uint32_t kBatteryDebounce_ticks = 250;  // 0.5 s at 500 Hz
// Remote control: no DRIVE command for this long -> decelerate to zero velocity (not a fault).
inline constexpr uint32_t kCommsTimeout_us = 500'000;

// ---- Telemetry / commands (CLAUDE.md section 9) ------------------------------------------------
inline constexpr uint32_t kTelemetryBaud = 921'600;
inline constexpr float kStateTelemetryRate_hz = 100.0f;
inline constexpr float kTimingTelemetryRate_hz = 1.0f;
// Trust-boundary limits for host commands. DRIVE is clamped to these; SET_GAINS outside
// +-kMaxGainMagnitude (or NaN/inf) is NACKed.
inline constexpr float kMaxDriveVelocity_mps = 0.6f;  // PLACEHOLDER: motors top out near 1 m/s
inline constexpr float kMaxDriveYawRate_rad_s = 3.0f;
inline constexpr float kMaxGainMagnitude = 1000.0f;

// ---- Estimation (CLAUDE.md 7.1)----------------------------------------------------------------
enum class Estimator : uint8_t { kComplementary, kKalman };
inline constexpr Estimator kEstimator = Estimator::kComplementary;

inline constexpr float kCfTau_s = 1.0f;       // complementary filter time constant
inline constexpr float kAccelGate_g = 0.15f;  // skip accel correction when ||a|-g| > this (in g)

// 2-state Kalman [angle, gyro_bias]. Q in rad^2/s and (rad/s)^2/s, R in rad^2.
inline constexpr float kKfQAngle = 0.001f;
inline constexpr float kKfQBias = 0.003f;
inline constexpr float kKfRMeasure = 0.03f;

// ---- Calibration -----------------------------------------------------------------------------
inline constexpr uint32_t kCalSamples = 500;          // samples averaged at boot (1 s at 500 Hz)
inline constexpr float kCalMaxGyroStd_rad_s = 0.01f;  // per axis; above this the robot moved
inline constexpr float kCalMaxPitchStd_rad = 0.02f;   // level cal (~1.1 deg, ~4x MPU-6050 noise)

// ---- Physical parameters: ALL PLACEHOLDERS (CLAUDE.md section 14) -- measure your robot --------
inline constexpr float kBodyMass_kg = 1.0f;
inline constexpr float kWheelMass_kg = 0.1f;  // both wheels together
inline constexpr float kWheelRadius_m = 0.035f;
inline constexpr float kComHeight_m = 0.08f;         // body centre of mass above the axle
inline constexpr float kBodyInertia_kgm2 = 0.0021f;  // body about its CoM, pitch axis
inline constexpr float kImuHeight_m = 0.10f;         // IMU above the axle (sim accel model)

// Motors: PLACEHOLDER generic 12 V, 1:34 geared DC motor (~280 rpm no-load, ~2 A stall).
inline constexpr float kMotorKt_nm_per_a = 0.012f;
inline constexpr float kMotorKe_v_s_per_rad = 0.012f;
inline constexpr float kMotorResistance_ohm = 6.0f;
inline constexpr float kGearRatio = 34.0f;
inline constexpr float kGearEfficiency = 0.7f;
inline constexpr float kEncoderCountsPerWheelRev = 1496.0f;  // 11 PPR x4 quadrature x34
inline constexpr uint32_t kPwmFrequency_hz = 20'000;
inline constexpr uint32_t kPwmSteps = kCpu_hz / kPwmFrequency_hz;  // 5000 -> duty resolution

// Wiring signs (+1 / -1). Set at bring-up so that +duty and +count both mean "wheel forward".
inline constexpr float kMotorDirLeft = 1.0f;
inline constexpr float kMotorDirRight = 1.0f;
inline constexpr int32_t kEncoderDirLeft = 1;
inline constexpr int32_t kEncoderDirRight = 1;

// ---- Motor mixer (CLAUDE.md 7.3) --------------------------------------------------------------
inline constexpr float kMotorDeadband_duty = 0.05f;  // PLACEHOLDER: min duty that moves a wheel
inline constexpr float kBatteryNominal_v = 12.0f;    // duty scaled by nominal / measured
// Duty that cancels motor back-EMF at 1 m/s ground speed: G * Ke / (r * V_nominal) ~ 0.97.
inline constexpr float kBackEmfDutyPerMps =
    kGearRatio * kMotorKe_v_s_per_rad / (kWheelRadius_m * kBatteryNominal_v);

// ---- Controller structure / limits (gains live in default_gains.hpp) --------------------------
inline constexpr uint32_t kOuterLoopDivider = 5;           // velocity + yaw loops at 100 Hz
inline constexpr float kMaxPitchSetpoint_rad = 0.139626f;  // 8 deg
inline constexpr float kAngleILimit_duty = 0.3f;
inline constexpr float kMaxSteerDuty = 0.3f;
inline constexpr float kVelocityFilterCutoff_hz = 5.0f;  // encoder velocity low-pass
// Velocity setpoint slew limit (PLACEHOLDER). Also sets how gently the robot brakes on comms loss,
// and keeps the velocity integrator (position memory) from winding up on setpoint steps.
inline constexpr float kMaxAccel_mps2 = 0.5f;

}  // namespace config
