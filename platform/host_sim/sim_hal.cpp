#include "platform/host_sim/sim_hal.hpp"

#include <cmath>

namespace sim {

namespace {
constexpr float kPhysicsDt_s = 1e-4f;  // 10 kHz RK4

float quantize(float x, float lsb, float full_scale) {
  return std::clamp(std::round(x / lsb) * lsb, -full_scale, full_scale);
}

// Sensor frame = inverse(kImuToBody) * body. kImuToBody is a signed permutation, so the inverse
// is its transpose.
core::math::Vec3 body_to_sensor(const core::math::Vec3& v) {
  const auto& m = config::kImuToBody;
  return {m[0][0] * v[0] + m[1][0] * v[1] + m[2][0] * v[2],
          m[0][1] * v[0] + m[1][1] * v[1] + m[2][1] * v[2],
          m[0][2] * v[0] + m[1][2] * v[1] + m[2][2] * v[2]};
}
}  // namespace

SimHal::SimHal(const SimOptions& opt, const PendulumParams& params)
    : opt_(opt), model_(params), rng_(opt.seed), bias_(opt.gyro_bias_rad_s) {
  // Fill both the latency buffer and the visible sample so tick 0 has valid data.
  refresh_sensors(0.0f, model_.accel(model_.state(), {}));
  refresh_sensors(0.0f, model_.accel(model_.state(), {}));
  battery.reading_v = opt_.supply_v;
}

float SimHal::noise(float sigma) { return opt_.sensor_noise ? sigma * unit_(rng_) : 0.0f; }

float SimHal::motor_voltage(const Motor& m) const {
  if (!m.enabled) return 0.0f;  // coasting: open circuit is approximated as 0 V drive
  const auto steps = static_cast<float>(config::kPwmSteps);
  const float d = std::round(m.duty * steps) / steps;  // PWM quantization
  const float db = opt_.motor_deadband_duty;
  const float effective = std::max(0.0f, std::fabs(d) - db) / (1.0f - db);  // static friction
  return std::copysign(effective, d) * opt_.supply_v;
}

void SimHal::hold(float pitch_rad, float pitch_rate_rad_s, float pitch_acc_rad_s2) {
  held_ = true;
  hold_acc_ = pitch_acc_rad_s2;
  PendulumState s = model_.state();
  s.wheel_vel_mps = 0.0f;
  s.pitch_rad = pitch_rad;
  s.pitch_rate_rad_s = pitch_rate_rad_s;
  model_.set_state(s);
}

void SimHal::advance(float dt_s) {
  // Low-passed white noise with output std dev = disturbance_force_n.
  const float a = std::min(1.0f, dt_s * core::math::kTwoPi * opt_.disturbance_cutoff_hz);
  const float white_sigma = a > 0.0f ? opt_.disturbance_force_n / std::sqrt(a / (2.0f - a)) : 0.0f;
  disturbance_n_ += a * (noise(white_sigma) - disturbance_n_);

  const PendulumInputs u{motor_voltage(motor_left), motor_voltage(motor_right),
                         push_n_ + disturbance_n_};
  PendulumAccel acc{0.0f, hold_acc_};
  if (!held_) {
    const int substeps = static_cast<int>(std::lround(dt_s / kPhysicsDt_s));
    for (int i = 0; i < substeps; ++i) model_.step_rk4(kPhysicsDt_s, u);
    acc = model_.accel(model_.state(), u);
  }

  time_us_ += static_cast<uint64_t>(std::llround(dt_s * 1e6f));
  time_s_ = static_cast<float>(time_us_) * 1e-6f;
  clock.us = static_cast<uint32_t>(time_us_);  // wraps like the real micros()
  clock.cyc += static_cast<uint32_t>(std::lround(dt_s * static_cast<float>(config::kCpu_hz)));

  refresh_sensors(dt_s, acc);
  const float counts_per_rad = config::kEncoderCountsPerWheelRev / core::math::kTwoPi;
  const auto counts =
      static_cast<int32_t>(std::lround(model_.wheel_rel_angle_rad() * counts_per_rad));
  encoder_left.counts = counts * config::kEncoderDirLeft;
  encoder_right.counts = counts * config::kEncoderDirRight;
  battery.reading_v = opt_.supply_v + noise(opt_.battery_noise_v);
}

void SimHal::refresh_sensors(float dt_s, const PendulumAccel& acc) {
  const PendulumState& s = model_.state();
  const float th = s.pitch_rad;
  const float w = s.pitch_rate_rad_s;
  const float c = std::cos(th);
  const float sn = std::sin(th);
  const float h = config::kImuHeight_m;

  // Acceleration of the IMU point in the world frame (x forward, z up), then specific force
  // (a - g) rotated into the body frame. At rest this is g * (-sin th, 0, cos th).
  const float ax = acc.wheel_acc_mps2 + h * (c * acc.pitch_acc_rad_s2 - sn * w * w);
  const float az = h * (-sn * acc.pitch_acc_rad_s2 - c * w * w) + config::kGravity_mps2;
  const core::math::Vec3 accel_body{ax * c - az * sn, 0.0f, ax * sn + az * c};

  // Gyro bias: random walk plus optional ramp.
  const float walk = opt_.gyro_bias_walk_rad_s_per_sqrt_s * std::sqrt(dt_s);
  for (auto& b : bias_) b += noise(walk);
  bias_[1] += opt_.gyro_bias_ramp_rad_s2 * dt_s;
  const core::math::Vec3 gyro_body{bias_[0], w + bias_[1], bias_[2]};

  hal::ImuSample fresh{};
  const core::math::Vec3 a_sensor = body_to_sensor(accel_body);
  const core::math::Vec3 g_sensor = body_to_sensor(gyro_body);
  for (size_t i = 0; i < 3; ++i) {
    fresh.accel_mps2[i] = quantize(a_sensor[i] + noise(opt_.accel_noise_mps2), opt_.accel_lsb_mps2,
                                   config::kImuAccelFullScale_mps2);
    fresh.gyro_rad_s[i] = quantize(g_sensor[i] + noise(opt_.gyro_noise_rad_s), opt_.gyro_lsb_rad_s,
                                   config::kImuGyroFullScale_rad_s);
  }
  fresh.timestamp_us = clock.us;
  fresh.valid = true;

  imu.latest = pending_;  // one sample of latency
  pending_ = fresh;
}

}  // namespace sim
