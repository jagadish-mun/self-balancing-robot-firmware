#pragma once
// Simulated HAL (CLAUDE.md section 10) backed by sim::PendulumModel, so the exact same core/
// code runs here and on target. Implements the hal/hal.hpp member contract.
//
// Sensor model: MPU-6050-like white noise, per-axis gyro bias with random walk (+ optional
// ramp), accel includes the IMU's own linear acceleration, quantization and full-scale clipping,
// one sample of latency. Actuator model: PWM quantization, deadband, saturation, supply voltage.
#include <algorithm>
#include <cstdint>
#include <random>

#include "config/robot_config.hpp"
#include "core/math/scalar.hpp"
#include "hal/hal.hpp"
#include "sim/pendulum_model.hpp"

namespace sim {

struct SimOptions {
  uint32_t seed = 1;
  bool sensor_noise = true;
  core::math::Vec3 gyro_bias_rad_s{0.012f, -0.020f, 0.015f};  // removed by boot calibration
  float gyro_bias_walk_rad_s_per_sqrt_s = 1e-4f;
  float gyro_bias_ramp_rad_s2 = 0.0f;         // sensor_bias_drift scenario
  float accel_noise_mps2 = 0.048f;            // 400 ug/sqrt(Hz) over ~150 Hz noise bandwidth
  float gyro_noise_rad_s = 0.0011f;           // 0.005 dps/sqrt(Hz) over ~150 Hz
  float accel_lsb_mps2 = 9.80665f / 8192.0f;  // +-4 g range
  float gyro_lsb_rad_s = 0.0174533f / 32.8f;  // +-1000 dps range
  float supply_v = 11.1f;                     // actual battery (3S nominal)
  float battery_noise_v = 0.02f;
  float motor_deadband_duty = 0.06f;  // TRUE plant deadband; controller compensates 0.05
  // Random horizontal force at the CoM (uneven floor, cable tug, air): std dev, low-passed.
  float disturbance_force_n = 0.1f;
  float disturbance_cutoff_hz = 2.0f;
};

class SimHal {
 public:
  struct Imu {
    hal::ImuSample latest{};
    static bool init() { return true; }
    bool read(hal::ImuSample& out) const {
      out = latest;
      return latest.valid;
    }
  };
  struct Motor {
    float duty = 0.0f;
    bool enabled = false;
    void set_duty(float d) {
      duty = std::clamp(d, -1.0f, 1.0f);
      enabled = true;
    }
    void disable() {
      duty = 0.0f;
      enabled = false;
    }
  };
  struct Encoder {
    int32_t counts = 0;
    [[nodiscard]] int32_t count() const { return counts; }
  };
  struct Battery {
    float reading_v = 0.0f;
    [[nodiscard]] float voltage_v() const { return reading_v; }
  };
  struct Clock {
    uint32_t us = 0;
    mutable uint32_t cyc = 0;
    // Test knob: cycles added on every cycles() read, i.e. a simulated ISR execution time
    // (the loop reads cycles() at ISR entry and exit). 0 = the ISR takes no time.
    uint32_t cycles_per_read = 0;
    [[nodiscard]] uint32_t micros() const { return us; }
    [[nodiscard]] uint32_t cycles() const {
      const uint32_t c = cyc;
      cyc += cycles_per_read;
      return c;
    }
  };
  struct Watchdog {
    uint32_t kicks = 0;
    void kick() { ++kicks; }
  };

  Imu imu;
  Motor motor_left;
  Motor motor_right;
  Encoder encoder_left;
  Encoder encoder_right;
  Battery battery;
  Clock clock;
  Watchdog watchdog;

  explicit SimHal(const SimOptions& opt = {}, const PendulumParams& params = {});
  SimHal(const SimHal&) = delete;
  SimHal& operator=(const SimHal&) = delete;

  // One control period: physics at 10 kHz with the motor commands held, then sensors refresh.
  void advance(float dt_s);

  // ---- scenario controls ----
  // Test fixture ("a hand holding the robot"): while held, the body follows this pose and the
  // wheels are locked. release() lets the physics take over from the current pose.
  void hold(float pitch_rad, float pitch_rate_rad_s, float pitch_acc_rad_s2);
  void release() { held_ = false; }
  [[nodiscard]] bool held() const { return held_; }

  void set_push_force(float force_n) { push_n_ = force_n; }
  [[nodiscard]] const PendulumModel& model() const { return model_; }
  [[nodiscard]] float time_s() const { return time_s_; }
  [[nodiscard]] float gyro_bias_y() const { return bias_[1]; }

 private:
  [[nodiscard]] float motor_voltage(const Motor& m) const;
  void refresh_sensors(float dt_s, const PendulumAccel& acc);
  float noise(float sigma);

  SimOptions opt_;
  PendulumModel model_;
  std::mt19937 rng_;
  std::normal_distribution<float> unit_{0.0f, 1.0f};
  core::math::Vec3 bias_;
  hal::ImuSample pending_{};  // the one-sample latency buffer
  bool held_ = false;
  float hold_acc_ = 0.0f;
  float push_n_ = 0.0f;
  float disturbance_n_ = 0.0f;
  float time_s_ = 0.0f;
  uint64_t time_us_ = 0;
};

}  // namespace sim
