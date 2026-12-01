#pragma once
// Per-tick fault detection (CLAUDE.md section 8). Reports which conditions are active now;
// the StateMachine decides which ones trip FAULT in which state, and latches them.
#include <cstdint>

#include "config/robot_config.hpp"
#include "core/math/scalar.hpp"
#include "core/timing/deadline_monitor.hpp"

namespace core::safety {

// Fault bitmask (uint32_t). Also sent as-is in STATE telemetry.
inline constexpr uint32_t kFaultNone = 0u;
inline constexpr uint32_t kFaultFall = 1u << 0u;            // |pitch| > 45 deg
inline constexpr uint32_t kFaultImuInvalid = 1u << 1u;      // > 3 consecutive invalid samples
inline constexpr uint32_t kFaultImuImplausible = 1u << 2u;  // NaN/inf, near full scale, NaN pitch
inline constexpr uint32_t kFaultDeadline = 1u << 3u;        // DeadlineMonitor escalated to kFault
inline constexpr uint32_t kFaultBatteryLow = 1u << 4u;      // below cutoff for the debounce time

struct FaultInputs {
  bool imu_valid;
  math::Vec3 accel_mps2;
  math::Vec3 gyro_rad_s;
  float pitch_rad;
  float battery_v;
  timing::DeadlineVerdict deadline;
};

class FaultMonitor {
 public:
  struct Params {
    float fall_pitch_rad = config::kFallPitch_rad;
    uint32_t imu_invalid_max = config::kImuInvalidMaxConsecutive;
    float accel_limit_mps2 = 0.99f * config::kImuAccelFullScale_mps2;
    float gyro_limit_rad_s = 0.99f * config::kImuGyroFullScale_rad_s;
    float battery_cutoff_v = config::kBatteryCutoff_v;
    uint32_t battery_debounce_ticks = config::kBatteryDebounce_ticks;
  };

  FaultMonitor() = default;
  explicit FaultMonitor(const Params& params) : params_(params) {}

  uint32_t update(const FaultInputs& in);  // returns the active FaultFlag mask
  [[nodiscard]] uint32_t active() const { return active_; }

 private:
  Params params_{};
  uint32_t imu_invalid_count_ = 0;
  uint32_t battery_low_ticks_ = 0;
  uint32_t active_ = kFaultNone;
};

// Remote-control link watchdog. Inactive until the first command; then stale() after the timeout.
// Stale means "decelerate to zero velocity", not FAULT. micros() wrap is handled.
class CommsWatchdog {
 public:
  explicit CommsWatchdog(uint32_t timeout_us = config::kCommsTimeout_us)
      : timeout_us_(timeout_us) {}
  void feed(uint32_t now_us) {
    last_us_ = now_us;
    active_ = true;
  }
  void disable() { active_ = false; }
  [[nodiscard]] bool stale(uint32_t now_us) const {
    return active_ && (now_us - last_us_) > timeout_us_;
  }

 private:
  uint32_t timeout_us_;
  uint32_t last_us_ = 0;
  bool active_ = false;
};

}  // namespace core::safety
