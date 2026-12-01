#include "core/safety/fault_monitor.hpp"

#include <algorithm>
#include <cmath>

namespace core::safety {

namespace {
bool within(const math::Vec3& v, float limit) {
  // NaN fails |x| < limit, so NaN counts as out of range.
  return std::all_of(v.begin(), v.end(), [limit](float x) { return std::fabs(x) < limit; });
}
}  // namespace

uint32_t FaultMonitor::update(const FaultInputs& in) {
  uint32_t f = kFaultNone;

  if (in.imu_valid) {
    imu_invalid_count_ = 0;
    if (!within(in.accel_mps2, params_.accel_limit_mps2) ||
        !within(in.gyro_rad_s, params_.gyro_limit_rad_s)) {
      f |= kFaultImuImplausible;
    }
  } else if (++imu_invalid_count_ > params_.imu_invalid_max) {
    imu_invalid_count_ = params_.imu_invalid_max + 1;  // saturate, no wrap
    f |= kFaultImuInvalid;
  }

  if (!std::isfinite(in.pitch_rad)) {
    f |= kFaultImuImplausible;
  } else if (std::fabs(in.pitch_rad) > params_.fall_pitch_rad) {
    f |= kFaultFall;
  }

  if (in.deadline == timing::DeadlineVerdict::kFault) f |= kFaultDeadline;

  if (!(in.battery_v >= params_.battery_cutoff_v)) {  // NaN counts as low
    if (battery_low_ticks_ < params_.battery_debounce_ticks) ++battery_low_ticks_;
  } else {
    battery_low_ticks_ = 0;
  }
  if (battery_low_ticks_ >= params_.battery_debounce_ticks) f |= kFaultBatteryLow;

  active_ = f;
  return f;
}

}  // namespace core::safety
