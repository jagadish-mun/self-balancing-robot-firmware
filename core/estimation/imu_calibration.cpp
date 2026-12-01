#include "core/estimation/imu_calibration.hpp"

#include "core/estimation/pitch_common.hpp"

namespace core::estimation {

CalStatus GyroCalibration::add(const math::Vec3& gyro_rad_s) {
  if (done_) return CalStatus::kDone;
  for (size_t i = 0; i < 3; ++i) stats_[i].add(gyro_rad_s[i]);
  if (stats_[0].n < params_.samples) return CalStatus::kInProgress;

  const float max_var = params_.max_std_rad_s * params_.max_std_rad_s;
  for (const auto& s : stats_) {
    if (s.variance() > max_var) {
      restart();
      return CalStatus::kRejected;
    }
  }
  for (size_t i = 0; i < 3; ++i) bias_rad_s_[i] = stats_[i].mean;
  done_ = true;
  return CalStatus::kDone;
}

void GyroCalibration::restart() {
  stats_ = {};
  done_ = false;
}

CalStatus LevelCalibration::add(const math::Vec3& accel_mps2) {
  if (done_) return CalStatus::kDone;
  stats_.add(accel_pitch_rad(accel_mps2));
  if (stats_.n < params_.samples) return CalStatus::kInProgress;

  if (stats_.variance() > params_.max_std_rad * params_.max_std_rad) {
    restart();
    return CalStatus::kRejected;
  }
  offset_rad_ = stats_.mean;
  done_ = true;
  return CalStatus::kDone;
}

void LevelCalibration::restart() {
  stats_ = {};
  done_ = false;
}

}  // namespace core::estimation
