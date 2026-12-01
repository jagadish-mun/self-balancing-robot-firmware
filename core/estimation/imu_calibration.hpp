#pragma once
// Boot gyro-bias calibration and accel level-offset calibration (CLAUDE.md 7.1).
// Feed one sample per call; each call is O(1). Storing the level offset in flash is platform code.
#include <array>
#include <cstdint>

#include "config/robot_config.hpp"
#include "core/math/scalar.hpp"

namespace core::estimation {

enum class CalStatus : uint8_t { kInProgress, kDone, kRejected };

// Welford running mean/variance.
struct RunningStats {
  uint32_t n = 0;
  float mean = 0.0f;
  float m2 = 0.0f;

  void add(float x) {
    ++n;
    const float delta = x - mean;
    mean += delta / static_cast<float>(n);
    m2 += delta * (x - mean);
  }
  [[nodiscard]] float variance() const { return n > 1 ? m2 / static_cast<float>(n - 1) : 0.0f; }
};

// Average N still samples. If any axis is too noisy (robot moved), returns kRejected once and
// starts over automatically.
class GyroCalibration {
 public:
  struct Params {
    uint32_t samples = config::kCalSamples;
    float max_std_rad_s = config::kCalMaxGyroStd_rad_s;
  };

  GyroCalibration() = default;
  explicit GyroCalibration(const Params& params) : params_(params) {}

  CalStatus add(const math::Vec3& gyro_rad_s);
  void restart();
  [[nodiscard]] bool done() const { return done_; }
  [[nodiscard]] const math::Vec3& bias_rad_s() const { return bias_rad_s_; }

 private:
  Params params_{};
  std::array<RunningStats, 3> stats_{};
  math::Vec3 bias_rad_s_{};
  bool done_ = false;
};

// Robot held at its balance point: the mean accel pitch becomes the level offset that the
// controller subtracts from the estimated pitch.
class LevelCalibration {
 public:
  struct Params {
    uint32_t samples = config::kCalSamples;
    float max_std_rad = config::kCalMaxPitchStd_rad;
  };

  LevelCalibration() = default;
  explicit LevelCalibration(const Params& params) : params_(params) {}

  CalStatus add(const math::Vec3& accel_mps2);
  void restart();
  [[nodiscard]] bool done() const { return done_; }
  [[nodiscard]] float offset_rad() const { return offset_rad_; }

 private:
  Params params_{};
  RunningStats stats_{};
  float offset_rad_ = 0.0f;
  bool done_ = false;
};

}  // namespace core::estimation
