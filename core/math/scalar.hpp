#pragma once
// Scalar and small-vector helpers for the control path. float only; for clamping use std::clamp.
#include <array>
#include <cmath>

namespace core::math {

using Vec3 = std::array<float, 3>;
using Mat3 = std::array<Vec3, 3>;  // row-major

inline float norm(const Vec3& v) { return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

// m * v. Used for the IMU mounting remap (config::kImuToBody).
constexpr Vec3 mul(const Mat3& m, const Vec3& v) {
  return {m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
          m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
          m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2]};
}

inline constexpr float kPi = 3.14159265358979f;
inline constexpr float kTwoPi = 2.0f * kPi;

constexpr float deg_to_rad(float angle_deg) { return angle_deg * (kPi / 180.0f); }
constexpr float rad_to_deg(float angle_rad) { return angle_rad * (180.0f / kPi); }

// Wrap to [-pi, pi). No loops: constant time for any input.
inline float wrap_pi(float angle_rad) {
  return angle_rad - kTwoPi * std::floor((angle_rad + kPi) / kTwoPi);
}

// Smoothing factor for a first-order low-pass at a fixed dt. cutoff_hz <= 0 means pass-through.
inline float lowpass_alpha(float cutoff_hz, float dt_s) {
  if (cutoff_hz <= 0.0f) return 1.0f;
  const float tau_s = 1.0f / (kTwoPi * cutoff_hz);
  return dt_s / (tau_s + dt_s);
}

class LowPass {
 public:
  float step(float x, float alpha) {
    y_ += alpha * (x - y_);
    return y_;
  }
  void reset(float y = 0.0f) { y_ = y; }
  [[nodiscard]] float value() const { return y_; }

 private:
  float y_ = 0.0f;
};

}  // namespace core::math
