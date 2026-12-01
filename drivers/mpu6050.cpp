#include "drivers/mpu6050.hpp"

#include "core/math/scalar.hpp"

namespace drivers::mpu6050 {

namespace {

int16_t be16(const Burst& raw, size_t i) {
  return static_cast<int16_t>(static_cast<uint16_t>((static_cast<uint32_t>(raw[i]) << 8u) |
                                                    static_cast<uint32_t>(raw[i + 1])));
}

bool stuck(const Burst& raw) {
  bool all_zero = true;
  bool all_ones = true;
  for (const uint8_t b : raw) {
    all_zero = all_zero && b == 0x00u;
    all_ones = all_ones && b == 0xFFu;
  }
  return all_zero || all_ones;
}

constexpr float kAccelScale = config::kGravity_mps2 / kAccelLsbPerG;
constexpr float kGyroScale = core::math::kPi / 180.0f / kGyroLsbPerDps;

}  // namespace

hal::ImuSample parse(const Burst& raw, uint32_t timestamp_us) {
  hal::ImuSample s{};
  for (size_t axis = 0; axis < 3; ++axis) {
    s.accel_mps2[axis] = static_cast<float>(be16(raw, 2 * axis)) * kAccelScale;
    s.gyro_rad_s[axis] = static_cast<float>(be16(raw, 8 + 2 * axis)) * kGyroScale;
  }
  s.timestamp_us = timestamp_us;
  s.valid = !stuck(raw);
  return s;
}

float temperature_c(const Burst& raw) {
  return static_cast<float>(be16(raw, 6)) / 340.0f + 36.53f;  // datasheet formula
}

}  // namespace drivers::mpu6050
