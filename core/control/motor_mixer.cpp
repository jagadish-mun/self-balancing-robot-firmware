#include "core/control/motor_mixer.hpp"

#include <algorithm>
#include <cmath>

namespace core::control {

namespace {
float deadband_comp(float d, float deadband) {
  const float mag = std::fabs(d);
  if (mag < 1e-3f) return 0.0f;
  return std::copysign(deadband + (1.0f - deadband) * mag, d);
}
}  // namespace

MotorDuty mix(float balance_duty, float steer_duty, float battery_v, const MixerParams& p) {
  const float balance = std::clamp(balance_duty, -1.0f, 1.0f);
  const float headroom = 1.0f - std::fabs(balance);
  const float steer = std::clamp(steer_duty, -headroom, headroom);

  const float scale =
      battery_v > 1.0f ? std::clamp(p.battery_nominal_v / battery_v, 0.5f, 2.0f) : 1.0f;

  const auto finish = [&](float d) {
    return std::clamp(scale * deadband_comp(d, p.deadband_duty), -1.0f, 1.0f);
  };
  return {finish(balance + steer), finish(balance - steer)};
}

}  // namespace core::control
