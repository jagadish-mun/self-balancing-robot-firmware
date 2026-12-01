#include "core/control/balance_controller.hpp"

#include <algorithm>

namespace core::control {

namespace {
constexpr PidLimits kAngleLimits{-1.0f, 1.0f, config::kAngleILimit_duty, 0.0f};
constexpr PidLimits kVelocityLimits{-config::kMaxPitchSetpoint_rad, config::kMaxPitchSetpoint_rad,
                                    config::kMaxPitchSetpoint_rad, 0.0f};
constexpr PidLimits kYawLimits{-config::kMaxSteerDuty, config::kMaxSteerDuty, config::kMaxSteerDuty,
                               0.0f};
constexpr float kOuterDivider = static_cast<float>(config::kOuterLoopDivider);
}  // namespace

BalanceController::BalanceController(const BalanceGains& gains)
    : angle_(kAngleLimits, gains.angle),
      velocity_(kVelocityLimits, gains.velocity),
      yaw_(kYawLimits, gains.yaw),
      velocity_ff_(gains.velocity_ff) {}

BalanceOutput BalanceController::step(const BalanceInputs& in, bool outer_tick, float dt_s) {
  if (outer_tick) {
    const float dt_outer_s = dt_s * kOuterDivider;
    if (!velocity_primed_) {
      velocity_filter_.reset(in.velocity_mps);
      velocity_primed_ = true;
    }
    const float v = velocity_filter_.step(
        in.velocity_mps, math::lowpass_alpha(config::kVelocityFilterCutoff_hz, dt_outer_s));
    const float max_step = config::kMaxAccel_mps2 * dt_outer_s;
    velocity_sp_ramped_mps_ +=
        std::clamp(in.velocity_sp_mps - velocity_sp_ramped_mps_, -max_step, max_step);
    pitch_sp_rad_ = velocity_.step(velocity_sp_ramped_mps_, v, dt_outer_s);
    steer_duty_ = yaw_.step(in.yaw_rate_sp_rad_s, in.yaw_rate_rad_s, dt_outer_s);
  }
  const float balance =
      -angle_.step_with_rate(pitch_sp_rad_, in.pitch_rad, in.pitch_rate_rad_s, dt_s) +
      velocity_ff_ * velocity_filter_.value();
  return {balance, steer_duty_, pitch_sp_rad_, velocity_filter_.value()};
}

void BalanceController::set_gains(const BalanceGains& gains) {
  angle_.set_gains(gains.angle);
  velocity_.set_gains(gains.velocity);
  yaw_.set_gains(gains.yaw);
  velocity_ff_ = gains.velocity_ff;
}

void BalanceController::reset() {
  angle_.reset();
  velocity_.reset();
  yaw_.reset();
  velocity_filter_.reset();
  velocity_primed_ = false;
  pitch_sp_rad_ = 0.0f;
  steer_duty_ = 0.0f;
  velocity_sp_ramped_mps_ = 0.0f;
}

}  // namespace core::control
