#pragma once
// Initial gains, tuned in the host sim against the CLAUDE.md section 10 criteria with the
// PLACEHOLDER physical parameters in robot_config.hpp. Retune when real parameters are known.
// Chosen by grid search (angle kp/kd, velocity kp/ki) with kCfTau_s = 1.0 s and the physical
// back-EMF feed-forward. Velocity kp is half the value where the loop goes unstable (0.7);
// angle gains are mid-grid, not the single best score. test_closed_loop also checks them on
// perturbed plants and other noise seeds.
// Units: angle  kp duty/rad, kd duty/(rad/s);  velocity kp rad/(m/s), ki rad/m;  yaw duty/(rad/s).
#include "core/control/balance_controller.hpp"

namespace config {

inline constexpr core::control::BalanceGains kDefaultGains{
    /*angle    {kp, ki, kd}*/ {14.0f, 0.0f, 0.25f},
    /*velocity {kp, ki, kd}*/ {0.35f, 0.06f, 0.0f},
    /*yaw      {kp, ki, kd}*/ {0.05f, 0.0f, 0.0f},
    /*velocity_ff (duty per m/s)*/ kBackEmfDutyPerMps,
};

}  // namespace config
