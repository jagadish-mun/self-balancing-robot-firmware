#include "core/safety/state_machine.hpp"

#include <cmath>

#include "core/safety/fault_monitor.hpp"

namespace core::safety {

void StateMachine::enter_fault(uint32_t faults) {
  state_ = State::kFault;
  latched_faults_ = faults;
}

StepResult StateMachine::step(const StateInputs& in) {
  const State prev = state_;
  const uint32_t non_fall = in.active_faults & ~static_cast<uint32_t>(kFaultFall);

  switch (state_) {
    case State::kBoot:
      if (in.init_ok) state_ = State::kCalibrating;
      break;
    case State::kCalibrating:
      if (in.calibration_done) state_ = State::kIdle;
      break;
    case State::kIdle:
      if (in.cmd.arm && !in.cmd.disarm && non_fall == 0) state_ = State::kArmed;
      break;
    case State::kArmed:  // safety first, then commands, then conditions
      if (non_fall != 0) {
        enter_fault(non_fall);
      } else if (in.cmd.disarm) {
        state_ = State::kIdle;
      } else if (std::fabs(in.pitch_rad) < config::kArmMaxPitch_rad) {
        state_ = State::kBalancing;
      }
      break;
    case State::kBalancing:
      if (in.active_faults != 0) {
        enter_fault(in.active_faults);
      } else if (in.cmd.disarm) {
        state_ = State::kIdle;
      }
      break;
    case State::kFault:
      if (in.cmd.clear_fault && non_fall == 0) {
        state_ = State::kIdle;
        latched_faults_ = 0;
      }
      break;
  }

  const bool arm_ok = prev == State::kIdle && state_ == State::kArmed;
  const bool clear_ok = prev == State::kFault && state_ == State::kIdle;
  return {state_, state_ != prev, (in.cmd.arm && !arm_ok) || (in.cmd.clear_fault && !clear_ok)};
}

}  // namespace core::safety
