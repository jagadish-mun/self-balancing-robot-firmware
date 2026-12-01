#pragma once
// BOOT -> CALIBRATING -> IDLE -> ARMED -> BALANCING -> FAULT (CLAUDE.md section 8). Pure logic.
//
// Which faults trip FAULT:
//   BALANCING: any active fault (including fall).
//   ARMED:     any fault except fall (the robot is lying down waiting to be stood up).
//   others:    none; motors are already off. Active non-fall faults block ARM.
// Leaving FAULT: CLEAR_FAULT, and no active fault other than fall ("IDLE conditions": the robot
// may be lying on its side). Goes to IDLE, never straight back to balancing.
#include <cstdint>

#include "config/robot_config.hpp"

namespace core::safety {

enum class State : uint8_t { kBoot, kCalibrating, kIdle, kArmed, kBalancing, kFault };

struct Commands {
  bool arm = false;
  bool disarm = false;
  bool clear_fault = false;
};

struct StateInputs {
  bool init_ok = false;
  bool calibration_done = false;
  float pitch_rad = 0.0f;
  uint32_t active_faults = 0;  // FaultFlag mask from FaultMonitor
  Commands cmd{};
};

struct StepResult {
  State state;
  bool changed;           // entered `state` this tick (controller resets integrators)
  bool command_rejected;  // an ARM / CLEAR_FAULT that did not take effect -> NACK
};

class StateMachine {
 public:
  StepResult step(const StateInputs& in);

  [[nodiscard]] State state() const { return state_; }
  [[nodiscard]] bool motors_enabled() const { return state_ == State::kBalancing; }
  [[nodiscard]] uint32_t latched_faults() const { return latched_faults_; }  // cause of FAULT

 private:
  void enter_fault(uint32_t faults);

  State state_ = State::kBoot;
  uint32_t latched_faults_ = 0;
};

}  // namespace core::safety
