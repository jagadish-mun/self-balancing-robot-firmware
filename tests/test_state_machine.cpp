#include <gtest/gtest.h>

#include "core/safety/fault_monitor.hpp"
#include "core/safety/state_machine.hpp"

using core::safety::Commands;
using core::safety::State;
using core::safety::StateInputs;
using core::safety::StateMachine;
using core::safety::StepResult;
namespace s = core::safety;

namespace {
constexpr float kUpright = 0.01f;
constexpr float kLyingDown = 1.4f;  // ~80 deg
constexpr Commands kArm{true, false, false};
constexpr Commands kDisarm{false, true, false};
constexpr Commands kClear{false, false, true};
constexpr Commands kNone{};

StateInputs in(float pitch = kUpright, uint32_t faults = 0, Commands cmd = kNone) {
  StateInputs i;
  i.init_ok = true;
  i.calibration_done = true;
  i.pitch_rad = pitch;
  i.active_faults = faults;
  i.cmd = cmd;
  return i;
}

// Drives a fresh machine to the requested state through legal transitions.
StateMachine at(State target) {
  StateMachine sm;
  if (target == State::kBoot) return sm;
  StateInputs i{};
  i.init_ok = true;
  sm.step(i);  // -> CALIBRATING
  if (target == State::kCalibrating) return sm;
  sm.step(in());  // -> IDLE
  if (target == State::kIdle) return sm;
  sm.step(in(kLyingDown, 0, kArm));  // -> ARMED
  if (target == State::kArmed) return sm;
  sm.step(in(kUpright));  // -> BALANCING
  if (target == State::kBalancing) return sm;
  sm.step(in(kUpright, s::kFaultImuInvalid));  // -> FAULT
  return sm;
}
}  // namespace

// ---- Helper sanity ---------------------------------------------------------------------------

TEST(StateMachine, HelperReachesEveryState) {
  for (const State st : {State::kBoot, State::kCalibrating, State::kIdle, State::kArmed,
                         State::kBalancing, State::kFault}) {
    EXPECT_EQ(at(st).state(), st);
  }
}

// ---- Legal transitions -----------------------------------------------------------------------

TEST(StateMachine, BootWaitsForInit) {
  StateMachine sm;
  EXPECT_EQ(sm.state(), State::kBoot);
  EXPECT_FALSE(sm.motors_enabled());
  StateInputs i{};
  EXPECT_EQ(sm.step(i).state, State::kBoot);  // init not done
  i.init_ok = true;
  const StepResult r = sm.step(i);
  EXPECT_EQ(r.state, State::kCalibrating);
  EXPECT_TRUE(r.changed);
}

TEST(StateMachine, CalibratingWaitsForCalibration) {
  auto sm = at(State::kCalibrating);
  StateInputs i = in();
  i.calibration_done = false;
  EXPECT_EQ(sm.step(i).state, State::kCalibrating);
  EXPECT_EQ(sm.step(in()).state, State::kIdle);
}

TEST(StateMachine, IdleArmsWithoutFaults) {
  auto sm = at(State::kIdle);
  const StepResult r = sm.step(in(kLyingDown, 0, kArm));
  EXPECT_EQ(r.state, State::kArmed);
  EXPECT_FALSE(r.command_rejected);
  EXPECT_FALSE(sm.motors_enabled());  // armed is still motors-off
}

TEST(StateMachine, ArmedWaitsUntilStoodUpBelow5Deg) {
  auto sm = at(State::kArmed);
  EXPECT_EQ(sm.step(in(kLyingDown)).state, State::kArmed);
  EXPECT_EQ(sm.step(in(config::kArmMaxPitch_rad + 0.001f)).state, State::kArmed);
  EXPECT_EQ(sm.step(in(-(config::kArmMaxPitch_rad + 0.001f))).state, State::kArmed);
  const StepResult r = sm.step(in(config::kArmMaxPitch_rad - 0.001f));
  EXPECT_EQ(r.state, State::kBalancing);
  EXPECT_TRUE(r.changed);
  EXPECT_TRUE(sm.motors_enabled());
}

TEST(StateMachine, ArmedDisarmsToIdle) {
  auto sm = at(State::kArmed);
  EXPECT_EQ(sm.step(in(kUpright, 0, kDisarm)).state, State::kIdle);  // disarm beats upright
}

TEST(StateMachine, BalancingDisarmsToIdle) {
  auto sm = at(State::kBalancing);
  EXPECT_EQ(sm.step(in(kUpright, 0, kDisarm)).state, State::kIdle);
  EXPECT_FALSE(sm.motors_enabled());
}

TEST(StateMachine, BalancingStaysWhileHealthy) {
  auto sm = at(State::kBalancing);
  for (int i = 0; i < 100; ++i) {
    const StepResult r = sm.step(in(0.3f));  // leaning 17 deg is still balancing
    EXPECT_EQ(r.state, State::kBalancing);
    EXPECT_FALSE(r.changed);
  }
}

TEST(StateMachine, EveryFaultTripsBalancing) {
  for (const uint32_t f : {s::kFaultFall, s::kFaultImuInvalid, s::kFaultImuImplausible,
                           s::kFaultDeadline, s::kFaultBatteryLow}) {
    auto sm = at(State::kBalancing);
    const StepResult r = sm.step(in(kUpright, f));
    EXPECT_EQ(r.state, State::kFault) << f;
    EXPECT_TRUE(r.changed);
    EXPECT_FALSE(sm.motors_enabled());
    EXPECT_EQ(sm.latched_faults(), f);
  }
}

TEST(StateMachine, FaultBeatsDisarmInSameTick) {
  auto sm = at(State::kBalancing);
  EXPECT_EQ(sm.step(in(kUpright, s::kFaultDeadline, kDisarm)).state, State::kFault);
}

TEST(StateMachine, NonFallFaultsTripArmed) {
  for (const uint32_t f :
       {s::kFaultImuInvalid, s::kFaultImuImplausible, s::kFaultDeadline, s::kFaultBatteryLow}) {
    auto sm = at(State::kArmed);
    EXPECT_EQ(sm.step(in(kLyingDown, f)).state, State::kFault) << f;
    EXPECT_EQ(sm.latched_faults(), f);
  }
}

TEST(StateMachine, ClearFaultReturnsToIdleNotBalancing) {
  auto sm = at(State::kFault);
  const StepResult r = sm.step(in(kUpright, 0, kClear));
  EXPECT_EQ(r.state, State::kIdle);
  EXPECT_FALSE(r.command_rejected);
  EXPECT_EQ(sm.latched_faults(), 0u);
  EXPECT_FALSE(sm.motors_enabled());
}

TEST(StateMachine, ClearFaultAllowedWhileLyingDown) {
  auto sm = at(State::kFault);
  EXPECT_EQ(sm.step(in(kLyingDown, s::kFaultFall, kClear)).state, State::kIdle);
}

TEST(StateMachine, FullCycleAfterFault) {
  auto sm = at(State::kFault);
  sm.step(in(kLyingDown, s::kFaultFall, kClear));
  sm.step(in(kLyingDown, s::kFaultFall, kArm));
  EXPECT_EQ(sm.state(), State::kArmed);
  EXPECT_EQ(sm.step(in(kUpright)).state, State::kBalancing);
}

// ---- Rejected / non-transitions --------------------------------------------------------------

TEST(StateMachine, ArmRejectedOutsideIdle) {
  for (const State st :
       {State::kBoot, State::kCalibrating, State::kArmed, State::kBalancing, State::kFault}) {
    auto sm = at(st);
    StateInputs i = in(kUpright, 0, kArm);
    if (st == State::kBoot) i.init_ok = false;
    if (st == State::kCalibrating) i.calibration_done = false;
    const StepResult r = sm.step(i);
    EXPECT_TRUE(r.command_rejected) << static_cast<int>(st);
    EXPECT_NE(r.state, State::kArmed) << static_cast<int>(st);
  }
}

TEST(StateMachine, ArmRejectedWithActiveNonFallFault) {
  for (const uint32_t f :
       {s::kFaultImuInvalid, s::kFaultImuImplausible, s::kFaultDeadline, s::kFaultBatteryLow}) {
    auto sm = at(State::kIdle);
    const StepResult r = sm.step(in(kUpright, f, kArm));
    EXPECT_EQ(r.state, State::kIdle) << f;
    EXPECT_TRUE(r.command_rejected);
  }
}

TEST(StateMachine, ArmAllowedWhileLyingDown) {
  auto sm = at(State::kIdle);
  EXPECT_EQ(sm.step(in(kLyingDown, s::kFaultFall, kArm)).state, State::kArmed);
}

TEST(StateMachine, ArmAndDisarmTogetherDoesNotArm) {
  auto sm = at(State::kIdle);
  const StepResult r = sm.step(in(kUpright, 0, {true, true, false}));
  EXPECT_EQ(r.state, State::kIdle);
  EXPECT_TRUE(r.command_rejected);
}

TEST(StateMachine, FallDoesNotTripArmed) {
  auto sm = at(State::kArmed);
  EXPECT_EQ(sm.step(in(kLyingDown, s::kFaultFall)).state, State::kArmed);
}

TEST(StateMachine, FaultsDoNotTransitionBootCalibratingOrIdle) {
  for (const State st : {State::kBoot, State::kCalibrating, State::kIdle}) {
    auto sm = at(st);
    StateInputs i = in(kLyingDown, 0xFFu);
    i.init_ok = false;
    i.calibration_done = false;
    EXPECT_EQ(sm.step(i).state, st) << static_cast<int>(st);
  }
}

TEST(StateMachine, ClearFaultRejectedWhileFaultActive) {
  auto sm = at(State::kFault);
  const StepResult r = sm.step(in(kUpright, s::kFaultBatteryLow, kClear));
  EXPECT_EQ(r.state, State::kFault);
  EXPECT_TRUE(r.command_rejected);
  EXPECT_NE(sm.latched_faults(), 0u);
}

TEST(StateMachine, FaultIsLatchedWithoutClear) {
  auto sm = at(State::kFault);
  for (int i = 0; i < 1000; ++i) {
    EXPECT_EQ(sm.step(in(kUpright, 0, kArm)).state, State::kFault);  // healthy + arm: still FAULT
  }
  EXPECT_EQ(sm.step(in(kUpright, 0, kDisarm)).state, State::kFault);
}

TEST(StateMachine, ClearFaultRejectedOutsideFault) {
  for (const State st : {State::kIdle, State::kArmed, State::kBalancing}) {
    auto sm = at(st);
    const StepResult r = sm.step(in(kUpright, 0, kClear));
    EXPECT_TRUE(r.command_rejected) << static_cast<int>(st);
  }
}

TEST(StateMachine, IdleNeverGoesStraightToBalancing) {
  auto sm = at(State::kIdle);
  for (int i = 0; i < 10; ++i) EXPECT_EQ(sm.step(in(kUpright)).state, State::kIdle);
}

TEST(StateMachine, DisarmIsAlwaysAccepted) {
  for (const State st : {State::kIdle, State::kArmed, State::kBalancing}) {
    auto sm = at(st);
    EXPECT_FALSE(sm.step(in(kUpright, 0, kDisarm)).command_rejected);
  }
}
