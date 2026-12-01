// Closed-loop acceptance tests (CLAUDE.md section 10) plus plant sanity and ControlLoop wiring.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <map>

#include "config/default_gains.hpp"
#include "core/control/control_loop.hpp"
#include "core/math/scalar.hpp"
#include "core/safety/fault_monitor.hpp"
#include "platform/host_sim/sim_hal.hpp"
#include "sim/scenario.hpp"

using core::math::deg_to_rad;
using sim::Scenario;

namespace {

// Each scenario runs once per test binary; tests read the cached metrics.
const sim::Metrics& metrics(Scenario sc) {
  static std::map<Scenario, sim::Metrics> cache;
  auto it = cache.find(sc);
  if (it == cache.end()) {
    const sim::Metrics m = sim::run_scenario(sc, config::kDefaultGains, false).metrics;
    std::printf("[ metrics  ] %s\n", sim::format_metrics(sc, m).c_str());
    it = cache.emplace(sc, m).first;
  }
  return it->second;
}

}  // namespace

// ---- Plant sanity (catch sign errors in the model before trusting any closed-loop result) -----

TEST(PendulumModel, UnpoweredFallsTowardTheLean) {
  sim::PendulumModel m;
  m.set_state({0.0f, 0.0f, deg_to_rad(5.0f), 0.0f});
  for (int i = 0; i < 2000; ++i) m.step_rk4(1e-4f, {});  // 0.2 s
  EXPECT_GT(m.state().pitch_rad, deg_to_rad(10.0f));
  m.set_state({0.0f, 0.0f, deg_to_rad(-5.0f), 0.0f});
  for (int i = 0; i < 2000; ++i) m.step_rk4(1e-4f, {});
  EXPECT_LT(m.state().pitch_rad, deg_to_rad(-10.0f));
}

TEST(PendulumModel, ForwardVoltageDrivesWheelsForwardAndTipsBodyBack) {
  sim::PendulumModel m;
  for (int i = 0; i < 500; ++i) m.step_rk4(1e-4f, {6.0f, 6.0f, 0.0f});  // 50 ms
  EXPECT_GT(m.state().wheel_vel_mps, 0.0f);
  EXPECT_LT(m.state().pitch_rad, 0.0f);  // reaction torque on the body
}

TEST(PendulumModel, ForwardPushTipsBodyForward) {
  sim::PendulumModel m;
  for (int i = 0; i < 500; ++i) m.step_rk4(1e-4f, {0.0f, 0.0f, 5.0f});
  EXPECT_GT(m.state().pitch_rad, 0.0f);
}

TEST(PendulumModel, LiesOnTheGroundAfterFalling) {
  sim::PendulumModel m;
  m.set_state({0.0f, 0.0f, deg_to_rad(30.0f), 0.0f});
  for (int i = 0; i < 20000; ++i) m.step_rk4(1e-4f, {});  // 2 s
  EXPECT_NEAR(m.state().pitch_rad, 0.5f * core::math::kPi, 1e-5f);
  EXPECT_EQ(m.state().pitch_rate_rad_s, 0.0f);
}

// ---- Section 10 acceptance criteria --------------------------------------------------------

TEST(ClosedLoop, InitialTilt10DegUnder1DegWithin1_5s) {
  const auto& m = metrics(Scenario::kInitialTilt10Deg);
  EXPECT_FALSE(m.faulted);
  ASSERT_GE(m.settle_time_s, 0.0f) << "never settled below 1 deg";
  EXPECT_LE(m.settle_time_s, 1.5f);  // and stays there: settle = last time |pitch| >= 1 deg
}

TEST(ClosedLoop, PushDisturbanceRecoversWithoutExceeding25Deg) {
  const auto& m = metrics(Scenario::kPushDisturbance);
  EXPECT_FALSE(m.faulted);
  EXPECT_TRUE(m.ended_balancing);
  EXPECT_LT(m.max_abs_pitch_deg, 25.0f);
  EXPECT_GT(m.max_abs_pitch_deg, 3.0f) << "push too weak to be a meaningful test";
}

TEST(ClosedLoop, UprightHold30sRmsAndDrift) {
  const auto& m = metrics(Scenario::kUprightHold);
  EXPECT_FALSE(m.faulted);
  EXPECT_LT(m.pitch_rms_deg, 0.5f);
  EXPECT_LT(m.max_drift_m, 0.5f);
}

TEST(ClosedLoop, FallEntersFaultWithMotorsOffWithinOneTickOf45Deg) {
  const auto& m = metrics(Scenario::kFallDetect);
  ASSERT_TRUE(m.crossed_45);
  ASSERT_TRUE(m.faulted);
  EXPECT_NE(m.latched_faults & core::safety::kFaultFall, 0u);
  EXPECT_LE(m.ticks_45_to_fault, 1);
  EXPECT_TRUE(m.duty_zero_at_fault);
}

TEST(ClosedLoop, VelocityStepLeansForwardToGoForward) {
  // CLAUDE.md 7.3 sign convention: to move forward the robot must lean forward.
  const auto& m = metrics(Scenario::kVelocityStep);
  EXPECT_FALSE(m.faulted);
  EXPECT_GT(m.mean_pitch_after_step_deg, 0.5f);
  EXPECT_NEAR(m.final_velocity_mps, 0.3f, 0.05f);
  EXPECT_GT(m.min_velocity_after_stop_mps, -0.1f) << "reversed after the stop command";
  // Setpoint slew limit keeps the lean well inside the 8 deg setpoint clamp (8.6 deg without it).
  EXPECT_LT(m.max_abs_pitch_deg, 6.0f);
}

TEST(ClosedLoop, SensorBiasDriftKeepsBalancing) {
  const auto& m = metrics(Scenario::kSensorBiasDrift);
  EXPECT_FALSE(m.faulted);
  EXPECT_TRUE(m.ended_balancing);
  EXPECT_LT(m.max_abs_pitch_deg, 5.0f);
  EXPECT_LT(m.max_drift_m, 1.0f);
}

TEST(ClosedLoop, DeterministicWithFixedSeed) {
  const auto a = sim::run_scenario(Scenario::kPushDisturbance, config::kDefaultGains, true);
  const auto b = sim::run_scenario(Scenario::kPushDisturbance, config::kDefaultGains, true);
  ASSERT_EQ(a.rows.size(), b.rows.size());
  for (size_t i = 0; i < a.rows.size(); ++i) {
    ASSERT_EQ(a.rows[i].pitch_true_deg, b.rows[i].pitch_true_deg) << i;
    ASSERT_EQ(a.rows[i].duty_left, b.rows[i].duty_left) << i;
  }
}

// ---- Robustness: the physical parameters are placeholders; the gains must not be fragile -------

TEST(ClosedLoop, RobustToPlaceholderParameterErrors) {
  struct Variant {
    const char* name;
    sim::PendulumParams p;
  };
  std::vector<Variant> variants;
  const auto add = [&](const char* name, auto&& mutate) {
    sim::PendulumParams p;
    mutate(p);
    variants.push_back({name, p});
  };
  add("body mass x1.5", [](sim::PendulumParams& p) { p.body_mass_kg *= 1.5f; });
  add("body mass x0.7", [](sim::PendulumParams& p) { p.body_mass_kg *= 0.7f; });
  add("CoM height x1.5", [](sim::PendulumParams& p) { p.com_height_m *= 1.5f; });
  add("CoM height x0.75", [](sim::PendulumParams& p) { p.com_height_m *= 0.75f; });
  add("inertia x2", [](sim::PendulumParams& p) { p.body_inertia_kgm2 *= 2.0f; });
  add("motor R x1.5", [](sim::PendulumParams& p) { p.resistance_ohm *= 1.5f; });
  add("gear eff 0.5", [](sim::PendulumParams& p) { p.gear_efficiency = 0.5f; });

  for (const auto& v : variants) {
    const auto tilt =
        sim::run_scenario(Scenario::kInitialTilt10Deg, config::kDefaultGains, false, v.p).metrics;
    const auto push =
        sim::run_scenario(Scenario::kPushDisturbance, config::kDefaultGains, false, v.p).metrics;
    std::printf("[ robust   ] %-17s tilt settle=%.3fs  push max=%.2fdeg\n", v.name,
                static_cast<double>(tilt.settle_time_s),
                static_cast<double>(push.max_abs_pitch_deg));
    EXPECT_FALSE(tilt.faulted) << v.name;
    EXPECT_FALSE(push.faulted) << v.name;
    EXPECT_GE(tilt.settle_time_s, 0.0f) << v.name;
    EXPECT_LE(tilt.settle_time_s, 1.5f) << v.name;
    EXPECT_LT(push.max_abs_pitch_deg, 25.0f) << v.name;
  }
}

TEST(ClosedLoop, UprightHoldPassesForOtherNoiseSeeds) {
  for (uint32_t seed = 2; seed <= 5; ++seed) {
    const auto m =
        sim::run_scenario(Scenario::kUprightHold, config::kDefaultGains, false, {}, seed).metrics;
    std::printf("[ seed %u   ] upright rms=%.3fdeg drift=%.3fm\n", seed,
                static_cast<double>(m.pitch_rms_deg), static_cast<double>(m.max_drift_m));
    EXPECT_FALSE(m.faulted) << seed;
    EXPECT_LT(m.pitch_rms_deg, 0.5f) << seed;
    EXPECT_LT(m.max_drift_m, 0.5f) << seed;
  }
}

// ---- ControlLoop wiring against the simulated HAL ------------------------------------------

namespace {
using Loop = core::control::ControlLoop<sim::SimHal>;

// Holds the robot upright through calibration, arms, releases. Returns ticks run.
int boot_and_balance(sim::SimHal& hal, Loop& loop, bool& motors_ever_on_before_balancing) {
  int k = 0;
  motors_ever_on_before_balancing = false;
  for (; k < 600; ++k) {
    hal.hold(0.0f, 0.0f, 0.0f);
    if (k == 510) loop.request_arm();
    loop.tick();
    core::control::LoopStatus st{};
    loop.status(st);
    if (st.state != core::safety::State::kBalancing &&
        (hal.motor_left.enabled || hal.motor_right.enabled)) {
      motors_ever_on_before_balancing = true;
    }
    hal.advance(config::kControlDt_s);
  }
  hal.release();
  return k;
}
}  // namespace

TEST(ControlLoop, MotorsStayOffUntilBalancingAndWatchdogIsKicked) {
  sim::SimHal hal;
  Loop loop(hal);
  bool motors_early = true;
  const int ticks = boot_and_balance(hal, loop, motors_early);
  EXPECT_FALSE(motors_early);
  core::control::LoopStatus st{};
  ASSERT_TRUE(loop.status(st));
  EXPECT_EQ(st.state, core::safety::State::kBalancing);
  EXPECT_TRUE(hal.motor_left.enabled);
  EXPECT_EQ(hal.watchdog.kicks, static_cast<uint32_t>(ticks));  // every good tick
}

TEST(ControlLoop, DisarmTurnsMotorsOffSameTick) {
  sim::SimHal hal;
  Loop loop(hal);
  bool unused = false;
  boot_and_balance(hal, loop, unused);
  loop.request_disarm();
  loop.tick();
  EXPECT_FALSE(hal.motor_left.enabled);
  EXPECT_FALSE(hal.motor_right.enabled);
}

TEST(ControlLoop, CommsTimeoutDeceleratesToZeroWithoutFault) {
  sim::SimHal hal;
  Loop loop(hal);
  bool unused = false;
  boot_and_balance(hal, loop, unused);
  // Remote drives forward at 0.3 m/s for 3 s, then goes silent.
  float min_vel_after_stop = 0.0f;
  for (int k = 0; k < 3000; ++k) {
    if (k < 1500 && k % 10 == 0) loop.set_drive({0.3f, 0.0f});
    loop.tick();
    hal.advance(config::kControlDt_s);
    core::control::LoopStatus st{};
    loop.status(st);
    if (k == 1499) {
      EXPECT_GT(st.velocity_mps, 0.2f);  // it really was driving
    }
    if (k >= 1500) {
      min_vel_after_stop = std::min(min_vel_after_stop, hal.model().state().wheel_vel_mps);
    }
  }
  std::printf("[ comms    ] min velocity after link loss = %.3f m/s\n",
              static_cast<double>(min_vel_after_stop));
  EXPECT_GT(min_vel_after_stop, -0.1f) << "robot reversed after stopping";
  core::control::LoopStatus st{};
  loop.status(st);
  EXPECT_EQ(st.state, core::safety::State::kBalancing);  // not a fault
  EXPECT_NEAR(st.velocity_mps, 0.0f, 0.1f);
}

TEST(ControlLoop, DeadlineOverrunsTripFaultAndStopWatchdogKicks) {
  sim::SimHal hal;
  Loop loop(hal);
  bool unused = false;
  boot_and_balance(hal, loop, unused);
  const uint32_t kicks_before = hal.watchdog.kicks;
  hal.clock.cycles_per_read = config::kControlBudget_cycles + 1;  // every ISR now overruns
  for (int k = 0; k < 5; ++k) {
    loop.tick();
    hal.advance(config::kControlDt_s);
  }
  core::control::LoopStatus st{};
  loop.status(st);
  EXPECT_EQ(st.state, core::safety::State::kFault);
  EXPECT_NE(st.latched_faults & core::safety::kFaultDeadline, 0u);
  EXPECT_FALSE(hal.motor_left.enabled);
  // Overruns 1 and 2 are warnings (kicked); from the 3rd on the cycle failed: no kick, so the
  // IWDG resets the MCU if this persists.
  EXPECT_EQ(hal.watchdog.kicks, kicks_before + 2u);
  const auto t = loop.timing_stats();
  EXPECT_EQ(t.overruns, 5u);
  EXPECT_EQ(t.exec_max_cycles, config::kControlBudget_cycles + 1);
}

TEST(ControlLoop, NoArmMeansNoMotorsEver) {
  sim::SimHal hal;
  Loop loop(hal);
  for (int k = 0; k < 1500; ++k) {
    hal.hold(0.0f, 0.0f, 0.0f);
    loop.tick();
    ASSERT_FALSE(hal.motor_left.enabled) << k;
    hal.advance(config::kControlDt_s);
  }
}
