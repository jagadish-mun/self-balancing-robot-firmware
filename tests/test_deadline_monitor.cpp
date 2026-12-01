#include <gtest/gtest.h>

#include "core/timing/deadline_monitor.hpp"

using core::timing::DeadlineMonitor;
using core::timing::DeadlineVerdict;

namespace {
constexpr uint32_t kPeriod = config::kControlPeriod_cycles;  // 200'000
constexpr uint32_t kBudget = config::kControlBudget_cycles;  // 40'000

// Fake DWT cycle counter. tick() simulates one ISR of `exec` cycles, then advances to the next
// arrival `gap` cycles after this one started.
struct FakeClock {
  uint32_t now = 0;
  DeadlineVerdict tick(DeadlineMonitor& m, uint32_t exec, uint32_t gap = kPeriod,
                       bool balancing = true) {
    m.begin(now);
    const DeadlineVerdict v = m.end(now + exec, balancing);
    now += gap;
    return v;
  }
};
}  // namespace

TEST(DeadlineMonitor, BudgetMatchesSpec) {
  EXPECT_EQ(kBudget, 40'000u);   // 400 us at 100 MHz
  EXPECT_EQ(kPeriod, 200'000u);  // 2 ms
}

TEST(DeadlineMonitor, ExecStatsMinMaxMean) {
  DeadlineMonitor m;
  FakeClock clk;
  for (const uint32_t exec : {10'000u, 30'000u, 20'000u}) {
    EXPECT_EQ(clk.tick(m, exec), DeadlineVerdict::kOk);
  }
  const auto s = m.stats();
  EXPECT_EQ(s.ticks, 3u);
  EXPECT_EQ(s.exec_min_cycles, 10'000u);
  EXPECT_EQ(s.exec_max_cycles, 30'000u);
  EXPECT_EQ(s.exec_mean_cycles, 20'000u);
  EXPECT_EQ(s.overruns, 0u);
}

TEST(DeadlineMonitor, EmptyStatsAreZero) {
  const DeadlineMonitor m;
  const auto s = m.stats();
  EXPECT_EQ(s.ticks, 0u);
  EXPECT_EQ(s.exec_min_cycles, 0u);
  EXPECT_EQ(s.exec_mean_cycles, 0u);
}

TEST(DeadlineMonitor, MaxJitterBothDirections) {
  DeadlineMonitor m;
  FakeClock clk;
  clk.tick(m, 1000, kPeriod + 500);   // next arrives 500 late
  clk.tick(m, 1000, kPeriod - 1200);  // next arrives 1200 early
  clk.tick(m, 1000);
  EXPECT_EQ(m.stats().max_jitter_cycles, 1200u);
}

TEST(DeadlineMonitor, SingleOverrunIsWarning) {
  DeadlineMonitor m;
  FakeClock clk;
  EXPECT_EQ(clk.tick(m, kBudget), DeadlineVerdict::kOk);  // exactly at budget is fine
  EXPECT_EQ(clk.tick(m, kBudget + 1), DeadlineVerdict::kWarning);
  EXPECT_EQ(m.stats().overruns, 1u);
}

TEST(DeadlineMonitor, ConsecutiveOverrunsEscalateToFault) {
  DeadlineMonitor m;
  FakeClock clk;
  EXPECT_EQ(clk.tick(m, kBudget + 1), DeadlineVerdict::kWarning);
  EXPECT_EQ(clk.tick(m, kBudget + 1), DeadlineVerdict::kWarning);
  EXPECT_EQ(clk.tick(m, kBudget + 1), DeadlineVerdict::kFault);  // 3rd in a row
  EXPECT_EQ(m.stats().consecutive_overruns, 3u);
}

TEST(DeadlineMonitor, GoodCycleResetsConsecutiveCount) {
  DeadlineMonitor m;
  FakeClock clk;
  clk.tick(m, kBudget + 1);
  clk.tick(m, kBudget + 1);
  EXPECT_EQ(clk.tick(m, 1000), DeadlineVerdict::kOk);
  EXPECT_EQ(clk.tick(m, kBudget + 1), DeadlineVerdict::kWarning);  // count restarted
  EXPECT_EQ(clk.tick(m, kBudget + 1), DeadlineVerdict::kWarning);
  EXPECT_EQ(m.stats().overruns, 4u);
}

TEST(DeadlineMonitor, ConsecutiveOverrunsFaultEvenWhenNotBalancing) {
  DeadlineMonitor m;
  FakeClock clk;
  clk.tick(m, kBudget + 1, kPeriod, false);
  clk.tick(m, kBudget + 1, kPeriod, false);
  EXPECT_EQ(clk.tick(m, kBudget + 1, kPeriod, false), DeadlineVerdict::kFault);
}

TEST(DeadlineMonitor, MissedPeriodWhileBalancingIsFault) {
  DeadlineMonitor m;
  FakeClock clk;
  clk.tick(m, 1000, kPeriod * 3 / 2);  // next arrival exactly 1.5x later: not missed
  EXPECT_EQ(clk.tick(m, 1000, kPeriod * 3 / 2 + 1), DeadlineVerdict::kOk);
  EXPECT_EQ(m.stats().missed_periods, 0u);
  EXPECT_EQ(clk.tick(m, 1000), DeadlineVerdict::kFault);  // arrived > 1.5x period after previous
  EXPECT_EQ(m.stats().missed_periods, 1u);
  EXPECT_EQ(clk.tick(m, 1000), DeadlineVerdict::kOk);  // one-shot, not sticky
}

TEST(DeadlineMonitor, MissedPeriodWhileNotBalancingIsWarning) {
  DeadlineMonitor m;
  FakeClock clk;
  clk.tick(m, 1000, kPeriod * 2, false);
  EXPECT_EQ(clk.tick(m, 1000, kPeriod, false), DeadlineVerdict::kWarning);
  EXPECT_EQ(m.stats().missed_periods, 1u);
}

TEST(DeadlineMonitor, FirstTickNeverMissed) {
  DeadlineMonitor m;
  FakeClock clk;
  clk.now = 123'456'789;  // arbitrary counter value at boot
  EXPECT_EQ(clk.tick(m, 1000), DeadlineVerdict::kOk);
  EXPECT_EQ(m.stats().missed_periods, 0u);
}

TEST(DeadlineMonitor, CycleCounterWrapIsHandled) {
  DeadlineMonitor m;
  FakeClock clk;
  clk.now = UINT32_MAX - 5'000;  // ISR entry just before the wrap, exit just after
  EXPECT_EQ(clk.tick(m, 10'000), DeadlineVerdict::kOk);
  EXPECT_EQ(clk.tick(m, 10'000), DeadlineVerdict::kOk);  // inter-arrival spans the wrap
  const auto s = m.stats();
  EXPECT_EQ(s.exec_max_cycles, 10'000u);
  EXPECT_EQ(s.max_jitter_cycles, 0u);
  EXPECT_EQ(s.missed_periods, 0u);
}

TEST(DeadlineMonitor, ResetStatsKeepsEscalationState) {
  DeadlineMonitor m;
  FakeClock clk;
  clk.tick(m, kBudget + 1);
  clk.tick(m, kBudget + 1);
  m.reset_stats();  // e.g. telemetry asks for fresh stats
  EXPECT_EQ(m.stats().overruns, 0u);
  EXPECT_EQ(clk.tick(m, kBudget + 1), DeadlineVerdict::kFault);  // still the 3rd in a row
}
