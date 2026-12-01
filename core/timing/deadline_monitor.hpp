#pragma once
// Control-ISR execution time and period monitor (CLAUDE.md section 6).
// Fed raw cycle counts (DWT->CYCCNT on target, a fake clock in tests). All arithmetic is
// unsigned modular, so the 32-bit counter wrapping (every ~43 s at 100 MHz) is harmless.
#include <cstdint>

#include "config/robot_config.hpp"

namespace core::timing {

enum class DeadlineVerdict : uint8_t {
  kOk,
  kWarning,  // single overrun, or a missed period while not balancing: report in telemetry
  kFault,    // N consecutive overruns, or a missed period while balancing: motors off
};

struct TimingStats {
  uint32_t ticks;
  uint32_t exec_min_cycles;
  uint32_t exec_max_cycles;
  uint32_t exec_mean_cycles;
  uint32_t max_jitter_cycles;  // max |inter-arrival - period|
  uint32_t overruns;
  uint32_t missed_periods;
  uint32_t consecutive_overruns;
};

class DeadlineMonitor {
 public:
  struct Params {
    uint32_t period_cycles = config::kControlPeriod_cycles;
    uint32_t budget_cycles = config::kControlBudget_cycles;
    uint32_t overrun_fault_count = config::kOverrunFaultCount;
  };

  DeadlineMonitor() = default;
  explicit DeadlineMonitor(const Params& params) : params_(params) {}

  void begin(uint32_t now_cycles);                           // first thing in the ISR
  DeadlineVerdict end(uint32_t now_cycles, bool balancing);  // last thing in the ISR

  // Computes the mean here (64-bit divide) so the ISR path stays cheap. Call from telemetry.
  [[nodiscard]] TimingStats stats() const;
  void reset_stats();

 private:
  Params params_{};
  uint32_t entry_cycles_ = 0;
  uint32_t prev_entry_cycles_ = 0;
  bool has_prev_ = false;
  bool missed_pending_ = false;
  uint64_t exec_sum_cycles_ = 0;
  TimingStats stats_{0, UINT32_MAX, 0, 0, 0, 0, 0, 0};
};

}  // namespace core::timing
