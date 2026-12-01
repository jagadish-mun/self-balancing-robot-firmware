#include "core/timing/deadline_monitor.hpp"

#include <algorithm>

namespace core::timing {

void DeadlineMonitor::begin(uint32_t now_cycles) {
  if (has_prev_) {
    const uint32_t interarrival = now_cycles - prev_entry_cycles_;
    const uint32_t period = params_.period_cycles;
    const uint32_t jitter = interarrival > period ? interarrival - period : period - interarrival;
    stats_.max_jitter_cycles = std::max(stats_.max_jitter_cycles, jitter);
    if (interarrival > period + period / 2u) {  // > 1.5 x period
      ++stats_.missed_periods;
      missed_pending_ = true;
    }
  }
  prev_entry_cycles_ = now_cycles;
  entry_cycles_ = now_cycles;
  has_prev_ = true;
}

DeadlineVerdict DeadlineMonitor::end(uint32_t now_cycles, bool balancing) {
  const uint32_t exec = now_cycles - entry_cycles_;
  ++stats_.ticks;
  exec_sum_cycles_ += exec;
  stats_.exec_min_cycles = std::min(stats_.exec_min_cycles, exec);
  stats_.exec_max_cycles = std::max(stats_.exec_max_cycles, exec);

  const bool overrun = exec > params_.budget_cycles;
  if (overrun) {
    ++stats_.overruns;
    ++stats_.consecutive_overruns;
  } else {
    stats_.consecutive_overruns = 0;
  }

  const bool missed = missed_pending_;
  missed_pending_ = false;

  if (stats_.consecutive_overruns >= params_.overrun_fault_count || (missed && balancing)) {
    return DeadlineVerdict::kFault;
  }
  return (overrun || missed) ? DeadlineVerdict::kWarning : DeadlineVerdict::kOk;
}

TimingStats DeadlineMonitor::stats() const {
  TimingStats s = stats_;
  s.exec_mean_cycles = s.ticks != 0 ? static_cast<uint32_t>(exec_sum_cycles_ / s.ticks) : 0u;
  if (s.ticks == 0) s.exec_min_cycles = 0;
  return s;
}

void DeadlineMonitor::reset_stats() {
  const uint32_t consecutive = stats_.consecutive_overruns;  // escalation state survives
  stats_ = {0, UINT32_MAX, 0, 0, 0, 0, 0, consecutive};
  exec_sum_cycles_ = 0;
}

}  // namespace core::timing
