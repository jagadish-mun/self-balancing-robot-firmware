#pragma once
// ISR <-> main-context hand-off primitives (CLAUDE.md section 3: no naked shared globals).
// Both assume the single-core Cortex-M model: an ISR preempts the main loop, never the reverse.
#include <array>
#include <atomic>
#include <cstdint>
#include <type_traits>

namespace core::sync {

// Lower-priority context writes, higher-priority ISR reads: main loop -> control ISR (gains,
// drive commands), or I2C-DMA ISR -> control ISR (IMU samples). The writer only ever writes the
// slot that is NOT published; the reader only reads the published one. Safe because the reader
// (ISR) preempts the writer and the writer never preempts the reader. Call consume() once at the
// start of a tick, so a value never changes mid-computation.
template <typename T>
class DoubleBuffer {
 public:
  explicit DoubleBuffer(const T& initial) : slots_{initial, initial} {}

  void write(const T& value) {
    const auto w = static_cast<uint8_t>(1u - published_.load(std::memory_order_relaxed));
    slots_[w] = value;
    published_.store(w, std::memory_order_release);
    pending_.store(true, std::memory_order_release);
  }

  // Returns true and copies the newest value if one was written since the last consume().
  bool consume(T& out) {
    if (!pending_.exchange(false, std::memory_order_acquire)) return false;
    out = slots_[published_.load(std::memory_order_acquire)];
    return true;
  }

 private:
  std::array<T, 2> slots_;
  std::atomic<uint8_t> published_{0};
  std::atomic<bool> pending_{false};
};

// Seqlock: ISR writes (never blocks), main loop reads and retries if a write intervened.
// Used for status/telemetry snapshots (control ISR -> main loop).
// Note: the plain copy of `data_` is formally a data race under the C++ memory model; on a
// single-core MCU where the writer is an ISR this pattern is the standard, documented choice.
template <typename T>
class Seqlock {
  static_assert(std::is_trivially_copyable_v<T>, "Seqlock payload must be trivially copyable");

 public:
  static constexpr int kMaxReadTries = 4;  // bounded: a reader never spins forever

  void write(const T& value) {
    const uint32_t s = seq_.load(std::memory_order_relaxed);
    seq_.store(s + 1u, std::memory_order_relaxed);  // odd: write in progress
    std::atomic_thread_fence(std::memory_order_release);
    data_ = value;
    seq_.store(s + 2u, std::memory_order_release);
  }

  // Returns false if every try overlapped a write (out is then unspecified).
  bool read(T& out) const {
    for (int i = 0; i < kMaxReadTries; ++i) {
      const uint32_t s1 = seq_.load(std::memory_order_acquire);
      if ((s1 & 1u) != 0u) continue;
      out = data_;
      std::atomic_thread_fence(std::memory_order_acquire);
      if (seq_.load(std::memory_order_relaxed) == s1) return true;
    }
    return false;
  }

  [[nodiscard]] uint32_t sequence() const { return seq_.load(std::memory_order_acquire); }

 private:
  std::atomic<uint32_t> seq_{0};
  T data_{};
};

}  // namespace core::sync
