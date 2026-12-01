#pragma once
// Double-buffered transmit queue for UART DMA (CLAUDE.md section 9: "TX uses DMA from a double
// buffer, never blocking"). Main context only: frames are appended to the fill buffer while the
// DMA sends the other one. Nothing ever waits: a frame that does not fit is dropped and counted.
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace core::telemetry {

template <size_t N>
class TxQueue {
 public:
  // Appends a whole frame (never a partial one). Returns false and counts a drop if it won't fit.
  bool push(const uint8_t* data, size_t n) {
    if (n > N - fill_len_) {
      ++dropped_;
      return false;
    }
    std::memcpy(&buf_[fill_][fill_len_], data, n);
    fill_len_ += n;
    return true;
  }

  // If the DMA is idle and there is data, swaps buffers and returns the one to send.
  bool take(const uint8_t*& data, size_t& n) {
    if (busy_ || fill_len_ == 0) return false;
    data = buf_[fill_].data();
    n = fill_len_;
    fill_ ^= 1u;
    fill_len_ = 0;
    busy_ = true;
    return true;
  }

  // Call when the DMA transfer handed out by take() has completed.
  void on_sent() { busy_ = false; }

  [[nodiscard]] bool busy() const { return busy_; }
  [[nodiscard]] uint32_t dropped() const { return dropped_; }

 private:
  std::array<std::array<uint8_t, N>, 2> buf_{};
  uint8_t fill_ = 0;
  size_t fill_len_ = 0;
  bool busy_ = false;
  uint32_t dropped_ = 0;
};

}  // namespace core::telemetry
