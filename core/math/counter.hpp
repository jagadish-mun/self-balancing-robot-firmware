#pragma once
// Extends a 16-bit hardware counter (TIM3/TIM4 encoder mode) to a free-running 32-bit count.
// Correct as long as update() runs before the counter moves 32767 counts (at 100 Hz that is
// ~3.3 M counts/s; the wheels reach ~7 k counts/s). The 32-bit result wraps like the HAL
// contract says; core computes velocity from unsigned differences, so wrap is harmless.
#include <cstdint>

namespace core::math {

class CounterExtender16 {
 public:
  void reset(uint16_t raw) { last_ = raw; }

  int32_t update(uint16_t raw) {
    const auto delta = static_cast<int16_t>(static_cast<uint16_t>(raw - last_));
    last_ = raw;
    acc_ += static_cast<uint32_t>(static_cast<int32_t>(delta));  // modular: no signed overflow
    return static_cast<int32_t>(acc_);
  }

 private:
  uint16_t last_ = 0;
  uint32_t acc_ = 0;
};

}  // namespace core::math
