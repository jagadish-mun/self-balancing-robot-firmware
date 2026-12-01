#pragma once
// Append-only log of one float in erased flash (the level offset, CLAUDE.md 7.1).
//
// Why a log: erasing an STM32F4 sector takes 0.5-2 s, far longer than the 20 ms IWDG, so the
// firmware must never erase while the watchdog runs. Instead each new value is programmed into
// the next erased slot (a few us). Only when the sector is full is it erased -- at boot, before
// the IWDG starts -- and the latest value rewritten.
//
// Slot = 2 words: [0] float bits, [1] tag. Erased flash reads 0xFFFFFFFF. The value word is
// programmed first and the tag last, so a power cut mid-write leaves a slot without a valid tag:
// it is skipped (never "free" again, since programming can only clear bits).
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace core::storage {

inline constexpr uint32_t kErasedWord = 0xFFFFFFFFu;
inline constexpr uint32_t kLevelTag = 0x4C564C31u;  // "LVL1"

struct LogScan {
  bool has_value = false;
  float value = 0.0f;
  size_t next_free = 0;  // first slot after the last used one; == slots when full
  [[nodiscard]] bool full(size_t slots) const { return next_free >= slots; }
};

// words: the region (2 * slots words). O(slots), bounded; called once at boot.
inline LogScan scan_log(const volatile uint32_t* words, size_t slots, uint32_t tag = kLevelTag) {
  LogScan r;
  for (size_t i = 0; i < slots; ++i) {
    const uint32_t value_bits = words[2 * i];
    const uint32_t slot_tag = words[2 * i + 1];
    if (value_bits == kErasedWord && slot_tag == kErasedWord) continue;  // free
    r.next_free = i + 1;  // used (valid or torn): never write here again
    if (slot_tag == tag) {
      float v = 0.0f;
      std::memcpy(&v, &value_bits, sizeof v);
      r.has_value = true;
      r.value = v;
    }
  }
  return r;
}

inline uint32_t float_bits(float v) {
  uint32_t b = 0;
  std::memcpy(&b, &v, sizeof b);
  return b;
}

}  // namespace core::storage
