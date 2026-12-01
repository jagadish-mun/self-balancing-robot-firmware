#include "platform/stm32f411/flash_store.hpp"

#include <cstddef>
#include <cstdint>

#include "core/storage/record_log.hpp"
#include "platform/stm32f411/board.hpp"
#include "stm32f4xx.h"

namespace platform::flash_store {

namespace {

constexpr size_t kSlots = board::kStoreBytes / 8u;  // 2 words per record
size_t g_next_free = 0;

volatile uint32_t* region() {
  // NOLINTNEXTLINE(performance-no-int-to-ptr): memory-mapped flash
  return reinterpret_cast<volatile uint32_t*>(board::kStoreAddr);
}

bool wait_not_busy(uint32_t max_iterations) {
  for (uint32_t i = 0; i < max_iterations; ++i) {
    if ((FLASH->SR & FLASH_SR_BSY) == 0u) return true;
  }
  return false;
}

constexpr uint32_t kErrors =
    FLASH_SR_PGSERR | FLASH_SR_PGPERR | FLASH_SR_PGAERR | FLASH_SR_WRPERR | FLASH_SR_OPERR;

void unlock() {
  if ((FLASH->CR & FLASH_CR_LOCK) != 0u) {
    FLASH->KEYR = 0x45670123u;
    FLASH->KEYR = 0xCDEF89ABu;
  }
  FLASH->SR = kErrors | FLASH_SR_EOP;  // clear stale flags (write 1 to clear)
}

void lock() { FLASH->CR |= FLASH_CR_LOCK; }

bool program_word(size_t word_index, uint32_t value) {
  FLASH->CR = FLASH_CR_PSIZE_1 | FLASH_CR_PG;  // x32 parallelism (needs VDD 2.7-3.6 V)
  region()[word_index] = value;
  __DSB();
  const bool ok = wait_not_busy(100'000) && (FLASH->SR & kErrors) == 0u;
  FLASH->CR &= ~FLASH_CR_PG;
  return ok && region()[word_index] == value;  // verify
}

bool write_record(size_t slot, float v) {
  unlock();
  // Value first, tag last: a power cut in between leaves an untagged (ignored) slot.
  const bool ok = program_word(2 * slot, core::storage::float_bits(v)) &&
                  program_word(2 * slot + 1, core::storage::kLevelTag);
  lock();
  return ok;
}

bool erase_sector() {
  unlock();
  FLASH->CR = FLASH_CR_PSIZE_1 | FLASH_CR_SER | (board::kStoreSector << FLASH_CR_SNB_Pos);
  FLASH->CR |= FLASH_CR_STRT;
  const bool ok = wait_not_busy(400'000'000u) && (FLASH->SR & kErrors) == 0u;  // up to ~4 s
  FLASH->CR &= ~FLASH_CR_SER;
  lock();
  return ok;
}

}  // namespace

float load_level_offset() {
  const core::storage::LogScan scan = core::storage::scan_log(region(), kSlots);
  g_next_free = scan.next_free;
  if (scan.full(kSlots)) {
    if (!erase_sector()) return scan.has_value ? scan.value : 0.0f;
    g_next_free = 0;
    if (scan.has_value && write_record(0, scan.value)) g_next_free = 1;
  }
  return scan.has_value ? scan.value : 0.0f;
}

bool save_level_offset(float offset_rad) {
  if (g_next_free >= kSlots) return false;  // full: compacted at next boot
  const size_t slot = g_next_free++;        // consumed even on failure (slot may be torn)
  return write_record(slot, offset_rad);
}

}  // namespace platform::flash_store
