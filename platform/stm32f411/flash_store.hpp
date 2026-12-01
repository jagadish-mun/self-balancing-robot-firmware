#pragma once
// Level-offset persistence in flash sector 7, using the append-only log of
// core/storage/record_log.hpp (no erase while the IWDG runs).
namespace platform::flash_store {

// Boot only, BEFORE the IWDG starts: returns the stored offset (0 if none). If the sector is
// full it is erased here (0.5-2 s) and the latest value rewritten.
float load_level_offset();

// Main context, robot in IDLE: programs one record (two words, ~tens of us; CPU fetches from
// flash stall meanwhile, so never call this while balancing). Returns false on failure or full.
bool save_level_offset(float offset_rad);

}  // namespace platform::flash_store
