// Heap trap and fault handlers (CLAUDE.md sections 3 and 8).
#include <cstddef>

#include "platform/stm32f411/board.hpp"

extern "C" {

// No dynamic allocation after init -- or ever: malloc/new reach _sbrk, which stops here loudly
// (breakpoint under a debugger; otherwise a HardFault -> motors off -> IWDG reset).
void* _sbrk(ptrdiff_t /*increment*/) {
  board::motors_off_raw();
  __asm volatile("bkpt #0");
  for (;;) {
  }
}

// -nostartfiles: __libc_init_array (called by the ST startup) still calls these hooks.
void _init() {}
void _fini() {}

// Any CPU fault: force the motor driver off with raw register writes, then wait for the IWDG
// to reset the MCU (the reset path re-initialises motor pins to OFF first).
}  // extern "C"

namespace {
[[noreturn]] void fault_trap() {
  board::motors_off_raw();
  for (;;) {
  }
}
}  // namespace

extern "C" {

void NMI_Handler() { fault_trap(); }
void HardFault_Handler() { fault_trap(); }
void MemManage_Handler() { fault_trap(); }
void BusFault_Handler() { fault_trap(); }
void UsageFault_Handler() { fault_trap(); }

}  // extern "C"
