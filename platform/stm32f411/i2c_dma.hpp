#pragma once
// I2C1 master for the IMU (CLAUDE.md section 6, preferred strategy): the IMU data-ready
// interrupt starts a DMA burst read; the DMA-complete callback publishes the sample. The control
// ISR never touches the bus.
//
// Contexts: init(), write_reg(), read_reg() are init-time only (polled, bounded timeouts) and
// must run before the control tick starts. start_burst_read() and the callbacks run at NVIC
// priority 1 (EXTI0 / I2C1 / DMA1 Stream0), all the same priority, so they never preempt each
// other; the control ISR (priority 0) preempts all of them.
#include <cstdint>

namespace platform::i2c {

inline constexpr uint8_t kMaxBurst = 32;
using DoneFn = void (*)(bool ok, const uint8_t* data, uint8_t len);

void init();  // 400 kHz fast mode; recovers a bus left stuck by a reset mid-transfer

bool write_reg(uint8_t addr7, uint8_t reg, uint8_t value);
bool read_reg(uint8_t addr7, uint8_t reg, uint8_t& value);

// Starts START, addr+W, reg, re-START, addr+R, DMA len bytes, STOP. Returns false if a transfer
// is still in flight; three refusals in a row abort it and reset the peripheral.
bool start_burst_read(uint8_t addr7, uint8_t reg, uint8_t len, DoneFn done);

// Data-ready line (PB0 / EXTI0, rising edge). `on_ready` runs at priority 1.
void enable_data_ready_irq(void (*on_ready)());

uint32_t error_count();

}  // namespace platform::i2c
