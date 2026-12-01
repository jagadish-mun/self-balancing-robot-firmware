// Stm32Hal data and the IMU pipeline (CLAUDE.md section 6, preferred IMU strategy):
//   MPU-6050 INT (EXTI0) -> I2C1 DMA burst of 14 bytes -> parse -> DoubleBuffer -> control ISR.
// Everything below runs at NVIC priority 1 except Imu::init() (main, before the control tick).
#include "platform/stm32f411/stm32_hal.hpp"

#include <array>
#include <atomic>
#include <cstring>

#include "core/sync/handoff.hpp"
#include "drivers/mpu6050.hpp"
#include "platform/stm32f411/i2c_dma.hpp"
#include "stm32f4xx.h"

namespace platform {

namespace m = drivers::mpu6050;

core::sync::DoubleBuffer<hal::ImuSample>& imu_mailbox() {
  static core::sync::DoubleBuffer<hal::ImuSample> box(hal::ImuSample{});
  return box;
}

std::atomic<float>& battery_cache() {
  static std::atomic<float> v{0.0f};
  return v;
}

namespace {

core::sync::Seqlock<ImuDebug>& debug_lock() {
  static core::sync::Seqlock<ImuDebug> lock;
  return lock;
}

m::InitReport g_report{m::InitResult::kNoResponse, 0};
uint32_t g_samples = 0;  // priority-1 ISR only

// Init-time bus for the driver: polled I2C plus a TIM2-based delay (timebase already running).
struct InitBus {
  static bool write_reg(uint8_t addr, uint8_t reg, uint8_t value) {
    return i2c::write_reg(addr, reg, value);
  }
  static bool read_reg(uint8_t addr, uint8_t reg, uint8_t& value) {
    return i2c::read_reg(addr, reg, value);
  }
  static void delay_ms(uint32_t ms) {
    const uint32_t start = TIM2->CNT;
    while (TIM2->CNT - start < ms * 1000u) {
    }
  }
};

void on_burst_done(bool ok, const uint8_t* data, uint8_t len) {
  if (!ok || len != m::kBurstLen) return;  // a missing sample shows up as "stale" -> invalid
  m::Burst raw{};
  std::memcpy(raw.data(), data, raw.size());
  const hal::ImuSample s = m::parse(raw, TIM2->CNT);
  imu_mailbox().write(s);  // -> control ISR (priority 0 preempts us: DoubleBuffer is safe)
  ++g_samples;
  debug_lock().write({s, m::temperature_c(raw), g_samples});  // -> main loop
}

void on_data_ready() {
  i2c::start_burst_read(m::kAddress, m::reg::kAccelXoutH, m::kBurstLen, on_burst_done);
}

}  // namespace

bool Stm32Hal::Imu::init() {
  InitBus bus;
  g_report = m::init(bus);
  if (g_report.result != m::InitResult::kOk) return false;
  i2c::enable_data_ready_irq(on_data_ready);
  return true;
}

bool imu_debug(ImuDebug& out) { return debug_lock().read(out); }

m::InitReport imu_init_report() { return g_report; }

}  // namespace platform
