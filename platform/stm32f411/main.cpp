// STM32F411 firmware entry point: boot order, the 500 Hz control ISR, and the main loop.
//
// Boot order is safety-relevant (CLAUDE.md sections 6 and 8):
//   1. motor pins driven OFF before anything else
//   2. clocks (refuse to run the control loop if the PLL won't lock), DWT, peripherals
//   3. level offset from flash (may erase a full sector: must happen BEFORE the IWDG starts)
//   4. control loop constructed; IWDG started; control interrupt enabled LAST
// The main loop does only soft work: telemetry, battery ADC, flash persistence, status LED.
#include <cstdint>

#include "config/default_gains.hpp"
#include "config/robot_config.hpp"
#include "core/control/control_loop.hpp"
#include "core/sync/handoff.hpp"
#include "core/telemetry/link.hpp"
#include "platform/stm32f411/board.hpp"
#include "platform/stm32f411/flash_store.hpp"
#include "platform/stm32f411/i2c_dma.hpp"
#include "platform/stm32f411/stm32_hal.hpp"
#include "platform/stm32f411/uart_dma.hpp"
#include "stm32f4xx.h"

namespace {

using Hal = platform::Stm32Hal;
using Loop = core::control::ControlLoop<Hal>;

// Written once in main() before the control interrupt is enabled; only read by the ISR after.
Loop* g_loop = nullptr;

// Wrap-safe "now has reached deadline" for the 32-bit microsecond timebase.
bool due(uint32_t now_us, uint32_t deadline_us) {
  return static_cast<int32_t>(now_us - deadline_us) >= 0;
}

void send(const core::telemetry::FrameBuffer& f, size_t n) {
  if (n > 0) platform::uart::send(f.data(), n);
}

// LED: slow blink idle/armed, solid balancing, fast blink fault.
void update_led(core::safety::State s, uint32_t now_us) {
  const uint32_t ms = now_us / 1000u;
  bool on = false;
  switch (s) {
    case core::safety::State::kBalancing:
#ifdef BENCH_MOTORS_DISABLED
      on = (ms / 125u) % 2u == 0u;  // bench image: 4 Hz blink instead of solid
#else
      on = true;
#endif
      break;
    case core::safety::State::kFault:
      on = (ms / 100u) % 2u == 0u;
      break;
    default:
      on = (ms / 500u) % 2u == 0u;
      break;
  }
  board::led_set(on);
}

[[noreturn]] void main_loop(const Loop& loop, core::telemetry::TelemetryLink<Loop>& link) {
  constexpr auto kStatePeriodUs = static_cast<uint32_t>(1e6f / config::kStateTelemetryRate_hz);
  constexpr auto kTimingPeriodUs = static_cast<uint32_t>(1e6f / config::kTimingTelemetryRate_hz);
  constexpr uint32_t kBatteryPeriodUs = 100'000;  // 10 Hz
  uint32_t now = Hal::Clock::micros();
  uint32_t next_state = now;
  uint32_t next_timing = now;
  uint32_t next_battery = now;
  uint32_t last = now;
  uint64_t uptime_us = 0;
  uint32_t persisted_level_count = 0;
  core::telemetry::FrameBuffer frame{};

  for (;;) {
    // Commands in, replies out.
    uint8_t rx[64];
    const size_t n = platform::uart::read(rx, sizeof rx);
    for (size_t i = 0; i < n; ++i) send(frame, link.on_rx_byte(rx[i], frame));

    now = Hal::Clock::micros();
    uptime_us += now - last;
    last = now;
    if (due(now, next_state)) {
      send(frame, link.make_state(static_cast<uint32_t>(uptime_us / 1000u), frame));
      next_state = now + kStatePeriodUs;
    }
    if (due(now, next_timing)) {
      send(frame, link.make_timing(frame));
      next_timing = now + kTimingPeriodUs;
    }
    if (due(now, next_battery)) {
      platform::battery_cache().store(board::battery_read_v(), std::memory_order_relaxed);
      next_battery = now + kBatteryPeriodUs;
    }

    core::control::LoopStatus st{};
    if (loop.status(st)) {
      // Persist a new CALIBRATE_LEVEL result. Only in IDLE: programming flash briefly stalls
      // instruction fetch, which must never happen while balancing.
      if (st.level_cal_count != persisted_level_count && st.state == core::safety::State::kIdle) {
        platform::flash_store::save_level_offset(st.level_offset_rad);
        persisted_level_count = st.level_cal_count;
      }
      update_led(st.state, now);
    }
    platform::uart::pump();
  }
}

}  // namespace

extern "C" void TIM2_IRQHandler() {
  if ((TIM2->SR & TIM_SR_CC1IF) == 0u) return;
  TIM2->SR = ~TIM_SR_CC1IF;
  uint32_t next = TIM2->CCR1 + board::kControlPeriodTicks;  // drift-free period
  // If a whole period was ever missed, re-arm from "now" instead of waiting for the 32-bit
  // counter to wrap (71 min). The deadline monitor reports the missed period.
  if (static_cast<int32_t>(next - TIM2->CNT) <= 0) next = TIM2->CNT + board::kControlPeriodTicks;
  TIM2->CCR1 = next;
  g_loop->tick();
}

int main() {
  board::motors_safe_early();  // 1. before anything else
  if (board::clock_init() == board::ClockSource::kFailed) {
    for (;;) {  // no trustworthy clock: never start the control loop (motors stay off)
    }
  }
  board::dwt_init();
  board::led_init();
  board::timebase_init();
#ifndef BENCH_MOTORS_DISABLED
  board::pwm_init();  // bench image: PWM never initialised, PA8/PA9 stay plain GPIO driven low
#endif
  board::encoders_init();
  board::adc_init();
  platform::uart::init();
  platform::i2c::init();

  const float level_offset = platform::flash_store::load_level_offset();  // 3. before IWDG
  platform::battery_cache().store(board::battery_read_v(), std::memory_order_relaxed);

  static Hal hal;
  Hal::Imu::init();  // on failure no samples arrive: the loop never leaves CALIBRATING
  static Loop loop(hal, config::kDefaultGains, level_offset);
  static core::telemetry::TelemetryLink<Loop> link(loop);
  g_loop = &loop;

  board::iwdg_start();          // 4. from here a stalled control loop resets the MCU
  board::control_tick_start();  //    and the 500 Hz control ISR runs
  main_loop(loop, link);
}
