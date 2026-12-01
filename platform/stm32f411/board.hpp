#pragma once
// Black Pill STM32F411CEU6 board support (CLAUDE.md sections 2 and 6).
//
// PIN MAP (PLACEHOLDER: must match your wiring; change it here and only here):
//   Function             Pin       Peripheral
//   Motor L PWM (PWMA)   PA8       TIM1_CH1 AF1, 20 kHz
//   Motor R PWM (PWMB)   PA9       TIM1_CH2 AF1
//   Motor L dir          PB12 AIN1, PB13 AIN2
//   Motor R dir          PB14 BIN1, PB15 BIN2
//   TB6612 STBY          PA10      GPIO; low = driver in standby (outputs off)
//   Encoder L A/B        PA6/PA7   TIM3 encoder mode AF2
//   Encoder R A/B        PB6/PB7   TIM4 encoder mode AF2
//   IMU I2C1 SCL/SDA     PB8/PB9   AF4 open-drain, 400 kHz; DMA1 Stream0 Ch1 (RX)
//   IMU INT (data-ready) PB0       EXTI0, rising edge
//   Telemetry USART2     PA2 TX / PA3 RX  AF7, 921600 8N1; DMA1 Stream6 Ch4 TX, Stream5 Ch4 RX
//   Battery sense        PA4       ADC1_IN4 through a resistor divider
//   Status LED           PC13      active low
//
// Timebase: TIM2 (32-bit) free-running at 1 MHz is micros(); its CC1 compare raises the 500 Hz
// control interrupt (no SysTick). DWT->CYCCNT is the cycle counter for the deadline monitor.
// Interrupt priorities: TIM2 control tick 0 (highest); IMU path (EXTI0, I2C1, DMA1 Stream0) 1.
// UART is DMA-only and polled from the main loop (no UART interrupts).
#include <cstdint>

#include "config/robot_config.hpp"

namespace board {

inline constexpr uint32_t kHseHz = 25'000'000;  // Black Pill crystal
inline constexpr uint32_t kSysClkHz = 100'000'000;
inline constexpr uint32_t kApb1Hz = kSysClkHz / 2;  // 50 MHz max on APB1
inline constexpr uint32_t kApb2Hz = kSysClkHz;
inline constexpr uint32_t kTimebaseHz = 1'000'000;
inline constexpr uint32_t kControlPeriodTicks =
    kTimebaseHz / static_cast<uint32_t>(config::kControlRate_hz);
static_assert(kSysClkHz == config::kCpu_hz, "deadline budget assumes this clock");
static_assert(kSysClkHz / config::kPwmFrequency_hz == config::kPwmSteps, "PWM resolution");

// Battery divider (PLACEHOLDER: 100k over 22k) and ADC reference.
inline constexpr float kBatteryDividerRatio = (100.0f + 22.0f) / 22.0f;
inline constexpr float kAdcVref_v = 3.3f;

// Flash sector 7 (128 KB at 0x08060000) holds the level-offset log; the linker script keeps
// code out of it.
inline constexpr uint32_t kStoreAddr = 0x08060000u;
inline constexpr uint32_t kStoreBytes = 128u * 1024u;
inline constexpr uint32_t kStoreSector = 7;

void motors_safe_early();  // FIRST thing in main: every motor pin driven to OFF
void motors_off_raw();     // fault handlers: force OFF with raw register writes only
enum class ClockSource : uint8_t { kHse, kHsi, kFailed };
ClockSource clock_init();  // 100 MHz from HSE, or from HSI if the crystal won't start
void dwt_init();
void timebase_init();       // TIM2 free-running at 1 MHz; control interrupt configured, not enabled
void control_tick_start();  // enable the 500 Hz control interrupt (call last)
void pwm_init();
void encoders_init();
void adc_init();
float battery_read_v();  // main context only; bounded wait; NaN if the ADC never finishes
void iwdg_start();       // ~20 ms; cannot be stopped once started
void led_init();
void led_set(bool on);

}  // namespace board
