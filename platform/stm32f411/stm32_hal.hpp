#pragma once
// STM32F411 implementation of the hal/hal.hpp member contract, used as
// core::control::ControlLoop<platform::Stm32Hal>. Everything here runs in the control ISR.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>

#include "config/robot_config.hpp"
#include "core/math/counter.hpp"
#include "core/sync/handoff.hpp"
#include "drivers/mpu6050.hpp"
#include "hal/hal.hpp"
#include "stm32f4xx.h"

namespace platform {

// IMU sample hand-off: the IMU driver's I2C-DMA completion (priority 1) writes, the control ISR
// (priority 0) reads. DoubleBuffer is safe exactly because the reader preempts the writer.
core::sync::DoubleBuffer<hal::ImuSample>& imu_mailbox();

// Battery voltage: the main loop writes at 10 Hz, the control ISR reads (32-bit atomic).
std::atomic<float>& battery_cache();

// IMU diagnostics for the main loop (telemetry / bring-up): the latest sample plus counters.
// Written by the I2C-DMA completion (priority 1), read by the main loop -> Seqlock.
struct ImuDebug {
  hal::ImuSample sample;
  float temp_c;
  uint32_t sample_count;
};
bool imu_debug(ImuDebug& out);
drivers::mpu6050::InitReport imu_init_report();

struct Stm32Hal {
  struct Imu {
    hal::ImuSample last{};
    // MPU-6050 init (blocking, before the control tick) + data-ready -> DMA burst pipeline.
    // On failure returns false and no samples ever arrive.
    static bool init();
    // A sample is only valid if a NEW one arrived since the previous tick (IMU ODR 1 kHz vs
    // 500 Hz control): a stalled I2C/DMA path shows up as invalid samples -> FAULT after > 3.
    bool read(hal::ImuSample& out) {
      const bool fresh = imu_mailbox().consume(last);
      out = last;
      out.valid = fresh && last.valid;
      return out.valid;
    }
  };

  struct Motor {
    static constexpr float kMaxCount = static_cast<float>(config::kPwmSteps - 1u);
    volatile uint32_t* ccr;  // TIM1->CCRx
    GPIO_TypeDef* dir_port;  // TB6612 IN1/IN2 port
    uint32_t in1;            // pin masks
    uint32_t in2;

    // Not const: these write hardware registers through the pointers.
    void set_duty(float duty) {  // NOLINT(readability-make-member-function-const)
#ifdef BENCH_MOTORS_DISABLED
      // Bench image (step 9): the whole control path runs, but the driver outputs stay OFF
      // whatever the controller commands. The commanded duty still reaches STATE telemetry.
      (void)duty;
      disable();
#else
      const float d = std::isnan(duty) ? 0.0f : std::clamp(duty, -1.0f, 1.0f);
      // +0.5f then truncate rounds correctly here because the value is never negative.
      // NOLINTNEXTLINE(bugprone-incorrect-roundings)
      const auto counts = static_cast<uint32_t>(std::fabs(d) * kMaxCount + 0.5f);
      dir_port->BSRR = d >= 0.0f ? (in1 | (in2 << 16u)) : (in2 | (in1 << 16u));
      *ccr = counts;
      GPIOA->BSRR = GPIO_BSRR_BS10;  // TB6612 STBY high: driver active
#endif
    }
    void disable() {  // NOLINT(readability-make-member-function-const)
      *ccr = 0;
      dir_port->BSRR = (in1 | in2) << 16u;  // IN1 = IN2 = low: outputs off (coast)
      GPIOA->BSRR = GPIO_BSRR_BR10;         // STBY low: both channels in standby
    }
  };

  struct Encoder {
    TIM_TypeDef* tim;
    core::math::CounterExtender16 ext{};
    int32_t count() { return ext.update(static_cast<uint16_t>(tim->CNT)); }
  };

  struct Battery {
    [[nodiscard]] static float voltage_v() {
      return battery_cache().load(std::memory_order_relaxed);
    }
  };

  struct Clock {
    [[nodiscard]] static uint32_t micros() { return TIM2->CNT; }
    [[nodiscard]] static uint32_t cycles() { return DWT->CYCCNT; }
  };

  struct Watchdog {
    static void kick() { IWDG->KR = 0xAAAAu; }
  };

  Imu imu;
  Motor motor_left{&TIM1->CCR1, GPIOB, GPIO_BSRR_BS12, GPIO_BSRR_BS13};
  Motor motor_right{&TIM1->CCR2, GPIOB, GPIO_BSRR_BS14, GPIO_BSRR_BS15};
  Encoder encoder_left{TIM3};
  Encoder encoder_right{TIM4};
  Battery battery;
  Clock clock;
  Watchdog watchdog;
};

}  // namespace platform
