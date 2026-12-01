// IMU bring-up firmware (firmware_imu.elf, CLAUDE.md step 8): streams IMU_RAW frames at 100 Hz
// so the IMU wiring, data rate and axis signs can be checked before anything moves.
//
// MOTORS CANNOT RUN IN THIS IMAGE: the motor pins are driven OFF at boot and the PWM timer is
// never even initialised. There is no control loop, so the IWDG is not started either.
#include <cstdint>

#include "config/robot_config.hpp"
#include "core/estimation/pitch_common.hpp"
#include "core/math/scalar.hpp"
#include "core/telemetry/protocol.hpp"
#include "platform/stm32f411/board.hpp"
#include "platform/stm32f411/i2c_dma.hpp"
#include "platform/stm32f411/stm32_hal.hpp"
#include "platform/stm32f411/uart_dma.hpp"

int main() {
  board::motors_safe_early();  // and nothing ever turns them back on in this image
  if (board::clock_init() == board::ClockSource::kFailed) {
    for (;;) {
    }
  }
  board::dwt_init();
  board::led_init();
  board::timebase_init();
  platform::uart::init();
  platform::i2c::init();
  const bool imu_ok = platform::Stm32Hal::Imu::init();
  const drivers::mpu6050::InitReport report = platform::imu_init_report();

  constexpr uint32_t kPeriodUs = 10'000;  // 100 Hz
  uint32_t next = TIM2->CNT;
  core::telemetry::FrameBuffer frame{};
  for (;;) {
    const uint32_t now = TIM2->CNT;
    if (static_cast<int32_t>(now - next) >= 0) {
      next = now + kPeriodUs;
      platform::ImuDebug d{};
      platform::imu_debug(d);  // stays zero if the IMU never produced a sample
      const core::math::Vec3 body_accel = core::math::mul(config::kImuToBody, d.sample.accel_mps2);
      core::telemetry::ImuRawMsg m{};
      m.t_us = now;
      m.init_result = static_cast<uint8_t>(report.result);
      m.who_am_i = report.who_am_i;
      m.sample_count = d.sample_count;
      m.i2c_errors = platform::i2c::error_count();
      for (size_t i = 0; i < 3; ++i) {
        m.accel_mps2[i] = d.sample.accel_mps2[i];
        m.gyro_rad_s[i] = d.sample.gyro_rad_s[i];
      }
      m.temp_c = d.temp_c;
      m.accel_pitch_rad = core::estimation::accel_pitch_rad(body_accel);
      const size_t n = core::telemetry::encode_imu_raw(m, frame);
      platform::uart::send(frame.data(), n);
      // LED: slow blink = IMU streaming, fast blink = IMU init failed.
      board::led_set(((now / (imu_ok ? 500'000u : 100'000u)) % 2u) == 0u);
    }
    platform::uart::pump();
  }
}
