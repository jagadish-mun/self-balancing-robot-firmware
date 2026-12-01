#pragma once
// Hardware abstraction (CLAUDE.md section 5). Static polymorphism: a platform supplies a struct
// with these PUBLIC MEMBERS, and core::control::ControlLoop<Hal> calls them directly (no virtual
// calls, fully inlinable). platform/host_sim/sim_hal.hpp is the reference implementation.
//
//   imu                    bool init();  bool read(hal::ImuSample&);  non-blocking, latest sample
//   motor_left/right       void set_duty(float duty);  -1..1, clamps internally
//                          void disable();             PWM off (coast)
//   encoder_left/right     int32_t count();   wheel angle RELATIVE TO THE BODY, free-running,
//                                             wraps; velocity is computed in core from deltas
//   battery                float voltage_v();  latest cached reading (ADC runs in main loop)
//   clock                  uint32_t micros();  uint32_t cycles();  cycles = DWT->CYCCNT
//   watchdog               void kick();        IWDG refresh
//
// Wiring signs are NOT handled here: config::kMotorDir* / kEncoderDir* are applied in core.
#include <array>
#include <cstdint>

namespace hal {

struct ImuSample {
  std::array<float, 3> accel_mps2;  // sensor frame; core remaps with config::kImuToBody
  std::array<float, 3> gyro_rad_s;  // sensor frame
  uint32_t timestamp_us;
  bool valid;
};

}  // namespace hal
