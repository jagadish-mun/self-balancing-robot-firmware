# CLAUDE.md — Self-Balancing Robot Firmware (C++)

This file tells Claude Code how to build and maintain this project. Read it fully before writing any code. If something here conflicts with a request in chat, follow the chat request. Then update this file so the two agree.

---

## 1. Project summary

Firmware for a two-wheeled self-balancing robot (an inverted pendulum on wheels). The firmware must:

1. Read an IMU (3-axis accelerometer + 3-axis gyroscope) at a fixed rate.
2. Fuse the accel and gyro data to estimate pitch (tilt) angle and pitch rate.
3. Run cascaded PID control loops that drive two DC motors to keep the robot upright and hold position or velocity.
4. Meet hard real-time deadlines. Measure each deadline, and enter a safe state when one is missed.
5. Be fully testable on a host PC, with no hardware, through unit tests and a closed-loop physics simulation.

---

## 2. Hardware assumptions (EDIT THESE FIRST)

These are defaults. All hardware-specific code sits behind the HAL interfaces (section 5), so changing a part touches only `platform/` and `config/`.

| Item | Default | Notes |
|---|---|---|
| MCU | STM32F411CEU6 ("Black Pill"), Cortex-M4F @ 100 MHz | Single-precision FPU, so use `float` and never `double` |
| IMU | MPU-6050 over I2C @ 400 kHz | INT pin wired to an EXTI line for data-ready |
| Motor driver | TB6612FNG (dual H-bridge) | PWM @ 20 kHz, 2 direction pins per motor |
| Motors | 12 V geared DC motors with quadrature encoders | Encoders on timer encoder-mode peripherals |
| Telemetry | UART @ 921600 baud | Binary framed packets (section 9) |
| Battery sense | ADC on a resistor divider | Used for undervoltage cutoff and PWM compensation |
| Build | CMake + `arm-none-eabi-gcc`; host build with system GCC/Clang | |
| RTOS | None (bare metal, timer-interrupt driven) | Section 6 explains why |

If the user names different hardware (ESP32, RP2040, BMI088, ICM-42688, DRV8833, and so on), add a new `platform/<name>/` directory and IMU driver. Do not fork the core logic.

---

## 3. Non-negotiable coding rules

The firmware is safety-relevant: a bug makes a motorized robot fall over or run away. These rules apply to everything under `core/`, `drivers/` and `platform/`:

- **C++17**, compiled with `-fno-exceptions -fno-rtti -fno-threadsafe-statics`.
- **No dynamic allocation after init.** No `new`, `malloc`, `std::vector`, `std::string`, `std::function` or `std::map` in firmware code. Use `std::array`, fixed-capacity ring buffers and static storage. Add a linker check: provide `_sbrk` that traps, so any heap use fails loudly.
- **`float` only** in the control path. Use `f` suffixes on literals (`0.5f`). Use `std::sqrt`/`std::atan2` from `<cmath>` and check that they resolve to the single-precision versions.
- **No blocking calls in an ISR or in the control loop.** No `printf`, no busy-wait on I2C, no `HAL_Delay`.
- **Bounded execution time.** No unbounded loops in the control path. Every loop must have a compile-time bound.
- **Units in names**, or strong types: `angle_rad`, `rate_rad_s`, `dt_s`, `pwm_duty` (−1.0…1.0). Never mix degrees and radians internally; degrees appear only in telemetry and config display.
- **`constexpr` for all tunables** in `config/`. Runtime-tunable gains live in one `Gains` struct that can be updated atomically (section 7).
- **`volatile` and atomics:** data shared between an ISR and the main context goes through a documented mechanism, either a seqlock or disabling the specific IRQ for a few cycles. No naked shared globals.
- **Core logic is hardware-free.** `core/` must not include any vendor header. It must compile and pass tests on the host.
- Warnings: `-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wdouble-promotion -Werror`. `-Wdouble-promotion` is mandatory, because a silent double promotion costs microseconds.
- Formatting: `.clang-format` (based on Google style, 100 columns). Run `clang-tidy` with a checked-in `.clang-tidy`.

---

## 4. Repository layout

```
.
├── CLAUDE.md
├── README.md                   # public landing page: results table + plots (docs/img/)
├── LICENSE                     # MIT (third_party/ keeps its own licences)
├── .github/workflows/ci.yml    # CI: host build + ctest + sim --all; ARM build, images as artifacts
├── CMakeLists.txt              # top level: selects host or target build
├── cmake/
│   ├── arm-none-eabi.cmake     # cross toolchain file
│   └── warnings.cmake
├── config/
│   ├── robot_config.hpp        # physical constants, rates, limits (constexpr)
│   └── default_gains.hpp       # initial PID gains
├── core/                       # pure C++, no hardware; 100% host-testable
│   ├── math/                   # scalar.hpp: wrap, lowpass, Vec3/Mat3; counter.hpp: 16->32-bit encoder count
│   ├── sync/
│   │   └── handoff.hpp                  # DoubleBuffer (low prio -> ISR), Seqlock (ISR -> main)
│   ├── estimation/
│   │   ├── complementary_filter.hpp/.cpp
│   │   ├── kalman_pitch.hpp/.cpp        # 2-state KF (angle, gyro bias)
│   │   └── imu_calibration.hpp/.cpp     # gyro bias, accel offset
│   ├── control/
│   │   ├── pid.hpp/.cpp                 # see section 7 for the required features
│   │   ├── balance_controller.hpp/.cpp  # cascade: velocity -> angle -> motor cmd
│   │   ├── motor_mixer.hpp/.cpp         # balance + steer -> left/right duty
│   │   └── control_loop.hpp             # ControlLoop<Hal>: the 500 Hz ISR body (target + sim)
│   ├── safety/
│   │   ├── state_machine.hpp/.cpp       # section 8
│   │   └── fault_monitor.hpp/.cpp
│   ├── storage/
│   │   └── record_log.hpp               # append-only flash log scan (level offset)
│   ├── timing/
│   │   └── deadline_monitor.hpp/.cpp    # section 6
│   └── telemetry/
│       ├── protocol.hpp/.cpp            # framing + CRC, section 9
│       ├── link.hpp                     # TelemetryLink<Loop>: command trust boundary
│       └── tx_queue.hpp                 # double-buffered UART DMA transmit queue
├── hal/
│   └── hal.hpp                 # ImuSample + the member contract every platform Hal provides
├── drivers/
│   └── mpu6050.hpp/.cpp        # init/WHO_AM_I/config/readback + burst parse over an abstract bus
├── platform/
│   ├── stm32f411/              # board.hpp (pin map) / board.cpp, stm32_hal.hpp, i2c_dma, uart_dma,
│   │                           # flash_store, syscalls (_sbrk trap, fault handlers), main.cpp, .ld,
│   │                           # stm32_hal.cpp (IMU pipeline), bringup_imu.cpp (firmware_imu image)
│   └── host_sim/sim_hal.hpp/.cpp  # SimHal: sensor + actuator models over the physics model
├── sim/
│   ├── pendulum_model.hpp/.cpp # wheeled inverted pendulum dynamics, RK4
│   ├── scenario.hpp/.cpp       # scenario scripts + metrics, shared by sim_main and tests
│   ├── sim_main.cpp            # closed-loop sim runner, CSV output
│   └── plot.py                 # plots sim CSV (matplotlib)
├── docs/
│   ├── BRINGUP.md              # staged first-power-on checklist (step 10)
│   └── img/                    # README plots: sim_main --scenario X --out X.csv; plot.py X.csv --save docs/img/X.png
├── third_party/                # pinned ST/ARM vendor files (tools/fetch_third_party.sh)
├── tests/
│   ├── test_pid.cpp
│   ├── test_complementary_filter.cpp
│   ├── test_kalman_pitch.cpp
│   ├── test_state_machine.cpp
│   ├── test_deadline_monitor.cpp
│   ├── test_protocol.cpp
│   └── test_closed_loop.cpp    # runs the sim, asserts it balances
└── tools/
    ├── tune.py                 # host-side serial tool: live plot and gain updates
    ├── protocol.py             # Python mirror of core/telemetry/protocol.hpp
    ├── test_protocol.py        # unittest; shares golden frames with tests/test_protocol.cpp
    └── fetch_third_party.sh    # downloads the pinned vendor files into third_party/
```

HAL interfaces use **static polymorphism (templates or CRTP)** in the control path to avoid virtual-call overhead and keep it inlinable. A thin virtual interface is fine for slow paths such as telemetry.

**As implemented:** a platform's `Hal` is a struct with public members `imu`, `motor_left`, `motor_right`, `encoder_left`, `encoder_right`, `battery`, `clock` and `watchdog`. `core::control::ControlLoop<Hal>` calls them directly, with no virtual calls and no CRTP base. The whole contract is documented in one file, `hal/hal.hpp`, instead of one file per device. `serial` arrives with telemetry in step 6.

---

## 5. HAL interfaces (contracts)

```cpp
namespace hal {
struct ImuSample {
  std::array<float, 3> accel_mps2;   // body frame, m/s^2
  std::array<float, 3> gyro_rad_s;   // body frame, rad/s
  uint32_t timestamp_us;
  bool valid;
};
// Imu:     bool init(); bool read(ImuSample&);   // non-blocking: returns the latest sample
// Motor:   void set_duty(float duty);            // -1..1, clamps internally; void disable();
// Encoder: int32_t count();   // wheel angle RELATIVE TO THE BODY; free-running, wraps
// Clock:   uint32_t micros(); uint32_t cycles(); // cycles = DWT->CYCCNT on target
// Battery: float voltage_v();
// Watchdog: void kick();
}
```

`ImuSample` is in the **sensor** frame; core remaps it with `config::kImuToBody`. Velocity is **not** a HAL call. Core computes it at 100 Hz from count deltas, so the same code runs everywhere, as ground speed = r·(ω_wheel_rel + pitch_rate): body-mounted encoders measure the wheel relative to the body. Wiring signs (`kMotorDir*`, `kEncoderDir*`) are applied in core, not in the HAL.

Axis convention: define it once in `config/robot_config.hpp`. Pitch is rotation about the wheel axle; positive pitch means leaning forward. Provide a remap matrix so IMU mounting orientation is a config change, not a code change.

---

## 6. Real-time architecture and deadlines

### Task rates

| Task | Rate | Context | Deadline (WCET budget) |
|---|---|---|---|
| IMU read + fusion + inner angle PID + motor output | **500 Hz** (2 ms) | Hardware timer ISR (TIM2), highest priority | **≤ 400 µs** |
| Outer velocity PID, steering, encoder velocity | 100 Hz | Same ISR, every 5th tick | included above |
| Safety / fault monitor | 500 Hz | End of control ISR | included above |
| Telemetry TX (DMA) | 100 Hz | Main loop, background | soft |
| Command RX / gain updates | as received | UART IDLE IRQ + main loop | soft |
| Battery ADC | 10 Hz | Main loop | soft |

### Why bare metal rather than an RTOS

One periodic hard-deadline task plus soft background work fits cleanly in an ISR + super-loop design. That design has easily analyzable timing and no scheduler jitter. Keep the code structured so moving to FreeRTOS later is mechanical: each task is a class with a `step()` method that knows nothing about its caller.

### IMU read strategy

Do not do blocking I2C reads inside the control ISR. Two options are acceptable:
- (preferred) the MPU-6050 data-ready interrupt starts an **I2C DMA burst read** of 14 bytes. The DMA-complete callback publishes the sample to a seqlock buffer. The control ISR reads the latest sample.
- the control ISR starts the DMA read for the *next* cycle and uses the sample from the previous one. This adds one sample of latency and must be documented.

Configure the IMU's ODR at or above the control rate (1 kHz), with its DLPF at about 98 Hz.

### Deadline monitor (required)

`core/timing/deadline_monitor` must:
- Record the cycle counter at ISR entry and exit, and compute execution time and inter-arrival jitter.
- Track min, max and running mean of execution time, max jitter, and a count of overruns.
- Flag an **overrun** when execution time exceeds the budget, and a **missed period** when the gap between two ticks is more than 1.5× the period.
- Escalate: 1 overrun gives a warning in telemetry. N consecutive overruns (config, default 3) or any missed period while balancing triggers a `FAULT` (motors off).
- Expose stats through telemetry.

Also add an **independent watchdog (IWDG)** with about 20 ms timeout. Kick it **only** from the control ISR, and only after a successful cycle. If the control loop dies, the hardware resets the MCU and the motors default to off.

Unit-test the deadline monitor with a fake clock.

### As implemented (step 7, `platform/stm32f411/`; pin map in `board.hpp` is a PLACEHOLDER)
- **Boot order** (`main.cpp`): motor pins driven OFF first, then clocks. If the PLL won't lock, the control loop is never started. Then DWT and peripherals, then the level offset loaded from flash. A full flash sector is erased only here, before the IWDG. Then the IWDG starts, and the TIM2 control interrupt is enabled last.
- **Timebase:** TIM2 runs at 1 MHz and is `micros()`. Its CC1 compare raises the 500 Hz tick, re-armed drift-free; if a whole period is missed it re-arms from "now" rather than waiting for the 71-minute wrap.
- **Interrupt priorities:** control 0; IMU path (EXTI0, I2C1, DMA1 Stream0) 1. The UART is DMA-only and polled by the main loop.
- **IMU sample hand-off:** `core::sync::DoubleBuffer<hal::ImuSample>`. A sample counts as valid only if it is new since the last tick, so a stalled I2C path faults after >3 ticks.
- **IWDG:** reload 160 at LSI/4, so ~20 ms nominal; the LSI tolerance makes it ~14–37 ms. It is kicked only on non-fault ticks.
- **TB6612 STBY:** high only while a motor is driven. Fault handlers drive every motor pin low with raw register writes. `_sbrk` traps.
- **Level offset:** stored in flash sector 7 as an append-only log (`core/storage/record_log.hpp`), never erased while the watchdog runs.
- **IMU (step 8):** `drivers/mpu6050` does the following:
  - resets the device and checks WHO_AM_I = 0x68
  - configures 1 kHz output, DLPF_CFG = 2 (98 Hz gyro / 94 Hz accel), ±1000 °/s and ±4 g, and a data-ready interrupt (50 µs pulse); a `static_assert` ties these ranges to `config::kImu*FullScale`
  - reads every register back to verify it
  - in `parse()`, converts the big-endian burst to SI in the sensor frame, and marks an all-0x00 or all-0xFF burst invalid (a stuck bus)

  The pipeline in `stm32_hal.cpp`: EXTI0 → 14-byte I2C DMA burst → `parse` → `DoubleBuffer` → control ISR, plus a `Seqlock` copy for the main loop. A failed init means no samples, so the robot never leaves CALIBRATING.
- **`firmware_imu.elf` (bring-up image):** streams `IMU_RAW` at 100 Hz. It never initialises PWM, has no control loop and no IWDG, so the motors cannot run; this was checked in the linked image. Watch it with `tools/tune.py PORT --imu-watch`.
- **`firmware_bench.elf` (step 9):** `main.cpp` built with `BENCH_MOTORS_DISABLED`.
  - The full loop runs: IMU, estimator, state machine, controller, mixer, deadline monitor, IWDG and telemetry.
  - But `Motor::set_duty()` just calls `disable()`, and PWM is never initialised. The linked image was checked: no `pwm_init`, and no instruction in `tick()` sets STBY. The LED blinks at 4 Hz in BALANCING instead of staying solid.
  - **To measure worst-case execution time:** hold the robot upright, `arm`, let it reach BALANCING (and FAULT when tipped), and read `TIMING` with `tools/tune.py PORT --timing-watch`. Max exec must stay well under 400 µs.
- **Static estimate (step 9):** 1,785 instructions are reachable from `TIM2_IRQHandler` across 25 functions, `atanf` included. Even counting every one once at about 2 cycles each, that's ≲ 6,000 cycles ≈ 60 µs (≤ 15% of the budget). Stack use of the control ISR is ~0.5 KB of the 4 KB reserve.
- **Not yet verified on hardware.** The checks so far are that it builds, links and lints clean, the vector table and stack usage were inspected, and the host logic tests pass. Hardware verification is steps 8–9.

---

## 7. Estimation and control algorithms

### 7.1 Sensor fusion

Implement both estimators behind one interface. Select one at compile time in config; the default is the complementary filter.

**Complementary filter (default):**
```
accel_pitch = atan2(-ax, sqrt(ay^2 + az^2))     // adjust for the axis convention
pitch = alpha * (pitch + gyro_y * dt) + (1 - alpha) * accel_pitch
```
- `alpha` comes from a time constant: `alpha = tau / (tau + dt)`. The default is **`tau = 1.0 s`**, changed from 0.5 s in step 5 based on sim evidence:
  - When the robot accelerates at *a*, it leans by *a*/g, and the accelerometer then reads about 0°. So below the filter crossover (1/(2π·τ)), pitch error has almost no grip on acceleration.
  - At τ = 0.5 s that crossover (0.32 Hz) coincided with the velocity loop's bandwidth, and the loop oscillated with a ~3 s period.
  - The cost of τ = 1.0 s: the angle error from residual gyro bias doubles (bias × τ), and estimate errors from violent motion fade at the slower τ rate.
  - The real fix is to subtract the encoder-derived base acceleration from the accel reading. It isn't implemented yet; consider it if on-robot tests show velocity-loop wobble.
- **Accel gating:** when `| |a| - g |` exceeds a threshold (default 0.15 g), reduce or skip the accel correction for that sample, because linear acceleration corrupts the gravity estimate.
- Pitch rate for the controller comes straight from the bias-corrected gyro. Do not differentiate the angle.

**2-state Kalman filter (optional):** state `[angle, gyro_bias]`, with gyro as the input and accel angle as the measurement. Tunables are `Q_angle`, `Q_bias` and `R_measure`. Fixed-size 2×2 math, written out by hand: no matrix library.

**Calibration:** at boot, with the robot still, average N = 500 gyro samples to estimate bias. Reject the calibration and retry if the variance is too high (the robot was moving). Store the accel level offset in flash; it is set through a telemetry command while the robot is held at the balance point.

**Data flow conventions (as implemented):** raw sensor → `core::math::mul(config::kImuToBody, v)` → subtract the `GyroCalibration` bias from the gyro → estimator `update(accel, gyro, dt)`. Both estimators have that same signature, return `PitchEstimate{angle_rad, rate_rad_s}` and seed their angle from the accel on the first sample. The controller subtracts the `LevelCalibration` offset from `angle_rad`. That is equivalent to correcting the accel, because both filters are linear in the angle. The Kalman filter still estimates the *residual* gyro bias. Shared synthetic-signal helpers for tests live in `tests/synthetic_imu.hpp`.

**Known gating limit:** gating on |a| alone misses horizontal accelerations below about 0.55 g, because |a| = g·√(1+(a_h/g)²) stays within 0.15 g of 1 g. Measured in the host tests, a 0.5 g, 200 ms jolt still corrupts the complementary filter by about 9° and the Kalman filter by about 20°. A 1 g jolt is fully rejected. Revisit this in the step 5 sim if wheel acceleration is high.

### 7.2 PID (`core/control/pid`)

One reusable PID class with **all** of the following, each covered by tests:
- Fixed `dt` passed to `step()`; no internal clock reads.
- **Derivative on measurement**, not error, so setpoint steps do not cause derivative kick. Also accept an external rate input, so the angle loop can use the gyro rate directly.
- **First-order low-pass on the derivative term** (configurable cutoff).
- **Output clamping**, plus **anti-windup** by conditional integration (clamping). Back-calculation is optional.
- Integral limit, independent of the output limit.
- `reset()`, and **bumpless transfer** when gains change at runtime.
- Optional feed-forward term.
- Gains are updated through a double-buffered `Gains` struct swapped atomically at the start of a control tick. Never change gains partway through a computation. Implemented as `core::sync::DoubleBuffer<T>` in `core/sync/handoff.hpp`: the main loop calls `write()`, the control ISR calls `consume()` once at the start of each tick and then `Pid::set_gains()`.
- The integral is stored in output units (`ki` is folded in as it accumulates), so `ki` changes are bumpless automatically. `set_gains()` also shifts the integrator to cancel the P/D jump.

### 7.3 Cascaded balance controller

```
velocity_setpoint ─► [Velocity PID @100 Hz] ─► pitch_setpoint (clamped, e.g. ±8°)
pitch_setpoint ───► [Angle PID @500 Hz] (P on angle error, D from gyro rate) ─► balance_duty
steer_cmd ────────► [Yaw/steer term] ─► differential duty
motor_mixer: left = balance + steer, right = balance − steer, then clamp, deadband compensation, battery compensation
```
- **Deadband compensation:** add the minimum duty that overcomes static friction, in the direction of the command.
- **Battery voltage compensation:** scale duty by `V_nominal / V_measured`.
- Outer-loop sign convention: to move forward, the robot must lean forward. Document this and test it in the sim.

**As implemented (step 5):**
- The `balance_duty` sign is `+kp·(pitch − pitch_sp) + kd·rate`, implemented as the negated output of a standard PID on `(pitch_sp − pitch)`.
- **Velocity setpoint slew limit** (`config::kMaxAccel_mps2`, 0.5 m/s²). It halves the peak lean on a velocity step (4.1° vs 8.6°, which hits the 8° clamp), and it sets how gently the robot brakes on comms loss.
- **Back-EMF feed-forward** (`BalanceGains::velocity_ff`, default `config::kBackEmfDutyPerMps` = G·Ke/(r·V_nominal) ≈ 0.97 duty per m/s).
  - It is driven from *measured* ground speed. A setpoint feed-forward would jerk the wheels forward on a step and tip the body backward.
  - Without it, the velocity integrator stores the cruising duty as a pitch-setpoint offset, and the robot reverses at about 0.2 m/s after a stop. With it, the reversal is about 0.04 m/s.
- `BalanceGains` = `{angle, velocity, yaw}` PID gains plus `velocity_ff`, all runtime-tunable. Every gain has its units written in `config/default_gains.hpp`.

---

## 8. Safety state machine

States: `BOOT → CALIBRATING → IDLE → ARMED → BALANCING → FAULT`.

- `IDLE`: motors disabled. The robot can be picked up and handled.
- `IDLE → ARMED`: arm command received, and no active faults.
- `ARMED → BALANCING`: only when |pitch| < 5° (the user stands the robot up). This prevents violent startup.
- `BALANCING → FAULT` on any of the following: |pitch| > 45° (fall detected), IMU invalid for more than 3 consecutive samples, IMU value out of plausible range, deadline escalation (section 6), battery below the cutoff, comms watchdog (if remote control is active and no command arrives for 500 ms, decelerate to zero velocity rather than faulting).
- `FAULT`: motors disabled immediately, integrators reset. Leaving it requires an explicit `clear_fault` command **and** the robot back in `IDLE` conditions.
- On `FAULT` or any reset, motor PWM pins must default to the off state through GPIO init order. Initialize motor pins to off **before** anything else in `main`.

The state machine is pure logic in `core/safety/`, fully unit-tested, including every transition and every rejected transition.

**Interpretations (as implemented):**
- `FaultMonitor` reports which conditions are active right now, as a `kFault*` bitmask. `StateMachine` decides which of them trip FAULT, per state:
  - BALANCING: any fault trips FAULT.
  - ARMED: any fault *except* fall. A robot that is armed but lying down is waiting to be stood up.
  - BOOT, CALIBRATING, IDLE: no fault trips FAULT, because the motors are already off. Active non-fall faults block ARM instead.
- In BALANCING, a fault wins over a disarm that arrives in the same tick. In ARMED, disarm wins over the upright condition.
- "IDLE conditions" for `clear_fault` means no active fault other than fall, so a fault can be cleared while the robot is lying down. Clearing goes to IDLE, never straight back to BALANCING.
- `StepResult.changed` tells the controller to reset its integrators. `command_rejected` drives NACK for ARM and CLEAR_FAULT. DISARM is always accepted.
- The deadline escalation "N consecutive overruns" faults in any state. "Missed period" faults only while balancing; otherwise it is a warning.
- A non-finite pitch estimate is `kFaultImuImplausible`, because `|NaN| > 45°` is false and would otherwise pass silently. A NaN battery reading counts as low.
- The comms watchdog lives in `core/safety/fault_monitor.hpp` as `CommsWatchdog`. It stays inactive until the first DRIVE command, and a stale link makes the controller decelerate to zero rather than fault.

---

## 9. Telemetry and tuning protocol

- Binary frames: `0xA5 0x5A | msg_id (u8) | len (u8) | payload | CRC-16/CCITT`.
- Messages: `STATE` (100 Hz: pitch, pitch rate, setpoints, duties, wheel velocities, state, fault flags), `TIMING` (1 Hz: deadline-monitor stats), `SET_GAINS`, `ARM`, `DISARM`, `CLEAR_FAULT`, `CALIBRATE_LEVEL`, `DRIVE (vel, steer)`, `ACK/NACK`.
- TX uses DMA from a double buffer, never blocking.
- `tools/tune.py` uses pyserial and matplotlib or pyqtgraph to plot live data and send gain updates.
- Test packing and unpacking round-trips and CRC rejection on the host.

### As implemented (step 6)
- **Wire format** (`core/telemetry/protocol.hpp` is the reference and documents every payload byte by byte):
  - CRC is **CRC-16/CCITT-FALSE** (poly 0x1021, init 0xFFFF; check value 0x29B1), computed over id, len and payload but not the sync bytes, and sent little-endian.
  - All fields are little-endian; floats are f32.
  - Wire units are **SI** (rad, m/s); `tune.py` converts to degrees for display only.
  - Payloads are at most 64 bytes.
- **Message IDs:**
  - device → host: `STATE` 0x01 (53 B), `TIMING` 0x02 (36 B: raw cycles plus `cpu_hz`), `GAINS` 0x03 (40 B), `IMU_RAW` 0x04 (46 B, bring-up image only: init result, WHO_AM_I, sample count, I2C errors, sensor-frame accel/gyro, temperature, and the body-frame pitch implied by the accel), `ACK` 0x20 (1 B), `NACK` 0x21 (2 B: id, reason)
  - host → device: `SET_GAINS` 0x10 (10×f32: angle kp/ki/kd, velocity kp/ki/kd, yaw kp/ki/kd, `velocity_ff`), `ARM` 0x11, `DISARM` 0x12, `CLEAR_FAULT` 0x13, `CALIBRATE_LEVEL` 0x14, `DRIVE` 0x15 (velocity m/s, yaw rate rad/s), `GET_GAINS` 0x16
  - **Addition to the spec:** `GET_GAINS` / `GAINS`, so the host can change single gains by name.
- **NACK reasons:** 1 `bad_length`, 2 `bad_value`, 3 `rejected`, 4 `unknown`.
- **ACK semantics:** ACK means the frame was valid and handed to the control loop.
  - NACK `rejected` is a pre-check against the last published state: ARM needs IDLE with no non-fall faults; CLEAR_FAULT needs FAULT; CALIBRATE_LEVEL needs IDLE.
  - The state machine stays authoritative, and STATE always shows the outcome. DISARM is always ACKed.
- **`core::telemetry::TelemetryLink<Loop>`** (`link.hpp`, main context) is the **trust boundary**.
  - It checks lengths, rejects NaN/inf, and NACKs gains beyond ±`config::kMaxGainMagnitude`.
  - It clamps DRIVE to `kMaxDriveVelocity_mps` / `kMaxDriveYawRate_rad_s`.
  - It builds STATE/TIMING frames from `ControlLoop::status()` / `timing_stats()`.
  - The platform's main loop feeds RX bytes in and sends the returned reply frames. DMA double-buffered TX and the UART RX ring arrive with the platform in step 7.
- **`CALIBRATE_LEVEL`:** while in IDLE, `ControlLoop` averages `config::kCalSamples` accel samples into the balance-point offset. Leaving IDLE cancels it. Completion increments `LoopStatus::level_cal_count`; the platform persists `level_offset_rad` to flash when that changes and passes it back to the `ControlLoop` constructor at boot.
- **Host side:**
  - `tools/protocol.py` mirrors the C++ format.
  - `tools/test_protocol.py` (unittest, run by ctest as `py_protocol`) and `tests/test_protocol.cpp` both assert the same golden DRIVE frame (`A5 5A 15 08 00 00 80 3E 00 00 00 BF 72 DF`), so the two implementations cannot drift apart.
- **`tools/tune.py PORT [--no-plot]`:**
  - It shows a live matplotlib plot (pitch, velocity, duties) and reads commands on stdin, one per line or separated by `;`: `arm`, `disarm`, `clear`, `level`, `drive V W`, `stop`, `gains`, `set NAME VALUE…` (names `akp aki akd vkp vki vkd ykp yki ykd vff`), `state`, `timing`, `sleep S`, `quit`.
  - It re-sends DRIVE at 20 Hz, because the firmware's 500 ms comms watchdog would otherwise brake the robot.
  - On macOS a pty rejects 921600 baud, so it falls back to 115200, which is harmless there.
- **`sim_main --serve [--seconds N]`** runs the real control loop and telemetry link in real time behind a pseudo-terminal, so `tune.py` can be used and tested with no hardware. While the robot isn't BALANCING, the sim "hand" holds it upright.

---

## 10. Host simulation (required, and the main verification tool)

`sim/pendulum_model` implements the planar wheeled inverted pendulum:
- State: `[wheel_pos, wheel_vel, pitch, pitch_rate]`.
- Parameters from `config/robot_config.hpp`: body mass, wheel mass, wheel radius, CoM height, body inertia, motor torque constant, back-EMF, winding resistance, gear ratio and supply voltage. Duty maps to voltage, then current, then torque.
- Integrate with RK4 at 10 kHz internally; the controller runs at 500 Hz.
- **Realistic sensor model:** gyro bias and noise (white noise plus a random-walk bias), accel noise, accel corruption from linear acceleration, quantization matching the MPU-6050 at the chosen full-scale range, and one sample of latency.
- Actuator model: PWM quantization, deadband and saturation.
- `platform/host_sim/` implements the HAL on top of the model, so **the exact same `core/` code** runs in the sim and on target.
- `sim_main` scenarios, chosen with a CLI flag: `upright_hold`, `initial_tilt_10deg`, `push_disturbance` (impulse at t = 2 s), `velocity_step`, `sensor_bias_drift`, `fall_detect` (disturbance too large, must enter FAULT). Output goes to CSV; `plot.py` plots it.

### `test_closed_loop.cpp` acceptance criteria
- From 10° initial tilt: |pitch| < 1° within 1.5 s and stays there.
- Push disturbance: recovers without exceeding 25°.
- Upright hold for 30 s of sim time: pitch RMS < 0.5°, wheel drift < 0.5 m with the velocity loop active.
- Fall scenario: enters `FAULT` and motor duty is 0 within one control tick of crossing 45°.
- Results are deterministic (fixed RNG seed).

### Sim conventions (as implemented)
- **Startup in every scenario:** a "hand" fixture (`SimHal::hold`) holds the robot still and upright through BOOT and the 1 s gyro calibration. ARM is sent at 1.02 s, the state machine enters BALANCING, and the hand lets go at 1.1 s. In `initial_tilt_10deg` the hand first tilts the robot to 10° over 0.25 s and lets go at 1.4 s. All metrics use the **true** plant state, measured from release.
- **Background disturbance:** a random horizontal force at the CoM (σ = 0.1 N, low-passed at 2 Hz) stands in for an uneven floor or draughts. Without it, the plant sits exactly on its unstable equilibrium and the 30 s hold measures nothing. Holding against 0.1 N needs about 0.58° of lean, so most of the upright pitch RMS is the disturbance, not controller error.
- **Push sizes:** push 1.0 N·s (10 N × 0.1 s at t = 2 s); fall 2.0 N·s. Both scale with body mass in the robustness test, so every variant gets the same velocity kick.
- **True plant deadband:** 0.06 duty, against the controller's compensation of 0.05 (deliberate mismatch).
- **`velocity_step`:** 0 → 0.3 m/s at 2.5 s, back to 0 at 5.5 s. It checks the lean sign, the cruise speed and that the robot doesn't reverse after stopping.
- **Extra tests beyond the criteria:**
  - robustness to placeholder errors (mass ×0.7/×1.5, CoM height ×0.75/×1.5, inertia ×2, motor R ×1.5, gear efficiency 0.5)
  - four other noise seeds
  - comms-loss deceleration
  - deadline overruns → FAULT with no watchdog kick (via `SimHal::Clock::cycles_per_read`)
  - motors off outside BALANCING

---

## 11. Build and run commands

```bash
# Host: unit tests + sim
cmake -B build-host -DTARGET=host -DCMAKE_BUILD_TYPE=Debug
cmake --build build-host -j
ctest --test-dir build-host --output-on-failure
./build-host/sim/sim_main --scenario push_disturbance --out sim.csv && python3 sim/plot.py sim.csv
./build-host/sim/sim_main --all                       # one metrics line per scenario
./build-host/sim/sim_main --scenario upright_hold --gains 14,0,0.25,0.35,0.06,0,0.05,0.97
                                                      # akp,aki,akd,vkp,vki,vkd,ykp,vff override
python3 sim/plot.py sim.csv --save sim.png            # headless: write a PNG instead of a window

# Tuning tool against the real-time sim (no hardware): start the server, then connect to the
# pty path it prints. Same tool, same protocol as the real robot's UART.
./build-host/sim/sim_main --serve                     # prints e.g. "serving on /dev/ttys003"
python3 tools/tune.py /dev/ttys003                    # live plot + command console
echo "sleep 1.5; arm; sleep 2; drive 0.3 0; sleep 3; state; quit" | python3 tools/tune.py /dev/ttys003 --no-plot
python3 -m unittest discover -s tools                 # Python protocol tests (also run by ctest)

# Target firmware. arm-none-eabi-gcc is found on PATH, in ~/.local/arm-gnu-toolchain/bin, or
# under /Applications/ArmGNUToolchain (cmake/arm-none-eabi.cmake). No-sudo install used here:
#   pkgutil --expand-full <Homebrew-cached arm-gnu-toolchain-*.pkg> /tmp/x
#   mv /tmp/x/Payload ~/.local/arm-gnu-toolchain
# Until step 7 adds platform/, this builds and size-checks core/ only (libcore.a).
cmake -B build-arm -DTARGET=stm32f411 -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake -DCMAKE_BUILD_TYPE=Release
cmake --build build-arm -j
arm-none-eabi-size build-arm/firmware.elf

# Three images in build-arm/:
#   firmware.{elf,bin}        the robot
#   firmware_imu.{elf,bin}    IMU bring-up: streams IMU_RAW, motors can never run
#                             -> python3 tools/tune.py /dev/tty.usbserial-XXXX --imu-watch
#   firmware_bench.{elf,bin}  full control loop + real ISR timing, motor outputs forced OFF
#                             -> python3 tools/tune.py /dev/tty.usbserial-XXXX --timing-watch
# Before flashing anything for the first time, follow docs/BRINGUP.md (stages A-D:
# firmware_imu -> firmware_bench -> firmware with wheels off the ground -> first balance).
# Flash (ST-Link)
st-flash write build-arm/firmware.bin 0x08000000     # or: openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -c "program build-arm/firmware.elf verify reset exit"
```

- **CI** (GitHub Actions, `.github/workflows/ci.yml`) runs on every push: Ubuntu host build + `ctest` + `sim_main --all`, and the ARM build (Arm GNU 14.2.Rel1) uploading the three images. If the gains or sim numbers change, regenerate `docs/img/*.png` and update the README results table.
- Testing framework: **GoogleTest**, fetched with CMake `FetchContent` (host only).
- Host builds also enable `-fsanitize=address,undefined`.
- Add `-G Ninja` to the configure line for faster builds (optional).
- Warning flags come from `cmake/warnings.cmake`: call `fw_target_options(tgt)` on every target we own (including tests), and `fw_firmware_options(tgt)` on firmware libraries; it also adds `-fno-exceptions -fno-rtti -fno-threadsafe-statics`. Tests keep exceptions and RTTI because GoogleTest needs them. Register new test files in `tests/CMakeLists.txt` (`BB_TESTS`).
- The CMake variable is named `TARGET`, which is also an `if()` keyword, so always test it as `"${TARGET}"`.
- Lint (Homebrew LLVM lives at `/opt/homebrew/opt/llvm/bin`): `clang-format --dry-run --Werror <files>` and `clang-tidy -p build-host <files>`.
- Vendor code: use STM32 CMSIS device headers plus LL drivers (not the HAL), fetched or vendored under `third_party/`. Keep vendor code out of `core/`.
- **Vendor files:**
  - Fetch them with `tools/fetch_third_party.sh`. Pinned tags: cmsis_device_f4 v2.6.12, LL v1.8.6 (headers only), CMSIS core 5.9.0.
  - The ARM build outputs `build-arm/firmware.elf`, `.bin` and `.map`. Step 7 size: 17.8 KB flash, 6.6 KB RAM (including a 4 KB stack reserve).
  - Link uses `-nostartfiles`: newlib's crt0 would pull in exit, stdio and malloc.
- **clang-tidy for ARM code:** `clang-tidy -p build-arm --extra-arg=--target=arm-none-eabi --extra-arg=-mcpu=cortex-m4 --extra-arg=-mfloat-abi=hard --extra-arg=-isystem<toolchain>/arm-none-eabi/include …` (plus the two `c++/15.3.1` include directories).

---

## 12. Implementation order (follow it; each step must build and pass tests before the next)

1. CMake skeleton (host + ARM toolchain), warnings, clang-format/tidy, GoogleTest wiring, an empty test passing.
2. `core/math` + `pid` with full tests.
3. `complementary_filter`, `kalman_pitch`, `imu_calibration` with tests (synthetic signals: static tilt, constant rate, bias, noise).
4. `deadline_monitor` + `state_machine` + `fault_monitor` with tests.
5. `pendulum_model` + `host_sim` HAL + `balance_controller` + `motor_mixer` → `test_closed_loop` passing all criteria in section 10. **Tune the default gains in the sim here.**
6. `telemetry/protocol` with tests, then `tools/tune.py`.
7. STM32 platform: clocks, SysTick-free timebase via TIM2, DWT cycle counter, GPIO safe init, PWM, encoders, I2C+DMA, UART+DMA, ADC, IWDG.
8. `drivers/mpu6050` (init, WHO_AM_I check, config, burst-read parse), bring-up mode that only streams IMU data with motors disabled.
9. Integrate on target; add a `bench` build flag that runs the full loop with motors disabled and reports timing stats, so WCET can be checked before wheels touch the ground.
10. Write `docs/BRINGUP.md`: a safe first-power-on checklist (wheels off the ground, current-limited supply, verify motor direction and encoder sign, verify IMU sign, then attempt balancing).

---

## 13. Definition of done for any change

- Host build is warning-free; all tests pass under sanitizers.
- The ARM build succeeds, and flash/RAM usage is reported in the summary.
- No new heap use, exceptions, doubles or blocking calls in the control path.
- If the control path changed: closed-loop sim criteria still pass, and the measured or estimated ISR execution time is still within the 400 µs budget. Mention the number.
- Any new tunable lives in `config/` and is documented with its units.
- This CLAUDE.md is updated if architecture, commands or conventions changed.

---

## 14. Things to ask the user rather than guess

- The exact MCU, IMU, motor driver and motor/encoder specs, if they differ from section 2.
- Physical parameters for the sim (mass, wheel radius, CoM height). Use plausible defaults (1.0 kg body, 0.035 m wheel radius, 0.08 m CoM height) and flag them clearly as placeholders.
- Whether remote control (Bluetooth/UART) is needed beyond tuning telemetry.
- Before flashing or running motors, **always** remind the user to lift the wheels off the ground for first tests.
