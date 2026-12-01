# Self-balancing robot firmware

[![CI](https://github.com/jagadish-mun/self-balancing-robot-firmware/actions/workflows/ci.yml/badge.svg)](https://github.com/jagadish-mun/self-balancing-robot-firmware/actions/workflows/ci.yml)
![C++17](https://img.shields.io/badge/C%2B%2B-17-blue)
![Target](https://img.shields.io/badge/target-STM32F411-03234B)
[![License: MIT](https://img.shields.io/badge/license-MIT-green)](LICENSE)

Bare-metal C++17 firmware for a two-wheeled self-balancing robot (an inverted pendulum on wheels),
with a closed-loop physics simulation. **The exact same control code** runs on the STM32 and in
the sim, so the whole stack is developed and tested on a PC with no hardware.

![Push disturbance recovery in the sim](docs/img/push_disturbance.png)
*A 1 N·s shove at t = 2 s: the controller leans into it, saturates the motors briefly, recovers
within about a second and brings the robot back toward its start position.*

> **Status:** builds warning-free and passes 175 host tests plus every sim acceptance criterion
> in CI. **It has not yet run on a real robot.** The pin map and physical parameters are
> placeholders; [`docs/BRINGUP.md`](docs/BRINGUP.md) is the staged first-power-on checklist.

## Highlights

- **500 Hz hard-real-time control** in a single timer ISR: IMU → sensor fusion → cascaded PID →
  motor mixer, with a **400 µs budget** (static estimate ≲ 60 µs).
- **Safety first:** a unit-tested state machine (`BOOT → CALIBRATING → IDLE → ARMED → BALANCING
  → FAULT`), fall / IMU / battery / deadline fault detection, a deadline monitor on the DWT cycle
  counter, a ~20 ms independent watchdog, and motor pins driven off before anything else at boot.
- **Embedded discipline, enforced by the build:** no heap (`_sbrk` traps), no exceptions/RTTI, no
  `double` (`-Wdouble-promotion -Werror`), no blocking calls in the control path, every loop
  bounded.
- **Lock-free ISR hand-offs:** a double buffer for gains/IMU samples into the ISR, a seqlock for
  telemetry out of it.
- **Realistic simulation:** RK4 wheeled-pendulum model at 10 kHz with gyro bias random walk,
  noise, MPU-6050 quantisation, sample latency, PWM deadband and saturation, and a random
  background disturbance force.
- **Live tuning tool:** binary CRC-checked telemetry and `tools/tune.py` (live plot, arm/drive,
  change gains by name) — usable against the real-time sim through a pseudo-terminal.
- **Three firmware images** for safe bring-up: IMU-only, full loop with motors forced off (for
  measuring real ISR timing), and the robot.

## Architecture

```mermaid
flowchart LR
    subgraph ISR1["IMU path · priority 1"]
        INT[MPU-6050<br/>data-ready] --> DMA[I2C DMA<br/>14-byte burst] --> PARSE[parse]
    end
    PARSE -- DoubleBuffer --> IMU
    subgraph ISR0["Control ISR · 500 Hz · priority 0 · ≤ 400 µs"]
        IMU[remap + gyro bias] --> EST[complementary filter<br/>or Kalman]
        EST --> ANG[angle PID<br/>500 Hz]
        ENC[encoders] --> VEL[velocity PID<br/>100 Hz] -- pitch setpoint --> ANG
        ANG --> MIX[mixer: steer, deadband,<br/>battery compensation] --> MOT[TB6612 PWM]
        EST --> SAFE[fault monitor +<br/>state machine] -. disable .-> MOT
        DL[deadline monitor] -.-> SAFE
        SAFE -- kick only on good ticks --> WDG[IWDG]
    end
    subgraph MAIN["Main loop · soft real-time"]
        LINK[telemetry link<br/>trust boundary] <--> UART[UART DMA]
    end
    ISR0 -- Seqlock: state, timing --> LINK
    LINK -- DoubleBuffer: gains, commands --> ISR0
    UART <--> TUNE[tools/tune.py]
```

`core/` is pure C++ with no vendor headers. Each platform supplies a `Hal` struct (static
polymorphism, no virtual calls), and `ControlLoop<Hal>` is the ISR body for both
`platform/stm32f411` and `platform/host_sim`.

## Simulation results

Measured by `test_closed_loop` (deterministic, fixed RNG seed) and re-run in CI on every push:

| Scenario | Criterion | Result |
|---|---|---|
| 10° initial tilt | \|pitch\| < 1° within 1.5 s | **0.34 s** |
| Push disturbance (1 N·s) | recovers, never exceeds 25° | **11.0° peak** |
| 30 s upright hold | pitch RMS < 0.5°, drift < 0.5 m | **0.345°, 0.064 m** |
| Fall (2 N·s) | FAULT + motors off within 1 tick of 45° | **1 tick** |
| Velocity step 0 → 0.3 m/s | leans forward, tracks speed, no reversal | **0.33 m/s, −0.04 m/s after stop** |

The tests also check robustness to placeholder errors (mass ×0.7/×1.5, CoM height ×0.75/×1.5,
inertia ×2, motor resistance ×1.5, gear efficiency 0.5) and four other noise seeds.

| Recovery from 10° tilt | Velocity step | Fall detection |
|---|---|---|
| ![](docs/img/initial_tilt_10deg.png) | ![](docs/img/velocity_step.png) | ![](docs/img/fall_detect.png) |

## Quick start (no hardware needed)

Requires CMake ≥ 3.25, a C++17 compiler and Python 3 (`matplotlib`, `pyserial` for the tools).
GoogleTest is fetched automatically.

```bash
cmake -B build-host -DTARGET=host -DCMAKE_BUILD_TYPE=Debug
cmake --build build-host -j
ctest --test-dir build-host --output-on-failure      # 175 tests, ASan + UBSan

./build-host/sim/sim_main --all                        # metrics for every scenario
./build-host/sim/sim_main --scenario push_disturbance --out sim.csv && python3 sim/plot.py sim.csv
```

**Drive the simulated robot with the real tuning tool:**

```bash
./build-host/sim/sim_main --serve                      # prints e.g. "serving on /dev/ttys003"
python3 tools/tune.py /dev/ttys003                     # live plot + console
> arm                  # stands up and balances
> drive 0.3 0          # 0.3 m/s forward
> set akp 12           # change a gain live
> stop
```

**Firmware** (needs `arm-none-eabi-gcc`; prebuilt images are attached to every CI run):

```bash
cmake -B build-arm -DTARGET=stm32f411 -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake -DCMAKE_BUILD_TYPE=Release
cmake --build build-arm -j     # firmware.bin (~20 KB flash, 6.7 KB RAM), firmware_imu.bin, firmware_bench.bin
```

## Hardware

| Part | Default |
|---|---|
| MCU | STM32F411CEU6 "Black Pill", Cortex-M4F @ 100 MHz (CMSIS + LL, no HAL) |
| IMU | MPU-6050, I2C 400 kHz, 1 kHz ODR, data-ready interrupt |
| Motor driver | TB6612FNG, 20 kHz PWM |
| Motors | 12 V geared DC motors with quadrature encoders |
| Telemetry | UART 921600 baud, DMA |

Porting to other parts means a new `platform/<name>/` and/or `drivers/` file; `core/` doesn't
change.

## Repository layout

```
core/         control, estimation, safety, timing, telemetry: pure C++, host-testable
hal/          the Hal contract every platform implements
drivers/      MPU-6050 driver over an abstract bus
platform/     stm32f411/ (startup, clocks, DMA, flash, linker script) and host_sim/
sim/          pendulum model, scenarios, sim runner, plotting
tests/        GoogleTest suites, including the closed-loop acceptance tests
tools/        tune.py, protocol.py (Python mirror of the wire format) and its tests
config/       physical constants, rates, limits and default gains (all constexpr)
docs/         BRINGUP.md: staged first-power-on checklist
```

[`CLAUDE.md`](CLAUDE.md) is the full design spec: coding rules, timing architecture, algorithms,
telemetry protocol byte layout and sim acceptance criteria.

## License

MIT — see [LICENSE](LICENSE). Vendor files in `third_party/` keep their own licences (ARM CMSIS:
Apache-2.0; ST: BSD-3-Clause).
