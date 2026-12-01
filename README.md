# Self-balancing robot firmware

Bare-metal C++17 firmware for a two-wheeled self-balancing robot (STM32F411 + MPU-6050 + TB6612),
with a closed-loop physics simulation so the whole control stack runs and is tested on a PC.

- 500 Hz control ISR: complementary filter (or 2-state Kalman) → cascaded PID → motor mixer
- Deadline monitor, IWDG, safety state machine; no heap, no exceptions, no `double`
- Binary telemetry + `tools/tune.py` for live plotting and gain tuning (works against the sim too)

**Status:** builds and passes all host tests and sim acceptance criteria. **Not yet run on real
hardware**; physical parameters and the pin map are placeholders. See `docs/BRINGUP.md`.

## Quick start (no hardware)

```bash
cmake -B build-host -DTARGET=host -DCMAKE_BUILD_TYPE=Debug
cmake --build build-host -j
ctest --test-dir build-host --output-on-failure
./build-host/sim/sim_main --all                  # metrics for every scenario
./build-host/sim/sim_main --serve                # then: python3 tools/tune.py /dev/ttysNNN
```

Target build (needs `arm-none-eabi-gcc`):

```bash
cmake -B build-arm -DTARGET=stm32f411 -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake -DCMAKE_BUILD_TYPE=Release
cmake --build build-arm -j
```

`CLAUDE.md` is the full design spec (architecture, timing, protocol, sim criteria).
Vendor files in `third_party/` keep their own licences (ARM CMSIS: Apache-2.0; ST: BSD-3-Clause).
