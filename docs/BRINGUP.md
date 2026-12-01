# First power-on and bring-up checklist

Work through the stages **in order**. Each stage uses a firmware image that can do *less* than the
next, so a wiring or sign mistake is found while it is still harmless:

| Stage | Image | Motors | What it proves |
|---|---|---|---|
| A | `firmware_imu.bin` | **cannot run** (PWM never initialised) | IMU wiring, data rate, axis signs |
| B | `firmware_bench.bin` | **outputs forced off** (driver held in standby) | battery sense, encoders, estimator and controller signs, real ISR timing, faults, level calibration |
| C | `firmware.bin` | **live, wheels off the ground** | motor direction, encoder-vs-motor agreement |
| D | `firmware.bin` | live, on the floor | first balance |

Do not skip ahead. If any check fails, stop, fix it, and repeat that stage.

> **Safety rules for every stage**
> - **Wheels off the ground** until stage D. Prop the chassis on a box so the wheels spin freely.
> - **Current-limited bench supply** instead of the battery until stage D: 12 V, **limit ~0.5 A**
>   (stage C may need ~1 A). A short or a stuck-on motor then can't do damage.
> - Your **emergency stop is the supply switch / battery connector**. Keep it in reach.
> - `disarm` in `tune.py` turns the motors off in the next 2 ms tick; the firmware also faults on its
>   own (tilt > 45°, IMU failure, missed deadlines, low battery, any CPU fault).

---

## 0. Before applying power

### Confirm the placeholders (they are guesses until you check them)

- [ ] **Pin map** in `platform/stm32f411/board.hpp` matches your wiring: PWM PA8/PA9, direction
      PB12–PB15, STBY PA10, encoders PA6/PA7 + PB6/PB7, IMU I2C PB8/PB9 + INT PB0, UART PA2/PA3,
      battery PA4, LED PC13.
- [ ] **MPU-6050 AD0 pin is low** (I2C address 0x68). If it is high (0x69), change
      `drivers::mpu6050::kAddress`.
- [ ] **Battery divider** values match `board::kBatteryDividerRatio` (placeholder 100 kΩ over 22 kΩ).
      With a 12.6 V battery the ADC pin must stay **below 3.3 V**: 12.6 × 22/122 = 2.27 V. Check
      your values give a similar margin.
- [ ] **IMU mounting**: note which way the chip's X/Y/Z arrows point. Body frame is x forward, y left
      (along the axle), z up. If the chip is mounted differently, set `config::kImuToBody` now
      (examples are in `config/robot_config.hpp`); stage A will confirm it.

### Hardware checks (multimeter, board unpowered)

- [ ] **Pull-down resistor (~10 kΩ) on TB6612 STBY** (PA10 net). During reset and the first
      microseconds of boot the MCU pins float; the pull-down keeps the driver in standby until the
      firmware drives STBY itself. Pull-downs on PWMA/PWMB are a good idea too.
- [ ] **I2C pull-ups** (4.7 kΩ to 3.3 V) on SDA and SCL. Many MPU-6050 breakouts have them; the
      MCU's internal pull-ups are too weak for 400 kHz on their own.
- [ ] No short between the motor supply (12 V) and the 3.3 V / 5 V rails.
- [ ] Motor wires and encoder wires are on the side you think they are (left vs right).

### Tools

- [ ] ST-Link probe and `stlink` tools (`brew install stlink`), or OpenOCD.
- [ ] A **3.3 V** USB-UART adapter on PA2 (MCU TX) / PA3 (MCU RX) and GND. Not 5 V.
- [ ] `tools/tune.py` (needs `pyserial`, `matplotlib`). Find the port with `ls /dev/tty.usb*`.

### Build all three images

```bash
cmake -B build-arm -DTARGET=stm32f411 -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake -DCMAKE_BUILD_TYPE=Release
cmake --build build-arm -j
ls build-arm/firmware*.bin    # firmware.bin  firmware_imu.bin  firmware_bench.bin
```

Flashing writes only the sectors the image needs, so the stored level offset (flash sector 7)
survives. **`st-flash erase` wipes it.**

---

## Stage A: IMU only (`firmware_imu.bin`, motors cannot run)

```bash
st-flash write build-arm/firmware_imu.bin 0x08000000
python3 tools/tune.py /dev/tty.usbserial-XXXX --imu-watch
```

LED: **slow blink** = IMU streaming, **fast blink** = IMU init failed.

- [ ] `init=ok who_am_i=0x68`.
      `no_response`: check wiring, the pull-ups and the AD0 address.
      `wrong_device`: another IMU answered (e.g. 0x70 is an MPU-6500), so the driver needs adapting.
      `config_mismatch`: a register did not take; usually a bad connection.
- [ ] `rate` ≈ **1000 Hz**, and `i2c_errors` stays constant.
- [ ] Board lying flat and still: `|a|` ≈ **1.00 g** (0.97–1.03), gyro within about ±3 °/s.
      Larger gyro offsets still work (boot calibration removes them) but suggest a poor part.
- [ ] **Pitch sign (the important one):** tilt the robot's top **forward** (the direction it will
      drive). `BODY pitch from accel` must go **positive**. Tilt backward: negative.
- [ ] **Gyro sign:** while tipping forward, the pitch-axis gyro (sensor axis that maps to body y)
      reads **positive**. With the default identity mounting that is the middle gyro value.
- [ ] Tilting left/right (roll) barely changes the body pitch.
- [ ] Temperature is plausible (room temperature + a few °C).
- [ ] Leave it still for 5 minutes: nothing drifts away and there are no new I2C errors.

If a sign is wrong, fix `config::kImuToBody` (not the driver), rebuild, and repeat stage A.

---

## Stage B: full loop, motor outputs forced off (`firmware_bench.bin`)

```bash
st-flash write build-arm/firmware_bench.bin 0x08000000
python3 tools/tune.py /dev/tty.usbserial-XXXX --timing-watch     # commands can be typed meanwhile
```

LED: slow blink = idle/armed, **4 Hz blink = BALANCING (bench)**, fast blink = FAULT.

- [ ] Keep the robot still for the first second: `[state] CALIBRATING` → `IDLE` (gyro calibration).
      If it stays CALIBRATING it was moved, or the IMU is not delivering samples (see stage A).
- [ ] **Battery reading:** compare `batt=` with a multimeter on the supply. If it is off, fix
      `board::kBatteryDividerRatio`. Below 10.5 V for 0.5 s the firmware raises `battery_low`
      (a bench supply set to 12 V is fine).
- [ ] **Encoder signs:** turn each wheel **forward** by hand (the way it turns when the robot drives
      forward). `wheel L/R` for that wheel must go **positive**. If not, flip
      `config::kEncoderDirLeft/Right`.
- [ ] **Estimator + controller signs:** hold the robot upright, type `arm`. You get `[ack ] ARM` and
      then `[state] BALANCING` once |pitch| < 5°. Lean it slightly **forward**: `duty L/R` goes
      **positive** (the controller wants the wheels to drive forward to catch it). Lean back:
      negative. Nothing moves; the driver is in standby.
- [ ] **Timing:** while BALANCING, read `[TIMING]`. Record the **max exec** time. It must be well
      under **400 µs** (the static estimate is ≲ 60 µs). `overruns=0` and `missed periods=0`.
      Write the measured number into CLAUDE.md section 6.
- [ ] **Fall detection:** tip the robot past 45°: `[state] FAULT faults: fall`, and duty drops to 0
      immediately. Type `clear` (works lying down) → `IDLE`. `arm` is refused (`NACK rejected`)
      while a non-fall fault is active.
- [ ] **Level calibration:** in IDLE, hold the robot exactly at its balance point (the angle where
      it would stay up by itself), type `level`, keep still for 1 s. `state` then shows pitch ≈ 0.
      Power-cycle and check it still reads ≈ 0 (the offset is stored in flash).
- [ ] Optional: unplug the IMU INT wire while BALANCING: FAULT within a few ms (`imu_invalid`).

---

## Stage C: motors live, WHEELS OFF THE GROUND (`firmware.bin`)

> Wheels in the air, chassis propped, current limit on, hand on the supply switch.

```bash
st-flash write build-arm/firmware.bin 0x08000000
python3 tools/tune.py /dev/tty.usbserial-XXXX                    # live plot + console
```

LED: solid = BALANCING (motors live).

- [ ] Power-up: wheels stay still through CALIBRATING and IDLE (the driver is in standby).
- [ ] Hold the chassis upright, `arm`, then lean it **a few degrees forward**. Both wheels must start
      turning **forward** (top of the tyre moving forward), and `wheel L/R` must read positive.
      Judge by the **first reaction**: with the wheels in the air nothing loads them, so the
      velocity loop soon reverses them. That is expected, not a bug.
  - A wheel turns **backward**: flip that side's `config::kMotorDirLeft/Right`.
  - A wheel turns forward but its `wheel` reading is **negative**: the encoder sign is wrong for
    that side (stage B missed it): flip `config::kEncoderDir*`.
  - Both wheels turn backward **and** stage B showed positive duty for a forward lean: the motor
    wires are swapped on both sides; flip both motor directions.
- [ ] `disarm`: wheels stop immediately (the driver goes to standby).
- [ ] Tip past 45° while armed: FAULT, wheels stop.

After any sign change: rebuild, then **repeat stage B and C**.

---

## Stage D: first balance (on the floor)

- [ ] The gains are still the **sim-tuned defaults for placeholder physics** (mass, CoM height,
      motor constants). If you can, measure the real values, put them in
      `config/robot_config.hpp`, re-tune in the sim (CLAUDE.md section 10) and re-run `ctest`
      before this stage.
- [ ] Battery or supply able to deliver the stall current (~2 A per motor with the placeholder
      motors). Raise the bench-supply limit accordingly, or use the battery.
- [ ] Clear floor, robot held loosely by the top with both hands. Hold it at its balance point,
      `arm`, and let go **gently**. Keep your hands close.
- [ ] If it oscillates, runs away or fights you: `disarm` (or let it fall: it faults at 45°).
- [ ] Tune live with `set`, for example `set akp 12` or `set akd 0.3`; `gains` shows the current
      set. Gains are not saved: copy good values into `config/default_gains.hpp`.
  - Fast oscillation, buzzing: lower `akp`, raise `akd` a little.
  - Slow, mushy, falls over: raise `akp`.
  - Drifts away or a slow rocking that grows: lower `vkp`/`vki`.
- [ ] Once it holds position: drive gently with `drive 0.1 0`, then `stop`.

---

## Reference

**LED patterns** (`firmware.bin`): slow blink idle/armed · solid balancing · fast blink fault.
`firmware_bench.bin`: 4 Hz blink while balancing. `firmware_imu.bin`: slow blink streaming,
fast blink IMU init failed.

**Fault flags** (`faults` in `state`): `fall` tilt > 45° · `imu_invalid` more than 3 missing
samples in a row · `imu_implausible` NaN or near full scale · `deadline` control ISR overran 3×
in a row or missed a period while balancing · `battery_low` < 10.5 V for 0.5 s.
Leaving FAULT needs `clear` with no fault other than `fall` still active; it always returns to
IDLE, never straight back to balancing.

**If the board seems dead:** a CPU fault or a stalled control loop turns the motors off and the
watchdog (~20 ms) resets the MCU. Repeated resets point at a crash early in boot: connect the
ST-Link and debug with the bench image.
