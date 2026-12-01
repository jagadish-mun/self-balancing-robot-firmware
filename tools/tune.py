#!/usr/bin/env python3
"""Live telemetry plot + command console for the balancing robot (CLAUDE.md section 9).

    python3 tools/tune.py /dev/tty.usbserial-XXXX            # real robot (UART, 921600 baud)
    ./build-host/sim/sim_main --serve                        # or the real-time sim on a pty...
    python3 tools/tune.py /dev/ttys003                       # ...and connect to the path it prints
    echo "arm; sleep 3; state" | python3 tools/tune.py PORT --no-plot   # scripted / headless
    python3 tools/tune.py PORT --imu-watch      # IMU bring-up image: print IMU_RAW twice a second
    python3 tools/tune.py PORT --timing-watch   # bench image: state + ISR timing once a second
                                                # (type commands meanwhile, e.g. "arm")

Commands (stdin, one per line or separated by ';'):
    arm | disarm | clear | level          state-machine commands (level = CALIBRATE_LEVEL)
    drive V W                             V m/s, W rad/s yaw rate; re-sent at 20 Hz until 'stop'
    stop                                  drive 0 0, then stop sending (robot holds position)
    gains                                 read and print the current gains
    set NAME VALUE [NAME VALUE ...]       change gains by name: akp aki akd vkp vki vkd ykp yki ykd vff
    state | timing                        print the latest STATE / TIMING frame
    imu                                   print the latest IMU_RAW frame (firmware_imu.elf)
    sleep S                               wait S seconds (for scripts)
    quit
SAFETY: before 'arm' on the real robot, lift the wheels off the ground for first tests.
"""
import argparse
import collections
import math
import sys
import threading
import time

import serial  # pyserial

import protocol as p

DEG = 180.0 / math.pi


class Robot:
    """Owns the serial port; a reader thread keeps the latest telemetry."""

    def __init__(self, port, baud, history_s):
        try:
            self.ser = serial.Serial(port, baud, timeout=0.05)
        except OSError:
            # macOS sets non-standard rates (921600) via an ioctl that pseudo-terminals reject.
            # Baud is meaningless on a pty (sim_main --serve), so fall back to a standard rate.
            self.ser = serial.Serial(port, 115200, timeout=0.05)
            print("note: %s rejected %d baud; using 115200 (fine for a pty / the sim)"
                  % (port, baud), flush=True)
        self.parser = p.Parser()
        self.lock = threading.Lock()
        self.state = None
        self.timing = None
        self.imu = None
        self.imu_rate_hz = 0.0
        self._imu_prev = None  # (t_us, sample_count) for the data-rate estimate
        self.gains = None
        self.gains_event = threading.Event()
        self.hist = collections.deque(maxlen=int(history_s * 100))  # STATE arrives at 100 Hz
        self.drive = None  # (v, w) being re-sent, or None
        self.running = True
        threading.Thread(target=self._reader, daemon=True).start()
        threading.Thread(target=self._driver, daemon=True).start()

    def send(self, frame):
        self.ser.write(frame)

    def _reader(self):
        last_state_name = None
        while self.running:
            data = self.ser.read(512)
            for msg_id, payload in self.parser.feed(data):
                if msg_id == p.STATE:
                    s = p.decode_state(payload)
                    with self.lock:
                        self.state = s
                        self.hist.append(s)
                    name = p.STATE_NAMES[s["state"]] if s["state"] < len(p.STATE_NAMES) else "?"
                    if name != last_state_name:
                        extra = ""
                        if name == "FAULT":
                            extra = "  faults: " + ",".join(p.fault_names(s["latched_faults"]))
                        print("[state] %s%s" % (name, extra), flush=True)
                        last_state_name = name
                elif msg_id == p.IMU_RAW:
                    m = p.decode_imu_raw(payload)
                    with self.lock:
                        if self._imu_prev is not None:
                            dt_us = (m["t_us"] - self._imu_prev[0]) & 0xFFFFFFFF
                            if dt_us > 0:
                                n = (m["sample_count"] - self._imu_prev[1]) & 0xFFFFFFFF
                                rate = n * 1e6 / dt_us
                                self.imu_rate_hz = (rate if self.imu_rate_hz == 0.0 else
                                                    0.9 * self.imu_rate_hz + 0.1 * rate)
                        self._imu_prev = (m["t_us"], m["sample_count"])
                        self.imu = m
                elif msg_id == p.TIMING:
                    with self.lock:
                        self.timing = p.decode_timing(payload)
                elif msg_id == p.GAINS:
                    with self.lock:
                        self.gains = p.decode_gains(payload)
                    self.gains_event.set()
                elif msg_id == p.ACK:
                    if payload[0] != p.DRIVE:  # DRIVE is acked 20x per second; keep quiet
                        print("[ack ] %s" % p.MSG_NAMES.get(payload[0], hex(payload[0])),
                              flush=True)
                elif msg_id == p.NACK:
                    print("[NACK] %s: %s" % (p.MSG_NAMES.get(payload[0], hex(payload[0])),
                                             p.NACK_REASONS.get(payload[1], payload[1])),
                          flush=True)

    def _driver(self):
        # The firmware decelerates to zero if DRIVE stops for 500 ms, so keep re-sending it.
        while self.running:
            d = self.drive
            if d is not None:
                self.send(p.encode_drive(*d))
            time.sleep(0.05)

    def read_gains(self, timeout=1.0):
        self.gains_event.clear()
        self.send(p.encode(p.GET_GAINS))
        if not self.gains_event.wait(timeout):
            return None
        with self.lock:
            return list(self.gains)


def format_state(s):
    name = p.STATE_NAMES[s["state"]] if s["state"] < len(p.STATE_NAMES) else "?"
    return ("t=%.2fs %-11s pitch=%+.2f deg (sp %+.2f) rate=%+.1f deg/s  v=%+.3f m/s (sp %+.2f)  "
            "wheel L/R=%+.1f/%+.1f rad/s  duty L/R=%+.2f/%+.2f  batt=%.2f V  "
            "faults active=%s latched=%s" % (
                s["t_ms"] / 1000.0, name, s["pitch_rad"] * DEG, s["pitch_sp_rad"] * DEG,
                s["pitch_rate_rad_s"] * DEG, s["velocity_mps"], s["velocity_sp_mps"],
                s["wheel_left_rad_s"], s["wheel_right_rad_s"],
                s["duty_left"], s["duty_right"], s["battery_v"],
                ",".join(p.fault_names(s["active_faults"])),
                ",".join(p.fault_names(s["latched_faults"]))))


def format_timing(t):
    us = 1e6 / t["cpu_hz"]
    return ("ticks=%d exec min/mean/max = %.1f/%.1f/%.1f us (budget 400)  max jitter=%.1f us  "
            "overruns=%d missed periods=%d" % (
                t["ticks"], t["exec_min_cycles"] * us, t["exec_mean_cycles"] * us,
                t["exec_max_cycles"] * us, t["max_jitter_cycles"] * us, t["overruns"],
                t["missed_periods"]))


def format_imu(m, rate_hz):
    a, g = m["accel_mps2"], m["gyro_rad_s"]
    anorm = math.sqrt(sum(x * x for x in a)) / 9.80665
    init = p.IMU_INIT_RESULTS[m["init_result"]] if m["init_result"] < 4 else "?"
    return ("init=%s who_am_i=0x%02X rate=%.0f Hz samples=%d i2c_errors=%d | "
            "accel[sensor] %+6.2f %+6.2f %+6.2f m/s^2 (|a|=%.3f g) | "
            "gyro[sensor] %+7.2f %+7.2f %+7.2f deg/s | temp %.1f C | "
            "BODY pitch from accel %+6.2f deg (+ = leaning forward)" % (
                init, m["who_am_i"], rate_hz, m["sample_count"], m["i2c_errors"],
                a[0], a[1], a[2], anorm, g[0] * DEG, g[1] * DEG, g[2] * DEG, m["temp_c"],
                m["accel_pitch_rad"] * DEG))


def run_command(robot, line):
    """Executes one command. Returns False to quit."""
    parts = line.split()
    if not parts:
        return True
    cmd, args = parts[0].lower(), parts[1:]
    simple = {"arm": p.ARM, "disarm": p.DISARM, "clear": p.CLEAR_FAULT,
              "level": p.CALIBRATE_LEVEL}
    try:
        if cmd in simple:
            robot.send(p.encode(simple[cmd]))
        elif cmd == "drive":
            robot.drive = (float(args[0]), float(args[1]) if len(args) > 1 else 0.0)
        elif cmd == "stop":
            robot.drive = None
            robot.send(p.encode_drive(0.0, 0.0))
        elif cmd == "gains":
            g = robot.read_gains()
            print("[gains] " + ("no reply" if g is None else
                                "  ".join("%s=%g" % kv for kv in zip(p.GAIN_NAMES, g))),
                  flush=True)
        elif cmd == "set":
            if len(args) % 2:
                raise ValueError("set needs NAME VALUE pairs")
            g = robot.read_gains()
            if g is None:
                print("[set ] could not read current gains", flush=True)
                return True
            for name, value in zip(args[::2], args[1::2]):
                g[p.GAIN_NAMES.index(name)] = float(value)
            robot.send(p.encode_set_gains(g))
        elif cmd == "state":
            with robot.lock:
                s = robot.state
            print("[STATE] " + (format_state(s) if s else "none yet"), flush=True)
        elif cmd == "imu":
            with robot.lock:
                m, rate = robot.imu, robot.imu_rate_hz
            print("[IMU] " + (format_imu(m, rate) if m else "no IMU_RAW frames (flash "
                                                           "firmware_imu.bin)"), flush=True)
        elif cmd == "timing":
            with robot.lock:
                t = robot.timing
            print("[TIMING] " + (format_timing(t) if t else "none yet"), flush=True)
        elif cmd == "sleep":
            time.sleep(float(args[0]))
        elif cmd in ("quit", "exit"):
            return False
        else:
            print("unknown command: %s (see the docstring at the top of tune.py)" % cmd,
                  flush=True)
    except (IndexError, ValueError) as e:
        print("bad command %r: %s" % (line, e), flush=True)
    return True


def command_loop(robot):
    for raw in sys.stdin:
        for line in raw.split(";"):
            if not run_command(robot, line.strip()):
                robot.running = False
                return
    robot.running = False


def plot_loop(robot, window_s):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    fig, ax = plt.subplots(3, 1, sharex=True, figsize=(10, 7))
    lines = {
        "pitch": ax[0].plot([], [], label="pitch")[0],
        "pitch_sp": ax[0].plot([], [], "--", label="pitch setpoint")[0],
        "vel": ax[1].plot([], [], label="velocity")[0],
        "vel_sp": ax[1].plot([], [], "--", label="velocity setpoint")[0],
        "dl": ax[2].plot([], [], label="duty L")[0],
        "dr": ax[2].plot([], [], "--", label="duty R")[0],
    }
    ax[0].set_ylabel("deg")
    ax[1].set_ylabel("m/s")
    ax[2].set_ylabel("duty")
    ax[2].set_xlabel("t (s)")
    for a in ax:
        a.grid(True, alpha=0.3)
        a.legend(loc="upper left", fontsize=8)

    def update(_):
        with robot.lock:
            h = list(robot.hist)
        if not h:
            return lines.values()
        t = [s["t_ms"] / 1000.0 for s in h]
        series = {
            "pitch": [s["pitch_rad"] * DEG for s in h],
            "pitch_sp": [s["pitch_sp_rad"] * DEG for s in h],
            "vel": [s["velocity_mps"] for s in h],
            "vel_sp": [s["velocity_sp_mps"] for s in h],
            "dl": [s["duty_left"] for s in h],
            "dr": [s["duty_right"] for s in h],
        }
        for k, ln in lines.items():
            ln.set_data(t, series[k])
        for a in ax:
            a.relim()
            a.autoscale_view()
        ax[0].set_xlim(max(0.0, t[-1] - window_s), max(window_s, t[-1]))
        fig.suptitle(format_state(h[-1])[:110], fontsize=8)
        return lines.values()

    _anim = FuncAnimation(fig, update, interval=100, cache_frame_data=False)  # keep a reference
    plt.show()
    robot.running = False


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--no-plot", action="store_true", help="console only (no matplotlib window)")
    ap.add_argument("--window", type=float, default=10.0, help="seconds of history to plot")
    ap.add_argument("--imu-watch", action="store_true",
                    help="IMU bring-up: print IMU_RAW twice a second until Ctrl-C")
    ap.add_argument("--timing-watch", action="store_true",
                    help="bench image: print state and ISR timing every second; stdin commands "
                         "still work")
    args = ap.parse_args()

    robot = Robot(args.port, args.baud, max(args.window, 30.0))
    print("connected to %s. SAFETY: wheels off the ground for first tests. Type commands; "
          "'quit' to exit." % args.port, flush=True)
    if args.timing_watch:
        threading.Thread(target=command_loop, args=(robot,), daemon=True).start()
        try:
            while robot.running:
                time.sleep(1.0)
                run_command(robot, "state")
                run_command(robot, "timing")
        except KeyboardInterrupt:
            pass
    elif args.imu_watch:
        try:
            while True:
                time.sleep(0.5)
                run_command(robot, "imu")
        except KeyboardInterrupt:
            pass
    elif args.no_plot:
        command_loop(robot)
    else:
        threading.Thread(target=command_loop, args=(robot,), daemon=True).start()
        plot_loop(robot, args.window)
    robot.drive = None
    time.sleep(0.1)
    robot.ser.close()


if __name__ == "__main__":
    main()
