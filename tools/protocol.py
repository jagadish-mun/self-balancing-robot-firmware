"""Host side of the robot wire protocol. Mirrors core/telemetry/protocol.hpp exactly.

Frame:  A5 5A | msg_id u8 | len u8 | payload | crc16 LE
CRC:    CRC-16/CCITT-FALSE over msg_id, len, payload. Fields little-endian, floats f32, SI units.
"""
import struct

SYNC0, SYNC1 = 0xA5, 0x5A
MAX_PAYLOAD = 64

STATE, TIMING, GAINS, IMU_RAW = 0x01, 0x02, 0x03, 0x04
SET_GAINS, ARM, DISARM, CLEAR_FAULT, CALIBRATE_LEVEL, DRIVE, GET_GAINS = range(0x10, 0x17)
ACK, NACK = 0x20, 0x21

STATE_NAMES = ["BOOT", "CALIBRATING", "IDLE", "ARMED", "BALANCING", "FAULT"]
FAULT_BITS = {0x01: "fall", 0x02: "imu_invalid", 0x04: "imu_implausible", 0x08: "deadline",
              0x10: "battery_low"}
NACK_REASONS = {1: "bad_length", 2: "bad_value", 3: "rejected", 4: "unknown"}
MSG_NAMES = {STATE: "STATE", TIMING: "TIMING", GAINS: "GAINS", IMU_RAW: "IMU_RAW",
             SET_GAINS: "SET_GAINS",
             ARM: "ARM", DISARM: "DISARM", CLEAR_FAULT: "CLEAR_FAULT",
             CALIBRATE_LEVEL: "CALIBRATE_LEVEL", DRIVE: "DRIVE", GET_GAINS: "GET_GAINS",
             ACK: "ACK", NACK: "NACK"}
# Order of the 10 floats in GAINS / SET_GAINS.
GAIN_NAMES = ["akp", "aki", "akd", "vkp", "vki", "vkd", "ykp", "yki", "ykd", "vff"]

_STATE_FMT = "<IBII10f"  # 53 bytes
_STATE_FIELDS = ["t_ms", "state", "active_faults", "latched_faults", "pitch_rad",
                 "pitch_rate_rad_s", "pitch_sp_rad", "velocity_mps", "velocity_sp_mps",
                 "wheel_left_rad_s", "wheel_right_rad_s", "duty_left", "duty_right",
                 "battery_v"]
_TIMING_FMT = "<9I"  # 36 bytes
_TIMING_FIELDS = ["cpu_hz", "ticks", "exec_min_cycles", "exec_max_cycles", "exec_mean_cycles",
                  "max_jitter_cycles", "overruns", "missed_periods", "consecutive_overruns"]
_GAINS_FMT = "<10f"  # 40 bytes
_IMU_RAW_FMT = "<IBBII8f"  # 46 bytes
IMU_INIT_RESULTS = ["ok", "no_response", "wrong_device", "config_mismatch"]


def crc16(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def encode(msg_id, payload=b""):
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too long")
    body = bytes([msg_id, len(payload)]) + payload
    return bytes([SYNC0, SYNC1]) + body + struct.pack("<H", crc16(body))


def encode_set_gains(gains):
    if len(gains) != len(GAIN_NAMES):
        raise ValueError("need %d gains" % len(GAIN_NAMES))
    return encode(SET_GAINS, struct.pack(_GAINS_FMT, *gains))


def encode_drive(velocity_mps, yaw_rate_rad_s):
    return encode(DRIVE, struct.pack("<ff", velocity_mps, yaw_rate_rad_s))


def decode_state(payload):
    return dict(zip(_STATE_FIELDS, struct.unpack(_STATE_FMT, payload)))


def decode_timing(payload):
    return dict(zip(_TIMING_FIELDS, struct.unpack(_TIMING_FMT, payload)))


def decode_imu_raw(payload):
    v = struct.unpack(_IMU_RAW_FMT, payload)
    return {"t_us": v[0], "init_result": v[1], "who_am_i": v[2], "sample_count": v[3],
            "i2c_errors": v[4], "accel_mps2": v[5:8], "gyro_rad_s": v[8:11], "temp_c": v[11],
            "accel_pitch_rad": v[12]}


def decode_gains(payload):
    return list(struct.unpack(_GAINS_FMT, payload))


def fault_names(mask):
    return [name for bit, name in FAULT_BITS.items() if mask & bit] or ["none"]


class Parser:
    """Byte-stream frame parser; same state machine (and resync rules) as the firmware."""

    def __init__(self):
        self._st = "sync0"
        self._id = 0
        self._len = 0
        self._buf = bytearray()
        self._crc_lo = 0
        self.crc_errors = 0
        self.length_errors = 0

    def feed(self, data):
        """Returns a list of (msg_id, payload_bytes) for every complete, valid frame."""
        frames = []
        for b in data:
            st = self._st
            if st == "sync0":
                if b == SYNC0:
                    self._st = "sync1"
            elif st == "sync1":
                if b == SYNC1:
                    self._st = "id"
                elif b != SYNC0:
                    self._st = "sync0"
            elif st == "id":
                self._id = b
                self._st = "len"
            elif st == "len":
                if b > MAX_PAYLOAD:
                    self.length_errors += 1
                    self._st = "sync0"
                else:
                    self._len = b
                    self._buf = bytearray()
                    self._st = "payload" if b else "crc_lo"
            elif st == "payload":
                self._buf.append(b)
                if len(self._buf) == self._len:
                    self._st = "crc_lo"
            elif st == "crc_lo":
                self._crc_lo = b
                self._st = "crc_hi"
            else:  # crc_hi
                self._st = "sync0"
                rx = self._crc_lo | (b << 8)
                if crc16(bytes([self._id, self._len]) + self._buf) == rx:
                    frames.append((self._id, bytes(self._buf)))
                else:
                    self.crc_errors += 1
        return frames
