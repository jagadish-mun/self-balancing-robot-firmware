#pragma once
// Telemetry / command wire format (CLAUDE.md section 9). Pure, heap-free, host-testable.
//
// Frame:  0xA5 0x5A | msg_id u8 | len u8 | payload[len] | crc16 (little-endian)
// CRC:    CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, xorout 0) over
//         msg_id, len and payload (NOT the sync bytes). Check value "123456789" -> 0x29B1.
// Fields: little-endian; floats are IEEE-754 binary32. Wire units are SI (rad, m/s); degrees
//         appear only in the host tool's display. Payload length is capped at kMaxPayload.
//
// Payloads (exact lengths; anything else is NACKed with kBadLength):
//   STATE    0x01 dev->host 53 B  u32 t_ms, u8 state, u32 active_faults, u32 latched_faults,
//                                 f32 pitch, pitch_rate, pitch_sp, velocity, velocity_sp,
//                                 wheel_left, wheel_right, duty_left, duty_right, battery_v
//   TIMING   0x02 dev->host 36 B  u32 cpu_hz, ticks, exec_min, exec_max, exec_mean (cycles),
//                                 max_jitter (cycles), overruns, missed_periods, consecutive
//   GAINS    0x03 dev->host 40 B  same layout as SET_GAINS (reply to GET_GAINS)
//   IMU_RAW  0x04 dev->host 46 B  IMU bring-up stream: u32 t_us, u8 init_result, u8 who_am_i,
//                                 u32 sample_count, u32 i2c_errors, f32 ax, ay, az (m/s^2),
//                                 gx, gy, gz (rad/s) -- SENSOR frame --, temp_c,
//                                 accel_pitch (rad, BODY frame after config::kImuToBody)
//   SET_GAINS 0x10 host->dev 40 B f32 angle kp,ki,kd, velocity kp,ki,kd, yaw kp,ki,kd, vel_ff
//   ARM 0x11, DISARM 0x12, CLEAR_FAULT 0x13, CALIBRATE_LEVEL 0x14, GET_GAINS 0x16: empty
//   DRIVE    0x15 host->dev  8 B  f32 velocity_mps, f32 yaw_rate_rad_s
//   ACK      0x20 dev->host  1 B  u8 msg_id acknowledged
//   NACK     0x21 dev->host  2 B  u8 msg_id, u8 NackReason
#include <array>
#include <cstddef>
#include <cstdint>

#include "core/control/balance_controller.hpp"
#include "core/timing/deadline_monitor.hpp"

namespace core::telemetry {

inline constexpr uint8_t kSync0 = 0xA5;
inline constexpr uint8_t kSync1 = 0x5A;
inline constexpr size_t kMaxPayload = 64;  // longest message is STATE (53 B)
inline constexpr size_t kOverhead = 6;     // 2 sync + id + len + 2 crc
inline constexpr size_t kMaxFrame = kMaxPayload + kOverhead;

enum class MsgId : uint8_t {
  kNone = 0x00,  // reserved: never sent (value of a default-initialised Frame)
  kState = 0x01,
  kTiming = 0x02,
  kGains = 0x03,
  kImuRaw = 0x04,
  kSetGains = 0x10,
  kArm = 0x11,
  kDisarm = 0x12,
  kClearFault = 0x13,
  kCalibrateLevel = 0x14,
  kDrive = 0x15,
  kGetGains = 0x16,
  kAck = 0x20,
  kNack = 0x21,
};

enum class NackReason : uint8_t {
  kBadLength = 1,  // payload length wrong for this msg_id
  kBadValue = 2,   // NaN/inf or out of range
  kRejected = 3,   // not allowed in the current state (e.g. ARM while not IDLE)
  kUnknown = 4,    // unknown or device->host msg_id
};

using FrameBuffer = std::array<uint8_t, kMaxFrame>;

struct Frame {
  MsgId id;
  uint8_t len;
  std::array<uint8_t, kMaxPayload> payload;
};

uint16_t crc16_ccitt(const uint8_t* data, size_t n, uint16_t crc = 0xFFFF);

// Writes a complete frame into `out`; returns its length (0 if len > kMaxPayload).
size_t encode_frame(MsgId id, const uint8_t* payload, size_t len, FrameBuffer& out);

// Byte-at-a-time receiver (UART RX path). O(1) per byte, no allocation. After a CRC or length
// error it resynchronises by hunting for the next sync pair.
class FrameParser {
 public:
  // Returns true when `b` completed a valid frame, now available in `out`.
  bool feed(uint8_t b, Frame& out);
  [[nodiscard]] uint32_t crc_errors() const { return crc_errors_; }
  [[nodiscard]] uint32_t length_errors() const { return length_errors_; }

 private:
  enum class St : uint8_t { kWaitSync0, kWaitSync1, kId, kLen, kPayload, kCrcLo, kCrcHi };
  St st_ = St::kWaitSync0;
  Frame cur_{};
  size_t idx_ = 0;
  uint16_t rx_crc_ = 0;
  uint32_t crc_errors_ = 0;
  uint32_t length_errors_ = 0;
};

// ---- Typed messages ---------------------------------------------------------------------------

struct StateMsg {
  uint32_t t_ms;
  uint8_t state;
  uint32_t active_faults;
  uint32_t latched_faults;
  float pitch_rad;
  float pitch_rate_rad_s;
  float pitch_sp_rad;
  float velocity_mps;
  float velocity_sp_mps;
  float wheel_left_rad_s;
  float wheel_right_rad_s;
  float duty_left;
  float duty_right;
  float battery_v;
};

struct ImuRawMsg {
  uint32_t t_us;
  uint8_t init_result;
  uint8_t who_am_i;
  uint32_t sample_count;
  uint32_t i2c_errors;
  float accel_mps2[3];
  float gyro_rad_s[3];
  float temp_c;
  float accel_pitch_rad;
};

struct DriveMsg {
  float velocity_mps;
  float yaw_rate_rad_s;
};

size_t encode_state(const StateMsg& m, FrameBuffer& out);
size_t encode_timing(uint32_t cpu_hz, const timing::TimingStats& t, FrameBuffer& out);
size_t encode_gains(MsgId id, const control::BalanceGains& g, FrameBuffer& out);  // GAINS/SET_
size_t encode_drive(const DriveMsg& m, FrameBuffer& out);
size_t encode_imu_raw(const ImuRawMsg& m, FrameBuffer& out);
size_t encode_empty(MsgId id, FrameBuffer& out);
size_t encode_ack(MsgId acked, FrameBuffer& out);
size_t encode_nack(MsgId msg, NackReason why, FrameBuffer& out);

// Decoders check id and exact length; they do not range-check values (TelemetryLink does).
bool decode_state(const Frame& f, StateMsg& m);
bool decode_timing(const Frame& f, uint32_t& cpu_hz, timing::TimingStats& t);
bool decode_gains(const Frame& f, control::BalanceGains& g);  // accepts GAINS or SET_GAINS
bool decode_drive(const Frame& f, DriveMsg& m);
bool decode_imu_raw(const Frame& f, ImuRawMsg& m);

}  // namespace core::telemetry
