#include "core/telemetry/protocol.hpp"

#include <cstring>

namespace core::telemetry {

namespace {

// Little-endian field writer/reader over a fixed buffer. Bounds are guaranteed by the callers'
// fixed payload sizes (checked by the static_asserts / length checks below).
class Writer {
 public:
  explicit Writer(uint8_t* p) : p_(p) {}
  void u8(uint8_t v) { p_[n_++] = v; }
  void u32(uint32_t v) {
    for (unsigned i = 0; i < 4u; ++i) p_[n_++] = static_cast<uint8_t>(v >> (8u * i));
  }
  void f32(float v) {
    uint32_t bits = 0;
    std::memcpy(&bits, &v, sizeof bits);
    u32(bits);
  }
  [[nodiscard]] size_t size() const { return n_; }

 private:
  uint8_t* p_;
  size_t n_ = 0;
};

class Reader {
 public:
  explicit Reader(const uint8_t* p) : p_(p) {}
  uint8_t u8() { return p_[n_++]; }
  uint32_t u32() {
    uint32_t v = 0;
    for (unsigned i = 0; i < 4u; ++i) v |= static_cast<uint32_t>(p_[n_++]) << (8u * i);
    return v;
  }
  float f32() {
    const uint32_t bits = u32();
    float v = 0.0f;
    std::memcpy(&v, &bits, sizeof v);
    return v;
  }

 private:
  const uint8_t* p_;
  size_t n_ = 0;
};

constexpr size_t kF32 = 4;
constexpr size_t kU32 = 4;
constexpr size_t kStateLen = kU32 + 1 + kU32 + kU32 + 10 * kF32;
constexpr size_t kTimingLen = 9 * kU32;
constexpr size_t kGainsLen = 10 * kF32;
constexpr size_t kDriveLen = 2 * kF32;
constexpr size_t kImuRawLen = kU32 + 1 + 1 + kU32 + kU32 + 8 * kF32;
static_assert(kImuRawLen == 46 && kImuRawLen <= kMaxPayload, "IMU_RAW layout changed");
static_assert(kStateLen == 53 && kStateLen <= kMaxPayload, "STATE layout changed");
static_assert(kTimingLen <= kMaxPayload && kGainsLen <= kMaxPayload, "payload too long");

template <size_t N, class Fill>
size_t encode_fixed(MsgId id, FrameBuffer& out, Fill&& fill) {
  std::array<uint8_t, N> p{};
  Writer w(p.data());
  fill(w);
  return encode_frame(id, p.data(), w.size(), out);
}

}  // namespace

uint16_t crc16_ccitt(const uint8_t* data, size_t n, uint16_t crc) {
  uint32_t c = crc;  // work in 32 bits: uint16_t would promote to signed int
  for (size_t i = 0; i < n; ++i) {
    c ^= static_cast<uint32_t>(data[i]) << 8u;
    for (int bit = 0; bit < 8; ++bit) {
      c = (c & 0x8000u) != 0u ? (c << 1u) ^ 0x1021u : c << 1u;
    }
    c &= 0xFFFFu;
  }
  return static_cast<uint16_t>(c);
}

size_t encode_frame(MsgId id, const uint8_t* payload, size_t len, FrameBuffer& out) {
  if (len > kMaxPayload) return 0;
  out[0] = kSync0;
  out[1] = kSync1;
  out[2] = static_cast<uint8_t>(id);
  out[3] = static_cast<uint8_t>(len);
  if (len > 0) std::memcpy(&out[4], payload, len);
  const uint16_t crc = crc16_ccitt(&out[2], len + 2);
  out[4 + len] = static_cast<uint8_t>(crc & 0xFFu);
  out[5 + len] = static_cast<uint8_t>(crc >> 8u);
  return len + kOverhead;
}

bool FrameParser::feed(uint8_t b, Frame& out) {
  switch (st_) {
    case St::kWaitSync0:
      if (b == kSync0) st_ = St::kWaitSync1;
      return false;
    case St::kWaitSync1:
      if (b == kSync1) {
        st_ = St::kId;
      } else if (b != kSync0) {  // "A5 A5 5A" still syncs
        st_ = St::kWaitSync0;
      }
      return false;
    case St::kId:
      cur_.id = static_cast<MsgId>(b);
      st_ = St::kLen;
      return false;
    case St::kLen:
      if (b > kMaxPayload) {
        ++length_errors_;
        st_ = St::kWaitSync0;
        return false;
      }
      cur_.len = b;
      idx_ = 0;
      st_ = b == 0 ? St::kCrcLo : St::kPayload;
      return false;
    case St::kPayload:
      cur_.payload[idx_++] = b;
      if (idx_ == cur_.len) st_ = St::kCrcLo;
      return false;
    case St::kCrcLo:
      rx_crc_ = b;
      st_ = St::kCrcHi;
      return false;
    case St::kCrcHi: {
      st_ = St::kWaitSync0;
      rx_crc_ =
          static_cast<uint16_t>(static_cast<uint32_t>(rx_crc_) | (static_cast<uint32_t>(b) << 8u));
      const std::array<uint8_t, 2> hdr{static_cast<uint8_t>(cur_.id), cur_.len};
      const uint16_t crc =
          crc16_ccitt(cur_.payload.data(), cur_.len, crc16_ccitt(hdr.data(), hdr.size()));
      if (crc != rx_crc_) {
        ++crc_errors_;
        return false;
      }
      out = cur_;
      return true;
    }
  }
  return false;
}

size_t encode_state(const StateMsg& m, FrameBuffer& out) {
  return encode_fixed<kStateLen>(MsgId::kState, out, [&](Writer& w) {
    w.u32(m.t_ms);
    w.u8(m.state);
    w.u32(m.active_faults);
    w.u32(m.latched_faults);
    for (const float v :
         {m.pitch_rad, m.pitch_rate_rad_s, m.pitch_sp_rad, m.velocity_mps, m.velocity_sp_mps,
          m.wheel_left_rad_s, m.wheel_right_rad_s, m.duty_left, m.duty_right, m.battery_v}) {
      w.f32(v);
    }
  });
}

size_t encode_timing(uint32_t cpu_hz, const timing::TimingStats& t, FrameBuffer& out) {
  return encode_fixed<kTimingLen>(MsgId::kTiming, out, [&](Writer& w) {
    for (const uint32_t v :
         {cpu_hz, t.ticks, t.exec_min_cycles, t.exec_max_cycles, t.exec_mean_cycles,
          t.max_jitter_cycles, t.overruns, t.missed_periods, t.consecutive_overruns}) {
      w.u32(v);
    }
  });
}

size_t encode_gains(MsgId id, const control::BalanceGains& g, FrameBuffer& out) {
  return encode_fixed<kGainsLen>(id, out, [&](Writer& w) {
    for (const float v : {g.angle.kp, g.angle.ki, g.angle.kd, g.velocity.kp, g.velocity.ki,
                          g.velocity.kd, g.yaw.kp, g.yaw.ki, g.yaw.kd, g.velocity_ff}) {
      w.f32(v);
    }
  });
}

size_t encode_drive(const DriveMsg& m, FrameBuffer& out) {
  return encode_fixed<kDriveLen>(MsgId::kDrive, out, [&](Writer& w) {
    w.f32(m.velocity_mps);
    w.f32(m.yaw_rate_rad_s);
  });
}

size_t encode_imu_raw(const ImuRawMsg& m, FrameBuffer& out) {
  return encode_fixed<kImuRawLen>(MsgId::kImuRaw, out, [&](Writer& w) {
    w.u32(m.t_us);
    w.u8(m.init_result);
    w.u8(m.who_am_i);
    w.u32(m.sample_count);
    w.u32(m.i2c_errors);
    for (const float v : m.accel_mps2) w.f32(v);
    for (const float v : m.gyro_rad_s) w.f32(v);
    w.f32(m.temp_c);
    w.f32(m.accel_pitch_rad);
  });
}

size_t encode_empty(MsgId id, FrameBuffer& out) { return encode_frame(id, nullptr, 0, out); }

size_t encode_ack(MsgId acked, FrameBuffer& out) {
  const auto p = static_cast<uint8_t>(acked);
  return encode_frame(MsgId::kAck, &p, 1, out);
}

size_t encode_nack(MsgId msg, NackReason why, FrameBuffer& out) {
  const std::array<uint8_t, 2> p{static_cast<uint8_t>(msg), static_cast<uint8_t>(why)};
  return encode_frame(MsgId::kNack, p.data(), p.size(), out);
}

bool decode_state(const Frame& f, StateMsg& m) {
  if (f.id != MsgId::kState || f.len != kStateLen) return false;
  Reader r(f.payload.data());
  m.t_ms = r.u32();
  m.state = r.u8();
  m.active_faults = r.u32();
  m.latched_faults = r.u32();
  for (float* v :
       {&m.pitch_rad, &m.pitch_rate_rad_s, &m.pitch_sp_rad, &m.velocity_mps, &m.velocity_sp_mps,
        &m.wheel_left_rad_s, &m.wheel_right_rad_s, &m.duty_left, &m.duty_right, &m.battery_v}) {
    *v = r.f32();
  }
  return true;
}

bool decode_timing(const Frame& f, uint32_t& cpu_hz, timing::TimingStats& t) {
  if (f.id != MsgId::kTiming || f.len != kTimingLen) return false;
  Reader r(f.payload.data());
  cpu_hz = r.u32();
  for (uint32_t* v :
       {&t.ticks, &t.exec_min_cycles, &t.exec_max_cycles, &t.exec_mean_cycles, &t.max_jitter_cycles,
        &t.overruns, &t.missed_periods, &t.consecutive_overruns}) {
    *v = r.u32();
  }
  return true;
}

bool decode_gains(const Frame& f, control::BalanceGains& g) {
  if ((f.id != MsgId::kGains && f.id != MsgId::kSetGains) || f.len != kGainsLen) return false;
  Reader r(f.payload.data());
  for (float* v : {&g.angle.kp, &g.angle.ki, &g.angle.kd, &g.velocity.kp, &g.velocity.ki,
                   &g.velocity.kd, &g.yaw.kp, &g.yaw.ki, &g.yaw.kd, &g.velocity_ff}) {
    *v = r.f32();
  }
  return true;
}

bool decode_drive(const Frame& f, DriveMsg& m) {
  if (f.id != MsgId::kDrive || f.len != kDriveLen) return false;
  Reader r(f.payload.data());
  m.velocity_mps = r.f32();
  m.yaw_rate_rad_s = r.f32();
  return true;
}

bool decode_imu_raw(const Frame& f, ImuRawMsg& m) {
  if (f.id != MsgId::kImuRaw || f.len != kImuRawLen) return false;
  Reader r(f.payload.data());
  m.t_us = r.u32();
  m.init_result = r.u8();
  m.who_am_i = r.u8();
  m.sample_count = r.u32();
  m.i2c_errors = r.u32();
  for (float& v : m.accel_mps2) v = r.f32();
  for (float& v : m.gyro_rad_s) v = r.f32();
  m.temp_c = r.f32();
  m.accel_pitch_rad = r.f32();
  return true;
}

}  // namespace core::telemetry
