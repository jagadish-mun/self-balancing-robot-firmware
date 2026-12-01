#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <random>
#include <vector>

#include "config/default_gains.hpp"
#include "core/control/control_loop.hpp"
#include "core/math/scalar.hpp"
#include "core/telemetry/link.hpp"
#include "core/telemetry/protocol.hpp"
#include "platform/host_sim/sim_hal.hpp"

using namespace core::telemetry;  // NOLINT(google-build-using-namespace): test brevity
using core::math::deg_to_rad;

namespace {

std::vector<Frame> feed_all(FrameParser& p, const uint8_t* data, size_t n) {
  std::vector<Frame> got;
  Frame f{};
  for (size_t i = 0; i < n; ++i) {
    if (p.feed(data[i], f)) got.push_back(f);
  }
  return got;
}

std::vector<Frame> feed_all(FrameParser& p, const FrameBuffer& buf, size_t n) {
  return feed_all(p, buf.data(), n);
}

Frame roundtrip(const FrameBuffer& buf, size_t n) {
  FrameParser p;
  const auto got = feed_all(p, buf, n);
  EXPECT_EQ(got.size(), 1u);
  return got.empty() ? Frame{} : got.front();
}

}  // namespace

// ---- CRC and golden bytes (shared with tools/test_protocol.py) --------------------------------

TEST(Protocol, Crc16CcittFalseCheckValue) {
  const uint8_t msg[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  EXPECT_EQ(crc16_ccitt(msg, sizeof msg), 0x29B1);
}

TEST(Protocol, GoldenDriveFrameMatchesPythonTool) {
  FrameBuffer buf{};
  const size_t n = encode_drive({0.25f, -0.5f}, buf);
  const std::vector<uint8_t> expect{0xA5, 0x5A, 0x15, 0x08, 0x00, 0x00, 0x80,
                                    0x3E, 0x00, 0x00, 0x00, 0xBF, 0x72, 0xDF};
  ASSERT_EQ(n, expect.size());
  EXPECT_EQ(std::vector<uint8_t>(buf.begin(), buf.begin() + static_cast<long>(n)), expect);
}

// ---- Round trips ----------------------------------------------------------------------------

TEST(Protocol, StateRoundTrip) {
  const StateMsg in{123456, 4,    0x11,  0x01,   0.1f,  -0.2f, 0.03f,
                    0.4f,   0.3f, 12.5f, -12.5f, 0.75f, -0.5f, 11.1f};
  FrameBuffer buf{};
  const size_t n = encode_state(in, buf);
  EXPECT_EQ(n, 53u + kOverhead);
  StateMsg out{};
  ASSERT_TRUE(decode_state(roundtrip(buf, n), out));
  EXPECT_EQ(out.t_ms, in.t_ms);
  EXPECT_EQ(out.state, in.state);
  EXPECT_EQ(out.active_faults, in.active_faults);
  EXPECT_EQ(out.latched_faults, in.latched_faults);
  EXPECT_EQ(out.pitch_rad, in.pitch_rad);
  EXPECT_EQ(out.wheel_right_rad_s, in.wheel_right_rad_s);
  EXPECT_EQ(out.battery_v, in.battery_v);
}

TEST(Protocol, TimingRoundTrip) {
  const core::timing::TimingStats in{500, 1000, 9000, 4000, 120, 2, 1, 0};
  FrameBuffer buf{};
  const size_t n = encode_timing(100'000'000u, in, buf);
  uint32_t hz = 0;
  core::timing::TimingStats out{};
  ASSERT_TRUE(decode_timing(roundtrip(buf, n), hz, out));
  EXPECT_EQ(hz, 100'000'000u);
  EXPECT_EQ(out.ticks, 500u);
  EXPECT_EQ(out.exec_max_cycles, 9000u);
  EXPECT_EQ(out.missed_periods, 1u);
}

TEST(Protocol, ImuRawRoundTrip) {
  const ImuRawMsg in{987654, 0,    0x68, 12000, 3, {0.1f, -0.2f, 9.81f}, {0.01f, -0.02f, 0.03f},
                     31.5f,  0.05f};
  FrameBuffer buf{};
  const size_t n = encode_imu_raw(in, buf);
  EXPECT_EQ(n, 46u + kOverhead);
  ImuRawMsg out{};
  ASSERT_TRUE(decode_imu_raw(roundtrip(buf, n), out));
  EXPECT_EQ(out.t_us, in.t_us);
  EXPECT_EQ(out.who_am_i, 0x68);
  EXPECT_EQ(out.sample_count, 12000u);
  EXPECT_EQ(out.i2c_errors, 3u);
  EXPECT_EQ(out.accel_mps2[2], 9.81f);
  EXPECT_EQ(out.gyro_rad_s[1], -0.02f);
  EXPECT_EQ(out.temp_c, 31.5f);
  EXPECT_EQ(out.accel_pitch_rad, 0.05f);
}

TEST(Protocol, GainsRoundTripIncludingFeedForward) {
  FrameBuffer buf{};
  const size_t n = encode_gains(MsgId::kSetGains, config::kDefaultGains, buf);
  core::control::BalanceGains out{};
  ASSERT_TRUE(decode_gains(roundtrip(buf, n), out));
  EXPECT_EQ(out.angle.kp, config::kDefaultGains.angle.kp);
  EXPECT_EQ(out.velocity.ki, config::kDefaultGains.velocity.ki);
  EXPECT_EQ(out.velocity_ff, config::kDefaultGains.velocity_ff);
}

TEST(Protocol, EmptyAckNackRoundTrip) {
  FrameBuffer buf{};
  Frame f = roundtrip(buf, encode_empty(MsgId::kArm, buf));
  EXPECT_EQ(f.id, MsgId::kArm);
  EXPECT_EQ(f.len, 0u);
  f = roundtrip(buf, encode_ack(MsgId::kDrive, buf));
  EXPECT_EQ(f.id, MsgId::kAck);
  EXPECT_EQ(f.payload[0], 0x15);
  f = roundtrip(buf, encode_nack(MsgId::kArm, NackReason::kRejected, buf));
  EXPECT_EQ(f.id, MsgId::kNack);
  EXPECT_EQ(f.payload[1], static_cast<uint8_t>(NackReason::kRejected));
}

TEST(Protocol, DecodersRejectWrongIdOrLength) {
  FrameBuffer buf{};
  Frame f = roundtrip(buf, encode_drive({1.0f, 2.0f}, buf));
  StateMsg s{};
  EXPECT_FALSE(decode_state(f, s));  // wrong id
  f.len = 7;
  DriveMsg d{};
  EXPECT_FALSE(decode_drive(f, d));  // wrong length
}

TEST(Protocol, EncodeRejectsOversizePayload) {
  FrameBuffer buf{};
  const std::array<uint8_t, kMaxPayload + 1> big{};
  EXPECT_EQ(encode_frame(MsgId::kState, big.data(), big.size(), buf), 0u);
}

// ---- Corruption and resync ------------------------------------------------------------------

TEST(Protocol, CorruptedFramesAreRejected) {
  FrameBuffer good{};
  const size_t n = encode_drive({0.25f, -0.5f}, good);
  // Single-bit flips in the id, the payload, and both CRC bytes: CRC must catch every one.
  for (const size_t pos : {size_t{2}, size_t{6}, size_t{11}, n - 2, n - 1}) {
    FrameBuffer bad = good;
    bad[pos] = static_cast<uint8_t>(bad[pos] ^ 0x01u);
    FrameParser p;
    EXPECT_TRUE(feed_all(p, bad, n).empty()) << "flipped byte " << pos;
    EXPECT_EQ(p.crc_errors(), 1u) << "flipped byte " << pos;
  }
  // A flipped length byte makes the frame "longer": no frame is produced either.
  FrameBuffer bad = good;
  bad[3] = static_cast<uint8_t>(bad[3] ^ 0x01u);
  FrameParser p;
  EXPECT_TRUE(feed_all(p, bad, n).empty());
}

TEST(Protocol, ResyncsAfterGarbageAndSplitsAcrossFeeds) {
  FrameBuffer frame{};
  const size_t n = encode_drive({0.1f, 0.2f}, frame);
  std::vector<uint8_t> stream{0x00, 0xA5, 0x13, 0x5A, 0xA5, 0xFF};  // junk incl. a false sync
  stream.insert(stream.end(), frame.begin(), frame.begin() + static_cast<long>(n));
  stream.insert(stream.end(), frame.begin(), frame.begin() + static_cast<long>(n));  // back to back
  FrameParser p;
  // Feed in two arbitrary chunks: the parser keeps state across calls.
  auto got = feed_all(p, stream.data(), 9);
  const auto rest = feed_all(p, stream.data() + 9, stream.size() - 9);
  got.insert(got.end(), rest.begin(), rest.end());
  EXPECT_EQ(got.size(), 2u);
}

TEST(Protocol, DoubleSyncByteStillSyncs) {
  FrameBuffer frame{};
  const size_t n = encode_empty(MsgId::kDisarm, frame);
  std::vector<uint8_t> stream{0xA5};  // stray first sync byte: A5 A5 5A ...
  stream.insert(stream.end(), frame.begin(), frame.begin() + static_cast<long>(n));
  FrameParser p;
  EXPECT_EQ(feed_all(p, stream.data(), stream.size()).size(), 1u);
}

TEST(Protocol, OversizeLengthFieldIsRejectedThenRecovers) {
  FrameParser p;
  const uint8_t bad[] = {0xA5, 0x5A, 0x01, static_cast<uint8_t>(kMaxPayload + 1)};
  EXPECT_TRUE(feed_all(p, bad, sizeof bad).empty());
  EXPECT_EQ(p.length_errors(), 1u);
  FrameBuffer frame{};
  const size_t n = encode_empty(MsgId::kArm, frame);
  EXPECT_EQ(feed_all(p, frame, n).size(), 1u);
}

TEST(Protocol, RandomNoiseNeverBreaksTheParser) {
  std::mt19937 rng(7);  // NOLINT(bugprone-random-generator-seed): deterministic on purpose
  std::uniform_int_distribution<int> byte(0, 255);
  FrameParser p;
  FrameBuffer frame{};
  const size_t n = encode_drive({0.3f, 0.0f}, frame);
  int recovered = 0;
  for (int round = 0; round < 200; ++round) {
    std::vector<uint8_t> noise(500);
    for (auto& b : noise) b = static_cast<uint8_t>(byte(rng));
    feed_all(p, noise.data(), noise.size());
    // Worst case the noise left us mid-"frame" with up to kMaxPayload+2 bytes to go: flush with
    // bytes that cannot start a frame, then a real frame must decode.
    const std::vector<uint8_t> flush(kMaxPayload + 4, 0x00);
    feed_all(p, flush.data(), flush.size());
    const auto got = feed_all(p, frame, n);
    if (got.size() == 1 && got.front().id == MsgId::kDrive) ++recovered;
  }
  EXPECT_EQ(recovered, 200);
}

// ---- TelemetryLink: command path into the real ControlLoop (on the sim HAL) ------------------

namespace {
using Loop = core::control::ControlLoop<sim::SimHal>;

struct Bench {
  sim::SimHal hal;
  Loop loop{hal};
  TelemetryLink<Loop> link{loop};

  // Host -> device: returns the reply frames.
  std::vector<Frame> send(const FrameBuffer& buf, size_t n) {
    std::vector<Frame> replies;
    FrameParser rx;
    for (size_t i = 0; i < n; ++i) {
      FrameBuffer reply{};
      const size_t rn = link.on_rx_byte(buf[i], reply);
      const auto got = feed_all(rx, reply, rn);
      replies.insert(replies.end(), got.begin(), got.end());
    }
    return replies;
  }
  std::vector<Frame> send_empty(MsgId id) {
    FrameBuffer b{};
    return send(b, encode_empty(id, b));
  }
  void ticks(int n, float hold_pitch_rad = 0.0f) {
    for (int i = 0; i < n; ++i) {
      hal.hold(hold_pitch_rad, 0.0f, 0.0f);
      loop.tick();
      hal.advance(config::kControlDt_s);
    }
  }
  [[nodiscard]] core::control::LoopStatus status() const {
    core::control::LoopStatus s{};
    loop.status(s);
    return s;
  }
};

bool is_ack(const std::vector<Frame>& r, MsgId id) {
  return r.size() == 1 && r[0].id == MsgId::kAck && r[0].payload[0] == static_cast<uint8_t>(id);
}

bool is_nack(const std::vector<Frame>& r, MsgId id, NackReason why) {
  return r.size() == 1 && r[0].id == MsgId::kNack && r[0].payload[0] == static_cast<uint8_t>(id) &&
         r[0].payload[1] == static_cast<uint8_t>(why);
}
}  // namespace

TEST(TelemetryLink, GetGainsReturnsCurrentGains) {
  Bench b;
  const auto r = b.send_empty(MsgId::kGetGains);
  ASSERT_EQ(r.size(), 1u);
  core::control::BalanceGains g{};
  ASSERT_TRUE(decode_gains(r[0], g));
  EXPECT_EQ(g.angle.kp, config::kDefaultGains.angle.kp);
}

TEST(TelemetryLink, SetGainsAcceptsValidAndReadsBack) {
  Bench b;
  core::control::BalanceGains g = config::kDefaultGains;
  g.angle.kp = 20.0f;
  FrameBuffer buf{};
  EXPECT_TRUE(is_ack(b.send(buf, encode_gains(MsgId::kSetGains, g, buf)), MsgId::kSetGains));
  const auto r = b.send_empty(MsgId::kGetGains);
  core::control::BalanceGains back{};
  ASSERT_TRUE(decode_gains(r.at(0), back));
  EXPECT_EQ(back.angle.kp, 20.0f);
}

TEST(TelemetryLink, SetGainsRejectsNonFiniteAndHugeValues) {
  Bench b;
  for (const float bad :
       {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(), 1e6f}) {
    core::control::BalanceGains g = config::kDefaultGains;
    g.velocity.ki = bad;
    FrameBuffer buf{};
    EXPECT_TRUE(is_nack(b.send(buf, encode_gains(MsgId::kSetGains, g, buf)), MsgId::kSetGains,
                        NackReason::kBadValue));
  }
  EXPECT_EQ(b.loop.gains().velocity.ki, config::kDefaultGains.velocity.ki);  // unchanged
}

TEST(TelemetryLink, WrongLengthIsNacked) {
  Bench b;
  const std::array<uint8_t, 3> junk{1, 2, 3};
  FrameBuffer buf{};
  for (const MsgId id : {MsgId::kSetGains, MsgId::kDrive, MsgId::kArm, MsgId::kDisarm}) {
    EXPECT_TRUE(is_nack(b.send(buf, encode_frame(id, junk.data(), junk.size(), buf)), id,
                        NackReason::kBadLength));
  }
}

TEST(TelemetryLink, UnknownAndDeviceToHostIdsAreNacked) {
  Bench b;
  EXPECT_TRUE(is_nack(b.send_empty(static_cast<MsgId>(0x7F)), static_cast<MsgId>(0x7F),
                      NackReason::kUnknown));
  FrameBuffer buf{};
  const size_t n = encode_state(StateMsg{}, buf);
  EXPECT_TRUE(is_nack(b.send(buf, n), MsgId::kState, NackReason::kUnknown));
}

TEST(TelemetryLink, ArmOnlyAcceptedInIdle) {
  Bench b;
  b.ticks(10);  // still CALIBRATING
  EXPECT_TRUE(is_nack(b.send_empty(MsgId::kArm), MsgId::kArm, NackReason::kRejected));
  b.ticks(600);  // calibrated -> IDLE
  ASSERT_EQ(b.status().state, core::safety::State::kIdle);
  EXPECT_TRUE(is_ack(b.send_empty(MsgId::kArm), MsgId::kArm));
  b.ticks(1);
  EXPECT_NE(b.status().state, core::safety::State::kIdle);  // ARMED (then BALANCING, upright)
  EXPECT_TRUE(is_ack(b.send_empty(MsgId::kDisarm), MsgId::kDisarm));
  b.ticks(1);
  EXPECT_EQ(b.status().state, core::safety::State::kIdle);
}

TEST(TelemetryLink, ClearFaultOnlyAcceptedInFault) {
  Bench b;
  b.ticks(600);
  EXPECT_TRUE(is_nack(b.send_empty(MsgId::kClearFault), MsgId::kClearFault, NackReason::kRejected));
}

TEST(TelemetryLink, DriveRejectsNaNAndClampsMagnitude) {
  Bench b;
  b.ticks(600);
  FrameBuffer buf{};
  EXPECT_TRUE(is_nack(b.send(buf, encode_drive({std::nanf(""), 0.0f}, buf)), MsgId::kDrive,
                      NackReason::kBadValue));
  EXPECT_TRUE(is_ack(b.send(buf, encode_drive({5.0f, -50.0f}, buf)), MsgId::kDrive));
  b.ticks(1);
  EXPECT_FLOAT_EQ(b.status().velocity_sp_mps, config::kMaxDriveVelocity_mps);
}

TEST(TelemetryLink, CalibrateLevelEndToEnd) {
  Bench b;
  const float lean = deg_to_rad(3.0f);  // robot's real balance point is 3 deg forward
  b.ticks(600, lean);
  ASSERT_EQ(b.status().state, core::safety::State::kIdle);
  EXPECT_NEAR(b.status().pitch_rad, lean, deg_to_rad(0.3f));  // before: reads 3 deg
  EXPECT_TRUE(is_ack(b.send_empty(MsgId::kCalibrateLevel), MsgId::kCalibrateLevel));
  b.ticks(static_cast<int>(config::kCalSamples) + 5, lean);
  const auto st = b.status();
  EXPECT_EQ(st.level_cal_count, 1u);
  EXPECT_NEAR(st.level_offset_rad, lean, deg_to_rad(0.2f));
  EXPECT_NEAR(st.pitch_rad, 0.0f, deg_to_rad(0.3f));  // after: balance point reads 0
}

TEST(TelemetryLink, CalibrateLevelIsCancelledWhenLeavingIdle) {
  Bench b;
  b.ticks(600);
  EXPECT_TRUE(is_ack(b.send_empty(MsgId::kCalibrateLevel), MsgId::kCalibrateLevel));
  b.ticks(100);  // partway through the 500-sample window...
  EXPECT_TRUE(is_ack(b.send_empty(MsgId::kArm), MsgId::kArm));
  b.ticks(50);  // ...the robot is armed (leaves IDLE)...
  EXPECT_TRUE(is_ack(b.send_empty(MsgId::kDisarm), MsgId::kDisarm));
  b.ticks(450);  // ...and back in IDLE: the old samples must not be resumed and completed.
  EXPECT_EQ(b.status().level_cal_count, 0u);
  EXPECT_EQ(b.status().level_offset_rad, 0.0f);
}

TEST(TelemetryLink, CalibrateLevelRejectedOutsideIdle) {
  Bench b;
  b.ticks(10);  // CALIBRATING
  EXPECT_TRUE(
      is_nack(b.send_empty(MsgId::kCalibrateLevel), MsgId::kCalibrateLevel, NackReason::kRejected));
}

TEST(TelemetryLink, StateAndTimingFramesReflectTheLoop) {
  Bench b;
  b.ticks(600);
  FrameBuffer buf{};
  StateMsg s{};
  ASSERT_TRUE(decode_state(roundtrip(buf, b.link.make_state(4321, buf)), s));
  EXPECT_EQ(s.t_ms, 4321u);
  EXPECT_EQ(s.state, static_cast<uint8_t>(core::safety::State::kIdle));
  EXPECT_NEAR(s.battery_v, 11.1f, 0.2f);
  uint32_t hz = 0;
  core::timing::TimingStats t{};
  ASSERT_TRUE(decode_timing(roundtrip(buf, b.link.make_timing(buf)), hz, t));
  EXPECT_EQ(hz, config::kCpu_hz);
  EXPECT_EQ(t.ticks, 600u);
}
