#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <vector>

#include "drivers/mpu6050.hpp"

namespace m = drivers::mpu6050;

namespace {

// Fake I2C bus with a 256-register device behind it.
struct FakeBus {
  std::array<uint8_t, 256> regs{};
  bool present = true;
  bool fail_writes = false;
  bool ignore_writes_to_gyro_config = false;  // simulates a register that doesn't stick
  std::vector<std::pair<uint8_t, uint8_t>> writes;
  uint32_t delayed_ms = 0;

  FakeBus() { regs[m::reg::kWhoAmI] = m::kWhoAmIValue; }
  bool write_reg(uint8_t addr, uint8_t reg, uint8_t v) {
    if (!present || addr != m::kAddress || fail_writes) return false;
    writes.emplace_back(reg, v);
    if (!ignore_writes_to_gyro_config || reg != m::reg::kGyroConfig) regs[reg] = v;
    return true;
  }
  bool read_reg(uint8_t addr, uint8_t reg, uint8_t& v) {
    if (!present || addr != m::kAddress) return false;
    v = regs[reg];
    return true;
  }
  void delay_ms(uint32_t ms) { delayed_ms += ms; }
};

m::Burst burst(std::array<int16_t, 7> words) {
  m::Burst b{};
  for (size_t i = 0; i < 7; ++i) {
    const auto u = static_cast<uint16_t>(words[i]);
    b[2 * i] = static_cast<uint8_t>(u >> 8u);
    b[2 * i + 1] = static_cast<uint8_t>(u & 0xFFu);
  }
  return b;
}

}  // namespace

// ---- init ----------------------------------------------------------------------------------

TEST(Mpu6050Init, ConfiguresEveryRegisterAfterAReset) {
  FakeBus bus;
  const auto r = m::init(bus);
  EXPECT_EQ(r.result, m::InitResult::kOk);
  EXPECT_EQ(r.who_am_i, 0x68);
  ASSERT_FALSE(bus.writes.empty());
  EXPECT_EQ(bus.writes.front(), std::make_pair(m::reg::kPwrMgmt1, uint8_t{0x80}));  // reset first
  EXPECT_GE(bus.delayed_ms, 100u);
  for (const auto& rv : m::kConfigSequence) EXPECT_EQ(bus.regs[rv.reg], rv.value) << int{rv.reg};
  // Spot-check the values that set rates and ranges.
  EXPECT_EQ(bus.regs[m::reg::kSmplrtDiv], 0x00);    // 1 kHz
  EXPECT_EQ(bus.regs[m::reg::kConfig], 0x02);       // DLPF ~98 Hz
  EXPECT_EQ(bus.regs[m::reg::kGyroConfig], 0x10);   // +-1000 dps
  EXPECT_EQ(bus.regs[m::reg::kAccelConfig], 0x08);  // +-4 g
  EXPECT_EQ(bus.regs[m::reg::kIntEnable], 0x01);    // data-ready interrupt
}

TEST(Mpu6050Init, NoDeviceIsReported) {
  FakeBus bus;
  bus.present = false;
  EXPECT_EQ(m::init(bus).result, m::InitResult::kNoResponse);
}

TEST(Mpu6050Init, WrongWhoAmIIsReportedAndNothingIsWritten) {
  FakeBus bus;
  bus.regs[m::reg::kWhoAmI] = 0x70;  // e.g. an MPU-6500 answering
  const auto r = m::init(bus);
  EXPECT_EQ(r.result, m::InitResult::kWrongDevice);
  EXPECT_EQ(r.who_am_i, 0x70);
  EXPECT_TRUE(bus.writes.empty());
}

TEST(Mpu6050Init, WriteFailureIsReported) {
  FakeBus bus;
  bus.fail_writes = true;
  EXPECT_EQ(m::init(bus).result, m::InitResult::kNoResponse);
}

TEST(Mpu6050Init, ReadbackMismatchIsReported) {
  FakeBus bus;
  bus.ignore_writes_to_gyro_config = true;
  EXPECT_EQ(m::init(bus).result, m::InitResult::kConfigMismatch);
}

// ---- parse ---------------------------------------------------------------------------------

TEST(Mpu6050Parse, ScalesToSiUnits) {
  // +1 g on z, -0.5 g on x; +10 dps on gyro x, -100 dps on gyro z.
  const auto s = m::parse(burst({-4096, 0, 8192, 0, 328, 0, -3280}), 1234);
  EXPECT_TRUE(s.valid);
  EXPECT_EQ(s.timestamp_us, 1234u);
  EXPECT_NEAR(s.accel_mps2[0], -0.5f * config::kGravity_mps2, 1e-4f);
  EXPECT_NEAR(s.accel_mps2[2], config::kGravity_mps2, 1e-4f);
  EXPECT_NEAR(s.gyro_rad_s[0], 10.0f * 0.0174533f, 1e-5f);
  EXPECT_NEAR(s.gyro_rad_s[2], -100.0f * 0.0174533f, 1e-4f);
}

TEST(Mpu6050Parse, BigEndianByteOrder) {
  m::Burst b{};
  b[4] = 0x20;  // az high byte
  b[5] = 0x01;  // az low byte -> 0x2001 = 8193
  const auto s = m::parse(b, 0);
  EXPECT_NEAR(s.accel_mps2[2], 8193.0f / 8192.0f * config::kGravity_mps2, 1e-4f);
}

TEST(Mpu6050Parse, FullScaleReachesFaultMonitorLimit) {
  const auto s = m::parse(burst({32767, -32768, 0, 0, 32767, 0, 0}), 0);
  EXPECT_GE(s.accel_mps2[0], 0.99f * config::kImuAccelFullScale_mps2);
  EXPECT_LE(s.accel_mps2[1], -0.99f * config::kImuAccelFullScale_mps2);
  EXPECT_GE(s.gyro_rad_s[0], 0.99f * config::kImuGyroFullScale_rad_s);
}

TEST(Mpu6050Parse, StuckBusIsInvalid) {
  const m::Burst zeros{};
  m::Burst ones{};
  ones.fill(0xFF);
  EXPECT_FALSE(m::parse(zeros, 0).valid);
  EXPECT_FALSE(m::parse(ones, 0).valid);
}

TEST(Mpu6050Parse, Temperature) {
  EXPECT_NEAR(m::temperature_c(burst({0, 0, 0, 0, 0, 0, 0})), 36.53f, 1e-4f);
  EXPECT_NEAR(m::temperature_c(burst({0, 0, 0, -3400, 0, 0, 0})), 26.53f, 1e-3f);
}
