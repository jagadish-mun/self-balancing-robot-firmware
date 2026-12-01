#pragma once
// MPU-6050 driver (CLAUDE.md sections 2 and 6, step 8). Hardware-free: it talks to an abstract
// Bus, so the init sequence and the byte parsing are host-tested with a fake bus. The platform
// supplies the bus and the data-ready -> DMA burst-read path.
//
// Bus contract (init-time only, may block with bounded timeouts):
//   bool write_reg(uint8_t addr7, uint8_t reg, uint8_t value);
//   bool read_reg(uint8_t addr7, uint8_t reg, uint8_t& value);
//   void delay_ms(uint32_t ms);
#include <array>
#include <cstddef>
#include <cstdint>

#include "config/robot_config.hpp"
#include "hal/hal.hpp"

namespace drivers::mpu6050 {

inline constexpr uint8_t kAddress = 0x68;  // AD0 low (0x69 if AD0 is tied high)
inline constexpr uint8_t kWhoAmIValue = 0x68;

namespace reg {
inline constexpr uint8_t kSmplrtDiv = 0x19;
inline constexpr uint8_t kConfig = 0x1A;
inline constexpr uint8_t kGyroConfig = 0x1B;
inline constexpr uint8_t kAccelConfig = 0x1C;
inline constexpr uint8_t kIntPinCfg = 0x37;
inline constexpr uint8_t kIntEnable = 0x38;
inline constexpr uint8_t kAccelXoutH = 0x3B;  // start of the 14-byte burst
inline constexpr uint8_t kPwrMgmt1 = 0x6B;
inline constexpr uint8_t kWhoAmI = 0x75;
}  // namespace reg

inline constexpr size_t kBurstLen = 14;  // ax ay az temp gx gy gz, big-endian int16
using Burst = std::array<uint8_t, kBurstLen>;

struct RegValue {
  uint8_t reg;
  uint8_t value;
};

// Written in this order after a device reset, then read back and verified.
inline constexpr std::array<RegValue, 7> kConfigSequence{{
    {reg::kPwrMgmt1, 0x01},     // awake, clock = PLL on gyro X (more stable than internal 8 MHz)
    {reg::kSmplrtDiv, 0x00},    // sample rate = 1 kHz / (1 + 0) = 1 kHz (with DLPF on)
    {reg::kConfig, 0x02},       // DLPF_CFG=2: gyro 98 Hz, accel 94 Hz bandwidth
    {reg::kGyroConfig, 0x10},   // FS_SEL=2: +-1000 deg/s
    {reg::kAccelConfig, 0x08},  // AFS_SEL=1: +-4 g
    {reg::kIntPinCfg, 0x10},    // INT active high, push-pull, 50 us pulse, cleared by any read
    {reg::kIntEnable, 0x01},    // DATA_RDY interrupt
}};

inline constexpr float kAccelLsbPerG = 8192.0f;  // +-4 g
inline constexpr float kGyroLsbPerDps = 32.8f;   // +-1000 deg/s

// The fault monitor's plausibility limits must describe the range configured here.
static_assert(32768.0f / kAccelLsbPerG * config::kGravity_mps2 == config::kImuAccelFullScale_mps2,
              "accel full scale out of sync with config");
static_assert(32768.0f / kGyroLsbPerDps * 0.0174533f - config::kImuGyroFullScale_rad_s < 0.02f &&
                  config::kImuGyroFullScale_rad_s - 32768.0f / kGyroLsbPerDps * 0.0174533f < 0.02f,
              "gyro full scale out of sync with config");

enum class InitResult : uint8_t { kOk, kNoResponse, kWrongDevice, kConfigMismatch };

struct InitReport {
  InitResult result;
  uint8_t who_am_i;  // as read (useful when a clone/other part answers)
};

template <class Bus>
InitReport init(Bus& bus) {
  uint8_t who = 0;
  if (!bus.read_reg(kAddress, reg::kWhoAmI, who)) return {InitResult::kNoResponse, 0};
  if (who != kWhoAmIValue) return {InitResult::kWrongDevice, who};
  if (!bus.write_reg(kAddress, reg::kPwrMgmt1, 0x80)) return {InitResult::kNoResponse, who};
  bus.delay_ms(100);  // device reset
  for (const RegValue& rv : kConfigSequence) {
    if (!bus.write_reg(kAddress, rv.reg, rv.value)) return {InitResult::kNoResponse, who};
  }
  for (const RegValue& rv : kConfigSequence) {
    uint8_t back = 0;
    if (!bus.read_reg(kAddress, rv.reg, back) || back != rv.value) {
      return {InitResult::kConfigMismatch, who};
    }
  }
  return {InitResult::kOk, who};
}

// Converts a burst to SI units in the SENSOR frame (core remaps with config::kImuToBody).
// A burst of all 0x00 or all 0xFF (bus stuck low / floating) is marked invalid.
hal::ImuSample parse(const Burst& raw, uint32_t timestamp_us);
float temperature_c(const Burst& raw);

}  // namespace drivers::mpu6050
