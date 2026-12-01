#include "platform/stm32f411/i2c_dma.hpp"

#include <array>

#include "platform/stm32f411/board.hpp"
#include "stm32f4xx.h"
#include "stm32f4xx_ll_bus.h"
#include "stm32f4xx_ll_gpio.h"
#include "stm32f4xx_ll_system.h"

namespace platform::i2c {

namespace {

constexpr uint32_t kFreqMhz = board::kApb1Hz / 1'000'000u;  // 50
// Fast mode, DUTY=0: Thigh = CCR*Tpclk, Tlow = 2*CCR*Tpclk -> 50 MHz / (3 * 42) = 397 kHz.
constexpr uint32_t kCcr = board::kApb1Hz / (3u * 400'000u) + 1u;
constexpr uint32_t kTrise = kFreqMhz * 300u / 1000u + 1u;  // 300 ns max rise time in fast mode
constexpr uint32_t kTimeout = 50'000;                      // poll iterations (~ms at 100 MHz)
constexpr uint32_t kErrFlags =
    I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_AF | I2C_SR1_OVR | I2C_SR1_TIMEOUT;

enum class Phase : uint8_t { kIdle, kStartW, kAddrW, kReg, kStartR, kAddrR, kData };

// ISR-owned state (all users run at the same NVIC priority 1, so no locking is needed).
Phase g_phase = Phase::kIdle;
uint8_t g_addr = 0;
uint8_t g_reg = 0;
uint8_t g_len = 0;
DoneFn g_done = nullptr;
uint8_t g_busy_refusals = 0;
uint32_t g_errors = 0;
std::array<uint8_t, kMaxBurst> g_rx{};
void (*g_on_ready)() = nullptr;

template <class Cond>
bool wait_for(Cond cond) {
  for (uint32_t i = 0; i < kTimeout; ++i) {
    if (cond()) return true;
  }
  return false;
}

void short_delay() {
  for (volatile uint32_t i = 0; i < 200u; ++i) {
  }
}

// A reset in the middle of a read can leave the IMU holding SDA low. Clock SCL until it lets go.
void recover_bus() {
  LL_GPIO_SetPinOutputType(GPIOB, LL_GPIO_PIN_8 | LL_GPIO_PIN_9, LL_GPIO_OUTPUT_OPENDRAIN);
  GPIOB->BSRR = LL_GPIO_PIN_8 | LL_GPIO_PIN_9;  // released (high)
  LL_GPIO_SetPinMode(GPIOB, LL_GPIO_PIN_8, LL_GPIO_MODE_OUTPUT);
  LL_GPIO_SetPinMode(GPIOB, LL_GPIO_PIN_9, LL_GPIO_MODE_OUTPUT);
  for (int i = 0; i < 9 && (GPIOB->IDR & LL_GPIO_PIN_9) == 0u; ++i) {
    GPIOB->BSRR = LL_GPIO_PIN_8 << 16u;
    short_delay();
    GPIOB->BSRR = LL_GPIO_PIN_8;
    short_delay();
  }
  // Manual STOP: SDA low -> high while SCL is high.
  GPIOB->BSRR = LL_GPIO_PIN_9 << 16u;
  short_delay();
  GPIOB->BSRR = LL_GPIO_PIN_9;
  short_delay();
}

void configure_peripheral() {
  I2C1->CR1 = I2C_CR1_SWRST;
  I2C1->CR1 = 0;
  I2C1->CR2 = kFreqMhz;
  I2C1->CCR = I2C_CCR_FS | kCcr;
  I2C1->TRISE = kTrise;
  I2C1->CR1 = I2C_CR1_PE;
}

void dma_stop() {
  DMA1_Stream0->CR &= ~DMA_SxCR_EN;
  wait_for([] { return (DMA1_Stream0->CR & DMA_SxCR_EN) == 0u; });
  DMA1->LIFCR =
      DMA_LIFCR_CTCIF0 | DMA_LIFCR_CHTIF0 | DMA_LIFCR_CTEIF0 | DMA_LIFCR_CDMEIF0 | DMA_LIFCR_CFEIF0;
}

void finish(bool ok) {
  I2C1->CR2 &= ~(I2C_CR2_ITEVTEN | I2C_CR2_ITERREN | I2C_CR2_DMAEN | I2C_CR2_LAST);
  I2C1->CR1 |= I2C_CR1_STOP;
  I2C1->CR1 &= ~I2C_CR1_ACK;
  if (!ok) {
    dma_stop();
    ++g_errors;
  }
  g_phase = Phase::kIdle;
  if (g_done != nullptr) g_done(ok, g_rx.data(), g_len);
}

// Polled helpers (init-time only).
bool start_and_address(uint8_t addr_byte) {
  I2C1->CR1 |= I2C_CR1_START;
  if (!wait_for([] { return (I2C1->SR1 & I2C_SR1_SB) != 0u; })) return false;
  I2C1->DR = addr_byte;
  if (!wait_for([] { return (I2C1->SR1 & (I2C_SR1_ADDR | I2C_SR1_AF)) != 0u; })) return false;
  if ((I2C1->SR1 & I2C_SR1_AF) != 0u) {
    I2C1->SR1 = ~I2C_SR1_AF;  // no device answered
    return false;
  }
  return true;
}

bool fail() {
  I2C1->CR1 |= I2C_CR1_STOP;
  I2C1->SR1 = ~kErrFlags;
  return false;
}

}  // namespace

void init() {
  LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOB | LL_AHB1_GRP1_PERIPH_DMA1);
  LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_I2C1);
  recover_bus();
  for (const uint32_t pin : {LL_GPIO_PIN_8, LL_GPIO_PIN_9}) {
    LL_GPIO_SetPinOutputType(GPIOB, pin, LL_GPIO_OUTPUT_OPENDRAIN);
    LL_GPIO_SetPinPull(GPIOB, pin, LL_GPIO_PULL_UP);  // weak; real pull-ups belong on the board
    LL_GPIO_SetPinSpeed(GPIOB, pin, LL_GPIO_SPEED_FREQ_HIGH);
    LL_GPIO_SetAFPin_8_15(GPIOB, pin, LL_GPIO_AF_4);
    LL_GPIO_SetPinMode(GPIOB, pin, LL_GPIO_MODE_ALTERNATE);
  }
  configure_peripheral();

  // DMA1 Stream0 Channel1 = I2C1_RX: peripheral -> memory, byte-wide, memory increment.
  dma_stop();
  DMA1_Stream0->PAR = reinterpret_cast<uint32_t>(&I2C1->DR);
  DMA1_Stream0->CR =
      (1u << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_MINC | DMA_SxCR_PL_1 | DMA_SxCR_TCIE | DMA_SxCR_TEIE;
  NVIC_SetPriority(I2C1_EV_IRQn, 1);
  NVIC_SetPriority(I2C1_ER_IRQn, 1);
  NVIC_SetPriority(DMA1_Stream0_IRQn, 1);
  NVIC_EnableIRQ(I2C1_EV_IRQn);
  NVIC_EnableIRQ(I2C1_ER_IRQn);
  NVIC_EnableIRQ(DMA1_Stream0_IRQn);
}

bool write_reg(uint8_t addr7, uint8_t reg, uint8_t value) {
  if (!wait_for([] { return (I2C1->SR2 & I2C_SR2_BUSY) == 0u; })) return fail();
  if (!start_and_address(static_cast<uint8_t>(static_cast<uint32_t>(addr7) << 1u))) return fail();
  (void)I2C1->SR2;  // clears ADDR
  I2C1->DR = reg;
  if (!wait_for([] { return (I2C1->SR1 & I2C_SR1_TXE) != 0u; })) return fail();
  I2C1->DR = value;
  if (!wait_for([] { return (I2C1->SR1 & I2C_SR1_BTF) != 0u; })) return fail();
  I2C1->CR1 |= I2C_CR1_STOP;
  return true;
}

bool read_reg(uint8_t addr7, uint8_t reg, uint8_t& value) {
  if (!wait_for([] { return (I2C1->SR2 & I2C_SR2_BUSY) == 0u; })) return fail();
  if (!start_and_address(static_cast<uint8_t>(static_cast<uint32_t>(addr7) << 1u))) return fail();
  (void)I2C1->SR2;
  I2C1->DR = reg;
  if (!wait_for([] { return (I2C1->SR1 & I2C_SR1_BTF) != 0u; })) return fail();
  if (!start_and_address(static_cast<uint8_t>((static_cast<uint32_t>(addr7) << 1u) | 1u)))
    return fail();
  // Single byte: NACK it and request STOP before clearing ADDR (RM0383 "1-byte reception").
  I2C1->CR1 &= ~I2C_CR1_ACK;
  (void)I2C1->SR2;
  I2C1->CR1 |= I2C_CR1_STOP;
  if (!wait_for([] { return (I2C1->SR1 & I2C_SR1_RXNE) != 0u; })) return fail();
  value = static_cast<uint8_t>(I2C1->DR);
  return true;
}

bool start_burst_read(uint8_t addr7, uint8_t reg, uint8_t len, DoneFn done) {
  if (len < 2 || len > kMaxBurst) return false;  // DMA + LAST needs >= 2 bytes
  if (g_phase != Phase::kIdle) {
    if (++g_busy_refusals >= 3u) {  // stuck transfer: abort and reset the peripheral
      g_busy_refusals = 0;
      finish(false);
      configure_peripheral();
    }
    return false;
  }
  g_busy_refusals = 0;
  g_addr = addr7;
  g_reg = reg;
  g_len = len;
  g_done = done;
  g_phase = Phase::kStartW;
  I2C1->CR2 |= I2C_CR2_ITEVTEN | I2C_CR2_ITERREN;
  I2C1->CR1 |= I2C_CR1_START;
  return true;
}

void enable_data_ready_irq(void (*on_ready)()) {
  g_on_ready = on_ready;
  LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_SYSCFG);
  LL_GPIO_SetPinMode(GPIOB, LL_GPIO_PIN_0, LL_GPIO_MODE_INPUT);
  LL_SYSCFG_SetEXTISource(LL_SYSCFG_EXTI_PORTB, LL_SYSCFG_EXTI_LINE0);
  EXTI->RTSR |= EXTI_RTSR_TR0;
  EXTI->PR = EXTI_PR_PR0;
  EXTI->IMR |= EXTI_IMR_MR0;
  NVIC_SetPriority(EXTI0_IRQn, 1);
  NVIC_EnableIRQ(EXTI0_IRQn);
}

uint32_t error_count() { return g_errors; }

}  // namespace platform::i2c

using platform::i2c::kErrFlags;
using platform::i2c::Phase;

extern "C" void I2C1_EV_IRQHandler() {
  namespace i = platform::i2c;
  const uint32_t sr1 = I2C1->SR1;
  switch (i::g_phase) {
    case Phase::kStartW:
      if ((sr1 & I2C_SR1_SB) != 0u) {
        I2C1->DR = static_cast<uint32_t>(i::g_addr) << 1u;  // reading SR1 then writing DR clears SB
        i::g_phase = Phase::kAddrW;
      }
      break;
    case Phase::kAddrW:
      if ((sr1 & I2C_SR1_ADDR) != 0u) {
        (void)I2C1->SR2;  // clears ADDR
        I2C1->DR = i::g_reg;
        i::g_phase = Phase::kReg;
      }
      break;
    case Phase::kReg:
      if ((sr1 & I2C_SR1_BTF) != 0u) {  // register address fully shifted out
        I2C1->CR1 |= I2C_CR1_START;     // repeated START
        i::g_phase = Phase::kStartR;
      }
      break;
    case Phase::kStartR:
      if ((sr1 & I2C_SR1_SB) != 0u) {
        I2C1->DR = (static_cast<uint32_t>(i::g_addr) << 1u) | 1u;
        i::g_phase = Phase::kAddrR;
      }
      break;
    case Phase::kAddrR:
      if ((sr1 & I2C_SR1_ADDR) != 0u) {
        // Arm the DMA before clearing ADDR: from here the bytes flow without the CPU. LAST makes
        // the peripheral NACK the final byte; the DMA-complete interrupt sends STOP.
        i::dma_stop();
        DMA1_Stream0->M0AR = reinterpret_cast<uint32_t>(i::g_rx.data());
        DMA1_Stream0->NDTR = i::g_len;
        DMA1_Stream0->CR |= DMA_SxCR_EN;
        I2C1->CR1 |= I2C_CR1_ACK;
        I2C1->CR2 = (I2C1->CR2 & ~I2C_CR2_ITEVTEN) | I2C_CR2_DMAEN | I2C_CR2_LAST;
        (void)I2C1->SR2;  // clears ADDR: reception starts
        i::g_phase = Phase::kData;
      }
      break;
    case Phase::kIdle:
    case Phase::kData:
      I2C1->CR2 &= ~I2C_CR2_ITEVTEN;  // spurious: stop listening
      break;
  }
}

extern "C" void I2C1_ER_IRQHandler() {
  I2C1->SR1 = ~kErrFlags;  // flags clear by writing 0
  if (platform::i2c::g_phase != Phase::kIdle) platform::i2c::finish(false);
}

extern "C" void DMA1_Stream0_IRQHandler() {
  const uint32_t lisr = DMA1->LISR;
  DMA1->LIFCR =
      DMA_LIFCR_CTCIF0 | DMA_LIFCR_CHTIF0 | DMA_LIFCR_CTEIF0 | DMA_LIFCR_CDMEIF0 | DMA_LIFCR_CFEIF0;
  if (platform::i2c::g_phase != Phase::kData) return;
  if ((lisr & DMA_LISR_TEIF0) != 0u) {
    platform::i2c::finish(false);
  } else if ((lisr & DMA_LISR_TCIF0) != 0u) {
    platform::i2c::finish(true);
  }
}

extern "C" void EXTI0_IRQHandler() {
  EXTI->PR = EXTI_PR_PR0;
  if (platform::i2c::g_on_ready != nullptr) platform::i2c::g_on_ready();
}
