#include "platform/stm32f411/uart_dma.hpp"

#include <array>

#include "config/robot_config.hpp"
#include "core/telemetry/tx_queue.hpp"
#include "platform/stm32f411/board.hpp"
#include "stm32f4xx.h"
#include "stm32f4xx_ll_bus.h"
#include "stm32f4xx_ll_gpio.h"

namespace platform::uart {

namespace {

constexpr size_t kRxSize = 512;
constexpr size_t kTxSize = 512;  // per half; STATE at 100 Hz is ~5.9 kB/s, link is ~92 kB/s
// Oversampling 16: BRR = fPCLK / baud (12.4 fixed point). 50 MHz / 921600 -> 54 -> 925.9 kBd
// (+0.47 %, well inside UART tolerance).
constexpr uint32_t kBrr = (board::kApb1Hz + config::kTelemetryBaud / 2u) / config::kTelemetryBaud;

std::array<uint8_t, kRxSize> g_rx{};
size_t g_rx_tail = 0;
core::telemetry::TxQueue<kTxSize> g_tx;

constexpr uint32_t kStream6Flags =
    DMA_HIFCR_CTCIF6 | DMA_HIFCR_CHTIF6 | DMA_HIFCR_CTEIF6 | DMA_HIFCR_CDMEIF6 | DMA_HIFCR_CFEIF6;

}  // namespace

void init() {
  LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOA | LL_AHB1_GRP1_PERIPH_DMA1);
  LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_USART2);
  for (const uint32_t pin : {LL_GPIO_PIN_2, LL_GPIO_PIN_3}) {
    LL_GPIO_SetPinSpeed(GPIOA, pin, LL_GPIO_SPEED_FREQ_HIGH);
    LL_GPIO_SetPinPull(GPIOA, pin, LL_GPIO_PULL_UP);
    LL_GPIO_SetAFPin_0_7(GPIOA, pin, LL_GPIO_AF_7);
    LL_GPIO_SetPinMode(GPIOA, pin, LL_GPIO_MODE_ALTERNATE);
  }
  USART2->CR1 = 0;
  USART2->BRR = kBrr;
  USART2->CR3 = USART_CR3_DMAT | USART_CR3_DMAR;

  // RX: DMA1 Stream5 Channel4, peripheral -> memory, circular.
  DMA1_Stream5->CR = 0;
  DMA1_Stream5->PAR = reinterpret_cast<uint32_t>(&USART2->DR);
  DMA1_Stream5->M0AR = reinterpret_cast<uint32_t>(g_rx.data());
  DMA1_Stream5->NDTR = kRxSize;
  DMA1->HIFCR =
      DMA_HIFCR_CTCIF5 | DMA_HIFCR_CHTIF5 | DMA_HIFCR_CTEIF5 | DMA_HIFCR_CDMEIF5 | DMA_HIFCR_CFEIF5;
  DMA1_Stream5->CR = (4u << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_EN;

  // TX: DMA1 Stream6 Channel4, memory -> peripheral, armed per transfer in pump().
  DMA1_Stream6->CR = 0;
  DMA1_Stream6->PAR = reinterpret_cast<uint32_t>(&USART2->DR);

  USART2->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

size_t read(uint8_t* buf, size_t max) {
  const size_t head = kRxSize - DMA1_Stream5->NDTR;  // where the DMA will write next
  size_t n = 0;
  while (g_rx_tail != head && n < max) {
    buf[n++] = g_rx[g_rx_tail];
    g_rx_tail = (g_rx_tail + 1u) % kRxSize;
  }
  return n;
}

bool send(const uint8_t* data, size_t n) { return g_tx.push(data, n); }

void pump() {
  if (g_tx.busy() && (DMA1_Stream6->CR & DMA_SxCR_EN) == 0u) g_tx.on_sent();  // finished
  const uint8_t* data = nullptr;
  size_t n = 0;
  if (!g_tx.take(data, n)) return;
  DMA1->HIFCR = kStream6Flags;
  DMA1_Stream6->M0AR = reinterpret_cast<uint32_t>(data);
  DMA1_Stream6->NDTR = static_cast<uint32_t>(n);
  DMA1_Stream6->CR = (4u << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_MINC | DMA_SxCR_DIR_0 | DMA_SxCR_EN;
}

uint32_t dropped_frames() { return g_tx.dropped(); }

}  // namespace platform::uart
