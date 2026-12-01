#pragma once
// USART2 telemetry link, DMA in both directions, main context only (no UART interrupts).
//   RX: DMA writes a 512-byte circular buffer; read() returns whatever arrived since last call.
//       At 921600 baud the buffer holds ~5.5 ms of traffic; the main loop polls far faster.
//   TX: core::telemetry::TxQueue double buffer; send() never blocks (drops whole frames when
//       full), pump() starts the next DMA transfer when the previous one is done.
#include <cstddef>
#include <cstdint>

namespace platform::uart {

void init();
size_t read(uint8_t* buf, size_t max);
bool send(const uint8_t* data, size_t n);
void pump();
uint32_t dropped_frames();

}  // namespace platform::uart
