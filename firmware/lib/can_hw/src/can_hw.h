// CAN hardware adapter: Teensy 4.1 CAN3 through FlexCAN_T4 (decisions D22).
// Kept in a library so the vendor header stays out of the -Werror sources.
#pragma once

#include <stdint.h>

#include "odrive_can.h"

namespace dog1 {
namespace canhw {

void begin(uint32_t baud);
bool write(const odrive::Frame& f);
bool read(odrive::Frame& f);
void abortTx();
bool txIdle();
uint32_t rxDropped();

// Clamp an ISR-captured arrival timestamp so it is never ahead of the pass's now_ms
// (wrap-safe across uint32_t rollover; prevents unsigned underflow when a frame arrives
// in onRx() after loop() sampled millis()).
inline uint32_t clampRxMs(uint32_t rx_ms, uint32_t now_ms) {
  return static_cast<int32_t>(rx_ms - now_ms) > 0 ? now_ms : rx_ms;
}

}  // namespace canhw
}  // namespace dog1
