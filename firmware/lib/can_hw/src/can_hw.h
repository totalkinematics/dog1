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

}  // namespace canhw
}  // namespace dog1
