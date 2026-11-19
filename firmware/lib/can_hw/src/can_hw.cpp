#include "can_hw.h"

#include <FlexCAN_T4.h>
#include <string.h>

namespace dog1 {
namespace canhw {
namespace {

FlexCAN_T4<CAN3, RX_SIZE_256, TX_SIZE_32> bus;

}  // namespace

void begin(uint32_t baud) {
  bus.begin();
  bus.setBaudRate(baud);
}

bool write(const odrive::Frame& f) {
  CAN_message_t m;
  m.id = f.id;
  m.len = f.len;
  m.flags.extended = 0;
  m.flags.remote = f.rtr ? 1 : 0;
  memcpy(m.buf, f.data, sizeof(f.data));
  return bus.write(m) > 0;
}

bool read(odrive::Frame& f) {
  CAN_message_t m;
  while (bus.read(m)) {
    if (m.flags.extended) continue;  // the ODrive protocol uses standard ids only
    f.id = static_cast<uint16_t>(m.id);
    f.len = m.len > 8 ? 8 : m.len;
    f.rtr = m.flags.remote != 0;
    memcpy(f.data, m.buf, sizeof(f.data));
    return true;
  }
  return false;
}

}  // namespace canhw
}  // namespace dog1
