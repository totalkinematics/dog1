#include "can_hw.h"

#include <FlexCAN_T4.h>
#include <imxrt_flexcan.h>
#include <string.h>

namespace dog1 {
namespace canhw {
namespace {

// 8 TX mailboxes (MB8..MB15 when RX FIFO is enabled) + TX_SIZE_32 software TX queue = 40 held frames (main.cpp kTxHeld).
FlexCAN_T4<CAN3, RX_SIZE_256, TX_SIZE_32> bus;

// Lock-free SPSC ring buffer filled by the FlexCAN RX FIFO ISR and drained by loop() via canhw::read().
// Using RX FIFO + interrupt absorbs bursts (>4 frames) during SPI/I2C reads without calling FlexCAN_T4::events(),
// whose TX drain loop has a multi-mailbox duplicate/underflow bug (Audit 2026-12-07, DOG1-FIRMWARE-PI-SIM-APP-15).
constexpr uint16_t kRxQueueSize = 256u;  // power of two
constexpr uint16_t kRxQueueMask = kRxQueueSize - 1u;
odrive::Frame gRxQueue[kRxQueueSize];
volatile uint16_t gRxHead = 0;  // written only by ISR
volatile uint16_t gRxTail = 0;  // written only by main loop

// i.MXRT1062 FlexCAN ESR1 FLTCONF bits [5:4]: 1x (bit 5 = 0x20) means Bus-Off.
constexpr uint32_t kEsr1BusOffMask = 0x20u;

inline void memoryBarrier() { __atomic_thread_fence(__ATOMIC_SEQ_CST); }

void onRx(const CAN_message_t& m) {
  if (m.flags.extended) return;  // the ODrive protocol uses standard 11-bit ids only
  const uint16_t head = gRxHead;
  const uint16_t next = static_cast<uint16_t>((head + 1u) & kRxQueueMask);
  if (next == gRxTail) return;  // ring full: drop newest
  odrive::Frame& dst = gRxQueue[head];
  dst.id = static_cast<uint16_t>(m.id);
  dst.len = m.len > 8u ? 8u : m.len;
  dst.rtr = m.flags.remote != 0;
  memcpy(dst.data, m.buf, sizeof(dst.data));
  memoryBarrier();
  gRxHead = next;
}

}  // namespace

void begin(uint32_t baud) {
  gRxHead = 0;
  gRxTail = 0;
  bus.begin();
  bus.setBaudRate(baud);
  bus.enableFIFO();
  bus.onReceive(FIFO, onRx);
  bus.enableFIFOInterrupt();
}

bool write(const odrive::Frame& f) {
  // FlexCAN_T4::struct2queueTx() returns bool(-2) == true on Bus-Off: check ESR1 explicitly.
  if ((FLEXCANb_ESR1(CAN3) & kEsr1BusOffMask) != 0u) return false;
  CAN_message_t m;
  m.id = f.id;
  m.len = f.len;
  m.flags.extended = 0;
  m.flags.remote = f.rtr ? 1 : 0;
  memcpy(m.buf, f.data, sizeof(f.data));
  return bus.write(m) > 0;
}

bool read(odrive::Frame& f) {
  const uint16_t tail = gRxTail;
  if (tail == gRxHead) return false;
  memoryBarrier();
  f = gRxQueue[tail];
  memoryBarrier();
  gRxTail = static_cast<uint16_t>((tail + 1u) & kRxQueueMask);
  return true;
}

}  // namespace canhw
}  // namespace dog1
