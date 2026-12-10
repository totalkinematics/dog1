#include "can_hw.h"

#include <Arduino.h>
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wignored-qualifiers"
#include <FlexCAN_T4.h>
#pragma GCC diagnostic pop
#include <imxrt_flexcan.h>
#include <string.h>

namespace dog1 {
namespace canhw {
namespace {

// RX FIFO + interrupt absorbs bursts during SPI/I2C reads without calling FlexCAN_T4::events()
// (Audit 2026-12-07, DOG1-FIRMWARE-PI-SIM-APP-15). TX uses a dedicated single hardware mailbox
// (MB9) fed in strict FIFO order from our own 64-slot ring buffer (63 usable slots + MB9 = 64)
// so multi-mailbox tie-breaks cannot reorder IDLE/CLOSED_LOOP or Clear_Errors/Estop, and
// abortTx()/txIdle() are exact (R16). MB8 (first valid mailbox after RX FIFO MB0..7) is
// permanently reserved TX_INACTIVE and written TX_INACTIVE twice after each MB9 activation per
// NXP i.MX RT1062 FlexCAN erratum ERR005829 (R17, OPUS-R16-1). MCR[AEN] is explicitly cleared in
// freeze mode and TX_ABORT (0b1001) is never written per NXP erratum ERR009527 (CARBON-R16-1).
// FlexCAN_T4::write() is never called, so its template TX queue is kept at TX_SIZE_2 (NEON-R16-1).
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
FlexCAN_T4<CAN3, RX_SIZE_16, TX_SIZE_2> bus;
#pragma GCC diagnostic pop

constexpr uint16_t kRxQueueSize = 256u;  // power of two (255 usable slots)
constexpr uint16_t kRxQueueMask = kRxQueueSize - 1u;
constexpr uint16_t kTxQueueSize = 64u;   // power of two (63 usable slots + MB9 = 64 >= kTxHeld=40)
constexpr uint16_t kTxQueueMask = kTxQueueSize - 1u;
constexpr uint8_t kFirstTxMailbox = 8u;  // MB0..MB7 are Rx FIFO + 8 filter elements when FEN=1
constexpr uint8_t kReservedMb = kFirstTxMailbox;     // MB8: ERR005829 permanent TX_INACTIVE dummy
constexpr uint8_t kTxMb = kFirstTxMailbox + 1u;      // MB9: dedicated single strict-FIFO TX mailbox
odrive::Frame gRxQueue[kRxQueueSize];
volatile uint16_t gRxHead = 0;      // written only by ISR
volatile uint16_t gRxTail = 0;      // written only by main loop
volatile uint32_t gRxDropped = 0;   // written only by ISR (ring-full + hardware FIFO overflow BUF7I)
odrive::Frame gTxQueue[kTxQueueSize];
volatile uint16_t gTxHead = 0;      // written under CanIrqGuard
volatile uint16_t gTxTail = 0;      // written under CanIrqGuard or in CAN3 ISR
void (*gFlexCanIsr)() = nullptr;

// i.MXRT1062 FlexCAN ESR1 FLTCONF bits [5:4]: 1x (bit 5 = 0x20) means Bus-Off.
constexpr uint32_t kEsr1BusOffMask = 0x20u;

inline void memoryBarrier() { __atomic_thread_fence(__ATOMIC_SEQ_CST); }

// Mask IRQ_CAN3 across main-loop accesses to CAN3 TX state (MB9 and gTxQueue) (NEON-1, OPUS-2).
struct CanIrqGuard {
  CanIrqGuard() {
    NVIC_DISABLE_IRQ(IRQ_CAN3);
#if defined(__IMXRT1062__)
    asm volatile("dsb\n isb" ::: "memory");
#else
    memoryBarrier();
#endif
  }
  ~CanIrqGuard() {
    memoryBarrier();
    NVIC_ENABLE_IRQ(IRQ_CAN3);
  }
};

void writeTxMb(uint8_t mb, const odrive::Frame& f) {
  FLEXCANb_IFLAG1(CAN3) = (1u << mb);
  FLEXCANb_MBn_CS(CAN3, mb) = FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_TX_INACTIVE);
  FLEXCANb_MBn_ID(CAN3, mb) = (static_cast<uint32_t>(f.id) & 0x7FFu) << 18;
  const uint32_t w0 = (static_cast<uint32_t>(f.data[0]) << 24) |
                      (static_cast<uint32_t>(f.data[1]) << 16) |
                      (static_cast<uint32_t>(f.data[2]) << 8) |
                      static_cast<uint32_t>(f.data[3]);
  const uint32_t w1 = (static_cast<uint32_t>(f.data[4]) << 24) |
                      (static_cast<uint32_t>(f.data[5]) << 16) |
                      (static_cast<uint32_t>(f.data[6]) << 8) |
                      static_cast<uint32_t>(f.data[7]);
  FLEXCANb_MBn_WORD0(CAN3, mb) = w0;
  FLEXCANb_MBn_WORD1(CAN3, mb) = w1;
  const uint8_t len = f.len > 8u ? 8u : f.len;
  uint32_t cs = FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_TX_ONCE) | (static_cast<uint32_t>(len) << 16);
  if (f.rtr) cs |= (1u << 20);
  FLEXCANb_MBn_CS(CAN3, mb) = cs;
  // NXP i.MX RT1062 FlexCAN erratum ERR005829: write TX_INACTIVE twice to reserved first valid
  // mailbox (MB8) immediately after activating the single TX mailbox (MB9) so arbitration never stalls.
  FLEXCANb_MBn_CS(CAN3, kReservedMb) = FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_TX_INACTIVE);
  FLEXCANb_MBn_CS(CAN3, kReservedMb) = FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_TX_INACTIVE);
}

void onRx(const CAN_message_t& m) {
  if (m.flags.extended) return;  // the ODrive protocol uses standard 11-bit ids only
  const uint16_t head = gRxHead;
  const uint16_t next = static_cast<uint16_t>((head + 1u) & kRxQueueMask);
  if (next == gRxTail) {
    gRxDropped = gRxDropped + 1u;  // ring full: count and drop newest (OPUS-3)
    return;
  }
  odrive::Frame& dst = gRxQueue[head];
  dst.id = static_cast<uint16_t>(m.id);
  dst.len = m.len > 8u ? 8u : m.len;
  dst.rtr = m.flags.remote != 0;
  memcpy(dst.data, m.buf, sizeof(dst.data));
  dst.rx_ms = millis();
  memoryBarrier();
  gRxHead = next;
}

void forwardSpilledMb(uint8_t mb, uint32_t cs) {
  CAN_message_t stolen{};
  stolen.flags.extended = (cs & (1u << 21)) != 0u;
  stolen.flags.remote = (cs & (1u << 20)) != 0u;
  stolen.len = static_cast<uint8_t>((cs & 0xF0000u) >> 16);
  const uint32_t rawId = FLEXCANb_MBn_ID(CAN3, mb) & 0x1FFFFFFFu;
  stolen.id = stolen.flags.extended ? rawId : (rawId >> 18);
  const uint32_t w0 = FLEXCANb_MBn_WORD0(CAN3, mb);
  const uint32_t w1 = FLEXCANb_MBn_WORD1(CAN3, mb);
  for (uint8_t d = 0; d < 4u; ++d) {
    stolen.buf[3u - d] = static_cast<uint8_t>(w0 >> (8u * d));
    stolen.buf[7u - d] = static_cast<uint8_t>(w1 >> (8u * d));
  }
  FLEXCANb_MBn_CS(CAN3, mb) = FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_TX_INACTIVE);
  (void)FLEXCANb_TIMER(CAN3);
  FLEXCANb_IFLAG1(CAN3) = (1u << mb);
  onRx(stolen);
}

// Reclaim any spilled RX_FULL/RX_OVERRUN frames on unused MB10..15 (never touching ERR005829 dummy MB8).
void reclaimExtraMbs() {
  const uint32_t iflag1 = FLEXCANb_IFLAG1(CAN3);
  const uint32_t maxMb = FLEXCANb_MAXMB_SIZE(CAN3);
  const uint8_t limit = maxMb < 32u ? static_cast<uint8_t>(maxMb) : 32u;
  for (uint8_t mb = kTxMb + 1u; mb < limit; ++mb) {
    if ((iflag1 & (1u << mb)) == 0u) continue;
    const uint32_t cs = FLEXCANb_MBn_CS(CAN3, mb);
    const uint32_t code = FLEXCAN_get_code(cs);
    if (code == FLEXCAN_MB_CODE_RX_FULL || code == FLEXCAN_MB_CODE_RX_OVERRUN) {
      forwardSpilledMb(mb, cs);
    }
  }
}

// Service dedicated strict-FIFO TX mailbox MB9: forward any RTR-spilled RX_FULL/RX_OVERRUN frame,
// clear completion IFLAG1[9], defensively reclaim any non-TX_ONCE/non-TX_INACTIVE code (e.g.
// RX_EMPTY), and pump gTxQueue into MB9 whenever idle (NEON-1, OPUS-R16-1, NEON-R18-1).
void serviceTxMb() {
  const uint32_t iflag9 = FLEXCANb_IFLAG1(CAN3) & (1u << kTxMb);
  uint32_t cs = FLEXCANb_MBn_CS(CAN3, kTxMb);
  uint32_t code = FLEXCAN_get_code(cs);
  for (int tries = 0; tries < 16 && code < FLEXCAN_MB_CODE_TX_INACTIVE && (code & 1u) != 0u; ++tries) {
    cs = FLEXCANb_MBn_CS(CAN3, kTxMb);
    code = FLEXCAN_get_code(cs);
  }
  if (code == FLEXCAN_MB_CODE_RX_FULL || code == FLEXCAN_MB_CODE_RX_OVERRUN) {
    forwardSpilledMb(kTxMb, cs);
    code = FLEXCAN_MB_CODE_TX_INACTIVE;
  } else if (iflag9 != 0u) {
    if (code != FLEXCAN_MB_CODE_TX_INACTIVE) {
      FLEXCANb_MBn_CS(CAN3, kTxMb) = FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_TX_INACTIVE);
      (void)FLEXCANb_TIMER(CAN3);
    }
    FLEXCANb_IFLAG1(CAN3) = (1u << kTxMb);
    code = FLEXCAN_MB_CODE_TX_INACTIVE;
  } else if (code != FLEXCAN_MB_CODE_TX_ONCE && code != FLEXCAN_MB_CODE_TX_INACTIVE) {
    FLEXCANb_MBn_CS(CAN3, kTxMb) = FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_TX_INACTIVE);
    (void)FLEXCANb_TIMER(CAN3);
    FLEXCANb_IFLAG1(CAN3) = (1u << kTxMb);
    code = FLEXCAN_MB_CODE_TX_INACTIVE;
  }
  if (code == FLEXCAN_MB_CODE_TX_INACTIVE && gTxTail != gTxHead) {
    const odrive::Frame nextFrame = gTxQueue[gTxTail];
    gTxTail = static_cast<uint16_t>((gTxTail + 1u) & kTxQueueMask);
    writeTxMb(kTxMb, nextFrame);
  }
}

void can3IsrWrapper() {
  // Sample hardware Rx FIFO overflow (BUF7I) before FlexCAN_T4::flexcan_interrupt() clears it (OPUS-3).
  if ((FLEXCANb_IFLAG1(CAN3) & FLEXCAN_IFLAG1_BUF7I) != 0u) {
    gRxDropped = gRxDropped + 1u;
  }
  // Reclaim any spilled RX frames on MB9..15 and service MB9 strict-FIFO TX before chaining so
  // an RTR-completed MB9 spends minimal time in RX_EMPTY (NEON-1, NEON-R18-1).
  reclaimExtraMbs();
  serviceTxMb();
  // Mask IMASK1[15:8] across FlexCAN_T4::flexcan_interrupt() so the vendor ISR services ONLY
  // the RX FIFO (MB0..7) and can never touch MB9, clear IFLAG1[9], drop an RTR-spilled frame,
  // or rewrite MB9.CS = RX_EMPTY (NEON-R18-1).
  const uint32_t savedImask = FLEXCANb_IMASK1(CAN3);
  FLEXCANb_IMASK1(CAN3) = savedImask & ~0x0000FF00u;
  if (gFlexCanIsr) gFlexCanIsr();
  FLEXCANb_IMASK1(CAN3) = (FLEXCANb_IMASK1(CAN3) & ~0x0000FF00u) | (savedImask & 0x0000FF00u);
  // Service MB9 and MB10..15 again after restoring IMASK1 so any completion or RTR spill during
  // FlexCAN_T4::flexcan_interrupt() is forwarded and pumped immediately (OPUS-R16-1, NEON-R18-1).
  reclaimExtraMbs();
  serviceTxMb();
}

}  // namespace

void begin(uint32_t baud) {
  gRxHead = 0;
  gRxTail = 0;
  gRxDropped = 0;
  gTxHead = 0;
  gTxTail = 0;
  bus.begin();
  bus.setBaudRate(baud);
  bus.enableFIFO();
  {
    CanIrqGuard guard;
    // Clear CTRL2[MRP] and MCR[AEN] in freeze mode: MRP=0 keeps the match-all Rx FIFO prioritized
    // over MB8..MB15 so RTR-completed TX mailboxes cannot hijack RX frames (NEON-1), and AEN=0
    // overrides FlexCAN_T4::begin() per NXP i.MX RT1062 erratum ERR009527 (never use TX_ABORT,
    // CARBON-R16-1). Tighten TX mailbox individual masks RXIMR[8..15].
    FLEXCANb_MCR(CAN3) |= static_cast<uint32_t>(FLEXCAN_MCR_FRZ | FLEXCAN_MCR_HALT);
    while ((FLEXCANb_MCR(CAN3) & static_cast<uint32_t>(FLEXCAN_MCR_FRZ_ACK)) == 0u) {}
    FLEXCANb_MCR(CAN3) &= ~static_cast<uint32_t>(FLEXCAN_MCR_AEN);
    FLEXCANb_CTRL2(CAN3) &= ~static_cast<uint32_t>(FLEXCAN_CTRL2_MRP);
    const uint32_t maxMb = FLEXCANb_MAXMB_SIZE(CAN3);
    for (uint8_t mb = kFirstTxMailbox; mb < maxMb; ++mb) {
      FLEXCANb_RXIMR(CAN3, mb) = 0xFFFFFFFFu;
    }
    FLEXCANb_MCR(CAN3) &= ~static_cast<uint32_t>(FLEXCAN_MCR_HALT);
    while ((FLEXCANb_MCR(CAN3) & static_cast<uint32_t>(FLEXCAN_MCR_FRZ_ACK)) != 0u) {}

    // Keep MB8 permanently TX_INACTIVE (ERR005829 dummy) and MB9 idle; enable TX interrupt only
    // on dedicated TX mailbox MB9, silencing MB8 and unused MB10..15.
    FLEXCANb_IFLAG1(CAN3) = (1u << kReservedMb) | (1u << kTxMb);
    FLEXCANb_MBn_CS(CAN3, kReservedMb) = FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_TX_INACTIVE);
    FLEXCANb_MBn_CS(CAN3, kTxMb) = FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_TX_INACTIVE);
    FLEXCANb_IMASK1(CAN3) = (FLEXCANb_IMASK1(CAN3) & ~0x0000FF00u) | (1u << kTxMb);

    void (*const curIsr)() = _VectorsRam[16 + IRQ_CAN3];
    if (curIsr != can3IsrWrapper) gFlexCanIsr = curIsr;
    _VectorsRam[16 + IRQ_CAN3] = can3IsrWrapper;
  }
  bus.onReceive(FIFO, onRx);
  bus.enableFIFOInterrupt();
}

bool write(const odrive::Frame& f) {
  CanIrqGuard guard;
  if ((FLEXCANb_ESR1(CAN3) & kEsr1BusOffMask) != 0u) return false;
  serviceTxMb();
  if (gTxHead == gTxTail && (FLEXCANb_IFLAG1(CAN3) & (1u << kTxMb)) == 0u &&
      FLEXCAN_get_code(FLEXCANb_MBn_CS(CAN3, kTxMb)) == FLEXCAN_MB_CODE_TX_INACTIVE) {
    writeTxMb(kTxMb, f);
    return true;
  }
  const uint16_t head = gTxHead;
  const uint16_t next = static_cast<uint16_t>((head + 1u) & kTxQueueMask);
  if (next == gTxTail) return false;
  gTxQueue[head] = f;
  gTxHead = next;
  return true;
}

void abortTx() {
  CanIrqGuard guard;
  gTxHead = 0;
  gTxTail = 0;
  // Reclaim any completed, RX_EMPTY, or spilled RX_FULL MB9 immediately without writing TX_ABORT
  // (0b1001, NXP ERR009527). If MB9 is still TX_ONCE with IFLAG1[9] == 0, leave the single
  // in-flight frame to finish on the wire (<= 130 us at 1 Mbit/s); its completion ISR pumps
  // freshly queued estopAll() frames immediately in strict FIFO order.
  serviceTxMb();
}

bool txIdle() {
  CanIrqGuard guard;
  if (gTxHead != gTxTail) return false;
  if ((FLEXCANb_IFLAG1(CAN3) & (1u << kTxMb)) != 0u) return false;
  return FLEXCAN_get_code(FLEXCANb_MBn_CS(CAN3, kTxMb)) == FLEXCAN_MB_CODE_TX_INACTIVE;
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

uint32_t rxDropped() {
  return __atomic_load_n(&gRxDropped, __ATOMIC_RELAXED);
}

}  // namespace canhw
}  // namespace dog1
