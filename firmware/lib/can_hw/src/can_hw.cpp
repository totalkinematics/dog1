#include "can_hw.h"

#include <Arduino.h>
#include <FlexCAN_T4.h>
#include <imxrt_flexcan.h>
#include <string.h>

namespace dog1 {
namespace canhw {
namespace {

// RX FIFO + interrupt absorbs bursts during SPI/I2C reads without calling FlexCAN_T4::events()
// (Audit 2026-12-07, DOG1-FIRMWARE-PI-SIM-APP-15). TX uses a dedicated single hardware mailbox
// (MB8) fed in strict FIFO order from our own 64-slot ring buffer so multi-mailbox tie-breaks
// cannot reorder IDLE/CLOSED_LOOP or Clear_Errors/Estop, and abortTx()/txIdle() are exact (R16).
FlexCAN_T4<CAN3, RX_SIZE_16, TX_SIZE_32> bus;

constexpr uint16_t kRxQueueSize = 256u;  // power of two (255 usable slots)
constexpr uint16_t kRxQueueMask = kRxQueueSize - 1u;
constexpr uint16_t kTxQueueSize = 64u;   // power of two (63 usable slots >= main.cpp kTxHeld=40)
constexpr uint16_t kTxQueueMask = kTxQueueSize - 1u;
constexpr uint8_t kFirstTxMailbox = 8u;  // MB0..MB7 are Rx FIFO + 8 filter elements when FEN=1
constexpr uint8_t kTxMb = kFirstTxMailbox;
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

// Mask IRQ_CAN3 across main-loop accesses to CAN3 TX state (MB8 and gTxQueue) (NEON-1, OPUS-2).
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

void can3IsrWrapper() {
  // Sample hardware Rx FIFO overflow (BUF7I) before FlexCAN_T4::flexcan_interrupt() clears it (OPUS-3).
  if ((FLEXCANb_IFLAG1(CAN3) & FLEXCAN_IFLAG1_BUF7I) != 0u) {
    gRxDropped = gRxDropped + 1u;
  }
  // Defense-in-depth (NEON-1): if a hardware FIFO overflow ever spilled an incoming frame into an
  // RTR-completed TX mailbox (MB8..15), forward the frame to onRx() and reclaim the mailbox to
  // TX_INACTIVE before FlexCAN_T4::flexcan_interrupt() permanently re-arms it as RX_EMPTY.
  const uint32_t iflag1 = FLEXCANb_IFLAG1(CAN3);
  const uint32_t maxMb = FLEXCANb_MAXMB_SIZE(CAN3);
  const uint8_t limit = maxMb < 32u ? static_cast<uint8_t>(maxMb) : 32u;
  for (uint8_t mb = kFirstTxMailbox; mb < limit; ++mb) {
    if ((iflag1 & (1u << mb)) == 0u) continue;
    const uint32_t cs = FLEXCANb_MBn_CS(CAN3, mb);
    const uint32_t code = FLEXCAN_get_code(cs);
    if (code == FLEXCAN_MB_CODE_RX_FULL || code == FLEXCAN_MB_CODE_RX_OVERRUN) {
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
      onRx(stolen);
    }
  }
  // Service our dedicated single-mailbox FIFO transmitter (MB8) before chaining to FlexCAN_T4:
  // FlexCAN_T4::flexcan_interrupt() does not handle FLEXCAN_MB_CODE_TX_ABORT and would spin on
  // an uncleared IFLAG1[8] after abortTx().
  if ((FLEXCANb_IFLAG1(CAN3) & (1u << kTxMb)) != 0u) {
    FLEXCANb_IFLAG1(CAN3) = (1u << kTxMb);
    if (gTxTail != gTxHead) {
      const odrive::Frame nextFrame = gTxQueue[gTxTail];
      gTxTail = static_cast<uint16_t>((gTxTail + 1u) & kTxQueueMask);
      writeTxMb(kTxMb, nextFrame);
    } else {
      FLEXCANb_MBn_CS(CAN3, kTxMb) = FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_TX_INACTIVE);
    }
  }
  if (gFlexCanIsr) gFlexCanIsr();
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
    // Clear CTRL2[MRP] and ensure MCR[AEN] (TX abort) in freeze mode so the match-all Rx FIFO
    // always has matching priority over MB8..MB15, preventing RTR-completed TX mailboxes from
    // hijacking RX frames (NEON-1). Tighten TX mailbox individual masks RXIMR[8..15].
    FLEXCANb_MCR(CAN3) |= static_cast<uint32_t>(FLEXCAN_MCR_FRZ | FLEXCAN_MCR_HALT);
    while ((FLEXCANb_MCR(CAN3) & static_cast<uint32_t>(FLEXCAN_MCR_FRZ_ACK)) == 0u) {}
    FLEXCANb_MCR(CAN3) |= static_cast<uint32_t>(FLEXCAN_MCR_AEN);
    FLEXCANb_CTRL2(CAN3) &= ~static_cast<uint32_t>(FLEXCAN_CTRL2_MRP);
    const uint32_t maxMb = FLEXCANb_MAXMB_SIZE(CAN3);
    for (uint8_t mb = kFirstTxMailbox; mb < maxMb; ++mb) {
      FLEXCANb_RXIMR(CAN3, mb) = 0xFFFFFFFFu;
    }
    FLEXCANb_MCR(CAN3) &= ~static_cast<uint32_t>(FLEXCAN_MCR_HALT);
    while ((FLEXCANb_MCR(CAN3) & static_cast<uint32_t>(FLEXCAN_MCR_FRZ_ACK)) != 0u) {}

    // Keep TX interrupt enabled only on our dedicated TX mailbox MB8; silence unused MB9..15.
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
  const uint32_t iflag = FLEXCANb_IFLAG1(CAN3);
  const uint32_t code = FLEXCAN_get_code(FLEXCANb_MBn_CS(CAN3, kTxMb));
  if ((iflag & (1u << kTxMb)) != 0u) {
    // Previous TX or abort already completed in hardware: reclaim immediately.
    FLEXCANb_IFLAG1(CAN3) = (1u << kTxMb);
    FLEXCANb_MBn_CS(CAN3, kTxMb) = FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_TX_INACTIVE);
  } else if (code == FLEXCAN_MB_CODE_TX_ONCE) {
    // Request hardware TX abort (MCR[AEN]=1); hardware sets IFLAG1[kTxMb] once cancelled
    // (or after the single on-wire frame finishes) and can3IsrWrapper() pumps any new frames.
    FLEXCANb_MBn_CS(CAN3, kTxMb) = FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_TX_ABORT);
  } else if (code != FLEXCAN_MB_CODE_TX_ABORT) {
    FLEXCANb_MBn_CS(CAN3, kTxMb) = FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_TX_INACTIVE);
  }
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
