#pragma once
// Paces the periodic CAN traffic (each driver's target, its encoder and Iq requests, the bus voltage poll) so the
// transmit path always keeps room for a mode change: can_hw uses one dedicated strict-FIFO TX mailbox (MB9, with MB8
// reserved TX_INACTIVE per ERR005829) fed by a 63-slot software ring (64 frames total), and the pacer models a
// conservative 40-frame budget (kTxHeld = 40) so nothing overflows under bursts. Without pacing, every periodic frame
// due at once queued up to 37 frames, leaving no room for an e-stop or disarm queued in the next millisecond (Neon
// re-check 2026-12-02, dog1-code-3 F2). Hardware-free: the host library tests it.
//
// The pacer keeps a model of the frames still in the transmit path, drained at a floor of what the bus carries,
// and lets a periodic frame go only while the model stays under capacity - reserve. Every other frame (a mode
// change, the e-stop and Idle repeats, a clear) waits in the firmware's outbox and goes out, in order, only as
// room() allows, counted with wrote(): two changes a millisecond apart overfilled the path when they went straight
// out (Neon re-check 2026-12-02, dog1-code-6 F1). Periodic frames that come due again before they went out are
// not queued twice: a target goes out with the newest value.
#include <stdint.h>

namespace dog1 {

enum class TxKind : uint8_t { Target = 0, Encoder = 1, Iq = 2, Vbus = 3 };
constexpr uint8_t kTxKinds = 4;

class TxPacer {
 public:
  // capacity: frames the transmit path holds. reserve: frames kept free for frames sent outside the pacer.
  // drain_per_ms: frames per millisecond the bus is assumed to take at the least. Periods in microseconds; the
  // bus voltage goes to node 1 only.
  TxPacer(uint16_t capacity, uint16_t reserve, float drain_per_ms, uint32_t target_us, uint32_t encoder_us,
          uint32_t iq_us, uint32_t vbus_us, uint8_t nodes);
  // Frames written outside the pacer.
  void wrote(uint32_t now_us, uint16_t frames);
  // Marks what has come due, then fills out[] with up to max frames that may go now, each (kind << 8) | node, in
  // the order targets, encoder, Iq, bus voltage. targets: whether targets are sent at all (armed).
  uint16_t next(uint32_t now_us, bool targets, uint16_t* out, uint16_t max);
  // Every target just went out outside the pacer (arming): none is due until a period from now.
  void targetsSent(uint32_t now_us);
  // Pending frames in the CAN TX path were aborted (e.g. Mode::Fault): at most 1 frame remains on the wire.
  void aborted(uint32_t now_us);
  // The model's frames still in the transmit path.
  float queued(uint32_t now_us);
  // Frames that may be written now without filling the transmit path, kTxMargin short of capacity for the model's
  // error.
  uint16_t room(uint32_t now_us);
  static constexpr uint16_t kTxMargin = 2;

 private:
  void drain(uint32_t now_us);
  void markDue(uint32_t now_us, bool targets);

  float capacity_;
  float limit_;
  float drain_per_us_;
  uint32_t period_us_[kTxKinds];
  uint32_t last_us_[kTxKinds] = {};
  uint32_t due_[kTxKinds] = {};
  uint32_t all_;
  float queued_ = 0.0f;
  uint32_t model_us_ = 0;
  bool started_ = false;
};

}  // namespace dog1
