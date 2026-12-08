#include "tx_pace.h"

namespace dog1 {

TxPacer::TxPacer(uint16_t capacity, uint16_t reserve, float drain_per_ms, uint32_t target_us, uint32_t encoder_us,
                 uint32_t iq_us, uint32_t vbus_us, uint8_t nodes)
    : capacity_(static_cast<float>(capacity)),
      limit_(static_cast<float>(capacity) - static_cast<float>(reserve)),
      drain_per_us_(drain_per_ms / 1000.0f),
      period_us_{target_us, encoder_us, iq_us, vbus_us},
      all_(nodes >= 32u ? 0xFFFFFFFFu : (1u << nodes) - 1u) {}

// Time only moves forward here: a stamp taken before the last one drains nothing (the unsigned subtraction of a
// later micros() from an earlier one is what made a change pass look settled, dog1-code-3 F1).
void TxPacer::drain(uint32_t now_us) {
  if (!started_) {
    started_ = true;
    model_us_ = now_us;
    for (uint32_t& t : last_us_) t = now_us;
    return;
  }
  const int32_t dt = static_cast<int32_t>(now_us - model_us_);
  if (dt <= 0) return;
  model_us_ = now_us;
  const float d = static_cast<float>(dt) * drain_per_us_;
  queued_ = queued_ > d ? queued_ - d : 0.0f;
}

void TxPacer::markDue(uint32_t now_us, bool targets) {
  for (uint8_t k = 0; k < kTxKinds; ++k) {
    if (k == static_cast<uint8_t>(TxKind::Target) && !targets) {
      due_[k] = 0;
      last_us_[k] = now_us;
      continue;
    }
    const int32_t since = static_cast<int32_t>(now_us - last_us_[k]);
    if (since < static_cast<int32_t>(period_us_[k])) continue;
    // A pass that fell a whole period behind restarts the period instead of catching up in a burst.
    last_us_[k] = since >= 2 * static_cast<int32_t>(period_us_[k]) ? now_us : last_us_[k] + period_us_[k];
    due_[k] |= k == static_cast<uint8_t>(TxKind::Vbus) ? 1u : all_;
  }
}

void TxPacer::wrote(uint32_t now_us, uint16_t frames) {
  drain(now_us);
  queued_ += static_cast<float>(frames);
}

uint16_t TxPacer::next(uint32_t now_us, bool targets, uint16_t* out, uint16_t max) {
  drain(now_us);
  markDue(now_us, targets);
  uint16_t n = 0;
  for (uint8_t k = 0; k < kTxKinds; ++k) {
    for (uint8_t i = 0; i < 32u && n < max; ++i) {
      const uint32_t bit = 1u << i;
      if (!(due_[k] & bit)) continue;
      if (queued_ + 1.0f > limit_) return n;
      due_[k] &= ~bit;
      queued_ += 1.0f;
      out[n++] = static_cast<uint16_t>((static_cast<uint16_t>(k) << 8) | static_cast<uint16_t>(i + 1u));
    }
  }
  return n;
}

void TxPacer::targetsSent(uint32_t now_us) {
  drain(now_us);
  due_[static_cast<uint8_t>(TxKind::Target)] = 0;
  last_us_[static_cast<uint8_t>(TxKind::Target)] = now_us;
}

void TxPacer::aborted(uint32_t now_us) {
  drain(now_us);
  queued_ = 1.0f;
}

float TxPacer::queued(uint32_t now_us) {
  drain(now_us);
  return queued_;
}

uint16_t TxPacer::room(uint32_t now_us) {
  drain(now_us);
  const float free = capacity_ - static_cast<float>(kTxMargin) - queued_;
  return free < 1.0f ? 0u : static_cast<uint16_t>(free);
}

}  // namespace dog1
