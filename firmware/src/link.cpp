#include "link.h"

#include <math.h>

namespace dog1 {
namespace link {
namespace {

void putU16(uint8_t* p, uint16_t v) {
  p[0] = static_cast<uint8_t>(v & 0xFFu);
  p[1] = static_cast<uint8_t>(v >> 8);
}
uint16_t getU16(const uint8_t* p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
void putI16(uint8_t* p, int16_t v) { putU16(p, static_cast<uint16_t>(v)); }
int16_t getI16(const uint8_t* p) { return static_cast<int16_t>(getU16(p)); }

size_t slip(const uint8_t* raw, size_t n, uint8_t* out, size_t cap) {
  size_t k = 0;
  auto put = [&](uint8_t b) {
    if (k < cap) out[k] = b;
    ++k;
  };
  put(kEnd);
  for (size_t i = 0; i < n; ++i) {
    const uint8_t b = raw[i];
    if (b == kEnd) {
      put(kEsc);
      put(kEscEnd);
    } else if (b == kEsc) {
      put(kEsc);
      put(kEscEsc);
    } else {
      put(b);
    }
  }
  put(kEnd);
  return k <= cap ? k : 0;
}

// raw must have room for n + 2 bytes.
size_t finish(uint8_t* raw, size_t n, uint8_t* out, size_t cap) {
  putU16(raw + n, crc16(raw, n));
  return slip(raw, n + 2, out, cap);
}

bool crcOk(const uint8_t* p, size_t n) { return n >= 3 && getU16(p + n - 2) == crc16(p, n - 2); }

}  // namespace

int16_t toMrad(float rad) {
  if (!(rad - rad == 0.0f)) return kNoReadingMrad;
  if (rad >= 32.767f) return kMradMax;
  if (rad <= -32.767f) return kMradMin;
  const long rounded = lroundf(rad * 1000.0f);
  if (rounded > kMradMax) return kMradMax;
  if (rounded < kMradMin) return kMradMin;
  return static_cast<int16_t>(rounded);
}

int16_t toMradIfFresh(bool fresh, float rad) { return fresh ? toMrad(rad) : kNoReadingMrad; }

uint16_t crc16(const uint8_t* p, size_t n) {
  uint16_t crc = 0xFFFFu;
  for (size_t i = 0; i < n; ++i) {
    crc = static_cast<uint16_t>(crc ^ (static_cast<uint16_t>(p[i]) << 8));
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000u) ? static_cast<uint16_t>((crc << 1) ^ 0x1021u) : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

static_assert(kCommandLen + 2 <= kMaxPacket, "Command packet fits in SlipDecoder");
static_assert(kSyncLen + 2 <= kMaxPacket, "Sync packet fits in SlipDecoder");
static_assert(kTelemetryLen + 2 <= kMaxPacket, "Telemetry packet fits in SlipDecoder");

size_t encodeCommand(const Command& c, uint8_t* out, size_t cap) {
  uint8_t raw[kCommandLen + 2];
  raw[0] = kTypeCommand;
  raw[1] = c.seq;
  raw[2] = c.flags;
  raw[3] = static_cast<uint8_t>(c.gait);
  putI16(raw + 4, c.vx_mm_s);
  putI16(raw + 6, c.vy_mm_s);
  putI16(raw + 8, c.wz_mrad_s);
  for (size_t i = 0; i < kJointCount; ++i) putI16(raw + 10 + 2 * i, c.joint_mrad[i]);
  return finish(raw, kCommandLen, out, cap);
}

size_t encodeSync(const Sync& s, uint8_t* out, size_t cap) {
  uint8_t raw[kSyncLen + 2];
  raw[0] = kTypeSync;
  raw[1] = s.seq;
  return finish(raw, kSyncLen, out, cap);
}

size_t encodeTelemetry(const Telemetry& t, uint8_t* out, size_t cap) {
  uint8_t raw[kTelemetryLen + 2];
  raw[0] = kTypeTelemetry;
  raw[1] = t.seq;
  raw[2] = t.mode;
  raw[3] = t.fault;
  raw[4] = t.fault_node;
  raw[5] = t.gait;
  raw[6] = t.status;
  putI16(raw + 7, t.roll_mrad);
  putI16(raw + 9, t.pitch_mrad);
  putU16(raw + 11, t.range_mm);
  for (size_t i = 0; i < kJointCount; ++i) putI16(raw + 13 + 2 * i, t.joint_mrad[i]);
  raw[37] = t.ack_flags;
  raw[38] = t.cmd_ack;
  raw[39] = t.sync_ack;
  raw[40] = t.ext_flags;
  return finish(raw, kTelemetryLen, out, cap);
}

bool decodeCommand(const uint8_t* p, size_t n, Command& c) {
  if (n != kCommandLen + 2 || p[0] != kTypeCommand || !crcOk(p, n)) return false;
  if (p[3] > static_cast<uint8_t>(GaitMode::Joint)) return false;
  c.seq = p[1];
  c.flags = p[2];
  c.gait = static_cast<GaitMode>(p[3]);
  c.vx_mm_s = getI16(p + 4);
  c.vy_mm_s = getI16(p + 6);
  c.wz_mrad_s = getI16(p + 8);
  for (size_t i = 0; i < kJointCount; ++i) c.joint_mrad[i] = getI16(p + 10 + 2 * i);
  return true;
}

bool decodeSync(const uint8_t* p, size_t n, Sync& s) {
  if (n != kSyncLen + 2 || p[0] != kTypeSync || !crcOk(p, n)) return false;
  s.seq = p[1];
  return true;
}

bool decodeTelemetry(const uint8_t* p, size_t n, Telemetry& t) {
  if (n != kTelemetryLen + 2 || p[0] != kTypeTelemetry || !crcOk(p, n)) return false;
  t.seq = p[1];
  t.mode = p[2];
  t.fault = p[3];
  t.fault_node = p[4];
  t.gait = p[5];
  t.status = p[6];
  t.roll_mrad = getI16(p + 7);
  t.pitch_mrad = getI16(p + 9);
  t.range_mm = getU16(p + 11);
  for (size_t i = 0; i < kJointCount; ++i) t.joint_mrad[i] = getI16(p + 13 + 2 * i);
  t.ack_flags = p[37];
  t.cmd_ack = p[38];
  t.sync_ack = p[39];
  t.ext_flags = p[40];
  return true;
}

bool SlipDecoder::feed(uint8_t b) {
  if (b == kEnd) {
    const bool ok = n_ > 0 && !bad_ && !esc_;
    len_ = ok ? n_ : 0;
    n_ = 0;
    esc_ = false;
    bad_ = false;
    return ok;
  }
  if (esc_) {
    esc_ = false;
    if (b == kEscEnd) {
      b = kEnd;
    } else if (b == kEscEsc) {
      b = kEsc;
    } else {
      bad_ = true;
      return false;
    }
  } else if (b == kEsc) {
    esc_ = true;
    return false;
  }
  if (n_ < kMaxPacket) {
    buf_[n_++] = b;
  } else {
    bad_ = true;
  }
  return false;
}

}  // namespace link
}  // namespace dog1
