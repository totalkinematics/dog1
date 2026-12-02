#include "odrive_can.h"

#include <math.h>
#include <string.h>

namespace dog1 {
namespace odrive {
namespace {

static_assert(sizeof(float) == 4, "ODrive payloads use 32-bit floats");

void putF32(uint8_t* p, float v) { memcpy(p, &v, 4); }
float getF32(const uint8_t* p) {
  float v = 0.0f;
  memcpy(&v, p, 4);
  return v;
}
void putU32(uint8_t* p, uint32_t v) { memcpy(p, &v, 4); }
uint32_t getU32(const uint8_t* p) {
  uint32_t v = 0;
  memcpy(&v, p, 4);
  return v;
}
void putI16(uint8_t* p, int16_t v) { memcpy(p, &v, 2); }
int16_t getI16(const uint8_t* p) {
  int16_t v = 0;
  memcpy(&v, p, 2);
  return v;
}

int16_t saturate16(float v) {
  if (!(v == v)) return 0;
  if (v > 32767.0f) return 32767;
  if (v < -32768.0f) return -32768;
  return static_cast<int16_t>(lroundf(v));
}

Frame blank(uint8_t node, uint8_t cmd, uint8_t len) {
  Frame f{};
  f.id = arbitrationId(node, cmd);
  f.len = len;
  return f;
}

Frame request(uint8_t node, uint8_t cmd) {
  Frame f = blank(node, cmd, 8);
  f.rtr = true;
  return f;
}

bool isReply(const Frame& f, uint8_t cmd, uint8_t min_len) {
  return !f.rtr && cmdOf(f.id) == cmd && f.len >= min_len;
}

// A NaN or infinite estimate is not a reading: the frame is refused, so a driver that sends
// only those goes silent to the supervisor (Neon review 2026-12-02, C28).
bool finite(float v) { return v == v && v - v == 0.0f; }

}  // namespace

uint16_t arbitrationId(uint8_t node, uint8_t cmd) {
  return static_cast<uint16_t>(((node & 0x3Fu) << 5) | (cmd & 0x1Fu));
}

uint8_t nodeOf(uint16_t id) { return static_cast<uint8_t>((id >> 5) & 0x3Fu); }

uint8_t cmdOf(uint16_t id) { return static_cast<uint8_t>(id & 0x1Fu); }

Frame setInputPos(uint8_t node, float pos_turns, float vel_ff_turns_s, float torque_ff_nm) {
  Frame f = blank(node, kSetInputPos, 8);
  putF32(f.data, pos_turns);
  putI16(f.data + 4, saturate16(vel_ff_turns_s * 1000.0f));
  putI16(f.data + 6, saturate16(torque_ff_nm * 1000.0f));
  return f;
}

Frame setAxisState(uint8_t node, uint32_t state) {
  Frame f = blank(node, kSetAxisState, 4);
  putU32(f.data, state);
  return f;
}

Frame estop(uint8_t node) { return blank(node, kEstop, 0); }

Frame clearErrors(uint8_t node) { return blank(node, kClearErrors, 0); }

Frame requestIq(uint8_t node) { return request(node, kGetIq); }

Frame requestEncoder(uint8_t node) { return request(node, kEncoderEstimates); }

Frame requestVbus(uint8_t node) { return request(node, kGetVbus); }

bool parseHeartbeat(const Frame& f, uint32_t& axis_error, uint8_t& axis_state) {
  if (!isReply(f, kHeartbeat, 5)) return false;
  axis_error = getU32(f.data);
  axis_state = f.data[4];
  return true;
}

bool parseEncoder(const Frame& f, float& pos_turns, float& vel_turns_s) {
  if (!isReply(f, kEncoderEstimates, 8)) return false;
  const float p = getF32(f.data);
  const float v = getF32(f.data + 4);
  if (!finite(p) || !finite(v)) return false;
  pos_turns = p;
  vel_turns_s = v;
  return true;
}

bool parseIq(const Frame& f, float& iq_setpoint, float& iq_measured) {
  if (!isReply(f, kGetIq, 8)) return false;
  const float s = getF32(f.data);
  const float m = getF32(f.data + 4);
  if (!finite(s) || !finite(m)) return false;
  iq_setpoint = s;
  iq_measured = m;
  return true;
}

bool parseVbus(const Frame& f, float& vbus_v) {
  if (!isReply(f, kGetVbus, 4)) return false;
  const float v = getF32(f.data);
  if (!finite(v)) return false;
  vbus_v = v;
  return true;
}

bool parseSetInputPos(const Frame& f, float& pos_turns, float& vel_ff_turns_s, float& torque_ff_nm) {
  if (!isReply(f, kSetInputPos, 8)) return false;
  pos_turns = getF32(f.data);
  vel_ff_turns_s = 0.001f * static_cast<float>(getI16(f.data + 4));
  torque_ff_nm = 0.001f * static_cast<float>(getI16(f.data + 6));
  return true;
}

}  // namespace odrive
}  // namespace dog1
