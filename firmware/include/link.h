// Pi 4 <-> Teensy command link (decisions D23). Pure code, no Arduino.
//
// Each packet is SLIP framed (END 0xC0, ESC 0xDB, ESC_END 0xDC, ESC_ESC 0xDD)
// and ends with CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over all
// preceding bytes, little endian. Multi-byte fields are little endian.
//
// Command (Pi -> Teensy), 34 bytes + CRC:
//   0 type 0x01 | 1 seq | 2 flags (bit0 enable, bit1 clear fault, bit2 resume holding) | 3 gait
//   (0 stand, 1 trot, 2 joint) | 4 vx mm/s i16 | 6 vy mm/s i16 | 8 wz mrad/s i16
//   | 10..33 12 x joint target mrad i16, CAN node order (joint mode only)
// Sync (Pi -> Teensy), 2 bytes + CRC (side-effect-free causal barrier; OPUS-R26-1):
//   0 type 0x02 | 1 seq
// Telemetry (Teensy -> Pi), 41 bytes + CRC:
//   0 type 0x81 | 1 seq | 2 mode | 3 fault | 4 fault node | 5 gait | 6 status
//   (bit0 obstacle stop, bits1-4 contact FL FR BL BR, bit5 self-test ok,
//   bit6 battery low, bit7 IMU data stale)
//   | 7 roll mrad i16 | 9 pitch mrad i16 (INT16_MIN = -32768 while IMU data is stale
//   past IMU_STALE_MS, status bit 7 set, or non-finite; OPUS-R10-2)
//   | 11 range mm u16 (0 = no fresh, valid ToF reading when unseen, stale past
//   TOF_STALE_MS, or invalid; OPUS-R10-2)
//   | 13..36 12 x joint position mrad i16 (INT16_MIN = -32768 reserved as "no reading"
//   for unheard/silent/lost-turn drivers or non-finite values; real readings clamp to
//   [-32767, 32767]; OPUS-R8-2)
//   | 37 ack_flags (bit0 cmd_ack valid, bit1 sync_ack valid; 0 at boot so Teensy reboots
//   are unambiguous; OPUS-R26-1) | 38 cmd_ack (seq of last applied Command)
//   | 39 sync_ack (seq of last applied Sync)
//   | 40 ext_flags (bit0 battery voltage seen/known; 0 until first finite Get_Vbus reply, OPUS-R53-2)
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace dog1 {
namespace link {

constexpr uint8_t kEnd = 0xC0;
constexpr uint8_t kEsc = 0xDB;
constexpr uint8_t kEscEnd = 0xDC;
constexpr uint8_t kEscEsc = 0xDD;
constexpr uint8_t kTypeCommand = 0x01;
constexpr uint8_t kTypeSync = 0x02;
constexpr uint8_t kTypeTelemetry = 0x81;
constexpr size_t kJointCount = 12;
constexpr size_t kCommandLen = 34;
constexpr size_t kSyncLen = 2;
constexpr size_t kTelemetryLen = 41;
constexpr size_t kMaxPacket = 64;  // unframed, CRC included

constexpr uint8_t kAckCmdValid = 0x01;
constexpr uint8_t kAckSyncValid = 0x02;

constexpr uint8_t kFlagEnable = 0x01;
constexpr uint8_t kFlagClearFault = 0x02;
constexpr uint8_t kFlagResume = 0x04;  // rising edge while enabled leaves Holding without dropping to Idle (NEON-R5-1)

constexpr uint8_t kStatusObstacleStop = 0x01;
constexpr uint8_t kStatusContactFL = 0x02;  // FL, FR, BL, BR in bits 1-4
constexpr uint8_t kStatusSelfTestOk = 0x20;
constexpr uint8_t kStatusBatteryLow = 0x40;  // D45
constexpr uint8_t kStatusImuStale = 0x80;    // D45
constexpr uint8_t kExtBatteryKnown = 0x01;   // D45 / OPUS-R53-2: at least one finite Get_Vbus reply received

// Reserved INT16_MIN sentinel for "no reading" in telemetry mrad fields (OPUS-R8-2, D23, D32).
constexpr int16_t kNoReadingMrad = static_cast<int16_t>(-32768);
constexpr int16_t kMradMin = -32767;
constexpr int16_t kMradMax = 32767;

// Encode radians to telemetry int16 mrad: NaN/inf -> kNoReadingMrad (-32768); finite -> [-32767, 32767].
int16_t toMrad(float rad);
// Encode radians only when the sensor reading is fresh; otherwise return kNoReadingMrad (NEON-R9-1).
int16_t toMradIfFresh(bool fresh, float rad);

enum class GaitMode : uint8_t { Stand = 0, Trot = 1, Joint = 2 };

struct Command {
  uint8_t seq;
  uint8_t flags;
  GaitMode gait;
  int16_t vx_mm_s;
  int16_t vy_mm_s;
  int16_t wz_mrad_s;
  int16_t joint_mrad[kJointCount];
};

struct Sync {
  uint8_t seq;
};

struct Telemetry {
  uint8_t seq;
  uint8_t mode;
  uint8_t fault;
  uint8_t fault_node;
  uint8_t gait;
  uint8_t status;
  int16_t roll_mrad;
  int16_t pitch_mrad;
  uint16_t range_mm;
  int16_t joint_mrad[kJointCount];
  uint8_t ack_flags;
  uint8_t cmd_ack;
  uint8_t sync_ack;
  uint8_t ext_flags;
};

uint16_t crc16(const uint8_t* p, size_t n);

// Write a SLIP-framed packet into out; returns its length, or 0 if cap is too small.
size_t encodeCommand(const Command& c, uint8_t* out, size_t cap);
size_t encodeSync(const Sync& s, uint8_t* out, size_t cap);
size_t encodeTelemetry(const Telemetry& t, uint8_t* out, size_t cap);

// Decode an unframed packet (CRC included). False on wrong type, length, CRC or field.
bool decodeCommand(const uint8_t* p, size_t n, Command& c);
bool decodeSync(const uint8_t* p, size_t n, Sync& s);
bool decodeTelemetry(const uint8_t* p, size_t n, Telemetry& t);

// Byte-at-a-time SLIP decoder. feed() returns true when a complete, non-empty,
// well-formed packet has arrived; data()/size() are valid until the next feed().
class SlipDecoder {
 public:
  bool feed(uint8_t b);
  const uint8_t* data() const { return buf_; }
  size_t size() const { return len_; }

 private:
  uint8_t buf_[kMaxPacket] = {};
  size_t n_ = 0;
  size_t len_ = 0;
  bool esc_ = false;
  bool bad_ = false;
};

}  // namespace link
}  // namespace dog1
