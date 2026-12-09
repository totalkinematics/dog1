// ODrive CAN protocol (CANSimple) frames for the MKS XDrive Mini drivers.
//
// Arbitration id = node_id << 5 | command_id, standard 11-bit frames, little
// endian payloads. Pure code with no Arduino dependency, so the pytest suite
// can compile and test it on the host (decisions D22).
#pragma once

#include <stdint.h>

namespace dog1 {
namespace odrive {

enum Cmd : uint8_t {
  kHeartbeat = 0x01,
  kEstop = 0x02,
  kSetAxisState = 0x07,
  kEncoderEstimates = 0x09,
  kSetInputPos = 0x0C,
  kGetIq = 0x14,
  kGetVbus = 0x17,
  kClearErrors = 0x18,
};

enum AxisState : uint32_t {
  kIdle = 1,
  kClosedLoop = 8,
};

struct Frame {
  uint16_t id;
  uint8_t len;
  bool rtr;
  uint8_t data[8];
  uint32_t rx_ms;  // arrival millis() stamped in canhw::onRx() (0 for TX/synthetic frames)
};

uint16_t arbitrationId(uint8_t node, uint8_t cmd);
uint8_t nodeOf(uint16_t id);
uint8_t cmdOf(uint16_t id);

// Position in motor turns, velocity feed-forward in turns/s, torque
// feed-forward in Nm. The feed-forwards are int16 at 0.001 scale, saturated.
Frame setInputPos(uint8_t node, float pos_turns, float vel_ff_turns_s, float torque_ff_nm);
Frame setAxisState(uint8_t node, uint32_t state);
Frame estop(uint8_t node);
Frame clearErrors(uint8_t node);
Frame requestIq(uint8_t node);  // remote frame; the driver answers with kGetIq
// Remote frame; the driver answers with kEncoderEstimates. ODrive 0.5.1 (the
// XDrive firmware) never sends encoder estimates unasked, only its heartbeat (D37).
Frame requestEncoder(uint8_t node);
Frame requestVbus(uint8_t node);  // remote frame; the driver answers with kGetVbus

bool parseHeartbeat(const Frame& f, uint32_t& axis_error, uint8_t& axis_state);
bool parseEncoder(const Frame& f, float& pos_turns, float& vel_turns_s);
bool parseIq(const Frame& f, float& iq_setpoint, float& iq_measured);
bool parseVbus(const Frame& f, float& vbus_v);
bool parseSetInputPos(const Frame& f, float& pos_turns, float& vel_ff_turns_s, float& torque_ff_nm);

}  // namespace odrive
}  // namespace dog1
