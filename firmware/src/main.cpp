// dog1 main controller (Teensy 4.1).
//
// CAN motor drivers, joint guard and safety supervisor (D22), command link
// from the Pi 4 and trot gait (D23), IMU centre of mass shift, range sensor
// obstacle stop and foot contact (D24).
#include <Arduino.h>
#include <cmath>
#include <math.h>

#include "board_pins.h"
#include "can_hw.h"
#include "dog1_params.h"
#include "gait.h"
#include "joints.h"
#include "kinematics.h"
#include "link.h"
#include "odrive_can.h"
#include "safety.h"
#include "sensing.h"
#include "sensors_hw.h"
#include "tx_pace.h"
#include "usb_report.h"

namespace {

using dog1::Joint;
using dog1::Leg;
using dog1::Mode;
namespace od = dog1::odrive;
namespace lk = dog1::link;
namespace pr = dog1::param;

static_assert(lk::kJointCount == dog1::kNodeCount, "link carries one value per driver");

constexpr Leg kLegs[dog1::kLegCount] = {Leg::FL, Leg::FR, Leg::BL, Leg::BR};
constexpr Joint kJoints[dog1::kJointsPerLeg] = {Joint::Abad, Joint::A, Joint::B};
constexpr uint32_t kCtrlPeriodUs = 1000000u / pr::CONTROL_RATE_HZ;
constexpr uint32_t kCmdPeriodUs = 1000000u / pr::CAN_COMMAND_RATE_HZ;
constexpr uint32_t kIqPeriodUs = 1000000u / pr::IQ_POLL_RATE_HZ;
constexpr uint32_t kEncoderPeriodUs = 1000000u / pr::ENCODER_FEEDBACK_RATE_HZ;
constexpr uint32_t kVbusPeriodUs = 1000000u / pr::VBUS_POLL_RATE_HZ;
constexpr float kDeg = 0.017453292519943295f;
constexpr uint32_t kTelemetryPeriodMs = 1000u / pr::TELEMETRY_RATE_HZ;
constexpr uint32_t kEstopRepeatMs = 100u;
constexpr uint32_t kIdleRepeatMs = 100u;
// The periodic frames go through a pacer (tx_pace.h) that keeps room for every other frame: can_hw holds 64
// frames in strict FIFO order (one dedicated TX mailbox MB9 plus its 63-slot software ring, with MB8 reserved
// TX_INACTIVE per ERR005829), and the pacer conservatively models a 40-frame ceiling (kTxHeld = 40); kTxReserve
// keeps room for frames sent outside the pacer, the most of which is leaving Fault's 24 (clear and Idle), with a
// margin; and kTxDrainPerMs is the least the bus is taken to drain: 1 Mbit/s carries about 7.7 eight-byte frames
// a millisecond, of which the drivers' replies and heartbeats take about a fifth (M24; Neon re-check 2026-12-02,
// dog1-code-3 F2). The periodic demand is 3.9 frames a ms.
constexpr uint16_t kTxHeld = 40;
constexpr uint16_t kTxReserve = 28;
constexpr float kTxDrainPerMs = 5.0f;
// Arming sends the 12 captured targets first and waits at least this settle delay (in addition to strict FIFO
// ordering in can_hw and the gOutCount == 0 / pacer / canhw::txIdle() gate in loop()) before requesting closed
// loop, giving every driver margin to latch its Set_Input_Pos before Set_Axis_State(CLOSED_LOOP). 12 targets
// take under 2 ms at 1 Mbit/s: 4 ms is twice that.
constexpr uint32_t kClosedLoopAfterUs = 4000u;
// A flood on either link cannot hold off the supervisor and the e-stop repeat: each pass reads at most this many
// (Neon review 2026-12-02, minor). Normal traffic is about 3 CAN frames and 50 link bytes a millisecond.
constexpr uint16_t kCanReadsPerPass = 64;
constexpr uint16_t kLinkBytesPerPass = 256;
constexpr uint32_t kTofPollMs = 4u;
constexpr uint32_t kVbusStaleMs = 2000u;  // 4 missed 2 Hz Get_Vbus replies -> fail-safe battery_low (D45)
constexpr float kDt = 1.0f / static_cast<float>(pr::CONTROL_RATE_HZ);
// Teensy 4.1 Serial1 defaults to 64 B RX/TX rings, smaller than worst-case 74 B SLIP command
// or 86 B SLIP telemetry frames (w4-dog1-fw-main M8, OPUS-R26-1). Expand both >= 256 B before begin().
uint8_t gLinkRxBuf[256];
uint8_t gLinkTxBuf[256];

dog1::Supervisor gSupervisor(pr::COMMAND_TIMEOUT_MS, pr::DRIVER_FEEDBACK_TIMEOUT_MS);
dog1::DriverJoint gJoint[dog1::kNodeCount];  // reads and commands, one conversion each way (D43)
float gIqMeasured[dog1::kNodeCount];
dog1::LegJoints gTarget[dog1::kLegCount];
dog1::Gait gGait;
lk::SlipDecoder gRx;
lk::Command gCmd{};
Mode gMode = Mode::Idle;
uint8_t gTxSeq = 0;
// Causal command/sync ack tracking (OPUS-R26-1): gRx* are stamped on receipt; gApplied* advance only
// after gSupervisor.update() + syncMode() with !gSupervisor.armPending() so telemetry never reports
// Idle with an ack for an arm request that has not yet been decided by the supervisor.
uint8_t gRxCmdSeq = 0;
bool gRxCmdValid = false;
uint8_t gAppliedCmdSeq = 0;
bool gAppliedCmdValid = false;
uint8_t gRxSyncSeq = 0;
bool gRxSyncValid = false;
uint8_t gAppliedSyncSeq = 0;
bool gAppliedSyncValid = false;
uint32_t gRejected = 0;
bool gSelfTestOk = false;
dog1::Balance gBalance;
dog1::ObstacleStop gObstacle;
dog1::FootContact gContact[dog1::kLegCount];
float gFsrZero[dog1::kLegCount];
uint16_t gFsrRaw[dog1::kLegCount] = {};
float gRoll = NAN;
float gPitchUp = NAN;
float gRangeMm = 0.0f;
dog1::ImuFreshness gImuTrack;
bool gImuReady = false;
float gVbus = 0.0f;  // V, from node 1 (D45)
bool gVbusSeen = false;
uint32_t gVbusMs = 0;
bool gTofReady = false;

uint8_t indexOf(uint8_t node) { return static_cast<uint8_t>(node - 1u); }

uint32_t gTxDropped = 0;  // frames the transmit queue refused, on the self-test line
uint32_t gUsbReportsDropped = 0;  // 1 Hz USB debug lines skipped when host is closed/stalled (D38, OPUS-R4-2)
dog1::TxPacer gPacer(kTxHeld, kTxReserve, kTxDrainPerMs, kCmdPeriodUs, kEncoderPeriodUs, kIqPeriodUs, kVbusPeriodUs,
                     dog1::kNodeCount);
void writeFrame(const od::Frame& f) {
  if (!dog1::canhw::write(f)) ++gTxDropped;
}
// Every frame outside the pacer waits here, in order, and goes out as the pacer's conservative 40-frame transmit
// budget has room: two mode changes or a change beside a repeat, a millisecond apart, would otherwise outrun the
// budget (Neon re-check 2026-12-02, dog1-code-6 F1). The periodic frames wait until it is empty.
constexpr uint16_t kOutboxSize = 64;
od::Frame gOutbox[kOutboxSize];
uint16_t gOutHead = 0;
uint16_t gOutCount = 0;

void flushOutbox() {
  const uint32_t now_us = micros();
  for (uint16_t room = gPacer.room(now_us); gOutCount > 0 && room > 0; --room) {
    writeFrame(gOutbox[gOutHead]);
    gPacer.wrote(now_us, 1);
    gOutHead = static_cast<uint16_t>((gOutHead + 1u) % kOutboxSize);
    --gOutCount;
  }
}

void send(const od::Frame& f) {
  if (gOutCount >= kOutboxSize) {
    ++gTxDropped;
    return;
  }
  gOutbox[(gOutHead + gOutCount) % kOutboxSize] = f;
  ++gOutCount;
  flushOutbox();
}

void setAllAxes(uint32_t state) {
  for (uint8_t node = 1; node <= dog1::kNodeCount; ++node) send(od::setAxisState(node, state));
}

void estopAll() {
  for (uint8_t node = 1; node <= dog1::kNodeCount; ++node) send(od::estop(node));
}

void clearAll(uint32_t now_ms) {
  for (uint8_t node = 1; node <= dog1::kNodeCount; ++node) {
    if (gJoint[indexOf(node)].mayClear(now_ms)) send(od::clearErrors(node));
  }
}

// The Idle repeat: only what a driver latches by itself; a real fault waits for Clear fault (minor).
void idleClearAll(uint32_t now_ms) {
  for (uint8_t node = 1; node <= dog1::kNodeCount; ++node) {
    if (gJoint[indexOf(node)].idleClearable(now_ms)) send(od::clearErrors(node));
  }
}

// From arming until every leg has reached its first request: slow, and the
// gait waits (D44).
bool gSettling = false;
lk::GaitMode gLastGait = lk::GaitMode::Stand;  // the gait of the last control tick

dog1::LegJoints measuredLeg(uint8_t l) {
  dog1::LegJoints q{};
  for (Joint j : kJoints) {
    const uint8_t i = indexOf(dog1::canNode(kLegs[l], j));
    dog1::setJoint(q, j, gJoint[i].joint());
  }
  return q;
}

// Hold where the legs are when the drivers are enabled, so nothing jumps.
void captureTargets() {
  for (uint8_t l = 0; l < dog1::kLegCount; ++l) gTarget[l] = measuredLeg(l);
}

// Whether the legs may arm from where they are (D44).
void checkArmPose() {
  for (uint8_t l = 0; l < dog1::kLegCount; ++l) {
    if (!dog1::armPoseAllowed(kLegs[l], measuredLeg(l))) {
      gSupervisor.setArmPose(false, dog1::canNode(kLegs[l], Joint::Abad));
      return;
    }
  }
  gSupervisor.setArmPose(true, 0);
}

od::Frame targetFrame(uint8_t node) {
  for (uint8_t l = 0; l < dog1::kLegCount; ++l) {
    for (Joint j : kJoints) {
      if (dog1::canNode(kLegs[l], j) == node)
        return od::setInputPos(node, gJoint[indexOf(node)].command(dog1::jointValue(gTarget[l], j)), 0.0f, 0.0f);
    }
  }
  return od::setInputPos(node, 0.0f, 0.0f, 0.0f);  // not reached: every node is a leg's joint
}

// Arming sends every target at once, outside the pacer, and restarts their period.
void sendTargets(uint32_t now_us) {
  for (uint8_t node = 1; node <= dog1::kNodeCount; ++node) send(targetFrame(node));
  gPacer.targetsSent(now_us);
}

od::Frame pacedFrame(uint16_t due) {
  const uint8_t node = static_cast<uint8_t>(due & 0xFFu);
  switch (static_cast<dog1::TxKind>(due >> 8)) {
    case dog1::TxKind::Target:
      return targetFrame(node);
    case dog1::TxKind::Encoder:
      return od::requestEncoder(node);
    case dog1::TxKind::Iq:
      return od::requestIq(node);
    case dog1::TxKind::Vbus:
      break;
  }
  return od::requestVbus(node);
}

void handleFrame(const od::Frame& f, uint32_t now_ms) {
  const uint8_t node = od::nodeOf(f.id);
  if (node < 1u || node > dog1::kNodeCount) return;
  // Judge D51 silence/restart gaps by ISR arrival time (clamped <= now_ms across uint32 wrap)
  // so a loop() stall draining queued frames never causes false TurnLost (R16 M2).
  const uint32_t rx_ms = dog1::canhw::clampRxMs(f.rx_ms, now_ms);
  switch (od::cmdOf(f.id)) {
    case od::kHeartbeat: {
      uint32_t err = 0;
      uint8_t state = 0;
      if (od::parseHeartbeat(f, err, state)) {
        gSupervisor.onHeartbeat(node, rx_ms, err, state);
        if (!gJoint[indexOf(node)].onHeartbeat(err, rx_ms)) gSupervisor.onTurnLost(node);
      }
      break;
    }
    case od::kEncoderEstimates: {
      float pos = 0.0f;
      float vel = 0.0f;
      if (od::parseEncoder(f, pos, vel)) {
        if (!gJoint[indexOf(node)].onReading(pos, vel, rx_ms)) gSupervisor.onTurnLost(node);
        if (gJoint[indexOf(node)].kept()) gSupervisor.onEncoder(node, rx_ms);
      }
      break;
    }
    case od::kGetIq: {
      float setpoint = 0.0f;
      float measured = 0.0f;
      if (od::parseIq(f, setpoint, measured)) gIqMeasured[indexOf(node)] = measured;
      break;
    }
    case od::kGetVbus:
      if (od::parseVbus(f, gVbus)) {
        gVbusSeen = true;
        gVbusMs = rx_ms;
      }
      break;
    default:
      break;
  }
}

void readLink(uint32_t now_ms) {
  for (uint16_t n = 0; n < kLinkBytesPerPass && Serial1.available() > 0; ++n) {
    const int b = Serial1.read();
    if (b < 0) break;
    if (!gRx.feed(static_cast<uint8_t>(b))) continue;
    lk::Command c{};
    lk::Sync s{};
    if (lk::decodeCommand(gRx.data(), gRx.size(), c)) {
      gCmd = c;
      gRxCmdSeq = c.seq;
      gRxCmdValid = true;
      gSupervisor.onCommand(now_ms, (c.flags & lk::kFlagEnable) != 0, (c.flags & lk::kFlagResume) != 0);
      if (c.flags & lk::kFlagClearFault) gSupervisor.requestClearFault(now_ms);
    } else if (lk::decodeSync(gRx.data(), gRx.size(), s)) {
      // Side-effect-free causal barrier: never touches gSupervisor, gCmd, or actuator state (OPUS-R26-1).
      gRxSyncSeq = s.seq;
      gRxSyncValid = true;
    }
  }
}

void pollImu(uint32_t now_ms) {
  float roll = 0.0f;
  float pitch = 0.0f;
  const bool ok = gImuReady && dog1::imuhw::poll(roll, pitch);
  gImuTrack.onPoll(ok, now_ms, roll, pitch, dog1::pins::kImuRollSign, dog1::pins::kImuPitchUpSign, gRoll, gPitchUp);
}

bool imuFresh(uint32_t now_ms) { return gImuTrack.fresh(gImuReady, now_ms); }

// Every control tick, before the supervisor: body tilt and the largest joint
// following error, which it turns into a fault (D45).
void checkMotion(uint32_t now_ms) {
  // Stale, missing, or non-finite IMU: tilt is unknown, not level (C31, R16, OPUS-R16-3).
  // Single host-tested 3D inclination acosf(cosf(roll) * cosf(pitch)) shared with sim_server.py.
  const float tilt = dog1::bodyTiltRad(imuFresh(now_ms), gRoll, gPitchUp);
  float worst = 0.0f;
  uint8_t worst_node = 0;
  if (gMode == Mode::Active || gMode == Mode::Holding) {
    for (uint8_t l = 0; l < dog1::kLegCount; ++l) {
      for (Joint j : kJoints) {
        const uint8_t node = dog1::canNode(kLegs[l], j);
        const uint8_t i = indexOf(node);
        // slow joints, and fast ones moving away from their target; NaN if unreadable (D45, M24)
        const float e = dog1::countedFollowError(dog1::jointValue(gTarget[l], j), gJoint[i].joint(), gJoint[i].rate());
        if (!(e == e)) {
          if (worst == worst) {  // the first unreadable joint is the one reported
            worst = e;
            worst_node = node;
          }
        } else if (worst == worst && e > worst) {
          worst = e;
          worst_node = node;
        }
      }
    }
  }
  gSupervisor.onMotion(now_ms, tilt, worst, worst_node);
}

void pollTof(uint32_t now_ms) {
  bool valid = false;
  float range = 0.0f;
  if (gTofReady && dog1::tofhw::poll(valid, range)) {
    gRangeMm = valid ? range : 0.0f;
    gObstacle.onReading(now_ms, valid, range, imuFresh(now_ms) ? gPitchUp : NAN);
  }
}

// Every control tick: CoM shift filter and foot contact.
void senseTick(uint32_t now_ms) {
  gBalance.update(kDt, imuFresh(now_ms), gRoll, gPitchUp);
  for (uint8_t l = 0; l < dog1::kLegCount; ++l) {
    const uint8_t ia = indexOf(dog1::canNode(kLegs[l], Joint::A));
    const uint8_t ib = indexOf(dog1::canNode(kLegs[l], Joint::B));
    const float torque = dog1::jointTorqueFromIq(gIqMeasured[ia]) + dog1::jointTorqueFromIq(gIqMeasured[ib]);
    const int raw = analogRead(dog1::pins::kFsr[l]);
    gFsrRaw[l] = raw > 0 ? static_cast<uint16_t>(raw) : 0u;
    const float fsr = static_cast<float>(raw) - gFsrZero[l];
    gContact[l].update(fsr, torque);
  }
}

// One control step in Active mode: gait or joint command, IK, then the guard.
void controlTick(uint32_t now_ms) {
  // Nothing moves until every driver has said it is in closed loop: the targets stay the pose captured at arming,
  // so a driver whose request was lost is one still joint, not one limp joint among eleven moving ones (Neon
  // re-check 2026-12-02, dog1-code-1 F2). One that never says so faults DriverIdle.
  if (!gSupervisor.closedLoopConfirmed()) return;
  const bool joint_mode = gCmd.gait == lk::GaitMode::Joint;
  // Entering or leaving joint mode jumps between the gait and the sliders (which start from telemetry): settle as
  // on arming so neither direction snaps at 15 rad/s (Audit 2026-12-07, DOG1-FIRMWARE-PI-SIM-APP-6).
  if ((gLastGait == lk::GaitMode::Joint) != joint_mode) {
    gSettling = true;
    gGait.reset();
  }
  gLastGait = gCmd.gait;
  dog1::Vec3 feet[dog1::kLegCount];
  if (!joint_mode && gSettling) {
    for (uint8_t l = 0; l < dog1::kLegCount; ++l) feet[l] = dog1::neutralFoot(kLegs[l]);
  } else if (!joint_mode) {
    float vx = static_cast<float>(gCmd.vx_mm_s);
    if (vx > 0.0f && gObstacle.blocked(now_ms)) vx = 0.0f;  // forward only; backing and turning stay free
    const dog1::GaitCommand gc{vx, static_cast<float>(gCmd.vy_mm_s), 0.001f * static_cast<float>(gCmd.wz_mrad_s),
                               gCmd.gait == lk::GaitMode::Trot};
    const dog1::Shift s = gBalance.shift();
    gGait.step(kDt, gc, s.x, s.y, feet);
  }
  dog1::LegJoints req[dog1::kLegCount] = {};
  bool have[dog1::kLegCount] = {};
  for (uint8_t l = 0; l < dog1::kLegCount; ++l) {
    have[l] = true;
    if (joint_mode) {
      const uint8_t base = static_cast<uint8_t>(dog1::kJointsPerLeg * l);
      req[l] = {0.001f * static_cast<float>(gCmd.joint_mrad[base]),
                0.001f * static_cast<float>(gCmd.joint_mrad[base + 1]),
                0.001f * static_cast<float>(gCmd.joint_mrad[base + 2])};
    } else {
      have[l] = dog1::inverseKinematics(kLegs[l], feet[l], req[l]);
    }
  }
  if (dog1::stepTargets(gTarget, req, have, kDt, gSettling, gRejected)) gSettling = false;
}

void sendTelemetry(uint32_t now_ms) {
  lk::Telemetry t{};
  t.seq = gTxSeq++;
  t.mode = static_cast<uint8_t>(gMode);
  t.fault = static_cast<uint8_t>(gSupervisor.fault());
  t.fault_node = gSupervisor.faultNode();
  t.gait = static_cast<uint8_t>(gCmd.gait);
  uint8_t status = gSelfTestOk ? lk::kStatusSelfTestOk : 0;
  if (gObstacle.blocked(now_ms)) status = static_cast<uint8_t>(status | lk::kStatusObstacleStop);
  for (uint8_t l = 0; l < dog1::kLegCount; ++l) {
    if (gContact[l].inContact()) status = static_cast<uint8_t>(status | (lk::kStatusContactFL << l));
  }
  if (gVbusSeen && ((now_ms - gVbusMs) >= kVbusStaleMs || gVbus < pr::BATTERY_LOW_V))
    status = static_cast<uint8_t>(status | lk::kStatusBatteryLow);
  dog1::fillSensorTelemetry(t, status, imuFresh(now_ms), gRoll, gPitchUp, gObstacle, gRangeMm, now_ms);
  dog1::fillJointTelemetry(gJoint, now_ms, t.joint_mrad);
  t.ack_flags = static_cast<uint8_t>((gAppliedCmdValid ? lk::kAckCmdValid : 0u) |
                                     (gAppliedSyncValid ? lk::kAckSyncValid : 0u));
  t.cmd_ack = gAppliedCmdValid ? gAppliedCmdSeq : 0u;
  t.sync_ack = gAppliedSyncValid ? gAppliedSyncSeq : 0u;
  uint8_t buf[2 * (lk::kTelemetryLen + 2) + 2];
  const size_t n = lk::encodeTelemetry(t, buf, sizeof(buf));
  if (n > 0) Serial1.write(buf, n);
}

// Repeat timers, stamped by onModeChange so a change pass does not repeat its own frames (Neon review 2026-12-02,
// M24: 49 frames arming or faulting, 61 leaving Fault, against 40 held). The periodic frames wait in the pacer.
uint32_t gLastEstopMs = 0;
uint32_t gLastIdleMs = 0;
bool gClosedLoopPending = false;  // armed: the closed-loop requests wait for the targets to leave
uint32_t gClosedLoopAtUs = 0;

void onModeChange(Mode from, Mode to, uint32_t now_ms) {
  const uint32_t now_us = micros();
  // Holding keeps a pending closed-loop request: it goes once the targets are out (dog1-code-6 F4).
  if (to == Mode::Idle || to == Mode::Fault) gClosedLoopPending = false;
  switch (to) {
    case Mode::Active:
      if (from == Mode::Idle) {
        captureTargets();
        // Each driver holds the measured pose as its input before it enters closed loop. Stock 0.5.1
        // also takes its own estimate on entry (axis.cpp:319-338); a build that does not would run on
        // its last target from before Idle (Neon review 2026-12-02, C27; calibration section 2 step 6).
        sendTargets(now_us);
        gClosedLoopPending = true;  // in loop(), once the targets have left, so no request overtakes its target
        gClosedLoopAtUs = now_us + kClosedLoopAfterUs;
      }
      gSettling = true;  // from Idle or Holding: to the first targets at the arming rate (D44)
      gGait.reset();
      break;
    case Mode::Idle:
      if (from == Mode::Fault) clearAll(now_ms);
      setAllAxes(od::kIdle);
      gLastIdleMs = now_ms;
      break;
    case Mode::Fault:
      // Abort pending CAN TX frames and drop queued outbox frames so stale Clear_Errors / ClosedLoop
      // cannot trail or overtake estopAll() (w4-dog1-fw-main M1, R16).
      dog1::canhw::abortTx();
      gOutCount = 0;
      gPacer.aborted(now_us);
      estopAll();
      gLastEstopMs = now_ms;
      break;
    case Mode::Holding:
      break;
  }
}

void syncMode(uint32_t now_ms) {
  const Mode m = gSupervisor.mode();
  if (m != gMode) {
    onModeChange(gMode, m, now_ms);
    gMode = m;
  }
}

const char* modeName(Mode m) {
  switch (m) {
    case Mode::Idle:
      return "idle";
    case Mode::Active:
      return "active";
    case Mode::Holding:
      return "holding";
    case Mode::Fault:
      return "fault";
  }
  return "?";
}

bool kinematicsSelfTest() {
  bool ok = true;
  for (Leg leg : kLegs) {
    const dog1::LegJoints zero{0.0f, 0.0f, 0.0f};
    dog1::Vec3 foot{};
    dog1::LegJoints back{};
    dog1::Vec3 again{};
    ok = ok && dog1::jointPoseAllowed(leg, zero) && dog1::forwardKinematics(leg, zero, foot) &&
         dog1::inverseKinematics(leg, foot, back) && dog1::forwardKinematics(leg, back, again) &&
         fabsf(back.abad) < 1e-3f && fabsf(back.a) < 1e-3f && fabsf(back.b) < 1e-3f &&
         fabsf(again.x - foot.x) + fabsf(again.y - foot.y) + fabsf(again.z - foot.z) < 0.05f;
  }
  return ok;
}

bool canSelfTest() {
  const od::Frame f = od::setInputPos(5, 1.25f, 0.5f, -0.2f);
  float pos = 0.0f;
  float vel = 0.0f;
  float torque = 0.0f;
  return f.id == ((5u << 5) | 0x0Cu) && od::parseSetInputPos(f, pos, vel, torque) &&
         fabsf(pos - 1.25f) < 1e-6f && fabsf(vel - 0.5f) < 1e-3f && fabsf(torque + 0.2f) < 1e-3f &&
         dog1::canNode(Leg::BR, Joint::B) == 12u;
}

bool linkSelfTest() {
  lk::Command c{};
  c.seq = 7;
  c.flags = lk::kFlagEnable;
  c.gait = lk::GaitMode::Trot;
  c.vx_mm_s = -300;
  c.joint_mrad[11] = -1234;
  uint8_t buf[2 * (lk::kTelemetryLen + 2) + 2];
  const size_t n = lk::encodeCommand(c, buf, sizeof(buf));
  lk::SlipDecoder d;
  lk::Command o{};
  bool got = false;
  for (size_t i = 0; i < n; ++i) {
    if (d.feed(buf[i]) && lk::decodeCommand(d.data(), d.size(), o)) got = true;
  }
  lk::Sync s{42u};
  const size_t sn = lk::encodeSync(s, buf, sizeof(buf));
  lk::Sync so{};
  bool gotSync = false;
  for (size_t i = 0; i < sn; ++i) {
    if (d.feed(buf[i]) && lk::decodeSync(d.data(), d.size(), so)) gotSync = true;
  }
  lk::Telemetry t{};
  t.seq = 9u;
  t.ack_flags = static_cast<uint8_t>(lk::kAckCmdValid | lk::kAckSyncValid);
  t.cmd_ack = 7u;
  t.sync_ack = 42u;
  const size_t tn = lk::encodeTelemetry(t, buf, sizeof(buf));
  lk::Telemetry to{};
  bool gotTel = false;
  for (size_t i = 0; i < tn; ++i) {
    if (d.feed(buf[i]) && lk::decodeTelemetry(d.data(), d.size(), to)) gotTel = true;
  }
  return got && o.seq == 7 && o.gait == lk::GaitMode::Trot && o.vx_mm_s == -300 && o.joint_mrad[11] == -1234 &&
         gotSync && so.seq == 42u && gotTel && to.ack_flags == t.ack_flags && to.cmd_ack == 7u && to.sync_ack == 42u &&
         lk::toMrad(NAN) == lk::kNoReadingMrad && lk::toMrad(-100.0f) == lk::kMradMin;
}

bool gaitSelfTest() {
  bool ok = true;
  for (Leg leg : kLegs) {
    dog1::LegJoints q{};
    ok = ok && dog1::inverseKinematics(leg, dog1::neutralFoot(leg), q) && dog1::jointPoseAllowed(leg, q);
  }
  return ok;
}

}  // namespace

void setup() {
  // Teensy 4.1 initializes USB CDC early at startup; omit USB CDC begin so boot never blocks
  // 750-2000 ms waiting for a PC host before CAN/Idle setup runs (R16).
  Serial1.addMemoryForRead(gLinkRxBuf, sizeof(gLinkRxBuf));
  Serial1.addMemoryForWrite(gLinkTxBuf, sizeof(gLinkTxBuf));
  Serial1.begin(pr::LINK_BAUD);
  for (uint8_t i = 0; i < dog1::kNodeCount; ++i) {
    gIqMeasured[i] = 0.0f;
  }
  dog1::canhw::begin(pr::CAN_BAUD);
  gSupervisor.setMotionLimits(pr::TILT_FAULT_DEG * kDeg, pr::TILT_FAULT_MS, pr::FOLLOW_ERROR_MAX_RAD, pr::FOLLOW_ERROR_MS,
                              pr::FOLLOW_ERROR_WINDOW_MS);
  // A Teensy reset can find drivers in closed loop (idle them now) or tripped by
  // their watchdog (the Idle repeat clears them once heard; D38, D51).
  setAllAxes(od::kIdle);
  analogReadResolution(pr::FSR_ADC_BITS);
  for (uint8_t l = 0; l < dog1::kLegCount; ++l) {
    gFsrZero[l] = 0.0f;
    gFsrRaw[l] = 0u;
  }
  gImuReady = dog1::imuhw::begin(static_cast<uint16_t>(pr::IMU_REPORT_INTERVAL_MS));
  gTofReady = dog1::tofhw::begin(pr::TOF_TIMING_BUDGET_US, pr::TOF_PERIOD_MS, static_cast<uint8_t>(pr::TOF_ROI_SPADS));
  gSelfTestOk = kinematicsSelfTest() && canSelfTest() && linkSelfTest() && gaitSelfTest();
}

void loop() {
  static uint32_t lastCtrl = 0;
  static bool idleClear = false;
  static uint32_t lastTelemetry = 0;
  static uint32_t lastReport = 0;
  static uint32_t lastTof = 0;
  const uint32_t nowMs = millis();
  const uint32_t nowUs = micros();

  od::Frame f{};
  for (uint16_t n = 0; n < kCanReadsPerPass && dog1::canhw::read(f); ++n) handleFrame(f, nowMs);
  // Immediately sync gMode if handleFrame() tripped gSupervisor.onTurnLost() (w4-dog1-fw-main M2).
  syncMode(nowMs);
  readLink(nowMs);

  if (nowUs - lastCtrl >= kCtrlPeriodUs) {
    lastCtrl = nowUs;
    // Poll IMU before checkMotion()/update() so safety checks and senseTick() see the same fresh sample (M4).
    pollImu(nowMs);
    checkArmPose();
    checkMotion(nowMs);
    (void)gSupervisor.update(nowMs);
    syncMode(nowMs);
    if (!gSupervisor.armPending()) {
      if (gRxCmdValid) {
        gAppliedCmdSeq = gRxCmdSeq;
        gAppliedCmdValid = true;
      }
      if (gRxSyncValid) {
        gAppliedSyncSeq = gRxSyncSeq;
        gAppliedSyncValid = true;
      }
    }
    senseTick(nowMs);
    if (gMode == Mode::Active) controlTick(nowMs);
  }
  if (nowMs - lastTof >= kTofPollMs) {
    lastTof = nowMs;
    pollTof(nowMs);
  }
  flushOutbox();
  // Closed loop goes once every target has physically cleared the CAN TX path (gOutCount == 0,
  // pacer drained, and canhw::txIdle()), so CLOSED_LOOP can never overtake Set_Input_Pos (dog1-code-6 F2, R16).
  if (gClosedLoopPending && (gMode == Mode::Active || gMode == Mode::Holding) &&
      static_cast<int32_t>(micros() - gClosedLoopAtUs) >= 0 && gOutCount == 0 && gPacer.queued(micros()) <= 0.0f &&
      dog1::canhw::txIdle()) {
    gClosedLoopPending = false;
    setAllAxes(od::kClosedLoop);
  }
  // Targets, encoder, Iq and bus voltage requests, as the bus takes them (dog1-code-3 F2). The time is read here,
  // after this pass's mode change, never the pass's earlier nowUs (dog1-code-3 F1).
  uint16_t due[kTxHeld];
  const uint16_t paced = gOutCount == 0 && !gClosedLoopPending
                             ? gPacer.next(micros(), gMode == Mode::Active || gMode == Mode::Holding, due, kTxHeld)
                             : 0u;
  for (uint16_t i = 0; i < paced; ++i) writeFrame(pacedFrame(due[i]));
  // In Idle, repeat Idle and clear the drivers' latched errors (a watchdog trip, the
  // e-stop's own bit), so a lost frame leaves no joint powered and a stale error does
  // not block arming. Arming still needs every driver error-free (D38). Each goes every
  // 100 ms, the two 50 ms apart so they stay well inside the pacer's transmit budget
  // beside the periodic polls.
  // A repeat waits for the outbox to empty, so it never stacks on a change.
  if (gMode == Mode::Idle && gOutCount == 0 && nowMs - gLastIdleMs >= kIdleRepeatMs / 2u) {
    gLastIdleMs = nowMs;
    idleClear = !idleClear;
    if (idleClear) {
      idleClearAll(nowMs);
    } else {
      setAllAxes(od::kIdle);
    }
  }
  if (gMode == Mode::Fault && gOutCount == 0 && nowMs - gLastEstopMs >= kEstopRepeatMs) {
    gLastEstopMs = nowMs;
    estopAll();
  }
  if (nowMs - lastTelemetry >= kTelemetryPeriodMs) {
    lastTelemetry = nowMs;
    sendTelemetry(nowMs);
  }
  if (nowMs - lastReport >= 1000u) {
    lastReport = nowMs;
    // Non-blocking 1 Hz USB debug report (D38, OPUS-R4-2): never stall loop() past the 100 ms driver watchdog.
    // Commissioning reads follow peak (D45; Neon review 2026-12-02, C31) and raw 12-bit FSR counts (docs/calibration.md).
    dog1::UsbReport report{};
    report.self_test_ok = gSelfTestOk;
    report.mode = modeName(gMode);
    report.rejected_targets = gRejected;
    report.can_tx_dropped = gTxDropped;
    report.can_rx_dropped = dog1::canhw::rxDropped();
    report.imu_ready = gImuReady;
    report.tof_ready = gTofReady;
    report.tof_errors = dog1::tofhw::errorCount();
    report.tof_bus_clears = dog1::tofhw::busClearCount();
    report.follow_peak_rad = gSupervisor.followPeak();
    report.follow_peak_node = gSupervisor.followPeakNode();
    report.fsr_raw[0] = gFsrRaw[0];
    report.fsr_raw[1] = gFsrRaw[1];
    report.fsr_raw[2] = gFsrRaw[2];
    report.fsr_raw[3] = gFsrRaw[3];
    report.usb_reports_dropped = gUsbReportsDropped;
    dog1::writeUsbReportNonBlocking(Serial, report, gUsbReportsDropped);
  }
}
