// dog1 main controller (Teensy 4.1).
//
// Step F3a: command link from the Pi 4 (SLIP over Serial1) and the trot gait,
// on top of the CAN drivers, joint guard and safety supervisor. The IMU,
// range sensor obstacle stop and foot contact are added in the next step.
#include <Arduino.h>
#include <math.h>

#include "can_hw.h"
#include "dog1_params.h"
#include "gait.h"
#include "joints.h"
#include "kinematics.h"
#include "link.h"
#include "odrive_can.h"
#include "safety.h"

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
constexpr uint32_t kTelemetryPeriodMs = 1000u / pr::TELEMETRY_RATE_HZ;
constexpr uint32_t kEstopRepeatMs = 100u;
constexpr float kDt = 1.0f / static_cast<float>(pr::CONTROL_RATE_HZ);

dog1::Supervisor gSupervisor(pr::COMMAND_TIMEOUT_MS, pr::DRIVER_FEEDBACK_TIMEOUT_MS);
dog1::JointCal gCal[dog1::kNodeCount];
float gMotorPos[dog1::kNodeCount];
float gIqMeasured[dog1::kNodeCount];
dog1::LegJoints gTarget[dog1::kLegCount];
dog1::Gait gGait;
lk::SlipDecoder gRx;
lk::Command gCmd{};
Mode gMode = Mode::Idle;
uint8_t gTxSeq = 0;
uint32_t gRejected = 0;
bool gSelfTestOk = false;

uint8_t indexOf(uint8_t node) { return static_cast<uint8_t>(node - 1u); }

void send(const od::Frame& f) { (void)dog1::canhw::write(f); }

void setAllAxes(uint32_t state) {
  for (uint8_t node = 1; node <= dog1::kNodeCount; ++node) send(od::setAxisState(node, state));
}

void estopAll() {
  for (uint8_t node = 1; node <= dog1::kNodeCount; ++node) send(od::estop(node));
}

void clearAll() {
  for (uint8_t node = 1; node <= dog1::kNodeCount; ++node) send(od::clearErrors(node));
}

int16_t toMrad(float rad) {
  const float v = rad * 1000.0f;
  if (!(v == v)) return 0;
  if (v > 32767.0f) return 32767;
  if (v < -32768.0f) return -32768;
  return static_cast<int16_t>(lroundf(v));
}

// Hold where the legs are when the drivers are enabled, so nothing jumps.
void captureTargets() {
  for (uint8_t l = 0; l < dog1::kLegCount; ++l) {
    for (Joint j : kJoints) {
      const uint8_t i = indexOf(dog1::canNode(kLegs[l], j));
      dog1::setJoint(gTarget[l], j, dog1::jointRad(gMotorPos[i], gCal[i]));
    }
  }
}

void sendTargets() {
  for (uint8_t l = 0; l < dog1::kLegCount; ++l) {
    for (Joint j : kJoints) {
      const uint8_t node = dog1::canNode(kLegs[l], j);
      const float turns = dog1::motorTurns(dog1::jointValue(gTarget[l], j), gCal[indexOf(node)]);
      send(od::setInputPos(node, turns, 0.0f, 0.0f));
    }
  }
}

void handleFrame(const od::Frame& f, uint32_t now_ms) {
  const uint8_t node = od::nodeOf(f.id);
  if (node < 1u || node > dog1::kNodeCount) return;
  switch (od::cmdOf(f.id)) {
    case od::kHeartbeat: {
      uint32_t err = 0;
      uint8_t state = 0;
      if (od::parseHeartbeat(f, err, state)) gSupervisor.onHeartbeat(node, now_ms, err);
      break;
    }
    case od::kEncoderEstimates: {
      float pos = 0.0f;
      float vel = 0.0f;
      if (od::parseEncoder(f, pos, vel)) {
        gMotorPos[indexOf(node)] = pos;
        gSupervisor.onEncoder(node, now_ms);
      }
      break;
    }
    case od::kGetIq: {
      float setpoint = 0.0f;
      float measured = 0.0f;
      if (od::parseIq(f, setpoint, measured)) gIqMeasured[indexOf(node)] = measured;
      break;
    }
    default:
      break;
  }
}

void readLink(uint32_t now_ms) {
  while (Serial1.available() > 0) {
    const int b = Serial1.read();
    if (b < 0) break;
    lk::Command c{};
    if (gRx.feed(static_cast<uint8_t>(b)) && lk::decodeCommand(gRx.data(), gRx.size(), c)) {
      gCmd = c;
      gSupervisor.onCommand(now_ms, (c.flags & lk::kFlagEnable) != 0);
      if (c.flags & lk::kFlagClearFault) gSupervisor.requestClearFault(now_ms);
    }
  }
}

// One control step in Active mode: gait or joint command, IK, then the guard.
void controlTick() {
  const bool joint_mode = gCmd.gait == lk::GaitMode::Joint;
  dog1::Vec3 feet[dog1::kLegCount];
  if (!joint_mode) {
    const dog1::GaitCommand gc{static_cast<float>(gCmd.vx_mm_s), static_cast<float>(gCmd.vy_mm_s),
                               0.001f * static_cast<float>(gCmd.wz_mrad_s), gCmd.gait == lk::GaitMode::Trot};
    gGait.step(kDt, gc, 0.0f, 0.0f, feet);
  }
  const float max_step = pr::JOINT_SPEED_MAX_RAD_S * kDt;
  for (uint8_t l = 0; l < dog1::kLegCount; ++l) {
    dog1::LegJoints req{};
    bool have = true;
    if (joint_mode) {
      const uint8_t base = static_cast<uint8_t>(dog1::kJointsPerLeg * l);
      req = {0.001f * static_cast<float>(gCmd.joint_mrad[base]), 0.001f * static_cast<float>(gCmd.joint_mrad[base + 1]),
             0.001f * static_cast<float>(gCmd.joint_mrad[base + 2])};
    } else {
      have = dog1::inverseKinematics(kLegs[l], feet[l], req);
    }
    if (!have || !dog1::guardTarget(kLegs[l], gTarget[l], req, max_step, gTarget[l])) ++gRejected;
  }
}

void sendTelemetry() {
  lk::Telemetry t{};
  t.seq = gTxSeq++;
  t.mode = static_cast<uint8_t>(gMode);
  t.fault = static_cast<uint8_t>(gSupervisor.fault());
  t.fault_node = gSupervisor.faultNode();
  t.gait = static_cast<uint8_t>(gCmd.gait);
  t.status = gSelfTestOk ? lk::kStatusSelfTestOk : 0;
  for (uint8_t i = 0; i < dog1::kNodeCount; ++i) t.joint_mrad[i] = toMrad(dog1::jointRad(gMotorPos[i], gCal[i]));
  uint8_t buf[2 * (lk::kTelemetryLen + 2) + 2];
  const size_t n = lk::encodeTelemetry(t, buf, sizeof(buf));
  if (n > 0) Serial1.write(buf, n);
}

void onModeChange(Mode from, Mode to) {
  switch (to) {
    case Mode::Active:
      if (from == Mode::Idle) {
        captureTargets();
        setAllAxes(od::kClosedLoop);
      }
      gGait.reset();
      break;
    case Mode::Idle:
      if (from == Mode::Fault) clearAll();
      setAllAxes(od::kIdle);
      break;
    case Mode::Fault:
      estopAll();
      break;
    case Mode::Holding:
      break;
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
  uint8_t buf[2 * (lk::kCommandLen + 2) + 2];
  const size_t n = lk::encodeCommand(c, buf, sizeof(buf));
  lk::SlipDecoder d;
  lk::Command o{};
  bool got = false;
  for (size_t i = 0; i < n; ++i) {
    if (d.feed(buf[i]) && lk::decodeCommand(d.data(), d.size(), o)) got = true;
  }
  return got && o.seq == 7 && o.gait == lk::GaitMode::Trot && o.vx_mm_s == -300 && o.joint_mrad[11] == -1234;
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
  Serial.begin(115200);
  Serial1.begin(pr::LINK_BAUD);
  for (uint8_t i = 0; i < dog1::kNodeCount; ++i) {
    gCal[i] = dog1::defaultCal();
    gMotorPos[i] = 0.0f;
    gIqMeasured[i] = 0.0f;
  }
  dog1::canhw::begin(pr::CAN_BAUD);
  gSelfTestOk = kinematicsSelfTest() && canSelfTest() && linkSelfTest() && gaitSelfTest();
}

void loop() {
  static uint32_t lastCtrl = 0;
  static uint32_t lastCmd = 0;
  static uint32_t lastIq = 0;
  static uint32_t lastEstop = 0;
  static uint32_t lastTelemetry = 0;
  static uint32_t lastReport = 0;
  const uint32_t nowMs = millis();
  const uint32_t nowUs = micros();

  od::Frame f{};
  while (dog1::canhw::read(f)) handleFrame(f, nowMs);
  readLink(nowMs);

  if (nowUs - lastCtrl >= kCtrlPeriodUs) {
    lastCtrl = nowUs;
    const Mode m = gSupervisor.update(nowMs);
    if (m != gMode) {
      onModeChange(gMode, m);
      gMode = m;
    }
    if (gMode == Mode::Active) controlTick();
  }
  if ((gMode == Mode::Active || gMode == Mode::Holding) && nowUs - lastCmd >= kCmdPeriodUs) {
    lastCmd = nowUs;
    sendTargets();
  }
  if (nowUs - lastIq >= kIqPeriodUs) {
    lastIq = nowUs;
    for (uint8_t node = 1; node <= dog1::kNodeCount; ++node) send(od::requestIq(node));
  }
  if (gMode == Mode::Fault && nowMs - lastEstop >= kEstopRepeatMs) {
    lastEstop = nowMs;
    estopAll();
  }
  if (nowMs - lastTelemetry >= kTelemetryPeriodMs) {
    lastTelemetry = nowMs;
    sendTelemetry();
  }
  if (nowMs - lastReport >= 1000u) {
    lastReport = nowMs;
    Serial.print("dog1 self-test ");
    Serial.print(gSelfTestOk ? "ok" : "FAILED");
    Serial.print(", mode ");
    Serial.print(modeName(gMode));
    Serial.print(", rejected targets ");
    Serial.println(gRejected);
  }
}
