#include "joints.h"

#include <math.h>

#include "dog1_params.h"
#include "link.h"

namespace dog1 {
namespace {

constexpr float kTwoPi = 6.283185307179586f;
constexpr uint32_t kWatchdogExpired = 0x800u;  // AXIS_ERROR_WATCHDOG_TIMER_EXPIRED, ODrive 0.5.1
constexpr uint32_t kEstopRequested = 0x4000u;  // AXIS_ERROR_ESTOP_REQUESTED, ODrive 0.5.1

}  // namespace

uint8_t canNode(Leg leg, Joint joint) {
  return static_cast<uint8_t>(1u + kJointsPerLeg * static_cast<uint8_t>(leg) + static_cast<uint8_t>(joint));
}

bool jointOfNode(uint8_t node, Leg& leg, Joint& joint) {
  if (node < 1u || node > kNodeCount) return false;
  const uint8_t i = static_cast<uint8_t>(node - 1u);
  leg = static_cast<Leg>(i / kJointsPerLeg);
  joint = static_cast<Joint>(i % kJointsPerLeg);
  return true;
}

float jointValue(const LegJoints& q, Joint joint) {
  switch (joint) {
    case Joint::Abad:
      return q.abad;
    case Joint::A:
      return q.a;
    case Joint::B:
      return q.b;
  }
  return 0.0f;
}

void setJoint(LegJoints& q, Joint joint, float value) {
  switch (joint) {
    case Joint::Abad:
      q.abad = value;
      break;
    case Joint::A:
      q.a = value;
      break;
    case Joint::B:
      q.b = value;
      break;
  }
}

JointCal defaultCal() { return {1.0f, 0.0f}; }

float motorTurns(float joint_rad, const JointCal& cal) {
  return cal.zero_turns + cal.direction * joint_rad * param::CAPSTAN_RATIO / kTwoPi;
}

float jointRad(float motor_turns, const JointCal& cal) {
  return (motor_turns - cal.zero_turns) * kTwoPi / (param::CAPSTAN_RATIO * cal.direction);
}

float turnOffset(float motor_turns, const JointCal& cal) { return roundf(cal.zero_turns - motor_turns); }

void DriverJoint::heard(uint32_t now_ms) {
  if (seen_ && now_ms - heard_ms_ >= param::DRIVER_FEEDBACK_TIMEOUT_MS) doubt_ = true;
  heard_ms_ = now_ms;
}

bool DriverJoint::onReading(float driver_turns, float driver_turns_s, uint32_t now_ms) {
  kept_ = false;
  // Not a reading: ignored, and not counted as hearing the driver (Neon review 2026-12-02, C28).
  if (!(driver_turns == driver_turns) || !(driver_turns - driver_turns == 0.0f) ||
      !(driver_turns_s == driver_turns_s) || !(driver_turns_s - driver_turns_s == 0.0f)) {
    return !lost_;
  }
  heard(now_ms);
  if (!seen_) offset_ = turnOffset(driver_turns, cal_);  // once per Teensy start (D43, D51)
  seen_ = true;
  // A count heard after a silence is not shown until its heartbeat judges it: a restarted
  // driver's would read a turn off in telemetry and the arm-pose check meanwhile (C28).
  if (!doubt_) {
    last_ = driver_turns;
    last_s_ = driver_turns_s;
    reading_ms_ = now_ms;
    kept_ = true;
  }
  return !lost_;
}

bool DriverJoint::onHeartbeat(uint32_t axis_error, uint32_t now_ms) {
  heard(now_ms);
  error_ = axis_error;
  // A restarted 0.5.1 driver sends no heartbeat for 1.5 s, and by then may hold the
  // same watchdog error as one that ran on: a gap this long is a lost turn whatever
  // the heartbeat carries (D51).
  if (beat_seen_ && now_ms - beat_ms_ >= param::DRIVER_RESTART_GAP_MS) lost_ = true;
  beat_ms_ = now_ms;
  beat_seen_ = true;
  if (doubt_) {
    // Within that gap a restart shows as cleared errors. A driver that ran on deaf
    // to the Teensy has latched its own watchdog error and keeps its turn.
    if (!(axis_error & kWatchdogExpired)) lost_ = true;
    doubt_ = false;
  }
  return !lost_;
}

bool DriverJoint::mayClear(uint32_t now_ms) const {
  // Never a lost turn (the error word is the evidence), never a driver whose heartbeats
  // stopped while its readings go on or that has not heartbeat at all (Neon review
  // 2026-12-02, M24).
  return seen_ && !doubt_ && !lost_ && beat_seen_ &&
         now_ms - heard_ms_ < param::DRIVER_FEEDBACK_TIMEOUT_MS / 2u &&
         now_ms - beat_ms_ < param::DRIVER_FEEDBACK_TIMEOUT_MS;
}

bool DriverJoint::idleClearable(uint32_t now_ms) const {
  // Only what a driver latches by itself; a real fault (over-temperature, encoder) stays until the operator's
  // Clear fault (Neon review 2026-12-02, minor). And only once the driver has reported it: a clear sent to a
  // driver whose last word was 0 would wipe a fault it latched since, before the Teensy ever saw it (Neon
  // re-check 2026-12-02, dog1-code-2 F1).
  return mayClear(now_ms) && error_ != 0u && (error_ & ~(kWatchdogExpired | kEstopRequested)) == 0u;
}

bool DriverJoint::fresh(uint32_t now_ms) const {
  return seen_ && !doubt_ && !lost_ && (now_ms - reading_ms_) < param::DRIVER_FEEDBACK_TIMEOUT_MS;
}

float DriverJoint::joint() const { return seen_ ? jointRad(last_ + offset_, cal_) : NAN; }

float DriverJoint::rate() const { return last_s_ * kTwoPi / (param::CAPSTAN_RATIO * cal_.direction); }

float DriverJoint::command(float joint_rad) const { return motorTurns(joint_rad, cal_) - offset_; }

float countedFollowError(float target_rad, float measured_rad, float rate_rad_s) {
  const float e = target_rad - measured_rad;
  if (!(e - e == 0.0f) || !(rate_rad_s - rate_rad_s == 0.0f)) return NAN;
  if (fabsf(rate_rad_s) < param::FOLLOW_STALL_RAD_S) return fabsf(e);
  if (e * rate_rad_s > 0.0f) return 0.0f;  // moving toward the target: a lag, not a jam
  return fabsf(e);
}

LegJoints stepToward(const LegJoints& from, const LegJoints& to, float max_step_rad) {
  if (!(max_step_rad > 0.0f) || !(max_step_rad - max_step_rad == 0.0f)) return from;
  const float d0 = to.abad - from.abad;
  const float d1 = to.a - from.a;
  const float d2 = to.b - from.b;
  const float m = fmaxf(fabsf(d0), fmaxf(fabsf(d1), fabsf(d2)));
  if (!(m > max_step_rad)) return to;
  const float s = max_step_rad / m;
  return {from.abad + s * d0, from.a + s * d1, from.b + s * d2};
}

bool armPoseAllowed(Leg leg, const LegJoints& q) {
  const float s = param::ARM_POSE_SCALE;
  return jointPoseAllowed(leg, {s * q.abad, s * q.a, s * q.b});
}

bool stepTargets(LegJoints target[kLegCount], const LegJoints request[kLegCount], const bool have[kLegCount],
                 float dt_s, bool settling, uint32_t& rejected) {
  const float speed = settling ? param::ARM_SPEED_MAX_RAD_S : param::JOINT_SPEED_MAX_RAD_S;
  const float max_step_rad = speed * dt_s;
  bool reached = true;
  for (uint8_t l = 0; l < kLegCount; ++l) {
    const LegJoints before = target[l];
    if (!have[l] || !guardTarget(static_cast<Leg>(l), before, request[l], max_step_rad, target[l])) {
      ++rejected;
      reached = false;
    } else if (target[l].abad != request[l].abad || target[l].a != request[l].a || target[l].b != request[l].b) {
      reached = false;
    }
  }
  return reached;
}

bool guardTarget(Leg leg, const LegJoints& current, const LegJoints& requested, float max_step_rad,
                 LegJoints& next) {
  if (!jointPoseAllowed(leg, requested)) return false;
  next = stepToward(current, requested, max_step_rad);
  return true;
}

int16_t telemetryMrad(const DriverJoint& j, uint32_t now_ms) {
  return j.fresh(now_ms) ? link::toMrad(j.joint()) : link::kNoReadingMrad;
}

void fillJointTelemetry(const DriverJoint (&joints)[kNodeCount], uint32_t now_ms,
                        int16_t (&joint_mrad)[kNodeCount]) {
  static_assert(kNodeCount == link::kJointCount, "joint telemetry array size mismatch");
  for (uint8_t i = 0; i < kNodeCount; ++i) {
    joint_mrad[i] = telemetryMrad(joints[i], now_ms);
  }
}

}  // namespace dog1
