#include "joints.h"

#include <math.h>

#include "dog1_params.h"

namespace dog1 {
namespace {

constexpr float kTwoPi = 6.283185307179586f;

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

bool DriverJoint::onReading(float driver_turns, uint32_t now_ms, uint32_t silence_ms) {
  if (!seen_ || now_ms - last_ms_ >= silence_ms) offset_ = turnOffset(driver_turns, cal_);
  seen_ = true;
  last_ = driver_turns;
  last_ms_ = now_ms;
  return !lost_;
}

float DriverJoint::joint() const { return jointRad(last_ + offset_, cal_); }

float DriverJoint::command(float joint_rad) const { return motorTurns(joint_rad, cal_) - offset_; }

LegJoints stepToward(const LegJoints& from, const LegJoints& to, float max_step_rad) {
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
                 float max_step_rad, uint32_t& rejected) {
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

}  // namespace dog1
