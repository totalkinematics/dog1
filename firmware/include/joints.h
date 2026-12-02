// Joint map, motor conversion and the target guard (decisions D21, D22).
// Pure code with no Arduino dependency.
#pragma once

#include <stdint.h>

#include "kinematics.h"

namespace dog1 {

enum class Joint : uint8_t { Abad = 0, A = 1, B = 2 };
constexpr uint8_t kJointsPerLeg = 3;
constexpr uint8_t kNodeCount = kLegCount * kJointsPerLeg;

// CAN node ids from spec section 4.3: FL 1-3, FR 4-6, BL 7-9, BR 10-12, in
// the order ab/ad, A, B.
uint8_t canNode(Leg leg, Joint joint);
bool jointOfNode(uint8_t node, Leg& leg, Joint& joint);

float jointValue(const LegJoints& q, Joint joint);
void setJoint(LegJoints& q, Joint joint, float value);

// Motor turns = zero_turns + direction * joint_rad * CAPSTAN_RATIO / (2 pi).
// direction (+1 or -1) and zero_turns come from calibration (docs/calibration.md).
struct JointCal {
  float direction;
  float zero_turns;
};

JointCal defaultCal();
float motorTurns(float joint_rad, const JointCal& cal);
float jointRad(float motor_turns, const JointCal& cal);

// A driver that starts knows its motor angle only within one turn, 37.5 deg at
// the joint. Whole turns to add to its first reading so the joint lands within
// half a motor turn (+/-18.75 deg) of its calibrated zero: right only if the
// joint was that close when the driver started (the power-up rule, D43).
float turnOffset(float motor_turns, const JointCal& cal);

// Move from `from` toward `to` by at most max_step_rad on every joint, along
// the straight line between them. The allowed set (per-joint ranges, D12,
// D19) is convex, so every step between two allowed poses is allowed.
LegJoints stepToward(const LegJoints& from, const LegJoints& to, float max_step_rad);

// Accept a requested pose only if it is allowed for this leg; then write the
// next rate-limited target to `next`. Returns false and leaves `next` alone
// for a rejected request.
bool guardTarget(Leg leg, const LegJoints& current, const LegJoints& requested, float max_step_rad,
                 LegJoints& next);

}  // namespace dog1
