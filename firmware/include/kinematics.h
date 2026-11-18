// dog1 leg kinematics: coaxial 5-bar with an offset foot, rotated by ab/ad.
//
// Body frame (cad/parameters.py): origin on the torso reference plane at the
// body centre, +x forward, +y left, +z up, millimetres. Joint angles are in
// radians at the joint (after the capstan), relative to the zero pose:
//   abad > 0 swings the foot outward (abduction) on both sides;
//   a, b > 0 turn the front and rear cranks forward.
// The foot point is the squash ball centre (decisions D7, D11, D21).
#pragma once

#include <stdint.h>

namespace dog1 {

enum class Leg : uint8_t { FL = 0, FR = 1, BL = 2, BR = 3 };
constexpr uint8_t kLegCount = 4;

struct Vec3 {
  float x;
  float y;
  float z;
};

struct LegJoints {
  float abad;
  float a;
  float b;
};

bool legIsFront(Leg leg);
int legSide(Leg leg);  // +1 left, -1 right

// Point where the ab/ad axis meets the pitch axis, body frame.
Vec3 abadOrigin(Leg leg);

// Per-joint ranges plus the coupled 5-bar limits (D12) and the toward-centre
// limit for this leg's end (D19). Rejects NaN.
bool jointPoseAllowed(Leg leg, const LegJoints& q);

// Foot (ball centre) in the body frame. False if the linkage cannot close.
bool forwardKinematics(Leg leg, const LegJoints& q, Vec3& foot);

// Joint angles for a foot position in the body frame. False if unreachable.
// Does not check the joint limits; call jointPoseAllowed on the result.
bool inverseKinematics(Leg leg, const Vec3& foot, LegJoints& q);

}  // namespace dog1
