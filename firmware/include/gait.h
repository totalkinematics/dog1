// Trot gait (decisions D19, D23). Pure code, no Arduino.
//
// Diagonal pairs FL+BR and FR+BL alternate. Each foot's neutral point sits
// GAIT_FOOT_NEUTRAL_OFFSET_X away from the body centre, beside its ab/ad axis,
// at the nominal standing height. In stance a foot moves linearly from +s to
// -s; in swing it returns on a cycloid lifted GAIT_STEP_HEIGHT. s is half the
// stance travel for the filtered body velocity plus the yaw tangent term,
// clamped to GAIT_STEP_HALF_MAX.
#pragma once

#include "kinematics.h"

namespace dog1 {

struct GaitCommand {
  float vx_mm_s;
  float vy_mm_s;
  float wz_rad_s;
  bool trot;  // false: finish the step, then stand
};

Vec3 neutralFoot(Leg leg);

class Gait {
 public:
  void reset();
  // Advance by dt seconds and write foot targets (body frame, mm). shift_x and
  // shift_y move the body over the feet (centre of mass shift, D24).
  void step(float dt_s, const GaitCommand& cmd, float shift_x, float shift_y, Vec3 feet[kLegCount]);
  bool moving() const { return moving_; }
  float phase() const { return phase_; }
  bool inSwing(Leg leg) const;

 private:
  float phase_ = 0.0f;
  bool moving_ = false;
  float vx_ = 0.0f;
  float vy_ = 0.0f;
  float wz_ = 0.0f;
};

}  // namespace dog1
