// C ABI over the firmware's pure code (kinematics, joint guard, gait, sensing)
// for the simulator and the tests (decisions D26). Built for the host by
// sim/firmware_lib.py; never compiled into the Teensy image (not under src/).
//
// Units as in the firmware: millimetres, radians, seconds, milliseconds.
// Leg index 0..3 = FL, FR, BL, BR. Functions returning int give 1 for success.
#include <new>

#include "gait.h"
#include "joints.h"
#include "kinematics.h"
#include "sensing.h"

namespace {

bool validLeg(int leg) { return leg >= 0 && leg < static_cast<int>(dog1::kLegCount); }
dog1::Leg legOf(int leg) { return static_cast<dog1::Leg>(leg); }
dog1::LegJoints joints(const float* q) { return {q[0], q[1], q[2]}; }
void put(const dog1::LegJoints& j, float* q) {
  q[0] = j.abad;
  q[1] = j.a;
  q[2] = j.b;
}
void put(const dog1::Vec3& v, float* p) {
  p[0] = v.x;
  p[1] = v.y;
  p[2] = v.z;
}

}  // namespace

extern "C" {

int dog1_fk(int leg, const float* q, float* foot) {
  dog1::Vec3 f{};
  if (!validLeg(leg) || !dog1::forwardKinematics(legOf(leg), joints(q), f)) return 0;
  put(f, foot);
  return 1;
}

int dog1_ik(int leg, const float* foot, float* q) {
  dog1::LegJoints j{};
  if (!validLeg(leg) || !dog1::inverseKinematics(legOf(leg), {foot[0], foot[1], foot[2]}, j)) return 0;
  put(j, q);
  return 1;
}

int dog1_allowed(int leg, const float* q) {
  return validLeg(leg) && dog1::jointPoseAllowed(legOf(leg), joints(q)) ? 1 : 0;
}

int dog1_neutral(int leg, float* foot) {
  if (!validLeg(leg)) return 0;
  put(dog1::neutralFoot(legOf(leg)), foot);
  return 1;
}

int dog1_guard(int leg, const float* cur, const float* req, float max_step, float* next) {
  dog1::LegJoints n{};
  if (!validLeg(leg) || !dog1::guardTarget(legOf(leg), joints(cur), joints(req), max_step, n)) return 0;
  put(n, next);
  return 1;
}

void* dog1_gait_new() { return new (std::nothrow) dog1::Gait(); }
void dog1_gait_free(void* g) { delete static_cast<dog1::Gait*>(g); }
void dog1_gait_reset(void* g) { static_cast<dog1::Gait*>(g)->reset(); }

void dog1_gait_step(void* g, float dt, float vx, float vy, float wz, int trot, float shift_x, float shift_y,
                    float* feet) {
  dog1::Vec3 f[dog1::kLegCount];
  static_cast<dog1::Gait*>(g)->step(dt, {vx, vy, wz, trot != 0}, shift_x, shift_y, f);
  for (int l = 0; l < static_cast<int>(dog1::kLegCount); ++l) put(f[l], feet + 3 * l);
}

int dog1_gait_moving(void* g) { return static_cast<dog1::Gait*>(g)->moving() ? 1 : 0; }
float dog1_gait_phase(void* g) { return static_cast<dog1::Gait*>(g)->phase(); }
int dog1_gait_in_swing(void* g, int leg) {
  return validLeg(leg) && static_cast<dog1::Gait*>(g)->inSwing(legOf(leg)) ? 1 : 0;
}

void* dog1_balance_new() { return new (std::nothrow) dog1::Balance(); }
void dog1_balance_free(void* b) { delete static_cast<dog1::Balance*>(b); }
void dog1_balance_update(void* b, float dt, int imu_ok, float roll, float pitch_up, float* shift) {
  const dog1::Shift s = static_cast<dog1::Balance*>(b)->update(dt, imu_ok != 0, roll, pitch_up);
  shift[0] = s.x;
  shift[1] = s.y;
}

float dog1_obstacle_threshold(float pitch_up) { return dog1::obstacleRangeThreshold(pitch_up); }
void* dog1_obstacle_new() { return new (std::nothrow) dog1::ObstacleStop(); }
void dog1_obstacle_free(void* o) { delete static_cast<dog1::ObstacleStop*>(o); }
void dog1_obstacle_reading(void* o, unsigned int now_ms, int valid, float range_mm, float pitch_up) {
  static_cast<dog1::ObstacleStop*>(o)->onReading(now_ms, valid != 0, range_mm, pitch_up);
}
int dog1_obstacle_blocked(void* o, unsigned int now_ms) {
  return static_cast<dog1::ObstacleStop*>(o)->blocked(now_ms) ? 1 : 0;
}

}  // extern "C"
