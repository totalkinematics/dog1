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
#include "safety.h"
#include "sensing.h"
#include "tx_pace.h"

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

void* dog1_dj_new(float direction, float zero_turns) {
  return new (std::nothrow) dog1::DriverJoint({direction, zero_turns});
}
void dog1_dj_free(void* d) { delete static_cast<dog1::DriverJoint*>(d); }
int dog1_dj_reading(void* d, float driver_turns, float driver_turns_s, unsigned int now_ms) {
  return static_cast<dog1::DriverJoint*>(d)->onReading(driver_turns, driver_turns_s, now_ms) ? 1 : 0;
}
int dog1_dj_heartbeat(void* d, unsigned int axis_error, unsigned int now_ms) {
  return static_cast<dog1::DriverJoint*>(d)->onHeartbeat(axis_error, now_ms) ? 1 : 0;
}
float dog1_dj_joint(void* d) { return static_cast<dog1::DriverJoint*>(d)->joint(); }
float dog1_dj_rate(void* d) { return static_cast<dog1::DriverJoint*>(d)->rate(); }
float dog1_dj_command(void* d, float joint_rad) { return static_cast<dog1::DriverJoint*>(d)->command(joint_rad); }
int dog1_dj_may_clear(void* d, unsigned int now_ms) {
  return static_cast<dog1::DriverJoint*>(d)->mayClear(now_ms) ? 1 : 0;
}
int dog1_dj_idle_clearable(void* d, unsigned int now_ms) {
  return static_cast<dog1::DriverJoint*>(d)->idleClearable(now_ms) ? 1 : 0;
}
int dog1_dj_lost(void* d) { return static_cast<dog1::DriverJoint*>(d)->turnLost() ? 1 : 0; }
int dog1_dj_kept(void* d) { return static_cast<dog1::DriverJoint*>(d)->kept() ? 1 : 0; }
int dog1_dj_seen(void* d) { return static_cast<dog1::DriverJoint*>(d)->seen() ? 1 : 0; }
int dog1_dj_fresh(void* d, unsigned int now_ms) {
  return static_cast<dog1::DriverJoint*>(d)->fresh(now_ms) ? 1 : 0;
}

float dog1_follow_error(float target, float measured, float rate) {
  return dog1::countedFollowError(target, measured, rate);
}

int dog1_arm_pose_allowed(int leg, const float* q) {
  return validLeg(leg) && dog1::armPoseAllowed(legOf(leg), joints(q)) ? 1 : 0;
}

// targets and requests: 12 floats, leg-major; have: 4 ints.
int dog1_step_targets(float* targets, const float* requests, const int* have, float dt_s, int settling,
                      unsigned int* rejected) {
  dog1::LegJoints t[dog1::kLegCount];
  dog1::LegJoints r[dog1::kLegCount];
  bool h[dog1::kLegCount];
  for (int l = 0; l < static_cast<int>(dog1::kLegCount); ++l) {
    t[l] = joints(targets + 3 * l);
    r[l] = joints(requests + 3 * l);
    h[l] = have[l] != 0;
  }
  uint32_t n = *rejected;
  const bool reached = dog1::stepTargets(t, r, h, dt_s, settling != 0, n);
  *rejected = n;
  for (int l = 0; l < static_cast<int>(dog1::kLegCount); ++l) put(t[l], targets + 3 * l);
  return reached ? 1 : 0;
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
float dog1_obstacle_gate_vx(void* o, float vx_mm_s, unsigned int now_ms) {
  return static_cast<dog1::ObstacleStop*>(o)->gateForwardSpeed(vx_mm_s, now_ms);
}
unsigned int dog1_telemetry_range_mm(void* o, float range_mm, unsigned int now_ms) {
  return dog1::telemetryRangeMm(*static_cast<dog1::ObstacleStop*>(o), range_mm, now_ms);
}
void* dog1_bat_new() { return new (std::nothrow) dog1::BatteryMonitor(); }
void dog1_bat_free(void* b) { delete static_cast<dog1::BatteryMonitor*>(b); }
void dog1_bat_reading(void* b, float vbus_v, unsigned int now_ms) {
  static_cast<dog1::BatteryMonitor*>(b)->onReading(vbus_v, now_ms);
}
int dog1_bat_known(void* b) { return static_cast<dog1::BatteryMonitor*>(b)->known() ? 1 : 0; }
int dog1_bat_low(void* b, unsigned int now_ms) {
  return static_cast<dog1::BatteryMonitor*>(b)->low(now_ms) ? 1 : 0;
}
void dog1_bat_apply_telemetry(void* b, unsigned int now_ms, unsigned char* status, unsigned char* ext_flags) {
  uint8_t st = *status;
  uint8_t ex = *ext_flags;
  static_cast<dog1::BatteryMonitor*>(b)->applyTelemetry(now_ms, st, ex);
  *status = st;
  *ext_flags = ex;
}

float dog1_body_tilt_rad(int imu_fresh, float roll, float pitch_up) {
  return dog1::bodyTiltRad(imu_fresh != 0, roll, pitch_up);
}

float dog1_joint_torque_from_iq(float iq_a) { return dog1::jointTorqueFromIq(iq_a); }
void* dog1_contact_new() { return new (std::nothrow) dog1::FootContact(); }
void dog1_contact_free(void* c) { delete static_cast<dog1::FootContact*>(c); }
int dog1_contact_update(void* c, float fsr_counts, float torque_nm) {
  return static_cast<dog1::FootContact*>(c)->update(fsr_counts, torque_nm) ? 1 : 0;
}

void* dog1_sup_new(unsigned int command_timeout_ms, unsigned int feedback_timeout_ms) {
  return new (std::nothrow) dog1::Supervisor(command_timeout_ms, feedback_timeout_ms);
}
void dog1_sup_free(void* s) { delete static_cast<dog1::Supervisor*>(s); }
void dog1_sup_command(void* s, unsigned int now_ms, int enable, int resume) {
  static_cast<dog1::Supervisor*>(s)->onCommand(now_ms, enable != 0, resume != 0);
}
void dog1_sup_heartbeat(void* s, int node, unsigned int now_ms, unsigned int axis_error, int axis_state) {
  if (node < 0 || node > 255 || axis_state < 0 || axis_state > 255) return;
  static_cast<dog1::Supervisor*>(s)->onHeartbeat(static_cast<uint8_t>(node), now_ms, axis_error,
                                                 static_cast<uint8_t>(axis_state));
}
void dog1_sup_encoder(void* s, int node, unsigned int now_ms) {
  if (node < 0 || node > 255) return;
  static_cast<dog1::Supervisor*>(s)->onEncoder(static_cast<uint8_t>(node), now_ms);
}
void dog1_sup_arm_pose(void* s, int allowed, int node) {
  if (node < 0 || node > 255) return;
  static_cast<dog1::Supervisor*>(s)->setArmPose(allowed != 0, static_cast<uint8_t>(node));
}
void dog1_sup_limits(void* s, float tilt_rad, unsigned int tilt_ms, float follow_rad, unsigned int follow_ms,
                     unsigned int follow_window_ms) {
  static_cast<dog1::Supervisor*>(s)->setMotionLimits(tilt_rad, tilt_ms, follow_rad, follow_ms, follow_window_ms);
}
void dog1_sup_motion(void* s, unsigned int now_ms, float tilt_rad, float follow_rad, int node) {
  if (node < 0 || node > 255) return;
  static_cast<dog1::Supervisor*>(s)->onMotion(now_ms, tilt_rad, follow_rad, static_cast<uint8_t>(node));
}
void dog1_sup_turn_lost(void* s, int node) {
  if (node < 0 || node > 255) return;
  static_cast<dog1::Supervisor*>(s)->onTurnLost(static_cast<uint8_t>(node));
}
void dog1_sup_clear_fault(void* s, unsigned int now_ms) {
  static_cast<dog1::Supervisor*>(s)->requestClearFault(now_ms);
}
int dog1_sup_update(void* s, unsigned int now_ms) {
  return static_cast<int>(static_cast<dog1::Supervisor*>(s)->update(now_ms));
}
int dog1_sup_fault(void* s) { return static_cast<int>(static_cast<dog1::Supervisor*>(s)->fault()); }
int dog1_sup_fault_node(void* s) { return static_cast<dog1::Supervisor*>(s)->faultNode(); }
float dog1_sup_follow_peak(void* s) { return static_cast<dog1::Supervisor*>(s)->followPeak(); }
int dog1_sup_follow_peak_node(void* s) { return static_cast<dog1::Supervisor*>(s)->followPeakNode(); }
int dog1_sup_closed_loop_confirmed(void* s) {
  return static_cast<dog1::Supervisor*>(s)->closedLoopConfirmed() ? 1 : 0;
}
int dog1_sup_arm_pending(void* s) { return static_cast<dog1::Supervisor*>(s)->armPending() ? 1 : 0; }

void* dog1_tx_new(unsigned int capacity, unsigned int reserve, float drain_per_ms, unsigned int target_us,
                  unsigned int encoder_us, unsigned int iq_us, unsigned int vbus_us, int nodes) {
  return new (std::nothrow)
      dog1::TxPacer(static_cast<uint16_t>(capacity), static_cast<uint16_t>(reserve), drain_per_ms, target_us,
                    encoder_us, iq_us, vbus_us, static_cast<uint8_t>(nodes));
}
void dog1_tx_free(void* t) { delete static_cast<dog1::TxPacer*>(t); }
void dog1_tx_wrote(void* t, unsigned int now_us, int frames) {
  static_cast<dog1::TxPacer*>(t)->wrote(now_us, static_cast<uint16_t>(frames));
}
int dog1_tx_next(void* t, unsigned int now_us, int targets, unsigned short* out, int max) {
  return static_cast<dog1::TxPacer*>(t)->next(now_us, targets != 0, out, static_cast<uint16_t>(max));
}
void dog1_tx_targets_sent(void* t, unsigned int now_us) { static_cast<dog1::TxPacer*>(t)->targetsSent(now_us); }
void dog1_tx_aborted(void* t, unsigned int now_us) { static_cast<dog1::TxPacer*>(t)->aborted(now_us); }
float dog1_tx_queued(void* t, unsigned int now_us) { return static_cast<dog1::TxPacer*>(t)->queued(now_us); }
int dog1_tx_room(void* t, unsigned int now_us) { return static_cast<dog1::TxPacer*>(t)->room(now_us); }

}  // extern "C"
