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

// One driver and its joint. A 0.5.1 driver counts motor turns from its own
// encoder angle at its power-up, so its count and the Teensy's motor turns
// differ by whole turns; the Teensy takes them once, when it first hears the
// driver after the Teensy starts (the power-up rule, D43). Every reading and
// every command goes through this one pair of conversions, joint() and
// command(). A driver heard again after DRIVER_FEEDBACK_TIMEOUT_MS of silence
// keeps its turn only if its next heartbeat carries its own watchdog error and
// comes within DRIVER_RESTART_GAP_MS of the heartbeat before it; otherwise it
// may have restarted and the turn is lost (D51).
class DriverJoint {
 public:
  explicit DriverJoint(JointCal cal = defaultCal()) : cal_(cal) {}
  // An encoder estimate and a heartbeat from the driver. Each returns false once
  // the driver's turn is lost (D51).
  bool onReading(float driver_turns, float driver_turns_s, uint32_t now_ms);
  bool onHeartbeat(uint32_t axis_error, uint32_t now_ms);
  float joint() const;                   // the joint angle of the last reading (rad), or NaN if not yet heard
  float rate() const;                    // the joint speed of the last reading (rad/s)
  float command(float joint_rad) const;  // Set_Input_Pos turns that put the joint there
  bool seen() const { return seen_; }
  // True when a kept encoder reading arrived within DRIVER_FEEDBACK_TIMEOUT_MS, not awaiting
  // post-silence heartbeat judgement, and the turn is not lost (OPUS-R8-2, D51).
  bool fresh(uint32_t now_ms) const;
  bool turnLost() const { return lost_; }
  // The last onReading() kept its count: false for a non-finite one or one held back after a silence, which
  // must not count as a fresh encoder either (Neon re-check 2026-12-02, dog1-code-1 F3).
  bool kept() const { return kept_; }
  // Clear_Errors may go to this driver: heard within half the silence timeout,
  // a heartbeat within the timeout, its turn not lost, and not waiting for the
  // heartbeat that judges a silence. A clear in between would wipe the watchdog
  // error that heartbeat is judged by (D51); a clear on a lost turn would wipe
  // the error that shows what happened (M24).
  bool mayClear(uint32_t now_ms) const;
  // The Idle repeat may clear it: mayClear, and its last heartbeat holds no error but
  // its own watchdog and the e-stop's bit (a real fault is left for the operator).
  bool idleClearable(uint32_t now_ms) const;

 private:
  JointCal cal_;
  float offset_ = 0.0f;  // whole turns added to the driver's count
  void heard(uint32_t now_ms);

  float last_ = 0.0f;      // the driver's last count
  float last_s_ = 0.0f;    // and its speed (turn/s)
  uint32_t heard_ms_ = 0;  // the driver's last frame of either kind
  uint32_t reading_ms_ = 0;  // timestamp of the last kept encoder reading
  bool seen_ = false;
  bool kept_ = false;
  bool doubt_ = false;     // heard again after a silence, its next heartbeat not yet judged
  uint32_t beat_ms_ = 0;   // the driver's last heartbeat
  bool beat_seen_ = false;
  bool lost_ = false;
  uint32_t error_ = 0;     // the axis error of its last heartbeat
};

// The following error a joint counts toward the D45 fault: |target - measured| for a joint slower than
// FOLLOW_STALL_RAD_S, or for a faster one moving away from its target (a runaway, a reversed motor, a
// falling limp leg); 0 for a fast joint moving toward its target (a healthy lag); NaN if any input is
// not finite, which the supervisor counts as past the limit (Neon review 2026-12-02, M24). The encoder is on
// the motor, so a rope that slips or breaks is not seen here: the motor still follows its target.
float countedFollowError(float target_rad, float measured_rad, float rate_rad_s);

// Move from `from` toward `to` by at most max_step_rad on every joint, along
// the straight line between them. The allowed set (per-joint ranges, D12,
// D19) is convex, so every step between two allowed poses is allowed. A
// non-positive or non-finite max_step_rad holds `from` unchanged.
LegJoints stepToward(const LegJoints& from, const LegJoints& to, float max_step_rad);

// A pose to arm from: inside the allowed set dilated about the zero pose by
// 1/ARM_POSE_SCALE, so a leg resting just past a limit may arm and one folded
// far outside may not (D44).
bool armPoseAllowed(Leg leg, const LegJoints& q);

// One control tick for all four legs: each target steps toward its request at
// ARM_SPEED_MAX_RAD_S while `settling` (D44) or JOINT_SPEED_MAX_RAD_S otherwise
// (a non-positive or non-finite dt_s holds every target unchanged via stepToward()).
// A request that is missing or fails the guard leaves its target alone and counts
// in rejected. True when every leg's target is on an accepted request.
bool stepTargets(LegJoints target[kLegCount], const LegJoints request[kLegCount], const bool have[kLegCount],
                 float dt_s, bool settling, uint32_t& rejected);

// Accept a requested pose only if it is allowed for this leg; then write the
// next rate-limited target to `next`. Returns false and leaves `next` alone
// for a rejected request.
bool guardTarget(Leg leg, const LegJoints& current, const LegJoints& requested, float max_step_rad,
                 LegJoints& next);

// Encode one driver's live angle for link telemetry (OPUS-R8-2, OPUS-R9-1): returns link::toMrad(j.joint())
// when j.fresh(now_ms) is true, or link::kNoReadingMrad (-32768) when unheard, silent, in doubt, or lost.
int16_t telemetryMrad(const DriverJoint& j, uint32_t now_ms);

// Populate all 12 joint telemetry entries in CAN node order using telemetryMrad().
void fillJointTelemetry(const DriverJoint (&joints)[kNodeCount], uint32_t now_ms,
                        int16_t (&joint_mrad)[kNodeCount]);

}  // namespace dog1
