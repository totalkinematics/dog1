// Safety supervisor: command watchdog and driver health (decisions D22).
// Pure code with no Arduino dependency; times are millisecond counters that
// may wrap.
//
// Modes:
//   Idle     drivers idle (no torque).
//   Active   closed loop, following commands.
//   Holding  closed loop, holding the last targets: commands stopped arriving
//            for COMMAND_TIMEOUT_MS. Leaving it without dropping to Idle needs a
//            rising resume edge while enabled (NEON-R5-1); enable off goes Idle.
//   Fault    a driver stopped reporting or reported an error, or an arm request
//            found one so, or the body tipped or a joint stayed far from its
//            target (D45): e-stop all, latched until a clear request with every
//            driver answering, done in update() so Idle lasts a tick. Arming
//            then waits for every driver's first heartbeat after the clear and
//            needs it error-free (D38; Neon review 2026-12-02, C26).
#pragma once

#include <stdint.h>

#include "joints.h"

namespace dog1 {

enum class Mode : uint8_t { Idle = 0, Active = 1, Holding = 2, Fault = 3 };
enum class FaultCode : uint8_t { None = 0, DriverSilent = 1, DriverError = 2, Pose = 3, Tilt = 4, Following = 5,
                               TurnLost = 6, DriverIdle = 7, ImuStale = 8 };

// AXIS_STATE_CLOSED_LOOP_CONTROL in the 0.5.1 heartbeat (can_simple.cpp:399).
constexpr uint8_t kAxisClosedLoop = 8;

class Supervisor {
 public:
  Supervisor(uint32_t command_timeout_ms, uint32_t feedback_timeout_ms);
  // The motion limits default to off; the firmware sets them from dog1_params.h.
  // follow_ms is the time past follow_rad summed over the last follow_window_ms.
  void setMotionLimits(float tilt_rad, uint32_t tilt_ms, float follow_rad, uint32_t follow_ms,
                       uint32_t follow_window_ms);

  // Every valid command from the link. enable is the operator's enable bit;
  // resume is a rising edge while enabled to leave Holding directly without dropping to Idle.
  void onCommand(uint32_t now_ms, bool enable, bool resume = false);
  // axis_state is the heartbeat's: in Active or Holding, one sent DRIVER_FEEDBACK_TIMEOUT_MS
  // or more after arming that is not closed loop faults DriverIdle (Neon review 2026-12-02, C28).
  void onHeartbeat(uint8_t node, uint32_t now_ms, uint32_t axis_error, uint8_t axis_state);
  void onEncoder(uint8_t node, uint32_t now_ms);
  void requestClearFault(uint32_t now_ms);
  // A driver's turn is unknown (D51): fault, and refuse to clear until the Teensy restarts.
  void onTurnLost(uint8_t node);
  // Whether the legs, as measured, may arm (armPoseAllowed); node is the first
  // node of a leg that may not. An arm request otherwise enters Fault (D44).
  void setArmPose(bool allowed, uint8_t node);
  // Every control tick: the body's tilt (NaN when the IMU is stale or missing: unknown,
  // not level; an arm request then faults ImuStale, and armed, an unknown tilt for the
  // tilt hold time does too; an arm request with the body tipped faults Tilt; Neon
  // review 2026-12-02, C31) and the
  // largest |target - measured| over the joints that are not moving, with its
  // node (0 unless the drivers are in closed loop). Tilt past its limit for its
  // hold time, or the error past its limit for follow_ms in all within the
  // window, in Active or Holding, enters Fault (D45). The window catches a jam
  // in a trot: the target swings back past a stuck joint every period.
  void onMotion(uint32_t now_ms, float tilt_rad, float follow_err_rad, uint8_t follow_node);

  Mode update(uint32_t now_ms);

  Mode mode() const { return mode_; }
  FaultCode fault() const { return fault_; }
  uint8_t faultNode() const { return fault_node_; }
  // The largest counted following error since the last arming, and its node: what
  // commissioning reads to judge FOLLOW_ERROR_MAX_RAD's margin (Neon review 2026-12-02, C31).
  float followPeak() const { return follow_peak_; }
  // Armed, every driver has sent a heartbeat in closed loop since the arming; until then nothing moves
  // (Neon re-check 2026-12-02, dog1-code-1 F2). True outside Active and Holding.
  bool closedLoopConfirmed() const;
  uint8_t followPeakNode() const { return follow_peak_node_; }
  bool commandsFresh(uint32_t now_ms) const;
  // True while an Idle arm request is deferred waiting for post-clear heartbeats (D23 causal ack barrier).
  bool armPending() const { return mode_ == Mode::Idle && enable_ && arm_request_; }
  // with_errors false checks only that every driver answers.
  FaultCode checkDrivers(uint32_t now_ms, uint8_t& node, bool with_errors = true) const;

 private:
  void enterFault(FaultCode code, uint8_t node);
  uint32_t followOverMs() const;
  bool heardSinceClear() const;
  FaultCode checkClosedLoop(uint8_t& node) const;

  uint32_t command_timeout_ms_;
  uint32_t feedback_timeout_ms_;
  Mode mode_ = Mode::Idle;
  FaultCode fault_ = FaultCode::None;
  uint8_t fault_node_ = 0;
  bool turn_lost_ = false;
  bool clear_requested_ = false;  // latched by requestClearFault, done in update()
  uint32_t last_command_ms_ = 0;
  bool command_seen_ = false;
  // Starts as if enable were already on (and re-latches high on >= COMMAND_TIMEOUT_MS command
  // silence): a reset Teensy or returning link arms only on an off-to-on edge seen within
  // COMMAND_TIMEOUT_MS, never on a lone returning enabled command (dog1-code-4 F3, NEON-R24-2, CARBON-R23-1).
  bool enable_ = true;
  bool arm_request_ = false;
  bool resume_ = true;  // starts high and re-latches on command timeout so a lone resume bit never leaves Holding
  bool resume_request_ = false;
  bool disarm_requested_ = false;  // latched on !enable while Active/Holding until update() visits Idle (CARBON-R27-4)
  bool command_timed_out_ = false;  // latched when >= COMMAND_TIMEOUT_MS elapses in Active before update() (NEON-R26-2, NEON-R27-4)
  bool pose_ok_ = true;
  float tilt_max_rad_ = 0.0f;
  uint32_t tilt_hold_ms_ = 0;
  float follow_max_rad_ = 0.0f;
  uint32_t follow_hold_ms_ = 0;
  bool tilted_ = false;
  bool tilt_unknown_ = false;  // the last onMotion had no tilt (the IMU stale or missing)
  // Tipped or unknown, one hold timer for both, reset only by a level reading: two timers reset each other when
  // a tipped robot's IMU came and went, and neither ever ran out (Neon re-check 2026-12-02, dog1-code-2 F2).
  bool not_level_ = false;
  bool tipped_ = false;  // a reading past the limit since the last level one
  uint32_t not_level_since_ms_ = 0;
  static constexpr uint8_t kFollowSlots = 10;
  uint32_t follow_window_ms_ = 0;
  uint32_t follow_over_ms_[kFollowSlots] = {};  // time past the limit in each tenth of the window
  uint32_t follow_slot_ = 0;                    // index of the newest slot
  uint32_t slot_start_ms_ = 0;                  // when the newest slot began
  uint32_t motion_ms_ = 0;
  bool motion_seen_ = false;
  uint8_t follow_node_ = 0;
  float follow_peak_ = 0.0f;
  uint8_t follow_peak_node_ = 0;
  uint8_t pose_node_ = 0;
  uint32_t heartbeat_ms_[kNodeCount] = {};
  uint32_t encoder_ms_[kNodeCount] = {};
  uint32_t axis_error_[kNodeCount] = {};
  uint8_t axis_state_[kNodeCount] = {};
  bool closed_loop_seen_[kNodeCount] = {};  // a closed-loop heartbeat since the last arming
  uint32_t armed_ms_ = 0;  // the last Idle -> Active
  // Grace window after Fault -> Idle so Clear_Errors drains from the CAN outbox before heartbeats count as post-clear
  // (Audit 2026-12-07, DOG1-FIRMWARE-PI-SIM-APP-13).
  static constexpr uint32_t kClearDrainMs = 15u;
  uint32_t clear_ms_ = 0;
  bool awaiting_clear_ = false;
  bool heartbeat_seen_[kNodeCount] = {};
  bool beat_after_clear_[kNodeCount] = {};  // a heartbeat since the last clear
  bool encoder_seen_[kNodeCount] = {};
};

}  // namespace dog1
