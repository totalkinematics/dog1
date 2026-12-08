#include "safety.h"

namespace dog1 {
namespace {

bool validNode(uint8_t node) { return node >= 1u && node <= kNodeCount; }

}  // namespace

Supervisor::Supervisor(uint32_t command_timeout_ms, uint32_t feedback_timeout_ms)
    : command_timeout_ms_(command_timeout_ms), feedback_timeout_ms_(feedback_timeout_ms) {}

void Supervisor::onCommand(uint32_t now_ms, bool enable, bool resume) {
  const bool was_fresh = commandsFresh(now_ms);
  last_command_ms_ = now_ms;
  command_seen_ = true;
  // After >= COMMAND_TIMEOUT_MS without commands (or before the first command), re-latch
  // enable_ and resume_ high (matching boot) so a single returning enable=true in Idle or
  // resume=true in Holding cannot arm/resume without a fresh false -> true edge within
  // COMMAND_TIMEOUT_MS (NEON-R24-2, CARBON-R23-1).
  if (!was_fresh) {
    arm_request_ = false;
    resume_request_ = false;
    enable_ = true;
    resume_ = true;
    // If >= COMMAND_TIMEOUT_MS elapsed while Active before update() ran, latch the timeout
    // regardless of enable so a same-pass [enable=false, enable=true] burst cannot wipe the
    // watchdog latch before update() processes the transition (NEON-R26-2, NEON-R27-4).
    if (mode_ == Mode::Active) {
      command_timed_out_ = true;
    }
  }
  if (mode_ != Mode::Active) {
    command_timed_out_ = false;
  }
  // Any explicit !enable while armed (Active or Holding) latches disarm_requested_ until update()
  // visits Idle for at least one tick, so a same-pass [enable=false, enable=true] burst never
  // swallows Disarm, skips Idle/D44 armPoseAllowed, or jumps Holding -> Active (CARBON-R27-4).
  if (!enable) {
    arm_request_ = false;
    resume_request_ = false;
    if (mode_ == Mode::Active || mode_ == Mode::Holding) {
      disarm_requested_ = true;
    }
  } else if (mode_ == Mode::Idle && !enable_) {
    arm_request_ = true;  // rising edge arms strictly from Idle (D22, CARBON-R27-4)
  }
  // Rising edge on resume while enabled in Holding leaves Holding directly without dropping to
  // limp Idle (NEON-R5-1). Keep latched across a trailing {enable: true, resume: false} in the
  // same UART/TCP burst until update() consumes it (CARBON-R6-3); !enable above still cancels.
  if (mode_ == Mode::Holding && !disarm_requested_ && enable && resume && !resume_) {
    resume_request_ = true;
  }
  enable_ = enable;
  resume_ = resume;
}

void Supervisor::onHeartbeat(uint8_t node, uint32_t now_ms, uint32_t axis_error, uint8_t axis_state) {
  if (!validNode(node)) return;
  const uint8_t i = static_cast<uint8_t>(node - 1u);
  heartbeat_ms_[i] = now_ms;
  heartbeat_seen_[i] = true;
  if (awaiting_clear_ && static_cast<int32_t>(now_ms - clear_ms_) >= static_cast<int32_t>(kClearDrainMs))
    awaiting_clear_ = false;
  if (!awaiting_clear_) {
    beat_after_clear_[i] = true;
    axis_error_[i] = axis_error;
  }
  axis_state_[i] = axis_state;
  if ((mode_ == Mode::Active || mode_ == Mode::Holding) && axis_state == kAxisClosedLoop) closed_loop_seen_[i] = true;
}

bool Supervisor::closedLoopConfirmed() const {
  if (mode_ != Mode::Active && mode_ != Mode::Holding) return true;
  for (bool b : closed_loop_seen_) {
    if (!b) return false;
  }
  return true;
}

// A driver out of closed loop with no error (its closed-loop request lost, or it dropped to
// idle by itself) is one limp joint the error word does not show. Heartbeats sent within a
// feedback timeout of arming may predate the request taking effect (C28), but not once the driver has reported
// closed loop since arming: a drop after that is at once a fault (Neon re-check 2026-12-02, dog1-code-6 F3).
FaultCode Supervisor::checkClosedLoop(uint8_t& node) const {
  for (uint8_t i = 0; i < kNodeCount; ++i) {
    if (axis_state_[i] != kAxisClosedLoop &&
        (closed_loop_seen_[i] ||
         static_cast<int32_t>(heartbeat_ms_[i] - armed_ms_) >= static_cast<int32_t>(feedback_timeout_ms_))) {
      node = static_cast<uint8_t>(i + 1u);
      return FaultCode::DriverIdle;
    }
  }
  node = 0;
  return FaultCode::None;
}

bool Supervisor::heardSinceClear() const {
  for (bool b : beat_after_clear_) {
    if (!b) return false;
  }
  return true;
}

void Supervisor::onEncoder(uint8_t node, uint32_t now_ms) {
  if (!validNode(node)) return;
  const uint8_t i = static_cast<uint8_t>(node - 1u);
  encoder_ms_[i] = now_ms;
  encoder_seen_[i] = true;
}

bool Supervisor::commandsFresh(uint32_t now_ms) const {
  return command_seen_ && (now_ms - last_command_ms_) < command_timeout_ms_;
}

FaultCode Supervisor::checkDrivers(uint32_t now_ms, uint8_t& node, bool with_errors) const {
  for (uint8_t i = 0; i < kNodeCount; ++i) {
    node = static_cast<uint8_t>(i + 1u);
    if (!heartbeat_seen_[i] || !encoder_seen_[i]) return FaultCode::DriverSilent;
    if ((now_ms - heartbeat_ms_[i]) >= feedback_timeout_ms_) return FaultCode::DriverSilent;
    if ((now_ms - encoder_ms_[i]) >= feedback_timeout_ms_) return FaultCode::DriverSilent;
    if (with_errors && axis_error_[i] != 0u) return FaultCode::DriverError;
  }
  node = 0;
  return FaultCode::None;
}

void Supervisor::requestClearFault(uint32_t now_ms) {
  (void)now_ms;
  // Only latched here: update() does the clear, so Idle lasts at least one tick and
  // an enable edge read in the same pass cannot jump Fault -> Active (Neon review
  // 2026-12-02, C26).
  if (mode_ == Mode::Fault && !turn_lost_) clear_requested_ = true;
}

void Supervisor::setMotionLimits(float tilt_rad, uint32_t tilt_ms, float follow_rad, uint32_t follow_ms,
                                 uint32_t follow_window_ms) {
  tilt_max_rad_ = tilt_rad;
  tilt_hold_ms_ = tilt_ms;
  follow_max_rad_ = follow_rad;
  follow_hold_ms_ = follow_ms;
  follow_window_ms_ = follow_window_ms;
}

uint32_t Supervisor::followOverMs() const {
  uint32_t sum = 0;
  for (uint32_t ms : follow_over_ms_) sum += ms;
  return sum;
}

void Supervisor::onMotion(uint32_t now_ms, float tilt_rad, float follow_err_rad, uint8_t follow_node) {
  // An unknown tilt is not a level one (C31): it refuses arming, and armed it faults after the hold time.
  const bool unknown = tilt_max_rad_ > 0.0f && !(tilt_rad == tilt_rad);
  tilt_unknown_ = unknown;
  const bool tilted = tilt_max_rad_ > 0.0f && !unknown && tilt_rad > tilt_max_rad_;
  tilted_ = tilted;
  const bool not_level = unknown || tilted;
  if (not_level && !not_level_) {
    not_level_since_ms_ = now_ms;
    tipped_ = false;
  }
  not_level_ = not_level;
  if (tilted) tipped_ = true;
  if ((mode_ == Mode::Active || mode_ == Mode::Holding) && follow_err_rad > follow_peak_) {
    follow_peak_ = follow_err_rad;  // NaN never compares greater: it faults below, it is not a peak
    follow_peak_node_ = follow_node;
  }
  const bool following = follow_max_rad_ > 0.0f && !(follow_err_rad <= follow_max_rad_);
  const uint32_t slot_ms = follow_window_ms_ >= kFollowSlots ? follow_window_ms_ / kFollowSlots : 1u;
  const uint32_t dt = motion_seen_ ? now_ms - motion_ms_ : 0u;
  if (!motion_seen_) slot_start_ms_ = now_ms;
  motion_ms_ = now_ms;
  motion_seen_ = true;
  // Slots advance by elapsed time, so the millis() wrap no longer empties the window (Neon review 2026-12-02).
  const uint32_t steps = (now_ms - slot_start_ms_) / slot_ms;
  for (uint32_t n = 0; n < kFollowSlots && n < steps; ++n) {
    follow_slot_ = (follow_slot_ + 1u) % kFollowSlots;
    follow_over_ms_[follow_slot_] = 0;  // a slot that left the window
  }
  slot_start_ms_ += steps * slot_ms;
  if (following) {
    follow_over_ms_[follow_slot_] += dt < slot_ms ? dt : slot_ms;
    follow_node_ = follow_node;
  }
}

void Supervisor::onTurnLost(uint8_t node) {
  if (turn_lost_) return;
  turn_lost_ = true;
  enterFault(FaultCode::TurnLost, node);
}

void Supervisor::setArmPose(bool allowed, uint8_t node) {
  pose_ok_ = allowed;
  pose_node_ = node;
}

void Supervisor::enterFault(FaultCode code, uint8_t node) {
  mode_ = Mode::Fault;
  fault_ = code;
  fault_node_ = node;
  arm_request_ = false;
  resume_request_ = false;
  disarm_requested_ = false;
  command_timed_out_ = false;
  clear_requested_ = false;
  awaiting_clear_ = false;
}

Mode Supervisor::update(uint32_t now_ms) {
  uint8_t node = 0;
  const FaultCode drivers = checkDrivers(now_ms, node);
  const bool fresh = commandsFresh(now_ms);
  uint8_t idle_node = 0;
  const FaultCode idle =
      (mode_ == Mode::Active || mode_ == Mode::Holding) ? checkClosedLoop(idle_node) : FaultCode::None;
  switch (mode_) {
    case Mode::Idle:
      resume_request_ = false;  // resume only leaves Holding; Idle strictly requires enable rising edge
      disarm_requested_ = false;
      command_timed_out_ = false;
      if (!fresh) {
        enable_ = true;
        resume_ = true;
        arm_request_ = false;
        break;
      }
      if (!(enable_ && arm_request_)) break;
      // After a clear, wait for every driver's first heartbeat since it: that word, not the
      // one the clear wiped, says whether its errors really cleared (C26). A driver that
      // stays quiet goes stale and refuses the arm as silent.
      if (drivers == FaultCode::None && !heardSinceClear()) break;
      arm_request_ = false;
      if (drivers != FaultCode::None) {
        enterFault(drivers, node);  // a refused arm says which node and why
      } else if (!pose_ok_) {
        enterFault(FaultCode::Pose, pose_node_);
      } else if (tilt_unknown_) {
        enterFault(FaultCode::ImuStale, 0);  // no tilt fault could protect this arm (C31)
      } else if (tilted_) {
        enterFault(FaultCode::Tilt, 0);      // already tipped: refuse before energising anything
      } else {
        mode_ = Mode::Active;
        armed_ms_ = now_ms;
        for (bool& b : closed_loop_seen_) b = false;  // heartbeats from before the closed-loop request do not count
        for (uint32_t& ms : follow_over_ms_) ms = 0;  // nothing from before arming counts
        follow_peak_ = 0.0f;
        follow_peak_node_ = 0;
      }
      break;
    case Mode::Active:
      arm_request_ = false;
      resume_request_ = false;
      if (drivers != FaultCode::None) {
        enterFault(drivers, node);
      } else if (idle != FaultCode::None) {
        enterFault(idle, idle_node);
      } else if (not_level_ && now_ms - not_level_since_ms_ >= tilt_hold_ms_) {
        enterFault(tipped_ ? FaultCode::Tilt : FaultCode::ImuStale, 0);  // tipped at any reading: Tilt
      } else if (followOverMs() > 0u && followOverMs() >= follow_hold_ms_) {
        enterFault(FaultCode::Following, follow_node_);
      } else if (disarm_requested_ || (!enable_ && fresh)) {
        disarm_requested_ = false;
        command_timed_out_ = false;
        arm_request_ = false;
        resume_request_ = false;
        if (!fresh) {
          enable_ = true;
          resume_ = true;
        }
        mode_ = Mode::Idle;
      } else if (!fresh || command_timed_out_) {
        disarm_requested_ = false;
        command_timed_out_ = false;
        enable_ = true;
        resume_ = true;
        arm_request_ = false;
        resume_request_ = false;
        mode_ = Mode::Holding;
      }
      break;
    case Mode::Holding:
      arm_request_ = false;
      command_timed_out_ = false;
      if (drivers != FaultCode::None) {
        enterFault(drivers, node);
      } else if (idle != FaultCode::None) {
        enterFault(idle, idle_node);
      } else if (not_level_ && now_ms - not_level_since_ms_ >= tilt_hold_ms_) {
        enterFault(tipped_ ? FaultCode::Tilt : FaultCode::ImuStale, 0);  // tipped at any reading: Tilt
      } else if (followOverMs() > 0u && followOverMs() >= follow_hold_ms_) {
        enterFault(FaultCode::Following, follow_node_);
      } else if (disarm_requested_ || (!enable_ && fresh)) {
        disarm_requested_ = false;
        arm_request_ = false;
        resume_request_ = false;
        if (!fresh) {
          enable_ = true;
          resume_ = true;
        }
        mode_ = Mode::Idle;
      } else if (!fresh) {
        enable_ = true;
        resume_ = true;
        arm_request_ = false;
        resume_request_ = false;
      } else if (resume_request_) {
        arm_request_ = false;
        resume_request_ = false;
        mode_ = Mode::Active;
      }
      break;
    case Mode::Fault:
      resume_request_ = false;
      disarm_requested_ = false;
      command_timed_out_ = false;
      if (!fresh) {
        enable_ = true;
        resume_ = true;
        arm_request_ = false;
      }
      if (clear_requested_) {
        clear_requested_ = false;  // one tick's request; the app repeats it
        // Answering is enough: the e-stop Fault sends latches an error in every driver
        // until the firmware clears it on the way out (D38). Arming checks errors again,
        // on heartbeats sent after this clear.
        if (!turn_lost_ && checkDrivers(now_ms, node, false) == FaultCode::None) {
          mode_ = Mode::Idle;
          fault_ = FaultCode::None;
          fault_node_ = 0;
          arm_request_ = false;
          resume_request_ = false;
          clear_ms_ = now_ms;
          awaiting_clear_ = true;
          for (uint8_t i = 0; i < kNodeCount; ++i) {
            axis_error_[i] = 0u;
            beat_after_clear_[i] = false;
          }
        }
      }
      break;
  }
  return mode_;
}

}  // namespace dog1
