#include "safety.h"

namespace dog1 {
namespace {

bool validNode(uint8_t node) { return node >= 1u && node <= kNodeCount; }

}  // namespace

Supervisor::Supervisor(uint32_t command_timeout_ms, uint32_t feedback_timeout_ms)
    : command_timeout_ms_(command_timeout_ms), feedback_timeout_ms_(feedback_timeout_ms) {}

void Supervisor::onCommand(uint32_t now_ms, bool enable) {
  last_command_ms_ = now_ms;
  command_seen_ = true;
  if (enable && !enable_) arm_request_ = true;  // rising edge arms
  if (!enable) arm_request_ = false;
  enable_ = enable;
}

void Supervisor::onHeartbeat(uint8_t node, uint32_t now_ms, uint32_t axis_error) {
  if (!validNode(node)) return;
  const uint8_t i = static_cast<uint8_t>(node - 1u);
  heartbeat_ms_[i] = now_ms;
  heartbeat_seen_[i] = true;
  axis_error_[i] = axis_error;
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
  if (mode_ != Mode::Fault) return;
  uint8_t node = 0;
  // Answering is enough: the e-stop Fault sends latches an error in every driver
  // until the firmware clears it on the way out (D38). Arming checks errors again.
  if (checkDrivers(now_ms, node, false) != FaultCode::None) return;
  mode_ = Mode::Idle;
  fault_ = FaultCode::None;
  fault_node_ = 0;
  arm_request_ = false;
  for (uint32_t& e : axis_error_) e = 0u;  // the next heartbeat re-reports any error that stays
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
}

Mode Supervisor::update(uint32_t now_ms) {
  uint8_t node = 0;
  const FaultCode drivers = checkDrivers(now_ms, node);
  const bool fresh = commandsFresh(now_ms);
  switch (mode_) {
    case Mode::Idle:
      if (fresh && enable_ && arm_request_) {
        arm_request_ = false;
        if (drivers != FaultCode::None) {
          enterFault(drivers, node);  // a refused arm says which node and why
        } else if (!pose_ok_) {
          enterFault(FaultCode::Pose, pose_node_);
        } else {
          mode_ = Mode::Active;
        }
      }
      break;
    case Mode::Active:
      if (drivers != FaultCode::None) {
        enterFault(drivers, node);
      } else if (!fresh) {
        mode_ = Mode::Holding;
      } else if (!enable_) {
        mode_ = Mode::Idle;
      }
      break;
    case Mode::Holding:
      if (drivers != FaultCode::None) {
        enterFault(drivers, node);
      } else if (fresh && !enable_) {
        mode_ = Mode::Idle;
      } else if (fresh && enable_ && arm_request_) {
        arm_request_ = false;
        mode_ = Mode::Active;
      }
      break;
    case Mode::Fault:
      break;
  }
  return mode_;
}

}  // namespace dog1
