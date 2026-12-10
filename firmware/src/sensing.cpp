#include "sensing.h"

#include <cmath>
#include <math.h>

#include "dog1_params.h"

namespace dog1 {
namespace {

constexpr float kDeg = 0.017453292519943295f;

float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

}  // namespace

Shift comShiftTarget(float roll_rad, float pitch_up_rad) {
  if (!(roll_rad == roll_rad) || !(pitch_up_rad == pitch_up_rad)) return {0.0f, 0.0f};
  const float lim = param::BALANCE_SHIFT_MAX;
  const float z = param::STANDING_HEIGHT_NOM;
  return {clampf(z * tanf(clampf(pitch_up_rad, -1.4f, 1.4f)), -lim, lim),
          clampf(z * tanf(clampf(roll_rad, -1.4f, 1.4f)), -lim, lim)};
}

Shift Balance::update(float dt_s, bool imu_ok, float roll_rad, float pitch_up_rad) {
  if (!(dt_s > 0.0f) || !(dt_s - dt_s == 0.0f)) return s_;  // a bad step would make the shift NaN (M24)
  const Shift t = imu_ok ? comShiftTarget(roll_rad, pitch_up_rad) : Shift{0.0f, 0.0f};
  const float a = dt_s / (param::BALANCE_FILTER_S + dt_s);
  s_.x += a * (t.x - s_.x);
  s_.y += a * (t.y - s_.y);
  return s_;
}

float obstacleRangeThreshold(float pitch_up_rad) {
  const float h = param::STANDING_HEIGHT_NOM + param::TOF_MOUNT_Z;
  float dep = (-param::TOF_PITCH_DEG + param::TOF_ROI_HALF_FOV_DEG) * kDeg - pitch_up_rad;
  // Past straight down the formula runs to negative ranges; hold it at the straight-down return (M24).
  // A NaN pitch fails both comparisons and keeps the range cap, the most cautious value.
  if (dep > 1.5707963267948966f) dep = 1.5707963267948966f;
  float t = param::OBSTACLE_RANGE_MAX;
  if (dep > 0.01f) t = fminf(t, h / sinf(dep) - param::OBSTACLE_GROUND_MARGIN);
  return t;
}

void ObstacleStop::onReading(uint32_t now_ms, bool valid, float range_mm, float pitch_up_rad) {
  // The sensor looks down at the floor, so a healthy one always has a return. An invalid
  // reading (covered, blinded, no return) is not data: only valid ones keep the sensor
  // fresh, so one that stays invalid for TOF_STALE_MS blocks (Neon review 2026-12-02, C29).
  // A negative, non-finite, or physically out-of-range reading (> TOF_RANGE_MAX_MM, e.g. 64351 mm
  // from a truncated I2C read) is not data either: it fails closed (dog1-code-5 R1, CARBON-R5-1).
  if (!valid || !(range_mm >= 0.0f) || !(range_mm <= param::TOF_RANGE_MAX_MM)) return;
  last_reading_ms_ = now_ms;
  reading_seen_ = true;
  if (range_mm < obstacleRangeThreshold(pitch_up_rad)) {
    last_obstacle_ms_ = now_ms;
    obstacle_seen_ = true;
  }
}

bool ObstacleStop::fresh(uint32_t now_ms) const {
  return reading_seen_ && (now_ms - last_reading_ms_) < param::TOF_STALE_MS;
}

bool ObstacleStop::blocked(uint32_t now_ms) const {
  if (!fresh(now_ms)) return true;
  return obstacle_seen_ && (now_ms - last_obstacle_ms_) < param::OBSTACLE_CLEAR_MS;
}

float ObstacleStop::gateForwardSpeed(float vx_mm_s, uint32_t now_ms) const {
  if (!(vx_mm_s == vx_mm_s)) return 0.0f;
  return (vx_mm_s > 0.0f && blocked(now_ms)) ? 0.0f : vx_mm_s;
}

void BatteryMonitor::onReading(float vbus_v, uint32_t now_ms) {
  if (!(vbus_v - vbus_v == 0.0f)) return;
  vbus_v_ = vbus_v;
  last_ms_ = now_ms;
  seen_ = true;
}

bool BatteryMonitor::low(uint32_t now_ms) const {
  return seen_ && ((now_ms - last_ms_) >= kVbusStaleMs || !(vbus_v_ >= param::BATTERY_LOW_V));
}

void BatteryMonitor::applyTelemetry(uint32_t now_ms, uint8_t& status, uint8_t& ext_flags) const {
  if (low(now_ms)) {
    status = static_cast<uint8_t>(status | link::kStatusBatteryLow);
  } else {
    status = static_cast<uint8_t>(status & static_cast<uint8_t>(~link::kStatusBatteryLow));
  }
  if (seen_) {
    ext_flags = static_cast<uint8_t>(ext_flags | link::kExtBatteryKnown);
  } else {
    ext_flags = static_cast<uint8_t>(ext_flags & static_cast<uint8_t>(~link::kExtBatteryKnown));
  }
}

uint16_t telemetryRangeMm(const ObstacleStop& obs, float range_mm, uint32_t now_ms) {
  if (!obs.fresh(now_ms) || !(range_mm > 0.0f) || !(range_mm <= param::TOF_RANGE_MAX_MM)) return 0u;
  return static_cast<uint16_t>(lroundf(range_mm));
}

bool imuSampleFresh(bool ready, bool seen, uint32_t last_ms, uint32_t now_ms) {
  return ready && seen && (now_ms - last_ms) < param::IMU_STALE_MS;
}

float bodyTiltRad(bool imu_fresh, float roll_rad, float pitch_up_rad) {
  if (!imu_fresh || !std::isfinite(roll_rad) || !std::isfinite(pitch_up_rad)) return NAN;
  const float cos_tilt = clampf(cosf(roll_rad) * cosf(pitch_up_rad), -1.0f, 1.0f);
  return acosf(cos_tilt);
}

void ImuFreshness::onPoll(bool ok, uint32_t now_ms, float raw_roll, float raw_pitch,
                          float roll_sign, float pitch_sign, float& roll_out, float& pitch_out) {
  if (!ok) return;
  roll_out = roll_sign * raw_roll;
  pitch_out = pitch_sign * raw_pitch;
  last_ms_ = now_ms;
  seen_ = true;
}

bool ImuFreshness::fresh(bool ready, uint32_t now_ms) const {
  return imuSampleFresh(ready, seen_, last_ms_, now_ms);
}

float jointTorqueFromIq(float iq_a) {
  if (!(iq_a - iq_a == 0.0f)) return 0.0f;  // NaN or infinite: no torque, no contact (dog1-code-5 R3)
  // Through the rope at its efficiency, as the driver gains and D39 count it (Neon review 2026-12-02, M24).
  return fabsf(iq_a) * param::MOTOR_KT_NM_PER_A * param::CAPSTAN_RATIO * param::CAPSTAN_EFFICIENCY;
}

bool FootContact::update(float fsr_counts, float torque_nm) {
  if (contact_) {
    contact_ = fsr_counts >= param::FSR_CONTACT_OFF_COUNTS || torque_nm >= param::IQ_CONTACT_OFF_NM;
  } else {
    contact_ = fsr_counts >= param::FSR_CONTACT_ON_COUNTS || torque_nm >= param::IQ_CONTACT_ON_NM;
  }
  return contact_;
}

}  // namespace dog1
