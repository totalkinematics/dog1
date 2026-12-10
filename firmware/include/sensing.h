// Sensing logic: centre of mass shift, range sensor obstacle stop, foot
// contact (decisions D24). Pure code with no Arduino dependency.
//
// Angles: roll_rad > 0 lifts the left side, pitch_up_rad > 0 lifts the nose.
#pragma once

#include <stdint.h>

#include "link.h"

namespace dog1 {

struct Shift {
  float x;
  float y;
};

// Spec section 2: X = Z_nom tan(pitch), Y = Z_nom tan(roll), toward the uphill
// side, clamped to BALANCE_SHIFT_MAX. Zero for NaN input.
Shift comShiftTarget(float roll_rad, float pitch_up_rad);

class Balance {
 public:
  void reset() { s_ = {0.0f, 0.0f}; }
  // Filtered shift; decays to zero while the IMU is not ok.
  Shift update(float dt_s, bool imu_ok, float roll_rad, float pitch_up_rad);
  Shift shift() const { return s_; }

 private:
  Shift s_{0.0f, 0.0f};
};

// Range below which a reading is an obstacle: the nearest flat-ground return
// inside the ROI (body pitch included) minus OBSTACLE_GROUND_MARGIN, capped
// at OBSTACLE_RANGE_MAX.
float obstacleRangeThreshold(float pitch_up_rad);

class ObstacleStop {
 public:
  // Every completed measurement; valid is the driver's completeness-and-bounds verdict
  // (complete return within TOF_RANGE_MAX_MM). Only a valid, finite reading counts as data (C29).
  void onReading(uint32_t now_ms, bool valid, float range_mm, float pitch_up_rad);
  // True when a valid, finite in-range reading arrived within TOF_STALE_MS (uint32 wrap-safe, NEON-R9-1).
  bool fresh(uint32_t now_ms) const;
  // Forward motion blocked: obstacle within OBSTACLE_CLEAR_MS, or the sensor
  // never gave a valid reading, or its last valid one is older than TOF_STALE_MS.
  bool blocked(uint32_t now_ms) const;
  // Gate forward speed by the obstacle stop (D24, D26, OPUS-R53-6): forces positive vx to 0
  // while blocked (or on NaN); backing (vx < 0), sidestepping, and turning stay free.
  float gateForwardSpeed(float vx_mm_s, uint32_t now_ms) const;

 private:
  uint32_t last_reading_ms_ = 0;
  uint32_t last_obstacle_ms_ = 0;
  bool reading_seen_ = false;
  bool obstacle_seen_ = false;
};

// Fail-safe bus-voltage monitor (D45, OPUS-R53-2):
// - Before the first finite Get_Vbus reply: known() == false and low() == false so telemetry
//   reports battery_known=false ("unknown") instead of claiming "Battery: ok" from no data.
// - Once seen: known() == true; low() == true when replies go stale (>= kVbusStaleMs, wrap-safe)
//   or vbus_v < BATTERY_LOW_V (or non-finite).
constexpr uint32_t kVbusStaleMs = 2000u;  // 4 missed 2 Hz Get_Vbus replies -> fail-safe battery_low (D45)

class BatteryMonitor {
 public:
  void onReading(float vbus_v, uint32_t now_ms);
  bool known() const { return seen_; }
  bool low(uint32_t now_ms) const;
  void applyTelemetry(uint32_t now_ms, uint8_t& status, uint8_t& ext_flags) const;

 private:
  float vbus_v_ = 0.0f;
  uint32_t last_ms_ = 0;
  bool seen_ = false;
};

// Telemetry range in mm gated by ToF freshness (NEON-R9-1): returns 0 when stale/unseen/non-finite
// so an unplugged or faulted VL53L1X never freezes the last pre-fault range beside Obstacle stop.
uint16_t telemetryRangeMm(const ObstacleStop& obs, float range_mm, uint32_t now_ms);

// IMU freshness predicate (D45 / C31 / OPUS-R11-1): uint32 wrap-safe and host-tested.
bool imuSampleFresh(bool ready, bool seen, uint32_t last_ms, uint32_t now_ms);

// True 3D body inclination from upright (rad): acosf(cosf(roll) * cosf(pitch_up)), or NaN when
// IMU data is stale or either axis is non-finite (D45 / C31 / R16 / OPUS-R16-3).
float bodyTiltRad(bool imu_fresh, float roll_rad, float pitch_up_rad);

// Host-tested IMU poll tracker (OPUS-R12-3, OPUS-R13-1): latches signed attitude and stamps
// last_ms_ strictly on a successful poll so alternating no-data ticks never overwrite roll/pitch.
class ImuFreshness {
 public:
  void onPoll(bool ok, uint32_t now_ms, float raw_roll, float raw_pitch,
              float roll_sign, float pitch_sign, float& roll_out, float& pitch_out);
  bool fresh(bool ready, uint32_t now_ms) const;

 private:
  uint32_t last_ms_ = 0;
  bool seen_ = false;
};

// Populate IMU stale status bit, roll/pitch mrad, and range_mm on Telemetry (NEON-R9-1, OPUS-R10-1).
// Inline header helper so sensing.cpp stays link-independent of link.cpp for standalone ToF tests
// while main.cpp::sendTelemetry() routes all sensor telemetry through one host-tested call.
inline void fillSensorTelemetry(link::Telemetry& t, uint8_t& status, bool imu_fresh,
                                float roll_rad, float pitch_up_rad, const ObstacleStop& obs,
                                float range_mm, uint32_t now_ms) {
  if (!imu_fresh) {
    status = static_cast<uint8_t>(status | link::kStatusImuStale);
  } else {
    status = static_cast<uint8_t>(status & static_cast<uint8_t>(~link::kStatusImuStale));
  }
  t.status = status;
  t.roll_mrad = link::toMradIfFresh(imu_fresh, roll_rad);
  t.pitch_mrad = link::toMradIfFresh(imu_fresh, pitch_up_rad);
  t.range_mm = telemetryRangeMm(obs, range_mm, now_ms);
}

// Joint torque magnitude from a motor's measured Iq, through the capstan at
// CAPSTAN_EFFICIENCY; 0 for NaN.
float jointTorqueFromIq(float iq_a);

class FootContact {
 public:
  // fsr_counts: ADC reading minus the calibrated zero. torque_nm: |tau_A| + |tau_B|.
  bool update(float fsr_counts, float torque_nm);
  bool inContact() const { return contact_; }

 private:
  bool contact_ = false;
};

}  // namespace dog1
