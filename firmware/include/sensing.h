// Sensing logic: centre of mass shift, range sensor obstacle stop, foot
// contact (decisions D24). Pure code with no Arduino dependency.
//
// Angles: roll_rad > 0 lifts the left side, pitch_up_rad > 0 lifts the nose.
#pragma once

#include <stdint.h>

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
  // Every completed measurement; valid is the sensor's range status. Only a valid,
  // finite reading counts as data (C29).
  void onReading(uint32_t now_ms, bool valid, float range_mm, float pitch_up_rad);
  // True when a valid, finite in-range reading arrived within TOF_STALE_MS (uint32 wrap-safe, NEON-R9-1).
  bool fresh(uint32_t now_ms) const;
  // Forward motion blocked: obstacle within OBSTACLE_CLEAR_MS, or the sensor
  // never gave a valid reading, or its last valid one is older than TOF_STALE_MS.
  bool blocked(uint32_t now_ms) const;

 private:
  uint32_t last_reading_ms_ = 0;
  uint32_t last_obstacle_ms_ = 0;
  bool reading_seen_ = false;
  bool obstacle_seen_ = false;
};

// Telemetry range in mm gated by ToF freshness (NEON-R9-1): returns 0 when stale/unseen/non-finite
// so an unplugged or faulted VL53L1X never freezes the last pre-fault range beside Obstacle stop.
uint16_t telemetryRangeMm(const ObstacleStop& obs, float range_mm, uint32_t now_ms);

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
