#include <VL53L1X.h>
#include <Wire.h>

#include "dog1_params.h"
#include "sensors_hw.h"

namespace dog1 {
namespace tofhw {
namespace {

VL53L1X tof;

// ST UM2510 / Pololu VL53L1X hardware minimums: 20 ms in Short mode (1.36 m dark / 1.35 m bright
// ambient, covering OBSTACLE_RANGE_MAX = 1.0 m outdoors where Long drops to 0.73 m), 33 ms in
// Medium/Long mode, and inter-measurement period >= timing budget + 4 ms. Distance mode comes from
// cad/parameters.py via dog1_params.h so firmware, generator, and parameters cannot drift (OPUS-2).
constexpr VL53L1X::DistanceMode distanceModeFromParam(uint32_t mode) {
  return mode == param::TOF_DISTANCE_MODE_SHORT
             ? VL53L1X::Short
             : (mode == param::TOF_DISTANCE_MODE_MEDIUM ? VL53L1X::Medium : VL53L1X::Long);
}

static_assert(param::TOF_DISTANCE_MODE == param::TOF_DISTANCE_MODE_SHORT ||
                  param::TOF_DISTANCE_MODE == param::TOF_DISTANCE_MODE_MEDIUM ||
                  param::TOF_DISTANCE_MODE == param::TOF_DISTANCE_MODE_LONG,
              "unknown TOF_DISTANCE_MODE in dog1_params.h");

constexpr VL53L1X::DistanceMode kDistanceMode = distanceModeFromParam(param::TOF_DISTANCE_MODE);
constexpr uint32_t kMinBudgetShortUs = 20000u;
constexpr uint32_t kMinBudgetLongUs = 33000u;
constexpr uint32_t kInterMeasurementGuardMs = 4u;

constexpr uint32_t minTimingBudgetUs(VL53L1X::DistanceMode mode) {
  return mode == VL53L1X::Short ? kMinBudgetShortUs : kMinBudgetLongUs;
}

static_assert(param::TOF_TIMING_BUDGET_US >= minTimingBudgetUs(kDistanceMode),
              "TOF_TIMING_BUDGET_US is below ST VL53L1X minimum for TOF_DISTANCE_MODE");
static_assert(param::TOF_PERIOD_MS >=
                  (param::TOF_TIMING_BUDGET_US + 999u) / 1000u + kInterMeasurementGuardMs,
              "TOF_PERIOD_MS is below TOF_TIMING_BUDGET_US + 4 ms guard");

}  // namespace

bool begin(uint32_t timing_budget_us, uint32_t period_ms, uint8_t roi_spads) {
  const uint32_t min_budget = minTimingBudgetUs(kDistanceMode);
  if (timing_budget_us < min_budget) timing_budget_us = min_budget;
  const uint32_t min_period = (timing_budget_us + 999u) / 1000u + kInterMeasurementGuardMs;
  if (period_ms < min_period) period_ms = min_period;
  if (roi_spads < 4u) roi_spads = 4u;
  if (roi_spads > 16u) roi_spads = 16u;

  Wire.begin();
  Wire.setClock(400000);
  tof.setBus(&Wire);
  tof.setTimeout(100);
  if (!tof.init()) return false;
  if (!tof.setDistanceMode(kDistanceMode)) return false;
  if (!tof.setMeasurementTimingBudget(timing_budget_us)) return false;
  tof.setROISize(roi_spads, roi_spads);
  tof.startContinuous(period_ms);
  return true;
}

bool poll(bool& valid, float& range_mm) {
  if (!tof.dataReady()) return false;
  tof.read(false);
  valid = tof.ranging_data.range_status == VL53L1X::RangeValid;
  range_mm = static_cast<float>(tof.ranging_data.range_mm);
  return true;
}

}  // namespace tofhw
}  // namespace dog1
