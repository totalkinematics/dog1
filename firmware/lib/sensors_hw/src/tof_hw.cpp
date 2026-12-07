#include <VL53L1X.h>
#include <Wire.h>

#include "sensors_hw.h"

namespace dog1 {
namespace tofhw {
namespace {

VL53L1X tof;

// ST UM2510 / Pololu VL53L1X hardware minimums: 20 ms in Short mode (1.36 m range,
// covers OBSTACLE_RANGE_MAX = 1.0 m with better ambient-light immunity), 33 ms in
// Medium/Long mode, and inter-measurement period >= timing budget + 4 ms.
constexpr VL53L1X::DistanceMode kDistanceMode = VL53L1X::Short;
constexpr uint32_t kMinBudgetShortUs = 20000u;
constexpr uint32_t kMinBudgetLongUs = 33000u;
constexpr uint32_t kInterMeasurementGuardMs = 4u;

uint32_t minTimingBudgetUs(VL53L1X::DistanceMode mode) {
  return mode == VL53L1X::Short ? kMinBudgetShortUs : kMinBudgetLongUs;
}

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
