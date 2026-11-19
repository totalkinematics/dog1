#include <VL53L1X.h>
#include <Wire.h>

#include "sensors_hw.h"

namespace dog1 {
namespace tofhw {
namespace {

VL53L1X tof;

}  // namespace

bool begin(uint32_t timing_budget_us, uint32_t period_ms, uint8_t roi_spads) {
  Wire.begin();
  Wire.setClock(400000);
  tof.setBus(&Wire);
  tof.setTimeout(100);
  if (!tof.init()) return false;
  if (!tof.setDistanceMode(VL53L1X::Long)) return false;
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
