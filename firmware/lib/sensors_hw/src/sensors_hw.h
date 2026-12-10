// Sensor adapters: BNO086 over SPI0 (SparkFun BNO08x library) and VL53L1X over
// I2C0 (Pololu VL53L1X library). Kept in a library so the vendor headers stay
// out of the -Werror sources (decisions D24).
#pragma once

#include <stdint.h>

namespace dog1 {
namespace imuhw {

bool begin(uint16_t interval_ms);
// True when a new game rotation vector arrived; Euler angles in the sensor frame.
bool poll(float& roll_rad, float& pitch_rad);

}  // namespace imuhw

namespace tofhw {

bool begin(uint32_t timing_budget_us, uint32_t period_ms, uint8_t roi_spads);
// True when a measurement completed; valid is true only when range status is complete
// (9, stream_count != 0) and scaled range <= TOF_RANGE_MAX_MM.
bool poll(bool& valid, float& range_mm);
// Cumulative runtime I2C poll/transfer errors (PLTF, BBF/MBF, NACK, truncated read) and
// successful open-drain 9-clock bus-clear recoveries (SDA released HIGH + clean STOP).
uint32_t errorCount();
uint32_t busClearCount();

}  // namespace tofhw
}  // namespace dog1
