#include <SPI.h>
#include <SparkFun_BNO08x_Arduino_Library.h>

#include "board_pins.h"
#include "sensors_hw.h"

namespace dog1 {
namespace imuhw {
namespace {

BNO08x imu;
uint16_t gInterval = 10;

}  // namespace

bool begin(uint16_t interval_ms) {
  gInterval = interval_ms;
  if (!imu.beginSPI(pins::kImuCs, pins::kImuInt, pins::kImuRst)) return false;
  return imu.enableGameRotationVector(gInterval);
}

bool poll(float& roll_rad, float& pitch_rad) {
  if (imu.wasReset()) imu.enableGameRotationVector(gInterval);
  if (!imu.getSensorEvent()) return false;
  if (imu.getSensorEventID() != SENSOR_REPORTID_GAME_ROTATION_VECTOR) return false;
  roll_rad = imu.getRoll();
  pitch_rad = imu.getPitch();
  return true;
}

}  // namespace imuhw
}  // namespace dog1
