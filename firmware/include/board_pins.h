// Teensy 4.1 pin map (docs/wiring.md, decisions D24).
#pragma once

#include <stdint.h>

namespace dog1 {
namespace pins {

// BNO086 on SPI0 at 3 MHz: MOSI 11, MISO 12, SCK 13.
constexpr uint8_t kImuCs = 10;
constexpr uint8_t kImuInt = 9;
constexpr uint8_t kImuRst = 8;
// VL53L1X on I2C0 at 400 kHz: SDA 18, SCL 19.
constexpr uint8_t kI2cSda = 18;
constexpr uint8_t kI2cScl = 19;
// FSR402 dividers (10 kohm to ground) on A0-A3, in leg order FL, FR, BL, BR.
constexpr uint8_t kFsr[4] = {14, 15, 16, 17};
// CAN3: CRX3 30, CTX3 31 to the SN65HVD230. Serial1: RX1 0, TX1 1 to the Pi 4 UART3.

// IMU axis signs for the board mounted flat, x forward. Verify on the bench
// (docs/calibration.md): lifting the nose must read pitch > 0, lifting the
// left side roll > 0.
constexpr float kImuRollSign = 1.0f;
constexpr float kImuPitchUpSign = -1.0f;

}  // namespace pins
}  // namespace dog1
