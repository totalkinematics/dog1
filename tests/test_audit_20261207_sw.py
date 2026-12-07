"""Regression tests for the 2026-12-07 full audit (slice: dog1-firmware-pi-sim-app)."""

from __future__ import annotations

import os
import re
import subprocess
from pathlib import Path

import pytest

from conftest import ROOT

SH2_SRC_DIR = ROOT / "firmware" / ".pio" / "libdeps" / "teensy41" / "SparkFun BNO08x Cortex Based IMU" / "src"


# ---------------------------------------------------------------------------
# DOG1-FIRMWARE-PI-SIM-APP-1: Non-blocking BNO086 SPI HAL at 3 MHz
# ---------------------------------------------------------------------------

def test_imu_hw_is_non_blocking_at_3mhz_contract():
    """DOG1-FIRMWARE-PI-SIM-APP-1: imu_hw.cpp must gate on kImuInt, run SPI at 3 MHz,
    bound poll work per tick, and avoid SparkFun's blocking hal_wait_for_int/getSensorEvent."""
    src = (ROOT / "firmware" / "lib" / "sensors_hw" / "src" / "imu_hw.cpp").read_text()
    assert "3000000" in src, "SPI clock must be explicitly set to 3 MHz (board_pins.h, D24)"
    assert "kImuInt" in src and "digitalRead(" in src, "poll must check hardware INT pin"
    assert "getSensorEvent(" not in src, "SparkFun getSensorEvent() blocks up to 530 ms in hal_wait_for_int()"
    assert "enableGameRotationVector(" not in src, "SparkFun enableGameRotationVector() deadlocks in shtp.c on timeout"


IMU_HOST_HARNESS = r"""
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "Arduino.h"
#include "SPI.h"
#include "board_pins.h"
#include "sensors_hw.h"

namespace fake {
uint32_t gMillis = 0;
uint32_t gMicros = 0;
uint32_t gDelayCalls = 0;
uint32_t gSpiTxCount = 0;
uint32_t gLastSpiHz = 0;
uint8_t gLastSpiMode = 0;
int gIntLevel = HIGH;
bool gStuckLowJunk = false;
uint8_t gJunkByte = 0xFF;

struct Packet {
  std::vector<uint8_t> bytes;
};
std::vector<Packet> gRxQueue;
std::vector<std::vector<uint8_t>> gTxLog;

size_t gCurPos = 0;
bool gInTransfer = false;
std::vector<uint8_t> gCurTx;
std::vector<uint8_t> gCurRx;

void pushPacket(const std::vector<uint8_t>& pkt) {
  gRxQueue.push_back({pkt});
  gIntLevel = LOW;
}

std::vector<uint8_t> makeShtp(uint8_t chan, uint8_t seq, const std::vector<uint8_t>& payload) {
  uint16_t len = static_cast<uint16_t>(payload.size() + 4);
  std::vector<uint8_t> out(len, 0);
  out[0] = static_cast<uint8_t>(len & 0xFF);
  out[1] = static_cast<uint8_t>((len >> 8) & 0x7F);
  out[2] = chan;
  out[3] = seq;
  for (size_t i = 0; i < payload.size(); ++i) out[4 + i] = payload[i];
  return out;
}

// Minimal SHTP advertisement exposing executable/device (ch 1), sensorhub/control (ch 2),
// sensorhub/inputNormal (ch 3) with Game Rotation Vector report 0x08 length 16.
std::vector<uint8_t> makeAdvert(uint8_t seq) {
  std::vector<uint8_t> p;
  p.push_back(0x00); // RESP_ADVERTISE
  auto tlv = [&](uint8_t tag, const std::vector<uint8_t>& v) {
    p.push_back(tag);
    p.push_back(static_cast<uint8_t>(v.size()));
    p.insert(p.end(), v.begin(), v.end());
  };
  auto str = [](const char* s) { return std::vector<uint8_t>(s, s + std::strlen(s) + 1); };
  // App 1: executable (GUID 1) -> chan 1 "device"
  tlv(0x01, {0x01, 0x00, 0x00, 0x00}); // TAG_GUID
  tlv(0x08, str("executable"));        // TAG_APP_NAME
  tlv(0x06, {0x01});                   // TAG_NORMAL_CHANNEL
  tlv(0x09, str("device"));            // TAG_CHANNEL_NAME
  // App 2: sensorhub (GUID 2) -> chan 2 "control", chan 3 "inputNormal"
  tlv(0x01, {0x02, 0x00, 0x00, 0x00}); // TAG_GUID
  tlv(0x08, str("sensorhub"));         // TAG_APP_NAME
  tlv(0x06, {0x02});                   // TAG_NORMAL_CHANNEL
  tlv(0x09, str("control"));           // TAG_CHANNEL_NAME
  tlv(0x06, {0x03});                   // TAG_NORMAL_CHANNEL
  tlv(0x09, str("inputNormal"));       // TAG_CHANNEL_NAME
  // Sensorhub report lengths (TAG_SH2_REPORT_LENGTHS = 0x81): (reportId, len) pairs
  tlv(0x81, {0x08, 16, 0xFB, 5});
  return makeShtp(0, seq, p);
}

std::vector<uint8_t> makeResetComplete(uint8_t seq) {
  return makeShtp(1, seq, {0x01}); // EXECUTABLE_DEVICE_RESP_RESET_COMPLETE
}

std::vector<uint8_t> makeUnsolicitedInit(uint8_t seq) {
  return makeShtp(2, seq, {0xF1, 0x84, 0x00, 0x01});
}

// Encode a Game Rotation Vector report (0x08, 16 bytes) for quaternion (i, j, k, real) in Q14.
std::vector<uint8_t> makeGameRv(uint8_t seq, float qi, float qj, float qk, float qr) {
  auto q14 = [](float v) -> int16_t { return static_cast<int16_t>(std::lround(v * 16384.0f)); };
  int16_t vals[4] = {q14(qi), q14(qj), q14(qk), q14(qr)};
  std::vector<uint8_t> payload(16, 0);
  payload[0] = 0x08; // SH2_GAME_ROTATION_VECTOR
  payload[1] = seq;
  payload[2] = 0x03; // status
  payload[3] = 0x00;
  for (int n = 0; n < 4; ++n) {
    payload[4 + 2 * n] = static_cast<uint8_t>(vals[n] & 0xFF);
    payload[5 + 2 * n] = static_cast<uint8_t>((vals[n] >> 8) & 0xFF);
  }
  return makeShtp(3, seq, payload);
}

bool sawSetFeature(uint8_t reportId) {
  for (const auto& tx : gTxLog) {
    if (tx.size() >= 6 && tx[2] == 2 && tx[4] == 0xFD && tx[5] == reportId) return true;
  }
  return false;
}
} // namespace fake

void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t pin, uint8_t val) {
  if (pin == dog1::pins::kImuCs) {
    if (val == LOW) {
      fake::gInTransfer = true;
      fake::gCurPos = 0;
      fake::gCurTx.clear();
      if (!fake::gRxQueue.empty()) {
        fake::gCurRx = fake::gRxQueue.front().bytes;
        fake::gRxQueue.erase(fake::gRxQueue.begin());
        fake::gIntLevel = fake::gRxQueue.empty() ? HIGH : LOW;
      } else {
        fake::gCurRx.clear();
      }
      ++fake::gSpiTxCount;
    } else if (fake::gInTransfer) {
      fake::gInTransfer = false;
      bool nonzero = false;
      for (uint8_t b : fake::gCurTx) if (b != 0) nonzero = true;
      if (nonzero) {
        fake::gTxLog.push_back(fake::gCurTx);
        // Real BNO086 responds to CMD_ADVERTISE (ch 0, 0x00, 0x01) with its SHTP advertisement.
        if (fake::gCurTx.size() >= 6 && fake::gCurTx[2] == 0 && fake::gCurTx[4] == 0x00 && fake::gCurTx[5] == 0x01) {
          fake::pushPacket(fake::makeAdvert(1));
        }
      }
    }
  }
}
int digitalRead(uint8_t pin) {
  if (pin == dog1::pins::kImuInt) {
    if (fake::gStuckLowJunk) return LOW;
    return fake::gIntLevel;
  }
  return HIGH;
}
uint32_t millis() { return fake::gMillis; }
uint32_t micros() {
  fake::gMicros += 100;
  fake::gMillis = fake::gMicros / 1000;
  return fake::gMicros;
}
void delay(uint32_t ms) {
  ++fake::gDelayCalls;
  fake::gMillis += ms;
  fake::gMicros += ms * 1000u;
}
void delayMicroseconds(uint32_t us) {
  fake::gMicros += us;
  fake::gMillis = fake::gMicros / 1000;
}

SPIClass SPI;
void SPIClass::begin() {}
void SPIClass::beginTransaction(const SPISettings& s) {
  fake::gLastSpiHz = s.hz;
  fake::gLastSpiMode = s.mode;
}
void SPIClass::endTransaction() {}
uint8_t SPIClass::transfer(uint8_t b) {
  fake::gCurTx.push_back(b);
  uint8_t out = fake::gStuckLowJunk ? fake::gJunkByte : 0x00;
  if (!fake::gStuckLowJunk && fake::gCurPos < fake::gCurRx.size()) out = fake::gCurRx[fake::gCurPos];
  ++fake::gCurPos;
  return out;
}
void SPIClass::transfer(void* buf, size_t len) {
  uint8_t* p = static_cast<uint8_t*>(buf);
  for (size_t i = 0; i < len; ++i) p[i] = transfer(p[i]);
}

#define CHECK(cond, msg) do { if (!(cond)) { std::fprintf(stderr, "FAIL: %s\n", msg); return 1; } } while (0)

int main() {
  float roll = 0.0f, pitch = 0.0f;

  // 1. Unplugged IMU: begin() returns false without hanging.
  fake::gRxQueue.clear();
  fake::gIntLevel = HIGH;
  CHECK(!dog1::imuhw::begin(2), "unplugged IMU must fail begin()");

  // 2. Connected IMU: begin() succeeds at 3 MHz SPI_MODE3 and enables Game Rotation Vector (0x08).
  fake::gTxLog.clear();
  fake::gRxQueue.clear();
  fake::pushPacket(fake::makeAdvert(0));
  fake::pushPacket(fake::makeResetComplete(0));
  fake::pushPacket(fake::makeUnsolicitedInit(0));
  CHECK(dog1::imuhw::begin(2), "connected IMU must pass begin()");
  CHECK(fake::gLastSpiHz == 3000000u, "SPI must run at 3 MHz");
  CHECK(fake::gLastSpiMode == SPI_MODE3, "SPI must use MODE3");
  CHECK(fake::sawSetFeature(0x08), "must enable SH2_GAME_ROTATION_VECTOR (0x08)");

  // 3. Idle INT == HIGH: poll() must do 0 SPI transfers and 0 delay() calls.
  fake::gRxQueue.clear();
  fake::gIntLevel = HIGH;
  fake::gDelayCalls = 0;
  fake::gSpiTxCount = 0;
  CHECK(!dog1::imuhw::poll(roll, pitch), "poll with INT HIGH must return false");
  CHECK(fake::gDelayCalls == 0, "poll must never call delay()");
  CHECK(fake::gSpiTxCount == 0, "poll with INT HIGH must not touch SPI");

  // 4. Valid Game Rotation Vector packet: roll = +0.2 rad, pitch = 0.0 -> decoded accurately, 0 delays.
  const float wantRoll = 0.2f;
  fake::pushPacket(fake::makeGameRv(1, std::sin(wantRoll / 2.0f), 0.0f, 0.0f, std::cos(wantRoll / 2.0f)));
  CHECK(dog1::imuhw::poll(roll, pitch), "poll must return true on Game RV packet");
  CHECK(fake::gDelayCalls == 0, "poll read must never call delay()");
  CHECK(std::fabs(roll - wantRoll) < 1e-3f && std::fabs(pitch) < 1e-3f, "roll/pitch mismatch");

  // 5. Mid-run reset followed by disconnect (INT HIGH): must NOT hang or delay().
  fake::gTxLog.clear();
  fake::pushPacket(fake::makeResetComplete(1)); // after this packet is read, INT goes HIGH (disconnected!)
  CHECK(!dog1::imuhw::poll(roll, pitch), "reset packet itself is not a sensor sample");
  CHECK(!dog1::imuhw::poll(roll, pitch), "disconnected after reset must return false immediately");
  CHECK(fake::gDelayCalls == 0, "reset+disconnect must never block or call delay()");

  // 6. Mid-run reset while connected: next INT LOW re-enables 0x08 asynchronously with 0 delays!
  fake::gTxLog.clear();
  fake::pushPacket(fake::makeUnsolicitedInit(2));
  (void)dog1::imuhw::poll(roll, pitch);
  CHECK(fake::gDelayCalls == 0, "async re-enable must never call delay()");
  CHECK(fake::sawSetFeature(0x08), "async re-enable must send SetFeature(0x08) on next INT LOW");

  // 7. INT stuck LOW with garbage 0xFF on MISO: bounded work, 0 delays.
  fake::gStuckLowJunk = true;
  fake::gSpiTxCount = 0;
  CHECK(!dog1::imuhw::poll(roll, pitch), "junk 0xFFFF must not report valid sample");
  CHECK(fake::gDelayCalls == 0, "junk INT LOW must never call delay()");
  CHECK(fake::gSpiTxCount <= 4u, "poll work must be strictly bounded per tick");

  std::printf("OK\n");
  return 0;
}
"""

FAKE_ARDUINO_H = r"""#pragma once
#include <stdint.h>
#include <stddef.h>
#define HIGH 1
#define LOW 0
#define INPUT_PULLUP 2
#define OUTPUT 1
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t val);
int digitalRead(uint8_t pin);
uint32_t millis();
uint32_t micros();
void delay(uint32_t ms);
void delayMicroseconds(uint32_t us);
"""

FAKE_SPI_H = r"""#pragma once
#include <stdint.h>
#include <stddef.h>
#define MSBFIRST 1
#define SPI_MODE3 3
struct SPISettings {
  uint32_t hz;
  uint8_t bitOrder;
  uint8_t mode;
  SPISettings(uint32_t h, uint8_t b, uint8_t m) : hz(h), bitOrder(b), mode(m) {}
};
class SPIClass {
 public:
  void begin();
  void beginTransaction(const SPISettings& s);
  void endTransaction();
  uint8_t transfer(uint8_t b);
  void transfer(void* buf, size_t len);
};
extern SPIClass SPI;
"""


@pytest.mark.skipif(not SH2_SRC_DIR.exists(), reason="PlatformIO SH-2 library sources not downloaded")
def test_imu_hw_host_behavior_non_blocking_and_async_reset(tmp_path):
    """Compile the actual firmware/lib/sensors_hw/src/imu_hw.cpp against the real CEVA SH-2 C driver
    and a fake SPI/Arduino harness; verify 3 MHz SPI, 0 blocking delays in poll(), safe unplug,
    safe mid-run reset + disconnect (no shtp.c infinite loop), and bounded junk-INT handling."""
    inc = tmp_path / "fake_inc"
    inc.mkdir()
    (inc / "Arduino.h").write_text(FAKE_ARDUINO_H)
    (inc / "SPI.h").write_text(FAKE_SPI_H)
    harness = tmp_path / "harness.cpp"
    harness.write_text(IMU_HOST_HARNESS)
    exe = tmp_path / "imu_test"

    c_files = [SH2_SRC_DIR / n for n in ("sh2.c", "shtp.c", "sh2_SensorValue.c", "sh2_util.c")]
    objs = []
    cc = os.environ.get("CC", "cc")
    cxx = os.environ.get("CXX", "c++")
    for cf in c_files:
        obj = tmp_path / f"{cf.stem}.o"
        subprocess.run([cc, "-O2", "-c", f"-I{SH2_SRC_DIR}", str(cf), "-o", str(obj)], check=True)
        objs.append(obj)

    imu_cpp = ROOT / "firmware" / "lib" / "sensors_hw" / "src" / "imu_hw.cpp"
    subprocess.run(
        [
            cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
            f"-I{inc}",
            f"-I{SH2_SRC_DIR}",
            f"-I{ROOT / 'firmware' / 'include'}",
            f"-I{ROOT / 'firmware' / 'lib' / 'sensors_hw' / 'src'}",
            str(imu_cpp), str(harness), *map(str, objs), "-o", str(exe),
        ],
        check=True,
    )
    res = subprocess.run([str(exe)], capture_output=True, text=True, timeout=5)
    assert res.returncode == 0 and res.stdout.strip() == "OK", (res.stdout, res.stderr)
