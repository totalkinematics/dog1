"""Regression tests for the 2026-12-07 full audit (slice: dog1-firmware-pi-sim-app)."""

from __future__ import annotations

import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

from conftest import ROOT

SH2_LIB_SUBPATH = Path("teensy41") / "SparkFun BNO08x Cortex Based IMU" / "src"
SH2_REQUIRED_FILES = ("sh2.c", "shtp.c", "sh2_SensorValue.c", "sh2_util.c")


def _find_pio() -> str | None:
    found = shutil.which("pio")
    if found:
        return found
    fallback = Path.home() / ".local" / "bin" / "pio"
    if fallback.is_file() and os.access(fallback, os.X_OK):
        return str(fallback)
    return None


def _has_sh2_sources(src_dir: Path) -> bool:
    return src_dir.is_dir() and all((src_dir / name).is_file() for name in SH2_REQUIRED_FILES)


def _sh2_candidate_dirs(firmware_dir: Path, env: dict[str, str]) -> list[Path]:
    candidates: list[Path] = []
    env_libdeps = env.get("PLATFORMIO_LIBDEPS_DIR")
    if env_libdeps:
        candidates.append(Path(env_libdeps) / SH2_LIB_SUBPATH)
    env_workspace = env.get("PLATFORMIO_WORKSPACE_DIR")
    if env_workspace:
        candidates.append(Path(env_workspace) / "libdeps" / SH2_LIB_SUBPATH)
    candidates.append(firmware_dir / ".pio" / "libdeps" / SH2_LIB_SUBPATH)
    return candidates


def _ensure_sh2_src_dir(
    firmware_dir: Path | None = None,
    *,
    fallback_libdeps_dir: Path | None = None,
    find_pio=_find_pio,
    env: dict[str, str] | None = None,
) -> Path:
    """Resolve the pinned SparkFun BNO08x SH-2 C source dir at test runtime (OPUS-R7-2).

    On fresh clones / CI runners where firmware/.pio has not yet been populated, runs
    `pio pkg install -d firmware -e teensy41` whenever `pio` is available instead of
    silently skipping at import time. Skips at runtime ONLY when the sources are absent
    and `pio` is unavailable.
    """
    fw_dir = firmware_dir if firmware_dir is not None else (ROOT / "firmware")
    base_env = dict(os.environ if env is None else env)
    for cand in _sh2_candidate_dirs(fw_dir, base_env):
        if _has_sh2_sources(cand):
            return cand

    pio = find_pio()
    if pio is None:
        pytest.skip("PlatformIO SH-2 library sources not downloaded and `pio` is unavailable")

    install_env = dict(base_env)
    if (
        "PLATFORMIO_LIBDEPS_DIR" not in install_env
        and "PLATFORMIO_WORKSPACE_DIR" not in install_env
        and fallback_libdeps_dir is not None
        and not os.access(fw_dir, os.W_OK)
    ):
        install_env["PLATFORMIO_LIBDEPS_DIR"] = str(fallback_libdeps_dir)

    res = subprocess.run(
        [pio, "pkg", "install", "-d", str(fw_dir), "-e", "teensy41"],
        env=install_env,
        capture_output=True,
        text=True,
        timeout=300,
    )
    assert res.returncode == 0, (
        f"pio pkg install failed (rc={res.returncode}):\n{res.stdout}\n{res.stderr}"
    )
    for cand in _sh2_candidate_dirs(fw_dir, install_env):
        if _has_sh2_sources(cand):
            return cand
    raise AssertionError(
        f"pio pkg install succeeded but SH-2 sources still missing in {_sh2_candidate_dirs(fw_dir, install_env)}"
    )


@pytest.fixture(scope="session")
def sh2_src_dir(tmp_path_factory) -> Path:
    return _ensure_sh2_src_dir(fallback_libdeps_dir=tmp_path_factory.mktemp("pio_libdeps"))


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
#include "dog1_params.h"
#include "safety.h"
#include "sensing.h"
#include "sensors_hw.h"
extern "C" {
#include "shtp.h"
}

namespace fake {
uint32_t gMillis = 0;
uint32_t gMicros = 0;
uint32_t gDelayCalls = 0;
uint32_t gSpiTxCount = 0;
uint32_t gLastSpiHz = 0;
uint8_t gLastSpiMode = 0;
int gIntLevel = HIGH;
int gRstLevel = HIGH;
uint8_t gRstMode = INPUT;
uint8_t gRstDr = HIGH;  // Worst-case non-POR latch (NEON-R11-1 / CARBON-R11-1)
uint32_t gRstPushPullViolations = 0;
uint32_t gRstOpenDrainHighEntryGlitches = 0;
uint32_t gRstLowPulses = 0;
bool gStuckLowJunk = false;
uint8_t gJunkByte = 0xFF;

// Track CS setup delay (t_cssu >= 100 ns, BNO086 datasheet Figure 6-6).
bool gCsWaitingForSetupDelay = false;
bool gSawSetupDelayBeforeFirstByte = true;

// Optional callback when kImuRst goes LOW -> HIGH (simulating BNO086 rebooting after RST).
void (*gOnHardwareReset)() = nullptr;
// Optional callback when a non-zero SPI TX packet finishes (CS goes HIGH).
void (*gOnTxPacket)(const std::vector<uint8_t>&) = nullptr;

struct Packet {
  std::vector<uint8_t> bytes;
};
struct ScheduledPacket {
  uint32_t deliver_us;
  std::vector<uint8_t> bytes;
};
std::vector<Packet> gRxQueue;
std::vector<ScheduledPacket> gScheduledRx;
std::vector<std::vector<uint8_t>> gTxLog;

size_t gCurPos = 0;
bool gInTransfer = false;
std::vector<uint8_t> gCurTx;
std::vector<uint8_t> gCurRx;

void pushPacket(const std::vector<uint8_t>& pkt) {
  gRxQueue.push_back({pkt});
  gIntLevel = LOW;
}

void schedulePacket(uint32_t delay_us, const std::vector<uint8_t>& pkt) {
  gScheduledRx.push_back({gMicros + delay_us, pkt});
}

void flushScheduled() {
  for (size_t i = 0; i < gScheduledRx.size();) {
    if (static_cast<int32_t>(gMicros - gScheduledRx[i].deliver_us) >= 0) {
      pushPacket(gScheduledRx[i].bytes);
      gScheduledRx.erase(gScheduledRx.begin() + static_cast<std::ptrdiff_t>(i));
    } else {
      ++i;
    }
  }
}

void advanceTick(uint32_t dt_us = 1000u) {
  gMicros += dt_us;
  gMillis = gMicros / 1000u;
  flushScheduled();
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
// sensorhub/inputNormal (ch 3) with Game Rotation Vector report 0x08 length 16 & GetFeatureResp 0xFC length 17.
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
  tlv(0x81, {0x08, 16, 0xFB, 5, 0xFC, 17, 0xF1, 16});
  return makeShtp(0, seq, p);
}

// Split SHTP advertisements to test controlChan == 0xFF when ResetComplete arrives before sensorhub Advert.
std::vector<uint8_t> makeExecOnlyAdvert(uint8_t seq) {
  std::vector<uint8_t> p;
  p.push_back(0x00); // RESP_ADVERTISE
  auto tlv = [&](uint8_t tag, const std::vector<uint8_t>& v) {
    p.push_back(tag);
    p.push_back(static_cast<uint8_t>(v.size()));
    p.insert(p.end(), v.begin(), v.end());
  };
  auto str = [](const char* s) { return std::vector<uint8_t>(s, s + std::strlen(s) + 1); };
  tlv(0x01, {0x01, 0x00, 0x00, 0x00}); // TAG_GUID: executable
  tlv(0x08, str("executable"));
  tlv(0x06, {0x01});
  tlv(0x09, str("device"));
  return makeShtp(0, seq, p);
}

std::vector<uint8_t> makeSensorhubAdvert(uint8_t seq) {
  std::vector<uint8_t> p;
  p.push_back(0x00); // RESP_ADVERTISE
  auto tlv = [&](uint8_t tag, const std::vector<uint8_t>& v) {
    p.push_back(tag);
    p.push_back(static_cast<uint8_t>(v.size()));
    p.insert(p.end(), v.begin(), v.end());
  };
  auto str = [](const char* s) { return std::vector<uint8_t>(s, s + std::strlen(s) + 1); };
  tlv(0x01, {0x02, 0x00, 0x00, 0x00}); // TAG_GUID: sensorhub
  tlv(0x08, str("sensorhub"));
  tlv(0x06, {0x02});
  tlv(0x09, str("control"));
  tlv(0x06, {0x03});
  tlv(0x09, str("inputNormal"));
  tlv(0x81, {0x08, 16, 0xFB, 5, 0xFC, 17, 0xF1, 16});
  return makeShtp(0, seq, p);
}

std::vector<uint8_t> makeResetComplete(uint8_t seq) {
  return makeShtp(1, seq, {0x01}); // EXECUTABLE_DEVICE_RESP_RESET_COMPLETE
}

std::vector<uint8_t> makeUnsolicitedInit(uint8_t seq) {
  std::vector<uint8_t> p(16, 0);
  p[0] = 0xF1; // SENSORHUB_COMMAND_RESP
  p[1] = seq;
  p[2] = 0x84; // SH2_CMD_INITIALIZE | SH2_INIT_UNSOLICITED
  p[6] = 0x01; // SH2_INIT_SYSTEM
  return makeShtp(2, seq, p);
}

std::vector<uint8_t> makeGetFeatureResp(uint8_t seq, uint8_t reportId, uint32_t interval_us) {
  std::vector<uint8_t> p(17, 0);
  p[0] = 0xFC; // SENSORHUB_GET_FEATURE_RESP
  p[1] = reportId;
  p[5] = static_cast<uint8_t>(interval_us & 0xFF);
  p[6] = static_cast<uint8_t>((interval_us >> 8) & 0xFF);
  p[7] = static_cast<uint8_t>((interval_us >> 16) & 0xFF);
  p[8] = static_cast<uint8_t>((interval_us >> 24) & 0xFF);
  return makeShtp(2, seq, p);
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

// Build a ZYX intrinsic Euler (yaw around Z, pitch around Y, roll around X) GRV packet.
std::vector<uint8_t> makeGameRvZyx(uint8_t seq, float yaw_deg, float pitch_deg, float roll_deg) {
  constexpr float kDegToRad = 0.017453292519943295f;
  const float cy = std::cos(0.5f * yaw_deg * kDegToRad);
  const float sy = std::sin(0.5f * yaw_deg * kDegToRad);
  const float cp = std::cos(0.5f * pitch_deg * kDegToRad);
  const float sp = std::sin(0.5f * pitch_deg * kDegToRad);
  const float cr = std::cos(0.5f * roll_deg * kDegToRad);
  const float sr = std::sin(0.5f * roll_deg * kDegToRad);
  const float qw = cr * cp * cy + sr * sp * sy;
  const float qx = sr * cp * cy - cr * sp * sy;
  const float qy = cr * sp * cy + sr * cp * sy;
  const float qz = cr * cp * sy - sr * sp * cy;
  return makeGameRv(seq, qx, qy, qz, qw);
}

size_t countSetFeature(uint8_t reportId) {
  size_t n = 0;
  for (const auto& tx : gTxLog) {
    if (tx.size() >= 6 && tx[2] == 2 && tx[4] == 0xFD && tx[5] == reportId) ++n;
  }
  return n;
}
bool sawSetFeature(uint8_t reportId) { return countSetFeature(reportId) > 0; }
} // namespace fake

void updateRstBusLevel() {
  const bool drivenLow =
      (fake::gRstMode == OUTPUT_OPENDRAIN || fake::gRstMode == OUTPUT) && fake::gRstDr == LOW;
  const int nextLevel = drivenLow ? LOW : HIGH;
  if (fake::gRstLevel == HIGH && nextLevel == LOW) {
    ++fake::gRstLowPulses;
    fake::gRxQueue.clear();
    fake::gScheduledRx.clear();
    fake::gIntLevel = HIGH;
  } else if (fake::gRstLevel == LOW && nextLevel == HIGH) {
    if (fake::gOnHardwareReset) fake::gOnHardwareReset();
  }
  fake::gRstLevel = nextLevel;
}

void pinMode(uint8_t pin, uint8_t mode) {
  if (pin == dog1::pins::kImuRst) {
    if (mode == OUTPUT) ++fake::gRstPushPullViolations;
    // Mirrors Teensy 4.1 cores/teensy4/digital.c:169 (GDIR |= mask before ODE = 1):
    // entering OUTPUT_OPENDRAIN from an input mode while DR == HIGH glitches push-pull HIGH.
    const bool wasInput = (fake::gRstMode != OUTPUT && fake::gRstMode != OUTPUT_OPENDRAIN);
    if (mode == OUTPUT_OPENDRAIN && wasInput && fake::gRstDr == HIGH) {
      ++fake::gRstOpenDrainHighEntryGlitches;
    }
    fake::gRstMode = mode;
    updateRstBusLevel();
  }
}
void digitalWriteFast(uint8_t pin, uint8_t val) {
  if (pin == dog1::pins::kImuRst) {
    // Mirrors Teensy 4.1 CORE_PIN8_PORTSET/PORTCLEAR: updates GPIO_DR unconditionally regardless of GDIR.
    fake::gRstDr = val;
    updateRstBusLevel();
  }
}
void digitalWrite(uint8_t pin, uint8_t val) {
  if (pin == dog1::pins::kImuRst) {
    if (fake::gRstMode == OUTPUT && val == HIGH) ++fake::gRstPushPullViolations;
    // Mirrors Teensy 4.1 cores/teensy4/digital.c:122-139: digitalWrite() updates GPIO_DR
    // ONLY when the pin is in output mode (GDIR == 1); in input mode it only touches PUS.
    if (fake::gRstMode == OUTPUT || fake::gRstMode == OUTPUT_OPENDRAIN) {
      fake::gRstDr = val;
    }
    updateRstBusLevel();
    return;
  }
  if (pin == dog1::pins::kImuCs) {
    if (val == LOW) {
      fake::gInTransfer = true;
      fake::gCsWaitingForSetupDelay = true;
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
      fake::gCsWaitingForSetupDelay = false;
      bool nonzero = false;
      for (uint8_t b : fake::gCurTx) if (b != 0) nonzero = true;
      if (nonzero) {
        fake::gTxLog.push_back(fake::gCurTx);
        // Real BNO086 responds to CMD_ADVERTISE (ch 0, 0x00, 0x01) with its SHTP advertisement.
        if (fake::gCurTx.size() >= 6 && fake::gCurTx[2] == 0 && fake::gCurTx[4] == 0x00 && fake::gCurTx[5] == 0x01) {
          fake::pushPacket(fake::makeAdvert(1));
        }
        if (fake::gOnTxPacket) fake::gOnTxPacket(fake::gCurTx);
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
  if (fake::gCsWaitingForSetupDelay && us >= 1u) fake::gCsWaitingForSetupDelay = false;
  fake::gMicros += us;
  fake::gMillis = fake::gMicros / 1000;
}
void delayNanoseconds(uint32_t ns) {
  if (fake::gCsWaitingForSetupDelay && ns >= 100u) fake::gCsWaitingForSetupDelay = false;
}

SPIClass SPI;
void SPIClass::begin() {}
void SPIClass::beginTransaction(const SPISettings& s) {
  fake::gLastSpiHz = s.hz;
  fake::gLastSpiMode = s.mode;
}
void SPIClass::endTransaction() {}
uint8_t SPIClass::transfer(uint8_t b) {
  if (fake::gCsWaitingForSetupDelay) fake::gSawSetupDelayBeforeFirstByte = false;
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

static int dummyOpen(sh2_Hal_t*) { return 0; }
static void dummyClose(sh2_Hal_t*) {}
static int dummyRead(sh2_Hal_t*, uint8_t*, unsigned, uint32_t*) { return 0; }
static int dummyWrite(sh2_Hal_t*, uint8_t*, unsigned len) { return static_cast<int>(len); }
static uint32_t dummyTime(sh2_Hal_t*) { return 0; }

#define CHECK(cond, msg) do { if (!(cond)) { std::fprintf(stderr, "FAIL: %s\n", msg); return 1; } } while (0)

int main() {
  float roll = 0.0f, pitch = 0.0f;

  // 0. NEON-2: sh2_open() failure (pShtp == nullptr when SHTP instance pool exhausted) must NOT crash sh2_close().
  sh2_Hal_t dummyHal{dummyOpen, dummyClose, dummyRead, dummyWrite, dummyTime};
  void* held = shtp_open(&dummyHal);
  CHECK(held != nullptr, "failed to occupy SHTP instance for null-close test");
  CHECK(!dog1::imuhw::begin(2), "begin() must return false cleanly when sh2_open() fails");
  shtp_close(held);

  // 1. Unplugged IMU: begin() returns false without hanging.
  fake::gOnHardwareReset = nullptr;
  fake::gRxQueue.clear();
  fake::gIntLevel = HIGH;
  CHECK(!dog1::imuhw::begin(2), "unplugged IMU must fail begin()");

  // 2a. NEON-2: begin() startup-drain recovery: first reset yields only [Advert, ResetComplete]
  // (draining INT HIGH before SetFeature); retry hardware reset yields full 3-packet boot burst.
  static int bootAttempt = 0;
  bootAttempt = 0;
  fake::gOnHardwareReset = []() {
    ++bootAttempt;
    if (bootAttempt == 1) {
      fake::pushPacket(fake::makeAdvert(0));
      fake::pushPacket(fake::makeResetComplete(0));
    } else {
      // ResetComplete arrives while controlChan is still 0xFF; sensorhub advert follows before UnsolicitedInit.
      fake::pushPacket(fake::makeExecOnlyAdvert(0));
      fake::pushPacket(fake::makeResetComplete(0));
      fake::pushPacket(fake::makeSensorhubAdvert(1));
      fake::pushPacket(fake::makeUnsolicitedInit(0));
    }
  };
  fake::gTxLog.clear();
  fake::gSawSetupDelayBeforeFirstByte = true;
  CHECK(dog1::imuhw::begin(2), "begin() must recover from startup-drain & reversed ResetComplete/Advert order");
  CHECK(bootAttempt == 2, "begin() should have retried via hardware reset on drained boot burst");
  CHECK(fake::gLastSpiHz == 3000000u, "SPI must run at 3 MHz");
  CHECK(fake::gLastSpiMode == SPI_MODE3, "SPI must use MODE3");
  CHECK(fake::sawSetFeature(0x08), "must enable SH2_GAME_ROTATION_VECTOR (0x08)");
  CHECK(fake::gSawSetupDelayBeforeFirstByte, "NEON-2: must wait t_cssu >= 100 ns after CS LOW before SPI.transfer()");

  // 3. Idle INT == HIGH: poll() must do 0 SPI transfers and 0 delay() calls.
  fake::gOnHardwareReset = nullptr;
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

  // 4b. OPUS-R18-2: Nonzero-yaw + dual-axis roll/pitch ZYX quaternion fixtures.
  // Swapping ANY variable in either cross-term of imu_hw.cpp:397-398 (e.g. dqy*dqz -> dqx*dqz or
  // dqz*dqx -> dqz*dqy) under-reports a 47.85 deg 3D tilt as ~35-40 deg (< 45 deg TILT_FAULT_DEG).
  {
    constexpr float kDegToRad = 0.017453292519943295f;
    struct ZyxCase {
      float yaw_deg;
      float pitch_deg;
      float roll_deg;
      bool want_tilt_fault;
    };
    const ZyxCase cases[] = {
        {60.0f, 35.0f, 35.0f, true},    // true 3D tilt = 47.855 deg (> 45 deg fault)
        {90.0f, 35.0f, 35.0f, true},    // true 3D tilt = 47.855 deg (> 45 deg fault)
        {60.0f, 30.0f, 30.0f, false},   // true 3D tilt = 41.410 deg
        {-120.0f, -25.0f, 35.0f, false},// asymmetric signs on yaw/pitch/roll; true 3D tilt = 42.064 deg
        {45.0f, 20.0f, 0.0f, false},    // single-axis tilt with nonzero yaw; true 3D tilt = 20.000 deg
    };
    uint8_t zyxSeq = 40u;
    for (const auto& tc : cases) {
      fake::gDelayCalls = 0;
      fake::pushPacket(fake::makeGameRvZyx(zyxSeq++, tc.yaw_deg, tc.pitch_deg, tc.roll_deg));
      CHECK(dog1::imuhw::poll(roll, pitch), "OPUS-R18-2: poll must return true on nonzero-yaw GRV packet");
      CHECK(fake::gDelayCalls == 0, "OPUS-R18-2: poll must never call delay()");
      const float expRoll = tc.roll_deg * kDegToRad;
      const float expPitch = tc.pitch_deg * kDegToRad;
      const float expTilt = std::acos(std::cos(expRoll) * std::cos(expPitch));
      const float gotTilt = dog1::bodyTiltRad(true, roll, pitch);
      CHECK(std::fabs(roll - expRoll) < 1e-3f, "OPUS-R18-2: nonzero-yaw roll mismatch");
      CHECK(std::fabs(pitch - expPitch) < 1e-3f, "OPUS-R18-2: nonzero-yaw pitch mismatch");
      CHECK(std::fabs(gotTilt - expTilt) < 1e-3f, "OPUS-R18-2: nonzero-yaw 3D bodyTiltRad mismatch");
      const bool gotFault = gotTilt > (dog1::param::TILT_FAULT_DEG * kDegToRad);
      CHECK(gotFault == tc.want_tilt_fault, "OPUS-R18-2: 3D tilt fault classification mismatch");
    }
  }

  // 5. NEON-2 & OPUS-1 (CRITICAL): Realistic single-tick mid-run reset burst [Advert, ResetComplete, UnsolicitedInit].
  // Must send SetFeature(0x08) immediately during the same poll() tick (while INT is still LOW) with 0 delay() calls,
  // and decode subsequent Game Rotation Vector packets cleanly!
  fake::gTxLog.clear();
  fake::gRxQueue.clear();
  fake::gDelayCalls = 0;
  fake::gRstLowPulses = 0;
  fake::gRstDr = HIGH;  // Re-poison latch before mid-run async RST (NEON-R11-1 / CARBON-R11-1)
  fake::pushPacket(fake::makeAdvert(1));
  fake::pushPacket(fake::makeResetComplete(1));
  fake::pushPacket(fake::makeUnsolicitedInit(1));
  CHECK(!dog1::imuhw::poll(roll, pitch), "reset burst tick itself has no GRV sample");
  CHECK(fake::gDelayCalls == 0, "mid-run reset burst recovery must never call delay()");
  CHECK(fake::sawSetFeature(0x08), "NEON-2/OPUS-1: single-tick [Advert, ResetComplete, UnsolicitedInit] burst MUST send SetFeature(0x08)");
  // Queue a GRV sample to confirm recovery & clear gNeedReenable.
  const float wantPitch = -0.15f;
  fake::pushPacket(fake::makeGameRv(2, 0.0f, std::sin(wantPitch / 2.0f), 0.0f, std::cos(wantPitch / 2.0f)));
  CHECK(dog1::imuhw::poll(roll, pitch), "GRV sample after mid-run reset must decode");
  CHECK(std::fabs(pitch - wantPitch) < 1e-3f && std::fabs(roll) < 1e-3f, "post-reset pitch/roll mismatch");
  // Now idle for 200 ms: since GRV confirmed re-enable, zero RST pulses should happen.
  for (int t = 0; t < 200; ++t) {
    fake::gMicros += 1000;
    CHECK(!dog1::imuhw::poll(roll, pitch), "idle tick must return false");
  }
  CHECK(fake::gRstLowPulses == 0u, "confirmed re-enable must not spuriously pulse kImuRst");

  // 6. NEON-2, OPUS-1 & NEON-R2-1: Drained mid-run reset ([Advert, ResetComplete] only, INT goes HIGH immediately!)
  // followed by realistic staggered BNO086 post-RST boot timing: 90 ms boot -> Advert, then 10 ms idle gap ->
  // [ResetComplete, UnsolicitedInit]. Must recover cleanly with EXACTLY 1 RST pulse (zero boot-looping!),
  // 0 delay() calls, sawSetFeature(0x08), and valid post-recovery GRV decoding.
  fake::gTxLog.clear();
  fake::gRxQueue.clear();
  fake::gScheduledRx.clear();
  fake::gDelayCalls = 0;
  fake::gRstLowPulses = 0;
  fake::gRstDr = HIGH;  // Re-poison latch before mid-run async RST (NEON-R11-1 / CARBON-R11-1)
  fake::gOnHardwareReset = []() {
    fake::schedulePacket(90000u, fake::makeAdvert(3));
    fake::schedulePacket(100000u, fake::makeResetComplete(3));
    fake::schedulePacket(100000u, fake::makeUnsolicitedInit(3));
  };
  fake::pushPacket(fake::makeAdvert(2));
  fake::pushPacket(fake::makeResetComplete(2));
  CHECK(!dog1::imuhw::poll(roll, pitch), "2-packet reset burst has no GRV sample");
  CHECK(fake::gIntLevel == HIGH, "2-packet burst leaves INT HIGH");
  for (int t = 0; t < 250 && !fake::sawSetFeature(0x08); ++t) {
    fake::advanceTick(1000u);
    (void)dog1::imuhw::poll(roll, pitch);
  }
  CHECK(fake::gDelayCalls == 0, "async RST recovery must never call delay()");
  CHECK(fake::gRstLowPulses == 1u, "NEON-R2-1: staggered Advert->ResetComplete must recover in 1 RST pulse (no boot-loop)");
  CHECK(fake::sawSetFeature(0x08), "NEON-R2-1: async RST recovery must send SetFeature(0x08) after staggered boot");
  // Confirm GetFeatureResp(0x08) clears gNeedReenable even before the first GRV sample.
  fake::pushPacket(fake::makeGetFeatureResp(4, 0x08, 2000u));
  (void)dog1::imuhw::poll(roll, pitch);
  for (int t = 0; t < 100; ++t) {
    fake::advanceTick(1000u);
    (void)dog1::imuhw::poll(roll, pitch);
  }
  CHECK(fake::gRstLowPulses == 1u, "GetFeatureResp(0x08) must clear re-enable pending state");

  // 6b. NEON-R2-1: 3-way staggered post-RST boot (Advert @ +90 ms, ResetComplete alone @ +92 ms (1 idle tick gap),
  // UnsolicitedInit @ +97 ms) AND wide Advert->ResetComplete gap (150 ms, covering sh2.c ADVERT_TIMEOUT_US = 200 ms)
  // must both recover with exactly 1 RST pulse and valid GRV decoding.
  fake::gTxLog.clear();
  fake::gRxQueue.clear();
  fake::gScheduledRx.clear();
  fake::gDelayCalls = 0;
  fake::gRstLowPulses = 0;
  fake::gRstDr = HIGH;  // Re-poison latch before mid-run async RST (NEON-R11-1 / CARBON-R11-1)
  fake::gOnHardwareReset = []() {
    fake::schedulePacket(90000u, fake::makeAdvert(8));
    fake::schedulePacket(92000u, fake::makeResetComplete(8));
    fake::schedulePacket(97000u, fake::makeUnsolicitedInit(8));
  };
  fake::pushPacket(fake::makeAdvert(7));
  fake::pushPacket(fake::makeResetComplete(7));
  (void)dog1::imuhw::poll(roll, pitch);
  for (int t = 0; t < 250 && !fake::sawSetFeature(0x08); ++t) {
    fake::advanceTick(1000u);
    (void)dog1::imuhw::poll(roll, pitch);
  }
  CHECK(fake::gDelayCalls == 0, "3-way staggered recovery must never call delay()");
  CHECK(fake::gRstLowPulses == 1u, "NEON-R2-1: 1-idle-tick Advert->ResetComplete gap must not boot-loop");
  CHECK(fake::sawSetFeature(0x08), "NEON-R2-1: 3-way staggered boot must send SetFeature(0x08)");
  fake::pushPacket(fake::makeGameRv(9, std::sin(wantRoll / 2.0f), 0.0f, 0.0f, std::cos(wantRoll / 2.0f)));
  CHECK(dog1::imuhw::poll(roll, pitch), "GRV after staggered RST recovery must decode");
  CHECK(std::fabs(roll - wantRoll) < 1e-3f && std::fabs(pitch) < 1e-3f, "staggered recovery roll/pitch mismatch");

  // 6c. NEON-R2-1: Wide Advert->ResetComplete gap (150 ms > kReenableGraceUs = 25 ms, within ADVERT_TIMEOUT_US = 200 ms).
  fake::gTxLog.clear();
  fake::gRxQueue.clear();
  fake::gScheduledRx.clear();
  fake::gDelayCalls = 0;
  fake::gRstLowPulses = 0;
  fake::gRstDr = HIGH;  // Re-poison latch before mid-run async RST (NEON-R11-1 / CARBON-R11-1)
  fake::gOnHardwareReset = []() {
    fake::schedulePacket(90000u, fake::makeAdvert(14));
    fake::schedulePacket(240000u, fake::makeResetComplete(14));
    fake::schedulePacket(240000u, fake::makeUnsolicitedInit(14));
  };
  fake::pushPacket(fake::makeAdvert(13));
  fake::pushPacket(fake::makeResetComplete(13));
  (void)dog1::imuhw::poll(roll, pitch);
  for (int t = 0; t < 450 && !fake::sawSetFeature(0x08); ++t) {
    fake::advanceTick(1000u);
    (void)dog1::imuhw::poll(roll, pitch);
  }
  CHECK(fake::gDelayCalls == 0, "wide-gap staggered recovery must never call delay()");
  CHECK(fake::gRstLowPulses == 1u, "NEON-R2-1: 150 ms Advert->ResetComplete gap must not spuriously re-pulse RST");
  CHECK(fake::sawSetFeature(0x08), "NEON-R2-1: wide-gap staggered boot must send SetFeature(0x08)");
  fake::pushPacket(fake::makeGetFeatureResp(15, 0x08, 2000u));
  (void)dog1::imuhw::poll(roll, pitch);
  fake::pushPacket(fake::makeGameRv(16, std::sin(wantRoll / 2.0f), 0.0f, 0.0f, std::cos(wantRoll / 2.0f)));
  CHECK(dog1::imuhw::poll(roll, pitch), "wide-gap recovery GRV must decode");

  // 6d. OPUS-R3-1: Slow ResetComplete -> UnsolicitedInit gap (80 ms, matching begin() window)
  // must recover cleanly in 1 RST pulse without entering an 8 Hz reset loop.
  fake::gTxLog.clear();
  fake::gRxQueue.clear();
  fake::gScheduledRx.clear();
  fake::gDelayCalls = 0;
  fake::gRstLowPulses = 0;
  fake::gRstDr = HIGH;  // Re-poison latch before mid-run async RST (NEON-R11-1 / CARBON-R11-1)
  fake::gOnHardwareReset = []() {
    fake::schedulePacket(90000u, fake::makeAdvert(16));
    fake::schedulePacket(92000u, fake::makeResetComplete(16));
    fake::schedulePacket(172000u, fake::makeUnsolicitedInit(16));
  };
  fake::pushPacket(fake::makeAdvert(15));
  fake::pushPacket(fake::makeResetComplete(15));
  (void)dog1::imuhw::poll(roll, pitch);
  for (int t = 0; t < 450 && !fake::sawSetFeature(0x08); ++t) {
    fake::advanceTick(1000u);
    (void)dog1::imuhw::poll(roll, pitch);
  }
  CHECK(fake::gDelayCalls == 0, "OPUS-R3-1 80 ms gap must never call delay()");
  CHECK(fake::gRstLowPulses == 1u, "OPUS-R3-1: 80 ms ResetComplete->UnsolicitedInit gap must recover in 1 RST pulse");
  CHECK(fake::sawSetFeature(0x08), "OPUS-R3-1: 80 ms ResetComplete->UnsolicitedInit gap must send SetFeature(0x08)");
  fake::pushPacket(fake::makeGetFeatureResp(17, 0x08, 2000u));
  (void)dog1::imuhw::poll(roll, pitch);
  fake::pushPacket(fake::makeGameRv(18, std::sin(wantRoll / 2.0f), 0.0f, 0.0f, std::cos(wantRoll / 2.0f)));
  CHECK(dog1::imuhw::poll(roll, pitch), "80 ms gap recovery GRV must decode");

  // 6e. OPUS-R3-1: WaitBoot timeout (dead IMU for >250 ms) must re-arm gReenableWaitStartUs on Idle
  // entry rather than immediately pulsing RST a second time on the very next tick (imu_hw.cpp:328-330).
  fake::gTxLog.clear();
  fake::gRxQueue.clear();
  fake::gScheduledRx.clear();
  fake::gDelayCalls = 0;
  fake::gRstLowPulses = 0;
  fake::gRstDr = HIGH;  // Re-poison latch before mid-run async RST (NEON-R11-1 / CARBON-R11-1)
  fake::gOnHardwareReset = nullptr;
  fake::pushPacket(fake::makeAdvert(18));
  fake::pushPacket(fake::makeResetComplete(18));
  (void)dog1::imuhw::poll(roll, pitch);
  for (int t = 0; t < 420; ++t) {
    // 100 ms grace + 10 ms pulse + 250 ms WaitBoot = 360 ms -> Idle re-armed; +60 ms must still be 1 pulse!
    fake::advanceTick(1000u);
    (void)dog1::imuhw::poll(roll, pitch);
  }
  CHECK(fake::gRstLowPulses == 1u, "OPUS-R3-1: WaitBoot->Idle timeout must re-arm wait timer before re-pulsing RST");
  // Let recovery complete cleanly so subsequent tests start with a healthy IMU.
  fake::pushPacket(fake::makeAdvert(19));
  fake::pushPacket(fake::makeResetComplete(19));
  fake::pushPacket(fake::makeUnsolicitedInit(19));
  (void)dog1::imuhw::poll(roll, pitch);
  fake::pushPacket(fake::makeGetFeatureResp(20, 0x08, 2000u));
  (void)dog1::imuhw::poll(roll, pitch);
  fake::pushPacket(fake::makeGameRv(21, std::sin(wantRoll / 2.0f), 0.0f, 0.0f, std::cos(wantRoll / 2.0f)));
  CHECK(dog1::imuhw::poll(roll, pitch), "WaitBoot timeout recovery GRV must decode");

  // 7. OPUS-1: Unconfirmed SetFeature(0x08) (bus glitch dropped write, no GetFeatureResp / GRV arrives)
  // must re-trigger non-blocking RST recovery (with staggered boot) and re-send SetFeature(0x08).
  fake::gTxLog.clear();
  fake::gRxQueue.clear();
  fake::gScheduledRx.clear();
  fake::gDelayCalls = 0;
  fake::gRstLowPulses = 0;
  fake::gRstDr = HIGH;  // Re-poison latch before mid-run async RST (NEON-R11-1 / CARBON-R11-1)
  fake::gOnHardwareReset = []() {
    fake::schedulePacket(90000u, fake::makeAdvert(10));
    fake::schedulePacket(100000u, fake::makeResetComplete(10));
    fake::schedulePacket(100000u, fake::makeUnsolicitedInit(10));
  };
  fake::pushPacket(fake::makeAdvert(5));
  fake::pushPacket(fake::makeResetComplete(5));
  fake::pushPacket(fake::makeUnsolicitedInit(5));
  (void)dog1::imuhw::poll(roll, pitch);
  CHECK(fake::countSetFeature(0x08) == 1u, "first SetFeature sent immediately");
  for (int t = 0; t < 300 && fake::countSetFeature(0x08) < 2u; ++t) {
    fake::advanceTick(1000u);
    (void)dog1::imuhw::poll(roll, pitch);
  }
  CHECK(fake::gDelayCalls == 0, "unconfirmed re-enable retry must never call delay()");
  CHECK(fake::gRstLowPulses == 1u, "unconfirmed SetFeature must recover in 1 RST pulse");
  CHECK(fake::countSetFeature(0x08) >= 2u, "unconfirmed SetFeature must retry via async RST");
  fake::pushPacket(fake::makeGameRv(6, std::sin(wantRoll / 2.0f), 0.0f, 0.0f, std::cos(wantRoll / 2.0f)));
  CHECK(dog1::imuhw::poll(roll, pitch), "GRV after unconfirmed retry must decode");

  // 7b. NEON-R2-1: Unconfirmed SetFeature(0x08) followed by wedged INT == LOW (SPI framing desync returning 0xFFFF)
  // must STILL hit kConfirmTimeoutUs and pulse kImuRst to un-wedge and recover cleanly!
  fake::gTxLog.clear();
  fake::gRxQueue.clear();
  fake::gScheduledRx.clear();
  fake::gDelayCalls = 0;
  fake::gRstLowPulses = 0;
  fake::gRstDr = HIGH;  // Re-poison latch before mid-run async RST (NEON-R11-1 / CARBON-R11-1)
  fake::gOnHardwareReset = []() {
    fake::gStuckLowJunk = false;
    fake::schedulePacket(90000u, fake::makeAdvert(12));
    fake::schedulePacket(100000u, fake::makeResetComplete(12));
    fake::schedulePacket(100000u, fake::makeUnsolicitedInit(12));
  };
  fake::pushPacket(fake::makeAdvert(11));
  fake::pushPacket(fake::makeResetComplete(11));
  fake::pushPacket(fake::makeUnsolicitedInit(11));
  (void)dog1::imuhw::poll(roll, pitch);
  CHECK(fake::countSetFeature(0x08) == 1u, "first SetFeature sent before INT wedged LOW");
  fake::gStuckLowJunk = true;
  for (int t = 0; t < 300 && fake::countSetFeature(0x08) < 2u; ++t) {
    fake::advanceTick(1000u);
    (void)dog1::imuhw::poll(roll, pitch);
  }
  fake::gStuckLowJunk = false;
  CHECK(fake::gDelayCalls == 0, "wedged INT LOW recovery must never call delay()");
  CHECK(fake::gRstLowPulses == 1u, "NEON-R2-1: wedged INT LOW after unconfirmed SetFeature must pulse kImuRst");
  CHECK(fake::countSetFeature(0x08) >= 2u, "NEON-R2-1: wedged INT LOW must re-send SetFeature(0x08) after RST");
  fake::pushPacket(fake::makeGameRv(13, 0.0f, std::sin(wantPitch / 2.0f), 0.0f, std::cos(wantPitch / 2.0f)));
  CHECK(dog1::imuhw::poll(roll, pitch), "GRV after wedged INT LOW recovery must decode");
  CHECK(std::fabs(pitch - wantPitch) < 1e-3f && std::fabs(roll) < 1e-3f, "wedged recovery pitch/roll mismatch");

  // 7c. OPUS-R18-2 (I4): GET_FEATURE_RESP for sensor 0x08 with reportInterval_us == 0 (disabled)
  // must NOT clear gNeedReenable; confirmation timeout (50 ms, well under the 500 ms hang watchdog)
  // must still pulse kImuRst and recover GRV cleanly.
  fake::gTxLog.clear();
  fake::gRxQueue.clear();
  fake::gScheduledRx.clear();
  fake::gDelayCalls = 0;
  fake::gRstLowPulses = 0;
  fake::gRstDr = HIGH;
  fake::gOnHardwareReset = []() {
    fake::schedulePacket(90000u, fake::makeAdvert(26));
    fake::schedulePacket(100000u, fake::makeResetComplete(26));
    fake::schedulePacket(100000u, fake::makeUnsolicitedInit(26));
  };
  fake::pushPacket(fake::makeAdvert(25));
  fake::pushPacket(fake::makeResetComplete(25));
  fake::pushPacket(fake::makeUnsolicitedInit(25));
  (void)dog1::imuhw::poll(roll, pitch);
  CHECK(fake::countSetFeature(0x08) == 1u, "I4: initial SetFeature(0x08) must be sent");
  fake::pushPacket(fake::makeGetFeatureResp(25, 0x08, 0u));
  CHECK(!dog1::imuhw::poll(roll, pitch), "I4: GetFeatureResp(0) is not a GRV sample");
  // Must pulse RST via kConfirmTimeoutUs (50 ms) within 80 ms (strictly before 500 ms hang watchdog).
  for (int t = 0; t < 80 && fake::gRstLowPulses == 0u; ++t) {
    fake::advanceTick(1000u);
    (void)dog1::imuhw::poll(roll, pitch);
  }
  CHECK(fake::gRstLowPulses == 1u, "OPUS-R18-2 (I4): GetFeatureResp with reportInterval_us == 0 must NOT confirm re-enable");
  for (int t = 0; t < 200 && fake::countSetFeature(0x08) < 2u; ++t) {
    fake::advanceTick(1000u);
    (void)dog1::imuhw::poll(roll, pitch);
  }
  CHECK(fake::countSetFeature(0x08) >= 2u, "OPUS-R18-2 (I4): must re-send SetFeature(0x08) after RST");
  CHECK(fake::gDelayCalls == 0u, "OPUS-R18-2 (I4): recovery must never call delay()");
  fake::pushPacket(fake::makeGameRv(27, std::sin(wantRoll / 2.0f), 0.0f, 0.0f, std::cos(wantRoll / 2.0f)));
  CHECK(dog1::imuhw::poll(roll, pitch), "OPUS-R18-2 (I4): GRV after recovery must decode");

  // 8. Mid-run reset followed by permanent disconnect (INT stays HIGH, RST gets no response): 0 delays, no hang.
  fake::gOnHardwareReset = nullptr;
  fake::gTxLog.clear();
  fake::gRxQueue.clear();
  fake::gDelayCalls = 0;
  fake::pushPacket(fake::makeResetComplete(7));
  CHECK(!dog1::imuhw::poll(roll, pitch), "reset+disconnect tick 1 must return false");
  for (int t = 0; t < 50; ++t) {
    fake::gMicros += 1000;
    CHECK(!dog1::imuhw::poll(roll, pitch), "disconnected IMU must return false immediately");
  }
  CHECK(fake::gDelayCalls == 0, "reset+disconnect must never block or call delay()");

  // 9. INT stuck LOW with garbage 0xFF on MISO: bounded work, 0 delays.
  fake::gStuckLowJunk = true;
  fake::gSpiTxCount = 0;
  fake::gDelayCalls = 0;
  CHECK(!dog1::imuhw::poll(roll, pitch), "junk 0xFFFF must not report valid sample");
  CHECK(fake::gDelayCalls == 0, "junk INT LOW must never call delay()");
  CHECK(fake::gSpiTxCount <= 4u, "poll work must be strictly bounded per tick");
  CHECK(fake::gSawSetupDelayBeforeFirstByte, "every SPI transfer must observe t_cssu setup delay");

  // 10. CARBON-1: poll() after a failed begin() (gSh2Open == false) with INT == LOW must return false
  // immediately without touching SPI or dereferencing a NULL sh2/shtp instance.
  fake::gStuckLowJunk = false;
  fake::gOnHardwareReset = nullptr;
  fake::gRxQueue.clear();
  fake::gScheduledRx.clear();
  CHECK(!dog1::imuhw::begin(2u), "begin() without IMU must fail cleanly");
  fake::gIntLevel = LOW;
  fake::gSpiTxCount = 0;
  fake::gDelayCalls = 0;
  CHECK(!dog1::imuhw::poll(roll, pitch), "CARBON-1: poll() after failed begin() must return false");
  CHECK(fake::gSpiTxCount == 0u, "CARBON-1: poll() when closed must not issue SPI transactions");
  CHECK(fake::gDelayCalls == 0, "CARBON-1: poll() when closed must never call delay()");

  // 11a. OPUS-R5-1: Dropped boot SetFeature(0x08) (wire glitch during setup(), never confirmed by
  // GetFeatureResp or GRV) must trigger non-blocking async RST recovery and deliver valid GRV
  // within 100 ms with 0 delay() calls (no permanent ImuStale lockup until power cycle).
  static int opusr5RstCount = 0;
  static int opusr5SfSeen = 0;
  static uint8_t opusr5GrvSeq = 100u;
  opusr5RstCount = 0;
  opusr5SfSeen = 0;
  opusr5GrvSeq = 100u;
  fake::gStuckLowJunk = false;
  fake::gRxQueue.clear();
  fake::gScheduledRx.clear();
  fake::gTxLog.clear();
  fake::gOnHardwareReset = []() {
    ++opusr5RstCount;
    const uint8_t seq = static_cast<uint8_t>(20u + opusr5RstCount);
    if (opusr5RstCount == 1) {
      fake::pushPacket(fake::makeAdvert(seq));
      fake::pushPacket(fake::makeResetComplete(seq));
      fake::pushPacket(fake::makeUnsolicitedInit(seq));
    } else {
      fake::schedulePacket(5000u, fake::makeAdvert(seq));
      fake::schedulePacket(5000u, fake::makeResetComplete(seq));
      fake::schedulePacket(5000u, fake::makeUnsolicitedInit(seq));
    }
  };
  fake::gOnTxPacket = [](const std::vector<uint8_t>& tx) {
    if (tx.size() >= 6 && tx[2] == 2 && tx[4] == 0xFD && tx[5] == 0x08) {
      ++opusr5SfSeen;
      if (opusr5SfSeen >= 2) {
        // First (boot) SetFeature is dropped; second (post-RST) is honoured and emits GRV.
        fake::schedulePacket(
            2000u, fake::makeGameRv(opusr5GrvSeq++, std::sin(0.2f / 2.0f), 0.0f, 0.0f, std::cos(0.2f / 2.0f)));
      }
    }
  };
  CHECK(dog1::imuhw::begin(2u), "OPUS-R5-1(a): begin() should succeed after clocking out SetFeature(0x08)");
  CHECK(fake::countSetFeature(0x08) == 1u, "OPUS-R5-1(a): begin() must send initial SetFeature(0x08)");
  fake::gDelayCalls = 0;
  fake::gRstLowPulses = 0;
  fake::gRstDr = HIGH;  // Re-poison latch before mid-run async RST (NEON-R11-1 / CARBON-R11-1)
  const uint32_t bootDropStartUs = fake::gMicros;
  bool recoveredGrv = false;
  roll = 0.0f;
  pitch = 0.0f;
  for (int t = 0; t < 100 && !recoveredGrv; ++t) {
    fake::advanceTick(1000u);
    if (dog1::imuhw::poll(roll, pitch)) recoveredGrv = true;
  }
  const uint32_t bootDropElapsedUs = fake::gMicros - bootDropStartUs;
  CHECK(recoveredGrv, "OPUS-R5-1(a): dropped boot SetFeature(0x08) must recover GRV within 100 ms");
  CHECK(bootDropElapsedUs <= 100000u, "OPUS-R5-1(a): boot recovery exceeded 100 ms");
  CHECK(fake::gDelayCalls == 0u, "OPUS-R5-1(a): boot recovery must never call delay()");
  CHECK(fake::gRstLowPulses == 1u, "OPUS-R5-1(a): dropped boot SetFeature must recover in exactly 1 RST pulse");
  CHECK(fake::countSetFeature(0x08) == 2u, "OPUS-R5-1(a): dropped boot SetFeature must re-issue SetFeature(0x08)");
  CHECK(std::fabs(roll - wantRoll) < 1e-3f && std::fabs(pitch) < 1e-3f, "OPUS-R5-1(a): recovered roll/pitch mismatch");
  // Once GRV confirms recovery, staying idle for 120 ms must trigger 0 additional RST pulses.
  for (int t = 0; t < 120; ++t) {
    fake::advanceTick(1000u);
    (void)dog1::imuhw::poll(roll, pitch);
  }
  CHECK(fake::gRstLowPulses == 1u, "OPUS-R5-1(a): post-recovery idle must not emit spurious RST pulses");

  // 11b. OPUS-R5-1: Honoured boot SetFeature(0x08) (GRV arrives promptly at +2 ms) must clear
  // boot confirmation cleanly with 0 RST pulses and 0 extra SetFeature writes.
  opusr5RstCount = 0;
  opusr5SfSeen = 0;
  fake::gRxQueue.clear();
  fake::gScheduledRx.clear();
  fake::gTxLog.clear();
  fake::gOnHardwareReset = []() {
    ++opusr5RstCount;
    fake::pushPacket(fake::makeAdvert(30));
    fake::pushPacket(fake::makeResetComplete(30));
    fake::pushPacket(fake::makeUnsolicitedInit(30));
  };
  fake::gOnTxPacket = [](const std::vector<uint8_t>& tx) {
    if (tx.size() >= 6 && tx[2] == 2 && tx[4] == 0xFD && tx[5] == 0x08) {
      ++opusr5SfSeen;
      fake::schedulePacket(
          2000u, fake::makeGameRv(opusr5GrvSeq++, 0.0f, std::sin(-0.15f / 2.0f), 0.0f, std::cos(-0.15f / 2.0f)));
    }
  };
  CHECK(dog1::imuhw::begin(2u), "OPUS-R5-1(b): begin() should succeed");
  fake::gDelayCalls = 0;
  fake::gRstLowPulses = 0;
  fake::gRstDr = HIGH;  // Re-poison latch before mid-run async RST (NEON-R11-1 / CARBON-R11-1)
  bool honouredGrv = false;
  roll = 0.0f;
  pitch = 0.0f;
  for (int t = 0; t < 200; ++t) {
    fake::advanceTick(1000u);
    if (dog1::imuhw::poll(roll, pitch)) honouredGrv = true;
  }
  CHECK(honouredGrv, "OPUS-R5-1(b): honoured boot SetFeature must deliver GRV");
  CHECK(std::fabs(pitch - wantPitch) < 1e-3f && std::fabs(roll) < 1e-3f, "OPUS-R5-1(b): roll/pitch mismatch");
  CHECK(fake::gRstLowPulses == 0u, "OPUS-R5-1(b): honoured boot SetFeature must emit 0 RST pulses");
  CHECK(fake::countSetFeature(0x08) == 1u, "OPUS-R5-1(b): honoured boot SetFeature must not re-send SetFeature");
  CHECK(fake::gDelayCalls == 0u, "OPUS-R5-1(b): honoured boot polling must never call delay()");
  CHECK(fake::gRstPushPullViolations == 0u,
        "NEON-R10-1: kImuRst must NEVER be configured push-pull OUTPUT or driven push-pull HIGH");
#if defined(TEENSYDUINO)
  CHECK(fake::gRstOpenDrainHighEntryGlitches == 0u,
        "NEON-R11-1 / CARBON-R11-1: digitalWriteFast(LOW) must pre-clear GPIO_DR before pinMode(OUTPUT_OPENDRAIN)");
#endif
  CHECK(fake::gRstMode == INPUT_PULLUP,
        "NEON-R10-1: idle kImuRst must stay released in INPUT_PULLUP so external grounding is safe");
  fake::gOnTxPacket = nullptr;
  fake::gOnHardwareReset = nullptr;

  // 12. OPUS-R18-3: Post-confirmation BNO086 hang recovery (INT HIGH, INT wedged LOW with 0xFFFF,
  // and zero-norm GRV spam): verifies (a) safe ImuStale faulting throughout the hang and recovery
  // until fresh confirmed GRV resumes, (b) bounded RST recovery cadence with backoff on prolonged
  // outage and 0 delay() calls, and (c) clean recovery + Supervisor re-arm without Teensy reboot!
  {
    constexpr float kDegToRad = 0.017453292519943295f;
    static uint8_t hangSeq = 150u;
    static bool hangAnswerRst = false;
    static bool hangEmitGetFeatureOnSf = false;
    static bool hangEmitGrvOnSf = false;
    hangSeq = 150u;
    hangAnswerRst = false;
    hangEmitGetFeatureOnSf = false;
    hangEmitGrvOnSf = false;

    fake::gStuckLowJunk = false;
    fake::gRxQueue.clear();
    fake::gScheduledRx.clear();
    fake::gTxLog.clear();
    fake::gOnTxPacket = [](const std::vector<uint8_t>& tx) {
      if (tx.size() >= 6 && tx[2] == 2 && tx[4] == 0xFD && tx[5] == 0x08) {
        if (hangEmitGetFeatureOnSf) {
          // Confirm GetFeatureResp first (must keep IMU stale until valid GRV arrives).
          fake::schedulePacket(2000u, fake::makeGetFeatureResp(hangSeq++, 0x08, 2000u));
        }
        if (hangEmitGrvOnSf) {
          fake::schedulePacket(hangEmitGetFeatureOnSf ? 7000u : 2000u,
                               fake::makeGameRvZyx(hangSeq++, 60.0f, 10.0f, -8.0f));
        }
      }
    };

    // Start from a healthy confirmed boot stream.
    hangAnswerRst = true;
    hangEmitGetFeatureOnSf = false;
    hangEmitGrvOnSf = false;
    // Initial begin() expects immediate boot packets on spihalOpen's RST release.
    fake::gOnHardwareReset = []() {
      const uint8_t s = hangSeq++;
      fake::pushPacket(fake::makeAdvert(s));
      fake::pushPacket(fake::makeResetComplete(s));
      fake::pushPacket(fake::makeUnsolicitedInit(s));
    };
    CHECK(dog1::imuhw::begin(2u), "OPUS-R18-3: begin() should succeed");
    // Switch hardware reset handler to post-boot async behavior.
    fake::gOnHardwareReset = []() {
      if (!hangAnswerRst) return;
      fake::gStuckLowJunk = false;
      const uint8_t s = hangSeq++;
      fake::schedulePacket(50000u, fake::makeAdvert(s));
      fake::schedulePacket(55000u, fake::makeResetComplete(s));
      fake::schedulePacket(60000u, fake::makeUnsolicitedInit(s));
    };

    dog1::Supervisor sup(dog1::param::COMMAND_TIMEOUT_MS, dog1::param::DRIVER_FEEDBACK_TIMEOUT_MS);
    sup.setMotionLimits(dog1::param::TILT_FAULT_DEG * kDegToRad, dog1::param::TILT_FAULT_MS,
                        dog1::param::FOLLOW_ERROR_MAX_RAD, dog1::param::FOLLOW_ERROR_MS,
                        dog1::param::FOLLOW_ERROR_WINDOW_MS);
    dog1::ImuFreshness imuTrack;
    float signedRoll = NAN, signedPitch = NAN;
    auto feedDriversAndTick = [&](bool enableCmd, bool clearFault) -> bool {
      const uint32_t ms = fake::gMillis;
      for (uint8_t n = 1; n <= dog1::kNodeCount; ++n) {
        sup.onHeartbeat(n, ms, 0u, dog1::kAxisClosedLoop);
        sup.onEncoder(n, ms);
      }
      sup.setArmPose(true, 0u);
      sup.onCommand(ms, enableCmd, false);
      if (clearFault) sup.requestClearFault(ms);
      float rawR = 0.0f, rawP = 0.0f;
      const bool ok = dog1::imuhw::poll(rawR, rawP);
      imuTrack.onPoll(ok, ms, rawR, rawP, 1.0f, 1.0f, signedRoll, signedPitch);
      const float tilt = dog1::bodyTiltRad(imuTrack.fresh(true, ms), signedRoll, signedPitch);
      sup.onMotion(ms, tilt, 0.0f, 0u);
      (void)sup.update(ms);
      return ok;
    };

    // Confirm stream with level GRV and arm Supervisor into Mode::Active.
    fake::pushPacket(fake::makeGameRvZyx(hangSeq++, 30.0f, 0.0f, 0.0f));
    CHECK(feedDriversAndTick(false, false), "OPUS-R18-3: initial confirmed GRV must decode");
    CHECK(imuTrack.fresh(true, fake::gMillis), "OPUS-R18-3: IMU must be fresh after initial GRV");
    fake::advanceTick(1000u);
    fake::pushPacket(fake::makeGameRvZyx(hangSeq++, 30.0f, 0.0f, 0.0f));
    CHECK(feedDriversAndTick(true, false), "OPUS-R18-3: arming tick GRV must decode");
    CHECK(sup.mode() == dog1::Mode::Active, "OPUS-R18-3: Supervisor must enter Active with healthy IMU");

    // 12a. Confirmed stream hangs silently with INT stuck HIGH.
    hangAnswerRst = false;
    hangEmitGrvOnSf = false;
    fake::gDelayCalls = 0;
    fake::gRstLowPulses = 0;
    fake::gRstDr = HIGH;
    fake::gTxLog.clear();

    // First 180 ticks (~198 ms < 500 ms hang threshold): 0 RST pulses, but IMU goes stale >= 50 ms.
    for (int t = 0; t < 180; ++t) {
      fake::advanceTick(1000u);
      CHECK(!feedDriversAndTick(true, false), "OPUS-R18-3(a): silent hang must return false");
    }
    CHECK(fake::gRstLowPulses == 0u, "OPUS-R18-3(a): no spurious RST pulse within 200 ms confirmed silence");
    CHECK(!imuTrack.fresh(true, fake::gMillis), "OPUS-R18-3(a): IMU must be marked stale after IMU_STALE_MS");

    // Continue hanging up to 1000 ms: Supervisor must fault ImuStale AND hang watchdog must pulse RST.
    for (int t = 0; t < 820; ++t) {
      fake::advanceTick(1000u);
      CHECK(!feedDriversAndTick(true, false), "OPUS-R18-3(a): hung IMU must stay false");
    }
    CHECK(sup.mode() == dog1::Mode::Fault && sup.fault() == dog1::FaultCode::ImuStale,
          "OPUS-R18-3(a): Supervisor must safely fault ImuStale during post-confirmation hang");
    CHECK(fake::gRstLowPulses >= 1u, "OPUS-R18-3(a): post-confirmation INT-HIGH hang must pulse kImuRst");

    // Prolonged 3.5 s dead outage: RST cadence must stay bounded via backoff (<= 5 pulses total, 0 delays).
    for (int t = 0; t < 3200; ++t) {
      fake::advanceTick(1000u);
      CHECK(!feedDriversAndTick(true, false), "OPUS-R18-3(a): dead IMU must stay false");
    }
    CHECK(fake::gRstLowPulses >= 2u && fake::gRstLowPulses <= 5u,
          "OPUS-R18-3(a): prolonged INT-HIGH hang must back off RST cadence (bounded retries)");
    CHECK(fake::gDelayCalls == 0u, "OPUS-R18-3(a): hang recovery must never call delay()");
    CHECK(sup.mode() == dog1::Mode::Fault && sup.fault() == dog1::FaultCode::ImuStale,
          "OPUS-R18-3(a): must remain safely faulted while sensor stays dead");

    // Now the BNO086 answers the next backed-off RST pulse without any Teensy reboot (no begin()!).
    const size_t sfBeforeRecoverA = fake::countSetFeature(0x08);
    hangAnswerRst = true;
    hangEmitGetFeatureOnSf = true;
    hangEmitGrvOnSf = true;
    bool recoveredA = false;
    bool sawStaleAfterSfA = false;
    for (int t = 0; t < 2600 && !recoveredA; ++t) {
      fake::advanceTick(1000u);
      const bool ok = feedDriversAndTick(false, false);
      if (!ok && fake::countSetFeature(0x08) > sfBeforeRecoverA) {
        CHECK(!imuTrack.fresh(true, fake::gMillis),
              "OPUS-R18-3(a): IMU must stay stale after SetFeature/GetFeatureResp until fresh GRV arrives");
        sawStaleAfterSfA = true;
      }
      if (ok) recoveredA = true;
    }
    CHECK(recoveredA, "OPUS-R18-3(a): must recover valid GRV without Teensy reboot once sensor answers RST");
    CHECK(sawStaleAfterSfA, "OPUS-R18-3(a): must stay stale between SetFeature and first fresh GRV");
    CHECK(fake::countSetFeature(0x08) > sfBeforeRecoverA, "OPUS-R18-3(a): must re-send SetFeature(0x08)");
    CHECK(fake::gDelayCalls == 0u, "OPUS-R18-3(a): recovery must never call delay()");
    CHECK(std::fabs(signedRoll - (-8.0f * kDegToRad)) < 1e-3f && std::fabs(signedPitch - (10.0f * kDegToRad)) < 1e-3f,
          "OPUS-R18-3(a): recovered nonzero-yaw roll/pitch mismatch");
    CHECK(imuTrack.fresh(true, fake::gMillis), "OPUS-R18-3(a): IMU must become fresh on recovered GRV");

    // Operator clears Fault -> Idle -> post-clear beats -> re-arms Active cleanly without Teensy reboot!
    CHECK(sup.mode() == dog1::Mode::Fault, "OPUS-R18-3(a): Fault stays latched until explicit Clear fault");
    fake::advanceTick(1000u);
    fake::pushPacket(fake::makeGameRvZyx(hangSeq++, 60.0f, 0.0f, 0.0f));
    CHECK(feedDriversAndTick(false, true), "OPUS-R18-3(a): level GRV during clear");
    CHECK(sup.mode() == dog1::Mode::Idle, "OPUS-R18-3(a): Clear fault must transition Fault -> Idle");
    for (int t = 0; t < 20; ++t) {
      fake::advanceTick(1000u);
      fake::pushPacket(fake::makeGameRvZyx(hangSeq++, 60.0f, 0.0f, 0.0f));
      CHECK(feedDriversAndTick(false, false), "OPUS-R18-3(a): steady GRV while waiting post-clear beats");
    }
    fake::advanceTick(1000u);
    fake::pushPacket(fake::makeGameRvZyx(hangSeq++, 60.0f, 0.0f, 0.0f));
    CHECK(feedDriversAndTick(true, false), "OPUS-R18-3(a): GRV on re-arm tick");
    CHECK(sup.mode() == dog1::Mode::Active && sup.fault() == dog1::FaultCode::None,
          "OPUS-R18-3(a): Supervisor must re-arm Active after IMU hang recovery without Teensy reboot");

    // 12b. Confirmed stream hangs with INT wedged LOW returning 0xFFFF junk frames.
    hangAnswerRst = false;
    hangEmitGetFeatureOnSf = false;
    hangEmitGrvOnSf = false;
    fake::gDelayCalls = 0;
    fake::gRstLowPulses = 0;
    fake::gRstDr = HIGH;
    fake::gStuckLowJunk = true;
    for (int t = 0; t < 3200; ++t) {
      fake::advanceTick(1000u);
      fake::gSpiTxCount = 0;
      CHECK(!feedDriversAndTick(true, false), "OPUS-R18-3(b): wedged INT-LOW 0xFFFF must return false");
      CHECK(fake::gSpiTxCount <= 4u, "OPUS-R18-3(b): SPI work per tick must stay strictly bounded");
    }
    CHECK(sup.mode() == dog1::Mode::Fault && sup.fault() == dog1::FaultCode::ImuStale,
          "OPUS-R18-3(b): Supervisor must fault ImuStale during wedged INT-LOW hang");
    CHECK(fake::gRstLowPulses >= 1u && fake::gRstLowPulses <= 5u,
          "OPUS-R18-3(b): wedged INT-LOW hang must trigger bounded RST recovery with backoff");
    CHECK(fake::gDelayCalls == 0u, "OPUS-R18-3(b): wedged INT-LOW hang must never call delay()");

    // Sensor answers the next backed-off RST pulse and un-wedges INT LOW cleanly.
    const size_t sfBeforeRecoverB = fake::countSetFeature(0x08);
    hangAnswerRst = true;
    hangEmitGetFeatureOnSf = true;
    hangEmitGrvOnSf = true;
    bool recoveredB = false;
    for (int t = 0; t < 2600 && !recoveredB; ++t) {
      fake::advanceTick(1000u);
      if (feedDriversAndTick(false, false)) recoveredB = true;
    }
    fake::gStuckLowJunk = false;
    CHECK(recoveredB, "OPUS-R18-3(b): must recover valid GRV after wedged INT-LOW hang");
    CHECK(fake::countSetFeature(0x08) > sfBeforeRecoverB, "OPUS-R18-3(b): must re-send SetFeature(0x08)");
    CHECK(fake::gDelayCalls == 0u, "OPUS-R18-3(b): wedged INT-LOW recovery must never call delay()");
    CHECK(imuTrack.fresh(true, fake::gMillis), "OPUS-R18-3(b): IMU must become fresh on recovered GRV");

    // 12c. Corrupt zero-norm GRV packets after confirmation must NOT mask hang or refresh freshness.
    hangAnswerRst = false;
    hangEmitGetFeatureOnSf = false;
    hangEmitGrvOnSf = false;
    fake::gDelayCalls = 0;
    fake::gRstLowPulses = 0;
    fake::gRstDr = HIGH;
    for (int t = 0; t < 650; ++t) {
      fake::advanceTick(1000u);
      fake::pushPacket(fake::makeGameRv(hangSeq++, 0.0f, 0.0f, 0.0f, 0.0f));
      CHECK(!feedDriversAndTick(false, false), "OPUS-R18-3(c): zero-norm GRV must be rejected");
    }
    CHECK(!imuTrack.fresh(true, fake::gMillis), "OPUS-R18-3(c): zero-norm GRV must not keep IMU fresh");
    CHECK(fake::gRstLowPulses >= 1u, "OPUS-R18-3(c): zero-norm GRV spam must still trigger hang RST recovery");
    CHECK(fake::gDelayCalls == 0u, "OPUS-R18-3(c): zero-norm hang recovery must never call delay()");

    // Verify clean recovery after zero-norm spam too.
    hangAnswerRst = true;
    hangEmitGetFeatureOnSf = true;
    hangEmitGrvOnSf = true;
    bool recoveredC = false;
    for (int t = 0; t < 600 && !recoveredC; ++t) {
      fake::advanceTick(1000u);
      if (feedDriversAndTick(false, false)) recoveredC = true;
    }
    CHECK(recoveredC, "OPUS-R18-3(c): must recover cleanly after zero-norm hang");

    // 12d. OPUS-R19-1 (I8): Continuous 1.5 s healthy confirmed GRV stream (3x kHangTimeoutUs)
    // must keep Supervisor Active with 0 RST pulses and 0 delays, pinning gLastConfirmedUs refresh.
    hangAnswerRst = false;
    hangEmitGetFeatureOnSf = false;
    hangEmitGrvOnSf = false;
    fake::advanceTick(1000u);
    fake::pushPacket(fake::makeGameRvZyx(hangSeq++, 60.0f, 0.0f, 0.0f));
    CHECK(feedDriversAndTick(false, true), "OPUS-R19-1(I8): level GRV during clear");
    CHECK(sup.mode() == dog1::Mode::Idle, "OPUS-R19-1(I8): Clear fault must transition Fault -> Idle");
    for (int t = 0; t < 20; ++t) {
      fake::advanceTick(1000u);
      fake::pushPacket(fake::makeGameRvZyx(hangSeq++, 60.0f, 0.0f, 0.0f));
      CHECK(feedDriversAndTick(false, false), "OPUS-R19-1(I8): steady GRV while waiting post-clear beats");
    }
    fake::advanceTick(1000u);
    fake::pushPacket(fake::makeGameRvZyx(hangSeq++, 60.0f, 0.0f, 0.0f));
    CHECK(feedDriversAndTick(true, false), "OPUS-R19-1(I8): GRV on re-arm tick");
    CHECK(sup.mode() == dog1::Mode::Active && sup.fault() == dog1::FaultCode::None,
          "OPUS-R19-1(I8): Supervisor must be Active before 1.5 s healthy stream");

    fake::gDelayCalls = 0;
    const uint32_t rstBeforeHealthy = fake::gRstLowPulses;
    uint32_t healthyOkSamples = 0;
    for (int t = 0; t < 1500; ++t) {
      fake::advanceTick(1000u);
      const bool sampleTick = (t % 2) == 0;
      if (sampleTick) {
        fake::pushPacket(fake::makeGameRvZyx(hangSeq++, 60.0f, 0.0f, 0.0f));
      }
      const bool ok = feedDriversAndTick(true, false);
      if (sampleTick) {
        CHECK(ok, "OPUS-R19-1(I8): healthy confirmed GRV sample tick must decode");
        ++healthyOkSamples;
      } else {
        CHECK(!ok, "OPUS-R19-1(I8): inter-sample INT-HIGH tick must return false");
      }
      CHECK(sup.mode() == dog1::Mode::Active && sup.fault() == dog1::FaultCode::None,
            "OPUS-R19-1(I8): Supervisor must stay Active throughout 1.5 s healthy GRV stream");
    }
    CHECK(healthyOkSamples == 750u, "OPUS-R19-1(I8): expected 750 healthy GRV samples in 1.5 s");
    CHECK(fake::gRstLowPulses == rstBeforeHealthy,
          "OPUS-R19-1(I8): healthy confirmed stream must never pulse kImuRst");
    CHECK(fake::gDelayCalls == 0u, "OPUS-R19-1(I8): healthy stream must never call delay()");

    // 12e. NEON-R19-1: Degraded BNO086 that answers SetFeature with SH2_GET_FEATURE_RESP(>0)
    // and then emits either (A) zero-norm GRV packets (INT LOW path) or (B) silence (INT HIGH path)
    // over 10 s must stay fail-closed ImuStale AND back off to kSlowRetryTimeoutUs (2 s) after
    // kMaxFastResetAttempts (3) pulses (<= 7 pulses total in 10 s, NOT 17-20!).
    for (int mode = 0; mode < 2; ++mode) {
      const bool emitZeroNorm = (mode == 0);
      hangAnswerRst = true;
      hangEmitGetFeatureOnSf = true;
      hangEmitGrvOnSf = false;
      fake::gDelayCalls = 0;
      fake::gRstDr = HIGH;
      std::vector<uint32_t> pulseTimesUs;
      uint32_t lastRstCount = fake::gRstLowPulses;
      uint32_t validPolls = 0;
      const uint32_t startUs = fake::gMicros;
      while (static_cast<uint32_t>(fake::gMicros - startUs) < 10000000u) {
        fake::advanceTick(1000u);
        if (emitZeroNorm && fake::gRstLevel == HIGH && fake::gRxQueue.empty() && fake::gScheduledRx.empty()) {
          fake::pushPacket(fake::makeGameRv(hangSeq++, 0.0f, 0.0f, 0.0f, 0.0f));
        }
        if (feedDriversAndTick(true, false)) ++validPolls;
        if (fake::gRstLowPulses != lastRstCount) {
          pulseTimesUs.push_back(fake::gMicros);
          lastRstCount = fake::gRstLowPulses;
        }
      }
      CHECK(validPolls == 0u, "NEON-R19-1: degraded BNO086 must never report a valid GRV sample");
      CHECK(sup.mode() == dog1::Mode::Fault && sup.fault() == dog1::FaultCode::ImuStale,
            "NEON-R19-1: degraded BNO086 must remain fail-closed in Fault::ImuStale");
      CHECK(pulseTimesUs.size() >= 4u && pulseTimesUs.size() <= 7u,
            "NEON-R19-1: GetFeatureResp + zero-norm/silent GRV over 10 s must back off to <= 7 RST pulses");
      CHECK(static_cast<uint32_t>(pulseTimesUs[1] - pulseTimesUs[0]) < 1000000u &&
                static_cast<uint32_t>(pulseTimesUs[2] - pulseTimesUs[1]) < 1000000u,
            "NEON-R19-1: first 3 unrecovered attempts must run at fast ~500 ms cadence");
      for (size_t i = 3; i < pulseTimesUs.size(); ++i) {
        const uint32_t slowGapUs = static_cast<uint32_t>(pulseTimesUs[i] - pulseTimesUs[i - 1]);
        CHECK(slowGapUs >= 2000000u && slowGapUs <= 2200000u,
              "NEON-R19-1/OPUS-R20-1: attempts after kMaxFastResetAttempts must hold 2.0-2.2 s slow cadence (docs/calibration.md:238,250-251)");
      }
      CHECK(fake::gDelayCalls == 0u, "NEON-R19-1: degraded BNO086 backoff must never call delay()");

      if (mode == 0) {
        // Recover with a valid GRV sample between Case A and Case B so Case B starts from 0 attempts.
        hangEmitGetFeatureOnSf = true;
        hangEmitGrvOnSf = true;
        bool recoveredBetween = false;
        for (int t = 0; t < 2600 && !recoveredBetween; ++t) {
          fake::advanceTick(1000u);
          if (feedDriversAndTick(false, false)) recoveredBetween = true;
        }
        CHECK(recoveredBetween, "NEON-R19-1: valid GRV must recover cleanly after Case A");
      }
    }

    // 12f. OPUS-R19-1 (I7): After >= kMaxFastResetAttempts (coming directly out of Case B backoff),
    // recover via valid GRV ONLY (no GetFeatureResp) and immediately induce a second silent hang;
    // gRecoveryAttempts must have been cleared by onSensor() so fast cadence (~500 ms / ~510 ms)
    // resumes rather than remaining stuck in 2 s slow backoff.
    hangAnswerRst = true;
    hangEmitGetFeatureOnSf = false;
    hangEmitGrvOnSf = true;
    fake::gDelayCalls = 0;
    bool recoveredGrvOnly = false;
    for (int t = 0; t < 2600 && !recoveredGrvOnly; ++t) {
      fake::advanceTick(1000u);
      if (feedDriversAndTick(false, false)) recoveredGrvOnly = true;
    }
    CHECK(recoveredGrvOnly, "OPUS-R19-1(I7): GRV-only recovery without GetFeatureResp must succeed");
    CHECK(imuTrack.fresh(true, fake::gMillis), "OPUS-R19-1(I7): IMU must be fresh after GRV-only recovery");

    hangAnswerRst = false;
    hangEmitGetFeatureOnSf = false;
    hangEmitGrvOnSf = false;
    std::vector<uint32_t> fastHangPulsesUs;
    uint32_t lastRstI7 = fake::gRstLowPulses;
    const uint32_t hang2StartUs = fake::gMicros;
    while (static_cast<uint32_t>(fake::gMicros - hang2StartUs) < 1500000u && fastHangPulsesUs.size() < 2u) {
      fake::advanceTick(1000u);
      CHECK(!feedDriversAndTick(false, false), "OPUS-R19-1(I7): second hang must return false");
      if (fake::gRstLowPulses != lastRstI7) {
        fastHangPulsesUs.push_back(fake::gMicros);
        lastRstI7 = fake::gRstLowPulses;
      }
    }
    CHECK(fastHangPulsesUs.size() == 2u,
          "OPUS-R19-1(I7): GRV-only recovery must clear backoff so next hang fires >= 2 fast RST pulses within 1.5 s");
    CHECK(static_cast<uint32_t>(fastHangPulsesUs[0] - hang2StartUs) <= 650000u,
          "OPUS-R19-1(I7): first RST after GRV-only recovery must land at fast ~500 ms hang timeout");
    CHECK(static_cast<uint32_t>(fastHangPulsesUs[1] - fastHangPulsesUs[0]) <= 650000u,
          "OPUS-R19-1(I7): second RST after GRV-only recovery must land at fast ~510 ms cadence, not 2.26 s backoff");
    CHECK(fake::gDelayCalls == 0u, "OPUS-R19-1(I7): fast-cadence post-recovery hang must never call delay()");

    // Finish with a clean recovery so RST is released in INPUT_PULLUP before the final pin assertions.
    hangAnswerRst = true;
    hangEmitGetFeatureOnSf = true;
    hangEmitGrvOnSf = true;
    bool recoveredFinal = false;
    for (int t = 0; t < 2600 && !recoveredFinal; ++t) {
      fake::advanceTick(1000u);
      if (feedDriversAndTick(false, false)) recoveredFinal = true;
    }
    CHECK(recoveredFinal, "OPUS-R19-1: final clean recovery must succeed");

    // 12g. OPUS-R20-1: Unplugged-IMU bench cadence (no packets after a confirmed stream) must match
    // docs/calibration.md:250-251: RST pulses at ~0.50 s, 1.01 s, 1.52 s, then every ~2.26 s (+/-50 ms).
    hangAnswerRst = false;
    hangEmitGetFeatureOnSf = false;
    hangEmitGrvOnSf = false;
    std::vector<uint32_t> unplugPulsesUs;
    uint32_t lastRstUnplug = fake::gRstLowPulses;
    const uint32_t unplugStartUs = fake::gMicros;
    while (static_cast<uint32_t>(fake::gMicros - unplugStartUs) < 8600000u) {
      fake::advanceTick(1000u);
      CHECK(!feedDriversAndTick(false, false), "OPUS-R20-1: unplugged IMU must return false");
      if (fake::gRstLowPulses != lastRstUnplug) {
        unplugPulsesUs.push_back(fake::gMicros);
        lastRstUnplug = fake::gRstLowPulses;
      }
    }
    CHECK(unplugPulsesUs.size() == 6u,
          "OPUS-R20-1: unplugged IMU over 8.6 s must fire exactly 6 RST pulses (3 fast + 3 slow)");
    const uint32_t p0 = static_cast<uint32_t>(unplugPulsesUs[0] - unplugStartUs);
    const uint32_t p1 = static_cast<uint32_t>(unplugPulsesUs[1] - unplugStartUs);
    const uint32_t p2 = static_cast<uint32_t>(unplugPulsesUs[2] - unplugStartUs);
    CHECK(p0 >= 450000u && p0 <= 550000u, "OPUS-R20-1: unplugged RST #1 must land at 0.50 s +/- 50 ms");
    CHECK(p1 >= 960000u && p1 <= 1060000u, "OPUS-R20-1: unplugged RST #2 must land at 1.01 s +/- 50 ms");
    CHECK(p2 >= 1470000u && p2 <= 1570000u, "OPUS-R20-1: unplugged RST #3 must land at 1.52 s +/- 50 ms");
    for (size_t i = 3; i < unplugPulsesUs.size(); ++i) {
      const uint32_t periodUs = static_cast<uint32_t>(unplugPulsesUs[i] - unplugPulsesUs[i - 1]);
      CHECK(periodUs >= 2210000u && periodUs <= 2310000u,
            "OPUS-R20-1: unplugged slow RST period must land at 2.26 s +/- 50 ms (docs/calibration.md:250-251)");
    }

    // Re-recover cleanly so RST is released in INPUT_PULLUP before the final pin assertions.
    hangAnswerRst = true;
    hangEmitGetFeatureOnSf = true;
    hangEmitGrvOnSf = true;
    bool recoveredAfterUnplug = false;
    for (int t = 0; t < 2600 && !recoveredAfterUnplug; ++t) {
      fake::advanceTick(1000u);
      if (feedDriversAndTick(false, false)) recoveredAfterUnplug = true;
    }
    CHECK(recoveredAfterUnplug, "OPUS-R20-1: clean recovery after unplugged-cadence probe must succeed");
    CHECK(fake::gRstPushPullViolations == 0u,
          "OPUS-R18-3: hang recovery must never drive kImuRst push-pull");
#if defined(TEENSYDUINO)
    CHECK(fake::gRstOpenDrainHighEntryGlitches == 0u,
          "OPUS-R18-3: hang recovery must pre-clear GPIO_DR before pinMode(OUTPUT_OPENDRAIN)");
#endif
    CHECK(fake::gRstMode == INPUT_PULLUP,
          "OPUS-R18-3: idle kImuRst must stay released in INPUT_PULLUP after hang recovery");
    fake::gOnTxPacket = nullptr;
    fake::gOnHardwareReset = nullptr;
  }

  std::printf("OK\n");
  return 0;
}
"""

FAKE_ARDUINO_H = r"""#pragma once
#include <stdint.h>
#include <stddef.h>
#define HIGH 1
#define LOW 0
#define INPUT 0
#define INPUT_PULLUP 2
#define OUTPUT 1
#define OUTPUT_OPENDRAIN 4
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t val);
void digitalWriteFast(uint8_t pin, uint8_t val);
int digitalRead(uint8_t pin);
uint32_t millis();
uint32_t micros();
void delay(uint32_t ms);
void delayMicroseconds(uint32_t us);
void delayNanoseconds(uint32_t ns);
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


def test_imu_hw_host_behavior_non_blocking_and_async_reset(tmp_path, sh2_src_dir):
    """Compile the actual firmware/lib/sensors_hw/src/imu_hw.cpp against the real CEVA SH-2 C driver,
    sensing.cpp, safety.cpp, and a fake SPI/Arduino harness; verify 3 MHz SPI, nonzero-yaw ZYX
    quaternion math (OPUS-R18-2), 0 blocking delays in poll(), safe unplug, safe mid-run reset +
    disconnect, bounded junk-INT handling, and bounded post-confirmation hang recovery (OPUS-R18-3)."""
    from cad import parameters as P

    gp = _load_module("dog1_gen_params_imu_host", ROOT / "firmware" / "gen_params.py")
    inc = tmp_path / "fake_inc"
    inc.mkdir()
    (inc / "Arduino.h").write_text(FAKE_ARDUINO_H)
    (inc / "SPI.h").write_text(FAKE_SPI_H)
    (inc / "dog1_params.h").write_text(gp.render(P))
    harness = tmp_path / "harness.cpp"
    harness.write_text(IMU_HOST_HARNESS)

    c_files = [sh2_src_dir / n for n in SH2_REQUIRED_FILES]
    objs = []
    cc = os.environ.get("CC", "cc")
    cxx = os.environ.get("CXX", "c++")
    for cf in c_files:
        obj = tmp_path / f"{cf.stem}.o"
        subprocess.run([cc, "-O2", "-c", f"-I{sh2_src_dir}", str(cf), "-o", str(obj)], check=True)
        objs.append(obj)

    imu_cpp = ROOT / "firmware" / "lib" / "sensors_hw" / "src" / "imu_hw.cpp"
    sensing_cpp = ROOT / "firmware" / "src" / "sensing.cpp"
    safety_cpp = ROOT / "firmware" / "src" / "safety.cpp"
    for label, extra_flags in (("generic", []), ("teensy", ["-DTEENSYDUINO"])):
        exe_i = tmp_path / f"imu_test_{label}"
        subprocess.run(
            [
                cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                *extra_flags,
                f"-I{inc}",
                f"-I{sh2_src_dir}",
                f"-I{ROOT / 'firmware' / 'include'}",
                f"-I{ROOT / 'firmware' / 'lib' / 'sensors_hw' / 'src'}",
                str(imu_cpp), str(sensing_cpp), str(safety_cpp), str(harness),
                *map(str, objs), "-o", str(exe_i),
            ],
            check=True,
        )
        res = subprocess.run([str(exe_i)], capture_output=True, text=True, timeout=5)
        assert res.returncode == 0 and res.stdout.strip() == "OK", (label, res.stdout, res.stderr)


def test_sh2_sources_auto_install_on_clean_checkout(tmp_path):
    """OPUS-R7-2: The CEVA SH-2 C++ IMU host test must NEVER carry an import-time skipif
    that silently skips on fresh clones / CI runners where firmware/.pio does not exist yet.
    Runtime resolution installs pinned libdeps via `pio pkg install` when `pio` is present
    and skips at runtime ONLY when both SH-2 sources and `pio` are unavailable."""
    marks = getattr(test_imu_hw_host_behavior_non_blocking_and_async_reset, "pytestmark", [])
    assert not any(m.name == "skipif" for m in marks), (
        "OPUS-R7-2: remove import-time skipif on test_imu_hw_host_behavior_non_blocking_and_async_reset"
    )

    clean_fw = tmp_path / "firmware"
    clean_fw.mkdir()
    (clean_fw / "platformio.ini").write_text((ROOT / "firmware" / "platformio.ini").read_text())

    # Without sources and without pio: skips cleanly at runtime.
    with pytest.raises(pytest.skip.Exception):
        _ensure_sh2_src_dir(clean_fw, find_pio=lambda: None, env={})

    # When pio is available: auto-installs pinned SH-2 sources into the clean checkout without skipping.
    if _find_pio() is not None:
        clean_env = {
            k: v for k, v in os.environ.items()
            if k not in ("PLATFORMIO_LIBDEPS_DIR", "PLATFORMIO_WORKSPACE_DIR")
        }
        resolved = _ensure_sh2_src_dir(clean_fw, env=clean_env)
        assert _has_sh2_sources(resolved), f"SH-2 sources missing after auto-install: {resolved}"
        assert resolved.is_relative_to(clean_fw / ".pio"), resolved


# ---------------------------------------------------------------------------
# DOG1-FIRMWARE-PI-SIM-APP-2: xdrive_config.py --stage check IPython parity
# ---------------------------------------------------------------------------

def _load_module(name: str, path: Path):
    import importlib.util

    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _fake_odrv0(xc, node: int = 5, commissioning: bool = False, overrides=None, with_axis1: bool = True, cs_pin: int = 7):
    import struct
    import types

    from cad import parameters as P

    def f32(v: float) -> float:
        return struct.unpack("<f", struct.pack("<f", v))[0]

    enums = {
        "PROTOCOL_SIMPLE": 1,
        "MOTOR_TYPE_HIGH_CURRENT": 0,
        "ENCODER_MODE_SPI_ABS_AMS": 257,
        "CONTROL_MODE_POSITION_CONTROL": 3,
        "INPUT_MODE_PASSTHROUGH": 1,
    }
    base_settings = xc.settings(node, commissioning)
    values = [
        ("odrv0.can.config.baud_rate", P.CAN_BAUD),
        *((n, cs_pin if n.endswith("abs_spi_cs_gpio_pin") else v) for n, v, _ in base_settings),
        *((n, v) for n, v, _ in xc.watchdog()),
        ("odrv0.axis0.motor.config.pre_calibrated", True),
        ("odrv0.axis0.encoder.config.pre_calibrated", True),
    ]
    root = types.SimpleNamespace()
    for name, value in values:
        if not with_axis1 and name.startswith("odrv0.axis1."):
            continue
        value = (overrides or {}).get(name, value)
        if isinstance(value, str) and value in enums:
            value = enums[value]
        elif isinstance(value, float):
            value = f32(value)
        obj = root
        parts = name.split(".")[1:]
        for p in parts[:-1]:
            if not hasattr(obj, p):
                setattr(obj, p, types.SimpleNamespace())
            obj = getattr(obj, p)
        setattr(obj, parts[-1], value)
    return root, enums


def _run_interactive_paste(script: str, ns: dict) -> tuple[str, str]:
    """Feed script line-by-line into code.InteractiveConsole, modeling raw terminal paste into odrivetool."""
    import code
    import contextlib
    import io

    out, err = io.StringIO(), io.StringIO()
    console = code.InteractiveConsole(locals=ns)
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        more = False
        for line in script.splitlines():
            more = console.push(line)
        if more:
            console.push("")
    return out.getvalue(), err.getvalue()


def test_xdrive_check_stage_executes_and_reports_all_32_checks():
    """DOG1-FIRMWARE-PI-SIM-APP-2 / NEON-3 / DOG1-CAD-BOM-DOCS-13:
    (1) pasting --stage check into odrivetool (both whole-block exec() AND line-by-line interactive
    REPL paste) must have zero SyntaxErrors, print all 32 checks, assert failures, and NEVER print
    ALL 32 CHECKS PASSED when any check fails;
    (2) optional --cs-pin customizes abs_spi_cs_gpio_pin cleanly across settings & check stages."""
    import ast
    import contextlib
    import io

    xc = _load_module("xdrive_config", ROOT / "firmware" / "xdrive_config.py")
    script = xc.render(5, stage="check")
    tree = ast.parse(script)

    # No bare comparison/bool expressions that IPython silently discards, and no compound statements
    # (for/if/while) that trigger SyntaxError on line-by-line interactive paste without blank lines.
    bare_exprs = [n for n in tree.body if isinstance(n, ast.Expr) and not isinstance(n.value, ast.Call)]
    assert not bare_exprs, f"found {len(bare_exprs)} bare expressions IPython would drop"
    compound = [n for n in tree.body if isinstance(n, (ast.For, ast.If, ast.While, ast.With, ast.Try))]
    assert not compound, f"found compound statements that break line-by-line REPL paste: {compound}"

    # Never mutates odrv0 attributes.
    for node in ast.walk(tree):
        if isinstance(node, ast.Assign):
            for tgt in node.targets:
                assert not isinstance(tgt, ast.Attribute), "stage check must not mutate odrv0"

    def run_block(src_script, odrv0, enums):
        ns = {"odrv0": odrv0, **enums}
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            exec(compile(src_script, "<odrivetool>", "exec"), ns)
        return buf.getvalue()

    # Valid 2-axis and 1-axis boards both pass and print all 32 checks under exec() AND line-by-line paste.
    for with_axis1 in (True, False):
        odrv0, enums = _fake_odrv0(xc, with_axis1=with_axis1)
        out = run_block(script, odrv0, enums)
        assert out.count("True ") >= 32, out
        assert "ALL 32 CHECKS PASSED" in out, out
        p_out, p_err = _run_interactive_paste(script, {"odrv0": odrv0, **enums})
        assert p_err == "", f"unexpected interactive stderr: {p_err}"
        assert p_out.count("True ") >= 32 and "ALL 32 CHECKS PASSED" in p_out, p_out

    # Failing ANY check (single or multi) raises AssertionError under exec() AND under line-by-line paste
    # with ZERO SyntaxErrors and NEVER printing ALL 32 CHECKS PASSED!
    vg = "odrv0.axis0.controller.config.vel_gain"
    vg_val = {n: val for n, val, _ in xc.settings(5)}[vg]
    bad_cases = [
        {"odrv0.can.config.baud_rate": 500000},
        {"odrv0.axis0.config.can_node_id": 6},
        {"odrv0.axis0.motor.config.current_lim": 50.0},
        {"odrv0.axis0.config.enable_watchdog": False},
        {"odrv0.axis0.config.watchdog_timeout": 0.5},
        {vg: vg_val * 1.01},
        {"odrv0.axis0.motor.config.torque_constant": 0.04},
        {"odrv0.axis0.encoder.config.pre_calibrated": False},
        {"odrv0.axis0.motor.config.current_lim": 99.0, "odrv0.axis0.config.enable_watchdog": False},
    ]
    for overrides in bad_cases:
        odrv0, enums = _fake_odrv0(xc, overrides=overrides)
        first_key = next(iter(overrides))
        with pytest.raises(AssertionError, match=re.escape(first_key)):
            run_block(script, odrv0, enums)
        p_out, p_err = _run_interactive_paste(script, {"odrv0": odrv0, **enums})
        assert "SyntaxError" not in p_err, f"line-by-line paste hit SyntaxError: {p_err}"
        assert "AssertionError" in p_err, f"line-by-line paste missed AssertionError: {p_err}"
        assert "ALL 32 CHECKS PASSED" not in p_out, f"printed ALL PASSED despite failure: {p_out}"
        assert "FAILED (" in p_out, f"missing FAILED summary: {p_out}"
        for key in overrides:
            assert key in p_out and key in p_err

    # DOG1-CAD-BOM-DOCS-13 handoff: optional --cs-pin for boards whose factory CS pin != 7.
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        assert xc.main(["5", "--stage", "check", "--cs-pin", "4"]) == 0
    cs4_check = buf.getvalue()
    assert "abs_spi_cs_gpio_pin == 4" in cs4_check
    odrv_cs4, enums = _fake_odrv0(xc, cs_pin=4)
    p_out, p_err = _run_interactive_paste(cs4_check, {"odrv0": odrv_cs4, **enums})
    assert p_err == "" and "ALL 32 CHECKS PASSED" in p_out, (p_out, p_err)
    odrv_cs7, enums = _fake_odrv0(xc, cs_pin=7)
    with pytest.raises(AssertionError, match="abs_spi_cs_gpio_pin"):
        run_block(cs4_check, odrv_cs7, enums)
    assert "abs_spi_cs_gpio_pin = 4" in xc.render(5, stage="settings", cs_pin=4)
    with pytest.raises(ValueError):
        xc.settings(5, cs_pin=-1)

    # OPUS-1: Pasting --stage check a second time into the SAME odrivetool InteractiveConsole session
    # when odrv0 raises (e.g. ObjectLostError after reboot/USB drop) must NEVER reuse stale _checks
    # from the earlier passing paste or print ALL 32 CHECKS PASSED!
    import code

    class LostOdrv0:
        def __getattr__(self, name):
            raise RuntimeError("ObjectLostError: the device was disconnected")

    odrv5, enums = _fake_odrv0(xc, node=5)
    shared_ns = {"odrv0": odrv5, **enums}
    console = code.InteractiveConsole(locals=shared_ns)

    def feed_console(src_script: str) -> tuple[str, str]:
        out_buf, err_buf = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out_buf), contextlib.redirect_stderr(err_buf):
            more = False
            for line in src_script.splitlines():
                more = console.push(line)
            if more:
                console.push("")
        return out_buf.getvalue(), err_buf.getvalue()

    out1, err1 = feed_console(xc.render(5, stage="check"))
    assert err1 == "" and "ALL 32 CHECKS PASSED" in out1, (out1, err1)

    # Paste 2 in the SAME session after odrv0 disconnects.
    shared_ns["odrv0"] = LostOdrv0()
    out2, err2 = feed_console(xc.render(6, stage="check"))
    assert "ALL 32 CHECKS PASSED" not in out2, f"OPUS-1: reused stale _checks from earlier paste!\n{out2}"
    assert "True odrv0." not in out2, f"OPUS-1: printed stale True lines from earlier paste!\n{out2}"
    assert "ObjectLostError" in err2 and "CHECK ABORTED (board read failed)" in err2 and "AssertionError" in err2, (
        out2,
        err2,
    )


# ---------------------------------------------------------------------------
# DOG1-FIRMWARE-PI-SIM-APP-3: VL53L1X timing budget & period hardware minimums
# ---------------------------------------------------------------------------

FAKE_WIRE_H = r"""#pragma once
#include <stddef.h>
#include <stdint.h>
class TwoWire {
 public:
  void begin() {}
  void setClock(uint32_t) {}
  void beginTransmission(uint8_t) {}
  size_t write(uint8_t) { return 1; }
  uint8_t endTransmission() { return 0; }
  uint8_t requestFrom(uint8_t, uint8_t) { return 0; }
  int available() { return 0; }
  int read() { return -1; }
};
extern TwoWire Wire;
"""

FAKE_TOF_ARDUINO_H = r"""#pragma once
#include <stdint.h>
inline uint32_t millis() { return 0u; }
"""


def test_tof_gen_params_and_hw_enforce_vl53l1x_minimums(tmp_path):
    """DOG1-FIRMWARE-PI-SIM-APP-3 / OPUS-4: gen_params.py must FAIL loudly (raise ValueError / exit 1)
    on sub-minimum VL53L1X timing rather than silently clamping and diverging from cad/parameters.py
    and sim/; tof_hw.cpp keeps its runtime clamp as a last line of defense."""
    import sys
    import types

    from cad import parameters as P

    gp = _load_module("dog1_gen_params_test", ROOT / "firmware" / "gen_params.py")
    assert hasattr(gp, "tof_timing"), "gen_params.py must expose strict tof_timing() validator"

    # OPUS-4: sub-minimum values MUST raise ValueError (never silently clamp!).
    for bad_budget, bad_period, mode in (
        (15000, 20, "short"),
        (19999, 25, "short"),
        (20000, 23, "short"),
        (25000, 25, "short"),
        (32999, 40, "long"),
        (33000, 36, "long"),
        (-1, 40, "short"),
        (20000, -1, "short"),
        (33000, 40, "bogus"),
    ):
        with pytest.raises(ValueError):
            gp.tof_timing(bad_budget, bad_period, mode=mode)

    # Valid values pass through verbatim with zero modification.
    assert gp.tof_timing(20000, 24, mode="short") == (20000, 24)
    assert gp.tof_timing(33000, 40, mode="short") == (33000, 40)
    assert gp.tof_timing(33000, 40, mode="long") == (33000, 40)
    assert gp.tof_timing(40000, 50, mode="long") == (40000, 50)

    # Parity assertion: gp.render(P) MUST emit exact P.TOF_TIMING_BUDGET_US, P.TOF_PERIOD_MS,
    # and P.TOF_DISTANCE_MODE (single source of truth; OPUS-4 & OPUS-2).
    assert hasattr(P, "TOF_DISTANCE_MODE"), "OPUS-2: cad/parameters.py must define TOF_DISTANCE_MODE"
    assert P.TOF_DISTANCE_MODE == "short", f"expected Short mode for outdoor ambient-light range, got {P.TOF_DISTANCE_MODE!r}"
    rendered = gp.render(P)
    assert "clamped to VL53L1X min" not in rendered
    budget = int(re.search(r"TOF_TIMING_BUDGET_US = (\d+)u;", rendered).group(1))
    period = int(re.search(r"TOF_PERIOD_MS = (\d+)u;", rendered).group(1))
    mode_code = int(re.search(r"TOF_DISTANCE_MODE = (\d+)u;", rendered).group(1))
    assert budget == int(P.TOF_TIMING_BUDGET_US) >= 20000
    assert period == int(P.TOF_PERIOD_MS) and period * 1000 >= budget + 4000
    assert mode_code == gp.TOF_DISTANCE_MODES[P.TOF_DISTANCE_MODE]

    # Passing a sub-minimum parameters namespace or mode/budget mismatch to render() MUST fail loudly.
    bad_P = types.SimpleNamespace(**{k: getattr(P, k) for k in dir(P) if not k.startswith("__")})
    bad_P.TOF_TIMING_BUDGET_US = 15000
    bad_P.TOF_PERIOD_MS = 20
    with pytest.raises(ValueError, match="TOF_TIMING_BUDGET_US"):
        gp.render(bad_P)

    # OPUS-2: entries() must read P.TOF_DISTANCE_MODE (not a hardcoded "short" literal):
    # 20000 us / 24 ms is valid in Short mode but MUST fail when P.TOF_DISTANCE_MODE == "long"!
    long_bad_P = types.SimpleNamespace(**{k: getattr(P, k) for k in dir(P) if not k.startswith("__")})
    long_bad_P.TOF_DISTANCE_MODE = "long"
    long_bad_P.TOF_TIMING_BUDGET_US = 20000
    long_bad_P.TOF_PERIOD_MS = 24
    with pytest.raises(ValueError, match="33000"):
        gp.render(long_bad_P)

    bogus_mode_P = types.SimpleNamespace(**{k: getattr(P, k) for k in dir(P) if not k.startswith("__")})
    bogus_mode_P.TOF_DISTANCE_MODE = "bogus"
    with pytest.raises(ValueError, match="distance mode"):
        gp.render(bogus_mode_P)

    # Subprocess CLI exit code != 0 when cad.parameters has sub-minimum ToF timing,
    # and --check exits 1 when header is missing/stale and 0 when up to date.
    fake_root = tmp_path / "bad_repo"
    (fake_root / "cad").mkdir(parents=True)
    (fake_root / "cad" / "__init__.py").write_text("")
    bad_params_src = (ROOT / "cad" / "parameters.py").read_text()
    bad_params_src = re.sub(r"^TOF_PERIOD_MS\s*=.*$", "TOF_PERIOD_MS = 20", bad_params_src, flags=re.M)
    bad_params_src = re.sub(r"^TOF_TIMING_BUDGET_US\s*=.*$", "TOF_TIMING_BUDGET_US = 15000", bad_params_src, flags=re.M)
    (fake_root / "cad" / "parameters.py").write_text(bad_params_src)
    (fake_root / "firmware").mkdir()
    (fake_root / "firmware" / "gen_params.py").write_text((ROOT / "firmware" / "gen_params.py").read_text())
    cli = subprocess.run(
        [sys.executable, str(fake_root / "firmware" / "gen_params.py")],
        env={**os.environ, "PYTHONPATH": str(fake_root)},
        capture_output=True, text=True, timeout=10,
    )
    assert cli.returncode != 0 and "ValueError" in cli.stderr, (cli.returncode, cli.stdout, cli.stderr)

    good_root = tmp_path / "good_repo"
    (good_root / "cad").mkdir(parents=True)
    (good_root / "cad" / "__init__.py").write_text("")
    (good_root / "cad" / "parameters.py").write_text((ROOT / "cad" / "parameters.py").read_text())
    (good_root / "firmware").mkdir()
    (good_root / "firmware" / "gen_params.py").write_text((ROOT / "firmware" / "gen_params.py").read_text())
    chk_missing = subprocess.run(
        [sys.executable, str(good_root / "firmware" / "gen_params.py"), "--check"],
        env={**os.environ, "PYTHONPATH": str(good_root)},
        capture_output=True, text=True, timeout=10,
    )
    assert chk_missing.returncode == 1, (chk_missing.returncode, chk_missing.stdout, chk_missing.stderr)
    gen_ok = subprocess.run(
        [sys.executable, str(good_root / "firmware" / "gen_params.py")],
        env={**os.environ, "PYTHONPATH": str(good_root)},
        capture_output=True, text=True, timeout=10,
    )
    assert gen_ok.returncode == 0, (gen_ok.stdout, gen_ok.stderr)
    chk_ok = subprocess.run(
        [sys.executable, str(good_root / "firmware" / "gen_params.py"), "--check"],
        env={**os.environ, "PYTHONPATH": str(good_root)},
        capture_output=True, text=True, timeout=10,
    )
    assert chk_ok.returncode == 0, (chk_ok.returncode, chk_ok.stdout, chk_ok.stderr)

    # Compile the real firmware/lib/sensors_hw/src/tof_hw.cpp against a recording fake VL53L1X
    # and the generated dog1_params.h (Short from cad/parameters.py, plus synthetic Long and
    # compile-time static_assert failure checks for OPUS-2).
    inc = tmp_path / "inc"
    inc.mkdir()
    (inc / "Arduino.h").write_text(FAKE_TOF_ARDUINO_H)
    (inc / "Wire.h").write_text(FAKE_WIRE_H)
    (inc / "dog1_params.h").write_text(rendered)
    (inc / "VL53L1X.h").write_text(
        r"""#pragma once
#include <stdint.h>
class TwoWire;
namespace tof_spy {
extern int mode;
extern uint32_t budget_us;
extern uint32_t period_ms;
extern uint8_t roi_w, roi_h;
}
class VL53L1X {
 public:
  enum regAddr : uint16_t {
    VHV_CONFIG__TIMEOUT_MACROP_LOOP_BOUND = 0x0008,
    VHV_CONFIG__INIT = 0x000B,
    GPIO__TIO_HV_STATUS = 0x0031,
    CAL_CONFIG__VCSEL_START = 0x0047,
    PHASECAL_CONFIG__OVERRIDE = 0x004D,
    DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT = 0x0054,
    SYSTEM__INTERRUPT_CLEAR = 0x0086,
    RESULT__RANGE_STATUS = 0x0089,
    PHASECAL_RESULT__VCSEL_START = 0x00D8,
  };
  enum DistanceMode { Short = 1, Medium = 2, Long = 3, Unknown = 0 };
  enum RangeStatus { RangeValid = 0, SigmaFail = 1, SignalFail = 2 };
  struct RangingData { uint16_t range_mm = 0; RangeStatus range_status = RangeValid; } ranging_data;
  uint8_t last_status = 0;
  void setBus(TwoWire*) {}
  void setTimeout(uint16_t) {}
  uint8_t getAddress() const { return 0x29u; }
  bool init() { return true; }
  bool setDistanceMode(DistanceMode m) { tof_spy::mode = static_cast<int>(m); return true; }
  bool setMeasurementTimingBudget(uint32_t us) { tof_spy::budget_us = us; return true; }
  void setROISize(uint8_t w, uint8_t h) { tof_spy::roi_w = w; tof_spy::roi_h = h; }
  void startContinuous(uint32_t ms) { tof_spy::period_ms = ms; }
  bool timeoutOccurred() { return false; }
  bool dataReady() { return false; }
  uint16_t read(bool = true) { return 0; }
};
"""
    )
    harness = tmp_path / "tof_harness.cpp"
    harness.write_text(
        r"""#include <cstdio>
#include "Wire.h"
#include "VL53L1X.h"
#include "dog1_params.h"
#include "sensors_hw.h"

TwoWire Wire;
namespace tof_spy { int mode = 0; uint32_t budget_us = 0; uint32_t period_ms = 0; uint8_t roi_w = 0, roi_h = 0; }

#define CHECK(c, m) do { if (!(c)) { std::fprintf(stderr, "FAIL: %s (mode=%d budget=%u period=%u)\n", m, tof_spy::mode, tof_spy::budget_us, tof_spy::period_ms); return 1; } } while (0)

int main() {
  const int want_mode = (dog1::param::TOF_DISTANCE_MODE == dog1::param::TOF_DISTANCE_MODE_SHORT)
                            ? static_cast<int>(VL53L1X::Short)
                            : ((dog1::param::TOF_DISTANCE_MODE == dog1::param::TOF_DISTANCE_MODE_MEDIUM)
                                   ? static_cast<int>(VL53L1X::Medium)
                                   : static_cast<int>(VL53L1X::Long));
  CHECK(dog1::tofhw::begin(15000, 20, 8), "begin(15000, 20, 8) failed");
  CHECK(tof_spy::mode == want_mode, "tof_hw.cpp distance mode must follow dog1_params.h TOF_DISTANCE_MODE");
  const uint32_t min_budget = (tof_spy::mode == VL53L1X::Short) ? 20000u : 33000u;
  CHECK(tof_spy::budget_us == min_budget, "timing budget must clamp to mode hardware minimum");
  CHECK(tof_spy::period_ms * 1000u >= tof_spy::budget_us + 4000u, "period below budget + 4 ms guard");

  CHECK(dog1::tofhw::begin(30000, 30, 8), "begin(30000, 30, 8) failed");
  CHECK(tof_spy::budget_us >= 30000u && tof_spy::budget_us >= min_budget, "budget must respect mode minimum");
  CHECK(tof_spy::period_ms >= (tof_spy::budget_us + 999u) / 1000u + 4u, "period must respect budget_ms + 4 ms");

  CHECK(dog1::tofhw::begin(40000, 50, 8), "begin(40000, 50, 8) failed");
  CHECK(tof_spy::budget_us == 40000u && tof_spy::period_ms == 50u, "valid larger values must pass through");

  std::printf("OK\n");
  return 0;
}
"""
    )
    exe = tmp_path / "tof_test"
    cxx = os.environ.get("CXX", "c++")
    tof_cpp = ROOT / "firmware" / "lib" / "sensors_hw" / "src" / "tof_hw.cpp"
    subprocess.run(
        [
            cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
            f"-I{inc}",
            f"-I{ROOT / 'firmware' / 'lib' / 'sensors_hw' / 'src'}",
            str(tof_cpp),
            str(harness),
            "-o", str(exe),
        ],
        check=True,
    )
    res = subprocess.run([str(exe)], capture_output=True, text=True, timeout=5)
    assert res.returncode == 0 and res.stdout.strip() == "OK", (res.stdout, res.stderr)

    # OPUS-2: Compile tof_hw.cpp against a Long-mode header to prove kDistanceMode follows dog1_params.h.
    long_P = types.SimpleNamespace(**{k: getattr(P, k) for k in dir(P) if not k.startswith("__")})
    long_P.TOF_DISTANCE_MODE = "long"
    long_P.TOF_TIMING_BUDGET_US = 33000
    long_P.TOF_PERIOD_MS = 40
    inc_long = tmp_path / "inc_long"
    inc_long.mkdir()
    (inc_long / "Arduino.h").write_text(FAKE_TOF_ARDUINO_H)
    (inc_long / "Wire.h").write_text(FAKE_WIRE_H)
    (inc_long / "VL53L1X.h").write_text((inc / "VL53L1X.h").read_text())
    (inc_long / "dog1_params.h").write_text(gp.render(long_P))
    exe_long = tmp_path / "tof_test_long"
    subprocess.run(
        [
            cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
            f"-I{inc_long}",
            f"-I{ROOT / 'firmware' / 'lib' / 'sensors_hw' / 'src'}",
            str(tof_cpp),
            str(harness),
            "-o", str(exe_long),
        ],
        check=True,
    )
    res_long = subprocess.run([str(exe_long)], capture_output=True, text=True, timeout=5)
    assert res_long.returncode == 0 and res_long.stdout.strip() == "OK", (res_long.stdout, res_long.stderr)

    # OPUS-2: Mismatched dog1_params.h (Long mode with 20 ms budget < 33 ms) must fail at compile time via static_assert!
    inc_bad = tmp_path / "inc_bad"
    inc_bad.mkdir()
    (inc_bad / "Arduino.h").write_text(FAKE_TOF_ARDUINO_H)
    (inc_bad / "Wire.h").write_text(FAKE_WIRE_H)
    (inc_bad / "VL53L1X.h").write_text((inc / "VL53L1X.h").read_text())
    bad_hdr = re.sub(r"TOF_TIMING_BUDGET_US = \d+u;", "TOF_TIMING_BUDGET_US = 20000u;", gp.render(long_P))
    (inc_bad / "dog1_params.h").write_text(bad_hdr)
    bad_compile = subprocess.run(
        [
            cxx, "-std=c++17", "-O2", "-c",
            f"-I{inc_bad}",
            f"-I{ROOT / 'firmware' / 'lib' / 'sensors_hw' / 'src'}",
            str(tof_cpp),
            "-o", str(tmp_path / "tof_bad.o"),
        ],
        capture_output=True, text=True, timeout=10,
    )
    assert bad_compile.returncode != 0 and "static_assert" in bad_compile.stderr.lower(), (
        bad_compile.returncode, bad_compile.stderr
    )


# ---------------------------------------------------------------------------
# DOG1-FIRMWARE-PI-SIM-APP-6: Stand/Trot -> Joint settles at 1 rad/s
# ---------------------------------------------------------------------------

def test_entering_joint_mode_from_trot_settles_at_arming_rate():
    """DOG1-FIRMWARE-PI-SIM-APP-6: both entering AND leaving Joint mode while armed must
    trigger the 1 rad/s settling ramp so stale telemetry never snaps legs at 15 rad/s."""
    import numpy as np

    from cad import parameters as P
    from sim import firmware_lib as fw

    main = (ROOT / "firmware" / "src" / "main.cpp").read_text()
    tick = main.split("void controlTick", 1)[1].split("\n}\n", 1)[0]
    assert "(gLastGait == lk::GaitMode::Joint) != joint_mode" in tick, (
        "controlTick must settle on both Joint->Stand/Trot and Stand/Trot->Joint transitions"
    )
    assert "gSettling = true;" in tick and "gGait.reset();" in tick
    assert "dog1::stepTargets(gTarget, req, have, kDt, gSettling, gRejected)" in tick

    # Verify settling step size from a real mid-trot pose to a stale snapshot stays <= ARM_SPEED_MAX_RAD_S * dt.
    stance = np.array([fw.ik(leg, fw.neutral(leg)) for leg in range(4)])
    g = fw.Gait()
    for _ in range(150):
        feet = g.step(0.001, 400.0, 0.0, 0.0, True)
    mid_stride = np.array([fw.ik(leg, feet[leg]) for leg in range(4)])
    assert all(fw.allowed(leg, mid_stride[leg]) for leg in range(4))
    arm_step = P.ARM_SPEED_MAX_RAD_S * 0.001
    nxt, reached, rejected = fw.step_targets(mid_stride, stance, [True] * 4, 0.001, settling=True)
    assert not reached and rejected == 0
    assert np.abs(nxt - mid_stride).max() <= arm_step + 1e-6


# ---------------------------------------------------------------------------
# DOG1-FIRMWARE-PI-SIM-APP-12: pollTof passes NAN pitch when IMU is stale
# ---------------------------------------------------------------------------

def test_poll_tof_passes_nan_pitch_when_imu_stale():
    """DOG1-FIRMWARE-PI-SIM-APP-12: pollTof() must pass NAN (fail-cautious range cap) instead of
    stale nose-down gPitchUp when IMU data is stale."""
    from cad import parameters as P
    from sim import firmware_lib as fw

    main = (ROOT / "firmware" / "src" / "main.cpp").read_text()
    poll_tof = main.split("void pollTof", 1)[1].split("\n}\n", 1)[0]
    assert "imuFresh(now_ms) ? gPitchUp : NAN" in poll_tof

    # Behavioral check: a 700 mm obstacle is missed under a stale -0.35 rad nose-down pitch,
    # whereas passing NAN uses the cautious OBSTACLE_RANGE_MAX (1000 mm) and blocks!
    stale_thresh = fw.obstacle_threshold(-0.35)
    nan_thresh = fw.obstacle_threshold(float("nan"))
    assert stale_thresh < 700.0 < nan_thresh == P.OBSTACLE_RANGE_MAX
    obs = fw.ObstacleStop()
    obs.on_reading(0, True, 700.0, float("nan"))
    assert obs.blocked(1)


# ---------------------------------------------------------------------------
# DOG1-FIRMWARE-PI-SIM-APP-13: Clear grace window & pre-reading DriverJoint::joint()
# ---------------------------------------------------------------------------

def test_fault_clear_ignores_in_flight_pre_clear_heartbeats():
    """DOG1-FIRMWARE-PI-SIM-APP-13 (1): heartbeats arriving within the CAN Clear_Errors drain
    window after Fault -> Idle must not latch pre-clear ESTOP_REQUESTED or satisfy beat_after_clear_."""
    from cad import parameters as P
    from sim import firmware_lib as fw

    estop = 0x4000
    s = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), int(P.DRIVER_FEEDBACK_TIMEOUT_MS))

    def drivers(t, err=0):
        for n in range(1, 13):
            s.heartbeat(n, t, err)
            s.encoder(n, t)

    drivers(0)
    s.command(0, False)
    s.command(10, True)
    assert s.update(10) == 1
    drivers(20, err=1)
    assert s.update(20) == 3  # Fault
    drivers(90, err=estop)
    s.command(100, False)
    s.clear_fault(100)
    assert s.update(100) == 0  # Fault -> Idle at t = 100

    # Pre-clear in-flight heartbeat arrives 2 ms later (while Clear_Errors is still draining on CAN).
    drivers(102, err=estop)
    s.command(105, True)
    assert s.update(105) == 0, "pre-clear in-flight heartbeat must not cause spurious DriverError or premature arm"

    # Once genuine post-clear error-free heartbeats arrive (>= 15 ms after clear), arm succeeds.
    drivers(120, err=0)
    assert s.update(120) == 1

    # Conversely, a persistent error reported AFTER the clear drain window MUST still refuse arming.
    drivers(130, err=1)
    assert s.update(130) == 3
    drivers(140, err=estop)
    s.command(150, False)
    s.clear_fault(150)
    assert s.update(150) == 0
    s.command(155, True)
    drivers(170, err=estop)  # 20 ms after clear: genuine un-cleared error
    assert s.update(170) == 3 and (s.fault(), s.fault_node()) == (2, 1)


def test_unheard_or_silent_driver_reports_no_reading_sentinel_end_to_end(tmp_path):
    """OPUS-R8-2 (supersedes DOG1-FIRMWARE-PI-SIM-APP-13 (2)):
    (1) DriverJoint::joint() must return NaN (never 0.0 calibrated zero!) before the first
        encoder frame arrives, even when bench calibration sets zero_turns != 0.
    (2) DriverJoint::fresh(now_ms) must be false when unheard, silent >= DRIVER_FEEDBACK_TIMEOUT_MS,
        in doubt after a silence, or after turn_lost; true only on fresh kept readings.
    (3) dog1::link::toMrad encodes NaN/+inf/-inf to kNoReadingMrad (-32768) and clamps real
        finite angles to [-32767, 32767] so no real reading collides with the sentinel.
    (4) Pi bridge dog1_pi.link.Telemetry.to_json() decodes -32768 to None (JSON null) while
        preserving 0.0 for a real reading at calibrated zero and [-32.767, 32.767] extremes.
    (5) main.cpp sendTelemetry wires gJoint[i].fresh(now_ms) + lk::toMrad + lk::kNoReadingMrad,
        Supervisor arming still refuses unheard drivers with DriverSilent (safety.cpp:89), and
        D23 + calibration.md section 2 step 5 / section 3 document the sentinel and dash."""
    import json
    import math

    from cad import parameters as P
    from dog1_pi.link import NO_READING_MRAD, SlipDecoder, Telemetry, to_mrad
    from sim import firmware_lib as fw

    assert NO_READING_MRAD == -32768
    assert to_mrad(None) == -32768
    assert to_mrad(float("nan")) == -32768
    assert to_mrad(float("inf")) == -32768
    assert to_mrad(float("-inf")) == -32768
    assert to_mrad(-32.768) == -32767
    assert to_mrad(-100.0) == -32767
    assert to_mrad(32.768) == 32767
    assert to_mrad(0.0) == 0

    timeout_ms = int(P.DRIVER_FEEDBACK_TIMEOUT_MS)
    for zero in (0.0, 0.4, -0.45, 3.3, -1.9):
        for direction in (1.0, -1.0):
            dj = fw.DriverJoint(zero, direction)
            assert not dj.seen(), (zero, direction)
            assert not dj.fresh(0), (zero, direction)
            assert math.isnan(dj.joint()), f"OPUS-R8-2: unheard joint must be NaN, got {dj.joint()!r}"
            # Heartbeat alone without an encoder reading still has no joint reading.
            assert dj.heartbeat(0, 10)
            assert not dj.seen() and not dj.fresh(10) and math.isnan(dj.joint())
            # After first reading at calibrated zero, joint() returns ~0.0 and fresh() is true.
            assert dj.reading(zero % 1.0, 20)
            assert dj.seen() and dj.fresh(20) and dj.fresh(20 + timeout_ms - 1)
            assert dj.joint() == pytest.approx(0.0, abs=1e-4)
            # Silent past DRIVER_FEEDBACK_TIMEOUT_MS -> fresh() turns false.
            assert not dj.fresh(20 + timeout_ms)

    # Restarted driver -> turn_lost -> fresh() stays false permanently even with new readings.
    dj_lost = fw.DriverJoint(0.4, 1.0)
    assert dj_lost.heartbeat(0, 0) and dj_lost.reading(0.4, 0)
    assert dj_lost.fresh(50)
    gap = timeout_ms + 50
    assert dj_lost.reading(0.4, gap)
    assert not dj_lost.fresh(gap)  # in doubt until heartbeat judges silence
    assert not dj_lost.heartbeat(0, gap + 10)  # no watchdog -> restarted -> turn_lost
    assert dj_lost.lost() and not dj_lost.fresh(gap + 10)
    assert not dj_lost.reading(0.4, gap + 20)
    assert not dj_lost.fresh(gap + 20)

    # Supervisor still refuses arming on unheard drivers with FaultCode::DriverSilent (1) + node.
    sup = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), timeout_ms)
    sup.arm_pose(False, 1)  # mirrors checkArmPose() seeing NaN from unheard DriverJoint
    sup.command(0, False)
    sup.command(10, True)
    assert sup.update(10) == 3  # Mode::Fault
    assert (sup.fault(), sup.fault_node()) == (1, 1)  # FaultCode::DriverSilent, node 1

    # C++ firmware DriverJoint + link::toMrad + encodeTelemetry -> Python SlipDecoder + to_json().
    gp = _load_module("dog1_gen_params_r8_sentinel", ROOT / "firmware" / "gen_params.py")
    inc = tmp_path / "inc"
    inc.mkdir()
    (inc / "dog1_params.h").write_text(gp.render(P))
    harness = tmp_path / "r8_sentinel.cpp"
    harness.write_text(
        r"""#include <cmath>
#include <cstdio>
#include <limits>
#include "dog1_params.h"
#include "joints.h"
#include "link.h"

#define CHECK(c, m) do { if (!(c)) { std::fprintf(stderr, "FAIL: %s\n", m); return 1; } } while (0)

int main() {
  using namespace dog1;
  using namespace dog1::link;

  CHECK(kNoReadingMrad == static_cast<int16_t>(-32768), "kNoReadingMrad must be INT16_MIN");
  CHECK(toMrad(NAN) == kNoReadingMrad, "toMrad(NAN) must return kNoReadingMrad");
  CHECK(toMrad(std::numeric_limits<float>::infinity()) == kNoReadingMrad, "toMrad(+inf) must return kNoReadingMrad");
  CHECK(toMrad(-std::numeric_limits<float>::infinity()) == kNoReadingMrad, "toMrad(-inf) must return kNoReadingMrad");
  CHECK(toMrad(-32.768f) == -32767, "toMrad(-32.768) must clamp to -32767, never collide with sentinel");
  CHECK(toMrad(-100.0f) == -32767, "toMrad(-100) must clamp to -32767");
  CHECK(toMrad(-1e38f) == -32767, "toMrad(-1e38) must clamp to -32767");
  CHECK(toMrad(32.768f) == 32767, "toMrad(+32.768) must clamp to 32767");
  CHECK(toMrad(1e38f) == 32767, "toMrad(+1e38) must clamp to 32767");
  CHECK(toMrad(0.0f) == 0, "toMrad(0) must return 0");

  // Drive real DriverJoint objects through all 5 states (unheard, fresh zero, fresh non-zero,
  // silent, in-doubt after silence, lost turn) and encode through the actual firmware helper
  // fillJointTelemetry() called by main.cpp::sendTelemetry() (OPUS-R8-2, OPUS-R9-1).
  DriverJoint joints[kNodeCount];
  for (uint8_t i = 0; i < kNodeCount; ++i) joints[i] = DriverJoint({1.0f, 0.4f});

  // 0: unheard
  CHECK(!joints[0].seen() && !joints[0].fresh(400u), "unheard driver must not be seen or fresh");
  CHECK(std::isnan(joints[0].joint()), "unheard DriverJoint::joint() must be NaN");
  CHECK(!armPoseAllowed(Leg::FL, {joints[0].joint(), 0.0f, 0.0f}), "unheard NaN joint must fail armPoseAllowed");
  CHECK(telemetryMrad(joints[0], 400u) == kNoReadingMrad, "unheard DriverJoint must encode to -32768");

  // 1: fresh at calibrated zero (0.0 rad -> 0 mrad)
  CHECK(joints[1].onReading(0.4f, 0.0f, 350u), "at_zero onReading failed");
  CHECK(joints[1].seen() && joints[1].fresh(400u), "at_zero must be seen and fresh");
  CHECK(telemetryMrad(joints[1], 400u) == 0, "real reading at calibrated zero must encode to 0");

  // 2: fresh non-zero (+0.5 rad -> 500 mrad, after initial D43 power-up reading at zero)
  const float turns_half_rad = motorTurns(0.5f, {1.0f, 0.4f});
  CHECK(joints[2].onReading(0.4f, 0.0f, 300u), "fresh non-zero initial onReading failed");
  CHECK(joints[2].onReading(turns_half_rad, 0.0f, 350u), "fresh non-zero onReading failed");
  CHECK(joints[2].fresh(400u), "fresh non-zero driver must be fresh");
  CHECK(telemetryMrad(joints[2], 400u) == 500, "fresh +0.5 rad must encode to 500 mrad");

  // 3: silent (>= DRIVER_FEEDBACK_TIMEOUT_MS since last kept reading)
  CHECK(joints[3].onReading(0.4f, 0.0f, 100u), "silent onReading failed");
  CHECK(!joints[3].fresh(100u + param::DRIVER_FEEDBACK_TIMEOUT_MS), "silent driver must not be fresh");

  // 4: in doubt (reading arrived after silence, before post-silence heartbeat judges it)
  CHECK(joints[4].onReading(0.4f, 0.0f, 100u), "doubt initial onReading failed");
  CHECK(joints[4].onHeartbeat(0u, 100u), "doubt initial heartbeat failed");
  CHECK(joints[4].onReading(0.4f, 0.0f, 100u + param::DRIVER_FEEDBACK_TIMEOUT_MS + 10u), "doubt return onReading failed");
  CHECK(!joints[4].kept() && !joints[4].fresh(400u), "doubted driver must not be kept or fresh");

  // 5: lost turn (heartbeat after silence without watchdog bit -> turnLost)
  CHECK(joints[5].onReading(0.4f, 0.0f, 100u), "lost initial onReading failed");
  CHECK(joints[5].onHeartbeat(0u, 100u), "lost initial heartbeat failed");
  CHECK(!joints[5].onHeartbeat(0u, 100u + param::DRIVER_FEEDBACK_TIMEOUT_MS + 10u), "lost heartbeat must fail");
  CHECK(joints[5].turnLost() && !joints[5].fresh(400u), "lost driver must not be fresh");

  // Verify clamp saturation extremes directly on toMrad.
  CHECK(toMrad(-32.768f) == -32767, "toMrad negative clamp failed");
  CHECK(toMrad(32.768f) == 32767, "toMrad positive clamp failed");

  Telemetry t{};
  t.seq = 42;
  t.mode = 0;
  t.fault = 0;
  t.fault_node = 0;
  t.gait = 0;
  t.status = kStatusSelfTestOk;
  t.roll_mrad = toMrad(0.0f);
  t.pitch_mrad = toMrad(NAN);
  t.range_mm = 800;
  fillJointTelemetry(joints, 400u, t.joint_mrad);

  uint8_t buf[128];
  const size_t n = encodeTelemetry(t, buf, sizeof(buf));
  CHECK(n > 0, "encodeTelemetry failed");
  for (size_t i = 0; i < n; ++i) std::printf("%02x", buf[i]);
  std::printf("\n");
  return 0;
}
"""
    )
    exe = tmp_path / "r8_sentinel"
    cxx = os.environ.get("CXX", "c++")
    subprocess.run(
        [
            cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Wdouble-promotion", "-Werror",
            f"-I{inc}",
            f"-I{ROOT / 'firmware' / 'include'}",
            str(ROOT / "firmware" / "src" / "joints.cpp"),
            str(ROOT / "firmware" / "src" / "kinematics.cpp"),
            str(ROOT / "firmware" / "src" / "link.cpp"),
            str(harness),
            "-o", str(exe),
        ],
        check=True,
    )
    res = subprocess.run([str(exe)], capture_output=True, text=True, timeout=5)
    assert res.returncode == 0, (res.stdout, res.stderr)
    raw_hex = res.stdout.strip()
    packets = SlipDecoder().feed(bytes.fromhex(raw_hex))
    assert len(packets) == 1
    decoded = Telemetry.decode(packets[0])
    assert decoded is not None
    assert decoded.joint_mrad[0] == -32768  # unheard
    assert decoded.joint_mrad[1] == 0       # fresh zero
    assert decoded.joint_mrad[2] == 500     # fresh +0.5 rad
    assert decoded.joint_mrad[3] == -32768  # silent
    assert decoded.joint_mrad[4] == -32768  # in doubt
    assert decoded.joint_mrad[5] == -32768  # lost turn

    js = decoded.to_json()
    assert js["roll"] == 0.0 and js["pitch"] is None
    assert js["joints"][0] is None, "OPUS-R8-2: unheard joint must decode to None (JSON null)"
    assert js["joints"][1] == 0.0, "calibrated zero reading must decode to 0.0"
    assert js["joints"][2] == 0.5, "fresh +0.5 rad reading must decode to 0.5"
    assert js["joints"][3] is None, "silent driver joint must decode to None (JSON null)"
    assert js["joints"][4] is None, "doubted driver joint must decode to None (JSON null)"
    assert js["joints"][5] is None, "lost-turn driver joint must decode to None (JSON null)"
    assert all(j is None for j in js["joints"][6:])
    # JSON round-trip preserves null cleanly.
    rt = json.loads(json.dumps(js))
    assert rt["joints"][0] is None and rt["joints"][1] == 0.0 and rt["joints"][2] == 0.5
    assert rt["joints"][3] is None and rt["joints"][4] is None and rt["joints"][5] is None

    # Exact wiring check: sendTelemetry delegates directly to dog1::fillJointTelemetry (no inline bypass).
    main_src = (ROOT / "firmware" / "src" / "main.cpp").read_text()
    send_tel = main_src.split("void sendTelemetry", 1)[1].split("\n}\n", 1)[0]
    assert "dog1::fillJointTelemetry(gJoint, now_ms, t.joint_mrad);" in send_tel, send_tel
    assert "t.joint_mrad[" not in send_tel, send_tel

    decisions = (ROOT / "docs" / "decisions.md").read_text()
    d23 = decisions.split("## D23.", 1)[1].split("## D24.", 1)[0]
    assert "-32768" in d23 and ("no reading" in d23.lower() or "unheard" in d23.lower()), d23
    assert "IMU_STALE_MS" in d23 and "kStatusImuStale" in d23 and "range_mm = 0" in d23, d23
    link_h = (ROOT / "firmware" / "include" / "link.h").read_text()
    assert "IMU_STALE_MS" in link_h and "TOF_STALE_MS" in link_h, "OPUS-R10-2: link.h missing IMU/ToF no-reading contract"

    cal = (ROOT / "docs" / "calibration.md").read_text()
    sec2 = cal.split("## 2. First power on the stand", 1)[1].split("## 3.", 1)[0]
    sec3 = cal.split("## 3. Joint zeros", 1)[1].split("## 4.", 1)[0]
    sec6 = cal.split("## 6. Range sensor", 1)[1].split("## 7.", 1)[0]
    assert "dash" in sec2.lower() and "not been heard" in sec2.lower() and "lost its turn" in sec2.lower(), sec2
    assert "dash" in sec3.lower() and "not been heard" in sec3.lower() and "lost its turn" in sec3.lower(), sec3
    assert "**Range** shows `—`" in sec6 and "range_mm = 0" in sec6, sec6


# ---------------------------------------------------------------------------
# DOG1-FIRMWARE-PI-SIM-APP-15 / NEON-1 / OPUS-2 / OPUS-3:
# FlexCAN_T4 RX FIFO + IRQ_CAN3 masking + CTRL2[MRP]=0 + RX drop counter
# ---------------------------------------------------------------------------

def test_can_hw_uses_rx_fifo_interrupt_and_checks_bus_off(tmp_path):
    """NEON-1 / OPUS-2 / OPUS-3 / OPUS-R16-1 / NEON-R16-1 / CARBON-R16-1: can_hw.cpp must use
    single-MB9 strict-FIFO TX from its 64-slot ring (never calling bus.write(), shrinking unused
    vendor TX storage to TX_SIZE_2), reserve MB8 permanently TX_INACTIVE with double TX_INACTIVE
    writes after every MB9 activation per i.MX RT1062 FlexCAN erratum ERR005829, clear MCR[AEN]
    in freeze mode and never write TX_ABORT per i.MX RT1062 FlexCAN erratum ERR009527, mask
    IRQ_CAN3 around all TX state and Bus-Off checks, recover from vendor-stolen IFLAG, clear
    CTRL2[MRP] in freeze mode, tighten RXIMR[8..15], wrap the CAN3 ISR to count BUF7I hardware
    FIFO overflows and reclaim spilled RX_FULL mailboxes (MB9..15, never MB8), count ring-full
    RX drops, and report canhw::rxDropped() on the 1 Hz USB serial line."""
    src = (ROOT / "firmware" / "lib" / "can_hw" / "src" / "can_hw.cpp").read_text()
    assert "TX_SIZE_2" in src and "TX_SIZE_32" not in src
    assert "bus.write(" not in src, "can_hw.cpp must not call FlexCAN_T4::write()"
    q_match = re.search(r"kTxQueueSize\s*=\s*(\d+)u;", src)
    assert q_match and int(q_match.group(1)) >= 64, src
    assert "ERR005829" in src
    assert "ERR009527" in src
    assert "FLEXCAN_MB_CODE_TX_ABORT" not in src, "TX_ABORT triggers i.MX RT1062 erratum ERR009527"
    assert "enableFIFO()" in src
    assert "enableFIFOInterrupt()" in src
    assert "onReceive(" in src
    assert "ESR1" in src
    assert "NVIC_DISABLE_IRQ(IRQ_CAN3)" in src and "NVIC_ENABLE_IRQ(IRQ_CAN3)" in src
    assert "FLEXCAN_CTRL2_MRP" in src
    assert ".events()" not in src, "FlexCAN_T4::events() has a TX duplicate/underflow bug"

    main_src = (ROOT / "firmware" / "src" / "main.cpp").read_text()
    report = main_src.split("lastReport = nowMs;", 1)[1]
    usb_fmt = (ROOT / "firmware" / "src" / "usb_report.cpp").read_text()
    assert "CAN rx dropped" in usb_fmt and "dog1::canhw::rxDropped()" in report

    inc = tmp_path / "inc"
    inc.mkdir()
    (inc / "Arduino.h").write_text(
        r"""#pragma once
#include <stdint.h>
uint32_t millis();
"""
    )
    (inc / "imxrt_flexcan.h").write_text(
        r"""#pragma once
#include <stdint.h>
#include <utility>
#include <vector>

#define CAN3 0x401D8000u
#define IRQ_CAN3 154

#define FLEXCAN_MCR_AEN     (0x00001000u)
#define FLEXCAN_MCR_FRZ_ACK (0x01000000u)
#define FLEXCAN_MCR_HALT    (0x10000000u)
#define FLEXCAN_MCR_FRZ     (0x40000000u)
#define FLEXCAN_CTRL2_MRP   (1UL << 18)
#define FLEXCAN_IFLAG1_BUF7I (0x00000080u)

#define FLEXCAN_MB_CODE_RX_EMPTY    (4u)
#define FLEXCAN_MB_CODE_RX_FULL     (2u)
#define FLEXCAN_MB_CODE_RX_OVERRUN  (6u)
#define FLEXCAN_MB_CODE_TX_INACTIVE (8u)
#define FLEXCAN_MB_CODE_TX_ABORT    (9u)
#define FLEXCAN_MB_CODE_TX_ONCE     (0x0Cu)
#define FLEXCAN_MB_CS_CODE(x)       (((uint32_t)(x) & 0x0Fu) << 24)
#define FLEXCAN_MB_CS_CODE_MASK     (0x0F000000u)
#define FLEXCAN_get_code(cs)        (((cs) & FLEXCAN_MB_CS_CODE_MASK) >> 24)

namespace can_spy {
struct FakeMcr {
  uint32_t val = 15u;  // MAXMB = 15 -> 16 mailboxes (MB0..MB15)
  bool everFrozen = false;
  bool aenModifiedOutsideFreeze = false;
  operator uint32_t() const { return val; }
  FakeMcr& operator|=(uint32_t m) {
    if ((m & FLEXCAN_MCR_AEN) != 0u && (val & FLEXCAN_MCR_FRZ_ACK) == 0u) aenModifiedOutsideFreeze = true;
    val |= m;
    if ((val & (FLEXCAN_MCR_FRZ | FLEXCAN_MCR_HALT)) == (FLEXCAN_MCR_FRZ | FLEXCAN_MCR_HALT)) {
      val |= FLEXCAN_MCR_FRZ_ACK;
      everFrozen = true;
    }
    return *this;
  }
  FakeMcr& operator&=(uint32_t m) {
    if ((~m & FLEXCAN_MCR_AEN) != 0u && (val & FLEXCAN_MCR_FRZ_ACK) == 0u) aenModifiedOutsideFreeze = true;
    val &= m;
    if ((val & FLEXCAN_MCR_HALT) == 0u) val &= ~FLEXCAN_MCR_FRZ_ACK;
    return *this;
  }
};
struct FakeCtrl2 {
  uint32_t val = 0;
  bool modifiedOutsideFreeze = false;
  operator uint32_t() const { return val; }
  FakeCtrl2& operator|=(uint32_t m);
  FakeCtrl2& operator&=(uint32_t m);
};
struct CsWrite {
  uint8_t mb;
  uint32_t code;
};
extern std::vector<CsWrite> gCsLog;
struct FakeMbCs {
  uint8_t mb = 0;
  uint32_t val = 0;
  operator uint32_t() const { return val; }
  FakeMbCs& operator=(uint32_t v) {
    val = v;
    gCsLog.push_back({mb, FLEXCAN_get_code(v)});
    return *this;
  }
  void hwSet(uint32_t v) { val = v; }
};
extern FakeMcr gMcr;
extern FakeCtrl2 gCtrl2;
extern volatile uint32_t gEsr1;
extern volatile uint32_t gIflag1;
extern volatile uint32_t gImask1;
extern volatile uint32_t gTimer;
extern uint32_t gRximr[16];
extern FakeMbCs gMbCs[16];
extern uint32_t gMbId[16];
extern uint32_t gMbW0[16];
extern uint32_t gMbW1[16];
extern bool gIrqEnabled;
extern int gDisableCalls;
extern int gEnableCalls;
extern bool gWriteSawIrqDisabled;
extern bool gWriteAllSawIrqDisabled;
extern int gOrigIsrCalls;
extern bool gOrigIsrSawMb9Flag;
extern bool gOrigIsrSawTxMbUnmasked;
extern bool gStealMb9InOrigIsr;
extern bool gSpillRtrOnMb9InOrigIsr;
extern int gVendorDroppedMb9Frames;
struct FakeIflag {
  uint32_t val = 0;
  operator uint32_t() const { return val; }
  FakeIflag& operator=(uint32_t w1c) {
    // FlexCAN IFLAG1 is write-1-to-clear (W1C).
    val &= ~w1c;
    return *this;
  }
  void hwSet(uint32_t m) { val |= m; }
  void hwReset(uint32_t m) { val = m; }
};
extern FakeIflag gHwIflag1;
}  // namespace can_spy

extern "C" void (*volatile _VectorsRam[200])(void);

#define NVIC_DISABLE_IRQ(irq) do { if ((irq) == IRQ_CAN3) { can_spy::gIrqEnabled = false; ++can_spy::gDisableCalls; } } while (0)
#define NVIC_ENABLE_IRQ(irq)  do { if ((irq) == IRQ_CAN3) { can_spy::gIrqEnabled = true; ++can_spy::gEnableCalls; } } while (0)

#define FLEXCANb_MCR(b)          (can_spy::gMcr)
#define FLEXCANb_CTRL2(b)        (can_spy::gCtrl2)
#define FLEXCANb_ESR1(b)         (can_spy::gEsr1)
#define FLEXCANb_IFLAG1(b)       (can_spy::gHwIflag1)
#define FLEXCANb_IMASK1(b)       (can_spy::gImask1)
#define FLEXCANb_TIMER(b)        (can_spy::gTimer)
#define FLEXCANb_RXIMR(b, n)     (can_spy::gRximr[(n)])
#define FLEXCANb_MBn_CS(b, n)    (can_spy::gMbCs[(n)])
#define FLEXCANb_MBn_ID(b, n)    (can_spy::gMbId[(n)])
#define FLEXCANb_MBn_WORD0(b, n) (can_spy::gMbW0[(n)])
#define FLEXCANb_MBn_WORD1(b, n) (can_spy::gMbW1[(n)])
#define FLEXCANb_MAXMB_SIZE(b)   ((static_cast<uint32_t>(can_spy::gMcr) & 0x7Fu) + 1u)
"""
    )
    (inc / "FlexCAN_T4.h").write_text(
        r"""#pragma once
#include <stdint.h>
#include "imxrt_flexcan.h"

enum FLEXCAN_RXQUEUE_TABLE { RX_SIZE_16 = 16, RX_SIZE_256 = 256 };
enum FLEXCAN_TXQUEUE_TABLE { TX_SIZE_2 = 2 };
enum FLEXCAN_MAILBOX { FIFO = 99 };

struct CAN_message_t {
  uint32_t id = 0;
  struct { bool extended = false; bool remote = false; } flags;
  uint8_t len = 8;
  uint8_t buf[8] = {0};
};
typedef void (*_MB_ptr)(const CAN_message_t&);

namespace can_spy {
extern bool gFifoEnabled;
extern bool gFifoIntEnabled;
extern uint32_t gBaud;
extern _MB_ptr gRxHandler;
extern int gWriteCalls;
void fakeOrigCan3Isr();
}

template<uint32_t _bus, FLEXCAN_RXQUEUE_TABLE _rx, FLEXCAN_TXQUEUE_TABLE _tx>
class FlexCAN_T4 {
 public:
  void begin() {
    _VectorsRam[16 + IRQ_CAN3] = can_spy::fakeOrigCan3Isr;
    can_spy::gMcr |= (FLEXCAN_MCR_FRZ | FLEXCAN_MCR_HALT);
    can_spy::gMcr |= FLEXCAN_MCR_AEN;      // FlexCAN_T4::begin() sets MCR[AEN]=1 (FlexCAN_T4.tpp:166)
    can_spy::gCtrl2 |= FLEXCAN_CTRL2_MRP;  // FlexCAN_T4::begin() sets MRP=1
    can_spy::gMcr &= ~FLEXCAN_MCR_HALT;
    can_spy::gIrqEnabled = true;
  }
  void setBaudRate(uint32_t b) { can_spy::gBaud = b; }
  void enableFIFO(bool s = true) {
    can_spy::gFifoEnabled = s;
    for (int i = 0; i < 16; ++i) can_spy::gRximr[i] = 0u;
    for (int i = 8; i < 16; ++i) can_spy::gMbCs[i].hwSet(FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_TX_INACTIVE));
  }
  void enableFIFOInterrupt(bool s = true) { can_spy::gFifoIntEnabled = s; }
  void onReceive(FLEXCAN_MAILBOX mb, _MB_ptr h) { if (mb == FIFO) can_spy::gRxHandler = h; }
  // Mimic FlexCAN_T4 bug: returns 1 even on Bus-Off (bool(-2) == true -> 1).
  int write(const CAN_message_t&) {
    ++can_spy::gWriteCalls;
    can_spy::gWriteSawIrqDisabled = !can_spy::gIrqEnabled;
    if (can_spy::gIrqEnabled) can_spy::gWriteAllSawIrqDisabled = false;
    return 1;
  }
  int read(CAN_message_t&) { return 0; }
};
"""
    )
    harness = tmp_path / "can_harness.cpp"
    harness.write_text(
        r"""#include <cstdio>
#include <cstring>
#include "FlexCAN_T4.h"
#include "can_hw.h"

extern "C" void (*volatile _VectorsRam[200])(void) = {};

namespace can_spy {
FakeMcr gMcr{};
FakeCtrl2 gCtrl2{};
std::vector<CsWrite> gCsLog;
volatile uint32_t gEsr1 = 0;
volatile uint32_t gIflag1 = 0;
volatile uint32_t gImask1 = 0;
volatile uint32_t gTimer = 0;
uint32_t gRximr[16] = {};
FakeMbCs gMbCs[16] = {};
uint32_t gMbId[16] = {};
uint32_t gMbW0[16] = {};
uint32_t gMbW1[16] = {};
bool gIrqEnabled = false;
int gDisableCalls = 0;
int gEnableCalls = 0;
bool gWriteSawIrqDisabled = false;
bool gWriteAllSawIrqDisabled = true;
int gOrigIsrCalls = 0;
bool gOrigIsrSawMb9Flag = false;
bool gOrigIsrSawTxMbUnmasked = false;
bool gStealMb9InOrigIsr = false;
bool gSpillRtrOnMb9InOrigIsr = false;
int gVendorDroppedMb9Frames = 0;
FakeIflag gHwIflag1{};
bool gFifoEnabled = false;
bool gFifoIntEnabled = false;
uint32_t gBaud = 0;
_MB_ptr gRxHandler = nullptr;
int gWriteCalls = 0;
uint32_t gNowMs = 1000u;

FakeCtrl2& FakeCtrl2::operator|=(uint32_t m) {
  if ((static_cast<uint32_t>(gMcr) & FLEXCAN_MCR_FRZ_ACK) == 0u) modifiedOutsideFreeze = true;
  val |= m;
  return *this;
}
FakeCtrl2& FakeCtrl2::operator&=(uint32_t m) {
  if ((static_cast<uint32_t>(gMcr) & FLEXCAN_MCR_FRZ_ACK) == 0u) modifiedOutsideFreeze = true;
  val &= m;
  return *this;
}

void fakeOrigCan3Isr() {
  ++gOrigIsrCalls;
  if ((gImask1 & 0x0000FF00u) != 0u) {
    gOrigIsrSawTxMbUnmasked = true;
  }
  if ((static_cast<uint32_t>(gHwIflag1) & (1UL << 9)) != 0u) {
    gOrigIsrSawMb9Flag = true;
  }
  if (gStealMb9InOrigIsr) {
    // Simulate MB9 completing between can3IsrWrapper's IFLAG check and FlexCAN_T4's snapshot:
    // hardware transitions MB9 to TX_INACTIVE and vendor ISR clears IFLAG1[9] without pumping gTxQueue.
    gMbCs[9].hwSet(FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_TX_INACTIVE));
    gHwIflag1 = (1UL << 9);
    gStealMb9InOrigIsr = false;
  }
  if (gSpillRtrOnMb9InOrigIsr) {
    // NEON-R18-1: simulate MB9 completing an RTR frame + RX FIFO overflow spilling an ODrive reply
    // into MB9 (RX_FULL) during FlexCAN_T4::flexcan_interrupt().
    gMbId[9] = (0x0C9u << 18);
    gMbW0[9] = 0xDEADBEEFu;
    gMbW1[9] = 0xCAFEBABEu;
    gMbCs[9].hwSet(FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_RX_FULL) | (8u << 16));
    gHwIflag1.hwSet((1UL << 9) | FLEXCAN_IFLAG1_BUF7I);
    gSpillRtrOnMb9InOrigIsr = false;
  }
  // Mimic FlexCAN_T4::flexcan_interrupt() (FlexCAN_T4.tpp:1192-1239): snapshot IMASK1 & IFLAG1,
  // clear BUF7I, and for each unmasked flagged MB8..15 convert RX_FULL/RX_OVERRUN back to RX_EMPTY!
  const uint32_t imask = gImask1;
  const uint32_t iflag = static_cast<uint32_t>(gHwIflag1);
  gHwIflag1 = FLEXCAN_IFLAG1_BUF7I;
  for (uint8_t mb = 8u; mb < 16u; ++mb) {
    if ((imask & (1UL << mb)) == 0u) continue;
    if ((iflag & (1UL << mb)) == 0u) continue;
    const uint32_t code = FLEXCAN_get_code(gMbCs[mb]);
    if (code == FLEXCAN_MB_CODE_RX_FULL || code == FLEXCAN_MB_CODE_RX_OVERRUN) {
      gMbCs[mb].hwSet(FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_RX_EMPTY));  // FlexCAN_T4 permanent TX MB leak!
      if (mb == 9u) ++gVendorDroppedMb9Frames;
    }
    gHwIflag1 = (1UL << mb);
  }
}
}  // namespace can_spy

uint32_t millis() { return can_spy::gNowMs; }

#define CHECK(c, m) do { if (!(c)) { std::fprintf(stderr, "FAIL: %s\n", m); return 1; } } while (0)

int main() {
  for (uint8_t i = 0; i < 16u; ++i) can_spy::gMbCs[i].mb = i;
  dog1::canhw::begin(1000000u);
  CHECK(can_spy::gBaud == 1000000u, "baud not set");
  CHECK(can_spy::gFifoEnabled && can_spy::gFifoIntEnabled, "RX FIFO + interrupt not enabled");
  CHECK(can_spy::gRxHandler != nullptr, "FIFO onReceive handler not registered");

  // NEON-1 + OPUS-R16-1 + CARBON-R16-1: CTRL2[MRP] and MCR[AEN] (ERR009527) cleared in freeze,
  // freeze exited, TX MB RXIMR tightened, and IMASK1[15:8] enables ONLY MB9 (MB8 reserved ERR005829 dummy).
  CHECK(!can_spy::gCtrl2.modifiedOutsideFreeze, "CTRL2 modified outside FlexCAN freeze mode");
  CHECK(!can_spy::gMcr.aenModifiedOutsideFreeze, "MCR[AEN] modified outside FlexCAN freeze mode");
  CHECK((static_cast<uint32_t>(can_spy::gMcr) & FLEXCAN_MCR_AEN) == 0u,
        "MCR[AEN] must be cleared in freeze mode (NXP ERR009527)");
  CHECK((static_cast<uint32_t>(can_spy::gCtrl2) & FLEXCAN_CTRL2_MRP) == 0u, "CTRL2[MRP] must be cleared");
  CHECK((static_cast<uint32_t>(can_spy::gMcr) & FLEXCAN_MCR_FRZ_ACK) == 0u, "must exit freeze mode after CTRL2 update");
  CHECK((can_spy::gImask1 & 0x0000FF00u) == (1u << 9), "IMASK1[15:8] must enable only MB9 (not MB8 or MB10..15)");
  CHECK(FLEXCAN_get_code(can_spy::gMbCs[8]) == FLEXCAN_MB_CODE_TX_INACTIVE, "MB8 must start TX_INACTIVE");
  for (int i = 0; i < 8; ++i) CHECK(can_spy::gRximr[i] == 0u, "RX FIFO RXIMR[0..7] must stay match-all (0)");
  for (int i = 8; i < 16; ++i) CHECK(can_spy::gRximr[i] == 0xFFFFFFFFu, "TX mailbox RXIMR[8..15] must not stay match-all");

  // Inject a 64-frame standard burst + 4 extended frames.
  for (uint32_t i = 0; i < 64u; ++i) {
    can_spy::gNowMs = 1000u + i;
    CAN_message_t m{};
    m.id = 0x100u + i;
    m.len = 8;
    m.buf[0] = static_cast<uint8_t>(i);
    can_spy::gRxHandler(m);
  }
  for (uint32_t i = 0; i < 4u; ++i) {
    CAN_message_t ext{};
    ext.id = 0x123456u + i;
    ext.flags.extended = true;
    ext.len = 8;
    can_spy::gRxHandler(ext);
  }
  dog1::odrive::Frame out{};
  for (uint32_t i = 0; i < 64u; ++i) {
    CHECK(dog1::canhw::read(out), "dropped frame in 64-frame burst");
    CHECK(out.id == 0x100u + i && out.data[0] == static_cast<uint8_t>(i), "frame order/payload mismatch");
    CHECK(out.rx_ms == 1000u + i, "onRx arrival timestamp mismatch");
  }
  CHECK(!dog1::canhw::read(out), "extended frames must be filtered out");
  CHECK(dog1::canhw::rxDropped() == 0u, "rxDropped must start at 0");

  // OPUS-3: push 300 frames without read() -> 255 delivered in order, rxDropped == 45.
  for (uint32_t i = 0; i < 300u; ++i) {
    CAN_message_t m{};
    m.id = 0x200u + i;
    m.len = 8;
    m.buf[0] = static_cast<uint8_t>(i & 0xFFu);
    m.buf[1] = static_cast<uint8_t>((i >> 8) & 0xFFu);
    can_spy::gRxHandler(m);
  }
  CHECK(dog1::canhw::rxDropped() == 45u, "ring-full overflow of 300 frames into 255-usable ring must count 45 drops");
  for (uint32_t i = 0; i < 255u; ++i) {
    CHECK(dog1::canhw::read(out), "must deliver first 255 frames in order");
    CHECK(out.id == 0x200u + i && out.data[0] == static_cast<uint8_t>(i & 0xFFu), "overflow frame order mismatch");
  }
  CHECK(!dog1::canhw::read(out), "ring must be empty after draining 255 frames");

  // OPUS-3 + NEON-1: wrapper ISR must count BUF7I overflow before FlexCAN_T4 clears it AND
  // reclaim an RTR-hijacked RX_FULL TX mailbox (MB10) back to TX_INACTIVE while delivering the frame.
  CHECK(_VectorsRam[16 + IRQ_CAN3] != nullptr && _VectorsRam[16 + IRQ_CAN3] != can_spy::fakeOrigCan3Isr,
        "CAN3 ISR wrapper must be installed");
  can_spy::gHwIflag1.hwReset(FLEXCAN_IFLAG1_BUF7I | (1UL << 10));
  can_spy::gMbCs[10].hwSet(FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_RX_FULL) | (8u << 16));
  can_spy::gMbId[10] = (0x0A9u << 18);  // node 5 Get_Encoder_Estimates reply
  can_spy::gMbW0[10] = 0x11223344u;
  can_spy::gMbW1[10] = 0x55667788u;
  _VectorsRam[16 + IRQ_CAN3]();
  CHECK(can_spy::gOrigIsrCalls == 1, "wrapper ISR must chain to FlexCAN_T4 ISR");
  CHECK(dog1::canhw::rxDropped() == 46u, "hardware FIFO overflow BUF7I must increment rxDropped");
  CHECK(FLEXCAN_get_code(can_spy::gMbCs[10]) == FLEXCAN_MB_CODE_TX_INACTIVE,
        "hijacked TX mailbox MB10 must be reclaimed to TX_INACTIVE, not leaked as RX_EMPTY");
  CHECK(dog1::canhw::read(out), "frame stolen into MB10 must be forwarded to RX ring");
  CHECK(out.id == 0x0A9u && out.len == 8u && out.data[0] == 0x11u && out.data[7] == 0x88u,
        "reclaimed MB10 frame payload/id mismatch");

  // NEON-1 / OPUS-2: Bus-Off & healthy write() must mask IRQ_CAN3 and re-enable on both paths.
  CHECK(dog1::canhw::txIdle(), "fresh CAN TX must start idle");
  dog1::odrive::Frame tx{};
  tx.id = 0x02C;
  tx.len = 8;
  can_spy::gEsr1 = 0x20u;
  CHECK(can_spy::gIrqEnabled, "IRQ_CAN3 must be enabled before Bus-Off write");
  CHECK(!dog1::canhw::write(tx), "write() must return false during CAN Bus-Off");
  CHECK(can_spy::gIrqEnabled, "IRQ_CAN3 must be re-enabled on Bus-Off return path");
  CHECK(dog1::canhw::txIdle(), "Bus-Off rejected write must leave txIdle() true");

  // R17 (OPUS-R16-1): Single-MB9 strict FIFO TX + ERR005829 MB8 double TX_INACTIVE + txIdle() + abortTx().
  can_spy::gCsLog.clear();
  can_spy::gEsr1 = 0x00u;
  const int disBefore = can_spy::gDisableCalls;
  const int enaBefore = can_spy::gEnableCalls;
  dog1::odrive::Frame clear1{};
  clear1.id = (1u << 5) | 0x18u;  // Clear_Errors node 1 (low priority ID)
  clear1.len = 0;
  dog1::odrive::Frame clear2{};
  clear2.id = (2u << 5) | 0x18u;
  clear2.len = 0;
  dog1::odrive::Frame cl1{};
  cl1.id = (1u << 5) | 0x07u;     // Set_Axis_State(CLOSED_LOOP)
  cl1.len = 4;
  CHECK(dog1::canhw::write(clear1), "first TX frame loads MB9");
  CHECK(can_spy::gWriteCalls == 0, "FlexCAN_T4::write() must never be called");
  CHECK(can_spy::gDisableCalls > disBefore && can_spy::gEnableCalls > enaBefore && can_spy::gIrqEnabled,
        "write() must mask and unmask IRQ_CAN3");
  CHECK(FLEXCAN_get_code(can_spy::gMbCs[9]) == FLEXCAN_MB_CODE_TX_ONCE, "first frame must arm MB9 TX_ONCE");
  CHECK((can_spy::gMbId[9] >> 18) == clear1.id, "MB9 ID mismatch");
  CHECK(!dog1::canhw::txIdle(), "txIdle() must be false while MB9 is TX_ONCE");
  CHECK(dog1::canhw::write(clear2) && dog1::canhw::write(cl1), "queued frames must enter software FIFO");
  // MB8 and MB10..15 must remain TX_INACTIVE (single-MB9 strict FIFO + ERR005829 MB8 dummy).
  CHECK(FLEXCAN_get_code(can_spy::gMbCs[8]) == FLEXCAN_MB_CODE_TX_INACTIVE, "MB8 must remain TX_INACTIVE");
  for (int mb = 10; mb < 16; ++mb) {
    CHECK(FLEXCAN_get_code(can_spy::gMbCs[mb]) == FLEXCAN_MB_CODE_TX_INACTIVE, "MB10..15 must remain inactive");
  }

  // CARBON-R16-1 (NXP ERR009527): Simulate abortTx() on Mode::Fault followed by estopAll():
  // stale queued clear2/cl1 are discarded, active MB9 stays TX_ONCE (NEVER written TX_ABORT!)
  // to finish its <=130 us wire frame, and its completion ISR pumps estop1..2 immediately in FIFO order!
  dog1::canhw::abortTx();
  CHECK(FLEXCAN_get_code(can_spy::gMbCs[9]) == FLEXCAN_MB_CODE_TX_ONCE,
        "abortTx() must leave active MB9 TX_ONCE to finish without TX_ABORT (ERR009527)");
  CHECK(!dog1::canhw::txIdle(), "txIdle() must remain false while in-flight MB9 frame finishes");
  dog1::odrive::Frame estop1{};
  estop1.id = (1u << 5) | 0x02u;
  estop1.len = 0;
  dog1::odrive::Frame estop2{};
  estop2.id = (2u << 5) | 0x02u;
  estop2.len = 0;
  CHECK(dog1::canhw::write(estop1) && dog1::canhw::write(estop2), "estop frames queue cleanly behind in-flight MB9");

  // Hardware finishes in-flight clear1 on MB9 (CODE -> TX_INACTIVE, sets IFLAG1[9]).
  can_spy::gOrigIsrSawMb9Flag = false;
  can_spy::gMbCs[9].hwSet(FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_TX_INACTIVE));
  can_spy::gHwIflag1.hwSet(1UL << 9);
  _VectorsRam[16 + IRQ_CAN3]();
  CHECK(!can_spy::gOrigIsrSawMb9Flag, "can3IsrWrapper must consume MB9 IFLAG before chaining to FlexCAN_T4");
  CHECK(FLEXCAN_get_code(can_spy::gMbCs[9]) == FLEXCAN_MB_CODE_TX_ONCE, "ISR must pump estop1 immediately after in-flight frame");
  CHECK((can_spy::gMbId[9] >> 18) == estop1.id, "estop1 must be transmitted next (not stale clear2/cl1)");
  CHECK(!dog1::canhw::txIdle(), "txIdle() false while estop1 transmitting and estop2 queued");

  // OPUS-R16-1 defense-in-depth (a): vendor ISR steals MB9 IFLAG between our check and its snapshot!
  // Without post-chain kick, estop2 would stay stranded in gTxQueue while MB9 sits TX_INACTIVE.
  can_spy::gStealMb9InOrigIsr = true;
  _VectorsRam[16 + IRQ_CAN3]();
  CHECK(FLEXCAN_get_code(can_spy::gMbCs[9]) == FLEXCAN_MB_CODE_TX_ONCE && (can_spy::gMbId[9] >> 18) == estop2.id,
        "ISR post-chain kick must recover and pump estop2 after vendor stole IFLAG");
  CHECK(!dog1::canhw::txIdle(), "txIdle() false while estop2 transmitting");

  // Hardware completes estop2 (even as RTR -> RX_EMPTY) -> ISR leaves MB9 TX_INACTIVE and txIdle() becomes true!
  can_spy::gMbCs[9].hwSet(FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_RX_EMPTY));
  can_spy::gHwIflag1.hwSet(1UL << 9);
  _VectorsRam[16 + IRQ_CAN3]();
  CHECK(FLEXCAN_get_code(can_spy::gMbCs[9]) == FLEXCAN_MB_CODE_TX_INACTIVE, "ISR must restore MB9 to TX_INACTIVE");
  CHECK(dog1::canhw::txIdle(), "txIdle() must be true once queue and MB9 are idle");

  // OPUS-R16-1 defense-in-depth (b): write() recovery when MB9 is TX_INACTIVE with IFLAG clear and ring non-empty.
  dog1::odrive::Frame fA{}, fB{}, fC{};
  fA.id = (3u << 5) | 0x0Cu; fA.len = 8;
  fB.id = (4u << 5) | 0x0Cu; fB.len = 8;
  fC.id = (5u << 5) | 0x0Cu; fC.len = 8;
  CHECK(dog1::canhw::write(fA), "fA loads MB9");
  CHECK(dog1::canhw::write(fB), "fB queues behind fA");
  // Simulate vendor having stolen fA's completion IFLAG leaving MB9 TX_INACTIVE with fB stranded in ring.
  can_spy::gMbCs[9].hwSet(FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_TX_INACTIVE));
  can_spy::gHwIflag1 = (1UL << 9);
  CHECK(dog1::canhw::write(fC), "write(fC) must kick stranded fB first and queue fC");
  CHECK(FLEXCAN_get_code(can_spy::gMbCs[9]) == FLEXCAN_MB_CODE_TX_ONCE && (can_spy::gMbId[9] >> 18) == fB.id,
        "write() kick must transmit stranded head fB before fC (strict FIFO)");
  can_spy::gMbCs[9].hwSet(FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_TX_INACTIVE));
  can_spy::gHwIflag1.hwSet(1UL << 9);
  _VectorsRam[16 + IRQ_CAN3]();
  CHECK(FLEXCAN_get_code(can_spy::gMbCs[9]) == FLEXCAN_MB_CODE_TX_ONCE && (can_spy::gMbId[9] >> 18) == fC.id,
        "ISR must transmit fC after kicked fB completes");
  can_spy::gMbCs[9].hwSet(FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_TX_INACTIVE));
  can_spy::gHwIflag1.hwSet(1UL << 9);
  _VectorsRam[16 + IRQ_CAN3]();
  CHECK(dog1::canhw::txIdle(), "txIdle() must be true after fC completes");

  // CARBON-R16-1: abortTx() also reclaims MB9 immediately when IFLAG1[9] is already set (or MB9 is RX_EMPTY).
  CHECK(dog1::canhw::write(fA) && dog1::canhw::write(fB), "re-arm MB9 + queue fB");
  can_spy::gMbCs[9].hwSet(FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_TX_INACTIVE));
  can_spy::gHwIflag1.hwSet(1UL << 9);
  dog1::canhw::abortTx();
  CHECK((static_cast<uint32_t>(can_spy::gHwIflag1) & (1UL << 9)) == 0u, "abortTx() must clear completed IFLAG1[9]");
  CHECK(dog1::canhw::txIdle(), "abortTx() must reclaim already-completed MB9 immediately");
  CHECK(dog1::canhw::write(estop1), "estop1 loads directly into reclaimed idle MB9");
  CHECK((can_spy::gMbId[9] >> 18) == estop1.id, "estop1 must take MB9 directly (stale fB discarded)");
  // Simulate RTR completion with IFLAG already cleared (RX_EMPTY) -> abortTx() reclaims to TX_INACTIVE.
  can_spy::gMbCs[9].hwSet(FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_RX_EMPTY));
  dog1::canhw::abortTx();
  CHECK(FLEXCAN_get_code(can_spy::gMbCs[9]) == FLEXCAN_MB_CODE_TX_INACTIVE && dog1::canhw::txIdle(),
        "abortTx() must reclaim non-TX_ONCE MB9 (e.g. RX_EMPTY) to TX_INACTIVE");

  // NEON-R18-1: RTR completion + RX FIFO overflow spill onto MB9 during FlexCAN_T4::flexcan_interrupt().
  // can3IsrWrapper() must mask IMASK1[15:8] across gFlexCanIsr(), restore IMASK1[9] afterwards,
  // forward the spilled reply to onRx(), and immediately pump queued TX without wedging MB9 in RX_EMPTY.
  dog1::odrive::Frame rtrReq{};
  rtrReq.id = 0x0C9u;
  rtrReq.len = 0;
  rtrReq.rtr = true;
  dog1::odrive::Frame txAfterRtr{};
  txAfterRtr.id = (6u << 5) | 0x0Cu;
  txAfterRtr.len = 8;
  CHECK(dog1::canhw::write(rtrReq), "rtrReq loads MB9");
  CHECK(dog1::canhw::write(txAfterRtr), "txAfterRtr queues behind active RTR on MB9");
  CHECK(FLEXCAN_get_code(can_spy::gMbCs[9]) == FLEXCAN_MB_CODE_TX_ONCE, "MB9 must be TX_ONCE for RTR");
  can_spy::gOrigIsrSawTxMbUnmasked = false;
  can_spy::gVendorDroppedMb9Frames = 0;
  can_spy::gSpillRtrOnMb9InOrigIsr = true;
  _VectorsRam[16 + IRQ_CAN3]();
  CHECK(!can_spy::gOrigIsrSawTxMbUnmasked,
        "can3IsrWrapper() must mask IMASK1[15:8] across FlexCAN_T4::flexcan_interrupt() (NEON-R18-1)");
  CHECK((can_spy::gImask1 & 0x0000FF00u) == (1u << 9),
        "can3IsrWrapper() must restore IMASK1[9] after FlexCAN_T4::flexcan_interrupt()");
  CHECK(can_spy::gVendorDroppedMb9Frames == 0,
        "FlexCAN_T4::flexcan_interrupt() must never drop an RTR-spilled frame on MB9");
  CHECK(dog1::canhw::read(out), "RTR-spilled reply on MB9 during vendor ISR must be forwarded to RX ring");
  CHECK(out.id == 0x0C9u && out.len == 8u && out.data[0] == 0xDEu && out.data[7] == 0xBEu,
        "spilled MB9 reply id/payload mismatch");
  CHECK(FLEXCAN_get_code(can_spy::gMbCs[9]) == FLEXCAN_MB_CODE_TX_ONCE && (can_spy::gMbId[9] >> 18) == txAfterRtr.id,
        "post-chain serviceTxMb() must reclaim MB9 and pump queued txAfterRtr immediately");
  can_spy::gMbCs[9].hwSet(FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_TX_INACTIVE));
  can_spy::gHwIflag1.hwSet(1UL << 9);
  _VectorsRam[16 + IRQ_CAN3]();
  CHECK(FLEXCAN_get_code(can_spy::gMbCs[9]) == FLEXCAN_MB_CODE_TX_INACTIVE && dog1::canhw::txIdle(),
        "MB9 must return to TX_INACTIVE and txIdle() == true after txAfterRtr completes");

  // NEON-R18-1 defense-in-depth: write() also reclaims MB9 if it is ever left RX_EMPTY with IFLAG1[9] == 0.
  can_spy::gMbCs[9].hwSet(FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_RX_EMPTY));
  can_spy::gHwIflag1 = (1UL << 9);
  CHECK(dog1::canhw::write(txAfterRtr), "write() must reclaim stray RX_EMPTY MB9 and transmit immediately");
  CHECK(FLEXCAN_get_code(can_spy::gMbCs[9]) == FLEXCAN_MB_CODE_TX_ONCE && (can_spy::gMbId[9] >> 18) == txAfterRtr.id,
        "write() must arm MB9 TX_ONCE after reclaiming RX_EMPTY");
  can_spy::gMbCs[9].hwSet(FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_TX_INACTIVE));
  can_spy::gHwIflag1.hwSet(1UL << 9);
  _VectorsRam[16 + IRQ_CAN3]();
  CHECK(dog1::canhw::txIdle(), "txIdle() must be true after reclaimed write completes");

  // Verify ERR005829 + ERR009527 CS write log invariants across every write(), abortTx(), and ISR activation:
  // - TX_ABORT (0b1001) is NEVER written to any mailbox (ERR009527).
  // - MB8 is NEVER written with anything other than TX_INACTIVE (ERR005829).
  // - TX_ONCE is ONLY ever written to MB9.
  // - Every single (MB9, TX_ONCE) is immediately followed by exactly two (MB8, TX_INACTIVE) writes.
  int txOnceCount = 0;
  for (size_t i = 0; i < can_spy::gCsLog.size(); ++i) {
    const auto& e = can_spy::gCsLog[i];
    CHECK(e.code != FLEXCAN_MB_CODE_TX_ABORT, "TX_ABORT must never be written to any mailbox (ERR009527)");
    if (e.mb == 8u) {
      CHECK(e.code == FLEXCAN_MB_CODE_TX_INACTIVE, "MB8 must only ever be written TX_INACTIVE (ERR005829)");
    }
    if (e.code == FLEXCAN_MB_CODE_TX_ONCE) {
      ++txOnceCount;
      CHECK(e.mb == 9u, "TX_ONCE activation must occur on MB9 only");
      CHECK(i + 2u < can_spy::gCsLog.size(), "missing ERR005829 double TX_INACTIVE writes after TX_ONCE");
      CHECK(can_spy::gCsLog[i + 1u].mb == 8u && can_spy::gCsLog[i + 1u].code == FLEXCAN_MB_CODE_TX_INACTIVE,
            "first post-TX_ONCE write must be MB8 TX_INACTIVE (ERR005829)");
      CHECK(can_spy::gCsLog[i + 2u].mb == 8u && can_spy::gCsLog[i + 2u].code == FLEXCAN_MB_CODE_TX_INACTIVE,
            "second post-TX_ONCE write must be MB8 TX_INACTIVE (ERR005829)");
      if (i + 3u < can_spy::gCsLog.size()) {
        CHECK(!(can_spy::gCsLog[i + 3u].mb == 8u && can_spy::gCsLog[i + 3u].code == FLEXCAN_MB_CODE_TX_INACTIVE),
              "expected exactly two MB8 TX_INACTIVE writes after TX_ONCE");
      }
    }
  }
  CHECK(txOnceCount == 11, "expected 11 MB9 TX_ONCE activations across write(), ISR reload, kick, RTR spill, and reclaim paths");

  std::printf("OK\n");
  return 0;
}
"""
    )
    exe = tmp_path / "can_test"
    cxx = os.environ.get("CXX", "c++")
    subprocess.run(
        [
            cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
            f"-I{inc}",
            f"-I{ROOT / 'firmware' / 'include'}",
            f"-I{ROOT / 'firmware' / 'lib' / 'can_hw' / 'src'}",
            str(ROOT / "firmware" / "lib" / "can_hw" / "src" / "can_hw.cpp"),
            str(harness),
            "-o", str(exe),
        ],
        check=True,
    )
    res = subprocess.run([str(exe)], capture_output=True, text=True, timeout=5)
    assert res.returncode == 0 and res.stdout.strip() == "OK", (res.stdout, res.stderr)


# ---------------------------------------------------------------------------
# DOG1-FIRMWARE-PI-SIM-APP-16: forwardKinematics rejects non-finite q.abad
# ---------------------------------------------------------------------------

def test_forward_kinematics_rejects_nonfinite_abad():
    """DOG1-FIRMWARE-PI-SIM-APP-16: forwardKinematics() must return false for NaN or +/-inf q.abad."""
    from sim import firmware_lib as fw

    for bad in (float("nan"), float("inf"), float("-inf")):
        assert fw.fk(0, [bad, 0.0, 0.0]) is None, bad


# ---------------------------------------------------------------------------
# DOG1-FIRMWARE-PI-SIM-APP-7: sim_server D44 arm-pose & 1 rad/s settling parity
# ---------------------------------------------------------------------------

def test_sim_server_enforces_d44_arm_pose_and_1rad_s_settling():
    """DOG1-FIRMWARE-PI-SIM-APP-7: SimRobot must mirror firmware D44 arm_pose_allowed rejection,
    1 rad/s arming settling, and 1 rad/s Joint <-> Stand/Trot settling."""
    import math
    import socket

    import mujoco
    import numpy as np

    from cad import parameters as P
    from dog1_pi.link import FLAG_ENABLE, FLAG_RESUME, Command, GaitMode, i16
    from sim import firmware_lib as fw
    from sim import model as M
    from sim.sim_server import MODE_ACTIVE, MODE_FAULT, MODE_HOLDING, SimRobot

    a, b = socket.socketpair()
    for s in (a, b):
        s.setblocking(False)
    try:
        robot = SimRobot(b, lambda _: None, fps=0.0)
        robot._setup()

        # (A) Fold FR leg outside arm_pose_allowed -> arming must fault Pose (3) on node 4 (FR ab/ad).
        folded = np.radians([0.0, 80.0, -70.0])
        assert not fw.arm_pose_allowed(1, folded)
        for j, val in zip(("abad", "a", "b"), folded):
            robot.data.qpos[robot.model.joint(f"FR_{j}").qposadr[0]] = float(val)
        robot.ctl.targets["FR"] = folded.copy()
        mujoco.mj_forward(robot.model, robot.data)

        a.send(Command(seq=1, flags=0, gait=GaitMode.STAND).encode())
        for _ in range(12):
            robot._tick()
        a.send(Command(seq=2, flags=FLAG_ENABLE, gait=GaitMode.STAND).encode())
        for _ in range(5):
            robot._tick()
        assert robot.mode == MODE_FAULT, f"expected Pose fault on folded FR leg, got mode {robot.mode}"
        assert (robot.sup.fault(), robot.sup.fault_node()) == (3, 4), (robot.sup.fault(), robot.sup.fault_node())

        # (B) Fresh robot in an allowed pose offset from neutral -> Idle->Active MUST capture
        # measured qpos into targets (do NOT hand-set ctl.targets; OPUS-R4-6 M1) and settle <= 1 rad/s.
        robot = SimRobot(b, lambda _: None, fps=0.0)
        robot._setup()
        stance = M.stand_joints()
        offset_q = {leg: stance[leg] + np.radians([0.0, -15.0, 15.0]) for leg in M.LEGS}
        assert all(fw.allowed(i, offset_q[leg]) for i, leg in enumerate(M.LEGS))

        # Let supervisor see initial disable in Idle while ctl.targets remains at stale stance.
        a.send(Command(seq=3, flags=0, gait=GaitMode.STAND).encode())
        for _ in range(12):
            robot._tick()

        # Place measured leg qpos at offset_q while leaving ctl.targets stale at stance.
        for leg, q in offset_q.items():
            M.set_leg(robot.model, robot.data, leg, q)
        mujoco.mj_forward(robot.model, robot.data)
        stale_gap = max(float(np.abs(robot.ctl.targets[leg] - offset_q[leg]).max()) for leg in M.LEGS)
        assert stale_gap > math.radians(10.0), "setup must leave ctl.targets stale before arming"

        a.send(Command(seq=4, flags=FLAG_ENABLE, gait=GaitMode.STAND).encode())
        # First tick with enable transitions Idle -> Active and must capture measured qpos (< 1 deg)
        # with exact zero drift while closed_loop_confirmed() is still False (CARBON-R49-1).
        robot._tick()
        assert robot.mode == MODE_ACTIVE and robot.settling is True
        assert robot.sup.closed_loop_confirmed() is False
        captured_targets = np.concatenate([robot.ctl.targets[leg] for leg in M.LEGS])
        measured_offset = np.concatenate([offset_q[leg] for leg in M.LEGS])
        stance_vec = np.concatenate([stance[leg] for leg in M.LEGS])
        assert np.allclose(captured_targets, measured_offset, atol=1e-12), (
            f"CARBON-R49-1 / OPUS-R4-6 M1: Idle->Active target drifted before closed_loop_confirmed() "
            f"(max err {float(np.abs(captured_targets - measured_offset).max()):.6f} rad)"
        )
        assert float(np.abs(captured_targets - stance_vec).max()) > math.radians(10.0), (
            "OPUS-R4-6 M1: ctl.targets stayed at stale stance instead of captured pose"
        )

        # Wait for closed_loop_confirmed() so active control ticks begin settling; targets MUST stay
        # frozen at captured_targets (exact 0.000 rad drift) on every pre-heartbeat tick (CARBON-R49-1).
        pre_cl_ticks = 0
        for _ in range(15):
            if robot.sup.closed_loop_confirmed():
                break
            robot._tick()
            if not robot.sup.closed_loop_confirmed():
                pre_cl_ticks += 1
                cur = np.concatenate([robot.ctl.targets[leg] for leg in M.LEGS])
                assert np.allclose(cur, captured_targets, atol=1e-12), (
                    f"CARBON-R49-1: targets drifted before closed_loop_confirmed() at t={robot.ctl.t_ms}ms "
                    f"(max drift {float(np.abs(cur - captured_targets).max()):.6f} rad)"
                )
        assert pre_cl_ticks >= 5, f"expected pre-heartbeat ticks before closed_loop_confirmed(), got {pre_cl_ticks}"
        assert robot.mode == MODE_ACTIVE and robot.sup.closed_loop_confirmed()
        arm_step = P.ARM_SPEED_MAX_RAD_S * robot.ctl.dt
        peak_step = 0.0
        for _ in range(30):
            prev = np.concatenate([robot.ctl.targets[leg] for leg in M.LEGS])
            robot._tick()
            cur = np.concatenate([robot.ctl.targets[leg] for leg in M.LEGS])
            step = float(np.abs(cur - prev).max())
            peak_step = max(peak_step, step)
            if step > 1e-6:
                assert step <= arm_step + 1e-5, f"arming slewed at {step / robot.ctl.dt:.2f} rad/s (expected <= 1.0)"
        assert robot.mode == MODE_ACTIVE and peak_step >= 0.5 * arm_step and robot.settling is True

        # Finish settling into Stand.
        seq = 5
        for k in range(600):
            if k % 50 == 0:
                a.send(Command(seq=seq & 0xFF, flags=FLAG_ENABLE, gait=GaitMode.STAND).encode())
                seq += 1
            robot._tick()
            if not robot.settling:
                break
        assert robot.settling is False

        # (C) Stand -> Joint with a +0.3 rad step must settle at 1 rad/s (not snap at 15 rad/s).
        req = {leg: stance[leg].copy() for leg in M.LEGS}
        req["FL"][1] += 0.3
        assert fw.allowed(0, req["FL"])
        jmrad = tuple(i16(1000.0 * float(v)) for leg in M.LEGS for v in req[leg])
        a.send(Command(seq=seq & 0xFF, flags=FLAG_ENABLE, gait=GaitMode.JOINT, joint_mrad=jmrad).encode())
        seq += 1
        moved_joint = False
        for _ in range(20):
            prev = np.concatenate([robot.ctl.targets[leg] for leg in M.LEGS])
            robot._tick()
            cur = np.concatenate([robot.ctl.targets[leg] for leg in M.LEGS])
            step = float(np.abs(cur - prev).max())
            if step > 1e-6:
                moved_joint = True
                assert step <= arm_step + 1e-5, f"Stand->Joint snapped at {step / robot.ctl.dt:.2f} rad/s"
        assert moved_joint and robot.settling is True

        # Finish Joint settling, then switch Joint -> Stand: must also settle at <= 1 rad/s.
        for k in range(600):
            if k % 50 == 0:
                a.send(Command(seq=seq & 0xFF, flags=FLAG_ENABLE, gait=GaitMode.JOINT, joint_mrad=jmrad).encode())
                seq += 1
            robot._tick()
            if not robot.settling:
                break
        assert robot.settling is False

        a.send(Command(seq=seq & 0xFF, flags=FLAG_ENABLE, gait=GaitMode.STAND).encode())
        seq += 1
        moved_back = False
        for _ in range(20):
            prev = np.concatenate([robot.ctl.targets[leg] for leg in M.LEGS])
            robot._tick()
            cur = np.concatenate([robot.ctl.targets[leg] for leg in M.LEGS])
            step = float(np.abs(cur - prev).max())
            if step > 1e-6:
                moved_back = True
                assert step <= arm_step + 1e-5, f"Joint->Stand snapped at {step / robot.ctl.dt:.2f} rad/s"
        assert moved_back and robot.settling is True

        # Finish Joint -> Stand settling before testing Holding -> Active.
        for k in range(600):
            if k % 50 == 0:
                a.send(Command(seq=seq & 0xFF, flags=FLAG_ENABLE, gait=GaitMode.STAND).encode())
                seq += 1
            robot._tick()
            if not robot.settling:
                break
        assert robot.settling is False

        # (D) Holding -> Active (OPUS-R4-6 M2, M3): trot mid-stride, let commands lapse into Holding,
        # then re-arm directly Holding -> Active via an in-tick enable edge. Must re-enter settling
        # (<= 1 rad/s) AND reset the gait phase to 0.
        for k in range(200):
            if k % 40 == 0:
                a.send(Command(seq=seq & 0xFF, flags=FLAG_ENABLE, gait=GaitMode.TROT, vx_mm_s=400).encode())
                seq += 1
            robot._tick()
        assert robot.mode == MODE_ACTIVE and robot.ctl.gait.moving and robot.ctl.gait.phase > 0.1
        mid_trot_gap = float(np.abs(np.concatenate([robot.ctl.targets[leg] for leg in M.LEGS]) - stance_vec).max())
        assert mid_trot_gap > 0.05, f"expected mid-trot displacement from stance, got {mid_trot_gap}"

        # Lapse commands past COMMAND_TIMEOUT_MS -> enter Holding with non-zero gait phase.
        for _ in range(int(P.COMMAND_TIMEOUT_MS) + 20):
            robot._tick()
            if robot.mode == MODE_HOLDING:
                break
        assert robot.mode == MODE_HOLDING, f"expected MODE_HOLDING after timeout, got {robot.mode}"
        assert robot.ctl.gait.moving and robot.ctl.gait.phase > 0.1

        # Queue rising resume edge while enabled so Supervisor transitions directly Holding -> Active (D22, NEON-R5-1, CARBON-R27-4).
        a.send(
            Command(seq=seq & 0xFF, flags=FLAG_ENABLE, gait=GaitMode.TROT, vx_mm_s=400).encode()
            + Command(seq=(seq + 1) & 0xFF, flags=FLAG_ENABLE | FLAG_RESUME, gait=GaitMode.TROT, vx_mm_s=400).encode()
        )
        seq += 2
        prev_hold = np.concatenate([robot.ctl.targets[leg] for leg in M.LEGS])
        robot._tick()
        assert robot.mode == MODE_ACTIVE, f"expected direct Holding->Active, got {robot.mode}"
        assert robot.settling is True, "OPUS-R4-6 M2: Holding->Active did not enter settling"
        assert robot.ctl.gait.phase == 0.0 and not robot.ctl.gait.moving, (
            f"OPUS-R4-6 M3: Holding->Active did not reset gait (phase={robot.ctl.gait.phase}, moving={robot.ctl.gait.moving})"
        )
        first_hold_step = float(np.abs(np.concatenate([robot.ctl.targets[leg] for leg in M.LEGS]) - prev_hold).max())
        assert first_hold_step <= arm_step + 1e-5, f"Holding->Active snapped at {first_hold_step / robot.ctl.dt:.2f} rad/s"

        peak_hold_step = first_hold_step
        for _ in range(25):
            prev = np.concatenate([robot.ctl.targets[leg] for leg in M.LEGS])
            robot._tick()
            cur = np.concatenate([robot.ctl.targets[leg] for leg in M.LEGS])
            step = float(np.abs(cur - prev).max())
            peak_hold_step = max(peak_hold_step, step)
            assert step <= arm_step + 1e-5, f"OPUS-R4-6 M2: Holding->Active slewed at {step / robot.ctl.dt:.2f} rad/s"
        assert peak_hold_step >= 0.5 * arm_step and robot.settling is True
        assert robot.ctl.gait.phase == 0.0, "OPUS-R4-6 M3: gait advanced while still settling after Holding->Active"
    finally:
        a.close()
        b.close()


# ---------------------------------------------------------------------------
# CARBON-R49-1: SimRobot._tick() holds causal acks while sup.arm_pending()
# ---------------------------------------------------------------------------

def test_r50_sim_server_arm_pending_holds_causal_acks():
    """CARBON-R49-1: SimRobot._tick() must NOT advance applied_cmd_seq or applied_sync_seq
    while sup.arm_pending() is True (during the post-Clear-fault kClearDrainMs = 15 ms drain
    window), so SimRobot never emits a false causal Telemetry(MODE_IDLE, cmd_ack=arm_seq,
    sync_ack=sync_seq) right before energizing into MODE_ACTIVE."""
    import math
    import socket

    import mujoco

    from dog1_pi.link import (
        ACK_CMD_VALID, ACK_SYNC_VALID, FLAG_CLEAR_FAULT, FLAG_ENABLE,
        Command, GaitMode, SlipDecoder, Sync, Telemetry,
    )
    from sim import model as M
    from sim.sim_server import MODE_ACTIVE, MODE_FAULT, MODE_IDLE, SimRobot

    def _drain_telemetry(sock: socket.socket, dec: SlipDecoder) -> list[Telemetry]:
        frames: list[Telemetry] = []
        while True:
            try:
                chunk = sock.recv(65536)
            except (BlockingIOError, InterruptedError):
                break
            if not chunk:
                break
            for pkt in dec.feed(chunk):
                t = Telemetry.decode(pkt)
                if t is not None:
                    frames.append(t)
        return frames

    a, b = socket.socketpair()
    for s in (a, b):
        s.setblocking(False)
    dec = SlipDecoder()
    try:
        robot = SimRobot(b, lambda _: None, fps=0.0)
        robot._setup()

        # 1. Tilt the torso 60 deg at t=0 and attempt Arm at t=1 -> Tilt fault.
        robot.data.qpos[3:7] = [math.cos(math.radians(30.0)), math.sin(math.radians(30.0)), 0.0, 0.0]
        mujoco.mj_forward(robot.model, robot.data)
        a.send(Command(seq=1, flags=0, gait=GaitMode.STAND).encode())
        robot._tick()  # t=0 (heartbeats + t=0 telemetry)
        assert robot.ctl.t_ms == 1
        a.send(Command(seq=2, flags=FLAG_ENABLE, gait=GaitMode.STAND).encode())
        robot._tick()  # t=1 -> Tilt fault
        assert robot.mode == MODE_FAULT and robot.sup.fault() != 0, (robot.mode, robot.sup.fault())

        # Restore level attitude and step to t=10 ms.
        M.reset_stand(robot.model, robot.data)
        while robot.ctl.t_ms < 10:
            robot._tick()
        _drain_telemetry(a, dec)  # discard initial t=0 telemetry

        # 2. Clear fault at t=10 ms -> MODE_IDLE (clear_ms_=10, awaiting_clear_=true, applied_cmd_seq=10).
        a.send(Command(seq=10, flags=FLAG_CLEAR_FAULT, gait=GaitMode.STAND).encode())
        robot._tick()  # t=10
        assert robot.mode == MODE_IDLE and robot.ctl.t_ms == 11

        # 3. At t=15 ms (inside kClearDrainMs=15 ms), send Arm(seq=11) + Sync(seq=77).
        while robot.ctl.t_ms < 15:
            robot._tick()
        a.send(Command(seq=11, flags=FLAG_ENABLE, gait=GaitMode.STAND).encode() + Sync(seq=77).encode())

        # Step through t=20 ms telemetry (20 - 10 = 10 < 15 = kClearDrainMs -> arm_pending() still True).
        while robot.ctl.t_ms <= 20:
            robot._tick()
        assert robot.mode == MODE_IDLE and robot.sup.arm_pending() is True
        tel_at_20 = _drain_telemetry(a, dec)
        assert len(tel_at_20) == 1, tel_at_20
        t20 = tel_at_20[0]
        assert t20.mode == MODE_IDLE, t20
        assert bool(t20.ack_flags & ACK_CMD_VALID) is True and t20.cmd_ack == 10, (
            f"CARBON-R49-1: SimRobot promoted cmd_ack while arm_pending(): {t20}"
        )
        assert bool(t20.ack_flags & ACK_SYNC_VALID) is False and t20.sync_ack == 0, (
            f"CARBON-R49-1: SimRobot promoted sync_ack while arm_pending(): {t20}"
        )

        # 4. Step through t=40 ms telemetry (post-drain t=30 heartbeat completes drain -> MODE_ACTIVE).
        while robot.ctl.t_ms <= 40:
            robot._tick()
        assert robot.mode == MODE_ACTIVE and robot.sup.arm_pending() is False
        tel_at_40 = _drain_telemetry(a, dec)
        assert len(tel_at_40) == 1, tel_at_40
        t40 = tel_at_40[0]
        assert t40.mode == MODE_ACTIVE, t40
        assert bool(t40.ack_flags & ACK_CMD_VALID) is True and t40.cmd_ack == 11, t40
        assert bool(t40.ack_flags & ACK_SYNC_VALID) is True and t40.sync_ack == 77, t40
    finally:
        a.close()
        b.close()


# ---------------------------------------------------------------------------
# DOG1-FIRMWARE-PI-SIM-APP-11: sim/model.py includes protruding right ab/ad motor
# ---------------------------------------------------------------------------

def test_sim_model_hull_includes_protruding_right_abad_motor():
    """DOG1-FIRMWARE-PI-SIM-APP-11: torso hull boxes must include the 30.7 mm protruding
    right ab/ad motor body so collision geoms and hull_clearance_mm() reflect true length."""
    import math

    import mujoco

    from cad import parameters as P
    from sim import dog1_sim as S
    from sim import model as M

    model = M.load()
    data = mujoco.MjData(model)
    M.reset_stand(model, data)
    right = P.abad_drive(-1)
    want_x1 = (right["motor_face_x"] + P.MOTOR_HEIGHT) / 1000.0

    hull_ids = [model.geom(n).id for n in S.HULL]
    max_x = max(float(data.geom_xpos[g][0] + model.geom_size[g][0]) for g in hull_ids)
    min_x = min(float(data.geom_xpos[g][0] - model.geom_size[g][0]) for g in hull_ids)
    assert max_x >= want_x1 - 1e-5, f"front hull stops at {max_x * 1000:.2f} mm, motor reaches {want_x1 * 1000:.2f} mm"
    assert min_x <= -want_x1 + 1e-5, f"rear hull stops at {min_x * 1000:.2f} mm, motor reaches {-want_x1 * 1000:.2f} mm"

    # Pitch 10 deg nose-down (+Y rotation lowers nose): protruding motor lowers front clearance by ~5.3 mm.
    pitch = math.radians(10.0)
    data.qpos[3:7] = (math.cos(pitch / 2), 0.0, math.sin(pitch / 2), 0.0)
    mujoco.mj_forward(model, data)
    all_clear = S.hull_clearance_mm(model, data, hull_ids)
    no_motor_clear = S.hull_clearance_mm(model, data, [model.geom(n).id for n in ("core", "ebox", "battery", "hip_front", "hip_rear")])
    assert no_motor_clear - all_clear >= 4.5, (all_clear, no_motor_clear)


# ---------------------------------------------------------------------------
# DOG1-FIRMWARE-PI-SIM-APP-9: Malformed Origin header returns 403 (not 500)
# ---------------------------------------------------------------------------

def test_bridge_rejects_malformed_origin_with_403_not_500():
    """DOG1-FIRMWARE-PI-SIM-APP-9: Bridge.check_token() must catch ValueError from malformed
    Origin headers and return HTTP 403 Forbidden rather than raising HTTP 500."""
    import asyncio
    import types
    from http import HTTPStatus

    from websockets.asyncio.client import connect
    from websockets.datastructures import Headers
    from websockets.exceptions import InvalidStatus

    from dog1_pi.camera import LatestFrame
    from dog1_pi.server import Bridge, start_server

    b = Bridge(None, None, {})
    conn = types.SimpleNamespace(respond=lambda status, body: (status, body))
    for bad_origin in ("http://[::1", "http://[::1]:badport", "http://[invalid"):
        req = types.SimpleNamespace(headers={"Origin": bad_origin}, path="/control")
        resp = b.check_token(conn, req)
        assert resp is not None and resp[0] == HTTPStatus.FORBIDDEN, (bad_origin, resp)

    # OPUS-R15-9: duplicate Origin headers raise MultipleValuesError on Headers.get(); must return 403, not 500.
    dup_headers = Headers([("Origin", "http://127.0.0.1:8080"), ("Origin", "https://evil.example")])
    dup_resp = b.check_token(conn, types.SimpleNamespace(headers=dup_headers, path="/control"))
    assert dup_resp is not None and dup_resp[0] == HTTPStatus.FORBIDDEN, dup_resp

    # Also verify over a live WebSocket server handshake: status code must be 403, not 500 (including duplicate Origin).
    async def body():
        loop = asyncio.get_running_loop()
        bridge = Bridge(LatestFrame(loop), None, {"robot": "dog1"})
        server = await start_server(bridge, "127.0.0.1", 0)
        port = server.sockets[0].getsockname()[1]
        try:
            with pytest.raises(InvalidStatus) as exc:
                async with connect(f"ws://127.0.0.1:{port}/control", origin="http://[::1"):
                    pass
            assert exc.value.response.status_code == 403
            reader, writer = await asyncio.open_connection("127.0.0.1", port)
            try:
                writer.write(
                    b"GET /control HTTP/1.1\r\n"
                    b"Host: 127.0.0.1\r\n"
                    b"Upgrade: websocket\r\n"
                    b"Connection: Upgrade\r\n"
                    b"Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
                    b"Sec-WebSocket-Version: 13\r\n"
                    b"Origin: http://127.0.0.1:8080\r\n"
                    b"Origin: https://evil.example\r\n\r\n"
                )
                await writer.drain()
                status_line = (await asyncio.wait_for(reader.readline(), 2.0)).decode("ascii", "replace")
                assert " 403 " in status_line, f"duplicate Origin returned {status_line!r} instead of 403"
            finally:
                writer.close()
                await writer.wait_closed()
        finally:
            server.close()
            await server.wait_closed()
            bridge.detach(loop)

    asyncio.run(body())


# ---------------------------------------------------------------------------
# DOG1-FIRMWARE-PI-SIM-APP-14 / NEON-4: No passive viewer auto-promotion on disconnect
# (preserve D22 closed-loop Holding) & close camera on init failure
# ---------------------------------------------------------------------------

def test_bridge_notifies_viewer_without_auto_promotion_and_camera_closes_on_failure(monkeypatch):
    """NEON-4 / DOG1-FIRMWARE-PI-SIM-APP-14:
    (1) When the active driver disconnects while a passive viewer is connected, Bridge must NOT
    auto-promote the viewer (which would send enable=False and drop an armed robot from Active to
    limp Idle instead of D22 Holding); instead broadcast hello{driver: False, has_driver: False}
    so the Teensy enters Holding and the viewer must explicitly Disarm or reconnect to take control;
    (2) Live SimServer check proves an armed robot enters Holding (not Idle) on driver drop;
    (3) PiCameraSource.start() closes Picamera2 on configure() or start_recording() failure."""
    import asyncio
    import json
    import sys
    import types

    from websockets.asyncio.client import connect

    from conftest import PY, free_port, stop, wait_port
    from dog1_pi.camera import LatestFrame, PiCameraSource
    from dog1_pi.server import Bridge, start_server

    async def body():
        loop = asyncio.get_running_loop()
        bridge = Bridge(LatestFrame(loop), None, {"robot": "dog1"})
        server = await start_server(bridge, "127.0.0.1", 0)
        port = server.sockets[0].getsockname()[1]
        url = f"ws://127.0.0.1:{port}/control"
        try:
            c1 = await connect(url)
            c2 = await connect(url)
            try:
                h1 = json.loads(await c1.recv())
                h2 = json.loads(await c2.recv())
                assert h1["driver"] is True and h1["has_driver"] is True, h1
                assert h2["driver"] is False and h2["has_driver"] is True, h2
                await c1.close()
                notice = json.loads(await asyncio.wait_for(c2.recv(), 2.0))
                assert notice["type"] == "hello" and notice["driver"] is False and notice["has_driver"] is False, notice
                assert bridge.driver is None
                # Reconnecting as a new client claims control and notifies remaining viewers has_driver=True.
                async with connect(url) as c3:
                    h3 = json.loads(await asyncio.wait_for(c3.recv(), 2.0))
                    assert h3["driver"] is True and h3["has_driver"] is True, h3
                    n2 = json.loads(await asyncio.wait_for(c2.recv(), 2.0))
                    assert n2["driver"] is False and n2["has_driver"] is True, n2
                # After c3 disconnects, c2 is notified again; explicit Disarm claims control cleanly.
                n2_drop = json.loads(await asyncio.wait_for(c2.recv(), 2.0))
                assert n2_drop["driver"] is False and n2_drop["has_driver"] is False, n2_drop
                assert bridge.driver is None
                await c2.send(json.dumps({"type": "command", "enable": False}))
                took = json.loads(await asyncio.wait_for(c2.recv(), 2.0))
                assert took["type"] == "hello" and took["driver"] is True and took["has_driver"] is True, took
                assert bridge.driver is not None
            finally:
                await c1.close()
                await c2.close()
        finally:
            server.close()
            await server.wait_closed()
            bridge.detach(loop)

    asyncio.run(body())

    # Live SimServer D22 parity check: armed driver drops with passive viewer connected -> robot enters Holding!
    sim_port = free_port()
    sim_proc = subprocess.Popen(
        [PY, "sim/sim_server.py", "--port", str(sim_port), "--fps", "0"],
        cwd=ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )
    try:
        wait_port(sim_port, sim_proc, 120)
        url = f"ws://127.0.0.1:{sim_port}/control"

        async def sim_body():
            c1 = await connect(url)
            c2 = await connect(url)
            try:
                assert json.loads(await c1.recv())["driver"] is True
                assert json.loads(await c2.recv())["driver"] is False
                # Arm via c1 (enable edge False -> True).
                await c1.send(json.dumps({"type": "command", "enable": False, "gait": "stand"}))
                await asyncio.sleep(0.08)
                await c1.send(json.dumps({"type": "command", "enable": True, "gait": "stand"}))

                async def wait_mode(ws, want, timeout=3.0):
                    end = asyncio.get_running_loop().time() + timeout
                    last = None
                    while asyncio.get_running_loop().time() < end:
                        raw = await asyncio.wait_for(ws.recv(), max(0.05, end - asyncio.get_running_loop().time()))
                        m = json.loads(raw)
                        if m.get("type") == "telemetry":
                            last = m.get("mode")
                            if last == want:
                                return m
                    raise AssertionError(f"timed out waiting for mode={want!r}, last={last!r}")

                await wait_mode(c1, "active")
                await wait_mode(c2, "active")  # drain c2's pre-arm telemetry so every subsequent frame is post-arm
                # Driver c1 drops! Passive viewer c2 mimics RobotLink: sends enable=False ONLY if driver==True.
                await c1.close()
                saw_no_driver_hello = False
                seen_modes = []
                end = asyncio.get_running_loop().time() + 1.2
                while asyncio.get_running_loop().time() < end:
                    raw = await asyncio.wait_for(c2.recv(), 1.0)
                    m = json.loads(raw)
                    if m.get("type") == "hello":
                        assert m["driver"] is False, f"NEON-4: passive viewer auto-promoted on disconnect: {m}"
                        assert m["has_driver"] is False, m
                        saw_no_driver_hello = True
                    elif m.get("type") == "telemetry":
                        seen_modes.append(m["mode"])
                        assert m["mode"] != "idle", f"NEON-4: armed robot collapsed to limp idle instead of holding! {seen_modes}"
                        if m["mode"] == "holding" and saw_no_driver_hello:
                            break
                assert saw_no_driver_hello, "viewer was not notified of driver disconnect"
                assert "holding" in seen_modes, f"robot did not enter D22 holding after driver disconnect: {seen_modes}"

                # Explicit Disarm from viewer claims control and transitions Holding -> Idle.
                await c2.send(json.dumps({"type": "command", "enable": False, "gait": "stand"}))
                took_control = False
                idle_reached = False
                end = asyncio.get_running_loop().time() + 2.0
                while asyncio.get_running_loop().time() < end and not (took_control and idle_reached):
                    m = json.loads(await asyncio.wait_for(c2.recv(), 1.0))
                    if m.get("type") == "hello" and m.get("driver") is True:
                        took_control = True
                    elif m.get("type") == "telemetry" and m.get("mode") == "idle":
                        idle_reached = True
                assert took_control and idle_reached, (took_control, idle_reached)
            finally:
                await c1.close()
                await c2.close()

        asyncio.run(sim_body())
    finally:
        stop(sim_proc)

    # Part 3: PiCameraSource.start() must close cam if configure() or start_recording() fails.
    for fail_step in ("configure", "start_recording"):
        closed = []

        class FakeCam:
            def create_video_configuration(self, **kwargs):
                return kwargs

            def configure(self, cfg):
                if fail_step == "configure":
                    raise RuntimeError("configure failed")

            def set_controls(self, ctrl):
                pass

            def start_recording(self, enc, out, quality=None):
                if fail_step == "start_recording":
                    raise RuntimeError("start_recording failed")

            def close(self):
                closed.append(True)

        fake_picam = types.ModuleType("picamera2")
        fake_picam.Picamera2 = FakeCam
        fake_enc = types.ModuleType("picamera2.encoders")
        fake_enc.MJPEGEncoder = lambda: object()
        fake_enc.Quality = types.SimpleNamespace(MEDIUM="medium")
        fake_out = types.ModuleType("picamera2.outputs")
        fake_out.Output = object

        monkeypatch.setitem(sys.modules, "picamera2", fake_picam)
        monkeypatch.setitem(sys.modules, "picamera2.encoders", fake_enc)
        monkeypatch.setitem(sys.modules, "picamera2.outputs", fake_out)

        src = PiCameraSource(lambda _: None)
        with pytest.raises(RuntimeError, match=fail_step):
            src.start()
        assert closed == [True], f"camera handle leaked when {fail_step}() raised"
        assert src._cam is None


def test_bridge_control_hello_cannot_invert_driver_on_concurrent_disarm(monkeypatch):
    """NEON-R2-2: Bridge._control() must queue both initial hello messages synchronously
    without yielding between mutating self.driver and notifying other_viewers, so a
    concurrent viewer Disarm takeover can never invert driver state across clients."""
    import asyncio
    import json

    from websockets.asyncio.client import connect
    from websockets.asyncio.server import ServerConnection

    from dog1_pi.camera import LatestFrame
    from dog1_pi.server import Bridge, start_server

    async def body():
        loop = asyncio.get_running_loop()
        bridge = Bridge(LatestFrame(loop), None, {"robot": "dog1"})
        server = await start_server(bridge, "127.0.0.1", 0)
        port = server.sockets[0].getsockname()[1]
        url = f"ws://127.0.0.1:{port}/control"

        async def drain_hellos(ws, initial=None):
            msgs = list(initial or [])
            while True:
                try:
                    raw = await asyncio.wait_for(ws.recv(), timeout=0.08)
                except asyncio.TimeoutError:
                    break
                m = json.loads(raw)
                if m.get("type") == "hello":
                    msgs.append(m)
            return msgs

        try:
            c1 = await connect(url)
            c2 = await connect(url)
            c3 = None
            try:
                assert json.loads(await c1.recv())["driver"] is True
                assert json.loads(await c2.recv())["driver"] is False
                await c1.close()
                drop = json.loads(await asyncio.wait_for(c2.recv(), 2.0))
                assert drop["driver"] is False and drop["has_driver"] is False
                assert bridge.driver is None and len(bridge.controls) == 1
                b_ws = next(iter(bridge.controls))

                c3_entered_send = asyncio.Event()
                b_took_over = asyncio.Event()
                orig_send = ServerConnection.send

                async def slow_send_for_c3(self, message, text=None):
                    if self is not b_ws and self in bridge.controls:
                        c3_entered_send.set()
                        try:
                            await asyncio.wait_for(b_took_over.wait(), timeout=1.0)
                        except asyncio.TimeoutError:
                            pass
                    return await orig_send(self, message, text=text)

                monkeypatch.setattr(ServerConnection, "send", slow_send_for_c3)

                c3 = await connect(url)
                c3_first_task = asyncio.create_task(c3.recv())
                entered_task = asyncio.create_task(c3_entered_send.wait())
                done, pending = await asyncio.wait(
                    {c3_first_task, entered_task}, timeout=2.0, return_when=asyncio.FIRST_COMPLETED
                )
                for p in pending:
                    if p is entered_task:
                        p.cancel()

                # Viewer B sends Disarm concurrently while C is joining/announcing.
                await c2.send(json.dumps({"type": "command", "enable": False}))
                b_hellos = []
                deadline = loop.time() + 2.0
                while loop.time() < deadline:
                    m = json.loads(await asyncio.wait_for(c2.recv(), 1.0))
                    if m.get("type") == "hello":
                        b_hellos.append(m)
                        if m.get("driver") is True:
                            break
                assert b_hellos and b_hellos[-1]["driver"] is True, b_hellos
                b_took_over.set()

                c3_initial = []
                if c3_first_task in done:
                    m = json.loads(c3_first_task.result())
                    if m.get("type") == "hello":
                        c3_initial.append(m)
                else:
                    m = json.loads(await asyncio.wait_for(c3_first_task, 2.0))
                    if m.get("type") == "hello":
                        c3_initial.append(m)

                b_hellos = await drain_hellos(c2, b_hellos)
                c3_hellos = await drain_hellos(c3, c3_initial)

                assert bridge.driver is b_ws, "server driver should be B after Disarm takeover"
                assert b_hellos[-1]["driver"] is True and b_hellos[-1]["has_driver"] is True, (
                    f"NEON-R2-2: driver B ended with stale hello: {b_hellos}"
                )
                assert c3_hellos and c3_hellos[-1]["driver"] is False and c3_hellos[-1]["has_driver"] is True, (
                    f"NEON-R2-2: demoted client C ended with stale hello: {c3_hellos}"
                )
            finally:
                await c1.close()
                await c2.close()
                if c3 is not None:
                    await c3.close()
        finally:
            server.close()
            await server.wait_closed()
            bridge.detach(loop)

    asyncio.run(body())


# ---------------------------------------------------------------------------
# CROSS-13 (Pi side): setup_pi.sh umask/no-raw-token + dog1-pi.service sandboxing
# ---------------------------------------------------------------------------

def test_pi_setup_script_and_systemd_unit_hardening(tmp_path):
    """CROSS-13 / PI-MIN-2: setup_pi.sh must refuse root (id -u == 0 so it never installs User=root),
    create /opt/dog1/token with umask 077 / 0600 (no TOCTOU race), and never print the raw token;
    dog1-pi.service must include zero-cost systemd sandboxing including CapabilityBoundingSet=."""
    setup_sh = ROOT / "firmware" / "pi" / "setup_pi.sh"
    service = ROOT / "firmware" / "pi" / "dog1-pi.service"

    sh_text = setup_sh.read_text()
    assert "umask 077" in sh_text, "setup_pi.sh must set umask 077 when creating the token"
    assert "$(cat /opt/dog1/token)" not in sh_text, "setup_pi.sh must not print the raw token to stdout/logs"
    assert "id -u" in sh_text, "setup_pi.sh must check id -u to refuse running as root (PI-MIN-2)"
    res = subprocess.run(["bash", "-n", str(setup_sh)], capture_output=True, text=True)
    assert res.returncode == 0, res.stderr

    # Execute setup_pi.sh with a stub `id` returning 0 -> must abort immediately before any sudo/apt/sed call!
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir()
    fake_id = fake_bin / "id"
    fake_id.write_text("#!/usr/bin/env bash\necho 0\n")
    fake_id.chmod(0o755)
    env = dict(os.environ, PATH=f"{fake_bin}:{os.environ.get('PATH', '')}")
    root_run = subprocess.run(["bash", str(setup_sh)], env=env, capture_output=True, text=True, timeout=10)
    assert root_run.returncode != 0, "setup_pi.sh must exit non-zero when id -u == 0"
    assert "not with sudo" in root_run.stderr.lower() or "root" in root_run.stderr.lower(), root_run.stderr

    svc_text = service.read_text()
    for directive in (
        "CapabilityBoundingSet=",
        "NoNewPrivileges=yes",
        "ProtectSystem=strict",
        "ProtectHome=yes",
        "PrivateTmp=yes",
        "ReadOnlyPaths=/opt/dog1",
        "ProtectKernelTunables=yes",
        "ProtectKernelModules=yes",
        "ProtectControlGroups=yes",
        "RestrictSUIDSGID=yes",
        "LockPersonality=yes",
        "RestrictAddressFamilies=AF_INET AF_INET6 AF_UNIX AF_NETLINK",
    ):
        assert directive in svc_text, f"missing systemd hardening directive: {directive}"


# ---------------------------------------------------------------------------
# DOG1-FIRMWARE-PI-SIM-APP-5, -8, -10 & CROSS-13 (App side): Browser E2E tests
# ---------------------------------------------------------------------------

def test_app_modifier_keys_guards_bad_url_and_token_scrub(tmp_path):
    """Verify DOG1-FIRMWARE-PI-SIM-APP-5 (modified shortcuts ignored, Meta+Esc still stops),
    -8 (connect/disarm cleanup, viewer Clear fault blocked, Arm preconditions),
    -10 (malformed #robot-url handled cleanly without stale status), and
    CROSS-13 (?token= scrubbed via history.replaceState)."""
    import time

    from conftest import PY, free_port, stop, wait_port
    from test_app import CHROME, NODE, _chrome_page

    if NODE is None or CHROME is None:
        pytest.skip("Node 22+ and Chrome required")

    sim_port = free_port()
    app_port = free_port()
    sim_proc = subprocess.Popen(
        [PY, "sim/sim_server.py", "--port", str(sim_port), "--fps", "0"],
        cwd=ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )
    app_proc = subprocess.Popen(
        [NODE, "app/serve.mjs", "--port", str(app_port)],
        cwd=ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )
    try:
        wait_port(sim_port, sim_proc, 120)
        wait_port(app_port, app_proc, 20)
        sim_url = f"ws://127.0.0.1:{sim_port}"
        app_url = f"http://127.0.0.1:{app_port}"

        with _chrome_page(tmp_path) as cdp:
            # CROSS-13: ?token= must be stored in state.token and immediately stripped from location.href.
            cdp.call("Page.navigate", url=f"{app_url}/?robot={sim_url}&token=s3cret_tok")
            cdp.until("!!(window.dog1 && window.dog1.state.limits)", 20, "app start")
            cdp.until("window.dog1.state.link && window.dog1.state.link.connected && window.dog1.state.link.driver && !!window.dog1.state.telemetry",
                      15, "connected as driver with telemetry")
            assert cdp.eval("window.dog1.state.token") == "s3cret_tok"
            href = cdp.eval("location.href")
            assert "token" not in cdp.eval("location.search") and "s3cret_tok" not in href, href

            # DOG1-FIRMWARE-PI-SIM-APP-5: Cmd/Ctrl/Alt modified shortcuts must never stick drive keys,
            # switch gait, or arm; Meta+Escape must still disarm!
            cdp.eval("document.activeElement && document.activeElement.blur()")
            cdp.eval("""(() => {
              for (const mod of ['metaKey', 'ctrlKey', 'altKey']) {
                for (const key of ['w', 'a', 's', 'd', 'q', 'e', 't', ' ', 'Enter']) {
                  window.dispatchEvent(new KeyboardEvent('keydown', {key, [mod]: true, bubbles: true, cancelable: true}));
                }
              }
            })()""")
            assert cdp.eval("window.dog1.state.keys.size") == 0, "modified key stuck in state.keys"
            assert cdp.eval("window.dog1.state.gait") == "stand", "modified shortcut changed gait"
            assert cdp.eval("window.dog1.arm.state") == "off", "modified Enter armed robot"

            # OPUS-R4-3: holding a drive key while touching Option or Cmd (macOS mutates keyup to '∑'
            # under Option and suppresses keyup completely under Meta) must never leave a drive key held.
            cdp.call("Page.bringToFront")
            cdp.call("Emulation.setFocusEmulationEnabled", enabled=True)

            def disp(kind, key, code, vk, modifiers=0, text=""):
                params = {
                    "type": kind,
                    "key": key,
                    "code": code,
                    "windowsVirtualKeyCode": vk,
                    "nativeVirtualKeyCode": vk,
                    "modifiers": modifiers,
                }
                if text:
                    params["text"] = text
                cdp.call("Input.dispatchKeyEvent", **params)

            # (a) Option+W full sequence: W down, Alt down, keyUp('∑', 'KeyW'), Alt up.
            disp("keyDown", "w", "KeyW", 87, 0, "w")
            assert cdp.eval("window.dog1.state.keys.size") == 1 and cdp.eval("window.dog1.drive().vx") > 0
            disp("keyDown", "Alt", "AltLeft", 18, 1)
            disp("keyUp", "∑", "KeyW", 87, 1)
            disp("keyUp", "Alt", "AltLeft", 18, 0)
            assert cdp.eval("window.dog1.state.keys.size") == 0, "OPUS-R4-3: W stuck after Option sequence"
            assert cdp.eval("window.dog1.drive()") == {"vx": 0, "vy": 0, "wz": 0}

            # (a2) Option-mutated keyUp alone (no Alt keyDown) still clears via physical e.code.
            disp("keyDown", "w", "KeyW", 87, 0, "w")
            assert cdp.eval("window.dog1.state.keys.size") == 1
            disp("keyUp", "∑", "KeyW", 87, 1)
            assert cdp.eval("window.dog1.state.keys.size") == 0, "OPUS-R4-3: W stuck after Option-mutated keyUp"
            assert cdp.eval("window.dog1.drive()") == {"vx": 0, "vy": 0, "wz": 0}

            # (b) Cmd+W sequence (macOS suppresses keyUp for W while Meta is held).
            disp("keyDown", "w", "KeyW", 87, 0, "w")
            assert cdp.eval("window.dog1.state.keys.size") == 1 and cdp.eval("window.dog1.drive().vx") > 0
            disp("keyDown", "Meta", "MetaLeft", 91, 4)
            disp("keyUp", "Meta", "MetaLeft", 91, 0)
            assert cdp.eval("window.dog1.state.keys.size") == 0, "OPUS-R4-3: W stuck after Cmd sequence"
            assert cdp.eval("window.dog1.drive()") == {"vx": 0, "vy": 0, "wz": 0}

            # (c) Window blur drops held drive keys and gates drive to NO_DRIVE (NEON-R23-2).
            disp("keyDown", "w", "KeyW", 87, 0, "w")
            assert cdp.eval("window.dog1.state.keys.size") == 1
            cdp.eval("window.dispatchEvent(new Event('blur'))")
            assert cdp.eval("window.dog1.state.keys.size") == 0, "OPUS-R4-3: blur did not drop held drive keys"
            assert cdp.eval("window.dog1.drive()") == {"vx": 0, "vy": 0, "wz": 0, "active": False}
            cdp.eval("window.dispatchEvent(new Event('focus'))")

            # Arm normally, then verify Meta+Escape still disarms immediately.
            cdp.eval("document.getElementById('arm').click()")
            assert cdp.eval("window.dog1.arm.state") != "off"
            # CARBON-R5-4: OS key-repeat on Enter must never reset ArmSequencer (even if arm.state
            # already reached 'on' while telemetry still reports 'idle' under lag).
            cdp.eval("""(() => {
              window.dog1.arm.state = 'on';
              window.dog1.arm.count = 0;
              window.dog1.state.telemetry = {...(window.dog1.state.telemetry || {}), mode: 'idle'};
              document.activeElement && document.activeElement.blur();
              document.body.dispatchEvent(new KeyboardEvent('keydown', {key: 'Enter', code: 'Enter', repeat: true, bubbles: true, cancelable: true}));
            })()""")
            assert cdp.eval("window.dog1.arm.state") == "on", "CARBON-R5-4: Enter key-repeat reset ArmSequencer to arming!"
            cdp.eval("window.dispatchEvent(new KeyboardEvent('keydown', {key: 'Escape', metaKey: true, bubbles: true, cancelable: true}))")
            assert cdp.eval("window.dog1.arm.state") == "off", "Meta+Escape failed to disarm"
            cdp.until("!document.getElementById('arm').disabled", 3, "causal post-disarm Idle unlocked Arm")

            # NEON-5 & NEON-R6-2: receiving telemetry with mode === 'fault' must disarm arm state so #drive-readout
            # never shows 'on' or keeps sending enable: true through Fault / Clear fault, and Clear fault is enabled
            # ONLY while fresh telemetry reports mode === 'fault' (disabled in idle/holding).
            cdp.eval("document.getElementById('arm').click()")
            assert cdp.eval("window.dog1.arm.state") != "off"
            assert cdp.eval("document.getElementById('clear-fault').disabled") is True, (
                "NEON-R6-2: Clear fault must be disabled when not faulted"
            )
            # NEON-5, NEON-R6-2 & OPUS-R6-1: run fault-mode injection and UI checks in one atomic CDP eval
            # so 50 Hz live sim telemetry cannot overwrite the injected fault state mid-check.
            fault_res = cdp.eval("""(() => {
              const t = {...(window.dog1.state.telemetry || {}), type: 'telemetry', mode: 'fault', fault: 'tilt'};
              window.dog1.state.link.dispatchEvent(new CustomEvent('telemetry', {detail: t}));
              const armAfterFault = window.dog1.arm.state;
              const readout = document.getElementById('drive-readout').textContent;
              const clearDisabled = document.getElementById('clear-fault').disabled;
              document.getElementById('clear-fault').click();
              return {
                armAfterFault,
                readout,
                clearDisabled,
                clearFault: window.dog1.state.clearFault,
                armAfterClear: window.dog1.arm.state,
              };
            })()""")
            assert fault_res["armAfterFault"] == "off", "NEON-5: arm.state stayed armed after mode==='fault' telemetry"
            assert fault_res["readout"].startswith("disarmed"), f"NEON-5: #drive-readout showed armed during fault: {fault_res['readout']}"
            assert fault_res["clearDisabled"] is False, (
                "Clear fault should be enabled while fresh telemetry reports mode === 'fault'"
            )
            assert fault_res["clearFault"] > 0, "Clear fault should remain clickable when driver and faulted"
            assert fault_res["armAfterClear"] == "off", "Clear fault must keep arm disarmed"

            # NEON-4 (app UI): hello{driver: false, has_driver: false} notifies viewer clearly without auto-promoting.
            pill_text = cdp.eval("""(() => {
              const link = window.dog1.state.link;
              link.driver = false;
              link.dispatchEvent(new CustomEvent('hello', {detail: {type: 'hello', driver: false, has_driver: false}}));
              link.dispatchEvent(new CustomEvent('status', {detail: {control: true, video: false, driver: false}}));
              return document.getElementById('link-status').textContent;
            })()""")
            assert "no driver" in pill_text.lower(), f"NEON-4: viewer status did not report driver disconnect: {pill_text}"

            # DOG1-FIRMWARE-PI-SIM-APP-8 & OPUS-R6-1: Arm must refuse while faulted (atomic eval so 50 Hz
            # sim telemetry cannot overwrite mode==='fault' before the click); viewer Clear fault/Arm must not fire.
            arm_fault_state = cdp.eval("""(() => {
              window.dog1.state.link.driver = true;
              window.dog1.state.telemetry = {...(window.dog1.state.telemetry || {}), mode: 'fault'};
              window.dog1.state.telemetryAt = performance.now();
              document.getElementById('arm').click();
              return window.dog1.arm.state;
            })()""")
            assert arm_fault_state == "off", "armed while telemetry.mode === 'fault'"

            viewer_res = cdp.eval("""(() => {
              window.dog1.state.link.driver = false;
              window.dog1.state.clearFault = 0;
              document.getElementById('clear-fault').click();
              const cf = window.dog1.state.clearFault;
              document.getElementById('arm').click();
              return {cf, arm: window.dog1.arm.state};
            })()""")
            assert viewer_res["cf"] == 0, "viewer click set clearFault"
            assert viewer_res["arm"] == "off", "viewer armed robot"

            # Even if clearFault were somehow > 0, Disarm must clear it so stop never piggybacks clear_fault.
            cdp.eval("window.dog1.state.clearFault = 5; document.getElementById('disarm').click()")
            assert cdp.eval("window.dog1.state.clearFault") == 0
            assert cdp.eval("window.dog1.state.lastCommand && window.dog1.state.lastCommand.clear_fault") is False

            # connect() must clear stale keys and clearFault.
            cdp.eval("window.dog1.state.keys.add('w'); window.dog1.state.clearFault = 4; document.getElementById('connect').click()")
            assert cdp.eval("window.dog1.state.keys.size") == 0, "connect() leaked keys"
            assert cdp.eval("window.dog1.state.clearFault") == 0, "connect() leaked clearFault"
            cdp.until("window.dog1.state.link && window.dog1.state.link.connected && window.dog1.state.link.driver",
                      15, "reconnected as driver")

            # DOG1-FIRMWARE-PI-SIM-APP-10: invalid #robot-url must not throw uncaught or leave old status.
            cdp.eval("document.getElementById('robot-url').value = 'dog1.local:8765'; document.getElementById('connect').click()")
            status_text = cdp.eval("document.getElementById('link-status').textContent")
            assert "driving" not in status_text and ("invalid" in status_text.lower() or "disconnected" in status_text.lower()), status_text
            # Arming while disconnected must be ignored.
            cdp.eval("document.getElementById('arm').click()")
            assert cdp.eval("window.dog1.arm.state") == "off", "armed while disconnected"
    finally:
        stop(app_proc)
        stop(sim_proc)


# ---------------------------------------------------------------------------
# DOG1-CAD-BOM-DOCS-10 handoff: 1 Hz USB serial prints raw 12-bit FSR counts
# ---------------------------------------------------------------------------

def test_main_usb_serial_prints_raw_fsr_counts():
    """DOG1-CAD-BOM-DOCS-10 handoff: main.cpp must capture the 4 raw analogRead(kFsr[l]) counts
    in senseTick() and print `, fsr <FL> <FR> <BL> <BR>` on the 1 Hz USB serial line."""
    main = (ROOT / "firmware" / "src" / "main.cpp").read_text()
    sense = main.split("void senseTick", 1)[1].split("\n}\n", 1)[0]
    assert "analogRead(dog1::pins::kFsr[l])" in sense
    assert "gFsrRaw[l]" in sense
    report = main.split("lastReport = nowMs;", 1)[1]
    usb_fmt = (ROOT / "firmware" / "src" / "usb_report.cpp").read_text()
    assert ", fsr %u %u %u %u" in usb_fmt
    for idx in range(4):
        assert f"gFsrRaw[{idx}]" in report, f"missing gFsrRaw[{idx}] on 1 Hz USB telemetry line"


# ---------------------------------------------------------------------------
# Council R4 doc-sync contracts (OPUS-R4-1, OPUS-R4-4, OPUS-R4-8)
# ---------------------------------------------------------------------------

def test_docs_match_tof_parameters_single_source_of_truth():
    """OPUS-R4-1 & OPUS-R4-9: docs/perception.md and docs/decisions.md (D24) must stay aligned
    with cad/parameters.py VL53L1X distance mode, timing budget, rate, and Short-mode max range."""
    from cad import parameters as P

    mode = P.TOF_DISTANCE_MODE.lower()
    budget_ms = P.TOF_TIMING_BUDGET_US // 1000
    rate_hz = 1000 // P.TOF_PERIOD_MS
    range_max_mm = int(P.TOF_RANGE_MAX_MM)

    perception = (ROOT / "docs" / "perception.md").read_text()
    tof_row = next(line for line in perception.splitlines() if line.startswith("| VL53L1X range sensor |"))
    assert f"| {rate_hz} Hz |" in tof_row, f"perception.md sensor table drifted: {tof_row!r}"

    settings_match = re.search(r"- \*\*Settings\.\*\*(.*?)(?=\n- \*\*|\n---)", perception, re.S)
    assert settings_match, "missing Settings bullet in docs/perception.md"
    settings_block = settings_match.group(1)
    assert f"{mode} distance mode" in settings_block.lower(), settings_block
    assert f"{budget_ms} ms timing budget" in settings_block, settings_block
    assert f"{rate_hz} Hz" in settings_block, settings_block
    assert "15 ms timing budget" not in settings_block

    sim_row = next(line for line in perception.splitlines() if line.startswith("| VL53L1X |"))
    assert "TOF_RANGE_MAX_MM" in sim_row and str(range_max_mm) in sim_row, sim_row

    decisions = (ROOT / "docs" / "decisions.md").read_text()
    d24 = decisions.split("## D24.", 1)[1].split("## D25.", 1)[0]
    range_match = re.search(r"- \*\*Range\.\*\*(.*?)(?=\n\n|\n\*\*)", d24, re.S)
    assert range_match, "missing Range bullet in D24"
    range_block = range_match.group(1)
    assert f"{mode} distance mode" in range_block.lower(), range_block
    assert f"{budget_ms} ms timing budget" in range_block, range_block
    assert f"{rate_hz} Hz" in range_block, range_block
    assert "15 ms timing budget" not in range_block


def test_docs_do_not_claim_unimplemented_usb_link_fallback():
    """OPUS-R4-4: unless firmware/src/main.cpp reads Pi-Teensy link bytes from USB Serial,
    docs/wiring.md and docs/decisions.md must state Serial1 (UART) only and USB debug only."""
    main_src = (ROOT / "firmware" / "src" / "main.cpp").read_text()
    usb_link_implemented = bool(re.search(r"\bSerial\.(?:available|read)\s*\(", main_src))
    assert not usb_link_implemented, "update this test if a real USB link fallback is added"

    wiring = (ROOT / "docs" / "wiring.md").read_text()
    sec3 = wiring.split("## 3. Raspberry Pi 4 to Teensy", 1)[1].split("## 4.", 1)[0]
    assert "or a USB cable" not in sec3, sec3
    assert "Serial1" in sec3 and "no USB link fallback" in sec3, sec3

    decisions = (ROOT / "docs" / "decisions.md").read_text()
    d2 = decisions.split("## D2.", 1)[1].split("## D3.", 1)[0]
    assert "A USB link" not in d2, d2
    assert "Serial1" in d2 and "no USB link fallback" in d2, d2


def test_docs_d41_matches_systemd_service_sandboxing():
    """OPUS-R4-8: docs/decisions.md (D41) must accurately describe the systemd sandboxing
    implemented in firmware/pi/dog1-pi.service and must not claim 'no systemd sandboxing'."""
    svc = (ROOT / "firmware" / "pi" / "dog1-pi.service").read_text()
    decisions = (ROOT / "docs" / "decisions.md").read_text()
    if "ProtectSystem=" in svc:
        assert "no systemd sandboxing" not in decisions.lower(), (
            "docs/decisions.md still says 'no systemd sandboxing' while dog1-pi.service is sandboxed"
        )
        d41 = decisions.split("## D41.", 1)[1].split("## D42.", 1)[0]
        for directive in (
            "CapabilityBoundingSet=",
            "NoNewPrivileges=yes",
            "ProtectSystem=strict",
            "ProtectHome=yes",
            "PrivateTmp=yes",
            "ReadOnlyPaths=/opt/dog1",
            "RestrictAddressFamilies=",
        ):
            assert directive in svc and directive in d41, f"D41 missing systemd directive {directive}"


# ---------------------------------------------------------------------------
# Council R5 (NEON-R5-1): Direct Holding -> Active without limp Idle drop,
# and reconnecting while Holding never sends uncommanded Disarm
# ---------------------------------------------------------------------------

def test_holding_resume_never_drops_to_idle_and_reconnect_preserves_holding(tmp_path):
    """NEON-R5-1:
    (1) C++ Supervisor transitions directly Holding -> Active on a rising resume edge
        (kFlagResume while enable=true) at real 50 ms app cadence without ever visiting Idle;
        steady enable=true or stuck resume=true never auto-resumes; explicit Disarm still
        drops Holding -> Idle; Idle -> Active and Fault -> Idle -> Active remain strictly
        guarded by an enable=false -> enable=true rising edge (resume cannot bypass it).
    (2) Pi Bridge encodes FLAG_RESUME, refuses viewer resume frames, and never collapses
        FLAG_ENABLE with FLAG_ENABLE | FLAG_RESUME in its TX queue.
    (3) SimRobot transitions directly Holding -> Active at 50 ms cadence (never visiting Idle),
        resets gait phase, and settles at <= 1 rad/s.
    (4) Headless Chrome app connecting while robot is in Holding does NOT send enable=false /
        collapse the standing robot to Idle, resumes directly Holding -> Active on Arm, and
        drops to Idle on explicit Disarm."""
    import asyncio
    import json
    import socket
    import time

    import numpy as np
    from websockets.asyncio.client import connect

    from cad import parameters as P
    from conftest import PY, free_port, stop, wait_port
    from dog1_pi import link as pi_link
    from dog1_pi.protocol import command_from_json
    from dog1_pi.server import Bridge, _QueuedCommand
    from sim import firmware_lib as fw
    from sim import model as M
    from sim.sim_server import MODE_ACTIVE, MODE_HOLDING, MODE_IDLE, SimRobot
    from test_app import CHROME, NODE, _chrome_page

    # (1) C++ Supervisor at 50 ms cadence
    assert hasattr(pi_link, "FLAG_RESUME") and pi_link.FLAG_RESUME == 0x04

    def feed_drivers(sup, t, state=fw.AXIS_CLOSED_LOOP):
        for n in range(1, 13):
            sup.heartbeat(n, t, 0, state)
            sup.encoder(n, t)

    # Boot / Idle: resume edge alone MUST NOT arm from Idle!
    sup = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), int(P.DRIVER_FEEDBACK_TIMEOUT_MS))
    for t in range(0, 250, 50):
        feed_drivers(sup, t, fw.AXIS_IDLE)
        sup.command(t, True, t >= 100)
        assert sup.update(t) == MODE_IDLE, f"resume bypassed Idle rising-edge guard at t={t}"

    # Proper Idle -> Active via enable=False -> enable=True
    feed_drivers(sup, 250, fw.AXIS_IDLE)
    sup.command(250, False, False)
    assert sup.update(250) == MODE_IDLE
    feed_drivers(sup, 300, fw.AXIS_IDLE)
    sup.command(300, True, False)
    assert sup.update(300) == MODE_ACTIVE

    # Advance into Holding via COMMAND_TIMEOUT_MS lapse (no commands for 350 ms)
    for t in range(310, 660, 10):
        feed_drivers(sup, t, fw.AXIS_CLOSED_LOOP)
        m = sup.update(t)
    assert m == MODE_HOLDING

    # Steady enable=True, resume=False at 50 ms does NOT auto-resume and does NOT drop to Idle.
    for t in range(660, 810, 10):
        feed_drivers(sup, t, fw.AXIS_CLOSED_LOOP)
        if t % 50 == 10:
            sup.command(t, True, False)
        assert sup.update(t) == MODE_HOLDING

    # ArmSequencer Holding-resume sequence at 50 ms cadence:
    # (enable=True, resume=False) x 2 -> (enable=True, resume=True) x 2 -> (enable=True, resume=False)
    seq = [
        (True, False), (True, False),
        (True, True), (True, True),
        (True, False), (True, False),
    ]
    modes_seen = []
    t_base = 810
    for idx, (en, res) in enumerate(seq):
        for step in range(5):
            t = t_base + idx * 50 + step * 10
            feed_drivers(sup, t, fw.AXIS_CLOSED_LOOP)
            if step == 0:
                sup.command(t, en, res)
            modes_seen.append(sup.update(t))
    assert MODE_IDLE not in modes_seen, f"NEON-R5-1: Holding -> Active visited limp Idle: {modes_seen}"
    assert modes_seen[-1] == MODE_ACTIVE, f"failed to resume Holding -> Active: {modes_seen}"

    # Stuck resume=True entering Holding must NOT auto-resume when link returns still sending resume=True!
    t = t_base + len(seq) * 50
    feed_drivers(sup, t, fw.AXIS_CLOSED_LOOP)
    sup.command(t, True, True)
    assert sup.update(t) == MODE_ACTIVE
    for dt in range(10, int(P.COMMAND_TIMEOUT_MS) + 40, 10):
        t += 10
        feed_drivers(sup, t, fw.AXIS_CLOSED_LOOP)
        m = sup.update(t)
    assert m == MODE_HOLDING
    for _ in range(4):
        t += 50
        feed_drivers(sup, t, fw.AXIS_CLOSED_LOOP)
        sup.command(t, True, True)  # still high -> no rising edge!
        assert sup.update(t) == MODE_HOLDING, "stuck resume=True auto-resumed without rising edge"
    # Fresh rising edge (resume=False then resume=True) while keeping enable=True resumes cleanly!
    t += 50
    feed_drivers(sup, t, fw.AXIS_CLOSED_LOOP)
    sup.command(t, True, False)
    assert sup.update(t) == MODE_HOLDING
    t += 50
    feed_drivers(sup, t, fw.AXIS_CLOSED_LOOP)
    sup.command(t, True, True)
    assert sup.update(t) == MODE_ACTIVE

    # Explicit Disarm from Holding still transitions Holding -> Idle immediately!
    for _ in range(int(P.COMMAND_TIMEOUT_MS) // 10 + 4):
        t += 10
        feed_drivers(sup, t, fw.AXIS_CLOSED_LOOP)
        m = sup.update(t)
    assert m == MODE_HOLDING
    t += 10
    feed_drivers(sup, t, fw.AXIS_CLOSED_LOOP)
    sup.command(t, False, False)
    assert sup.update(t) == MODE_IDLE

    # Fault -> Clear -> Idle STILL requires enable=False -> enable=True (resume cannot arm from Idle).
    t += 10
    feed_drivers(sup, t, fw.AXIS_IDLE)
    sup.command(t, True, False)
    assert sup.update(t) == MODE_ACTIVE
    t += 10
    for n in range(1, 13):
        sup.heartbeat(n, t, 1 if n == 1 else 0, fw.AXIS_CLOSED_LOOP)
        sup.encoder(n, t)
    assert sup.update(t) == 3  # Fault
    t += 10
    feed_drivers(sup, t, fw.AXIS_IDLE)
    sup.clear_fault(t)
    assert sup.update(t) == MODE_IDLE
    t += 30
    feed_drivers(sup, t, fw.AXIS_IDLE)
    sup.command(t, True, False)
    assert sup.update(t) == MODE_IDLE
    t += 50
    feed_drivers(sup, t, fw.AXIS_IDLE)
    sup.command(t, True, True)
    assert sup.update(t) == MODE_IDLE, "resume bypassed Fault -> Idle rising-edge guard!"
    t += 50
    feed_drivers(sup, t, fw.AXIS_IDLE)
    sup.command(t, False, False)
    assert sup.update(t) == MODE_IDLE
    t += 50
    feed_drivers(sup, t, fw.AXIS_IDLE)
    sup.command(t, True, False)
    assert sup.update(t) == MODE_ACTIVE

    # (2) Pi protocol & Bridge checks
    c_res = command_from_json({"type": "command", "enable": True, "resume": True}, 1)
    assert c_res.flags == (pi_link.FLAG_ENABLE | pi_link.FLAG_RESUME)
    c_nores = command_from_json({"type": "command", "enable": True}, 2)
    assert c_nores.flags == pi_link.FLAG_ENABLE

    b = Bridge(None, 999, {"robot": "dog1"})
    b._flush = lambda: None  # keep frames queued in b.tx to inspect collapsing
    b._write(_QueuedCommand(c_nores, 1), c_nores.flags)
    b._write(_QueuedCommand(c_res, 2), c_res.flags)
    b._write(_QueuedCommand(c_nores, 3), c_nores.flags)
    assert [f for f, _ in b.tx] == [
        pi_link.FLAG_ENABLE,
        pi_link.FLAG_ENABLE | pi_link.FLAG_RESUME,
        pi_link.FLAG_ENABLE,
    ]
    assert [item.client_seq for _, item in b.tx] == [1, 2, 3]

    # Viewer cannot send FLAG_RESUME (even with enable=False) to hijack or resume Holding.
    async def check_viewer_cannot_resume():
        from dog1_pi.camera import LatestFrame
        from dog1_pi.server import start_server

        loop = asyncio.get_running_loop()
        written = []
        br = Bridge(LatestFrame(loop), None, {"robot": "dog1"})
        br._write = lambda data, flags: written.append(flags)
        srv = await start_server(br, "127.0.0.1", 0)
        port = srv.sockets[0].getsockname()[1]
        try:
            async with connect(f"ws://127.0.0.1:{port}/control") as c1, connect(f"ws://127.0.0.1:{port}/control") as c2:
                assert json.loads(await c1.recv())["driver"] is True
                assert json.loads(await c2.recv())["driver"] is False
                await c2.send(json.dumps({"type": "command", "enable": False, "resume": True}))
                await c2.send(json.dumps({"type": "command", "enable": True, "resume": True}))
                await c2.send(json.dumps({"type": "command", "enable": False, "clear_fault": True}))
                await asyncio.sleep(0.08)
                assert written == [], f"viewer resume/clear_fault was forwarded: {written}"
                assert br.driver is not None
        finally:
            srv.close()
            await srv.wait_closed()
            br.detach(loop)

    asyncio.run(check_viewer_cannot_resume())

    # (3) SimRobot direct Holding -> Active at real 50 ms app cadence
    a_sock, b_sock = socket.socketpair()
    for s in (a_sock, b_sock):
        s.setblocking(False)
    try:
        robot = SimRobot(b_sock, lambda _: None, fps=0.0)
        robot._setup()
        a_sock.send(pi_link.Command(seq=1, flags=0, gait=pi_link.GaitMode.STAND).encode())
        for _ in range(15):
            robot._tick()
        a_sock.send(pi_link.Command(seq=2, flags=pi_link.FLAG_ENABLE, gait=pi_link.GaitMode.TROT, vx_mm_s=400).encode())
        seq_n = 3
        for k in range(250):
            if k % 50 == 0 and k > 0:
                a_sock.send(
                    pi_link.Command(seq=seq_n & 0xFF, flags=pi_link.FLAG_ENABLE, gait=pi_link.GaitMode.TROT, vx_mm_s=400).encode()
                )
                seq_n += 1
            robot._tick()
        assert robot.mode == MODE_ACTIVE and robot.ctl.gait.phase > 0.05
        # Timeout into Holding
        for _ in range(int(P.COMMAND_TIMEOUT_MS) + 20):
            robot._tick()
            if robot.mode == MODE_HOLDING:
                break
        assert robot.mode == MODE_HOLDING

        # Send 50 ms spaced Holding-resume sequence (NEVER flags=0!)
        sim_modes = []
        arm_step = P.ARM_SPEED_MAX_RAD_S * robot.ctl.dt
        for flags in (
            pi_link.FLAG_ENABLE,
            pi_link.FLAG_ENABLE,
            pi_link.FLAG_ENABLE | pi_link.FLAG_RESUME,
            pi_link.FLAG_ENABLE | pi_link.FLAG_RESUME,
            pi_link.FLAG_ENABLE,
        ):
            a_sock.send(pi_link.Command(seq=seq_n & 0xFF, flags=flags, gait=pi_link.GaitMode.TROT, vx_mm_s=400).encode())
            seq_n += 1
            for _ in range(50):
                prev = np.concatenate([robot.ctl.targets[leg] for leg in M.LEGS])
                robot._tick()
                cur = np.concatenate([robot.ctl.targets[leg] for leg in M.LEGS])
                sim_modes.append(robot.mode)
                if robot.mode == MODE_ACTIVE and robot.settling:
                    assert float(np.abs(cur - prev).max()) <= arm_step + 1e-5
        assert MODE_IDLE not in sim_modes, f"NEON-R5-1: SimRobot visited Idle during 50 ms Holding resume: {set(sim_modes)}"
        assert robot.mode == MODE_ACTIVE
    finally:
        a_sock.close()
        b_sock.close()

    # (4) Headless Chrome app E2E: reconnect while Holding must NOT drop robot to Idle,
    # Arm must resume directly Holding -> Active, and Disarm must drop to Idle.
    if NODE is None or CHROME is None:
        return

    sim_port = free_port()
    app_port = free_port()
    sim_proc = subprocess.Popen(
        [PY, "sim/sim_server.py", "--port", str(sim_port), "--fps", "0"],
        cwd=ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )
    app_proc = subprocess.Popen(
        [NODE, "app/serve.mjs", "--port", str(app_port)],
        cwd=ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )
    try:
        wait_port(sim_port, sim_proc, 120)
        wait_port(app_port, app_proc, 20)
        sim_url = f"ws://127.0.0.1:{sim_port}"
        app_url = f"http://127.0.0.1:{app_port}"

        async def put_robot_in_holding():
            async with connect(f"{sim_url}/control") as ws:
                assert json.loads(await ws.recv())["driver"] is True
                await ws.send(json.dumps({"type": "command", "enable": False, "gait": "stand"}))
                await asyncio.sleep(0.08)
                await ws.send(json.dumps({"type": "command", "enable": True, "gait": "stand"}))
                end = asyncio.get_running_loop().time() + 3.0
                while asyncio.get_running_loop().time() < end:
                    m = json.loads(await asyncio.wait_for(ws.recv(), 1.0))
                    if m.get("type") == "telemetry" and m.get("mode") == "active":
                        break
                else:
                    raise AssertionError("failed to arm robot before disconnect")
            # Wait > COMMAND_TIMEOUT_MS (300 ms) so robot enters Holding with no driver connected.
            await asyncio.sleep(0.45)

        asyncio.run(put_robot_in_holding())

        with _chrome_page(tmp_path) as cdp:
            cdp.call("Page.navigate", url=f"{app_url}/?robot={sim_url}")
            cdp.until("!!(window.dog1 && window.dog1.state.limits)", 20, "app start")
            cdp.until("window.dog1.state.link && window.dog1.state.link.connected && window.dog1.state.link.driver && !!window.dog1.state.telemetry",
                      15, "connected as driver with telemetry")
            cdp.until("window.dog1.state.telemetryCount >= 3", 5, "initial telemetry")
            # Wait 400 ms (8 x 50 ms app command ticks): robot MUST remain in Holding (NOT Idle!).
            time.sleep(0.4)
            assert cdp.eval("window.dog1.state.telemetry.mode") == "holding", (
                f"NEON-R5-1: reconnecting app dropped Holding robot to {cdp.eval('window.dog1.state.telemetry.mode')!r}"
            )
            assert cdp.eval("window.dog1.arm.state") == "off"

            # Record EVERY telemetry mode seen while clicking Arm to resume from Holding!
            cdp.eval("""(() => {
              window.__r5Modes = [];
              window.dog1.state.link.addEventListener('telemetry', (e) => window.__r5Modes.push(e.detail.mode));
            })()""")
            cdp.eval("document.getElementById('arm').click()")
            cdp.until("window.dog1.state.telemetry.mode === 'active'", 5, "direct Holding -> Active on Arm")
            seen = cdp.eval("window.__r5Modes")
            assert "idle" not in seen, f"NEON-R5-1: Arm from Holding dropped through limp idle! modes={seen}"
            assert "active" in seen, seen

            # Explicit Disarm must still drop Active -> Idle immediately.
            cdp.eval("document.getElementById('disarm').click()")
            cdp.until("window.dog1.state.telemetry.mode === 'idle'", 5, "Idle after Disarm")

            # Re-arm, drop link to enter Holding, reconnect via Connect button, then explicit Disarm -> Idle.
            cdp.eval("document.getElementById('arm').click()")
            cdp.until("window.dog1.state.telemetry.mode === 'active'", 5, "active before second drop")
            cdp.eval("window.dog1.state.link.close()")
            time.sleep(0.45)  # robot enters Holding
            cdp.eval("document.getElementById('connect').click()")
            cdp.until("window.dog1.state.link && window.dog1.state.link.connected && window.dog1.state.link.driver",
                      15, "reconnected via Connect button")
            cdp.until("window.dog1.state.telemetryCount >= 3", 5, "telemetry after Connect")
            time.sleep(0.35)
            assert cdp.eval("window.dog1.state.telemetry.mode") == "holding", "Connect button dropped Holding to Idle"
            cdp.eval("document.getElementById('disarm').click()")
            cdp.until("window.dog1.state.telemetry.mode === 'idle'", 5, "Idle after explicit Disarm from Holding")
    finally:
        stop(app_proc)
        stop(sim_proc)


def test_supervisor_resume_edge_survives_same_pass_burst():
    """CARBON-R6-3: Two back-to-back commands {enable: true, resume: true} followed by
    {enable: true, resume: false} arriving in the same UART/TCP read pass before
    Supervisor::update() must keep resume_request_ latched until update() consumes it,
    while a trailing !enable still cancels resume_request_ and drops Holding -> Idle,
    and stale/out-of-mode resume edges can never fire unexpectedly later."""
    import socket

    from cad import parameters as P
    from dog1_pi import link as pi_link
    from sim import firmware_lib as fw
    from sim.sim_server import MODE_ACTIVE, MODE_HOLDING, MODE_IDLE, SimRobot

    def feed_drivers(sup, t, state=fw.AXIS_CLOSED_LOOP):
        for n in range(1, 13):
            sup.heartbeat(n, t, 0, state)
            sup.encoder(n, t)

    def put_in_holding(sup, t):
        # Arm Idle -> Active
        feed_drivers(sup, t, fw.AXIS_IDLE)
        sup.command(t, False, False)
        assert sup.update(t) == MODE_IDLE
        t += 20
        feed_drivers(sup, t, fw.AXIS_IDLE)
        sup.command(t, True, False)
        assert sup.update(t) == MODE_ACTIVE
        # Let command timeout expire into Holding
        for _ in range(int(P.COMMAND_TIMEOUT_MS) // 10 + 4):
            t += 10
            feed_drivers(sup, t, fw.AXIS_CLOSED_LOOP)
            m = sup.update(t)
        assert m == MODE_HOLDING
        return t

    # (1) Burst {enable: true, resume: false} -> {enable: true, resume: true} -> {enable: true, resume: false}
    # before a single update() MUST transition directly Holding -> Active.
    sup = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), int(P.DRIVER_FEEDBACK_TIMEOUT_MS))
    t = put_in_holding(sup, 0)
    t += 10
    feed_drivers(sup, t, fw.AXIS_CLOSED_LOOP)
    sup.command(t, True, False)
    sup.command(t, True, True)
    sup.command(t, True, False)
    assert sup.update(t) == MODE_ACTIVE, (
        "CARBON-R6-3: trailing {enable: true, resume: false} in same read pass wiped resume_request_!"
    )

    # (2) Burst with trailing Disarm {enable: false, resume: false} MUST cancel resume_request_ -> Idle.
    sup2 = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), int(P.DRIVER_FEEDBACK_TIMEOUT_MS))
    t = put_in_holding(sup2, 0)
    t += 10
    feed_drivers(sup2, t, fw.AXIS_CLOSED_LOOP)
    sup2.command(t, True, False)
    sup2.command(t, True, True)
    sup2.command(t, False, False)
    assert sup2.update(t) == MODE_IDLE, "trailing !enable disarm must cancel latched resume_request_"

    # (3) Stale resume_request_ across a command timeout (!fresh) must NOT fire on a later enable=True, resume=False.
    sup3 = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), int(P.DRIVER_FEEDBACK_TIMEOUT_MS))
    t = put_in_holding(sup3, 0)
    t += 10
    sup3.command(t, True, False)
    sup3.command(t, True, True)
    # Advance past COMMAND_TIMEOUT_MS before update() runs -> !fresh clears stale resume_request_
    t += int(P.COMMAND_TIMEOUT_MS) + 20
    feed_drivers(sup3, t, fw.AXIS_CLOSED_LOOP)
    assert sup3.update(t) == MODE_HOLDING
    t += 10
    feed_drivers(sup3, t, fw.AXIS_CLOSED_LOOP)
    sup3.command(t, True, False)
    assert sup3.update(t) == MODE_HOLDING, "stale timed-out resume_request_ fired unexpectedly!"

    # (4) Resume burst while in Idle must NOT arm or leak into a later Holding state.
    sup4 = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), int(P.DRIVER_FEEDBACK_TIMEOUT_MS))
    feed_drivers(sup4, 10, fw.AXIS_IDLE)
    sup4.command(10, True, False)
    sup4.command(10, True, True)
    sup4.command(10, True, False)
    assert sup4.update(10) == MODE_IDLE

    # (5) End-to-end SimRobot single-pass socket burst (191 bytes: 0x1, 0x1, 0x5, 0x5, 0x1).
    a_sock, b_sock = socket.socketpair()
    for s in (a_sock, b_sock):
        s.setblocking(False)
    try:
        robot = SimRobot(b_sock, lambda _: None, fps=0.0)
        robot._setup()
        a_sock.send(pi_link.Command(seq=1, flags=0, gait=pi_link.GaitMode.STAND).encode())
        for _ in range(15):
            robot._tick()
        a_sock.send(pi_link.Command(seq=2, flags=pi_link.FLAG_ENABLE, gait=pi_link.GaitMode.STAND).encode())
        for _ in range(15):
            robot._tick()
        assert robot.mode == MODE_ACTIVE
        for _ in range(int(P.COMMAND_TIMEOUT_MS) + 20):
            robot._tick()
            if robot.mode == MODE_HOLDING:
                break
        assert robot.mode == MODE_HOLDING

        burst = b"".join(
            pi_link.Command(seq=10 + i, flags=fl, gait=pi_link.GaitMode.STAND).encode()
            for i, fl in enumerate((
                pi_link.FLAG_ENABLE,
                pi_link.FLAG_ENABLE,
                pi_link.FLAG_ENABLE | pi_link.FLAG_RESUME,
                pi_link.FLAG_ENABLE | pi_link.FLAG_RESUME,
                pi_link.FLAG_ENABLE,
            ))
        )
        a_sock.send(burst)
        robot._tick()
        assert robot.mode == MODE_ACTIVE, (
            f"CARBON-R6-3: SimRobot lost Holding resume on single-pass burst (mode={robot.mode})"
        )
    finally:
        a_sock.close()
        b_sock.close()


# ---------------------------------------------------------------------------
# Council R5 (CARBON-R5-1): VL53L1X non-blocking LPI2C1 timeout/guard,
# status & length-checked reads, backoff, and ObstacleStop range ceiling
# ---------------------------------------------------------------------------

def test_tof_hw_non_blocking_i2c_faults_truncated_reads_and_backoff(tmp_path):
    """CARBON-R5-1, NEON-R6-1/CARBON-R6-1, and OPUS-R7-1:
    (1) tof_hw.cpp configures IMXRT_LPI2C1 with TIMECFG (monitors both SCL & SDA) and a
        sub-millisecond PINLOW timeout (~500 us, vs stock WireIMXRT 15 ms).
    (2) poll() gates on bus-idle (BBF/MBF/PLTF -> 0 Wire calls, including static idle-bus
        SCL/SDA shorts where PLTF=1 with BBF=0), checks endTransmission()==0 and exact
        requestFrom()==len / available()>=len, backs off 50->100 ms on errors, and recovers
        via non-blocking LPI2C_MCR_RST + bounded open-drain bus clear (<= 9 SCL pulses + STOP,
        <= 100 us, UM10204 sec 3.1.16) + Wire.begin() + setClock(400000) + configureLpi2cTimeout()
        so both NACK/transient glitches AND a desynced VL53L1X holding SDA low recover
        automatically without reboot or blocking loop().
    (3) Healthy poll() tolerates brief t_BUF MBF=1 between back-to-back transfers,
        rate-limits to sensor cadence, rejects ranges > TOF_RANGE_MAX_MM as invalid, and
        fw.ObstacleStop also fails closed on corrupted > TOF_RANGE_MAX_MM readings."""
    from cad import parameters as P
    from sim import firmware_lib as fw

    # Part A: ObstacleStop must fail closed on out-of-range / corrupted 64351 mm readings.
    obs = fw.ObstacleStop()
    obs.on_reading(0, True, 800.0, 0.0)
    assert not obs.blocked(40)
    for t in range(40, 280, 40):
        obs.on_reading(t, True, 64351.0, 0.0)
    assert obs.blocked(250), "CARBON-R5-1: ObstacleStop accepted 64351 mm corrupted range instead of going stale!"

    # Part B: Compile real firmware/lib/sensors_hw/src/tof_hw.cpp with LPI2C1 mock + mock Wire.
    gp = _load_module("dog1_gen_params_r5_tof", ROOT / "firmware" / "gen_params.py")
    rendered = gp.render(P)
    assert "TOF_RANGE_MAX_MM" in rendered, "gen_params.py must emit TOF_RANGE_MAX_MM for firmware fail-closed check"

    inc = tmp_path / "inc"
    inc.mkdir()
    (inc / "dog1_params.h").write_text(rendered)
    (inc / "Arduino.h").write_text(
        r"""#pragma once
#include <stdint.h>

constexpr uint8_t LOW = 0u;
constexpr uint8_t HIGH = 1u;
constexpr uint8_t INPUT = 0u;
constexpr uint8_t OUTPUT = 1u;
constexpr uint8_t INPUT_PULLUP = 2u;
constexpr uint8_t INPUT_PULLDOWN = 3u;
constexpr uint8_t OUTPUT_OPENDRAIN = 4u;

constexpr uint32_t LPI2C_MCR_MEN = (1u << 0);
constexpr uint32_t LPI2C_MCR_RST = (1u << 1);
constexpr uint32_t LPI2C_MCR_RTF = (1u << 8);
constexpr uint32_t LPI2C_MCR_RRF = (1u << 9);
constexpr uint32_t LPI2C_MSR_EPF = (1u << 8);
constexpr uint32_t LPI2C_MSR_SDF = (1u << 9);
constexpr uint32_t LPI2C_MSR_NDF = (1u << 10);
constexpr uint32_t LPI2C_MSR_ALF = (1u << 11);
constexpr uint32_t LPI2C_MSR_FEF = (1u << 12);
constexpr uint32_t LPI2C_MSR_PLTF = (1u << 13);
constexpr uint32_t LPI2C_MSR_MBF = (1u << 24);
constexpr uint32_t LPI2C_MSR_BBF = (1u << 25);
constexpr uint32_t LPI2C_MCFGR1_AUTOSTOP = (1u << 8);
constexpr uint32_t LPI2C_MCFGR1_TIMECFG = (1u << 10);
constexpr uint32_t LPI2C_MCFGR1_PRESCALE(uint32_t n) { return (n & 0x7u); }
constexpr uint32_t LPI2C_MCFGR2_BUSIDLE(uint32_t n) { return (n & 0xFFFu); }
constexpr uint32_t LPI2C_MCFGR3_PINLOW(uint32_t n) { return ((n & 0xFFFu) << 8); }
constexpr uint32_t LPI2C_MTDR_CMD_STOP = (2u << 8);

// Faithful stateful i.MX RT1062 LPI2C1 register model (RM section 47.4.1):
// - MSR[25:24] (BBF, MBF) are READ-ONLY hardware status flags; MSR[14:8] are W1C.
// - MCFGR1/MCFGR2/MCFGR3/MCCR0 are only writable when MEN=0 and RST=0.
// - MCR[RST] resets master FSM, FIFOs, config registers, MBF/BBF, and releases master SCL hold.
// - MCR[RTF] without MCR[RST] flushes TX FIFO (wiping WireIMXRT's queued CMD_STOP); with
//   MBF=1 and AUTOSTOP=0, master stays busy holding SCL low until PINLOW asserts PLTF!
struct IMXRT_LPI2C_t {
  struct McrReg {
    IMXRT_LPI2C_t* p = nullptr;
    uint32_t val = 0;
    operator uint32_t() const { return val; }
    McrReg& operator=(uint32_t v);
    McrReg& operator|=(uint32_t v) { return (*this = (val | v)); }
  };
  struct MsrReg {
    IMXRT_LPI2C_t* p = nullptr;
    uint32_t val = 0;
    operator uint32_t() const { return val; }
    MsrReg& operator=(uint32_t v) {
      // Hardware W1C for bits [14:8] only; read-only BBF/MBF bits [25:24] are NOT writable!
      val &= ~(v & 0x00007F00u);
      return *this;
    }
  };
  struct CfgReg {
    IMXRT_LPI2C_t* p = nullptr;
    uint32_t val = 0;
    operator uint32_t() const { return val; }
    CfgReg& operator=(uint32_t v) {
      if ((p->MCR.val & (LPI2C_MCR_MEN | LPI2C_MCR_RST)) == 0u) val = v;
      return *this;
    }
  };
  struct MtdrReg {
    IMXRT_LPI2C_t* p = nullptr;
    MtdrReg& operator=(uint32_t v) {
      if ((p->MCR.val & LPI2C_MCR_RST) == 0u && v == LPI2C_MTDR_CMD_STOP) {
        p->tx_fifo_has_stop = true;
      }
      return *this;
    }
  };

  McrReg MCR{this, 0};
  MsrReg MSR{this, 0};
  CfgReg MCFGR1{this, 0};
  CfgReg MCFGR2{this, 0};
  CfgReg MCFGR3{this, 0};
  CfgReg MCCR0{this, 0};
  MtdrReg MTDR{this};

  bool pins_muxed_to_lpi2c = false;
  bool tx_fifo_has_stop = false;
  bool master_holding_scl_low = false;
  bool ext_scl_low = false;
  bool ext_sda_low = false;
  bool slave_holding_sda = false;
  uint32_t slave_release_edges = 9u;
  uint32_t slave_scl_falling_edges = 0u;
  uint32_t gpio_scl_falling_edges = 0u;
  uint32_t gpio_scl_drive_low_attempts = 0u;
  bool bus_clear_stop_seen = false;
  bool push_pull_violation = false;
  uint32_t rst_pulses = 0;
  uint32_t stop_flushed_while_busy = 0;

  void hwSetMsrBits(uint32_t bits) { MSR.val |= bits; }
  void hwClearMsrBits(uint32_t bits) { MSR.val &= ~bits; }

  void advanceMs(uint32_t dt_ms) {
    if (dt_ms == 0u) return;
    // Brief t_BUF (0.75 us) after a completed STOP clears well within 1 ms.
    if ((MSR.val & LPI2C_MSR_MBF) != 0u && (MSR.val & LPI2C_MSR_BBF) == 0u &&
        !master_holding_scl_low && !tx_fifo_has_stop) {
      MSR.val &= ~LPI2C_MSR_MBF;
    }
    // Queued CMD_STOP clocks out in ~2.5 us if external lines are free.
    if (tx_fifo_has_stop && (MCR.val & LPI2C_MCR_MEN) != 0u && (MCR.val & LPI2C_MCR_RST) == 0u) {
      if (!ext_scl_low && !ext_sda_low && !slave_holding_sda) {
        tx_fifo_has_stop = false;
        master_holding_scl_low = false;
        MSR.val &= ~(LPI2C_MSR_MBF | LPI2C_MSR_BBF);
        MSR.val |= LPI2C_MSR_SDF;
      }
    }
    // With AUTOSTOP=0 and an empty TX FIFO while MBF=1, master holds SCL low waiting for MTDR.
    if ((MSR.val & LPI2C_MSR_MBF) != 0u && (MSR.val & LPI2C_MSR_BBF) != 0u &&
        !tx_fifo_has_stop && (MCFGR1.val & LPI2C_MCFGR1_AUTOSTOP) == 0u) {
      master_holding_scl_low = true;
    }
    // Hardware PINLOW timeout monitor (runs whenever MEN=1 and PINLOW>0).
    // At 24 MHz, PINLOW <= 94 ticks is <= 1 ms, so any dt_ms >= 1 ms trips PLTF if monitored line is low.
    const uint32_t pinlow = (MCFGR3.val >> 8) & 0xFFFu;
    const bool monitor_sda = (MCFGR1.val & LPI2C_MCFGR1_TIMECFG) != 0u;
    const bool scl_low = master_holding_scl_low || ext_scl_low;
    const bool sda_low = ext_sda_low || slave_holding_sda;
    if ((MCR.val & LPI2C_MCR_MEN) != 0u && (MCR.val & LPI2C_MCR_RST) == 0u && pinlow > 0u) {
      const uint32_t timeout_us = (pinlow * 256u) / 24u;
      if (dt_ms * 1000u >= timeout_us && (scl_low || (monitor_sda && sda_low))) {
        MSR.val |= LPI2C_MSR_PLTF;
      }
    }
    // BUSIDLE clears BBF once both lines stay high and master is not busy.
    if (!scl_low && !sda_low && (MSR.val & LPI2C_MSR_MBF) == 0u &&
        (MCFGR2.val & 0xFFFu) > 0u) {
      MSR.val &= ~LPI2C_MSR_BBF;
    }
  }
};

inline IMXRT_LPI2C_t::McrReg& IMXRT_LPI2C_t::McrReg::operator=(uint32_t v) {
  if ((v & LPI2C_MCR_RST) != 0u) {
    // Master software reset clears FSM, FIFOs, busy flags, config regs, and releases SCL.
    val = LPI2C_MCR_RST;
    p->MSR.val = 0u;
    p->MCFGR1.val = 0u;
    p->MCFGR2.val = 0u;
    p->MCFGR3.val = 0u;
    p->MCCR0.val = 0u;
    p->tx_fifo_has_stop = false;
    p->master_holding_scl_low = false;
    ++p->rst_pulses;
    return *this;
  }
  if ((v & LPI2C_MCR_RTF) != 0u) {
    if (p->tx_fifo_has_stop && (p->MSR.val & LPI2C_MSR_MBF) != 0u) {
      ++p->stop_flushed_while_busy;
    }
    p->tx_fifo_has_stop = false;
    if ((p->MSR.val & LPI2C_MSR_MBF) != 0u && (p->MCFGR1.val & LPI2C_MCFGR1_AUTOSTOP) == 0u) {
      p->master_holding_scl_low = true;
    }
  }
  val = v & ~(LPI2C_MCR_RTF | LPI2C_MCR_RRF);  // RTF/RRF are write-only self-clearing strobes
  return *this;
}

extern IMXRT_LPI2C_t IMXRT_LPI2C1;

void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t val);
void digitalWriteFast(uint8_t pin, uint8_t val);
uint8_t digitalRead(uint8_t pin);
void delayMicroseconds(uint32_t us);
uint32_t millis();
"""
    )
    (inc / "Wire.h").write_text(
        r"""#pragma once
#include <stdint.h>
#include <vector>
#include "Arduino.h"

class TwoWire {
 public:
  void begin() {
    ++begin_calls;
    IMXRT_LPI2C1.MCR = LPI2C_MCR_RST;
    setClock(100000);
    // Mirrors WireIMXRT.cpp:26-27 (configSDApin / configSCLpin restore LPI2C1 pin mux + PINCONFIG).
    IMXRT_LPI2C1.pins_muxed_to_lpi2c = true;
  }
  void setClock(uint32_t hz) {
    // Mirrors Teensyduino WireIMXRT.cpp:483-516 (clears RST/MEN, sets MCCR0/MCFGR1/MCFGR2/MCFGR3, enables MEN).
    clock_hz = hz;
    IMXRT_LPI2C1.MCR = 0u;
    IMXRT_LPI2C1.MCCR0 = (hz >= 400000u) ? 0x0C121A1Cu : 0x1928373Bu;
    IMXRT_LPI2C1.MCFGR1 = LPI2C_MCFGR1_PRESCALE(hz >= 400000u ? 0u : 1u);  // TIMECFG=0!
    IMXRT_LPI2C1.MCFGR2 = LPI2C_MCFGR2_BUSIDLE(hz >= 400000u ? 3600u : 3000u);
    IMXRT_LPI2C1.MCFGR3 = LPI2C_MCFGR3_PINLOW(1407u);  // stock WireIMXRT 15 ms timeout
    IMXRT_LPI2C1.MCR = LPI2C_MCR_MEN;
  }
  void beginTransmission(uint8_t addr) {
    tx_addr = addr;
    tx_buf.clear();
  }
  size_t write(uint8_t b) {
    tx_buf.push_back(b);
    return 1;
  }
  uint8_t endTransmission();
  uint8_t requestFrom(uint8_t addr, uint8_t qty);
  int available() const { return static_cast<int>(rx_buf.size() - rx_pos); }
  int read() {
    if (rx_pos >= rx_buf.size()) return -1;
    return rx_buf[rx_pos++];
  }

  uint32_t begin_calls = 0;
  uint32_t clock_hz = 0;
  uint8_t tx_addr = 0;
  std::vector<uint8_t> tx_buf;
  std::vector<uint8_t> rx_buf;
  size_t rx_pos = 0;
};
extern TwoWire Wire;
"""
    )
    (inc / "VL53L1X.h").write_text(
        r"""#pragma once
#include <stdint.h>
class TwoWire;
namespace sim {
extern uint8_t gInitLastStatus;
extern bool gInitTimeout;
}
class VL53L1X {
 public:
  enum regAddr : uint16_t {
    VHV_CONFIG__TIMEOUT_MACROP_LOOP_BOUND = 0x0008,
    VHV_CONFIG__INIT = 0x000B,
    GPIO__TIO_HV_STATUS = 0x0031,
    CAL_CONFIG__VCSEL_START = 0x0047,
    PHASECAL_CONFIG__OVERRIDE = 0x004D,
    DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT = 0x0054,
    SYSTEM__INTERRUPT_CLEAR = 0x0086,
    RESULT__RANGE_STATUS = 0x0089,
    PHASECAL_RESULT__VCSEL_START = 0x00D8,
  };
  enum DistanceMode { Short = 0, Medium = 1, Long = 2, Unknown = 3 };
  enum RangeStatus : uint8_t { RangeValid = 0, SigmaFail = 1, SignalFail = 2, None = 255 };
  struct RangingData { uint16_t range_mm = 0; RangeStatus range_status = None; } ranging_data;
  uint8_t last_status = 0;
  bool sim_timeout = false;

  void setBus(TwoWire*) {}
  void setTimeout(uint16_t) {}
  uint8_t getAddress() const { return 0x29u; }
  bool init() {
    last_status = sim::gInitLastStatus;
    sim_timeout = sim::gInitTimeout;
    return true;
  }
  bool setDistanceMode(DistanceMode) { return true; }
  bool setMeasurementTimingBudget(uint32_t) { return true; }
  void setROISize(uint8_t, uint8_t) {}
  void startContinuous(uint32_t) {}
  bool timeoutOccurred() { bool t = sim_timeout; sim_timeout = false; return t; }
  bool dataReady() { return false; }
  uint16_t read(bool = true) { return 0; }
};
"""
    )
    harness = tmp_path / "tof_r5_harness.cpp"
    harness.write_text(
        r"""#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>
#include "Arduino.h"
#include "Wire.h"
#include "VL53L1X.h"
#include "dog1_params.h"
#include "sensing.h"
#include "sensors_hw.h"

IMXRT_LPI2C_t IMXRT_LPI2C1{};
TwoWire Wire;

namespace sim {
uint8_t gInitLastStatus = 0u;
bool gInitTimeout = false;
uint32_t gNowMs = 0;
uint32_t gDelayUsPass = 0;
uint32_t gDelayUsTotal = 0;
uint8_t gSdaMode = INPUT;
uint8_t gSclMode = INPUT;
uint8_t gSdaDr = HIGH;  // Worst-case non-POR latch (NEON-R12-1 / CARBON-R11-1)
uint8_t gSclDr = HIGH;
uint32_t gOpenDrainHighEntryGlitches = 0;
bool gPrevSdaBus = true;
bool gPrevSclBus = true;
bool gPrevSdaDrivenLowByGpio = false;
uint32_t gEndTxCalls = 0;
uint32_t gReqFromCalls = 0;
uint32_t gIntClearWrites = 0;
uint32_t gDssWrites = 0;
uint16_t gLastReg = 0;
uint8_t gNextTxStatus = 0;
uint32_t gNextTxCostMs = 0;
bool gNextTxSetsPltf = false;
uint32_t gStuckWirePenaltyMs = 0;
bool gNextReqTruncated = false;
bool gNextReqBuggyFour = false;
bool gNextReqPostFillPltf = false;
bool gNextReqPostFillAlf = false;
bool gNextReqNoSdfCleanMsr = false;
bool gNextReqSdfWithAlf = false;
bool gNextReqSdfWithFef = false;
bool gDataReady = true;
uint8_t gRangeStatus = 9u;     // RANGECOMPLETE
uint8_t gStreamCount = 1u;
uint16_t gRawRange = 815u;     // (815 * 2011 + 1024) / 2048 = 800 mm

void setTimeMs(uint32_t target_ms) {
  if (target_ms > gNowMs) {
    const uint32_t dt = target_ms - gNowMs;
    gNowMs = target_ms;
    IMXRT_LPI2C1.advanceMs(dt);
  } else {
    gNowMs = target_ms;
  }
}

void advanceMs(uint32_t dt_ms) { setTimeMs(gNowMs + dt_ms); }

bool sdaBusHigh() {
  const bool gpio_low = (!IMXRT_LPI2C1.pins_muxed_to_lpi2c && gSdaMode == OUTPUT_OPENDRAIN && gSdaDr == LOW);
  return !IMXRT_LPI2C1.ext_sda_low && !IMXRT_LPI2C1.slave_holding_sda && !gpio_low;
}

bool sclBusHigh() {
  const bool gpio_low = (!IMXRT_LPI2C1.pins_muxed_to_lpi2c && gSclMode == OUTPUT_OPENDRAIN && gSclDr == LOW);
  return !IMXRT_LPI2C1.master_holding_scl_low && !IMXRT_LPI2C1.ext_scl_low && !gpio_low;
}

void updateBusEdges() {
  bool sda = sdaBusHigh();
  const bool scl = sclBusHigh();
  const bool gpio_drove_scl_low =
      (!IMXRT_LPI2C1.pins_muxed_to_lpi2c && gSclMode == OUTPUT_OPENDRAIN && gSclDr == LOW);
  const bool gpio_drove_sda_low =
      (!IMXRT_LPI2C1.pins_muxed_to_lpi2c && gSdaMode == OUTPUT_OPENDRAIN && gSdaDr == LOW);
  if (gpio_drove_scl_low) {
    ++IMXRT_LPI2C1.gpio_scl_drive_low_attempts;
  }
  if (gPrevSclBus && !scl && gpio_drove_scl_low &&
      !IMXRT_LPI2C1.ext_scl_low && !IMXRT_LPI2C1.master_holding_scl_low) {
    ++IMXRT_LPI2C1.gpio_scl_falling_edges;
    if (IMXRT_LPI2C1.slave_holding_sda) {
      ++IMXRT_LPI2C1.slave_scl_falling_edges;
      if (IMXRT_LPI2C1.slave_scl_falling_edges >= IMXRT_LPI2C1.slave_release_edges) {
        IMXRT_LPI2C1.slave_holding_sda = false;
        sda = sdaBusHigh();
      }
    }
  }
  if (gPrevSdaDrivenLowByGpio && !gpio_drove_sda_low && sda && scl && gPrevSclBus) {
    IMXRT_LPI2C1.bus_clear_stop_seen = true;
  }
  gPrevSdaBus = sda;
  gPrevSclBus = scl;
  gPrevSdaDrivenLowByGpio = gpio_drove_sda_low;
}
}  // namespace sim

void pinMode(uint8_t pin, uint8_t mode) {
  if (pin != 18u && pin != 19u) return;
  if (mode == OUTPUT) IMXRT_LPI2C1.push_pull_violation = true;
  IMXRT_LPI2C1.pins_muxed_to_lpi2c = false;
  if (pin == 18u) {
    const bool wasInput = (sim::gSdaMode != OUTPUT && sim::gSdaMode != OUTPUT_OPENDRAIN);
    if (mode == OUTPUT_OPENDRAIN && wasInput && sim::gSdaDr == HIGH) ++sim::gOpenDrainHighEntryGlitches;
    sim::gSdaMode = mode;
  }
  if (pin == 19u) {
    const bool wasInput = (sim::gSclMode != OUTPUT && sim::gSclMode != OUTPUT_OPENDRAIN);
    if (mode == OUTPUT_OPENDRAIN && wasInput && sim::gSclDr == HIGH) ++sim::gOpenDrainHighEntryGlitches;
    sim::gSclMode = mode;
  }
  sim::updateBusEdges();
}

void digitalWriteFast(uint8_t pin, uint8_t val) {
  // Mirrors Teensy 4.1 GPIO6_DR_SET/CLEAR: updates GPIO_DR unconditionally even when GDIR == 0.
  if (pin == 18u) sim::gSdaDr = val ? HIGH : LOW;
  if (pin == 19u) sim::gSclDr = val ? HIGH : LOW;
  sim::updateBusEdges();
}

void digitalWrite(uint8_t pin, uint8_t val) {
  // Mirrors Teensy 4.1 digital.c:124-139: DR changes only when pin is in output mode.
  if (pin == 18u && (sim::gSdaMode == OUTPUT_OPENDRAIN || sim::gSdaMode == OUTPUT)) {
    sim::gSdaDr = val ? HIGH : LOW;
  } else if (pin == 19u && (sim::gSclMode == OUTPUT_OPENDRAIN || sim::gSclMode == OUTPUT)) {
    sim::gSclDr = val ? HIGH : LOW;
  }
  sim::updateBusEdges();
}

uint8_t digitalRead(uint8_t pin) {
  if (pin == 18u) return sim::sdaBusHigh() ? HIGH : LOW;
  if (pin == 19u) return sim::sclBusHigh() ? HIGH : LOW;
  return LOW;
}

void delayMicroseconds(uint32_t us) {
  sim::gDelayUsPass += us;
  sim::gDelayUsTotal += us;
}

uint32_t millis() { return sim::gNowMs; }

static bool waitIdleSim() {
  // Mirrors WireIMXRT.cpp:75-92
  const uint32_t status = IMXRT_LPI2C1.MSR;
  if ((status & LPI2C_MSR_BBF) != 0u && (status & LPI2C_MSR_MBF) == 0u) {
    if (sim::gStuckWirePenaltyMs > 0u) sim::advanceMs(sim::gStuckWirePenaltyMs);
    return false;
  }
  IMXRT_LPI2C1.MSR = 0x00007F00u;
  return true;
}

uint8_t TwoWire::endTransmission() {
  ++sim::gEndTxCalls;
  if (!IMXRT_LPI2C1.pins_muxed_to_lpi2c ||
      (IMXRT_LPI2C1.MCR & LPI2C_MCR_MEN) == 0u || (IMXRT_LPI2C1.MCR & LPI2C_MCR_RST) != 0u ||
      IMXRT_LPI2C1.MCCR0 == 0u) {
    return 4u;  // LPI2C1 or pin mux not properly re-initialized after MCR_RST / GPIO clear!
  }
  if (!waitIdleSim()) return 4u;

  // Bus is physically shorted low externally or held by a desynced slave: PINLOW aborts in ~501 us (<= 1 ms).
  if (IMXRT_LPI2C1.ext_scl_low || IMXRT_LPI2C1.ext_sda_low || IMXRT_LPI2C1.slave_holding_sda) {
    IMXRT_LPI2C1.hwSetMsrBits(LPI2C_MSR_MBF | LPI2C_MSR_BBF | LPI2C_MSR_PLTF);
    sim::advanceMs(1u);
    IMXRT_LPI2C1.MCR |= LPI2C_MCR_RTF | LPI2C_MCR_RRF;
    IMXRT_LPI2C1.MTDR = LPI2C_MTDR_CMD_STOP;
    return 4u;
  }

  if (sim::gNextTxCostMs > 0u) {
    sim::advanceMs(sim::gNextTxCostMs);
    sim::gNextTxCostMs = 0u;
  }
  if (sim::gNextTxSetsPltf) {
    sim::gNextTxSetsPltf = false;
    // Mirrors WireIMXRT.cpp:139-143 on PLTF: MBF=1, BBF=1, PLTF=1, RTF|RRF, MTDR=CMD_STOP, return 4.
    IMXRT_LPI2C1.hwSetMsrBits(LPI2C_MSR_MBF | LPI2C_MSR_BBF | LPI2C_MSR_PLTF);
    IMXRT_LPI2C1.MCR |= LPI2C_MCR_RTF | LPI2C_MCR_RRF;
    IMXRT_LPI2C1.MTDR = LPI2C_MTDR_CMD_STOP;
    return 4u;
  }
  if (sim::gNextTxStatus == 2u) {
    // Mirrors WireIMXRT.cpp:134-138 on NACK: MBF=1, BBF=1, NDF=1, RTF|RRF, MTDR=CMD_STOP, return 2.
    // Crucially, CMD_STOP is STILL in TX FIFO when endTransmission() returns!
    IMXRT_LPI2C1.hwSetMsrBits(LPI2C_MSR_MBF | LPI2C_MSR_BBF | LPI2C_MSR_NDF);
    IMXRT_LPI2C1.MCR |= LPI2C_MCR_RTF | LPI2C_MCR_RRF;
    IMXRT_LPI2C1.MTDR = LPI2C_MTDR_CMD_STOP;
    return 2u;
  }
  if (tx_buf.size() >= 2u) {
    sim::gLastReg = static_cast<uint16_t>((static_cast<uint16_t>(tx_buf[0]) << 8) | tx_buf[1]);
    if (tx_buf.size() > 2u && sim::gNextTxStatus == 0u) {
      if (sim::gLastReg == VL53L1X::SYSTEM__INTERRUPT_CLEAR) ++sim::gIntClearWrites;
      if (sim::gLastReg == VL53L1X::DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT) ++sim::gDssWrites;
    }
  }
  // Healthy completion: STOP detected (SDF=1, BBF=0); MBF may briefly linger for ~0.75 us t_BUF.
  IMXRT_LPI2C1.hwClearMsrBits(LPI2C_MSR_BBF);
  IMXRT_LPI2C1.hwSetMsrBits(LPI2C_MSR_SDF | LPI2C_MSR_MBF);
  return sim::gNextTxStatus;
}

uint8_t TwoWire::requestFrom(uint8_t, uint8_t qty) {
  ++sim::gReqFromCalls;
  if (!IMXRT_LPI2C1.pins_muxed_to_lpi2c ||
      (IMXRT_LPI2C1.MCR & LPI2C_MCR_MEN) == 0u || (IMXRT_LPI2C1.MCR & LPI2C_MCR_RST) != 0u ||
      IMXRT_LPI2C1.MCCR0 == 0u) {
    return 0u;
  }
  if (!waitIdleSim()) return 4u;
  rx_buf.clear();
  rx_pos = 0;
  if (sim::gNextReqBuggyFour) {
    // Mimic Teensyduino WireIMXRT.cpp:158 bug: returns 4 on wait_idle() failure with empty rxBuffer!
    return 4u;
  }
  if (IMXRT_LPI2C1.ext_scl_low || IMXRT_LPI2C1.ext_sda_low || IMXRT_LPI2C1.slave_holding_sda) {
    IMXRT_LPI2C1.hwSetMsrBits(LPI2C_MSR_MBF | LPI2C_MSR_BBF | LPI2C_MSR_PLTF);
    sim::advanceMs(1u);
    IMXRT_LPI2C1.MCR |= LPI2C_MCR_RTF | LPI2C_MCR_RRF;
    IMXRT_LPI2C1.MTDR = LPI2C_MTDR_CMD_STOP;
    return 0u;
  }
  // Healthy completion: SDF=1, BBF=0, brief t_BUF MBF=1 (unless post-fill PLTF/ALF fault injected).
  if (sim::gLastReg == VL53L1X::GPIO__TIO_HV_STATUS && qty == 1u) {
    rx_buf.push_back(sim::gDataReady ? 0x00u : 0x01u);  // active low bit0
    if (sim::gNextReqPostFillPltf) {
      sim::gNextReqPostFillPltf = false;
      IMXRT_LPI2C1.hwClearMsrBits(LPI2C_MSR_SDF);
      IMXRT_LPI2C1.hwSetMsrBits(LPI2C_MSR_MBF | LPI2C_MSR_BBF | LPI2C_MSR_PLTF);
      IMXRT_LPI2C1.MCR |= LPI2C_MCR_RTF | LPI2C_MCR_RRF;
      IMXRT_LPI2C1.MTDR = LPI2C_MTDR_CMD_STOP;
      return 1u;  // Mirrors WireIMXRT::requestFrom returning rxBufferLength despite PLTF on STOP!
    }
    IMXRT_LPI2C1.hwClearMsrBits(LPI2C_MSR_BBF);
    IMXRT_LPI2C1.hwSetMsrBits(LPI2C_MSR_SDF | LPI2C_MSR_MBF);
    return 1u;
  }
  if (sim::gLastReg == VL53L1X::RESULT__RANGE_STATUS && qty == 17u) {
    if (sim::gNextReqTruncated) {
      // Carbon's exact 3-byte truncated read repro: range_status=9, report=0, stream_count=1!
      IMXRT_LPI2C1.hwClearMsrBits(LPI2C_MSR_BBF);
      IMXRT_LPI2C1.hwSetMsrBits(LPI2C_MSR_SDF | LPI2C_MSR_MBF);
      rx_buf = {9u, 0u, 1u};
      return 3u;
    }
    rx_buf.assign(17u, 0u);
    rx_buf[0] = sim::gRangeStatus;
    rx_buf[2] = sim::gStreamCount;
    rx_buf[3] = 0x04u; rx_buf[4] = 0x00u;  // dss spads
    rx_buf[7] = 0x00u; rx_buf[8] = 0x10u;  // ambient
    rx_buf[13] = static_cast<uint8_t>(sim::gRawRange >> 8);
    rx_buf[14] = static_cast<uint8_t>(sim::gRawRange & 0xFFu);
    rx_buf[15] = 0x02u; rx_buf[16] = 0x00u;  // peak signal
    if (sim::gNextReqPostFillAlf) {
      sim::gNextReqPostFillAlf = false;
      IMXRT_LPI2C1.hwClearMsrBits(LPI2C_MSR_BBF | LPI2C_MSR_MBF | LPI2C_MSR_SDF);
      IMXRT_LPI2C1.hwSetMsrBits(LPI2C_MSR_ALF);
      IMXRT_LPI2C1.MCR |= LPI2C_MCR_RTF | LPI2C_MCR_RRF;
      return 17u;  // Mirrors WireIMXRT::requestFrom returning 17 despite ALF and SDF=0!
    }
    if (sim::gNextReqNoSdfCleanMsr) {
      sim::gNextReqNoSdfCleanMsr = false;
      // OPUS-R10-3 (kills M2 alone): WireIMXRT 50 ms timeout returns 17 with SDF=0, BBF=0, MBF=0, and NO error flags!
      IMXRT_LPI2C1.hwClearMsrBits(LPI2C_MSR_BBF | LPI2C_MSR_MBF | LPI2C_MSR_SDF |
                                  LPI2C_MSR_PLTF | LPI2C_MSR_ALF | LPI2C_MSR_NDF | LPI2C_MSR_FEF);
      return 17u;
    }
    if (sim::gNextReqSdfWithAlf) {
      sim::gNextReqSdfWithAlf = false;
      // OPUS-R10-3 (kills M3 alone): SDF=1, BBF=0, MBF=0 with ONLY ALF set!
      IMXRT_LPI2C1.hwClearMsrBits(LPI2C_MSR_BBF | LPI2C_MSR_MBF | LPI2C_MSR_PLTF | LPI2C_MSR_NDF | LPI2C_MSR_FEF);
      IMXRT_LPI2C1.hwSetMsrBits(LPI2C_MSR_SDF | LPI2C_MSR_ALF);
      return 17u;
    }
    if (sim::gNextReqSdfWithFef) {
      sim::gNextReqSdfWithFef = false;
      // Pins FEF alone: SDF=1, BBF=0, MBF=0 with ONLY FEF set!
      IMXRT_LPI2C1.hwClearMsrBits(LPI2C_MSR_BBF | LPI2C_MSR_MBF | LPI2C_MSR_PLTF | LPI2C_MSR_ALF | LPI2C_MSR_NDF);
      IMXRT_LPI2C1.hwSetMsrBits(LPI2C_MSR_SDF | LPI2C_MSR_FEF);
      return 17u;
    }
    IMXRT_LPI2C1.hwClearMsrBits(LPI2C_MSR_BBF);
    IMXRT_LPI2C1.hwSetMsrBits(LPI2C_MSR_SDF | LPI2C_MSR_MBF);
    return 17u;
  }
  // Calibration registers (1-byte reads)
  IMXRT_LPI2C1.hwClearMsrBits(LPI2C_MSR_BBF);
  IMXRT_LPI2C1.hwSetMsrBits(LPI2C_MSR_SDF | LPI2C_MSR_MBF);
  rx_buf.assign(qty, 0x05u);
  return qty;
}

#define CHECK(c, m) do { if (!(c)) { std::fprintf(stderr, "FAIL: %s (t=%u tx=%u rx=%u msr=0x%08x rst=%u)\n", m, sim::gNowMs, sim::gEndTxCalls, sim::gReqFromCalls, static_cast<uint32_t>(IMXRT_LPI2C1.MSR), IMXRT_LPI2C1.rst_pulses); return 1; } } while (0)

int main() {
  sim::setTimeMs(100u);
  // (0) begin() must reject init() when last_status != 0 or timeoutOccurred() is true, leaving poll() inactive.
  sim::gInitLastStatus = 2u;
  CHECK(!dog1::tofhw::begin(dog1::param::TOF_TIMING_BUDGET_US, dog1::param::TOF_PERIOD_MS, 8u),
        "begin must fail when last_status != 0");
  sim::gInitLastStatus = 0u;
  sim::gInitTimeout = true;
  CHECK(!dog1::tofhw::begin(dog1::param::TOF_TIMING_BUDGET_US, dog1::param::TOF_PERIOD_MS, 8u),
        "begin must fail when timeoutOccurred() is true");
  sim::gInitTimeout = false;
  CHECK(dog1::tofhw::begin(dog1::param::TOF_TIMING_BUDGET_US, dog1::param::TOF_PERIOD_MS, 8u), "begin failed");
  CHECK(dog1::tofhw::errorCount() == 0u && dog1::tofhw::busClearCount() == 0u,
        "OPUS-R8-1: healthy begin() must start with 0 tof_errors and 0 tof_bus_clears");

  // (1) LPI2C1 hardware timeout must monitor both SCL and SDA (TIMECFG) and be sub-millisecond (< 1 ms),
  // with pins muxed to LPI2C1 and 400 kHz bus clock configured.
  auto checkLpi2cConfigured = []() -> bool {
    const uint32_t pinlow = (static_cast<uint32_t>(IMXRT_LPI2C1.MCFGR3) >> 8) & 0xFFFu;
    return IMXRT_LPI2C1.pins_muxed_to_lpi2c &&
           Wire.clock_hz == 400000u &&
           (IMXRT_LPI2C1.MCFGR1 & LPI2C_MCFGR1_TIMECFG) != 0u &&
           pinlow > 0u && pinlow <= 94u &&
           (IMXRT_LPI2C1.MCR & LPI2C_MCR_MEN) != 0u &&
           (IMXRT_LPI2C1.MCR & LPI2C_MCR_RST) == 0u &&
           IMXRT_LPI2C1.MCCR0 != 0u &&
           (IMXRT_LPI2C1.MCFGR2 & 0xFFFu) > 0u;
  };
  CHECK(checkLpi2cConfigured(), "begin() must configure LPI2C1 mux, 400kHz, TIMECFG, PINLOW<=1ms, BUSIDLE, MEN");

  // (2) Healthy poll decodes 800 mm (even with brief t_BUF MBF=1 between back-to-back transfers),
  // runs DSS + interrupt clear, and rate-limits subsequent polls.
  bool valid = false;
  float range_mm = -1.0f;
  CHECK(dog1::tofhw::poll(valid, range_mm), "healthy poll returned false");
  CHECK(valid && std::fabs(range_mm - 800.0f) < 1.5f, "healthy poll range mismatch");
  CHECK(sim::gDssWrites == 1u && sim::gIntClearWrites == 1u, "DSS and interrupt clear must run on healthy read");
  CHECK(dog1::tofhw::errorCount() == 0u && dog1::tofhw::busClearCount() == 0u,
        "OPUS-R8-1: healthy poll must keep errorCount==0 and busClearCount==0");

  const uint32_t tx_after_ok = sim::gEndTxCalls;
  for (uint32_t dt = 1u; dt <= 30u; ++dt) {
    sim::setTimeMs(100u + dt);
    CHECK(!dog1::tofhw::poll(valid, range_mm), "poll should rate-limit inside sensor period");
  }
  CHECK(sim::gEndTxCalls == tx_after_ok, "rate-limited poll must perform 0 I2C transactions");

  // (3) Truncated 17-byte read (3 bytes: [9, 0, 1]) MUST fail closed (never fabricate 64351 mm RangeValid)!
  sim::setTimeMs(145u);
  sim::gNextReqTruncated = true;
  const uint32_t dss_before = sim::gDssWrites;
  const uint32_t clr_before = sim::gIntClearWrites;
  valid = true;
  range_mm = 999.0f;
  CHECK(!dog1::tofhw::poll(valid, range_mm), "truncated 17-byte read must return false");
  CHECK(!valid && range_mm == 0.0f, "truncated read must fail closed with valid=false, range=0");
  CHECK(sim::gDssWrites == dss_before && sim::gIntClearWrites == clr_before,
        "truncated read must abort before DSS / interrupt clear");
  CHECK(checkLpi2cConfigured(), "LPI2C1 config must stay valid after truncated-read recovery");
  CHECK(dog1::tofhw::errorCount() == 1u && dog1::tofhw::busClearCount() == 0u,
        "OPUS-R8-1: truncated read must increment tof_errors to 1 without incrementing tof_bus_clears");
  sim::gNextReqTruncated = false;

  // Error backoff: polling during the 50 ms backoff must do 0 I2C transactions!
  const uint32_t tx_after_trunc = sim::gEndTxCalls;
  for (uint32_t dt = 1u; dt <= 40u; ++dt) {
    sim::setTimeMs(145u + dt);
    CHECK(!dog1::tofhw::poll(valid, range_mm), "poll during error backoff must return false");
  }
  CHECK(sim::gEndTxCalls == tx_after_trunc, "poll during error backoff must perform 0 I2C calls");

  // (4) NEON-R6-1 & CARBON-R6-1: Single AND repeated transient I2C NACKs!
  // WireIMXRT sets MBF=1, BBF=1, NDF=1, pushes MTDR=CMD_STOP, and returns 2.
  // Old recoverLpi2cNonBlocking() pulsed MCR|=RTF|RRF without MCR_RST, flushing CMD_STOP while
  // MBF=1 & AUTOSTOP=0 -> master held SCL low -> self-tripped PLTF -> permanent MSR=0x03002000 deadlock!
  sim::setTimeMs(200u);
  const uint32_t rst_before_nack = IMXRT_LPI2C1.rst_pulses;
  const uint32_t scl_edges_before_nack = IMXRT_LPI2C1.gpio_scl_falling_edges;
  sim::gNextTxStatus = 2u;  // NACK
  const uint32_t rx_before_nack = sim::gReqFromCalls;
  CHECK(!dog1::tofhw::poll(valid, range_mm), "NACK poll must return false");
  CHECK(!valid, "NACK must leave valid=false");
  CHECK(sim::gReqFromCalls == rx_before_nack, "NACK on endTransmission must NOT call requestFrom()");
  CHECK(IMXRT_LPI2C1.rst_pulses > rst_before_nack, "NEON-R6-1/CARBON-R6-1: recovery must pulse LPI2C_MCR_RST");
  CHECK(IMXRT_LPI2C1.gpio_scl_falling_edges == scl_edges_before_nack,
        "NACK recovery with SDA high must NOT unnecessarily bit-bang SCL");
  CHECK(checkLpi2cConfigured(), "NEON-R6-1/CARBON-R6-1: recovery must restore 400 kHz + TIMECFG + PINLOW");
  CHECK(IMXRT_LPI2C1.stop_flushed_while_busy == 0u,
        "NEON-R6-1/CARBON-R6-1: must NOT flush CMD_STOP via RTF while MBF=1 without MCR_RST");
  CHECK(dog1::tofhw::errorCount() == 2u && dog1::tofhw::busClearCount() == 0u,
        "OPUS-R8-1: NACK with SDA high must increment tof_errors and keep tof_bus_clears==0");
  sim::gNextTxStatus = 0u;
  const uint32_t tx_after_nack = sim::gEndTxCalls;
  for (uint32_t dt = 1u; dt <= 90u; ++dt) {
    sim::setTimeMs(200u + dt);
    CHECK(!dog1::tofhw::poll(valid, range_mm), "2nd consecutive error must back off for 100 ms");
  }
  CHECK(sim::gEndTxCalls == tx_after_nack, "consecutive error backoff must perform 0 I2C calls for 100 ms");

  // CRITICAL: Without manually clearing MSR, the very next healthy poll MUST recover immediately!
  sim::setTimeMs(305u);
  CHECK((IMXRT_LPI2C1.MSR & (LPI2C_MSR_MBF | LPI2C_MSR_BBF | LPI2C_MSR_PLTF)) == 0u,
        "NEON-R6-1/CARBON-R6-1: LPI2C1 self-deadlocked (MBF/BBF/PLTF stuck) after NACK!");
  CHECK(dog1::tofhw::poll(valid, range_mm), "NEON-R6-1/CARBON-R6-1: ToF failed to recover after single NACK!");
  CHECK(valid && std::fabs(range_mm - 800.0f) < 1.5f, "post-NACK recovery range mismatch");

  // Repeated back-to-back NACKs (3 in a row) must ALSO recover cleanly on the next healthy poll!
  for (int n = 0; n < 3; ++n) {
    sim::advanceMs(110u);
    sim::gNextTxStatus = 2u;
    CHECK(!dog1::tofhw::poll(valid, range_mm), "repeated NACK poll must return false");
    sim::gNextTxStatus = 0u;
    CHECK(checkLpi2cConfigured(), "LPI2C1 config lost after repeated NACK");
  }
  sim::advanceMs(110u);
  CHECK(dog1::tofhw::poll(valid, range_mm), "NEON-R6-1/CARBON-R6-1: ToF deadlocked after repeated NACKs!");
  CHECK(valid && std::fabs(range_mm - 800.0f) < 1.5f, "post-repeated-NACK range mismatch");

  // (5) Stuck external bus (BBF set without MBF) or stuck master (MBF|BBF|PLTF):
  // MUST make 0 Wire calls and reset LPI2C1 cleanly via MCR_RST!
  sim::advanceMs(50u);
  IMXRT_LPI2C1.ext_sda_low = true;
  IMXRT_LPI2C1.hwSetMsrBits(LPI2C_MSR_BBF);
  const uint32_t tx_before_stuck = sim::gEndTxCalls;
  const uint32_t rx_before_stuck = sim::gReqFromCalls;
  CHECK(!dog1::tofhw::poll(valid, range_mm), "stuck BBF must return false");
  CHECK(sim::gEndTxCalls == tx_before_stuck && sim::gReqFromCalls == rx_before_stuck,
        "stuck SDA/SCL (BBF) must NOT call Wire at all");
  CHECK(checkLpi2cConfigured(), "stuck bus recovery must leave TIMECFG + PINLOW armed");

  // Release external SDA short; next backoff tick clears any PLTF set while SDA was low, then recovers!
  sim::advanceMs(1u);
  IMXRT_LPI2C1.ext_sda_low = false;
  sim::advanceMs(60u);
  CHECK(dog1::tofhw::poll(valid, range_mm) == false || valid, "clean transition after short cleared");
  if (!valid) {
    sim::advanceMs(110u);
    CHECK(dog1::tofhw::poll(valid, range_mm) && valid, "must recover automatically once external short clears");
  }

  // (6) Teensyduino WireIMXRT::requestFrom() buggy return 4 with empty rxBuffer must fail closed!
  sim::advanceMs(50u);
  sim::gNextReqBuggyFour = true;
  CHECK(!dog1::tofhw::poll(valid, range_mm), "buggy requestFrom()==4 with available()==0 must return false");
  CHECK(!valid, "buggy requestFrom()==4 must leave valid=false");
  sim::gNextReqBuggyFour = false;

  // (7) Range > TOF_RANGE_MAX_MM (e.g. 0xFFFF -> 64351 mm) even with RangeValid status must fail closed!
  sim::advanceMs(60u);
  sim::gRawRange = 0xFFFFu;
  CHECK(dog1::tofhw::poll(valid, range_mm), "complete sensor cycle with out-of-range reading returns true");
  CHECK(!valid && range_mm == 0.0f, "range > TOF_RANGE_MAX_MM must set valid=false and range_mm=0");

  // (8) Bus recovers cleanly when healthy readings return.
  sim::advanceMs(45u);
  sim::gRawRange = 611u;  // ~600 mm
  CHECK(dog1::tofhw::poll(valid, range_mm), "recovery poll should succeed");
  CHECK(valid && range_mm > 595.0f && range_mm < 605.0f, "recovery range mismatch");

  // (9) OPUS-R5-2 & NEON-R6-1/CARBON-R6-1: mid-transfer short + persistently stuck I2C bus,
  // followed by short removal and automatic recovery!
  dog1::ObstacleStop obs{};
  obs.onReading(sim::gNowMs, true, 800.0f, 0.0f);
  CHECK(!obs.blocked(sim::gNowMs), "healthy 800 mm floor return must clear ObstacleStop");
  const uint32_t lastGoodMs = sim::gNowMs;

  // Mid-transfer short: LPI2C1 PINLOW (~501 us <= 1 ms) sets PLTF|BBF|MBF, Wire returns 4.
  sim::advanceMs(45u);
  IMXRT_LPI2C1.ext_sda_low = true;
  sim::gNextTxCostMs = 1u;
  sim::gNextTxSetsPltf = true;
  sim::gStuckWirePenaltyMs = 16u;
  const uint32_t t0Fault = sim::gNowMs;
  CHECK(!dog1::tofhw::poll(valid, range_mm), "mid-transfer short must return false");
  CHECK((sim::gNowMs - t0Fault) <= 1u, "OPUS-R5-2: mid-transfer short must abort within <= 1 ms (PINLOW)");

  // Bus remains physically held low (SDA shorted to GND) across 125 loop() passes (250 ms at 2 ms cadence).
  // Even though MCR_RST clears BBF/MBF, PINLOW+TIMECFG re-asserts PLTF within 501 us so 0 Wire calls occur,
  // and each bounded open-drain recovery pass stays <= 100 us at most once per 50/100 ms backoff!
  const uint32_t errBeforeShort = dog1::tofhw::errorCount();
  const uint32_t clrBeforeShort = dog1::tofhw::busClearCount();
  const uint32_t txAfterShort = sim::gEndTxCalls;
  const uint32_t rxAfterShort = sim::gReqFromCalls;
  const uint32_t delayUsBeforeShortLoop = sim::gDelayUsTotal;
  for (uint32_t pass = 0u; pass < 125u; ++pass) {
    sim::advanceMs(2u);
    const uint32_t beforeMs = sim::gNowMs;
    sim::gDelayUsPass = 0u;
    if (dog1::tofhw::poll(valid, range_mm)) {
      obs.onReading(sim::gNowMs, valid, range_mm, 0.0f);
    }
    CHECK((sim::gNowMs - beforeMs) == 0u,
          "OPUS-R5-2: stuck-bus poll pass added blocking Wire time (must be 0 ms, never 16-33 ms)");
    CHECK(sim::gDelayUsPass <= 100u,
          "OPUS-R7-1: per-pass GPIO bus-clear delay must stay <= 100 us while SDA is shorted");
  }
  CHECK((sim::gDelayUsTotal - delayUsBeforeShortLoop) <= 300u,
        "OPUS-R7-1: bus clear must execute at most once per 50/100 ms backoff period");
  CHECK(sim::gEndTxCalls == txAfterShort && sim::gReqFromCalls == rxAfterShort,
        "OPUS-R5-2: persistent SDA short must issue 0 Wire calls across 250 ms of 2 ms loop() passes");
  CHECK((sim::gNowMs - lastGoodMs) >= dog1::param::TOF_STALE_MS && obs.blocked(sim::gNowMs),
        "OPUS-R5-2: ObstacleStop must fail closed after TOF_STALE_MS on a stuck I2C bus");

  // Short clears: ToF MUST automatically recover without manual MSR writes or reboot!
  IMXRT_LPI2C1.ext_sda_low = false;
  bool recovered = false;
  for (uint32_t pass = 0u; pass < 150u && !recovered; ++pass) {
    sim::advanceMs(2u);
    if (dog1::tofhw::poll(valid, range_mm) && valid) {
      recovered = true;
    }
  }
  CHECK(recovered && range_mm > 595.0f && range_mm < 605.0f,
        "NEON-R6-1/CARBON-R6-1: ToF failed to recover automatically after persistent SDA short cleared");
  CHECK(dog1::tofhw::errorCount() > errBeforeShort && dog1::tofhw::busClearCount() == clrBeforeShort,
        "OPUS-R8-1: external SDA-to-GND short must increment tof_errors while keeping tof_bus_clears unchanged");

  // (10) NEON-R6-1 secondary gap: static external SCL-only short on an IDLE bus (BBF=0, MBF=0)!
  // PINLOW sets PLTF=1 with BBF=0; busIdleForPoll() must NOT clear PLTF and fall into a 501 us Wire stall.
  IMXRT_LPI2C1.ext_scl_low = true;
  sim::advanceMs(50u);  // PINLOW trips PLTF=1 while BBF=0, MBF=0
  CHECK((IMXRT_LPI2C1.MSR & LPI2C_MSR_PLTF) != 0u && (IMXRT_LPI2C1.MSR & LPI2C_MSR_BBF) == 0u,
        "idle-bus static SCL short should assert PLTF with BBF=0");
  const uint32_t txBeforeSclShort = sim::gEndTxCalls;
  const uint32_t rxBeforeSclShort = sim::gReqFromCalls;
  const uint32_t sclEdgesBeforeSclShort = IMXRT_LPI2C1.gpio_scl_falling_edges;
  for (uint32_t pass = 0u; pass < 125u; ++pass) {
    sim::advanceMs(2u);
    const uint32_t beforeMs = sim::gNowMs;
    sim::gDelayUsPass = 0u;
    CHECK(!dog1::tofhw::poll(valid, range_mm), "poll must return false during static SCL short");
    CHECK((sim::gNowMs - beforeMs) == 0u, "static SCL short must add 0 ms blocking time");
    CHECK(sim::gDelayUsPass <= 10u, "static SCL short must NOT run 9-pulse loop when SCL is low");
  }
  CHECK(sim::gEndTxCalls == txBeforeSclShort && sim::gReqFromCalls == rxBeforeSclShort,
        "NEON-R6-1: static idle-bus SCL short must perform 0 Wire calls (not clear PLTF and stall 501 us)");
  CHECK(IMXRT_LPI2C1.gpio_scl_falling_edges == sclEdgesBeforeSclShort,
        "OPUS-R7-1: must NOT clock SCL when SCL reads LOW");

  // Release static SCL short: must recover cleanly!
  IMXRT_LPI2C1.ext_scl_low = false;
  bool sclRecovered = false;
  for (uint32_t pass = 0u; pass < 150u && !sclRecovered; ++pass) {
    sim::advanceMs(2u);
    if (dog1::tofhw::poll(valid, range_mm) && valid) {
      sclRecovered = true;
    }
  }
  CHECK(sclRecovered && range_mm > 595.0f && range_mm < 605.0f,
        "ToF failed to recover after static SCL short cleared");

  // (11) OPUS-R7-1: Desynced VL53L1X slave holding SDA low until it counts >= 9 SCL falling edges!
  // Old recoverLpi2cNonBlocking() only pulsed MCR_RST without clocking SCL, so PLTF re-asserted
  // every ~501 us and ToF stayed dead forever until reboot.
  IMXRT_LPI2C1.slave_holding_sda = true;
  IMXRT_LPI2C1.slave_release_edges = 9u;
  IMXRT_LPI2C1.slave_scl_falling_edges = 0u;
  IMXRT_LPI2C1.bus_clear_stop_seen = false;
  sim::advanceMs(50u);  // PINLOW + TIMECFG sets PLTF=1 while slave holds SDA low
  CHECK((IMXRT_LPI2C1.MSR & LPI2C_MSR_PLTF) != 0u, "desynced slave holding SDA low must assert PLTF");
  const uint32_t beginBeforeClear = Wire.begin_calls;
  const uint32_t errBeforeSlaveClear = dog1::tofhw::errorCount();
  const uint32_t clrBeforeSlaveClear = dog1::tofhw::busClearCount();
  const uint32_t t0SlaveStuck = sim::gNowMs;
  uint32_t maxSlaveClearPassUs = 0u;
  bool slaveRecovered = false;
  // Must recover within <= 2 backoff periods (<= 160 ms, first backoff 50 ms + second 100 ms + margin).
  for (uint32_t pass = 0u; pass < 80u && !slaveRecovered; ++pass) {
    sim::advanceMs(2u);
    sim::gDelayUsPass = 0u;
    if (dog1::tofhw::poll(valid, range_mm) && valid) {
      slaveRecovered = true;
    }
    if (sim::gDelayUsPass > maxSlaveClearPassUs) maxSlaveClearPassUs = sim::gDelayUsPass;
  }
  CHECK(slaveRecovered && range_mm > 595.0f && range_mm < 605.0f,
        "OPUS-R7-1: ToF failed to recover from desynced slave holding SDA low (needs 9-clock bus clear)");
  CHECK((sim::gNowMs - t0SlaveStuck) <= 60u && Wire.begin_calls == beginBeforeClear + 1u,
        "OPUS-R7-1: 9-clock stuck-slave bus clear must release in 1 pass and recover within 1 backoff period (<= 2)");
  CHECK(!IMXRT_LPI2C1.slave_holding_sda && IMXRT_LPI2C1.slave_scl_falling_edges == 9u,
        "OPUS-R7-1: bus clear must clock 9 open-drain SCL falling edges to release stuck slave");
  CHECK(IMXRT_LPI2C1.bus_clear_stop_seen,
        "OPUS-R7-1: bus clear must generate a clean STOP (SDA low -> SCL high -> SDA high) after release");
  CHECK(maxSlaveClearPassUs <= 100u,
        "OPUS-R7-1: bounded bus clear must block <= 100 us per pass");
  CHECK(Wire.begin_calls > beginBeforeClear && checkLpi2cConfigured(),
        "OPUS-R7-1: bus clear must restore LPI2C1 pin mux via Wire.begin() + setClock(400000) + timeout");
  CHECK(!IMXRT_LPI2C1.push_pull_violation,
        "OPUS-R7-1: bus clear must NEVER configure SDA/SCL as push-pull OUTPUT");
  CHECK(dog1::tofhw::errorCount() == errBeforeSlaveClear + 1u &&
            dog1::tofhw::busClearCount() == clrBeforeSlaveClear + 1u,
        "OPUS-R8-1: desynced-slave 9-clock recovery must increment both tof_errors and tof_bus_clears by 1");

  // (11b) Second stuck-slave recovery with early release (3 SCL falling edges, mid-transfer fault):
  // Proves early exit as soon as SDA reads HIGH and verifies subsequent recovery when GPIO DR=1.
  sim::advanceMs(45u);
  const uint32_t errBeforeEarlyClear = dog1::tofhw::errorCount();
  const uint32_t clrBeforeEarlyClear = dog1::tofhw::busClearCount();
  IMXRT_LPI2C1.slave_holding_sda = true;
  IMXRT_LPI2C1.slave_release_edges = 3u;
  IMXRT_LPI2C1.slave_scl_falling_edges = 0u;
  IMXRT_LPI2C1.bus_clear_stop_seen = false;
  sim::gDelayUsPass = 0u;
  CHECK(!dog1::tofhw::poll(valid, range_mm), "mid-transfer slave SDA hold must fail current poll");
  CHECK(!IMXRT_LPI2C1.slave_holding_sda && IMXRT_LPI2C1.slave_scl_falling_edges == 3u,
        "OPUS-R7-1: bus clear must stop immediately after SDA reads HIGH (3 edges, not 9)");
  CHECK(IMXRT_LPI2C1.bus_clear_stop_seen,
        "OPUS-R7-1: early-exit bus clear must still generate a clean STOP");
  CHECK(sim::gDelayUsPass <= 50u,
        "OPUS-R7-1: 3-pulse early-exit bus clear must stay <= 50 us");
  CHECK(checkLpi2cConfigured(),
        "OPUS-R7-1: LPI2C1 mux/clock/timeout must be restored after early-exit bus clear");
  CHECK(dog1::tofhw::errorCount() == errBeforeEarlyClear + 1u &&
            dog1::tofhw::busClearCount() == clrBeforeEarlyClear + 1u,
        "OPUS-R8-1: early-exit 3-pulse bus clear must increment both tof_errors and tof_bus_clears by 1");
  sim::advanceMs(55u);  // 1 backoff period (50 ms)
  CHECK(dog1::tofhw::poll(valid, range_mm) && valid && range_mm > 595.0f && range_mm < 605.0f,
        "OPUS-R7-1: ToF must recover cleanly on the next poll after 1 backoff period");

  // (12) OPUS-R8-1 (kills bus-clear mutant M5: dropping digitalRead(SCL)==HIGH from guard):
  // Simultaneous SDA + SCL external short (both lines LOW) must NOT enter the 9-pulse loop
  // (0 GPIO SCL drive-low attempts, <= 10 us pass delay), must increment tof_errors while keeping
  // tof_bus_clears unchanged, and must recover cleanly once both lines release.
  IMXRT_LPI2C1.ext_sda_low = true;
  IMXRT_LPI2C1.ext_scl_low = true;
  sim::advanceMs(50u);  // PINLOW trips PLTF=1
  const uint32_t txBeforeBothShort = sim::gEndTxCalls;
  const uint32_t rxBeforeBothShort = sim::gReqFromCalls;
  const uint32_t sclDriveBeforeBothShort = IMXRT_LPI2C1.gpio_scl_drive_low_attempts;
  const uint32_t errBeforeBothShort = dog1::tofhw::errorCount();
  const uint32_t clrBeforeBothShort = dog1::tofhw::busClearCount();
  for (uint32_t pass = 0u; pass < 60u; ++pass) {
    sim::advanceMs(2u);
    const uint32_t beforeMs = sim::gNowMs;
    sim::gDelayUsPass = 0u;
    CHECK(!dog1::tofhw::poll(valid, range_mm), "poll must return false during simultaneous SDA+SCL short");
    CHECK((sim::gNowMs - beforeMs) == 0u, "simultaneous SDA+SCL short must add 0 ms blocking time");
    CHECK(sim::gDelayUsPass <= 10u,
          "OPUS-R8-1 (M5): simultaneous SDA+SCL low must NOT run 9-pulse loop when SCL is LOW");
  }
  CHECK(sim::gEndTxCalls == txBeforeBothShort && sim::gReqFromCalls == rxBeforeBothShort,
        "simultaneous SDA+SCL short must perform 0 Wire calls");
  CHECK(IMXRT_LPI2C1.gpio_scl_drive_low_attempts == sclDriveBeforeBothShort,
        "OPUS-R8-1 (M5): must NEVER drive SCL low when SCL already reads LOW (even with SDA LOW)");
  CHECK(dog1::tofhw::errorCount() > errBeforeBothShort && dog1::tofhw::busClearCount() == clrBeforeBothShort,
        "OPUS-R8-1: simultaneous SDA+SCL short must increment tof_errors without incrementing tof_bus_clears");
  IMXRT_LPI2C1.ext_sda_low = false;
  IMXRT_LPI2C1.ext_scl_low = false;
  bool bothRecovered = false;
  for (uint32_t pass = 0u; pass < 150u && !bothRecovered; ++pass) {
    sim::advanceMs(2u);
    if (dog1::tofhw::poll(valid, range_mm) && valid) {
      bothRecovered = true;
    }
  }
  CHECK(bothRecovered && range_mm > 595.0f && range_mm < 605.0f,
        "ToF failed to recover after simultaneous SDA+SCL short cleared");

  // (13) OPUS-R8-1: Warm-reset stuck-slave recovery in begin() resets errorCount to 0 and counts
  // the boot-time bus clear in busClearCount().
  IMXRT_LPI2C1.slave_holding_sda = true;
  IMXRT_LPI2C1.slave_release_edges = 5u;
  IMXRT_LPI2C1.slave_scl_falling_edges = 0u;
  IMXRT_LPI2C1.bus_clear_stop_seen = false;
  CHECK(dog1::tofhw::begin(dog1::param::TOF_TIMING_BUDGET_US, dog1::param::TOF_PERIOD_MS, 8u),
        "begin() must recover a slave left holding SDA low across warm reset");
  CHECK(!IMXRT_LPI2C1.slave_holding_sda && IMXRT_LPI2C1.slave_scl_falling_edges == 5u &&
            IMXRT_LPI2C1.bus_clear_stop_seen,
        "begin() must run bounded bus clear + STOP for warm-reset stuck slave");
  CHECK(dog1::tofhw::errorCount() == 0u && dog1::tofhw::busClearCount() == 1u,
        "OPUS-R8-1: warm-reset bus clear during begin() must report errorCount==0, busClearCount==1");

  // (14) CARBON-R9-1 subcase A: PLTF on GPIO__TIO_HV_STATUS requestFrom STOP (after MRDR filled 1 byte)
  // must fail i2cReadBytes(), immediately increment errorCount, run recoverLpi2cNonBlocking(), and
  // preserve the 100 ms 2nd consecutive error backoff (never resetting gConsecErrors to 0).
  sim::gNextTxStatus = 2u;  // 1st consecutive error -> 50 ms backoff
  CHECK(!dog1::tofhw::poll(valid, range_mm), "1st error (NACK) must return false");
  sim::gNextTxStatus = 0u;
  CHECK(dog1::tofhw::errorCount() == 1u, "expected errorCount==1 after first NACK");
  const uint32_t rstAfterFirst = IMXRT_LPI2C1.rst_pulses;
  sim::advanceMs(50u);
  sim::gDataReady = false;
  sim::gNextReqPostFillPltf = true;  // 2nd consecutive error via post-fill PLTF on STOP
  CHECK(!dog1::tofhw::poll(valid, range_mm), "CARBON-R9-1: post-fill PLTF on HV_STATUS must return false");
  CHECK(dog1::tofhw::errorCount() == 2u, "CARBON-R9-1: post-fill PLTF must immediately increment errorCount");
  CHECK(IMXRT_LPI2C1.rst_pulses > rstAfterFirst, "CARBON-R9-1: post-fill PLTF must trigger recoverLpi2cNonBlocking");
  sim::gDataReady = true;
  sim::advanceMs(55u);  // Still inside 100 ms 2nd-error backoff!
  const uint32_t txMidBackoff = sim::gEndTxCalls;
  CHECK(!dog1::tofhw::poll(valid, range_mm) && sim::gEndTxCalls == txMidBackoff,
        "CARBON-R9-1: 2nd-error 100 ms backoff must not be wiped by post-fill PLTF on HV_STATUS");
  sim::advanceMs(50u);  // Past 100 ms backoff -> recovers cleanly
  CHECK(dog1::tofhw::poll(valid, range_mm) && valid, "ToF should recover after 100 ms backoff");

  // (15) CARBON-R9-1 subcase B: ALF (SDF=0, BBF=0) on 17-byte RESULT__RANGE_STATUS requestFrom
  // (after all 17 bytes shifted into MRDR) must fail closed (valid==false) and increment errorCount.
  sim::advanceMs(100u);
  const uint32_t errBeforeAlf = dog1::tofhw::errorCount();
  const uint32_t rstBeforeAlf = IMXRT_LPI2C1.rst_pulses;
  sim::gNextReqPostFillAlf = true;
  CHECK(!dog1::tofhw::poll(valid, range_mm) && !valid,
        "CARBON-R9-1: post-fill ALF on 17B RESULT__RANGE_STATUS must fail closed");
  CHECK(dog1::tofhw::errorCount() == errBeforeAlf + 1u && IMXRT_LPI2C1.rst_pulses > rstBeforeAlf,
        "CARBON-R9-1: post-fill ALF must increment errorCount and recover LPI2C1");
  sim::advanceMs(55u);
  CHECK(dog1::tofhw::poll(valid, range_mm) && valid, "ToF should recover after ALF backoff");

  // (16) OPUS-R10-3 (pins SDF=1 alone; kills M2): 17-byte requestFrom returns 17 with SDF=0,
  // BBF=0, MBF=0, and NO error flags (WireIMXRT timeout without STOP). Must reject, increment
  // errorCount, pulse recovery, preserve 50 ms backoff, and recover afterwards.
  sim::advanceMs(100u);
  const uint32_t errBeforeNoSdf = dog1::tofhw::errorCount();
  const uint32_t rstBeforeNoSdf = IMXRT_LPI2C1.rst_pulses;
  sim::gNextReqNoSdfCleanMsr = true;
  CHECK(!dog1::tofhw::poll(valid, range_mm) && !valid,
        "OPUS-R10-3: SDF=0 with clean MSR on 17B RESULT__RANGE_STATUS must fail closed");
  CHECK(dog1::tofhw::errorCount() == errBeforeNoSdf + 1u && IMXRT_LPI2C1.rst_pulses > rstBeforeNoSdf,
        "OPUS-R10-3: SDF=0 clean MSR must increment errorCount and recover LPI2C1");
  sim::advanceMs(25u);  // Still inside 50 ms backoff
  const uint32_t txMidNoSdfBackoff = sim::gEndTxCalls;
  CHECK(!dog1::tofhw::poll(valid, range_mm) && sim::gEndTxCalls == txMidNoSdfBackoff,
        "OPUS-R10-3: SDF=0 must keep 50 ms backoff");
  sim::advanceMs(30u);
  CHECK(dog1::tofhw::poll(valid, range_mm) && valid, "ToF should recover after SDF=0 backoff");

  // (17) OPUS-R10-3 (pins ALF alone; kills M3): 17-byte requestFrom returns 17 with SDF=1,
  // BBF=0, MBF=0, and ONLY ALF set. Must fail closed, increment errorCount, recover, and backoff.
  sim::advanceMs(100u);
  const uint32_t errBeforeAlfOnly = dog1::tofhw::errorCount();
  const uint32_t rstBeforeAlfOnly = IMXRT_LPI2C1.rst_pulses;
  sim::gNextReqSdfWithAlf = true;
  CHECK(!dog1::tofhw::poll(valid, range_mm) && !valid,
        "OPUS-R10-3: SDF=1 with ALF-only on 17B RESULT__RANGE_STATUS must fail closed");
  CHECK(dog1::tofhw::errorCount() == errBeforeAlfOnly + 1u && IMXRT_LPI2C1.rst_pulses > rstBeforeAlfOnly,
        "OPUS-R10-3: ALF-only must increment errorCount and recover LPI2C1");
  sim::advanceMs(55u);
  CHECK(dog1::tofhw::poll(valid, range_mm) && valid, "ToF should recover after ALF-only backoff");

  // (18) Pins FEF alone: SDF=1, BBF=0, MBF=0, ONLY FEF set.
  sim::advanceMs(100u);
  const uint32_t errBeforeFefOnly = dog1::tofhw::errorCount();
  const uint32_t rstBeforeFefOnly = IMXRT_LPI2C1.rst_pulses;
  sim::gNextReqSdfWithFef = true;
  CHECK(!dog1::tofhw::poll(valid, range_mm) && !valid,
        "SDF=1 with FEF-only on 17B RESULT__RANGE_STATUS must fail closed");
  CHECK(dog1::tofhw::errorCount() == errBeforeFefOnly + 1u && IMXRT_LPI2C1.rst_pulses > rstBeforeFefOnly,
        "FEF-only must increment errorCount and recover LPI2C1");
  sim::advanceMs(55u);
  CHECK(dog1::tofhw::poll(valid, range_mm) && valid, "ToF should recover after FEF-only backoff");

  // (19) OPUS-R15-7: raw_status == 9 with stream_count == 0 (RangeValidNoWrapCheckFail) must fail closed
  // (valid == false, range_mm == 0); stream_count == 1 accepts 800 mm. Kills mutant dropping stream_count != 0.
  sim::advanceMs(100u);
  sim::gRangeStatus = 9u;
  sim::gStreamCount = 0u;
  sim::gRawRange = 815u;  // ~800 mm
  valid = true;
  range_mm = 999.0f;
  CHECK(dog1::tofhw::poll(valid, range_mm), "stream_count==0 complete I2C read should return true");
  CHECK(!valid && range_mm == 0.0f, "OPUS-R15-7: status==9 with stream_count==0 must fail closed with valid=false, range=0");
  sim::advanceMs(45u);
  sim::gStreamCount = 1u;
  CHECK(dog1::tofhw::poll(valid, range_mm), "stream_count==1 poll should succeed");
  CHECK(valid && std::fabs(range_mm - 800.0f) < 1.5f, "OPUS-R15-7: status==9 with stream_count==1 must accept 800 mm");

#if defined(TEENSYDUINO)
  CHECK(sim::gOpenDrainHighEntryGlitches == 0u,
        "NEON-R12-1 / CARBON-R11-1: digitalWriteFast(LOW) must pre-clear GPIO_DR before OUTPUT_OPENDRAIN on SCL & SDA");
#endif

  std::printf("OK\n");
  return 0;
}
"""
    )
    cxx = os.environ.get("CXX", "c++")
    for label, extra_flags in (("generic", []), ("teensy", ["-DTEENSYDUINO"])):
        exe_i = tmp_path / f"tof_r5_test_{label}"
        subprocess.run(
            [
                cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Wdouble-promotion", "-Werror",
                "-DDOG1_TOF_HOST_LPI2C_MOCK",
                *extra_flags,
                f"-I{inc}",
                f"-I{ROOT / 'firmware' / 'include'}",
                f"-I{ROOT / 'firmware' / 'lib' / 'sensors_hw' / 'src'}",
                str(ROOT / "firmware" / "lib" / "sensors_hw" / "src" / "tof_hw.cpp"),
                str(ROOT / "firmware" / "src" / "sensing.cpp"),
                str(harness),
                "-o", str(exe_i),
            ],
            check=True,
        )
        res = subprocess.run([str(exe_i)], capture_output=True, text=True, timeout=5)
        assert res.returncode == 0 and res.stdout.strip() == "OK", (label, res.stdout, res.stderr)


# ---------------------------------------------------------------------------
# Council R5 doc-sync & commissioning parity contracts
# (NEON-R5-2, CARBON-R5-2, NEON-R5-3, NEON-R5-4, CARBON-R5-5)
# ---------------------------------------------------------------------------

def test_docs_calibration_joint_zeros_match_app_degrees_and_driver_joint():
    """NEON-R5-2 & CARBON-R5-2: app/src/main.js renders the Joints table in degrees, so
    docs/calibration.md section 3 and docs/decisions.md D48 must state degrees and
    motor turns = value_deg * 9.6 / 360 (avoiding the 57.3x radians formula error)."""
    import math

    from cad import parameters as P
    from sim import firmware_lib as fw

    main_js = (ROOT / "app" / "src" / "main.js").read_text()
    assert '"Joints (deg: ab/ad, A, B)"' in main_js
    assert "(v * DEG_PER_RAD).toFixed(1)" in main_js

    cal = (ROOT / "docs" / "calibration.md").read_text()
    sec3 = cal.split("## 3. Joint zeros", 1)[1].split("## 4.", 1)[0]
    assert "ab/ad, A, B in radians" not in sec3, "calibration.md sec 3 still claims UI table is in radians!"
    assert "Joints (deg: ab/ad, A, B)" in sec3 and "degrees" in sec3.lower(), sec3
    assert "9.6 / 360" in sec3, f"calibration.md sec 3 missing degree-to-turns formula 9.6 / 360:\n{sec3}"

    decisions = (ROOT / "docs" / "decisions.md").read_text()
    d48 = decisions.split("## D48.", 1)[1].split("## D49.", 1)[0]
    assert "shows the 12 joint values in radians" not in d48, "D48 still claims UI table is in radians!"
    assert "degrees" in d48.lower() and "9.6 / 360" in d48, d48

    # Numerical DriverJoint proof: a +12.5 deg power-up offset calibrated via deg * 9.6 / 360
    # zeroes accurately to 0.00 deg, while deg * 9.6 / (2*pi) produces a multi-degree error.
    offset_deg = 12.5
    motor_turns = offset_deg * P.CAPSTAN_RATIO / 360.0
    dj_good = fw.DriverJoint(zero_turns=offset_deg * P.CAPSTAN_RATIO / 360.0, direction=1.0)
    assert dj_good.reading(motor_turns, 0)
    assert abs(dj_good.joint()) < 1e-4

    dj_bad = fw.DriverJoint(zero_turns=offset_deg * P.CAPSTAN_RATIO / (2.0 * math.pi), direction=1.0)
    assert dj_bad.reading(motor_turns, 0)
    assert abs(math.degrees(dj_bad.joint())) > 5.0


def test_docs_r5_sync_imu_rst_token_viewer_flexcan_and_usb_report():
    """NEON-R5-3, NEON-R5-4, CARBON-R5-5 & NEON-R5-1 doc parity:
    (1) docs/calibration.md section 4 includes the mid-run BNO086 RST bench check cited by imu_hw.cpp.
    (2) README.md and docs/decisions.md D41 state setup_pi.sh stores /opt/dog1/token (mode 600)
        without printing it to stdout.
    (3) docs/decisions.md D25 reflects no passive viewer auto-promotion and binary frame rejection.
    (4) docs/decisions.md D48 reflects that FlexCAN3 RX FIFO + ISR ring is implemented in can_hw.cpp
        without FlexCAN_T4::events().
    (5) docs/calibration.md sections 2, 5, and 8 match firmware/src/usb_report.cpp's 1 Hz USB serial line.
    (6) docs/decisions.md D22/D23/D32 and docs/safety.md reflect direct Holding -> Active via resume."""
    cal = (ROOT / "docs" / "calibration.md").read_text()
    decisions = (ROOT / "docs" / "decisions.md").read_text()
    readme = (ROOT / "README.md").read_text()
    safety = (ROOT / "docs" / "safety.md").read_text()

    # (1) NEON-R5-3: mid-run BNO086 RST bench check in docs/calibration.md section 4
    sec4 = cal.split("## 4. IMU axis signs", 1)[1].split("## 5.", 1)[0]
    assert "mid-run" in sec4.lower() and "RST" in sec4 and "pin 8" in sec4.lower(), sec4

    # (2) NEON-R5-4 (1) & CARBON-R5-5: setup_pi.sh never prints raw token
    assert "prints the token" not in readme.lower(), "README.md still says setup_pi.sh prints the token"
    assert "/opt/dog1/token" in readme
    d41 = decisions.split("## D41.", 1)[1].split("## D42.", 1)[0]
    assert "once and prints it" not in d41.lower(), "D41 still says setup_pi.sh prints the token"
    assert "without printing" in d41.lower() and "/opt/dog1/token" in d41

    # (3) NEON-R5-4 (2): D25 no passive viewer auto-promotion + binary frame rejection
    d25 = decisions.split("## D25.", 1)[1].split("## D26.", 1)[0]
    assert "only receive\ntelemetry until it disconnects" not in d25
    assert "only receive telemetry until it disconnects" not in d25
    assert "auto-promoted" in d25.lower() and "holding" in d25.lower()
    assert "binary" in d25.lower()

    # (4) NEON-R5-4 (3): D48 FlexCAN RX FIFO implemented without events()
    d48 = decisions.split("## D48.", 1)[1].split("## D49.", 1)[0]
    assert "Left for the bench: D1E-16" not in d48
    assert "without calling `events()`" in d48 or "without `events()`" in d48, d48
    assert "can_hw.cpp" in d48

    # (5) NEON-R5-4 (4) / OPUS-R8-1: calibration.md matches usb_report.cpp 1 Hz USB serial line & FSR readout
    sec2 = cal.split("## 2. First power on the stand", 1)[1].split("## 3.", 1)[0]
    for field in ("CAN rx dropped", "tof errors", "tof bus clears", "follow peak", "fsr", "usb dropped"):
        assert field in sec2, f"calibration.md sec 2 missing {field!r} from 1 Hz USB serial line"
    sec5 = cal.split("## 5. Foot contact sensors", 1)[1].split("## 6.", 1)[0]
    assert "fsr <FL> <FR> <BL> <BR>" in sec5, "calibration.md sec 5 must point to USB serial fsr readout"
    sec8 = cal.split("## 8. First steps on the floor", 1)[1]
    assert "ends with `follow peak" not in sec8, "calibration.md sec 8 falsely claims USB line ends with follow peak"
    assert "usb dropped" in sec8 and "fsr" in sec8

    # (6) NEON-R5-1 doc parity in D22, D23, D32, safety.md
    d22 = decisions.split("## D22.", 1)[1].split("## D23.", 1)[0]
    d23 = decisions.split("## D23.", 1)[1].split("## D24.", 1)[0]
    d32 = decisions.split("## D32.", 1)[1].split("## D33.", 1)[0]
    assert "resume" in d22.lower() and "kFlagResume" in d22
    assert "resume" in d23.lower()
    assert "resume" in d32.lower() and "holding" in d32.lower()
    assert "resume" in safety.lower() and "must disarm and arm again" not in safety.lower()


def test_docs_and_code_qualify_tof_short_mode_range_and_bench_check():
    """OPUS-R5-3: Short-mode 1.35/1.36 m figures are ST DS12385 Table 4 datasheet numbers at
    100 ms budget, full 16x16 ROI, and 88% white target — NOT guaranteed for dog1's 33 ms /
    8x8 ROI aimed at a dark floor 0.73-0.97 m away. Pin honest qualification across code and
    docs plus the bright-ambient / dark-floor bench check in docs/calibration.md section 6."""
    import math

    from cad import parameters as P

    # Verify floor slant geometry matches the ~0.73-0.97 m range documented across docs/code.
    h_mm = P.STANDING_HEIGHT_NOM + P.TOF_MOUNT_Z
    pitch_down_deg = -P.TOF_PITCH_DEG
    axis_slant_mm = h_mm / math.sin(math.radians(pitch_down_deg))
    lower_slant_mm = h_mm / math.sin(math.radians(pitch_down_deg + P.TOF_ROI_HALF_FOV_DEG))
    assert 720.0 < lower_slant_mm < 750.0, lower_slant_mm
    assert 950.0 < axis_slant_mm < 980.0, axis_slant_mm

    # 1. docs/perception.md Settings bullet & simulator table
    perception = (ROOT / "docs" / "perception.md").read_text()
    settings_block = re.search(r"- \*\*Settings\.\*\*(.*?)(?=\n- \*\*|\n---)", perception, re.S).group(1)
    assert "(1.35 m max in bright ambient;" not in settings_block, "unqualified 1.35 m claim in perception.md"
    for token in ("100 ms", "16 x 16", "88%", "unmeasured", "calibration.md"):
        assert token in settings_block, f"perception.md Settings missing {token!r}:\n{settings_block}"

    sim_row = next(line for line in perception.splitlines() if line.startswith("| VL53L1X |"))
    for token in ("100 ms", "88%", "calibration.md"):
        assert token in sim_row, f"perception.md sim row missing {token!r}:\n{sim_row}"

    # 2. docs/decisions.md D24 Range bullet
    decisions = (ROOT / "docs" / "decisions.md").read_text()
    d24 = decisions.split("## D24.", 1)[1].split("## D25.", 1)[0]
    range_block = re.search(r"- \*\*Range\.\*\*(.*?)(?=\n\n|\n\*\*)", d24, re.S).group(1)
    for token in ("100 ms", "16 x 16", "88%", "unmeasured", "calibration.md"):
        assert token in range_block, f"D24 Range bullet missing {token!r}:\n{range_block}"

    # 3. docs/calibration.md section 6 bright-ambient / dark-floor & mid-run SDA bus-clear bench checks
    cal = (ROOT / "docs" / "calibration.md").read_text()
    sec6 = cal.split("## 6. Range sensor", 1)[1].split("## 7.", 1)[0]
    for token in ("100 ms", "88%", "dark", "sunlight", "10 s", "RangeValid", "obstacle stop: no", "TOF_RANGE_MAX_MM"):
        assert token in sec6, f"calibration.md section 6 missing {token!r}:\n{sec6}"
    # OPUS-R8-1: section 6 step 5 must honestly separate the momentary SDA external-short check
    # (PINLOW/PLTF reset + backoff, tof errors climbs) from real-silicon desynced-slave 9-clock
    # bus-clear verification (tof bus clears increments + logic-analyzer/oscilloscope capture).
    assert "within ~0.3 s via the firmware's non-blocking LPI2C1 reset + bounded" not in sec6, (
        "OPUS-R8-1: calibration.md sec 6 still falsely claims a momentary SDA short validates the 9-clock bus clear"
    )
    for token in (
        "SDA", "pin 18", "pin 19", "10 ms", "0.3 s", "CAN watchdog",
        "PINLOW", "PLTF", "tof errors", "tof bus clears", "desync", "START", "STOP",
    ):
        assert token.lower() in sec6.lower(), f"calibration.md section 6 missing OPUS-R8-1 bench check token {token!r}:\n{sec6}"
    assert "logic analyzer" in sec6.lower() or "oscilloscope" in sec6.lower(), (
        f"OPUS-R8-1: calibration.md section 6 must require logic-analyzer/oscilloscope verification:\n{sec6}"
    )

    # 4. Code comments in cad/parameters.py, tof_hw.cpp, and sim/dog1_sim.py
    params_src = (ROOT / "cad" / "parameters.py").read_text()
    tof_params_block = params_src.split("TOF_PERIOD_MS", 1)[1].split("TOF_STALE_MS", 1)[0]
    for token in ("100 ms", "16x16", "88%", "unmeasured", "calibration.md"):
        assert token in tof_params_block, f"cad/parameters.py ToF block missing {token!r}:\n{tof_params_block}"

    tof_cpp = (ROOT / "firmware" / "lib" / "sensors_hw" / "src" / "tof_hw.cpp").read_text()
    tof_hdr_comment = tof_cpp.split("constexpr VL53L1X::DistanceMode", 1)[0]
    assert "covering OBSTACLE_RANGE_MAX = 1.0 m outdoors" not in tof_hdr_comment
    for token in ("100 ms", "16x16", "88%", "unmeasured", "calibration.md"):
        assert token in tof_hdr_comment, f"tof_hw.cpp header comment missing {token!r}:\n{tof_hdr_comment}"

    sim_src = (ROOT / "sim" / "dog1_sim.py").read_text()
    sense_block = sim_src.split("def sense(self)", 1)[1].split("def obstacle_blocked", 1)[0]
    for token in ("100 ms", "16x16", "88%", "dark", "calibration.md"):
        assert token in sense_block, f"sim/dog1_sim.py sense() missing {token!r}:\n{sense_block}"


def test_tof_and_imu_stale_telemetry_do_not_freeze_readings(tmp_path):
    """NEON-R9-1: ObstacleStop::fresh() transitions false -> true -> false at TOF_STALE_MS
    (including uint32 wraparound), telemetryRangeMm() drops to 0 when stale/unseen/non-finite
    so an unplugged or faulted VL53L1X never freezes the last pre-fault range beside Obstacle stop,
    toMradIfFresh() emits kNoReadingMrad (-32768 -> JSON null) when IMU is stale, and
    main.cpp::sendTelemetry() wires both helpers directly."""
    import os
    import subprocess
    from firmware.pi.dog1_pi.link import SlipDecoder, Telemetry

    harness = tmp_path / "r9_sensor_fresh.cpp"
    harness.write_text(
        r"""
#include <cmath>
#include <cstdint>
#include <cstdio>
#include "dog1_params.h"
#include "link.h"
#include "safety.h"
#include "sensing.h"

#define CHECK(cond, msg) do { if (!(cond)) { std::fprintf(stderr, "FAIL: %s\n", msg); return 1; } } while (0)

int main() {
  using namespace dog1;
  using namespace dog1::link;

  ObstacleStop obs;
  CHECK(!obs.fresh(100u), "unseen ToF must not be fresh");
  CHECK(telemetryRangeMm(obs, 965.0f, 100u) == 0u, "unseen ToF must report 0 mm");

  obs.onReading(100u, true, 965.0f, 0.0f);
  CHECK(obs.fresh(100u), "ToF must be fresh at reading time");
  CHECK(obs.fresh(100u + param::TOF_STALE_MS - 1u), "ToF must stay fresh before TOF_STALE_MS");
  CHECK(telemetryRangeMm(obs, 965.0f, 100u + param::TOF_STALE_MS - 1u) == 965u, "fresh ToF must report 965 mm");
  CHECK(!obs.fresh(100u + param::TOF_STALE_MS), "ToF must be stale at TOF_STALE_MS");
  CHECK(telemetryRangeMm(obs, 965.0f, 100u + param::TOF_STALE_MS) == 0u, "stale ToF must drop to 0 mm");
  CHECK(telemetryRangeMm(obs, NAN, 100u) == 0u && telemetryRangeMm(obs, -5.0f, 100u) == 0u, "invalid range -> 0");

  // OPUS-R12-2: Compile-time-verified uint32 wraparound straddle for ObstacleStop::fresh (kills F6).
  constexpr uint32_t kTofS = param::TOF_STALE_MS;
  constexpr uint32_t t0 = 0xFFFFFFFFu - kTofS / 2u;  // t0 + kTofS wraps; t0 does not
  static_assert(static_cast<uint32_t>(t0 + kTofS) < t0, "ToF wrap probe must straddle 2^32");
  obs.onReading(t0, true, 820.0f, 0.0f);
  CHECK(obs.fresh(t0), "ToF age 0 before wrap must be fresh");
  CHECK(obs.fresh(t0 + 1u), "ToF age 1 before wrap must be fresh");
  CHECK(obs.fresh(t0 + kTofS - 1u), "ToF wraparound fresh check failed");
  CHECK(telemetryRangeMm(obs, 820.0f, t0 + kTofS - 1u) == 820u, "wraparound fresh range failed");
  CHECK(!obs.fresh(t0 + kTofS), "ToF wraparound stale check failed");
  CHECK(telemetryRangeMm(obs, 820.0f, t0 + kTofS) == 0u, "wraparound stale range must drop to 0");
  constexpr uint32_t tb_tof = 0xFFFFFFFFu - kTofS - 10u;  // tb_tof + kTofS does not wrap; now does
  ObstacleStop obs_hung;
  obs_hung.onReading(tb_tof, true, 820.0f, 0.0f);
  CHECK(!obs_hung.fresh(tb_tof + 2u * kTofS), "hung ToF must stay stale across 2^32 wrap");

  // OPUS-R11-1 & OPUS-R12-2: Host-test imuSampleFresh() boundaries + straddling uint32 wrap (kills F5).
  CHECK(!imuSampleFresh(false, true, 100u, 100u), "unready IMU must not be fresh");
  CHECK(!imuSampleFresh(true, false, 100u, 100u), "unseen IMU must not be fresh");
  CHECK(imuSampleFresh(true, true, 100u, 100u + param::IMU_STALE_MS - 1u), "IMU fresh before IMU_STALE_MS");
  CHECK(!imuSampleFresh(true, true, 100u, 100u + param::IMU_STALE_MS), "IMU stale at IMU_STALE_MS");
  constexpr uint32_t kImuS = param::IMU_STALE_MS;
  constexpr uint32_t ti = 0xFFFFFFFFu - kImuS / 2u;  // ti + kImuS wraps; ti does not
  static_assert(static_cast<uint32_t>(ti + kImuS) < ti, "IMU wrap probe must straddle 2^32");
  CHECK(imuSampleFresh(true, true, ti, ti), "IMU age 0 before wrap must be fresh");
  CHECK(imuSampleFresh(true, true, ti, ti + 1u), "IMU age 1 before wrap must be fresh");
  CHECK(imuSampleFresh(true, true, ti, ti + kImuS - 1u), "IMU wraparound fresh check failed");
  CHECK(!imuSampleFresh(true, true, ti, ti + kImuS), "IMU wraparound stale check failed");
  constexpr uint32_t tb_imu = 0xFFFFFFFFu - kImuS - 10u;
  CHECK(!imuSampleFresh(true, true, tb_imu, tb_imu + 2u * kImuS), "hung IMU must stay stale across 2^32 wrap");

  // OPUS-R12-3 & OPUS-R13-1: Host-test ImuFreshness tracker (failed polls must NEVER mark seen,
  // refresh timestamp, or overwrite latched roll/pitch; kills mutants R1, R2, R3, C8).
  ImuFreshness track;
  float latched_roll = NAN;
  float latched_pitch = NAN;
  CHECK(!track.fresh(true, 10u), "unseen ImuFreshness must not be fresh");
  track.onPoll(false, 10u, 0.5f, -0.4f, 1.0f, -1.0f, latched_roll, latched_pitch);
  CHECK(!track.fresh(true, 10u) && !(latched_roll == latched_roll) && !(latched_pitch == latched_pitch),
        "OPUS-R13-1: failed poll at t<IMU_STALE_MS must not mark IMU seen or overwrite attitude");
  track.onPoll(true, 500u, 0.3f, -0.2f, 1.0f, -1.0f, latched_roll, latched_pitch);
  CHECK(latched_roll == 0.3f && latched_pitch == 0.2f,
        "OPUS-R13-1: successful poll must latch signed roll and pitch");
  for (uint32_t k = 1u; k < kImuS; ++k) {
    track.onPoll(false, 500u + k, 0.0f, 0.0f, 1.0f, -1.0f, latched_roll, latched_pitch);
    CHECK(track.fresh(true, 500u + k), "ImuFreshness should remain fresh before IMU_STALE_MS");
    CHECK(latched_roll == 0.3f && latched_pitch == 0.2f,
          "OPUS-R13-1: failed polls must never overwrite latched attitude with 0");
  }
  track.onPoll(false, 500u + kImuS, 0.0f, 0.0f, 1.0f, -1.0f, latched_roll, latched_pitch);
  CHECK(!track.fresh(true, 500u + kImuS), "OPUS-R12-3: failed polls must never refresh ImuFreshness past IMU_STALE_MS");
  CHECK(!track.fresh(false, 500u), "ImuFreshness must be false when !ready");

  // OPUS-R13-1: End-to-end 1 kHz alternating ok/failed-poll tilt fault proof (BNO086 400 Hz on 1 kHz loop).
  ImuFreshness tilt_track;
  float tilt_roll = NAN;
  float tilt_pitch = NAN;
  Supervisor sup_tilt(param::COMMAND_TIMEOUT_MS, param::DRIVER_FEEDBACK_TIMEOUT_MS);
  sup_tilt.setMotionLimits(param::TILT_FAULT_DEG * 0.017453292519943295f, param::TILT_FAULT_MS,
                           param::FOLLOW_ERROR_MAX_RAD, param::FOLLOW_ERROR_MS, param::FOLLOW_ERROR_WINDOW_MS);
  const uint32_t t_arm = 100u;
  tilt_track.onPoll(true, t_arm, 0.0f, 0.0f, 1.0f, 1.0f, tilt_roll, tilt_pitch);
  for (uint8_t node = 1u; node <= kNodeCount; ++node) {
    sup_tilt.onHeartbeat(node, t_arm, 0u, 1u);
    sup_tilt.onEncoder(node, t_arm);
  }
  sup_tilt.onCommand(t_arm, false);
  sup_tilt.onMotion(t_arm, 0.0f, 0.0f, 0u);
  (void)sup_tilt.update(t_arm);
  sup_tilt.onCommand(t_arm, true);
  CHECK(sup_tilt.update(t_arm) == Mode::Active, "tilt test robot must arm cleanly");
  for (uint8_t node = 1u; node <= kNodeCount; ++node) sup_tilt.onHeartbeat(node, t_arm + 1u, 0u, 8u);
  bool faulted_tilt = false;
  for (uint32_t dt = 1u; dt <= param::TILT_FAULT_MS + 50u; ++dt) {
    const uint32_t now = t_arm + dt;
    const bool ok = (dt % 2u) == 1u;
    tilt_track.onPoll(ok, now, ok ? 1.0f : 0.0f, 0.0f, 1.0f, 1.0f, tilt_roll, tilt_pitch);
    const bool readable = tilt_track.fresh(true, now) && tilt_roll == tilt_roll && tilt_pitch == tilt_pitch;
    const float tilt = readable ? fmaxf(fabsf(tilt_roll), fabsf(tilt_pitch)) : NAN;
    if ((dt % 20u) == 0u) {
      for (uint8_t node = 1u; node <= kNodeCount; ++node) {
        sup_tilt.onHeartbeat(node, now, 0u, 8u);
        sup_tilt.onEncoder(node, now);
      }
      sup_tilt.onCommand(now, true);
    }
    sup_tilt.onMotion(now, tilt, 0.0f, 0u);
    if (sup_tilt.update(now) == Mode::Fault && sup_tilt.fault() == FaultCode::Tilt) {
      faulted_tilt = true;
      break;
    }
  }
  CHECK(faulted_tilt, "OPUS-R13-1: alternating 1 kHz ok/failed IMU polls at 1 rad must trigger FaultCode::Tilt");

  // Chained: sample at t_s, then stale at t_s + IMU_STALE_MS -> kStatusImuStale + null attitude + ImuStale arm refusal.
  const uint32_t t_s = 1000u;
  const uint32_t t_stale = t_s + param::IMU_STALE_MS;
  const bool chain_fresh = imuSampleFresh(true, true, t_s, t_stale);
  CHECK(!chain_fresh, "chained IMU sample must go stale at IMU_STALE_MS");
  Telemetry t_chain{};
  uint8_t st_chain = kStatusSelfTestOk;
  fillSensorTelemetry(t_chain, st_chain, chain_fresh, 0.25f, -0.15f, obs, 820.0f, t_stale);
  CHECK((t_chain.status & kStatusImuStale) != 0u && t_chain.roll_mrad == kNoReadingMrad &&
            t_chain.pitch_mrad == kNoReadingMrad,
        "chained stale IMU must set kStatusImuStale and kNoReadingMrad");
  Supervisor sup(param::COMMAND_TIMEOUT_MS, param::DRIVER_FEEDBACK_TIMEOUT_MS);
  sup.setMotionLimits(param::TILT_FAULT_DEG * 0.017453292519943295f, param::TILT_FAULT_MS,
                      param::FOLLOW_ERROR_MAX_RAD, param::FOLLOW_ERROR_MS, param::FOLLOW_ERROR_WINDOW_MS);
  for (uint8_t node = 1u; node <= kNodeCount; ++node) {
    sup.onHeartbeat(node, t_stale, 0u, 1u);
    sup.onEncoder(node, t_stale);
  }
  sup.onCommand(t_stale, false);
  sup.onMotion(t_stale, chain_fresh ? 0.0f : NAN, 0.0f, 0u);
  (void)sup.update(t_stale);
  sup.onCommand(t_stale, true);  // rising enable edge with stale IMU -> must refuse arm with ImuStale
  CHECK(sup.update(t_stale) == Mode::Fault && sup.fault() == FaultCode::ImuStale,
        "OPUS-R11-1: stale IMU from imuSampleFresh must fault ImuStale on arm");

  // IMU freshness gating via toMradIfFresh()
  CHECK(toMradIfFresh(true, 0.25f) == 250, "fresh attitude should encode");
  CHECK(toMradIfFresh(false, 0.25f) == kNoReadingMrad, "stale attitude must encode to kNoReadingMrad");

  // OPUS-R10-1: Test dog1::fillSensorTelemetry() directly with distinct roll/pitch, both fresh & stale.
  Telemetry t_fresh{};
  t_fresh.seq = 6;
  uint8_t st_fresh = kStatusSelfTestOk | kStatusImuStale;  // pre-set stale bit must be cleared when fresh
  fillSensorTelemetry(t_fresh, st_fresh, true, 0.25f, -0.15f, obs, 820.0f, t0 + param::TOF_STALE_MS - 1u);
  CHECK((t_fresh.status & kStatusImuStale) == 0u && (st_fresh & kStatusImuStale) == 0u,
        "OPUS-R10-1: fresh IMU must clear kStatusImuStale");
  CHECK((t_fresh.status & kStatusSelfTestOk) != 0u, "fillSensorTelemetry must preserve other status bits");
  CHECK(t_fresh.roll_mrad == 250 && t_fresh.pitch_mrad == -150,
        "OPUS-R10-1: fresh roll/pitch must map distinctly without swap");
  CHECK(t_fresh.range_mm == 820u, "OPUS-R10-1: fresh ToF must populate range_mm");

  Telemetry t{};
  t.seq = 7;
  uint8_t st_stale = kStatusObstacleStop;
  fillSensorTelemetry(t, st_stale, false, 0.25f, -0.15f, obs, 820.0f, t0 + param::TOF_STALE_MS);
  CHECK((t.status & kStatusImuStale) != 0u && (st_stale & kStatusImuStale) != 0u,
        "OPUS-R10-1: stale IMU must set kStatusImuStale");
  CHECK(t.roll_mrad == kNoReadingMrad && t.pitch_mrad == kNoReadingMrad && t.range_mm == 0u,
        "OPUS-R10-1: stale IMU/ToF must emit kNoReadingMrad and range_mm=0");
  uint8_t buf[128];
  const size_t n1 = encodeTelemetry(t_fresh, buf, sizeof(buf));
  CHECK(n1 > 0, "encodeTelemetry fresh failed");
  for (size_t i = 0; i < n1; ++i) std::printf("%02x", buf[i]);
  std::printf("\n");
  const size_t n = encodeTelemetry(t, buf, sizeof(buf));
  CHECK(n > 0, "encodeTelemetry stale failed");
  for (size_t i = 0; i < n; ++i) std::printf("%02x", buf[i]);
  std::printf("\n");
  return 0;
}
"""
    )
    exe = tmp_path / "r9_sensor_fresh"
    cxx = os.environ.get("CXX", "c++")
    subprocess.run(
        [
            cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Wdouble-promotion", "-Werror",
            f"-I{ROOT / 'firmware' / 'include'}",
            str(ROOT / "firmware" / "src" / "sensing.cpp"),
            str(ROOT / "firmware" / "src" / "link.cpp"),
            str(ROOT / "firmware" / "src" / "safety.cpp"),
            str(harness),
            "-o", str(exe),
        ],
        check=True,
    )
    res = subprocess.run([str(exe)], capture_output=True, text=True, timeout=5)
    assert res.returncode == 0, (res.stdout, res.stderr)
    lines = res.stdout.strip().splitlines()
    assert len(lines) == 2
    p_fresh = SlipDecoder().feed(bytes.fromhex(lines[0]))
    p_stale = SlipDecoder().feed(bytes.fromhex(lines[1]))
    assert len(p_fresh) == 1 and len(p_stale) == 1
    js_fresh = Telemetry.decode(p_fresh[0]).to_json()
    assert js_fresh["imu_ok"] is True and js_fresh["roll"] == 0.25 and js_fresh["pitch"] == -0.15 and js_fresh["range_mm"] == 820, js_fresh
    js = Telemetry.decode(p_stale[0]).to_json()
    assert js["imu_ok"] is False and js["roll"] is None and js["pitch"] is None and js["range_mm"] == 0, js

    # OPUS-R10-1, OPUS-R11-1, OPUS-R12-3, OPUS-R13-1: Pin exact single calls in main.cpp and forbid any inline bypass.
    main_src = (ROOT / "firmware" / "src" / "main.cpp").read_text()
    poll_imu = main_src.split("void pollImu", 1)[1].split("\n}\n", 1)[0]
    assert "const bool ok = gImuReady && dog1::imuhw::poll(roll, pitch);" in poll_imu, poll_imu
    assert (
        "gImuTrack.onPoll(ok, now_ms, roll, pitch, dog1::pins::kImuRollSign, dog1::pins::kImuPitchUpSign, gRoll, gPitchUp);"
        in poll_imu
    ), poll_imu
    for forbidden in ("gRoll =", "gPitchUp ="):
        assert forbidden not in poll_imu, f"OPUS-R13-1: pollImu must not bypass ImuFreshness::onPoll ({forbidden!r})"
    assert "bool imuFresh(uint32_t now_ms) { return gImuTrack.fresh(gImuReady, now_ms); }" in main_src, main_src
    sense_tick = main_src.split("void senseTick", 1)[1].split("\n}\n", 1)[0]
    assert "gBalance.update(kDt, imuFresh(now_ms), gRoll, gPitchUp);" in sense_tick, sense_tick
    send_tel = main_src.split("void sendTelemetry", 1)[1].split("\n}\n", 1)[0]
    assert "dog1::fillSensorTelemetry(t, status, imuFresh(now_ms), gRoll, gPitchUp, gObstacle, gRangeMm, now_ms);" in send_tel, send_tel
    for forbidden in ("t.status", "t.roll_mrad", "t.pitch_mrad", "t.range_mm", "kStatusImuStale"):
        assert forbidden not in send_tel, f"OPUS-R10-1: sendTelemetry must not bypass fillSensorTelemetry ({forbidden!r})"

    # OPUS-R11-3 & OPUS-R12-1: D32 documents both D44-armable projection and D44 pose-fault warnings.
    d32 = " ".join((ROOT / "docs" / "decisions.md").read_text().split("## D32.", 1)[1].split("## D33.", 1)[0].split())
    assert "projects that" in d32 and "nearest allowed pose" in d32 and "D44" in d32 and "pose" in d32, d32


def test_app_joint_quantization_and_projection_match_cpp_guard_across_slider_grid():
    """CARBON-R10-1: Every JS-allowed slider pose (including +-30.0 deg ab/ad and all coupled 0.5 deg
    (a, b) boundary poses) quantized by quantizeAllowedLegPose(), and out-of-limit D44 arming poses
    projected by clampLegPoseToAllowed(), must pass C++ firmware_lib.allowed() after Pi int16 mrad
    encoding with 0 step_targets rejections and clean gSettling exit."""
    import json
    import math
    import shutil
    import subprocess
    import numpy as np
    from firmware.pi.dog1_pi.protocol import command_from_json
    from sim import firmware_lib as fw

    node = shutil.which("node")
    assert node is not None, "node required for JS/C++ quantization parity test"
    script = (
        f"import {{ readFileSync }} from 'node:fs';"
        f"import {{ armPoseAllowed, jointPoseAllowed, quantizeAllowedLegPose, clampLegPoseToAllowed }} from '{(ROOT / 'app/src/protocol.js').as_uri()}';"
        f"const L = JSON.parse(readFileSync('{ROOT / 'app/src/limits.json'}', 'utf8'));"
        "const rad = (d) => d * Math.PI / 180;"
        "const out = { grid: [], clamped: [], armGrid: [] };"
        "for (const end of ['front', 'rear']) {"
        "  for (const ab of [-35, -33.3, -30, 0, 30, 33.3, 35]) {"
        "    for (let qa = -68; qa <= 68; qa += 8) {"
        "      for (let qb = -68; qb <= 68; qb += 8) {"
        "        const q = [rad(ab), rad(qa), rad(qb)];"
        "        out.armGrid.push([end, q, armPoseAllowed(L, end, q)]);"
        "      }"
        "    }"
        "  }"
        "  for (const ab of [-30, 0, 30]) {"
        "    for (let qa = -60; qa <= 60; qa += 0.5) {"
        "      for (let qb = -60; qb <= 60; qb += 0.5) {"
        "        const q = [rad(ab), rad(qa), rad(qb)];"
        "        if (jointPoseAllowed(L, end, q)) {"
        "          const sq = quantizeAllowedLegPose(L, end, q);"
        "          if (Math.abs(ab) === 30 || Math.abs(qa + qb) >= 39 || Math.abs(qa) === 60 || Math.abs(qb) === 60 || Math.abs(qa - qb) >= 44) {"
        "            out.grid.push([end, sq]);"
        "          }"
        "        }"
        "      }"
        "    }"
        "  }"
        "  for (const raw of [[30.4, 0, 0], [-33.0, 0, 0], [0, -21.5, -21.5], [0, 21.5, 21.5], [31, 65, -65]]) {"
        "    out.clamped.push([end, clampLegPoseToAllowed(L, end, raw.map(rad))]);"
        "  }"
        "}"
        "process.stdout.write(JSON.stringify(out));"
    )
    res = subprocess.run([node, "--input-type=module", "-e", script], capture_output=True, text=True, check=True)
    data = json.loads(res.stdout)
    assert len(data["grid"]) > 500
    assert len(data["armGrid"]) > 4000
    for end, q, js_arm_ok in data["armGrid"]:
        leg = 0 if end == "front" else 2
        assert js_arm_ok is bool(fw.arm_pose_allowed(leg, q)), (end, q, js_arm_ok)
    for end, sq in data["grid"] + data["clamped"]:
        leg = 0 if end == "front" else 2
        cmd = command_from_json({"type": "command", "gait": "joint", "joints": sq + [0.0] * 9}, seq=1)
        mrad_rad = [m * 0.001 for m in cmd.joint_mrad[:3]]
        assert fw.allowed(leg, mrad_rad), (end, sq, cmd.joint_mrad[:3])

    # End-to-end settling test: FL starts at 30.4 deg (legal under D44), JS clamps request -> 0 rejections & settles!
    q_fl_start = [math.radians(30.4), 0.0, 0.0]
    assert fw.arm_pose_allowed(0, q_fl_start) and not fw.allowed(0, q_fl_start)
    q_fl_req = data["clamped"][0][1]
    targets = np.array([q_fl_start, [0, 0, 0], [0, 0, 0], [0, 0, 0]], dtype=float)
    requests = np.array([q_fl_req, [0, 0, 0], [0, 0, 0], [0, 0, 0]], dtype=float)
    settling, total_rejected = True, 0
    for _ in range(500):
        targets, reached, rej = fw.step_targets(targets, requests, [True] * 4, 0.001, settling=settling)
        total_rejected += rej
        if reached:
            settling = False
    assert total_rejected == 0 and not settling, (total_rejected, settling)


def test_r16_docs_and_xdrive_cs_pin_contracts():
    """OPUS-R15-2, OPUS-R15-3, OPUS-R15-4, OPUS-R15-5:
    (1) docs/safety.md D45 bullet does not claim motor encoders catch a slipping joint/rope.
    (2) docs/calibration.md section 1 and firmware/xdrive_config.py document --cs-pin for non-7 boards.
    (3) docs/calibration.md section 6 step 4 aligns with real telemetry/usb_report.cpp outputs (no unprinted
        range status or signal rate).
    (4) docs/decisions.md (D25, D26, D27, D31, D38) has no contradictions with code, and README.md D-range
        matches the last ## D<n> header in docs/decisions.md."""
    safety = (ROOT / "docs" / "safety.md").read_text()
    falls_bullet = safety.split("- **Falls and jams.**", 1)[1].split("\n- **", 1)[0]
    assert "runaway or slipping joint" not in falls_bullet, falls_bullet
    assert "not a slipping" in falls_bullet.lower(), falls_bullet
    assert "roll or pitch past" not in falls_bullet.lower(), falls_bullet
    assert "arccos(cos(roll) * cos(pitch))" in falls_bullet, falls_bullet
    params_text = (ROOT / "cad" / "parameters.py").read_text()
    tilt_line = next(line for line in params_text.splitlines() if line.startswith("TILT_FAULT_DEG"))
    assert "roll or pitch" not in tilt_line.lower(), tilt_line

    # OPUS-R16-2 / NEON-R16-1 drift guard: stale pre-R16 TX queue phrases must not reappear in docs or firmware.
    stale_tx_phrases = ("8 transmit mailboxes", "32-frame queue", "40 places")
    for base in (ROOT / "docs", ROOT / "firmware" / "include", ROOT / "firmware" / "src", ROOT / "firmware" / "lib"):
        for p in sorted(base.rglob("*")):
            if p.is_file() and p.suffix in (".md", ".h", ".cpp"):
                txt = p.read_text().lower()
                for phrase in stale_tx_phrases:
                    assert phrase not in txt, f"stale pre-R16 TX phrase {phrase!r} found in {p.relative_to(ROOT)}"

    # NEON-R16-4: zero hardcoded local workstation paths across ALL tracked files (assembled dynamically
    # so this test file itself stays clean under repo-wide path-leak grep).
    leaked_re = re.compile(r"(?:/" + r"(?:Users|home)/|C:\\" + r"Users\\)")
    tracked = subprocess.run(
        ["git", "-C", str(ROOT), "ls-files", "-z"], capture_output=True, check=True,
    ).stdout.split(b"\0")
    leaks = []
    for raw_rel in tracked:
        if not raw_rel:
            continue
        p = ROOT / raw_rel.decode("utf-8", "surrogateescape")
        if not p.is_file():
            continue
        data = p.read_bytes()
        if b"\x00" in data[:8192]:
            continue  # skip binary assets
        text = data.decode("utf-8", "replace")
        if leaked_re.search(text):
            leaks.append(str(p.relative_to(ROOT)))
    assert not leaks, f"hardcoded local workstation path(s) in tracked files: {leaks}"

    cal = (ROOT / "docs" / "calibration.md").read_text()
    sec1 = cal.split("## 1. Drivers", 1)[1].split("## 2.", 1)[0]
    assert "--cs-pin" in sec1, "calibration.md section 1 must document --cs-pin for non-7 CS pin boards"
    xc_src = (ROOT / "firmware" / "xdrive_config.py").read_text()
    assert "--cs-pin" in xc_src.split("factory abs_spi_cs_gpio_pin:", 1)[1].split("lines.append(_line", 1)[0]

    sec6 = cal.split("## 6. Range sensor", 1)[1].split("## 7.", 1)[0]
    step4 = sec6.split("4. **Bright-ambient", 1)[1].split("5. **Mid-run", 1)[0]
    assert "signal rate" not in step4.lower(), f"calibration.md §6 step 4 still asks for unprinted signal rate:\n{step4}"
    assert "log vl53l1x range status" not in step4.lower(), step4
    usb_fmt = (ROOT / "firmware" / "src" / "usb_report.cpp").read_text()
    for field in ("tof errors", "tof bus clears"):
        assert field in step4 and field in usb_fmt, (field, step4)
    assert "range_mm" in step4 and "obstacle stop: no" in step4

    decisions = (ROOT / "docs" / "decisions.md").read_text()
    d25 = decisions.split("## D25.", 1)[1].split("## D26.", 1)[0]
    assert "clear_fault" in d25, d25
    assert "16 kB" in d25 and "256 kB" not in d25 and "12 s" in d25, d25
    d26 = decisions.split("## D26.", 1)[1].split("## D27.", 1)[0]
    assert "12 Nm limit" not in d26 and "JOINT_TORQUE_MAX" in d26 and "9.4 Nm" in d26, d26
    d27 = decisions.split("## D27.", 1)[1].split("## D28.", 1)[0]
    assert "force limited to the spec's 12 Nm peak" not in d27 and "JOINT_TORQUE_MAX" in d27 and "9.4 Nm" in d27, d27
    d31 = decisions.split("## D31.", 1)[1].split("## D32.", 1)[0]
    assert "sim never faults" not in d31.lower(), d31
    d38 = decisions.split("## D38.", 1)[1].split("## D39.", 1)[0]
    assert "sends Clear_Errors and Set_Axis_State(IDLE) to every node at boot" not in d38, d38
    assert "shows its last trusted reading until its heartbeat judges it" not in d38, d38
    d48 = decisions.split("## D48.", 1)[1].split("## D49.", 1)[0]
    assert "sets `MCR[AEN]`" not in d48 and "ERR009527" in d48 and "ERR005829" in d48, d48

    d_nums = [int(m) for m in re.findall(r"^## D(\d+)\.", decisions, re.M)]
    assert d_nums, "no D headers found in docs/decisions.md"
    readme = (ROOT / "README.md").read_text()
    assert f"docs/decisions.md` (D1-D{max(d_nums)})" in readme, (max(d_nums), readme.splitlines()[:20])


def test_r25_bridge_uart_reopen_with_supervisor_cannot_spontaneously_arm():
    """NEON-R24-2 / CARBON-R23-1 end-to-end defense-in-depth proof:
    Drive a real dog1_pi.server.Bridge over a pty feeding a real host-compiled C++ dog1::Supervisor.
    After seeing enable=False in Idle, drop the serial pty (Bridge._lost), advance past
    COMMAND_TIMEOUT_MS while a client keeps streaming enable=True, then reopen the pty via
    Bridge._try_reopen(). The Supervisor MUST stay Idle on the returning enable=True stream until
    a fresh enable=False -> enable=True edge arrives."""
    import asyncio
    import json
    import time
    import tty

    from websockets.asyncio.client import connect

    from cad import parameters as P
    from dog1_pi.camera import LatestFrame
    from dog1_pi.link import Command, FLAG_ENABLE, SlipDecoder
    from dog1_pi.serial_port import open_serial
    from dog1_pi.server import Bridge, start_server
    from sim import firmware_lib as fw

    timeout = int(P.COMMAND_TIMEOUT_MS)
    feedback = int(P.DRIVER_FEEDBACK_TIMEOUT_MS)

    def make_pty():
        m, s = os.openpty()
        tty.setraw(s)
        os.set_blocking(m, False)
        return m, s, open_serial(os.ttyname(s), P.LINK_BAUD)

    def read_cmds(master_fd, dec):
        out = []
        while True:
            try:
                chunk = os.read(master_fd, 4096)
            except OSError:
                break
            if not chunk:
                break
            for pkt in dec.feed(chunk):
                c = Command.decode(pkt)
                if c is not None:
                    out.append(c)
        return out

    async def body():
        loop = asyncio.get_running_loop()
        m1, s1, fd1 = make_pty()
        reopened = []
        dec = SlipDecoder()
        sup = fw.Supervisor(timeout, feedback)

        def healthy(t):
            for n in range(1, 13):
                sup.heartbeat(n, t, 0, fw.AXIS_IDLE)
                sup.encoder(n, t)
            sup.motion(t, 0.0, 0.0, 0)

        def reopen():
            p = make_pty()
            reopened.append(p)
            return p[2]

        bridge = Bridge(LatestFrame(loop), fd1, {"robot": "dog1", "source": "synthetic"}, reopen=reopen)
        bridge.reconnect_s = 0.05
        server = await start_server(bridge, "127.0.0.1", 0)
        port = server.sockets[0].getsockname()[1]
        try:
            async with connect(f"ws://127.0.0.1:{port}/control") as ws:
                hello = json.loads(await asyncio.wait_for(ws.recv(), 2.0))
                assert hello["driver"] is True

                # 1. Establish Idle with enable=False over UART.
                await ws.send(json.dumps({"type": "command", "enable": False, "gait": "stand"}))
                await asyncio.sleep(0.05)
                cmds = read_cmds(m1, dec)
                assert len(cmds) == 1 and (cmds[0].flags & FLAG_ENABLE) == 0
                healthy(0)
                sup.command(0, False, False)
                assert sup.update(0) == 0

                # 2. Simulate UART drop (eof -> Bridge._lost while /control WS stays open).
                os.close(m1)
                os.close(s1)
                m1 = s1 = -1
                deadline = time.monotonic() + 2.0
                while not reopened and time.monotonic() < deadline:
                    await asyncio.sleep(0.02)
                assert reopened and bridge.fd == reopened[0][2], "Bridge failed to reopen serial link"
                dec2 = SlipDecoder()

                # 3. Advance Teensy clock past COMMAND_TIMEOUT_MS during the outage, then deliver
                # returning enable=True frames after UART reopen: Supervisor MUST remain Idle!
                t = 0
                for _ in range(timeout // 10 + 10):
                    t += 10
                    healthy(t)
                    assert sup.update(t) == 0

                for _ in range(3):
                    await ws.send(json.dumps({"type": "command", "enable": True, "gait": "stand"}))
                    await asyncio.sleep(0.03)
                got_after = read_cmds(reopened[0][0], dec2)
                assert got_after and all(c.flags & FLAG_ENABLE for c in got_after), got_after
                for c in got_after:
                    t += 50
                    healthy(t)
                    sup.command(t, bool(c.flags & FLAG_ENABLE), False)
                    assert sup.update(t) == 0, "NEON-R24-2: returning enable=True after UART reopen spontaneously armed!"

                # 4. A fresh explicit false -> true edge after reopen cleanly arms Idle -> Active.
                await ws.send(json.dumps({"type": "command", "enable": False, "gait": "stand"}))
                await asyncio.sleep(0.03)
                await ws.send(json.dumps({"type": "command", "enable": True, "gait": "stand"}))
                await asyncio.sleep(0.05)
                fresh_cmds = read_cmds(reopened[0][0], dec2)
                assert len(fresh_cmds) >= 2
                for c in fresh_cmds:
                    t += 20
                    healthy(t)
                    sup.command(t, bool(c.flags & FLAG_ENABLE), False)
                    mode = sup.update(t)
                assert mode == 1, f"expected fresh false->true after reopen to arm, got mode={mode}"
        finally:
            server.close()
            await asyncio.wait_for(server.wait_closed(), 2.0)
            bridge.detach(loop)
            for f in (m1, s1):
                if f >= 0:
                    os.close(f)
            for p in reopened:
                for f in p[:2]:
                    os.close(f)

    asyncio.run(body())











