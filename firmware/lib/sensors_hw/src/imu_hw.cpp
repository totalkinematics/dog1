#include <Arduino.h>
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-copy"
#include <SPI.h>
#pragma GCC diagnostic pop
#include <cmath>
#include <math.h>
#include <sh2.h>
#include <sh2_SensorValue.h>
#include <sh2_err.h>
#include <string.h>

#include "board_pins.h"
#include "sensors_hw.h"

namespace dog1 {
namespace imuhw {
namespace {

// Direct CEVA SH-2 SPI HAL over SPI0 at 3 MHz (board_pins.h, D24).
// Avoids SparkFun_BNO08x's hal_wait_for_int() (which blocks 500 ms + 30 ms hardware reset
// inside poll()) and its spihal_write() returning 0 on timeout (which deadlocks shtp.c:310-314).
constexpr uint32_t kImuSpiHz = 3000000u;
constexpr uint32_t kBeginOpenTimeoutUs = 200000u;
constexpr uint32_t kBeginWriteTimeoutUs = 50000u;
constexpr uint32_t kBeginConfigTimeoutUs = 100000u;
constexpr uint8_t kBeginMaxAttempts = 2u;
constexpr uint8_t kMaxPacketsPerPoll = 4u;
// Non-blocking mid-run reset recovery timings (zero delay() calls inside poll()).
// Inter-packet boot spacing is not specified in the BNO086 datasheet and has not been
// measured on physical hardware yet (validated by the mid-run RST bench check in docs/calibration.md);
// match kBeginConfigTimeoutUs (100 ms) so slow ResetComplete -> UnsolicitedInit gaps recover in 1 pulse.
constexpr uint32_t kReenableGraceUs = 100000u;   // wait for trailing boot packet before pulsing RST
constexpr uint32_t kConfirmTimeoutUs = 50000u;   // wait for GetFeatureResp / GRV after SetFeature
constexpr uint32_t kRstPulseUs = 10000u;         // BNO086 hardware RST low hold time
constexpr uint32_t kRstBootTimeoutUs = 250000u;  // max wait for BNO086 INT LOW after RST release
// Post-confirmation silent-hang watchdog (OPUS-R18-3): well above IMU_STALE_MS (50 ms) and the
// 200 ms confirmed-idle window. If a confirmed stream stops delivering valid GRV packets (INT stuck
// HIGH, INT wedged LOW with invalid/non-GRV frames, or zero-norm packets), pulse RST and re-enable
// GRV without blocking while poll() stays false (stale/faulted) until valid GRV packets resume.
// Consecutive unrecovered RST pulses back off to kSlowRetryTimeoutUs after kMaxFastResetAttempts
// to bound RST/bus traffic (NEON-R19-1).
constexpr uint32_t kHangTimeoutUs = 500000u;
constexpr uint8_t kMaxFastResetAttempts = 3u;
constexpr uint32_t kSlowRetryTimeoutUs = 2000000u;

enum class ResetState : uint8_t { Idle, PulseLow, WaitBoot };

sh2_Hal_t gHal = {};
uint32_t gIntervalUs = 10000u;
bool gSh2Open = false;
bool gInBegin = false;
bool gResetSeen = false;
bool gNeedReenable = false;
bool gReenableSent = false;
bool gWaitFreshReset = false;
uint32_t gReenableWaitStartUs = 0;
uint32_t gLastConfirmedUs = 0;
uint8_t gRecoveryAttempts = 0;
ResetState gResetState = ResetState::Idle;
uint32_t gResetStateStartUs = 0;
bool gHaveSample = false;
uint32_t gReadCount = 0;
sh2_SensorValue_t gSample = {};

// BNO086 datasheet Figure 6-6 requires t_cssu >= 100 ns between CS falling and first SCK edge.
inline void csSetupDelay() {
#if defined(TEENSYDUINO)
  delayNanoseconds(200);
#else
  delayMicroseconds(1);
#endif
}

bool waitForIntUs(uint32_t timeout_us) {
  const uint32_t t0 = micros();
  while (digitalRead(pins::kImuInt) != LOW) {
    if ((micros() - t0) >= timeout_us) return false;
  }
  return true;
}

// Open-drain / pull-up-only BNO086 RST helpers (NEON-R10-1): never configure kImuRst as push-pull
// OUTPUT or drive it push-pull HIGH, so momentarily grounding pin 8 during bench checks draws <= 0.5 mA
// through the pull-ups instead of dead-shorting the i.MX RT1062 DSE(7) pMOS output driver.
inline void releaseRst() { pinMode(pins::kImuRst, INPUT_PULLUP); }

inline void assertRstLow() {
#if defined(TEENSYDUINO)
  // Clear GPIO_DR unconditionally before pinMode() enables output mode (cores/teensy4/digital.c:
  // 122-139 ignores digitalWrite() in input mode, and :169 sets GDIR before ODE=1; NEON-R11-1).
  digitalWriteFast(pins::kImuRst, LOW);
#endif
  pinMode(pins::kImuRst, OUTPUT_OPENDRAIN);
  digitalWrite(pins::kImuRst, LOW);
}

int spihalOpen(sh2_Hal_t*) {
  releaseRst();
  delay(10);
  assertRstLow();
  delay(10);
  releaseRst();
  delay(10);
  (void)waitForIntUs(kBeginOpenTimeoutUs);
  return 0;
}

void spihalClose(sh2_Hal_t*) { digitalWrite(pins::kImuCs, HIGH); }

uint32_t spihalGetTimeUs(sh2_Hal_t*) { return micros(); }

// Strictly non-blocking single-transaction SHTP SPI read (BNO086 datasheet §6.5.2.2).
int spihalRead(sh2_Hal_t*, uint8_t* pBuffer, unsigned len, uint32_t* t_us) {
  if (digitalRead(pins::kImuInt) != LOW || len < 4u) return 0;
  if (t_us) *t_us = micros();

  SPI.beginTransaction(SPISettings(kImuSpiHz, MSBFIRST, SPI_MODE3));
  digitalWrite(pins::kImuCs, LOW);
  csSetupDelay();

  for (uint8_t i = 0; i < 4u; ++i) pBuffer[i] = SPI.transfer(0x00u);
  const uint16_t pkt =
      static_cast<uint16_t>(pBuffer[0] | (static_cast<uint16_t>(pBuffer[1]) << 8)) & 0x7FFFu;
  if (pkt < 4u || pkt == 0x7FFFu || pkt > len) {
    digitalWrite(pins::kImuCs, HIGH);
    SPI.endTransaction();
    return 0;
  }
  for (uint16_t i = 4u; i < pkt; ++i) pBuffer[i] = SPI.transfer(0x00u);

  digitalWrite(pins::kImuCs, HIGH);
  SPI.endTransaction();
  ++gReadCount;
  return static_cast<int>(pkt);
}

// Never returns 0: shtp.c:310-314 spins forever while write() returns 0, whereas any negative
// SH2_ERR_* aborts the transfer cleanly so poll() never deadlocks on a disconnected IMU.
int spihalWrite(sh2_Hal_t*, uint8_t* pBuffer, unsigned len) {
  if (digitalRead(pins::kImuInt) != LOW) {
    if (!gInBegin) return SH2_ERR_IO;
    if (!waitForIntUs(kBeginWriteTimeoutUs)) return SH2_ERR_TIMEOUT;
  }

  SPI.beginTransaction(SPISettings(kImuSpiHz, MSBFIRST, SPI_MODE3));
  digitalWrite(pins::kImuCs, LOW);
  csSetupDelay();
  for (unsigned i = 0; i < len; ++i) SPI.transfer(pBuffer[i]);
  digitalWrite(pins::kImuCs, HIGH);
  SPI.endTransaction();
  return static_cast<int>(len);
}

void onEvent(void*, sh2_AsyncEvent_t* pEvent) {
  if (!pEvent) return;
  if (pEvent->eventId == SH2_RESET) {
    gResetSeen = true;
    gWaitFreshReset = false;
    gNeedReenable = true;
    gReenableSent = false;
    gReenableWaitStartUs = micros();
  } else if (pEvent->eventId == SH2_GET_FEATURE_RESP &&
             pEvent->sh2SensorConfigResp.sensorId == SH2_GAME_ROTATION_VECTOR &&
             pEvent->sh2SensorConfigResp.sensorConfig.reportInterval_us > 0u) {
    if (gNeedReenable) {
      gLastConfirmedUs = micros();
    }
    gNeedReenable = false;
    gReenableSent = false;
    gWaitFreshReset = false;
    // Keep gRecoveryAttempts until a valid GRV sample actually decodes in onSensor() (NEON-R19-1).
    gResetState = ResetState::Idle;
  }
}

void onSensor(void*, sh2_SensorEvent_t* pEvent) {
  if (!pEvent) return;
  sh2_SensorValue_t val{};
  if (sh2_decodeSensorEvent(&val, pEvent) == SH2_OK && val.sensorId == SH2_GAME_ROTATION_VECTOR) {
    const float qw = val.un.gameRotationVector.real;
    const float qx = val.un.gameRotationVector.i;
    const float qy = val.un.gameRotationVector.j;
    const float qz = val.un.gameRotationVector.k;
    const float norm2 = qw * qw + qx * qx + qy * qy + qz * qz;
    if (!(norm2 > 1e-12f) || !std::isfinite(norm2)) return;
    gSample = val;
    gHaveSample = true;
    gNeedReenable = false;
    gReenableSent = false;
    gWaitFreshReset = false;
    gRecoveryAttempts = 0;
    gResetState = ResetState::Idle;
  }
}

int enableGameRotation() {
  sh2_SensorConfig_t cfg{};
  cfg.reportInterval_us = gIntervalUs;
  return sh2_setSensorConfig(SH2_GAME_ROTATION_VECTOR, &cfg);
}

void closeIfOpen() {
  if (gSh2Open) {
    sh2_close();
    gSh2Open = false;
  }
}

uint32_t reenableTimeoutUs() {
  if (gRecoveryAttempts >= kMaxFastResetAttempts) return kSlowRetryTimeoutUs;
  // After an async hardware RST pulse, allow up to kRstBootTimeoutUs (250 ms, covering
  // CEVA sh2.c ADVERT_TIMEOUT_US = 200 ms) for Advert -> ResetComplete spacing (NEON-R2-1).
  if (gWaitFreshReset) return kRstBootTimeoutUs;
  return gReenableSent ? kConfirmTimeoutUs : kReenableGraceUs;
}

uint32_t hangTimeoutUs() {
  return gRecoveryAttempts >= kMaxFastResetAttempts ? kSlowRetryTimeoutUs : kHangTimeoutUs;
}

void startRstPulse(uint32_t now_us) {
  assertRstLow();
  gResetState = ResetState::PulseLow;
  gResetStateStartUs = now_us;
  gReenableWaitStartUs = now_us;
  gReenableSent = false;
  gWaitFreshReset = true;
  if (gRecoveryAttempts < 255u) ++gRecoveryAttempts;
}

void startHangRecovery(uint32_t now_us) {
  gNeedReenable = true;
  startRstPulse(now_us);
}

}  // namespace

bool begin(uint16_t interval_ms) {
  gIntervalUs = interval_ms > 0u ? static_cast<uint32_t>(interval_ms) * 1000u : 1000u;

  pinMode(pins::kImuCs, OUTPUT);
  digitalWrite(pins::kImuCs, HIGH);
  pinMode(pins::kImuInt, INPUT_PULLUP);
  releaseRst();
  SPI.begin();

  gHal.open = spihalOpen;
  gHal.close = spihalClose;
  gHal.read = spihalRead;
  gHal.write = spihalWrite;
  gHal.getTimeUs = spihalGetTimeUs;

  closeIfOpen();

  for (uint8_t attempt = 0; attempt < kBeginMaxAttempts; ++attempt) {
    gInBegin = true;
    gResetSeen = false;
    gNeedReenable = false;
    gReenableSent = false;
    gWaitFreshReset = false;
    gLastConfirmedUs = 0;
    gRecoveryAttempts = 0;
    gResetState = ResetState::Idle;
    gHaveSample = false;
    gReadCount = 0;

    const int open_rc = sh2_open(&gHal, onEvent, nullptr);
    if (open_rc != SH2_OK) {
      // Never call sh2_close() when sh2_open() failed: _sh2.pShtp may be NULL (sh2.c:1724-1726, NEON-2).
      gInBegin = false;
      return false;
    }
    gSh2Open = true;
    if (!gResetSeen) {
      closeIfOpen();
      gInBegin = false;
      return false;
    }

    sh2_setSensorCallback(onSensor, nullptr);
    const uint32_t t0 = micros();
    int rc = enableGameRotation();
    while (rc != SH2_OK && (micros() - t0) < kBeginConfigTimeoutUs) {
      if (digitalRead(pins::kImuInt) == LOW) {
        sh2_service();
      }
      rc = enableGameRotation();
    }
    gInBegin = false;
    if (rc == SH2_OK) {
      // SH2_OK only proves SetFeature(0x08) bytes were clocked out over SPI, not that BNO086
      // received and enabled GRV (sh2.c:837-840, OPUS-R5-1). Arm the same non-blocking
      // confirmation window used for mid-run resets so a dropped boot write recovers via async RST.
      gNeedReenable = true;
      gReenableSent = true;
      gWaitFreshReset = false;
      gReenableWaitStartUs = micros();
      gLastConfirmedUs = gReenableWaitStartUs;
      return true;
    }
    // Boot packets drained before SetFeature succeeded (e.g. ResetComplete preceded Advert and left
    // INT HIGH): close cleanly and retry once with a fresh hardware reset inside spihalOpen().
    closeIfOpen();
  }
  return false;
}

bool poll(float& roll_rad, float& pitch_rad) {
  if (!gSh2Open) {
    return false;
  }
  const uint32_t now_us = micros();

  // Strictly non-blocking hardware RST recovery state machine (zero delay() calls):
  // if a boot or mid-run SetFeature(0x08) goes unconfirmed (or a mid-run reset drained all boot
  // packets with INT HIGH), pulse kImuRst across successive 1 kHz ticks for a fresh boot burst.
  if (gResetState == ResetState::PulseLow) {
    if ((now_us - gResetStateStartUs) >= kRstPulseUs) {
      releaseRst();
      gResetState = ResetState::WaitBoot;
      gResetStateStartUs = now_us;
    }
    return false;
  }
  if (gResetState == ResetState::WaitBoot) {
    if (digitalRead(pins::kImuInt) == LOW) {
      gResetState = ResetState::Idle;
      gReenableWaitStartUs = now_us;
    } else {
      if ((now_us - gResetStateStartUs) >= kRstBootTimeoutUs) {
        gResetState = ResetState::Idle;
        gReenableWaitStartUs = now_us;
      }
      return false;
    }
  }

  if (digitalRead(pins::kImuInt) != LOW) {
    if (gNeedReenable) {
      if ((now_us - gReenableWaitStartUs) >= reenableTimeoutUs()) {
        startRstPulse(now_us);
      }
    } else if ((now_us - gLastConfirmedUs) >= hangTimeoutUs()) {
      startHangRecovery(now_us);
    }
    return false;
  }

  // If a prior tick saw SH2_RESET and left SetFeature pending, send it now while INT is LOW
  // (unless we pulsed RST and are waiting for the fresh SH2_RESET after Advert).
  if (gNeedReenable && !gReenableSent && !gWaitFreshReset) {
    if (enableGameRotation() == SH2_OK) {
      gReenableSent = true;
      gReenableWaitStartUs = micros();
    }
  }

  gHaveSample = false;
  for (uint8_t n = 0; n < kMaxPacketsPerPoll && digitalRead(pins::kImuInt) == LOW; ++n) {
    const uint32_t before = gReadCount;
    sh2_service();
    if (gHaveSample) break;
    // Send SetFeature(0x08) immediately when SH2_RESET arrives during a multi-packet boot burst
    // ([Advert, ResetComplete, UnsolicitedInit]) while INT is still LOW (NEON-2, OPUS-1).
    if (gNeedReenable && !gReenableSent && !gWaitFreshReset && digitalRead(pins::kImuInt) == LOW) {
      if (enableGameRotation() == SH2_OK) {
        gReenableSent = true;
        gReenableWaitStartUs = micros();
        break;
      }
    }
    if (gReadCount == before) break;  // INT stuck low with invalid SPI frame: avoid spinning
  }
  if (!gHaveSample) {
    // Also enforce confirmation/boot timeout and post-confirmation hang recovery when INT stays
    // wedged LOW (e.g. SPI framing desync returning 0xFFFF or non-GRV traffic; NEON-R2-1, OPUS-R18-3).
    const uint32_t post_us = micros();
    if (gNeedReenable) {
      if ((post_us - gReenableWaitStartUs) >= reenableTimeoutUs()) {
        startRstPulse(post_us);
      }
    } else if ((post_us - gLastConfirmedUs) >= hangTimeoutUs()) {
      startHangRecovery(post_us);
    }
    return false;
  }

  float dqw = gSample.un.gameRotationVector.real;
  float dqx = gSample.un.gameRotationVector.i;
  float dqy = gSample.un.gameRotationVector.j;
  float dqz = gSample.un.gameRotationVector.k;
  const float norm = sqrtf(dqw * dqw + dqx * dqx + dqy * dqy + dqz * dqz);
  if (!(norm > 1e-6f)) return false;
  dqw /= norm;
  dqx /= norm;
  dqy /= norm;
  dqz /= norm;

  roll_rad = atan2f(2.0f * (dqw * dqx + dqy * dqz), 1.0f - 2.0f * (dqx * dqx + dqy * dqy));
  float s = 2.0f * (dqw * dqy - dqz * dqx);
  if (s > 1.0f) s = 1.0f;
  if (s < -1.0f) s = -1.0f;
  pitch_rad = asinf(s);
  gLastConfirmedUs = now_us;
  return true;
}

}  // namespace imuhw
}  // namespace dog1
