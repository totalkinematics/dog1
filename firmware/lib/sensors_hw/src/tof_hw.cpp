#include <Arduino.h>
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
#include <VL53L1X.h>
#include <Wire.h>
#pragma GCC diagnostic pop

#if defined(__IMXRT1062__) || defined(DOG1_TOF_HOST_LPI2C_MOCK)
#include "board_pins.h"
#endif
#include "dog1_params.h"
#include "sensors_hw.h"

namespace dog1 {
namespace tofhw {
namespace {

VL53L1X tof;

// ST UM2510 / Pololu VL53L1X hardware minimums: 20 ms in Short mode, 33 ms in Medium/Long mode,
// and inter-measurement period >= timing budget + 4 ms. Note: ST DS12385 Table 4's Short-mode
// 1.36 m dark / 1.35 m bright-ambient figures (vs Long's 0.73 m bright) are measured at 100 ms
// budget, full 16x16 ROI, and 88% white target; dog1's 33 ms / 8x8 ROI return on real or dark
// floors at 0.73-0.97 m slant is unmeasured until the bright-ambient / dark-floor bench check
// (docs/calibration.md section 6, OPUS-R5-3). Distance mode comes from cad/parameters.py via
// dog1_params.h so firmware, generator, and parameters cannot drift (OPUS-2).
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

// Non-blocking poll cadence & fault backoff (D38, CARBON-R5-1):
// - Healthy sensor produces 1 reading per gPeriodMs (~40 ms); wait gPeriodMs - 4 ms before
//   checking dataReady, then re-check every 4 ms until the sample finishes.
// - On any I2C fault (stuck SDA/SCL, NACK, timeout, truncated read), back off 50 ms on the
//   first error and 100 ms on consecutive errors so a damaged front-bumper I2C harness never
//   stalls loop() near the 100 ms ODrive CAN watchdog or starves TxPacer.
constexpr uint32_t kReadyPollMs = 4u;
constexpr uint32_t kErrorBackoffInitialMs = 50u;
constexpr uint32_t kErrorBackoffMaxMs = 100u;
constexpr uint16_t kDssTargetRate = 0x0A00u;

bool gReady = false;
bool gCalibrated = false;
uint8_t gAddr = 0x29u;
uint32_t gPeriodMs = param::TOF_PERIOD_MS;
uint32_t gNextPollMs = 0u;
uint8_t gConsecErrors = 0u;
uint32_t gErrorCount = 0u;
uint32_t gBusClearCount = 0u;

#if defined(__IMXRT1062__) || defined(DOG1_TOF_HOST_LPI2C_MOCK)
// Teensy 4.1 WireIMXRT::setClock(400000) leaves TIMECFG=0 (monitors SCL only, missing shorted SDA)
// and sets PINLOW=15 ms, while wait_idle() spins 17 ms when BBF is stuck set (WireIMXRT.cpp:83,499).
// Enable TIMECFG (monitors BOTH SCL and SDA low) with a ~500 us PINLOW timeout (>20 bytes at 400 kHz,
// << 1 ms) and pre-check MSR before calling Wire so stuck lines do 0 Wire calls (CARBON-R5-1).
constexpr uint32_t kI2cPinLowTimeoutUs = 500u;
constexpr uint32_t kI2cPinLowTicks = (kI2cPinLowTimeoutUs * 24u) / 256u + 1u;  // 47 (~501 us at 24 MHz)

void configureLpi2cTimeout() {
  IMXRT_LPI2C1.MCR = 0u;  // MCFGR1/MCFGR3 are only writable with master disabled (i.MX RT1060 RM)
  IMXRT_LPI2C1.MCFGR1 = LPI2C_MCFGR1_PRESCALE(0) | LPI2C_MCFGR1_TIMECFG;
  IMXRT_LPI2C1.MCFGR3 = LPI2C_MCFGR3_PINLOW(kI2cPinLowTicks);
  IMXRT_LPI2C1.MCR = LPI2C_MCR_MEN | LPI2C_MCR_RTF | LPI2C_MCR_RRF;
  IMXRT_LPI2C1.MSR = 0x00007F00u;
}

constexpr uint32_t kLpi2cErrorFlags = LPI2C_MSR_PLTF | LPI2C_MSR_ALF | LPI2C_MSR_NDF | LPI2C_MSR_FEF;

// Poll-entry gate (called >= 4 ms after the previous poll or >= 50 ms after recovery):
// Any busy or error flag (BBF, MBF, PLTF, ALF, NDF, FEF -- including a static idle-bus SCL/SDA
// short where PLTF=1 with BBF=0) rejects before touching Wire so a shorted bus makes 0 Wire calls
// (NEON-R6-1, CARBON-R6-1, OPUS-R5-2, CARBON-R9-1).
bool busIdleForPoll() {
  const uint32_t msr = IMXRT_LPI2C1.MSR;
  return (msr & (LPI2C_MSR_BBF | LPI2C_MSR_MBF | kLpi2cErrorFlags)) == 0u;
}

// Intra-poll transfer gate: back-to-back transactions inside the same poll() run right after a
// completed STOP (SDF=1, BBF=0 expected; unmeasured on real i.MX RT1062 silicon — if BBF lags SDF
// on hardware, reads fail safe and calibration.md sec 6 step 1 / USB tof errors catches it), while
// MBF may briefly linger during bus-free time t_BUF. Reject bus-busy or any LPI2C error flag here
// so healthy multi-register reads never spuriously abort (CARBON-R9-1).
bool busReadyForTransfer() {
  const uint32_t msr = IMXRT_LPI2C1.MSR;
  return (msr & (LPI2C_MSR_BBF | kLpi2cErrorFlags)) == 0u;
}

// Post-requestFrom() hardware status check (CARBON-R9-1): WireIMXRT::requestFrom() drains MRDR
// into rxBuffer before testing ALF/NDF/PLTF and returns rxBufferLength even when the trailing
// NACK/STOP failed without SDF. Require SDF=1 with BBF=0 and no error flags.
bool requestCompletedCleanly() {
  const uint32_t msr = IMXRT_LPI2C1.MSR;
  return (msr & (LPI2C_MSR_BBF | kLpi2cErrorFlags)) == 0u && (msr & LPI2C_MSR_SDF) != 0u;
}

// Full non-blocking LPI2C1 master reset + bounded UM10204 sec 3.1.16 open-drain bus clear
// (i.MX RT1060 RM section 47.4.1 / WireIMXRT.cpp:23-24,232-262).
// (1) Pulsing MCR_RST resets the master FSM and releases any master hold on SCL/SDA without
//     flushing WireIMXRT's queued CMD_STOP into an MBF=1/BBF=1/PLTF self-deadlock (NEON-R6-1).
// (2) If a desynced VL53L1X slave is still holding SDA LOW while SCL is HIGH (OPUS-R7-1), run
//     one bounded open-drain bus clear on pins 18/19: at most 9 x (SCL low 5 us, SCL high 5 us),
//     stopping immediately as soon as SDA reads HIGH, followed by a clean STOP (SDA low ->
//     SCL high -> SDA high) while SCL stays HIGH. Total time is <= 99 us (<= 100 us), executed
//     at most once per 50/100 ms error backoff so loop() never blocks near the CAN watchdog.
// (3) Wire.begin() restores the LPI2C1 pin mux (PINCONFIG, ALT3|SION, SELECT_INPUT), followed by
//     Wire.setClock(400000) and configureLpi2cTimeout() (501 us SCL+SDA PINLOW monitor).
constexpr uint8_t kBusClearMaxPulses = 9u;
constexpr uint32_t kBusClearSettleUs = 2u;
constexpr uint32_t kBusClearHalfPeriodUs = 5u;

void recoverLpi2cNonBlocking() {
  IMXRT_LPI2C1.MCR = LPI2C_MCR_RST;
  (void)IMXRT_LPI2C1.MCR;
  IMXRT_LPI2C1.MCR = 0u;

  pinMode(pins::kI2cSda, INPUT_PULLUP);
  pinMode(pins::kI2cScl, INPUT_PULLUP);
  delayMicroseconds(kBusClearSettleUs);

  if (digitalRead(pins::kI2cSda) == LOW && digitalRead(pins::kI2cScl) == HIGH) {
#if defined(TEENSYDUINO)
    digitalWriteFast(pins::kI2cScl, LOW);  // clear GPIO_DR before GDIR=1 (digital.c:169; CARBON-R11-1)
#endif
    pinMode(pins::kI2cScl, OUTPUT_OPENDRAIN);
    for (uint8_t i = 0u; i < kBusClearMaxPulses; ++i) {
      digitalWrite(pins::kI2cScl, LOW);
      delayMicroseconds(kBusClearHalfPeriodUs);
      digitalWrite(pins::kI2cScl, HIGH);
      delayMicroseconds(kBusClearHalfPeriodUs);
      if (digitalRead(pins::kI2cSda) == HIGH && digitalRead(pins::kI2cScl) == HIGH) break;
    }
    if (digitalRead(pins::kI2cSda) == HIGH && digitalRead(pins::kI2cScl) == HIGH) {
      // Generate clean START+STOP while SCL stays HIGH so a mid-byte slave resets to IDLE
      // without clocking into another 0 data bit.
#if defined(TEENSYDUINO)
      digitalWriteFast(pins::kI2cSda, LOW);  // clear GPIO_DR before GDIR=1 (digital.c:169; CARBON-R11-1)
#endif
      pinMode(pins::kI2cSda, OUTPUT_OPENDRAIN);
      digitalWrite(pins::kI2cSda, LOW);
      delayMicroseconds(kBusClearHalfPeriodUs);
      digitalWrite(pins::kI2cScl, HIGH);
      digitalWrite(pins::kI2cSda, HIGH);
      delayMicroseconds(kBusClearSettleUs);
      pinMode(pins::kI2cSda, INPUT_PULLUP);
      ++gBusClearCount;
    }
    pinMode(pins::kI2cScl, INPUT_PULLUP);
  }

  Wire.begin();
  Wire.setClock(400000);
  configureLpi2cTimeout();
}
#else
bool busIdleForPoll() { return true; }
bool busReadyForTransfer() { return true; }
bool requestCompletedCleanly() { return true; }
void recoverLpi2cNonBlocking() { Wire.setClock(400000); }
#endif

void drainWireRx() {
  while (Wire.available() > 0) (void)Wire.read();
}

bool i2cWriteBytes(uint16_t reg, const uint8_t* data, uint8_t len) {
  if (!busReadyForTransfer()) {
    tof.last_status = 4u;
    return false;
  }
  Wire.beginTransmission(gAddr);
  Wire.write(static_cast<uint8_t>(reg >> 8));
  Wire.write(static_cast<uint8_t>(reg & 0xFFu));
  for (uint8_t i = 0; i < len; ++i) Wire.write(data[i]);
  tof.last_status = Wire.endTransmission();
  return tof.last_status == 0u;
}

bool i2cWriteReg8(uint16_t reg, uint8_t val) { return i2cWriteBytes(reg, &val, 1u); }

bool i2cWriteReg16(uint16_t reg, uint16_t val) {
  const uint8_t bytes[2] = {static_cast<uint8_t>(val >> 8), static_cast<uint8_t>(val & 0xFFu)};
  return i2cWriteBytes(reg, bytes, 2u);
}

bool i2cReadBytes(uint16_t reg, uint8_t* out, uint8_t len) {
  if (!busReadyForTransfer()) {
    tof.last_status = 4u;
    return false;
  }
  Wire.beginTransmission(gAddr);
  Wire.write(static_cast<uint8_t>(reg >> 8));
  Wire.write(static_cast<uint8_t>(reg & 0xFFu));
  tof.last_status = Wire.endTransmission();
  if (tof.last_status != 0u) return false;
  if (!busReadyForTransfer()) {
    tof.last_status = 4u;
    return false;
  }

  drainWireRx();
  const uint8_t got = Wire.requestFrom(gAddr, len);
  // Require clean STOP + zero LPI2C error flags (CARBON-R9-1), exact count, and available() >= len
  // (catches truncated transfers AND WireIMXRT.cpp:158's wait_idle() bug; CARBON-R5-1).
  if (!requestCompletedCleanly() || got != len || Wire.available() < static_cast<int>(len)) {
    drainWireRx();
    tof.last_status = 4u;
    return false;
  }
  for (uint8_t i = 0; i < len; ++i) {
    const int b = Wire.read();
    if (b < 0) {
      drainWireRx();
      tof.last_status = 4u;
      return false;
    }
    out[i] = static_cast<uint8_t>(b);
  }
  return true;
}

bool i2cReadReg8(uint16_t reg, uint8_t& val) { return i2cReadBytes(reg, &val, 1u); }

void onI2cError(uint32_t now_ms) {
  ++gErrorCount;
  recoverLpi2cNonBlocking();
  if (gConsecErrors < 255u) ++gConsecErrors;
  const uint32_t backoff = gConsecErrors <= 1u ? kErrorBackoffInitialMs : kErrorBackoffMaxMs;
  gNextPollMs = now_ms + backoff;
}

// Same first-reading manual calibration as Pololu VL53L1X::setupManualCalibration(),
// but every register transaction checks I2C status and aborts immediately on fault.
bool runManualCalibrationChecked() {
  uint8_t saved_vhv_init = 0u;
  uint8_t saved_vhv_timeout = 0u;
  uint8_t vcsel_start = 0u;
  if (!i2cReadReg8(VL53L1X::VHV_CONFIG__INIT, saved_vhv_init)) return false;
  if (!i2cReadReg8(VL53L1X::VHV_CONFIG__TIMEOUT_MACROP_LOOP_BOUND, saved_vhv_timeout)) return false;
  if (!i2cWriteReg8(VL53L1X::VHV_CONFIG__INIT, static_cast<uint8_t>(saved_vhv_init & 0x7Fu))) return false;
  if (!i2cWriteReg8(VL53L1X::VHV_CONFIG__TIMEOUT_MACROP_LOOP_BOUND,
                    static_cast<uint8_t>((saved_vhv_timeout & 0x03u) + (3u << 2)))) {
    return false;
  }
  if (!i2cWriteReg8(VL53L1X::PHASECAL_CONFIG__OVERRIDE, 0x01u)) return false;
  if (!i2cReadReg8(VL53L1X::PHASECAL_RESULT__VCSEL_START, vcsel_start)) return false;
  return i2cWriteReg8(VL53L1X::CAL_CONFIG__VCSEL_START, vcsel_start);
}

// Same Dynamic SPAD Selection update as Pololu VL53L1X::updateDSS(), with status checking.
bool updateDssChecked(uint16_t spad_count, uint16_t peak_signal, uint16_t ambient) {
  if (spad_count != 0u) {
    uint32_t total_rate = static_cast<uint32_t>(peak_signal) + static_cast<uint32_t>(ambient);
    if (total_rate > 0xFFFFu) total_rate = 0xFFFFu;
    total_rate <<= 16;
    total_rate /= spad_count;
    if (total_rate != 0u) {
      uint32_t req_spads = (static_cast<uint32_t>(kDssTargetRate) << 16) / total_rate;
      if (req_spads > 0xFFFFu) req_spads = 0xFFFFu;
      return i2cWriteReg16(VL53L1X::DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT, static_cast<uint16_t>(req_spads));
    }
  }
  return i2cWriteReg16(VL53L1X::DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT, 0x8000u);
}

}  // namespace

bool begin(uint32_t timing_budget_us, uint32_t period_ms, uint8_t roi_spads) {
  const uint32_t min_budget = minTimingBudgetUs(kDistanceMode);
  if (timing_budget_us < min_budget) timing_budget_us = min_budget;
  const uint32_t min_period = (timing_budget_us + 999u) / 1000u + kInterMeasurementGuardMs;
  if (period_ms < min_period) period_ms = min_period;
  if (roi_spads < 4u) roi_spads = 4u;
  if (roi_spads > 16u) roi_spads = 16u;

  gReady = false;
  gCalibrated = false;
  gConsecErrors = 0u;
  gErrorCount = 0u;
  gBusClearCount = 0u;

  // Enable the LPI2C1 clock gate via Wire.begin() before touching IMXRT_LPI2C1 registers, then
  // run recoverLpi2cNonBlocking() to clear any slave left holding SDA low across a warm reset
  // and configure 400 kHz + 501 us SCL+SDA PINLOW timeout. Note: begin() runs only in setup()
  // because Pololu VL53L1X::init() blocks up to 100 ms waiting for sensor boot (D38).
  Wire.begin();
  recoverLpi2cNonBlocking();
  tof.setBus(&Wire);
  tof.setTimeout(100);
  if (!tof.init() || tof.last_status != 0u || tof.timeoutOccurred()) return false;
  if (!tof.setDistanceMode(kDistanceMode) || tof.last_status != 0u) return false;
  if (!tof.setMeasurementTimingBudget(timing_budget_us) || tof.last_status != 0u) return false;
  tof.setROISize(roi_spads, roi_spads);
  if (tof.last_status != 0u) return false;
  tof.startContinuous(period_ms);
  if (tof.last_status != 0u || tof.timeoutOccurred()) return false;

  gAddr = tof.getAddress();
  gPeriodMs = period_ms;
  gNextPollMs = millis();
  gReady = true;
  return true;
}

bool poll(bool& valid, float& range_mm) {
  valid = false;
  range_mm = 0.0f;
  if (!gReady) return false;

  const uint32_t now_ms = millis();
  if (static_cast<int32_t>(now_ms - gNextPollMs) < 0) return false;

  if (!busIdleForPoll()) {
    tof.last_status = 4u;
    onI2cError(now_ms);
    return false;
  }

  uint8_t hv_status = 0xFFu;
  if (!i2cReadReg8(VL53L1X::GPIO__TIO_HV_STATUS, hv_status)) {
    onI2cError(now_ms);
    return false;
  }
  if ((hv_status & 0x01u) != 0u) {
    gConsecErrors = 0u;
    gNextPollMs = now_ms + kReadyPollMs;
    return false;
  }

  uint8_t res[17] = {};
  if (!i2cReadBytes(VL53L1X::RESULT__RANGE_STATUS, res, sizeof(res))) {
    onI2cError(now_ms);
    return false;
  }

  if (!gCalibrated) {
    if (!runManualCalibrationChecked()) {
      onI2cError(now_ms);
      return false;
    }
    gCalibrated = true;
  }

  const uint16_t spad_count = static_cast<uint16_t>((static_cast<uint16_t>(res[3]) << 8) | res[4]);
  const uint16_t ambient = static_cast<uint16_t>((static_cast<uint16_t>(res[7]) << 8) | res[8]);
  const uint16_t raw_range = static_cast<uint16_t>((static_cast<uint16_t>(res[13]) << 8) | res[14]);
  const uint16_t peak_signal = static_cast<uint16_t>((static_cast<uint16_t>(res[15]) << 8) | res[16]);

  if (!updateDssChecked(spad_count, peak_signal, ambient)) {
    onI2cError(now_ms);
    return false;
  }
  if (!i2cWriteReg8(VL53L1X::SYSTEM__INTERRUPT_CLEAR, 0x01u)) {
    onI2cError(now_ms);
    return false;
  }
  if (tof.last_status != 0u || tof.timeoutOccurred()) {
    onI2cError(now_ms);
    return false;
  }

  const uint8_t raw_status = res[0];
  const uint8_t stream_count = res[2];
  // ST VL53L1_TUNINGPARM_LITE_RANGING_GAIN_FACTOR_DEFAULT = 2011 / 2048.
  const uint32_t scaled_mm = (static_cast<uint32_t>(raw_range) * 2011u + 0x0400u) / 0x0800u;
  const bool range_complete = (raw_status == 9u && stream_count != 0u);
  const bool in_bounds = scaled_mm <= static_cast<uint32_t>(param::TOF_RANGE_MAX_MM);

  valid = range_complete && in_bounds;
  range_mm = valid ? static_cast<float>(scaled_mm) : 0.0f;
  gConsecErrors = 0u;
  const uint32_t wait_ms = gPeriodMs > kReadyPollMs ? gPeriodMs - kReadyPollMs : kReadyPollMs;
  gNextPollMs = now_ms + wait_ms;
  return true;
}

uint32_t errorCount() { return gErrorCount; }
uint32_t busClearCount() { return gBusClearCount; }

}  // namespace tofhw
}  // namespace dog1
