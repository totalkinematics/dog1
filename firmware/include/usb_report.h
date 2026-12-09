// Non-blocking 1 Hz USB status report formatting and guarded write (D38, OPUS-R4-2).
// Pure C++ with no Arduino dependency so both the Teensy image and host tests compile it directly.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace dog1 {

// Single Teensy 4 USB CDC TX transfer slot is 2048 bytes (cores/teensy4/usb_serial.c).
constexpr size_t kUsbTxSlotBytes = 2048;
constexpr size_t kUsbReportBufSize = 384;
static_assert(kUsbReportBufSize <= kUsbTxSlotBytes, "report buffer must fit in one USB TX slot");

struct UsbReport {
  bool self_test_ok;
  const char* mode;
  uint32_t rejected_targets;
  uint32_t can_tx_dropped;
  uint32_t can_rx_dropped;
  bool imu_ready;
  bool tof_ready;
  uint32_t tof_errors;
  uint32_t tof_bus_clears;
  float follow_peak_rad;
  uint8_t follow_peak_node;
  uint16_t fsr_raw[4];
  uint32_t usb_reports_dropped;
};

// Format the 1 Hz status line (including trailing "\r\n") into `buf`.
// Returns the number of bytes to write (0 on invalid buffer/error; strictly < buf_size).
size_t formatUsbReport(const UsbReport& r, char* buf, size_t buf_size);

// Write the 1 Hz status line strictly without blocking: requires bool(serial) and
// serial.availableForWrite() >= len before issuing a single write(). If USB is closed,
// disconnected, or stalled, the line is cleanly dropped and `dropped` is incremented so loop()
// never stalls past the 100 ms ODrive CAN watchdog (D38).
template <typename SerialPort>
bool writeUsbReportNonBlocking(SerialPort& serial, const UsbReport& r, uint32_t& dropped) {
  if (!serial) {
    ++dropped;
    return false;
  }
  char buf[kUsbReportBufSize];
  const size_t len = formatUsbReport(r, buf, sizeof(buf));
  if (len == 0u) {
    ++dropped;
    return false;
  }
  const int avail = serial.availableForWrite();
  if (avail < 0 || static_cast<size_t>(avail) < len) {
    ++dropped;
    return false;
  }
  serial.write(reinterpret_cast<const uint8_t*>(buf), len);
  return true;
}

}  // namespace dog1
