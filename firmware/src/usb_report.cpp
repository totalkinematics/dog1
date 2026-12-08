#include "usb_report.h"

#include <math.h>
#include <stdio.h>

namespace dog1 {
namespace {

// Fixed-point 3-decimal formatting using integer arithmetic so the Teensy build does not depend
// on newlib-nano float printf support and the formatted width is strictly bounded.
void formatFixed3(float value, char* out, size_t out_size) {
  if (!(value == value)) {
    snprintf(out, out_size, "nan");
    return;
  }
  if (!(value - value == 0.0f)) {
    snprintf(out, out_size, "%sinf", value < 0.0f ? "-" : "");
    return;
  }
  const bool neg = value < 0.0f;
  float mag = neg ? -value : value;
  constexpr float kMaxPrintable = 1000000.0f;
  if (mag > kMaxPrintable) mag = kMaxPrintable;
  const uint32_t milli = static_cast<uint32_t>(lroundf(mag * 1000.0f));
  const char* sign = (neg && milli > 0u) ? "-" : "";
  const unsigned long whole = static_cast<unsigned long>(milli / 1000u);
  const unsigned long frac = static_cast<unsigned long>(milli % 1000u);
  snprintf(out, out_size, "%s%lu.%03lu", sign, whole, frac);
}

}  // namespace

size_t formatUsbReport(const UsbReport& r, char* buf, size_t buf_size) {
  if (!buf || buf_size < 2u) return 0u;
  char peak[24];
  formatFixed3(r.follow_peak_rad, peak, sizeof(peak));
  const int n = snprintf(
      buf, buf_size,
      "dog1 self-test %s, mode %s, rejected targets %lu, CAN frames dropped %lu, CAN rx dropped %lu, "
      "imu %s, range sensor %s, tof errors %lu, tof bus clears %lu, follow peak %s rad node %u"
      ", fsr %u %u %u %u, usb dropped %lu\r\n",
      r.self_test_ok ? "ok" : "FAILED",
      r.mode ? r.mode : "?",
      static_cast<unsigned long>(r.rejected_targets),
      static_cast<unsigned long>(r.can_tx_dropped),
      static_cast<unsigned long>(r.can_rx_dropped),
      r.imu_ready ? "ok" : "missing",
      r.tof_ready ? "ok" : "missing",
      static_cast<unsigned long>(r.tof_errors),
      static_cast<unsigned long>(r.tof_bus_clears),
      peak,
      static_cast<unsigned int>(r.follow_peak_node),
      static_cast<unsigned int>(r.fsr_raw[0]),
      static_cast<unsigned int>(r.fsr_raw[1]),
      static_cast<unsigned int>(r.fsr_raw[2]),
      static_cast<unsigned int>(r.fsr_raw[3]),
      static_cast<unsigned long>(r.usb_reports_dropped));
  if (n <= 0) return 0u;
  const size_t written = static_cast<size_t>(n);
  if (written >= buf_size) return buf_size - 1u;
  return written;
}

}  // namespace dog1
