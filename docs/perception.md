# dog1 perception

This guide covers what dog1 senses, where each sensor sits, what the software
does with it, and how the simulator stands in for it. Geometry is in
`cad/parameters.py` (body frame: origin on the torso reference plane at the
body centre, +x forward, +y left, +z up, mm). Reasons are in
`docs/decisions.md` (D2, D4, D8, D24, D25, D30).

| Sensor | Connects to | Rate | Used for |
|---|---|---|---|
| Camera Module 3 Wide | Pi 4, 15-pin CSI | 30 fps at 1280 x 720 | operator video in the app |
| VL53L1X range sensor | Teensy, I2C0 | 25 Hz | forward obstacle stop |
| BNO086 IMU | Teensy, SPI0 | 2 ms report interval | roll and pitch, CoM shift |
| FSR402 x 4 | Teensy, A0-A3 | every control tick | foot contact |
| Joint current (Iq) | XDrives over CAN | 25 Hz per driver | foot contact (second path) |

---

## 1. Camera

- **Mount.** Lens at **(195, 0, 65)**, pitched **15 deg down**, on
  `cam_mount` (D8).
- **Image.** IMX708 in its 2304 x 1296 binned mode, keeping the full
  **120 deg** diagonal field of view, scaled to **1280 x 720 at 30 fps**.
  Continuous autofocus.
- **Stream.** The Pi 4's hardware encoder makes one JPEG per frame (picamera2
  `MJPEGEncoder`). `firmware/pi/dog1_pi` serves them on
  `ws://PI:8765/video?token=TOKEN`, one binary message per frame, newest frame only (D41)
  (D25). The app draws them on a canvas (D32). On 2.4 GHz Wi-Fi run the
  streamer with `--fps 15`.
- **Not used for control.** The camera feeds the operator only; no vision
  runs on the robot yet.

---

## 2. Range sensor and obstacle stop

- **Mount.** **(200, 0, 30)**, pitched **20 deg down**, on `tof_mount` on the
  front end wall (D4).
- **Settings.** Short distance mode, 33 ms timing budget, **25 Hz** (40 ms
  period, clearing the 4 ms inter-measurement guard), sensing area narrowed
  to 8 x 8 of 16 x 16 SPADs (1/4 of the collecting area, about **+/-6.75 deg**).
  ST DS12385 Table 4 specifies Short mode up to 1.36 m dark / 1.35 m bright
  ambient (vs Long dropping to ~0.73 m in strong ambient, under the 965 mm
  beam-centre slant), **but those figures are measured at a 100 ms timing
  budget, full 16 x 16 SPAD ROI, and an 88% white target**. Actual return
  margin for dog1's 33 ms / 8 x 8 ROI on real or dark floors at 0.73–0.97 m
  slant is **unmeasured on hardware** and must be verified in bright ambient
  light (`docs/calibration.md` section 6) before walking outdoors.
- **Where it looks** at the nominal 300 mm stance, on flat ground:

| Ray | Ground distance ahead (horizontal) | Range along the ray (slant) |
|---|---|---|
| Beam centre (-20 deg) | 907 mm | 965 mm |
| ROI lower edge (-26.75 deg) | 655 mm | 733 mm |
| Full 27 deg cone lower edge (-33.5 deg) | 499 mm | 598 mm |

- **Rule.** A reading counts as an obstacle when it is more than 100 mm
  shorter than the nearest flat-ground return in the ROI, body pitch included,
  and never beyond 1 m. On flat ground that triggers at about **633 mm** of
  range. Forward walking stops for 500 ms after the last obstacle reading;
  backing, sidestepping and turning stay free. A missing sensor, or data older
  than 200 ms, also blocks forward walking (D24).
- **Limits.** See `docs/safety.md` section 3: a narrow cone, forward only, no
  glass or thin objects, not a safety system.

---

## 3. IMU and balance

- **Mount.** On standoffs in the front core half, board centre x = 22.7 mm,
  flat, x forward (D8).
- **Report.** Game rotation vector (gyro and accelerometer, no magnetometer),
  requested every 2 ms.
- **Use.** The spec's centre of mass shift, X = Z_nom tan(pitch) and
  Y = Z_nom tan(roll) toward the uphill side, clamped to **+/-30 mm** and
  filtered with a 0.3 s time constant. It decays to zero if the IMU is silent
  for 50 ms. The gait gives up the same amount of stride (D24).
- **Signs** are checked in `docs/calibration.md` section 4.

---

## 4. Foot contact

A foot is in contact when its FSR reads 400 counts over its zero, or when
|tau_A| + |tau_B| from the leg's measured Iq reaches 2.0 Nm. It releases
below 200 counts and 1.0 Nm. The contacts go to the app in telemetry; the
gait does not use them for step timing yet (D24).

---

## 5. In the simulator

| Robot | Simulator |
|---|---|
| Camera Module 3 Wide | MuJoCo `front` camera at the same pose and FOV, rendered offscreen to 1280 x 720 JPEG (`sim/virtual_camera.py`, D30); no lens distortion, exposure or noise |
| VL53L1X | MuJoCo rangefinder along the sensor axis, capped at `TOF_RANGE_MAX_MM` (1350 mm Short-mode datasheet nominal ceiling at 100 ms / 16 x 16 / 88% white; returns beyond it are treated as invalid and go stale after 200 ms); a single ray, so neither the 8 x 8 ROI nor 33 ms / dark-floor / bright-ambient signal loss is modelled (update the cap from the `docs/calibration.md` section 6 bench check) |
| BNO086 | MuJoCo frame quaternion at the IMU site |
| FSR402 and Iq | MuJoCo touch sensor around each foot |

The simulator feeds these into the firmware's own sensing code (D26), and
`sim/sim_server.py` serves the simulated camera on the same `/video`
endpoint as the Pi (D31).

---

## 6. Not tested on the Mac

The real camera and hardware encoder, the Pi 4's temperature under load, the
real VL53L1X returns on different surfaces, BNO086 drift, and FSR preload.
Check them on the robot with `docs/calibration.md`.
