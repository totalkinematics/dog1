# dog1 calibration and commissioning

Work through this guide in order, with the robot **on its stand** and the
legs free to swing. Read `docs/safety.md` first. Wiring is in
`docs/wiring.md`; the reasons behind the numbers are in `docs/decisions.md`.

---

## 0. Open gaps (read first)

- **Calibration is not stored yet.** The firmware boots every joint with
  direction +1 and zero 0 (`defaultCal()` in `firmware/src/joints.cpp`) and
  every FSR zero at 0 (`gFsrZero` in `firmware/src/main.cpp`). This guide
  tells you how to measure each value; loading them into the firmware (a
  calibration table in flash or a generated header) is still to do. **Do not
  arm on the floor until the joint zeros and directions are in the firmware.**
- **No homing routine.** The spec mentions stall homing; the firmware has
  none. Section 3 sets the zeros by hand instead.

---

## 1. Drivers (each XDrive on the bench, before installing it)

Keep the firmware the board ships with: ODrive CANSimple, an ODrive 0.5.1 fork. The spec's Murshid
`dev-get_iq` firmware could not be found (D20, D35). **Do not run the `odrivetool` firmware upgrade.** It bricks
the board, and recovering it needs an ST-Link. Set the unused `axis1.config.can_node_id` to 63 so axis1 never
answers on the bus. Then check that the board replies to a `Get_Iq` (0x014) remote frame and to `Set_Input_Pos`.
If it doesn't, the CAN fix that CARA 2 used is needed (spec section 2), and dog1 has no source for it. Then, with
`odrivetool` over USB (setting names as in ODrive 0.5.1; 0.5.2 renamed the CAN ones to `config.can.*`,
so check `odrv0.fw_version_minor` and `fw_version_revision` first):

| Setting | Value | Why |
|---|---|---|
| `can.config.baud_rate` | 1000000 | 1 Mbit/s bus (D22) |
| `axis0.config.can_node_id` | from the table in `docs/wiring.md` section 2 | FL 1-3, FR 4-6, BL 7-9, BR 10-12 |
| `axis0.config.can_heartbeat_rate_ms` | 100 | 10 Hz heartbeat (D22) |
| `axis0.config.enable_watchdog` | `True` | a driver that hears nothing goes idle by itself (D38) |
| `axis0.config.watchdog_timeout` | 0.1 | seconds; `DRIVER_WATCHDOG_S`. Every frame addressed to the node feeds it, and the Teensy addresses each node every 10 ms in every mode |
| motor pole pairs | per the bought motor's datasheet | |
| encoder | AS5047P absolute, 14 bit, on the 8 mm diametric magnet | |
| `axis0.motor.config.current_lim` | see below | joint torque limit |

Run the motor and encoder calibration on each driver with its motor
unloaded (before the rope goes on), save, and label the board with its node id.

**Current limit for 12 Nm at the joint.** Joint torque = motor torque x 9.6 x 0.9 (rope efficiency), and motor
torque = Kt x current. For 12 Nm at the joint the motor needs 1.389 Nm. For the MAD 5008 EEE V2.0 at 170 KV (D33):

| Kt source | Kt (Nm/A) | Current for 12 Nm at the joint |
|---|---|---|
| Vendor test, 1.09 Nm at 20.6 A | 0.053 | 26.2 A |
| 8.27 / KV | 0.049 | 28.6 A |

The vendor tested only to 20.6 A (9.4 Nm at the joint); both figures above it are linear extrapolations,
not verified. Measure torque against current on a sample motor (D33).

Set `current_lim` to that value or lower, never above the driver's own
continuous rating. Start commissioning at **half** of it. `MOTOR_KV` in `cad/parameters.py` is 170; change it only if a different motor is bought (D33), so the foot
contact torque estimate (D24) stays right.

---

## 2. First power on the stand

1. Logic only (`docs/wiring.md` section 7). USB serial on the Teensy prints
   once a second: `dog1 self-test ok, mode idle, rejected targets 0, imu ok,
   range sensor ok`. A `FAILED` self-test or a missing sensor stops here.
2. Start the app (`README.md`), connect to the robot. Telemetry shows mode
   `idle`, fault `none`, self-test `ok`.
3. Connect the CAN bus and power the drivers. If any driver is silent the
   app shows the fault and its node id once you arm; fix wiring or the node
   id before going on.

---

## 3. Joint zeros and directions (one leg at a time)

The zero pose (D5, D21): ab/ad with the leg plane vertical; both cranks
**44.38 deg** either side of straight down, which puts the knee pin
**245 mm** below the hip pitch axis.

With the drivers **idle** (limp), for each leg:

1. Set the leg in the zero pose by hand. Use a protractor on each crank, or
   check the knee pin height against the 245 mm. Ab/ad: level across the two
   hip axes, leg plane square to it.
2. Read the leg's three joint values in telemetry (`joints`, radians, CAN
   node order). With the default calibration, motor turns = value x 9.6 /
   (2 pi). Record that as the joint's **zero_turns**.
3. Move each joint by hand in its positive direction: ab/ad swinging the foot
   **outward**, joints A and B turning their crank **forward** (D21). If the
   reading falls, the joint's **direction** is -1.
4. Write down all 12 zeros and directions, with the leg and node id.

After the values are in the firmware (section 0): arm on the stand, select
**joint** mode, and check with the sliders that a small positive move on each
joint moves it the right way, and that 0 puts the leg back in the zero pose.

---

## 4. IMU axis signs

Robot on the stand, drivers idle. In the app's telemetry:

- lift the **nose**: pitch must go **positive**;
- lift the **left** side: roll must go **positive**.

If either is reversed, flip `kImuPitchUpSign` or `kImuRollSign` in
`firmware/include/board_pins.h` and reflash. The defaults (roll +1, pitch -1)
assume the board flat with x forward (D24).

---

## 5. Foot contact sensors

1. Feet off the ground: read each foot's ADC value (12 bit); that is its
   zero. Record it (section 0: not yet loaded by the firmware).
2. Press each foot with your hand: the app's contact light comes on above
   **400** counts over the zero and goes off below **200** (D24).
3. If a foot reads high with no load, the bolt clamp is preloading the pad
   too much: back the nylock nuts off a quarter turn (D7).

The joint torque path (|tau_A| + |tau_B| above 2.0 Nm) also lights the
contact while standing; check that each foot reads in contact when the robot
stands on the floor.

---

## 6. Range sensor

1. Robot standing at the nominal height on a flat, clear floor: the app
   shows **obstacle stop: no**.
2. Hold a box about 50 cm in front of the sensor: obstacle stop **yes**; it
   clears about half a second after the box goes. On flat ground the trigger
   is near 630 mm of range (D24).
3. Cover the sensor or unplug it: obstacle stop must read **yes** (fail-safe).

---

## 7. Measure before printing (CAD estimates)

These values in `cad/parameters.py` are estimates. Measure the real parts,
update the parameters, then rerun `uv run python cad/export_all.py` and the
pytest suite before printing the affected parts:

| Parameter | Measure | Affects |
|---|---|---|
| `CAM_LENS_DEPTH`, `CAM_LENS_OFFSET_Z` | Camera Module 3 Wide: PCB face to lens front, lens centre to hole pattern (D8) | camera bracket |
| `BATTERY_ENVELOPE_X/Y/Z` | Kobalt pack plus Power Wheels adapter (D18, D29) | battery cradle |
| `MOTOR_*` | the bought motor: diameter, height, bolt circle, shaft (D6, D20) | hip blocks, carriers, small drums |
| `PI4_SOC_FROM_HOLE_END`, `PI4_SOC_FROM_SIDE` | SoC centre on your Pi 4 (D2) | fan position in the e-box lid |

---

## 8. First steps on the floor

Follow the test order in `docs/safety.md` section 6: stand, then trot at 20%
speed with someone ready on the main switch. Watch the app's `rejected
targets` (USB serial) and the joint readings; a leg that keeps rejecting
targets has a zero or direction wrong.
