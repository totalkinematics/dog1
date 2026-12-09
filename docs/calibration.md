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
- **No homing routine, so a power-up rule.** The spec mentions stall homing;
  the firmware has none. Each encoder is absolute over one **motor** turn,
  which is 37.5 deg at the joint, so when a driver starts it cannot tell which
  turn its joint is in. The firmware takes the turn nearest each joint's
  calibrated zero (D43). That is right only if **every joint is within
  +/-15 deg of the zero pose whenever the drivers or the Teensy start**: main
  switch on, or the Teensy reflashed or reset. Rest the robot on a stand that
  holds the torso reference plane 300 mm above the floor, feet on the floor
  under the hips (within about 40 mm) and leg planes vertical: that is the zero
  pose (section 3). A joint started further out reads a whole turn wrong, and
  nothing in the firmware can tell. Section 3 sets the zeros by hand. The
  Teensy takes each turn once; a driver that restarts while the Teensy runs,
  or goes unheard for a second or more, raises fault `turn_lost`, cleared only by a Teensy reset in the zero pose
  (D51).

---

## 1. Drivers (each XDrive on the bench, before installing it)

Keep the firmware the board ships with: ODrive CANSimple, an ODrive 0.5.1 fork. The spec's Murshid
`dev-get_iq` firmware could not be found (D20, D35). **Do not run the `odrivetool` firmware upgrade.** It bricks
the board, and recovering it needs an ST-Link.

1. Connect `odrivetool` over USB to one board. Read `odrv0.fw_version_minor` and `fw_version_revision`: the
   setting names below are 0.5.1's (0.5.2 renamed the CAN ones to `config.can.*`, D37). Dump the factory
   settings once (`odrv0.axis0.encoder.config`, `odrv0.config`) and keep them.
2. Print the settings for this board's node id (`docs/wiring.md` section 2) and paste them into `odrivetool`:

   ```sh
   uv run python firmware/xdrive_config.py NODE --commissioning
   ```

   The script sets every value from `cad/parameters.py` and says why on each line: CAN rate, id and heartbeat,
   no start-up calibration or closed loop, 14 pole pairs, the AS5047P in absolute SPI mode, the current limit, a
   velocity limit above the slew limit (the default 2 turn/s faults the trot), position gains that match the
   simulator, no brake resistor, and bus voltage trips for a 6-cell pack (D40). Without `--commissioning` it
   sets the full current. In 0.5.1 `can.config.baud_rate` is read-only: the rate is set by
   `odrv0.can.set_baud_rate(1000000)` (the default is 250 kbit/s). Stock 0.5.1 gives every board an axis1 with
   node id 1 and a heartbeat, which would answer for node 1 and silence it (a duplicate id): the script moves it
   to id 63 with no heartbeat; skip those two lines only if `odrv0.axis1` does not exist (the check stage reads
   axis1 only where it exists). The script also sets position control, passthrough input, CANSimple, 11-bit ids
   and the high-current motor type: all 0.5.1 defaults, set so a board changed by earlier bench work cannot pass
   the check. The line before the encoder CS pin prints the board's own value: if it is not 7 (say `N`),
   re-run every stage (including `--stage check` in step 4) with `--cs-pin N` so settings and check both use
   the board's factory CS pin (or set `N` back after this stage, save, and pass `--cs-pin N` to `--stage check`).
   The watchdog is not in this stage: it would stop the calibration in step 3,
   which nothing feeds (D38). In the watchdog stage the timeout is set before the watchdog is enabled; 0.5.1's
   default timeout is 0 s, so the other order trips the axis at once.
3. Reboot. Run the motor and encoder calibration with the motor unloaded (before the rope goes on):
   `odrv0.axis0.requested_state = AXIS_STATE_FULL_CALIBRATION_SEQUENCE`. Then set
   `odrv0.axis0.motor.config.pre_calibrated = True` and `odrv0.axis0.encoder.config.pre_calibrated = True`, save,
   reboot, and read both back: they must still be `True`. If the encoder's reads `False` after a reboot, the
   board re-runs its offset calibration at every power-up, sweeping the motor with the leg on it: stop (D43).
   Then check that the board starts at the encoder's absolute angle: note `odrv0.axis0.encoder.pos_estimate`,
   turn the shaft about half a turn by hand with the board off, power it, and read again: the two must differ
   by about 0.5. If it reads about 0 after every start, the power-up rule cannot work: stop (D43).
4. The watchdog, last, then the check. Paste the watchdog stage (it saves and reboots), reconnect, and paste
   the check; every line must print `True`:

   ```sh
   uv run python firmware/xdrive_config.py NODE --commissioning --stage watchdog
   uv run python firmware/xdrive_config.py NODE --commissioning --stage check   # add --cs-pin <pin> if factory CS != 7
   ```

   If step 2 printed a factory `abs_spi_cs_gpio_pin` other than 7 (say `N`), pass `--cs-pin N` to `--stage check`
   as well so the check matches the board's encoder chip-select pin. A `False` is a setting that did not stick: fix it before the board goes on the robot. From here on the axis
   goes idle 0.1 s after the last frame addressed to it. Any later re-calibration needs
   `odrv0.axis0.config.enable_watchdog = False` first (save, reboot), then this step again.
5. Check on the bus that the board answers a `Get_Iq` (0x014) and an encoder estimates (0x009) remote frame and
   follows `Set_Input_Pos`. With the watchdog saved, the axis latches its watchdog error (0x800) about 1.6 s after
   every power-up with nothing addressed to it, and an axis with an error leaves closed loop. So send
   `Clear_Errors` (0x018), keep a frame addressed to the node going at least every 50 ms, then request closed loop
   and send the position. If it still doesn't follow, the CAN fix that CARA 2 used is needed (spec section 2), and
   dog1 has no source for it. Label the board with its node id.

**Current limit.** `current_lim` is `DRIVER_CURRENT_LIM_A` = **20.6 A**, the current the motor was tested to
(1.09 Nm, D33). Through the capstan (motor torque x 9.6 x 0.9 rope efficiency) that is **9.4 Nm at the joint**
by the vendor's test point, or **8.7 Nm** by the torque constant the driver is given (8.27 / 170 KV = 0.0486 Nm/A,
1.00 Nm at 20.6 A) until D39's bench test settles it. 9.4 Nm is the limit the simulator also uses (`JOINT_TORQUE_MAX`, D39). The spec's 12 Nm would need 26.2 A (vendor Kt
0.053) to 28.6 A (8.27/KV = 0.049): past the motor's listed maximum current, with 100-120 W of copper loss in a
130 g motor that has no airflow (D39). Measure torque against current on a sample motor (D33).

Never set it above the driver's own continuous rating (the manual in the box). Start commissioning at **half**
(10.3 A, 4.3 to 4.7 Nm at the joint): enough to stand (1.7 Nm), not enough for the trot's 7.1 Nm peaks, which
are 75% of 9.4 Nm and 82% of 8.7 Nm.

---

## 2. First power on the stand

Every power-up from here on follows the power-up rule (section 0): every joint
within +/-15 deg of the zero pose when the switch goes on.

1. Logic only (`docs/wiring.md` section 7). USB serial on the Teensy prints
   once a second: `dog1 self-test ok, mode idle, rejected targets 0, CAN
   frames dropped 0, CAN rx dropped 0, imu ok, range sensor ok, tof errors 0,
   tof bus clears 0, follow peak 0.000 rad node 0, fsr <FL> <FR> <BL> <BR>,
   usb dropped 0` (`firmware/src/usb_report.cpp`). A `FAILED` self-test or a
   missing sensor stops here. The TX dropped count climbs while no driver is on
   the bus: nothing acknowledges the frames.
2. Start the app (`README.md`), connect to the robot. Telemetry shows mode
   `idle`, fault `none`, self-test `ok`.
3. Connect the CAN bus and power the drivers. If any driver is silent the
   app shows the fault and its node id once you arm; fix wiring or the node
   id before going on. Reset the Teensy: `CAN frames dropped` and `CAN rx
   dropped` must both stay at 0, in Idle and armed, through ten cycles of arm,
   disarm, and a fault (pull one driver's CAN lead) then Clear, and across a
   **10-minute armed bench run on the stand with all 12 drivers on CAN3**
   confirming zero `driver_silent` faults and `CAN rx dropped 0` (D1E-16).
   `CAN frames dropped` counts TX frames refused because the FlexCAN3 controller
   is Bus-Off, `can_hw.cpp`'s 63-slot strict-FIFO transmit ring (feeding single
   TX mailbox `MB9`, 64 frames total, with `MB8` reserved `TX_INACTIVE` for NXP
   i.MX RT1062 erratum ERR005829) is full, or `main.cpp`'s 64-frame outbox is
   full; a frame that waits in the ring or outbox counts as sent. `CAN rx dropped` counts both SPSC RX ring-full
   drops and FlexCAN3 hardware RX FIFO overflows (`BUF7I`). If either count
   climbs, note how fast, and do not trot until it is fixed (the check's C7;
   Neon review 2026-12-02, M24; D1E-16).
4. Restart detection (D51), robot on its stand, disarmed. A driver whose
   heartbeats stop for a second or more has lost its turn, because a
   restarted driver sends none for 1.5 s. Three trials on one driver. After
   each the app must show `turn_lost` with its node and Clear must do
   nothing; then reset the Teensy in the zero pose before the next.
   - Unplug the driver's CAN lead for 2 s and plug it back. (It did not
     restart, but the Teensy cannot tell a gap this long from one that did.)
   - Switch the driver's power off for 2 s and on.
   - Unplug its CAN lead, switch its power off and on, wait 5 s, plug the
     lead back. (It now carries its watchdog error, 0x800, as a driver that
     ran on would.)

   If a trial does not show `turn_lost`, this build heartbeats sooner than
   1 s after a restart, or its watchdog is off: stop. After the last reset,
   arm once to check every joint holds still.
5. Every watchdog on the robot (D38). Arm on the stand, then unplug the CAN
   lead at the Teensy for 2 s: every joint must go limp at once (about
   0.1 s) and the app shows `driver_silent`. A joint that holds its pose has
   its watchdog off: stop, and redo section 1 step 4 on that board. Plug the
   lead back: the app shows fault `turn_lost` naming the first node heard and
   every joint reads `—` (the gap was over a second).
   Put the robot in the zero pose, reset the Teensy, and check every joint
   reads zero. A dash (`—`) means that driver has not been heard since the
   Teensy started (or has gone silent / lost its turn): fix it before going on.
6. Arming from a moved pose. Disarmed, move one leg by hand about 10 deg
   (inside the power-up rule's 15 deg), then arm: the leg must settle slowly
   from where it is, with no jerk toward where it was last held. The
   firmware sends every driver the measured pose before it asks for closed
   loop, and stock 0.5.1 also takes its own position on entering closed
   loop; a jerk means neither holds on this build: stop and disarm.
7. A driver that leaves closed loop (D38). Arm on the stand and leave it
   armed for 5 s: no fault (every driver reaches closed loop, state 8 in
   its heartbeat, within 0.2 s of arming). Then, over USB on one driver,
   `odrv0.axis0.requested_state = 1` (idle): the app must show
   `driver_idle` with that node within 0.2 s, and every joint goes limp.
   If arming alone shows `driver_idle`, this build is slower to enter
   closed loop or numbers its states differently: stop.

---

## 3. Joint zeros and directions (one leg at a time)

The zero pose (D5, D21): ab/ad with the leg plane vertical; both cranks
**44.38 deg** either side of straight down, which puts the knee pin
**245 mm** below the hip pitch axis.

With the drivers **idle** (limp), for each leg:

1. Set the leg in the zero pose by hand. Use a protractor on each crank, or
   check the knee pin height against the 245 mm. Ab/ad: level across the two
   hip axes, leg plane square to it.
2. Read the leg's three joint values in the app's telemetry panel (the
   **Joints (deg: ab/ad, A, B)** table: one row per leg, ab/ad, A, B in
   **degrees**). With the default calibration, **motor turns = value_deg x
   9.6 / 360** (if reading the raw JSON telemetry field `joints`, which is
   in radians in CAN node order, use **motor turns = value_rad x 9.6 /
   (2 pi)**). A dash (`—`) means that driver has not been heard since the
   Teensy started (or has gone silent / lost its turn: reset the Teensy in the
   zero pose after fixing it): fix it before going on. Record that as the joint's
   **zero_turns**.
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

Then, with the main switch off, unplug the IMU's lead, switch on and press
Arm: the app must show fault `imu_stale` and nothing moves. Plug it back,
reset the Teensy, and arm once to check it arms. Any arm that goes ahead with
the IMU unplugged: stop (D45).

Also run a **mid-run BNO086 reset recovery check** on the stand (drivers idle
or armed on stand, live telemetry running): momentarily ground the BNO086
`RST` line (Teensy pin 8, held pull-up-only / open-drain in `imu_hw.cpp` so
momentary grounding draws <= 0.5 mA with no push-pull contention) for ~10 ms
while the Teensy is running and confirm
that roll/pitch telemetry resumes automatically within ~0.3 s via the
firmware's non-blocking reset recovery (`kReenableGraceUs = 100 ms` in
`firmware/lib/sensors_hw/src/imu_hw.cpp`) without rebooting the Teensy or
blocking `loop()` (and if armed on the stand, confirm clean recovery or
`imu_stale` fault without tripping CAN watchdogs).

Also run a **post-confirmation BNO086 hang watchdog check** on the stand
(drivers idle, live telemetry running). If a confirmed GRV stream stops
delivering valid samples (whether `INT` stays HIGH, stays wedged LOW, or emits
only invalid/zero-norm packets), `firmware/lib/sensors_hw/src/imu_hw.cpp`
keeps `poll()` fail-closed (`imu_stale`, arming blocked) and pulses open-drain
`RST` after `kHangTimeoutUs = 500 ms` for up to `kMaxFastResetAttempts = 3`
fast tries before backing off to `kSlowRetryTimeoutUs = 2 s` until valid GRV
packets resume (unverified on physical BNO086 silicon — confirm on the bench):

1. With live telemetry running and drivers idle, hold BNO086 `RST` (Teensy
   pin 8, pull-up-only / open-drain, <= 0.5 mA) to `GND` for about **3 s**,
   then release.
2. Confirm the app shows **IMU stale** within about 0.05 s (`IMU_STALE_MS`)
   and refuses arming (`imu_stale`) while held.
3. After releasing `RST`, confirm roll/pitch telemetry resumes automatically
   within about **0.5 s** (and in any case within one slow back-off period,
   about **2.3 s**) without rebooting the Teensy or blocking `loop()`.
4. Optionally, to observe the firmware's open-drain `RST` pulse cadence on a
   scope or logic analyzer (pulses at about **0.50 s**, **1.01 s**, and
   **1.52 s** after the last valid sample, then about every **2.26 s**),
   unplug the IMU mid-run after boot instead of holding pin 8 to `GND` so
   pin 8 remains free to pull up.

---

## 5. Foot contact sensors

1. With the feet off the ground, read each foot's unloaded raw 12-bit ADC
   count directly from the Teensy's 1 Hz USB serial line, which prints
   `fsr <FL> <FR> <BL> <BR>` (followed by `usb dropped`,
   `firmware/src/usb_report.cpp`). Check that all four unloaded counts stay
   well under 400 and all four contact lights in the app stay **off**, and
   record each foot's unloaded **zero** (section 0: storing the zeros in
   firmware is still to do).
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
3. Cover the sensor or unplug it: obstacle stop must read **yes** (fail-safe)
   and stay **yes** for as long as it is covered, and **Range** shows `—`
   (firmware sends `range_mm = 0` once stale past `TOF_STALE_MS`, never freezing
   the last pre-fault distance). A covered sensor reports
   invalid ranges, which the firmware does not count as data; if it clears
   after half a second while still covered, stop. (If you unplugged the sensor's
   power, reboot the Teensy after re-plugging so `setup()` re-runs
   `VL53L1X::init()`, which is kept out of `loop()` because it can block up to
   100 ms.)
4. **Bright-ambient / dark-floor margin check (unmeasured hardware range, D24).**
   ST DS12385 Table 4's Short-mode 1.36 m dark / 1.35 m bright-ambient range
   was measured at a 100 ms timing budget, full 16 x 16 ROI, and an 88% white
   target; dog1's 33 ms budget and 8 x 8 ROI (1/4 SPAD area) aimed at a floor
   0.73–0.97 m away is unmeasured on hardware. Before walking outdoors or on
   low-reflectance surfaces, place the robot at nominal stance over each target
   floor material (including dark carpet, matte tile, or asphalt) in direct
   sunlight or under a bright IR/halogen source:
   - Watch 50 Hz telemetry `range_mm` (the app's **Range** readout) and the
     1 Hz USB serial line (`tof errors`, `tof bus clears`,
     `firmware/src/usb_report.cpp`) for at least **10 s**, confirming a stable
     ~733–965 mm ground slant return with no `range_mm == 0` (`—`) dropouts
     (the driver accepts only `RangeValid` / status 9 with `stream_count != 0`
     and zeroes `range_mm` otherwise).
   - Require **0 `range_mm == 0` dropouts**, **0 `tof errors`**, and
     **obstacle stop: no** for the full 10 s (any dropout > 200 ms fails closed
     and blocks forward walking).
   - If returns fail or drop out, increase `TOF_TIMING_BUDGET_US` (and
     `TOF_PERIOD_MS` by at least budget + 4 ms) or widen `TOF_ROI_SPADS`,
     re-check D24's flat-ground geometry, and update `TOF_RANGE_MAX_MM` in
     `cad/parameters.py` from the measured reliable range.
5. **Mid-run I2C bus-fault and bus-clear recovery checks (mirroring the IMU check in section 4).**
   - **Momentary external SDA short (PINLOW/PLTF reset + backoff):** With the
     robot running on the stand (drivers idle or armed on stand, live telemetry
     running, **obstacle stop: no**), momentarily short the VL53L1X `SDA` line
     (Teensy pin 18) to `GND` for ~10 ms while the Teensy is running. Because an
     idle-bus short looks like START then STOP to the slave (~98% of wall time),
     this checks the **PINLOW/PLTF -> `MCR_RST` -> 50/100 ms backoff** path
     rather than a stuck-low slave: confirm ranging resumes and **obstacle stop**
     returns to **no** within ~0.3 s without rebooting the Teensy or tripping
     CAN watchdogs, and on the 1 Hz USB serial line confirm `tof errors`
     increments (while `tof bus clears` stays unchanged unless the short landed
     during a slave-transmit bit).
   - **Mid-transaction desynced-slave 9-clock bus clear (real silicon sign-off):**
     To verify on real VL53L1X silicon that the bounded open-drain 9-clock clear
     (`firmware/lib/sensors_hw/src/tof_hw.cpp`) actually releases a slave holding
     `SDA` low and that `SCL` rises cleanly through the Qwiic board's external
     pull-ups within the 5 us half-period, trigger a mid-transaction slave desync
     (for example, resetting the Teensy or interrupting `SCL` mid-read with no
     STOP so the VL53L1X stalls on a 0 data bit) while capturing Teensy pin 18
     (`SDA`) and pin 19 (`SCL`) on a logic analyzer or oscilloscope. Confirm:
     (a) `tof bus clears` increments by 1 on the 1 Hz USB serial line, (b) the
     capture shows at most 9 open-drain `SCL` pulses stopping as soon as `SDA`
     rises HIGH followed by a clean START+STOP with `SCL` reaching HIGH inside
     the 5 us half-period, and (c) ranging and **obstacle stop: no** resume
     automatically without power-cycling the sensor.

---

## 7. Measure before printing (CAD estimates)

These values in `cad/parameters.py` are estimates. Measure the real parts,
update the parameters, then rerun `uv run python cad/export_all.py` and the
pytest suite before printing the affected parts:

| Parameter | Measure | Affects |
|---|---|---|
| `CAM_LENS_DEPTH`, `CAM_LENS_OFFSET_Z` | Camera Module 3 Wide: PCB face to lens front, lens centre to hole pattern (D8) | camera bracket |
| `BATTERY_ENVELOPE_X/Y/Z` | Kobalt pack plus Power Wheels adapter (D18, D29) | battery cradle |
| `MOTOR_*`, `MOTOR_SHAFT_FLAT_DEPTH`, `MOTOR_BEARING_SPACING_MM` | the bought motor: diameter, height, bolt circle, shaft diameter/D-flat depth, internal bearing type (685ZZ vs 695ZZ) and centre-to-centre spacing `s` (D6, D20, D36, D59); also the thread depth of its mount holes, which sets the motor screw length (`docs/assembly.md` section 4) | hip blocks, carriers, small drums |
| `PI4_SOC_FROM_HOLE_END`, `PI4_SOC_FROM_SIDE` | SoC centre on your Pi 4 (D2) | fan position in the e-box lid |

---

## 8. First steps on the floor

**Following-error margin (D45).** The 1 Hz USB serial line includes `follow
peak X rad node N` (followed by `, fsr <FL> <FR> <BL> <BR>, usb dropped M`,
`firmware/src/usb_report.cpp`): the largest counted error since the last arming
(a joint slower than 1 rad/s, or a faster one moving away from its target), against
the 0.15 rad fault limit. Read it after a loaded
stand-up, after 30 s of trot at 20% speed, and again at 50%. If it passes
0.12 rad at any of them (less than 0.03 rad of margin), stop and take the
figures to the owner before trotting faster: the limit and a current-based
stall check are the owner's call. The encoder is on the motor, so this
figure says nothing about rope slip: after each run, check each drive's tension
and the rope marks at its clamps (`docs/rope_routing.md`).

Follow the test order in `docs/safety.md` section 6: stand, then trot at 20%
speed with someone ready on the main switch. Watch `rejected targets` on the
Teensy's USB serial line (not shown in the app) and the joint readings; a leg
that keeps rejecting targets has a zero or direction wrong. `CAN frames
dropped` must still read 0 after each trot and after a disarm mid-trot: every
command frame waits in the Teensy's 64-frame outbox and goes out only as
`TxPacer`'s conservative 40-frame budget (`firmware/src/tx_pace.cpp`,
`flushOutbox` in `main.cpp`) has room for `can_hw`'s 64-frame strict-FIFO TX
path, so a count above 0 means the controller went Bus-Off, the 63-slot transmit
ring filled because the bus drained more slowly than the 5 frames/ms the model
assumes, or the 64-frame outbox overflowed. Stop and note the count and the
moment it climbed.
