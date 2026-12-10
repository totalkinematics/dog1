# dog1 safety

dog1 is an 8.9 kg robot with twelve 9.4 Nm joints, a 24 V lithium-ion pack
that can deliver 600 W bursts, and rope drives that pinch. Read this guide
before the first power-up, and again before the first walk. The design
reasons are in `docs/decisions.md` (D2, D19, D22-D25, D29, D31).

---

## 1. Hazards

| Hazard | Where | What to do |
|---|---|---|
| Pinch and crush | Capstan drums (rope running onto a drum), the 5-bar cranks and distal links closing, the knee | Keep fingers out of the leg and drum area whenever the drivers are enabled. Work on the legs only with the main switch off. |
| Sudden motion | Any joint, up to 9.4 Nm and 15 rad/s at the joint | Arm only with the robot on its stand or with clear space around it. |
| Falling robot | Power loss or Idle: the drivers go limp and the legs fold | Test on the stand. Cutting power to a standing robot drops it. |
| Battery | Kobalt 24 V 4 Ah Li-ion pack (KB 424-03, D35) | See section 4. |
| Rope failure | 1 mm Dyneema under tension; a snapped rope lets a leg go slack | Wear eye protection when tensioning; inspect ropes before each session (`docs/rope_routing.md`). |
| Heat | Pi 4 under camera load; motors and XDrives after long trots | Keep the fan gap under the battery cradle clear; let motors cool before handling. |

---

## 2. Ways to stop the robot

In order of preference:

1. **Disarm in the app** (Disarm button, Esc key from any focus, or gamepad B; each sends enable off at once). The firmware
   goes to Idle and the drivers go limp. The robot sits or falls, so do this
   on the stand or when it is standing low.
2. **Stop sending commands** (close the app, lose Wi-Fi, pull the Pi's
   power). After **300 ms** without a valid command the firmware goes to
   **Holding**: the drivers stay in closed loop and hold the last targets, and
   the gait stops. A returning link does **not** restart motion; command
   silence of 300 ms or more in either `Idle` or `Holding` re-latches the
   firmware's rising-edge guards so a lone returning `enable: true` or
   `resume: true` frame is ignored, and the operator must send a fresh
   `false -> true` edge within 300 ms — pressing **Arm** to send a rising
   `resume` edge (leaving `Holding` directly without dropping to limp `Idle`)
   or pressing **Disarm** to drop to `Idle` (D22).
3. **Main switch** (the XT90-S loop key after the 40 A fuse, D42). Pull the
   key straight up with one hand: it removes all power. Its fixed half is
   tied to the cradle's +X wall (D53). The ties hold by friction, so the
   one-handed pull counts only once the tie test in `docs/wiring.md` section
   7 step 4 has passed; if a tie has slipped since, hold the fixed half with
   the other hand. This is the hard stop, and the only one that does not
   depend on the Teensy firmware or the drivers' own watchdog.
4. **Pull the battery** off its adapter if the switch can't be reached.

The firmware also e-stops every driver on its own when a driver stops
reporting for **200 ms** or reports an axis error, or, while armed, reports
itself out of closed loop (`driver_idle`), or when an arm request finds one
so (Fault; the app shows the node). The e-stop repeats every 100 ms
and stays latched until an operator presses Clear fault with all 12 drivers
answering. The firmware then clears the drivers' errors and goes to Idle for
at least one control tick, so an Arm sent together with the Clear does not arm.
Arming then waits for every driver's first heartbeat after the clear, which
must be error-free (D38).

**Each driver also stops on its own.** Its watchdog drops it to idle (limp)
**0.1 s** after the last CAN frame addressed to it (D38). A hung or reset
Teensy, a cut CAN pair or an unplugged CAN lead therefore leaves no joint
powered: the robot sits or falls.

**There is no wireless hardware e-stop.** The RC kit in the spec was dropped
(D20); every remote stop goes through the Pi and the Teensy. Keep the main
switch within reach during every test.

---

## 3. What the firmware limits, and what it does not

**It limits:**

- **Joint poses (per-leg).** Every target, from the gait or from the joint
  sliders, passes the per-leg joint guard (`jointPoseAllowed`): the per-joint
  ranges, the coupled 5-bar limits (D12) and the toward-centre limit (D19). A
  pose outside them is rejected and the leg holds its last allowed target. This
  clears the torso, battery cradle, and same-side front/rear legs in every
  allowed pose, and keeps contralateral left/right legs 64.66 mm apart
  (including the 4.5 mm inboard protrusion of the 6 x 30 mm knee dowel pins)
  across the full **Stand** and **Trot** gait workspace (`cad/build_battery.py`).
- **Joint speed.** Targets move at no more than **15 rad/s** at the joint.
- **Arming.** The legs start from where they are and move to their first
  target at no more than **1 rad/s**; the gait waits until every leg is
  there. The same holds back from Holding. A leg resting far outside its
  limits (folded under, crossed) cannot arm, but only once the drivers have
  counted since the Teensy started: at a start every joint reads within
  18.75 deg of its zero, so a leg folded then is not seen (the power-up rule,
  section 5). The app shows fault `pose` and the leg's ab/ad node. Move it
  back by hand, clear the fault and arm again (D44).
- **Falls and jams.** Body tilt (3D inclination from upright,
  `arccos(cos(roll) * cos(pitch))`, e.g. 33 deg roll + 33 deg pitch ≈ 45.3 deg)
  past **45 deg** for **200 ms**, or a
  joint **0.15 rad** from its target for **100 ms** in all within a second
  while slower than 1 rad/s or moving away from its target (a jammed rope, a
  hard stop, a stalled motor, a reversed motor, a falling limp leg, or a
  runaway joint — not a slipping or broken rope or small-drum hub slip,
  since the encoder is on the motor; see below — also mid-trot), or a
  joint whose reading is not a number, enters Fault and e-stops every driver: the app shows
  fault `tilt`, or `following` with the node (D45). A stumble shorter than
  that does not. A joint stuck where the gait's target never leaves it by
  0.15 rad (a few points of a slow trot's cycle) is not caught.
- **Torque.** The XDrive current limits set the joint torque; configure them
  for no more than **20.6 A**: 9.4 Nm at the joint by the motor's tested
  torque, 8.7 Nm by its torque constant (`docs/calibration.md`, D39).
- **Forward motion near obstacles.** The range sensor blocks forward walking
  while something is closer than the flat-ground return minus 100 mm, and for
  **500 ms** after it clears. It also blocks forward walking if the sensor is
  missing, or its last valid reading is older than 200 ms: a covered or
  blinded sensor that reports only invalid ranges blocks too.

**It does not:**

- **See everything.** The obstacle stop sees only a narrow cone ahead
  (about +/-6.75 deg, D24). It does not see sideways, backward, low
  objects close to the feet, glass, or thin legs of furniture, and backing and
  turning are never blocked. It is a convenience, not a safety system.
- **Prevent contralateral left-right leg collisions in Joint mode.** The joint
  guard (`jointPoseAllowed`) checks each leg independently. In **Joint** slider
  mode, commanding both left and right legs (`FL` + `FR` or `BL` + `BR`) inward
  past **-23.58 deg** ab/ad at extended pitch (**-28.56 deg** even at zero
  pitch) drives their contralateral 6 x 30 mm knee dowel pins, front distal
  links (and feet at extended pitch) across the sagittal midline (`y = 0`) into
  each other. `Stand` and `Trot` IK keep 64.66 mm contralateral clearance
  across the full gait + CoM-shift workspace (measured to the 4.5 mm proud
  6 x 30 mm knee dowel pins), so keep at least one side outward of -23 deg when
  using Joint sliders. Note also that `sim/model.py` disables leg-to-leg contact,
  so the simulator lets contralateral legs pass through each other silently.
- **Detect people.** Nothing on the robot detects a hand in a leg.
- **Survive bad calibration.** The limits are only as good as the joint zeros,
  and the zeros only hold if the power-up pose was kept (section 5). An
  uncalibrated joint, or one started more than 18.75 deg from its zero, can
  be commanded through the crank spread or into the body.
- **Notice a snapped rope.** The encoders are on the motors; a motor whose
  rope broke follows its target with no load, and nothing reads the joint.
- **Time out Holding.** With the link lost the robot holds its stance until
  the pack runs down (D22). Until node 1 answers `Get_Vbus`, the app shows
  Battery **unknown (no voltage reading)** (never "ok"); once seen, it shows
  **Battery LOW** below 20.4 V (3.4 V a cell) or after 2 s without a Vbus reply
  (D45); nothing on the robot acts on it.
- **Walk without the IMU.** The tilt fault reads the IMU, so with its data
  stale or the IMU missing (the self-test line says `imu missing`, the app
  "IMU stale") an arm request enters Fault `imu_stale`, and an armed robot
  whose IMU data stays stale for 200 ms does too and goes limp. A body already
  tipped past 45 deg refuses the arm with `tilt` (D45). If a confirmed stream
  silently stops mid-run, `firmware/lib/sensors_hw/src/imu_hw.cpp` runs a
  non-blocking hang watchdog (500 ms timeout, 3 fast open-drain `RST` tries,
  then a 2 s slow back-off) while keeping the IMU reported stale and arming
  blocked until valid GRV samples resume (`docs/calibration.md` section 4).
- **Protect against every firmware fault.** A Teensy that stops talking to the
  drivers lets them go limp within 0.1 s (D38). A Teensy that hangs while it
  still sends frames is not caught. Use the main switch.

**The simulator differs.** In `sim/sim_server.py`, Idle and Fault hold the
last pose instead of going limp (D31). Do not take the simulator's behaviour
as what the robot does when disarmed.

---

## 4. Battery

- Charge only with the Kobalt charger, off the robot, on a non-flammable
  surface, and never unattended.
- Do not use a pack that is swollen, dented, wet, hot or that was dropped
  hard. Recycle it.
- The 40 A blade fuse is required to sit within 150 mm of the adapter on 12 AWG
  wire, **but as currently drawn in CAD (`cad/build_battery.py:fuse_lead_mm()`)
  the unfused positive lead runs 173.5 mm (~174 mm), which exceeds the 150 mm
  rule; fuse placement is still open (D53) and `battery_cradle` is HELD.**
  Measure the unfused run on the parts you have before fitting the pack, and do
  not fit the pack if more than 150 mm of unfused lead sits upstream of the fuse
  (`docs/wiring.md` section 1 and section 7 step 4). Replace the fuse with the
  same rating only (40 A, 32 V d.c. or more); never bridge it. Several joints
  held at their current limit at once can blow it
  (`docs/wiring.md` section 1). It protects the 12 AWG trunk only: a fault
  of 25 to 40 A on a 16 AWG drop or a buck feed never opens it, one of 54 A
  may run for ten minutes, which is a third over the about 41 A taken for
  the 12 AWG trunk (unconfirmed for the wire bought, D52), and no branch fuses are fitted yet. Look over the drops, the buck feeds and
  the e-box walls for heat marks after each of the first powered sessions.
- Remove the pack for storage and transport. Store it part-charged, cool and
  dry.
- Keep the adapter lead strain-relieved where it drops through the e-box lid
  (D29), so the robot falling cannot pull it out of the fuse holder.

---

## 5. Working on the robot

- **Main switch off** before touching ropes, drums, links or wiring.
- **Power-up pose.** Switch on, and reflash or reset the Teensy, only with
  every joint within +/-15 deg of the zero pose (the robot resting on a stand
  at standing height, feet on the floor under the hips). The joint encoders
  know their angle within 37.5 deg at the joint; a joint started further out
  reads a whole turn wrong, and the joint limits then protect nothing
  (`docs/calibration.md` section 0, D43). A driver that restarts while the
  Teensy runs (a loose power lead, a brown-out), or whose heartbeats stop for
  a second or more (a CAN lead reseated: the Teensy cannot tell that from a
  restart), has lost its turn: the app shows fault `turn_lost` with its node
  and Clear does nothing. Put the robot
  on its stand in the zero pose and reset the Teensy (D51).
- **Tensioning ropes** (`docs/rope_routing.md`): motors unpowered, eye
  protection on, hands clear of the line the rope would whip along.
- **Calibration** (`docs/calibration.md`): robot on its stand, legs free to
  swing, nothing within leg reach.
- **Flashing the Teensy** resets it; each driver goes limp 0.1 s after the
  Teensy's last frame (D38). Flash with the robot on its stand.
- **Bench supply:** current-limit it (1 A) for first power of the bucks and
  the logic.

---

## 6. Test order

Do not skip a step. Each one has its own checks in `docs/calibration.md`.

1. Logic only: bucks on a current-limited bench supply, Teensy and Pi powered,
   motors disconnected. Check the self-test line on USB serial and telemetry
   in the app.
2. Each driver alone on the bench: node id, encoder, direction.
3. All drivers on CAN, robot **on its stand**, legs free: arm, check that
   commands stop within 300 ms of closing the app (mode Holding), disarm.
   Arm again and unplug the CAN lead at the Teensy: every joint must go limp
   at once, or a driver's watchdog is off (`docs/calibration.md` section 2).
4. Joint mode on the stand: move one joint at a time with the sliders.
5. Stand mode on the stand, then on the floor with someone holding the
   handle.
6. Trot on the floor at 20% speed in a clear area, main switch in reach.
7. Raise the speed in steps only after the previous step was boring.

---

## 7. Children and pets

Keep them out of the test area whenever the battery is connected. The legs
can trap a finger or a paw faster than anyone can react.
