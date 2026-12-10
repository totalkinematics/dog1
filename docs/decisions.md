# dog1 design decisions

The spec (`docs/spec.md`) is the baseline. This file records every choice the
spec leaves open, every place where the spec contradicts itself, and every
owner change made after the spec was written. Numbers live in
`cad/parameters.py`; this file explains them.

---

## D1. Spec BOM arithmetic

The spec's section 4.2 table has two arithmetic errors:

| Item | Spec says | Arithmetic gives |
|---|---|---|
| Squash balls, 4 x $5.00 | $19.99 | $20.00 |
| Table total | $1,478.95 | $1,477.95 (sum of the listed extended prices) |

`bom/bom.csv` does not copy the spec table. It lists real stocked parts with
their own prices and links, and `bom/total.py` sums the CSV. The acceptance
check runs on that computed total, never on a number typed by hand.

The spec layout names the file `bom/dog1_bom.csv`. The task names it
`bom/bom.csv`. The task wins.

---

## D2. Companion computer: Raspberry Pi 4 Model B (owner change, 2026-11-18)

**Change.** The owner already has a Raspberry Pi 4 Model B, and it replaces the
spec's Raspberry Pi Zero 2 W as the camera and companion computer. Nothing else
in the spec changes.

**The owned board** (confirmed by the owner):

| Property | Value |
|---|---|
| Model | Raspberry Pi 4 Model B, 2019 (board revision 1.1) |
| RAM | 4 GB |
| Radios | Wi-Fi and Bluetooth |
| Storage | 64 GB microSD |

Before the RAM size was known, the design targeted the smallest variant,
2 GB. That target stays as the streamer's budget: peak resident memory of
**512 MB or less** (`PI4_STREAMER_RSS_LIMIT_MB`). It fits a 2 GB board and
leaves wide headroom on the owned 4 GB board.

**BOM.** The Pi 4 is listed at **0.00 with the note `owned`**. The Pi Zero 2 W
line ($15.00) is removed. To keep the budget check honest, the CSV also carries
the replacement price of the owned board (Pi 4 Model B 4 GB, $55.00 list). The
check passes only if **both** totals are within the budget ($1,500 in the spec, $2,200 since D34): the
as-bought total (Pi 4 at 0.00) and the total with the Pi 4 at its replacement
price. The parts the swap adds are bought parts, and they count at full price:
the dedicated 5 V buck, the heatsink and fan, and the USB-C power lead.

**Camera link.** The Camera Module 3 Wide connects to the Pi 4's standard
15-pin, 1 mm-pitch CSI port. The Pi Zero 2 W needed a 22-pin adapter cable, and
that cable is no longer needed. The camera ships with a standard 15-to-15 pin
flex cable. If the e-box-to-head routing needs more length, a 300 mm standard
cable replaces it.

**Power.** The Pi 4 is planned at **6 W under camera load**: the Pi 4 and the
Camera Module 3, streaming 720p30 through the hardware H.264 encoder.

- **Dedicated 5 V supply.** The Pi 4 gets its own 24 V to 5.1 V buck, rated for
  **at least 3 A continuous** (a 5 A-class module is used for margin). The
  spec's single LM2596 is rated 3 A peak but holds only about 2 A continuous
  without a heatsink, so it cannot carry the Pi 4 as well as the other loads.
  The LM2596 now feeds only the Teensy 4.1 and, through the Teensy's 3.3 V
  regulator, the IMU, the ToF sensor and the CAN transceiver.
- **Revision 1.1 USB-C fault.** 2019 boards share one CC resistor across both
  CC pins. An e-marked ("smart") USB-C cable then reads the Pi as an audio
  accessory and supplies no power. The buck therefore feeds the Pi through a
  **plain, non-e-marked USB-C lead**. This keeps the board's input protection
  in circuit. The fallback is 5.1 V into GPIO header pins 2 or 4 (5 V) and
  pin 6 (GND). That path bypasses the USB-C input protection, so it needs an
  inline 3 A fuse at the buck output.
- **Grounds.** Both buck outputs share ground with the Teensy, which the UART
  link needs.

Updated budget (spec section 4.5, same convention: load power, before
converter losses):

| Item | Spec (Pi Zero 2 W) | dog1 (Pi 4) |
|---|---|---|
| Teensy 4.1 | 0.6 W | 0.6 W |
| SBC + Camera Module 3 | 2.5 W | **6.0 W** |
| IMU + ToF | 0.2 W | 0.2 W |
| 12x XDrive logic | 11.5 W | 11.5 W |
| **Logic total** | 14.8 W | **18.3 W** |
| 12 motors trotting | 69.6 W | 69.6 W |
| **Nominal trotting** | 84.4 W | **87.9 W** |
| Peak burst (<1 s) | 600 W | about 600 W (change is negligible) |
| Battery energy | 72.0 Wh | 72.0 Wh |
| **Runtime, continuous trot** | 0.85 h (51 min) | **0.82 h (49 min)** |
| **Runtime, mixed duty** | about 1.3 h (55.4 W average) | **about 1.22 h** (58.9 W average) |

At about 90% buck efficiency the 5 V loads draw about 0.8 W more from the
battery, which costs about 1 min more of continuous-trot runtime. The spec
ignored converter losses, so the table does too.

**Mass.** The Pi 4 weighs 46 g against the Zero 2 W's 16 g. Adding the
heatsink, the 30 mm fan, the second buck and the USB-C lead gives 86 g in the
e-box, **+70 g** over the spec (`MASS_SBC_PACKAGE` in `cad/parameters.py`).
The simulator uses this mass.

**CAD mount.** The board is 85 x 56 mm, with four M2.5 holes on a 58 x 49 mm
pattern, 3.5 mm in from the board edges at the end away from the USB and
Ethernet ports. It lies flat in the top e-box, long axis along X, ports facing
aft.

- **Under the board.** M2.5 heat-set inserts on 8 mm standoffs leave an air gap
  under it.
- **Through-flow.** Intake slots in the e-box floor and side walls feed a 30 mm
  5 V fan in the lid directly above the SoC, which exhausts upward, plus
  outlet slots at the aft end beside the port cutout.
- **Heatsink.** The SoC gets a passive heatsink.

The Pi 4 throttles at 80-85 C, and a closed printed box would reach that while
encoding.

**Wiring.**

- **UART.** The Pi 4 has spare PL011 UARTs. `dtoverlay=uart3` puts one on
  GPIO4 (TXD, header pin 7) and GPIO5 (RXD, header pin 29). GPIO4 goes to Teensy
  Serial1 RX1 (pin 0), GPIO5 to TX1 (pin 1), plus a ground. Both sides use
  3.3 V logic, so no level shifter is needed. The streamer finds the port by
  its device-tree alias rather than a fixed `/dev/ttyAMA*` number.
- **Bluetooth stays on.** The primary PL011 on GPIO14/15 keeps serving
  Bluetooth, so a Bluetooth gamepad can pair with the Pi. Wi-Fi carries the
  camera stream and app traffic.
- **Fallback.** `dtoverlay=disable-bt` frees GPIO14/15 (pins 8, 10) for the
  link instead, at the cost of Bluetooth. The firmware runs the Pi–Teensy link
  on `Serial1` (UART) only; the Teensy's micro-USB carries the 1 Hz debug text
  report only (no USB link fallback is implemented).

**Camera software target.**

- **OS.** Raspberry Pi OS Bookworm Lite, 64-bit (arm64), on the 64 GB microSD.
- **Stack.** `picamera2` / libcamera, the Pi 4's hardware H.264 encoder (V4L2
  M2M), 1280x720 at 30 fps, served to the app over WebSocket with an MJPEG
  fallback.
- **Memory plan.** The streamer keeps few buffers and does no software encoding
  at 720p. It must stay under the 512 MB budget above.
- **Memory test.** A pytest check runs the streamer against a synthetic frame
  source on the Mac and asserts its peak memory is within that budget. Running
  on the real Pi 4 cannot be tested here, and the README says so.

---

## D3. Materials

The spec's section 4.1 choice stands.

- **PETG, or PET-CF where printed, rope-loaded parts:** the capstan small
  drums, the large drums, the motor mounts and the 5-bar links. These resist
  creep under rope tension.
- **PLA+:** the chassis core, the e-box and covers.
- **TPU 95A:** the FSR pad cups only. The squash balls are the feet.

---

## D4. ToF sensor height

The spec gives `TOF_MOUNT_Z = 30.0` as 'height above ground'. At the nominal
300 mm standing height, the chassis floor is 245 mm above the ground. A sensor
30 mm above the ground at X = 200 mm would need a bracket hanging 215 mm
through the front legs' swing volume. That bracket would clash with the legs,
and it would see only the ground right in front of it.

dog1 reads the value as **30 mm above the torso reference plane**, the same
frame as `CAM_MOUNT_Z`, on the front bumper, pitched **20 deg down**. At
nominal height:

- the beam centre meets the ground about 0.9 m ahead;
- the lower edge of the 27 deg FOV meets the ground about 0.5 m ahead.

The obstacle stop therefore sees obstacles from shin height upward with time
to stop.

---

## D5. Leg geometry

- **5-bar layout.** The 5-bar is symmetric and coaxial. Both cranks are length
  c = 120 mm and both distal links are d = 180 mm. Both cranks turn on the hip
  pitch axis, driven by joint A (front crank) and joint B (rear crank), each
  through its own 9.6:1 capstan.
- **Ab/ad.** Ab/ad turns the whole 5-bar plane about the X axis, offset
  e = 45 mm laterally from the plane.
- **Zero pose.** Both cranks sit symmetric about straight down, with the knee
  pin 245 mm below the hip pitch axis (`LEG_ZERO_REACH`). From there, +/- 60 deg
  on each crank covers stance height and stride.
- **Mirroring.** The left legs (FL, BL) and the right legs (FR, BR) are mirror
  images across the sagittal plane, generated from one script. Front and back
  on the same side are identical. This removes the CARA 2.0 identical-leg
  veering bias.

---

## D6. Actuator

The spec allows a Sunnysky V5208 130KV or a FlashHobby D5010 150KV class
pancake motor at about $24.50. The CAD is built around a 58 mm diameter x
30 mm envelope with a 4x M3 mount on a 25 mm bolt circle and a 5 mm shaft
(`MOTOR_*` in `cad/parameters.py`). The exact stocked part and link are fixed in the BOM step and recorded here.

**Superseded by D33.** Neither named motor exists as specified; dog1 uses the MAD 5008 EEE V2.0 at 170 KV.

---

## D7. Leg parts and foot mount

**Pin plan.** Each crank carries an MR106 (6x10x3) bearing at its elbow, and
each distal link has a 6 mm pin pressed in at its elbow. At the knee the front
distal link carries the bearing and the rear distal link takes the pressed pin.

**Crank hub.** The crank hub (56 mm) bolts face to face onto the large drum hub
(also 56 mm) with 3x M3 into heat-set inserts on a 46 mm circle
(`CRANK_BOLT_CIRCLE_D`). The bolts sit half a pitch off the crank arm (60, 180
and 300 deg from it), so none lands under the arm. The drum carries the 6704 hip
bearings, so the crank bore only clears the 20 mm hip shaft. The rope end
blocks are as wide as the drum rim (9 mm), so nothing stands proud of the face
the crank seats on.

**Foot position.** The spec puts the squash ball centre m = 25 mm from the knee
pin. The ball's radius is 20 mm, so a ball in the link plane would swallow the
knee boss (radius 8 mm) and rub the front distal link. dog1 keeps m = 25 mm,
at phi = 15 deg, in the link plane, and moves the ball outboard:

- **Mount.** The rear distal link has a 32 mm spigot on its outboard face. A
  TPU cup sits on the spigot, and the ball is clamped against the cup by two
  M3 bolts through its shell, with washers inside the ball.
- **Offset.** The ball centre sits `FOOT_LATERAL_OFFSET` = 34 mm outboard of
  the rear distal link mid-plane. The firmware IK and the simulator use this
  offset.

**Foot contact sensor.** The FSR402 sits in a central pocket on the cup's ball
face, under the ball's crown. The bolts pass beside it, so none pierces the
pad. The bolt clamp preloads the pad. Nylock nuts hold the preload, and the
calibration records the unloaded reading as zero. The FSR tail leaves through
a slot in the cup and runs in a groove on the link's inboard face.

**Mirrored parts.** The rear distal link is chiral: its spigot is outboard,
and its nut traps and wire groove are inboard. The right part is the left part
mirrored through the link plane by the same script. The crank, the front
distal link and the cup are symmetric, so one part serves both sides.

**Bed fit.** The rear distal link is about 228 mm long. It fits the
220 x 220 mm bed laid diagonally. The bed-fit check therefore allows in-plane
rotation.

---

## D8. Chassis core and perception brackets

**Split core.** The 320 x 100 x 110 mm core is split at x = 0 into two 160 mm
halves so each fits the bed. Each half prints standing on its splice face, so
the floor, walls and top lips print without overhangs. Six M4 bolts pass
through the two 5 mm splice walls. A 60 x 60 mm opening in the splice walls
passes the harness.

**Lips and end walls.** Inward lips (12 x 8 mm) along the top of both side
walls take M3 heat-set inserts for the e-box (x = +/-80 mm) and the camera
bracket. The 8 mm end walls take 4x M4 for each hip block and, at the front,
2x M3 inserts for the ToF bracket.

**IMU position.** The spec gives no IMU position. x = 0 would put the board on
the splice wall, so it sits 22.7 mm forward of centre on the front half floor,
on 6 mm standoffs with M3 inserts. At 1 rad/s yaw the lever arm adds about
0.02 m/s^2 of centripetal acceleration, which the firmware ignores.

**Camera bracket.** It screws to the front half's lips between x = 110 and
160 mm, and a neck carries a plate pitched 15 deg down. The camera board sits on
the plate's front face on 3 mm M2 standoffs, so the lens lands on the spec
point (195, 0, 65). Two values are estimates and must be measured on the
camera before printing: the lens depth above the PCB (`CAM_LENS_DEPTH`) and the
lens offset from the hole pattern (`CAM_LENS_OFFSET_Z`). An error of 1-2 mm
moves the image slightly; it does not change the fit.

**ToF bracket.** It bolts to the front end wall, and an arm carries a plate
pitched 20 deg down with the sensor board on its front face, at the D4 position
(200, 0, 30). The builder checks the ground hits from D4: beam centre about
0.9 m ahead, FOV lower edge about 0.5 m ahead.

**Battery.** The battery cradle is placed in the hip block step.

---

## D9. Hip layout

The spec gives e = 45 mm as "hip offset to link plane", but it doesn't say
where the ab/ad axis sits. The hip pitch axis is at x = +/-190 mm, and the large
pitch drum (rim radius 69.7 mm) reaches back to x = 120 mm, 40 mm over the
chassis core, which ends at x = 160 mm. Two readings were swept through ab/ad
+/-30 deg:

| Layout | Ab/ad axis | Pitch drum inner face | Result |
|---|---|---|---|
| A | y = 45 (e from the centreline) | y = 50 | Drum enters the core over x = 120-160 |
| B | y = 90 (spec hip-to-hip half-width) | y = 100 | Drum's closest point over the core is y = 68.5, 18.5 mm clear of the side wall (y = 50) |

**Choice: layout B.**

- **Ab/ad axis.** It runs along X at y = +/-90 mm (`ABAD_AXIS_Y`), which matches
  `BODY_WIDTH`, and z = -35 mm. It turns in 6801 bearings in a hip block bolted
  to the core end wall.
- **Link plane.** The 5-bar plane sits e = 45 mm outboard, at y = +/-135 mm
  (`LINK_PLANE_Y`).
- **Pitch drums.** The coaxial pitch drums sit between y = 100 and the link plane.
- **Clearance check.** The clash check keeps at least 10 mm between the pitch
  drum sweep and the core (`HIP_SWEEP_CLEARANCE_MIN`).

**Consequence.** With the D7 outboard foot, the feet sit about y = +/-169 mm at
zero ab/ad, a track of about 338 mm. The overall width is about 378 mm, about
25 mm wider than CARA 2.0's 353 mm. This follows from the spec's 180 mm hip
width plus e. A narrower stance would mean changing `BODY_WIDTH` or e in the
spec. It is not changed here.

---

## D10. Hip block, ab/ad motors and capstan centre distance

**Ab/ad envelope (amends D9).** Everything around the ab/ad axis that does not
turn with the pitch joints (the bearing bosses, and later the carrier hub)
stays within 16 mm of the axis (`ABAD_ENVELOPE_R`). The pitch drums start
18 mm from the axis, so their inner face moves from y = 100 to **y = 108**
(`PITCH_DRUM_INNER_Y`). Rotating about the ab/ad axis keeps each point's
distance from it, so no pitch drum can reach the envelope at any ab/ad or
pitch angle. With D9's y = 100, a 6801 boss reached y = 105 and hit the drum
hub. Moving the drums outboard also adds clearance to the core, and
`cad/build_hip.py` reruns the D9 sweep and reports it.

**Hip block.** One printed PETG block per end bolts to the core end wall with
the D8 4x M4. The rear block is the same part turned 180 deg about Z.

- **Bosses.** Each ab/ad shaft runs in two 6801 bearings, one seated at each
  end of a 24 mm boss of 15 mm radius.
- **Arms.** A web joins each boss to the end plate from the inboard side,
  which the pitch drums never sweep.
- **ToF notch.** A notch clears the ToF bracket flange. It is unused on the
  rear block.

The builder checks the block with a boolean sweep. It intersects the block
with a cylinder that covers everything turning about the pitch axis (rim
radius + 2 mm, from y = 108 out to the link plane) at 13 ab/ad angles across
+/-30 deg, on both sides. It also checks the block against the core, the ToF
bracket and the camera bracket.

**Ab/ad motors.** Each ab/ad motor is fixed to the hip block, one capstan
centre distance from its axis at 225 deg (inboard and down), with its shaft
along +X.

- **Position.** That puts the motor body below the core floor. The left and
  right motors sit about 7.5 mm apart.
- **Drive.** The small drum sits in the ab/ad rope plane, just ahead of the
  boss at x = 185-194.
- **Ab/ad large drum.** It turns with the leg carrier and needs a hub that fits
  the 16 mm envelope and only a 90 deg sector (+/-30 deg ROM plus anchor lands).
  It is a separate part, built in the carrier step.

**Capstan centre distance (fix).** The centre distance was the sum of the two
rope radii, 76.85 mm. That put the small drum's flanges (radius 10.25 mm)
3.1 mm into the large drum rim, which is 9 mm thick, between flanges only
6.5 mm apart. It is now rim radius + flange radius + 1 mm = **80.95 mm**
(`CAPSTAN_CENTRE_DIST`). The 9.6:1 ratio depends only on the two rope
diameters and is unchanged.

**Link plane.** Resolved in D11. The drum face is no longer fixed at y = 108.
It is derived from the pitch stack, and it must stay at or outboard of
y = 108 (`PITCH_DRUM_MIN_Y`).

---

## D11. Pitch stack

The 5-bar is centred on the spec link plane, y = 135 mm (e = 45 mm from the
ab/ad axis). The parts are stacked along the pitch axis like this (left leg,
mm; the right leg is mirrored):

| y | Part |
|---|---|
| 108.5-117.5 | Drum A (inner), drives joint A |
| 117.5-125.5 | Crank A (front), bolted face to face onto drum A |
| 126.5-135.5 | Drum B (outer), drives joint B |
| 127.0-135.0 | Front distal link, in drum B's plane but always outside its rim radius |
| 135.5-143.5 | Crank B (rear), bolted face to face onto drum B |
| 144.5-152.5 | Rear distal link, foot spigot on its outboard face |

- **Why this order.** The rear distal link carries the D7 outboard foot, so it
  must be outermost. Its crank (B) therefore takes the outer drum.
- **Derived, not typed.** `cad/parameters.py` computes every plane from
  `LINK_PLANE_Y`. Drum A lands at y = 108.5, 0.5 mm outboard of the D10
  minimum. `cad/build_hip.py` checks that minimum.
- **Gaps.** Facing parts on different joints are 1.0-1.5 mm apart.
- **Knee.** The pin is pressed into the rear distal link and runs in the front
  distal link's MR106. A 9.5 mm spacer (`KNEE_SPACER_L`) fills the gap
  between the two links, where crank B's plane passes. Crank B's elbow boss
  (outer radius 128 mm) never reaches the knee, which stays well beyond it in
  the gait workspace. The clash check sweeps this.
- **Front distal link vs drum B.** The two share a plane. The drum is a sector
  centred on crank B's arm, and the link's closest approach to the pitch axis
  stays outside the rim except at extreme crank spread on the far side of
  crank A, where drum B is not. The carrier step's clash sweep checks this.

**Consequence (supersedes D9's track figure).** The foot centre sits at
y = +/-182.5 mm (`FOOT_CENTRE_Y`), 92.5 mm outboard of the ab/ad axis
(`FOOT_ABAD_OFFSET`, used by the IK and the simulator). The foot track is
about 365 mm and the overall width about 405 mm. CARA 2.0 is 353 mm wide. This
follows from the spec's 180 mm hip width, e = 45 mm and the outboard foot.
Narrowing it would mean changing spec values (`BODY_WIDTH` or e), so it is
left for the owner to decide.

---

## D12. Coupled 5-bar limits and pitch motor placement

**Coupled joint limits.** The spec's +/-60 deg per joint (section 4.3) treats
joints A and B as independent. On a coaxial 5-bar that range includes poses
the leg must never take:

- crossed cranks (the front crank behind the rear one);
- the singular, fully extended leg;
- the foot above the hip.

Those poses sweep the links through almost every angle around the pitch axis.
They leave only 172-188 deg (straight up) free, where no pitch motor fits.
dog1 keeps the spec's per-joint limits and adds two coupled limits. Crank
angles are measured from straight down, positive forward:

| Limit | Value | Parameter |
|---|---|---|
| Per joint | +/-60 deg (spec, unchanged) | `JOINT_A_RANGE_DEG`, `JOINT_B_RANGE_DEG` |
| Crank spread, front minus rear | 20-140 deg | `JOINT_SPREAD_MIN_DEG`, `JOINT_SPREAD_MAX_DEG` |
| Leg direction, mean crank angle | +/-45 deg | `LEG_DIRECTION_MAX_DEG` |

Inside these limits the knee reach is 183-297 mm and the foot direction runs
from -42 to +50 deg. At the nominal standing depth the foot reaches
x = -185 to +192 mm, which is enough for the gait. The zero pose (spread
88.8 deg, direction 0) is inside. `joint_pose_allowed()` in
`cad/parameters.py` is the single definition. The firmware joint-limit code,
the simulator and the clash check all use these limits, and the clash check
sweeps this coupled range instead of the full +/-60 deg square.

**Link-free window.** Under these limits no link, boss or foot comes within
flange radius + 2 mm of the small-drum circle (R = 80.95 mm) between 119 and
241 deg, the upper half around the pitch axis.

**Rear carriers mirrored fore-aft (amends D5).** The carrier is the part that
turns about the ab/ad axis and holds both pitch motors. With identical
carriers, motor angles of 120-175 deg cleared everything at the front but
swung into the core and hip block at the rear under ab/ad, and 185-240 deg did
the reverse. So the rear carriers are mirrored front to back: a motor at clock
psi on a front carrier sits at 360 - psi on a rear one. One script builds all
four carriers (FL, FR, BL, BR). The links are not affected: front and rear legs
on one side keep identical links, and the left/right mirroring that fixes the
veering bias stays as it is.

**Motor clocks.** Each pitch motor's small drum sits `CAPSTAN_CENTRE_DIST` from
the pitch axis in its drum's rope plane. The motor bodies were swept through
ab/ad +/-30 deg at both ends and measured against the hip block, core, camera
and ToF brackets, e-box and ab/ad motors (clearance capped at 20 mm):

| Clock (front / rear) | Links | Front end | Rear end |
|---|---|---|---|
| 125 / 235 | +8.3 mm | >= 20 mm | >= 20 mm |
| 150 / 210 | +37.6 mm | 17.8 mm (ToF bracket) | >= 20 mm |
| 165 / 195 | +40.7 mm | 4.0 mm (ToF bracket) | 14.0 mm (hip block) |
| 170 / 190 | +40.7 mm | 2.8 mm (ToF bracket) | 7.1 mm (hip block) |
| 175 / 185 | +40.7 mm | 0.1 mm (hip block) | 0.1 mm (hip block) |

The two motors need at least 44.3 deg between them to keep a 3 mm gap. The only
5 deg pair that also clears everything is **joint A at 125 deg and joint B at
170 deg** (rear carriers: 235 and 190 deg).

- **Worst clearance: 2.8 mm.** It is between front motor B and the ToF bracket
  at ab/ad +30 deg. The carrier builder enforces at least 2.0 mm
  (`PITCH_MOTOR_CLEARANCE_MIN`). If a print runs fat, the lever is the ToF
  bracket flange, which can be narrowed.
- **Motor gap: 4.0 mm.** Both motors are fixed to the same plate, so this gap
  never changes.

**Shared motor plate and small drum supports.**

- **Plate.** Both pitch motors bolt to one carrier plate inboard of drum A
  (plate y = 98.75-102.75 mm; motor bodies y = 68.75-98.75 mm, left leg).
- **Drum A.** Small drum A sits in rope plane A (y = 113.0).
- **Drum B.** Small drum B must reach rope plane B (y = 131.0), 18 mm further
  out, past the planes of drum A and crank A. Its hub is 18 mm longer
  (`SMALL_DRUM_B_HUB_EXT`). The 50xx shaft is only 12 mm long, so the drum
  needs support beyond the rope plane.
- **Outboard supports.** Each small drum carries a 3 mm stub at its outer end
  that runs in a 693 bearing on a carrier bracket. The brackets sit inside the
  link-free window, and the carrier builder checks them.

**Large drum sector.** The rope meets each large drum at its motor's clock
angle, so the drum's sector must face its motor over the joint range rather
than centre on the crank arm. `cad/build_capstan.py` gets a sector clock
parameter in the next step.

**D11 caveat closed.** Inside these limits the front distal link's edge stays
at least 106.1 mm from the pitch axis, so it never reaches drum B's rim at
69.7 mm.

**Consequence.** Motor A sticks out ahead of the front hip (and behind the
rear one). The overall length becomes about 571 mm *(~579 mm since D59's
reinforced carrier wrap, x = +/-289.7 mm)*, against CARA 2.0's
521 mm. The spec sets no overall length.

---

## D13. Large drum sectors face their motors

**Rope tangent geometry.** Each rope strand leaves the large drum where the
common external tangent of the two rope circles touches it:

theta = acos((r_large - r_small) / C) = acos((69.6 - 7.25) / 80.95) = **39.6 deg**

either side of the line to the small drum centre (`CAPSTAN_TANGENT_DEG`). The
rope must stay on the rim from each anchor to its tangent point over the whole
joint range, so a large drum's sector is ROM + 2 theta + 2 x 15 deg anchor land
(`large_drum_sector_deg()`):

| Drum | ROM | Sector |
|---|---|---|
| Pitch (joints A, B) | 120 deg | **229.3 deg** (`PITCH_DRUM_SECTOR_DEG`) |
| Ab/ad | 60 deg | **169.3 deg** (`ABAD_DRUM_SECTOR_DEG`; amended by D59 to **159.3 deg** with `ABAD_DRUM_FIXED_LAND_DEG = 5.0 deg`) |

The earlier 150 deg sector was too small: near the joint limits a tangent
point would have run off the rim end. This also replaces D10's "90 deg sector"
for the ab/ad drum. The hip and core sweeps already used the full rim circle,
so their results stand.

**Sector centre.** The sector is centred on the motor direction relative to
the crank arm at the zero pose (`pitch_drum_sector_offset_deg()`, clock sense,
from the D12 motor clocks and the 44.38 deg zero crank angle):

| End | Joint A | Joint B |
|---|---|---|
| Front | +80.6 deg | -145.6 deg |
| Rear (carrier mirrored fore-aft) | -169.4 deg | -125.6 deg |

**Eight pitch drums.** The crank bolts into heat-set inserts on one face, so a
drum and its mirror image are different parts, and no two of the offsets above
match or mirror each other. `cad/build_capstan.py` therefore builds one drum
per corner and joint, `capstan_drum_<corner>_<joint>`, one of each. The left
drums come from their offsets, and each right drum is its left drum mirrored
through the drum plane.

The builder checks every variant:

- **Rope on rim.** Rim material must exist at both rope tangent points at 25
  joint angles across +/-60 deg.
- **Flush.** The drum must sit flush within its 9 mm rim thickness.
- **Mirrors.** Each left/right pair must have equal volume.

The four ab/ad large drums are built in the carrier step.

---

## D14. Small drums: shaft fit and outboard support

**Two parts.** `capstan_small_drum_a` (8 per robot: 4 for pitch joint A and 4
for ab/ad) and `capstan_small_drum_b` (4 per robot). Drum B's hub is 18 mm
longer (`SMALL_DRUM_B_HUB_EXT`), which puts its rope core on rope plane B
(y = 131.0) with the motor on the shared D12 plate. Each drum is built from the
motor end outward: set-screw hub, flange, rope core, flange, dowel boss.

**Shaft fit.** The 50xx shaft is 12 mm long. Past the 4 mm motor plate and the
1 mm gap, 7 mm of it engages the drum. The 5 mm bore is blind, 7.5 mm deep,
and the M3 set screw sits 2 mm from the motor end, where it bears on the shaft
flat.

**Outboard support.** The motor shaft alone can't carry rope tension on an
overhanging drum, least of all drum B's 35.5 mm length. Each drum's outer end
has an 8 x 3 mm boss. A 3 x 12 mm hardened steel dowel is pressed 6.5 mm into
the boss, and its 5.5 mm protrusion runs in a 693 (3x8x4) bearing on a bracket.
I chose steel because a printed 3 mm stub would be too weak.

- **Pitch drums.** The brackets belong to the carrier. The 693s sit in the
  crank A and crank B planes at the motor clocks, inside the D12 link-free
  window. The keep-out there is flange radius + 2 mm, which leaves room for a
  bearing housing up to about 20 mm in radius at clock 125 deg.
- **Ab/ad drums.** The bracket is a hip block addition, ahead of the drum at
  x of about 198-202 mm.
- **BOM.** 12x 693 bearings and 12x 3 x 12 mm dowels.

**Checks.** `cad/build_capstan.py` checks:

- each rope core lies on its rope plane (A, B and ab/ad);
- the bore takes the full shaft engagement and the set screw bears on the shaft;
- the wall between the bore and the dowel is at least 2 mm;
- the rope anchor hole clears the bore and the dowel by at least 0.5 mm;
- the dowel protrudes through the 693 plus a 0.5 mm gap.

**Torque note.** Peak joint torque of 12 Nm at 9.6:1 means 1.25 Nm through the
set screw on a 5 mm D-shaft. That is near the limit for an M3 grub in a
printed hub. Use a brass M3 heat-set insert under the grub and threadlock, and
watch it in commissioning.

---

## D15. Ab/ad drive layout (supersedes the D10 ab/ad drum plane and motor clock)

**The D10 clash.** D10 kept the ab/ad bearing hub within 16 mm of the axis,
but the ab/ad large drum's rim sits 61.7-69.7 mm out. With the motor at
225 deg and the drum in the plane x = 185-194, the 169.3 deg (D13; amended to 159.3 deg in D59) sector ran
22 mm into pitch drum B. The rim turns with the carrier, so it has to clear
the carrier's own parts. Those parts leave it two exclusions: the pitch stack
outboard of y of about 107, and the arc where pitch motor B crosses the drum
plane.

**Motor clock 197.5 deg.** Scanning clocks from 150 to 240 deg against every
pose inside the D12 limits, only 197.5 deg clears the carrier in drum planes
from x = 170 to 220 mm. 200 deg fails by 6.1 mm against pitch drum A at
x = 185. The window widens to 197.5-205 deg only ahead of x = 225. The angle is
set by the CAD, not by print tolerance. The governing gaps are axial and fixed,
because the rim and the pitch parts turn together:

- the upper end of the rim sector stays at y <= 66.0, about 2.7 mm inboard of
  the pitch motor bodies (y >= 68.75);
- the lower end stays at y <= 104.6, 3.9 mm inboard of pitch drum A's face.

**Staggered sides.** At 197.5 deg each ab/ad motor axis sits 12.8 mm from the
centreline. Left and right motors in the same plane would overlap by 32 mm.
The two sides are therefore staggered along X (`ABAD_DRIVE_DRUM_X0`,
`ABAD_DRIVE_FACING`, `abad_drive()`):

| Side | Drum plane x | Motor | Motor body x |
|---|---|---|---|
| Left | 215-224 | aft of its drum | 175.25-205.25 |
| Right | 225-234 | ahead of its drum | 243.75-273.75 |

Clearances from studies 5 and 6 (front and rear ends, ab/ad +/-30 deg):

| Pair | Clearance |
|---|---|
| Left motor to hip block end plate (x <= 168) | 7.2 mm |
| Left and right small drum 693 brackets | 5.1 mm |
| Ab/ad drives to the swept pitch motors and small drums | 28.8 mm |
| Ab/ad rims to the core, brackets and e-box | 20 mm or more |
| Ab/ad rims to the centreline | 20.3 mm or more, so the rims never meet |

The front extent of 273.8 mm stays inside pitch motor A's 285.3 mm, so the
overall length stays about 571 mm *(~579 mm since D59's reinforced carrier wrap)*.

**Rear hip block mirrored fore-aft (amends D10).** D10 made the rear hip
block the front one turned 180 deg about Z. That swap would put the left
drive's layout on the right side at the rear. The rear block is now the front
block mirrored fore-aft, matching the D12 rear carriers, so there are two hip
block parts.

**Ab/ad shaft overhang.** The ab/ad drums sit 31 mm (left) and 41 mm (right)
ahead of the hip boss end (x = 184). At the 12 Nm peak, rope tension of about
170 N at that overhang puts roughly 8 Nm of moment through the shaft and the
two 6801s, which sit 24 mm apart. That is well inside a 6801's rating (no longer: D17 shortened the span to
11 mm, and the rope's own pull loads the front 6801 to 0.66-1.0 kN, D54). The
carrier hub carries the drum on the shaft. The ab/ad motors and their 693
supports hang from the hip block, which the rework builds and checks with
boolean sweeps.

---

## D16. Hip block ab/ad drive frame

The D15 stations put both ab/ad motors near the centreline, ahead of the core,
so the hip block grows a frame to carry them. `cad/build_hip.py` builds it. The
D10 ab/ad motor plates, webs and parameters are removed.

| Element | Geometry | Why there |
|---|---|---|
| Spine | abs(y) <= 14, z -26 to -6, from the end plate (x = 160) to the right motor plate (x = 243.75) | No ab/ad rim comes within 20.3 mm of the centreline. The left motor passes about 4.3 mm below it, and the ToF field of view passes above it. |
| Motor plates | 44 mm discs, 4 mm thick, at the D15 stations, each joined to the spine by a 20 mm web | They carry the motor and the outboard strut |
| Outboard struts | Parallel to X, 8 mm wide, 14.5-20.5 mm from the small drum axis at clock 260 deg (left; right mirrored), from the motor plate to the 693 housing | See below |
| 693 housings | Seat open toward the drum, 2 mm shoulder wall with a 5.5 mm hole | The shoulder holds the outer ring and passes the dowel |

**Strut clock.** The rope strands leave each small drum at +/-39.6 deg either
side of the direction away from the ab/ad axis (clock 197.5 deg) and run toward
the large drum. Clock 260 deg is 62.5 deg off that direction. At lower clocks
the strut runs into the other side's drive, only 25.6 mm away. At higher
clocks it closes on the lower strand. Moving the strut further out opens the
gap to the strand. Hand estimates: about 4 mm to the lower strand's surface,
about 13 mm to the other side's small drum, about 14 mm to the ab/ad rim. The
builder prints the measured gaps and enforces them with booleans: strands with a
1 mm margin, small drum flanges with 1.5 mm, rims with 2 mm, swept through
ab/ad +/-30 deg.

**Motor bolts.** The M3 heads sit on the drum side of the plate, on the 25 mm
circle at 45, 135, 225 and 315 deg around the motor axis, clear of the strut.
Each ab/ad motor is clocked to match.

**Assembly order.** The small drum is 17.5 mm long between faces 19 mm apart.
With its dowel fitted it is 23 mm, so the dowel goes in last:

1. Press the 693 into its housing seat from the drum side.
2. Place the small drum, without its dowel, between the plate and the housing.
3. Shim the hub 1 mm off the plate and press the dowel through the shoulder
   hole and the 693 bore into the boss.
4. Slide the motor shaft into the bore from the far side of the plate, bolt
   the motor, and tighten the set screw through the gap at the hub.

**Loads.** At the 12 Nm joint peak each ab/ad small drum takes roughly 250 N of
net rope load, mostly sideways. It goes through the plate, web and strut into
the spine, which cantilevers up to 84 mm from the end plate. The 28 x 20 mm PETG
section sees about 8 MPa in bending. That is inside PETG's strength; creep
under rope preload is the risk, so commissioning checks the motor plates for
deflection.

**Parts and printing.** `hip_block_front` and `hip_block_rear` (its fore-aft
mirror), one of each. The builder checks the front block against every
envelope and the rear block against the rear core half. Everything else at the
rear is the mirror image of the front. Print each block standing on its end
plate, with supports under the motor plates and housings.

---

## D17. Leg carriers and the crossing shafts

**Crossing axes.** The ab/ad axis (along X at y = +/-90, z = -35) and the pitch
axis (along Y at x = +/-190, z = -35) meet at (+/-190, +/-90, -35). Two shafts
cannot both pass through that point. The D10 hip boss also ended at x = 184,
leaving the carrier no room to grip the ab/ad shaft before the 20 mm pitch
shaft, which occupies x = 180-200.

**Choice: cross-drilled pitch shaft.**

- **Pitch shaft.** A 20 mm rod from y = 78 to 149.5 (71.5 mm,
  `PITCH_SHAFT_L`; replaced by D59: y = 78.0 to 158.0, **80.0 mm**, with
  `PITCH_COLLAR_CLEAR = 0.5 mm`, inner-ring axial spacers, and a DIN 705
  20 x 32 x 14 mm shaft collar). It is pressed into the carrier from y = 78 to 107.5 and
  has a 12.2 mm cross hole at y = 90. Steel or 6061 rod; the hole is a
  drill-press job. Outboard it carries both pitch drums' 6704s, and a collar
  past crank B holds the stack.
- **Ab/ad shaft.** 12 mm, from x = 158 (retaining clip behind the aft 6801)
  through both 6801s, the pitch shaft's cross hole and the carrier hub. It
  ends 3 mm short of the ab/ad drum: 54 mm long on the left, 64 mm on the
  right *(amended by D59: aft-extended boss shifts `ABAD_SHAFT_X0` to `110.0 mm`
  for a 57 mm 6801 span and 2.35 mm aft DIN 6799-9 E-clip land -> **102 mm** left, **112 mm** right)*. It locks the pitch shaft against turning and sliding.
- **Hip boss shortened from 24 to 16 mm (`ABAD_BOSS_L`, amends D10).** Two
  5 mm 6801 seats and a 6 mm shoulder *(amended by D59: forward projection stays
  `ABAD_BOSS_L = 16.0 mm`, extended aft `ABAD_BOSS_AFT_EXT = 46.0 mm` to `x = 114..176 mm`
  for a 57.0 mm 6801 bearing span)*. The carrier hub starts 0.5 mm ahead,
  at x = 176.5, with 3.5 mm of wall aft of the pitch shaft.

**One printed part per corner** (`carrier_fl`, `carrier_fr`, `carrier_bl`,
`carrier_br`; PETG). The rear parts are the front parts mirrored fore-aft
(D12). The left and right parts differ because their ab/ad drum planes are
staggered (D15).

| Element | Geometry |
|---|---|
| Ab/ad hub | Radius 16 about the ab/ad axis, from x = 176.5 to the ab/ad drum's front face |
| Pitch shaft boss | Radius 17.5 about the pitch axis, y = 76-107.5 (see below) |
| Ab/ad large drum | D13 169.3 deg sector *(amended by D59: **159.3 deg** with `5.0 deg` fixed-end land)* at the D15 motor clock and drum plane, hub radius 16 |
| Pitch motor plate | y = 98.75-102.75: two 44 mm discs at the D12 motor clocks, webbed to the pitch boss and to each other |
| Outboard supports | Strut and 693 housing for each pitch small drum's dowel (D14) |

**Pitch boss radius 17.5, not 16.** The ab/ad hub and the pitch boss are
cylinders on crossing axes. At equal radii (16 and 16) they meet tangentially,
and the OCCT union broke into ten fragments with zero total volume. Neither a
fuzzy boolean tolerance nor moving the shared face at y = 98.75 fixed it.
A 17.5 mm boss gives one valid solid. `cad/build_carrier.py` checks that the
two radii differ, and both it and `cad/export_all.py` now fail any part that
is not exactly one valid solid.

**Ab/ad drum hub and web.** The D13 drum hub (radius 28) can't be used here.
At x = 215-234 it would reach y = 118, inside pitch drum A's swept disc, so the
ab/ad drum hub is radius 16. Also, the right drum's web (x = 227-232) would run
into the right pitch motor A body; studies 5 and 6 sampled only the rim. The
web is cut back 2 mm around both pitch motor bodies (`ABAD_DRUM_MOTOR_CUT`).
The rim never enters that region: its inboard edge stays at or below
y = 66.06, and the cut starts at 66.75.

**Struts.** Each housing hangs on a strut on the side of its small drum away
from the pitch axis, 14.5-20.5 mm out, 8 mm wide. That side carries no rope:
the strands leave the small drum 39.6 deg either side of that direction and
run inward. Housing A sits in crank A's plane. Housing B sits in crank B's
plane, and its shoulder wall reaches 1.25 mm into the rear distal link's
plane, where that link never comes near.

**Checks** (`cad/build_carrier.py`):

- **Boolean sweeps.** The carrier and the pitch shaft are swept through ab/ad
  +/-30 deg against the hip block, core, ToF and camera brackets, both ab/ad
  motors and both ab/ad small drums (own drum 0.5 mm margin, since the
  capstan running gap is 1 mm; other drum 1.5 mm).
- **Ab/ad rope strands.** Both sides, 1 mm margin. The strand length that
  rides the rim of the carrier's own drum is excluded.
- **Carrier-frame parts.** The swept pitch drum and crank hub discs, the
  pitch motors and the pitch small drums.
- **2D sweep.** Every pose inside the D12 limits, at both ends, checks the
  links against the struts and housings (at least 2 mm) and the pitch rope
  strands against them (at least 1 mm).
- **Mirrors.** The rear parts must be the fore-aft mirrors of the front ones.

**Not checked.** Left carrier against right carrier: their ab/ad drums never
share an X range (215-224 against 225-234), and their other parts sit more
than 140 mm apart. Contralateral left-vs-right legs (`FL`/`FR`, `BL`/`BR`) are
checked across the full `Stand`/`Trot` gait + CoM-shift workspace (`64.66 mm`
including the `4.5 mm` proud `6 x 30 mm` knee dowel pins,
`cad/build_battery.py:contralateral_gait_leg_gap`, D19), whereas simultaneous
inward adduction of left and right legs past `-23.58 deg` (`-28.56 deg` at zero
pitch) in **Joint** slider mode is unchecked by the per-leg firmware guard
(`docs/safety.md` section 3).

**Load risk.** With the shorter boss, the two 6801s sit 11 mm apart, centre to
centre. Corrected by D54 (Neon review 2026-12-02, C34): the rope's own pull,
not a foot load, puts 0.66 to 0.78 kN on the front 6801 at the 100 N preload
and up to 1.0 kN at the torque limit, against static ratings of 0.67 to
1.04 kN by maker; a foot load adds to it. The options and the bench check are
in D54. The upgrade is a 6901 (12x24x6), which fits the same boss with a 3 mm
wall.

**Printing.** Print each carrier standing on its pitch motor plate, with
supports under the ab/ad drum and the housings. *(Amended by D55: the solid
cannot stand on its pitch motor plate; print orientation is held with the
carrier redraw.)*

---

## D18. Battery cradle under the core floor

**Superseded by D29:** the battery now sits on top of the e-box. The pack,
adapter, strap and envelope below still apply; the mounting and the ground
clearance figures do not.

**Where.** The spec puts the battery at the centre of the body. dog1 hangs it
in a cradle under the core floor, centred on the body. It can't go inside the
core: the opening between the top lips is 68 mm wide and the splice opening is
60 x 60 mm, so a pack wouldn't go in or come out. The 45 mm deep e-box is too
shallow. Under the floor the pack sits low, which helps stability, and it
slides out sideways between the front and rear legs, where nothing is in the
way.

**How it holds the pack.**

- **Pack.** The Kobalt 24 V 4 Ah pack (KB 424-03; the 3 Ah is not sold alone, D35) lies on its side and slides along +Y
  into the Power Wheels adapter, which screws to the cradle's +X wall through
  two vertical M3 slots.
- **Retention.** A 20 mm hook-and-loop strap through the two ears across the
  open -Y end holds the pack in.
- **Mounting.** A 4 mm top plate with flanges beyond both X walls takes 4x M4
  through the core floor at x = +/-67.5, y = +/-35, with nuts inside the core.
- **Lead.** The adapter lead rises through a 14 mm hole in the top plate and
  the front core half floor (x = 50).
- **Material.** PETG.

**Envelope (measure before printing).** I estimated the pack plus adapter at
115 x 130 x 85 mm (`BATTERY_ENVELOPE_*`), with 1 mm fit clearance. I did not
measure them. The cradle bottom then sits at z = -148, which leaves **152 mm**
to the ground at the 300 mm nominal standing height. The spec's acceptance
check 6 needs more than 150 mm, so a pack more than 2 mm taller than estimated
fails it. The builder checks this. The fix is a slightly taller stance or a
thinner floor.

**Checks** (`cad/build_battery.py`):

- ground clearance;
- bolt heads, nuts, the lead hole and the IMU standoffs clear of each other;
- no overlap with the core halves, the hip blocks or the ab/ad motors;
- every leg pose inside the D12 limits, with ab/ad +/-30 deg, at both ends and
  both sides: the links and the foot ball must clear the cradle's bounding box
  by at least 2 mm. A folded leg tilted inward swings its foot under the body,
  so this check matters. Since D19 the poses are the ones allowed at each end.

---

## D19. Toward-centre leg limit

**Problem.** Under the D12 limits alone, the cradle check failed by 10.1 mm:
the rear-right front distal link at 30 deg inward ab/ad, with the foot pointing
43 deg toward the body centre. The same study found a problem with no battery
involved: a front foot could reach back to x = -9 and a rear foot forward to
x = +29, so the front and rear legs on one side overlapped by 78 mm in x and
could collide under the body. The core itself was always at least 43 mm clear.

**Limit.** A front leg may point no further back, and a rear leg no further
forward, than a mean crank angle of D_c (`LEG_DIRECTION_TOWARD_CENTRE_MAX_DEG`).
Ab/ad turns about X and leaves x unchanged, so separating the legs along X
holds at every ab/ad angle.

| D_c | Legs to cradle | Legs to core | Same-side leg x gap | Foot x at standing depth, front / rear |
|---|---|---|---|---|
| 45 (D12 only) | -10.1 | +43.4 | -77.7 | -185..+192 / -185..+192 |
| 30 | -9.8 | +47.2 | +23.5 | -124..+192 / -185..+160 |
| 25 | -1.6 | +47.2 | +70.6 | -96..+192 / -185..+133 |
| **20** | **+5.5** | **+47.2** | **+112.9** | **-72..+192 / -185..+108** |
| 15 | +9.4 | +47.2 | +123.3 | -48..+192 / -185..+85 |

(mm, every allowed pose, ab/ad +/-30 deg, both ends and sides.)

**Choice: D_c = 20 deg**, the loosest value that clears both problems.

**Gait consequence.** At 20 deg the front feet reach only 72 mm behind their
hips, so a stride centred under the hip can't be +/-100 mm. The gait centres
each foot 40 mm away from the body centre (`GAIT_FOOT_NEUTRAL_OFFSET_X`): ahead
of the front hips and behind the rear ones, so the neutral feet sit at
x = +/-230 mm. Front feet then travel -60..+140 mm and rear feet -140..+60 mm
about their hips, at least 12 mm inside the reachable range. +/-100 mm at 2 Hz
is the spec's 0.4 m/s trot. The longer support base adds pitch stability.

**Where it applies.** `joint_pose_allowed(q_a, q_b, end)` in
`cad/parameters.py` is the single **per-leg** definition. The firmware joint
limits, the simulator and the leg workspace checks pass the end. The carrier
and hip sweeps keep the D12-only superset (`end=None`), which is the stricter
test for them. `cad/build_battery.py` checks the cradle clearance, the
same-side leg gap, the standing stride, and contralateral left/right leg
clearance across the full `Stand`/`Trot` gait + CoM-shift workspace
(`+64.66 mm` including the `4.5 mm` proud `6 x 30 mm` knee dowel pins,
`contralateral_gait_leg_gap()`). Because `joint_pose_allowed` is
per-leg, simultaneous inward adduction of both left and right legs past
`-23.58 deg` (`-28.56 deg` at zero pitch) in **Joint** slider mode is not blocked
and can collide across `y = 0` (`docs/safety.md` section 3).

---

## D20. Bill of materials

`bom/bom.csv` lists every bought part with quantity, supplier, link and unit
price. `bom/total.py` checks every row, sums the BOM with exact decimal
arithmetic and passes only if both totals are at or under the budget, $2,200
since D34 (the spec's $1,500 before):

- **As bought:** the owned Pi 4 at 0.00.
- **With replacements:** the Pi 4 at its $55.00 replacement price (D2).

Run `uv run python bom/total.py` for the current figures. *(Amended by D35,
D46, D58, D59: later entries and the README record snapshot totals, but
`bom/total.py` remains the source of truth.)*

**Changes from the spec's section 4.2 table:**

| Spec line | dog1 | Why |
|---|---|---|
| Pi Zero 2 W, $15.00 | Pi 4 Model B 4 GB, 0.00 `owned`, replacement $55.00 | Owner change (D2) |
| Teensy 4.1, $49.99 | $31.50 | PJRC list price |
| Wiring lot with Radiolink T8S RC kit, $114.99 | Wiring lot $44.99; no RC kit | The app drives over Wi-Fi with keyboard or joystick, and a Bluetooth gamepad can pair with the Pi (D2). The firmware's command-timeout stop covers a lost link. |
| Bearing kit, 142 pieces, $132.19 | 16x 6704, 12x MR106, 8x 6801, 12x 693 in 10-packs | Counts from the CAD (D7, D10, D14, D17) |
| Fasteners lot, $85.00 | Four kits: M3, M4, M3 inserts, M2/M2.5 | Cost |
| None | Pi 4 5 V 5 A buck, heatsink and fan, plain USB-C cable, 300 mm camera cable | D2 |
| None | 20 mm and 12 mm shaft stock, 6 mm and 3 mm dowels | D14, D17 |
| None | TPU filament, battery strap | D3, D18 |

**Prices.** These are the list prices I knew on 2026-11-18. I did not fetch
them live, so re-check them when ordering. Rerun `bom/total.py` after any
change; it checks both totals against the $2,200 budget (D34).

**Links.** Named products (Raspberry Pi, PJRC, SparkFun, Adafruit, Waveshare)
link to product pages. Generic parts link to retailer searches, and so does the
XDrive, because I don't have a product URL for it that I trust. The motor links to MAD's product page (D33).
`bom/total.py --check-links` prints each link's HTTP status and page title. A
404 or 410 fails the check. Amazon and Lowe's often refuse scripted requests,
so their links show up as unverified rather than passing.

**Motor rule (reworded in D33).** The motor is the MAD 5008 EEE V2.0, 170 KV (D33). The spec's KV ceiling
("150 KV or lower") is replaced by the current that 12 Nm at the joint needs, because the XDrive has
current to spare and KV alone says nothing about torque per watt. A replacement motor qualifies when:

- the current for 12 Nm at the joint, I12 = 12 / (9.6 x 0.9 x Kt), stays within the XDrive's practical
  40 A burst, with Kt taken from a vendor torque test where one exists rather than 8.27 / KV
  (`joint_torque_current_a()` in `cad/parameters.py`);
- it passes `cad/check_motor_clearance.py` (diameter, height and magnet against D12 and D15);
- 4x M3 on a 25 mm bolt circle;
- a 5 mm shaft out of the mount face by at least 12 mm (none of the candidates has one; see D36).

**XDrive (reworded in D35).** The spec says to flash Murshid `dev-get_iq` firmware. No such firmware could be
found. The boards ship with ODrive CANSimple (an ODrive 0.5.1 fork), and dog1 uses only standard CANSimple
messages, including `Get_Iq` (0x014) sent as a remote frame. CARA 2 reported broken CAN on stock firmware
(spec section 2), so check on the bench that each board answers before installing it (`docs/calibration.md`
section 1).

**Foot FSR.** Adafruit product 166 now ships an Alpha MF01A round FSR, not the
Interlink FSR 402 that the spec names and the D7 cup pocket fits. The BOM uses
SparkFun SEN-09375 (Interlink 402) instead. The link checker's page title
showed the mismatch. Check titles, not just status codes, after BOM edits.

---

## D21. Firmware conventions

- **One source of numbers.** `firmware/gen_params.py` runs before every
  PlatformIO build and writes `firmware/include/dog1_params.h` from
  `cad/parameters.py`. The header is git-ignored, so the firmware can't drift
  from the CAD.
- **Frames and units.** Body frame and millimetres as in `cad/parameters.py`.
  Joint angles are radians at the joint, after the 9.6:1 capstan, relative to
  the zero pose. Positive ab/ad swings the foot outward on both sides, and
  positive A and B turn the cranks forward. The foot point is the squash ball
  centre, 92.5 mm outboard of the ab/ad axis (D11).
- **Kinematics.** The rear crank tip, knee and foot form a rigid triangle
  (d, m, phi), so the inverse kinematics solves crank B to the foot first,
  then the knee, then crank A to the knee, taking the far knee. The forward
  kinematics uses the same far-knee choice.
- **Limits.** `jointPoseAllowed()` is the C++ copy of
  `joint_pose_allowed(..., end)`: the per-joint ranges, D12 and D19. It
  rejects NaN. The pytest suite compares it with the Python definition.
- **Warnings.** Our sources build with `-Wall -Wextra -Wdouble-promotion
  -Werror`, and the acceptance check fails on any warning in the build log.

---

## D22. CAN rates, joint guard and the command watchdog

**Rates (amends spec 4.1, "1 kHz motor CAN loops").** Twelve drivers on one
1 Mbit/s bus can't each take a position command every millisecond. A standard
8-byte frame is about 130 bits with worst-case stuffing, so 12 x 1000 commands
alone would need 1.56 Mbit/s. dog1 runs the control loop (IK, gait, safety) at
1 kHz and sends each driver:

| Traffic | Rate per driver | Frames/s | Bits/s |
|---|---|---|---|
| Set_Input_Pos | 200 Hz | 2400 | 312 k |
| Encoder estimates (requested, D37) | 100 Hz | 1200 | 156 k |
| Heartbeat | 10 Hz | 120 | 16 k |
| Get_Iq request and reply | 25 Hz | 300 + 300 | 54 k |
| **Total** | | | **about 538 kbit/s, 54% load** |

The drivers' own position loops run at 8 kHz between commands. The encoder and
heartbeat rates are set on each driver at commissioning (docs/calibration.md).
All rates live in `cad/parameters.py`.

**Joint map.** CAN node ids follow spec 4.3 (FL 1-3, FR 4-6, BL 7-9,
BR 10-12; ab/ad, A, B). Motor turns = zero + direction x joint angle x 9.6 / 2 pi.
The direction and zero of each joint come from calibration, and default to +1
and 0 until then.

**Target guard.** A requested leg pose is rejected unless `jointPoseAllowed`
passes (per-joint, D12, D19). An accepted pose is approached along the straight
line in joint space at no more than 15 rad/s on any joint. The allowed set is
convex (a box in ab/ad times linear constraints in A and B), so every
intermediate target between two allowed poses is allowed too.

**Supervisor** (`firmware/src/safety.cpp`):

| Mode | Drivers | Entered when |
|---|---|---|
| Idle | idle, no torque | boot; enable bit cleared; fault cleared |
| Active | closed loop, following commands | an enable rising edge with fresh commands and all 12 drivers healthy |
| Holding | closed loop, holding the last targets, no gait motion | no command for 300 ms |
| Fault | e-stop, repeated every 100 ms | a driver silent for 200 ms (heartbeat or encoder), or an axis error |

- **Holding needs an explicit resume or disarm.** A link that comes back does
  not restart motion by itself, so a stuck key or stale joystick input can't
  drive the robot off. Pressing **Arm** in `Holding` sends a rising `resume`
  edge (`kFlagResume`, bit 2) while keeping `enable` high so the robot
  transitions directly `Holding -> Active` without dropping closed-loop torque
  to limp `Idle` (Audit 2026-12-07, NEON-R5-1). Explicit **Disarm** (`enable`
  off) drops `Holding -> Idle` immediately, and arming from `Idle` still
  strictly requires an `enable` rising edge (`false -> true`). Whenever valid
  commands stop for `COMMAND_TIMEOUT_MS` (300 ms) in `Idle` or `Holding` (or
  `Fault`), the supervisor re-latches `enable` and `resume` high just as at
  boot, so a single returning `enable: true` or `resume: true` frame after a
  link or UART outage can never arm or resume without a fresh `false -> true`
  edge within `COMMAND_TIMEOUT_MS` (NEON-R24-2, CARBON-R23-1). Likewise, if
  `>= COMMAND_TIMEOUT_MS` elapses while `Active` before the next `update()`
  tick, `Supervisor::onCommand()` latches `command_timed_out_` regardless of
  `enable`, and any explicit `!enable` arriving while `Active` or `Holding`
  latches `disarm_requested_` until `update()` visits `Idle` for at least one
  tick (never honoring `arm_request_` in `Holding` and only arming on a rising
  `enable` edge from `Idle`), so a same-pass `[enable=false, enable=true]` burst
  can never swallow Disarm, bypass the Active timeout latch or D44
  `armPoseAllowed`, or jump `Holding -> Active` without a fresh `resume` edge
  (NEON-R26-2, NEON-R27-4, CARBON-R27-4).
- **Holding lasts.** It keeps standing until the operator acts or the power
  key is pulled. Sitting down without a link would itself be motion nobody
  commanded.
- **Fault latches** until a clear request arrives while every driver is
  healthy. Then the errors are cleared and the drivers go idle.

The codec, joint map, guard and supervisor have no Arduino dependency. The
pytest suite compiles them for the Mac and tests them. The FlexCAN_T4 adapter
lives in `firmware/lib/can_hw`, outside the `-Werror` sources.

---

## D23. Command link and trot gait

**Link.** Pi 4 UART3 to Teensy Serial1 at 460.8 kbaud (D2, spec 4.3). Packets
are SLIP framed and carry a CRC-16/CCITT-FALSE; the byte layout is in
`firmware/include/link.h`.

- **Command, Pi to Teensy:** sequence byte `seq`, enable, clear-fault, and
  resume-holding bits (`kFlagEnable = 0x01`, `kFlagClearFault = 0x02`,
  `kFlagResume = 0x04`), gait mode (stand, trot, joint), vx and vy in mm/s, yaw
  rate in mrad/s, and 12 joint targets in mrad (joint mode only).
- **Sync, Pi to Teensy (`0x02`, 2 bytes + CRC):** side-effect-free causal
  barrier carrying `seq` (`uint8_t`). Teensy never mutates `Supervisor`,
  watchdog timers, or actuator state on `Sync`; it records `sync_ack` once
  `Supervisor::update()` has settled with no pending post-clear arm request
  (OPUS-R26-1).
- **Telemetry, Teensy to Pi, 50 Hz (41 bytes + CRC):** mode, fault and fault
  node, gait, status bits (obstacle stop, four foot contacts, self-test, battery
  low, IMU data stale), roll, pitch, range, 12 joint positions in mrad
  (`int16`), plus `ack_flags` (`kAckCmdValid = 0x01`, `kAckSyncValid = 0x02`;
  both `0` at boot so Teensy resets are unambiguous), `cmd_ack` (last applied
  `Command.seq`), `sync_ack` (last applied `Sync.seq`), and `ext_flags`
  (`kExtBatteryKnown = 0x01`; `0` until the first finite `Get_Vbus` reply arrives,
  OPUS-R53-2). `cmd_ack` and
  `sync_ack` advance only after `Supervisor::update()` + `syncMode()` with
  `!Supervisor::armPending()`, so telemetry never echoes an ack for a deferred
  arm request while still reporting `Idle` (OPUS-R26-1). On the Pi bridge, `self.tx`
  stores unsequenced logical intents so same-flags collapse (which never lets a
  demoted client's in-flight plain stop overwrite or evict the active driver's
  queued stop, NEON-R28-4) and `TX_MAX` eviction are seq-free by construction; 8-bit
  non-zero UART `seq` bytes are allocated and recorded in flight strictly at
  wire-pop time inside `_flush()` (NEON-R28-1, CARBON-R28-1). Before the first valid
  `Telemetry` packet arrives on a fresh or reopened serial `fd` (`_ack_synced`),
  transmitted frames reuse a single non-zero pre-sync byte per channel (never
  sending `seq == 0`, never binding a `client_seq`, advancing `seq`/`sync_seq`
  past the pre-sync byte, and consuming at most 1 byte in `_stale_*_acks`
  regardless of pre-sync duration), while the first telemetry packet seeds the
  last-observed Teensy `cmd_ack`/`sync_ack` (`CARBON-R28-1`, `NEON-R29-1`,
  `OPUS-R29-1`, `OPUS-R30-1`). `_reset_acks()` and Teensy-reboot `valid=False`
  handling keep Teensy's live last-observed ack byte protected (never TTL-expired
  while valid on Teensy), quarantine prior in-flight wire `seq` bytes with
  monotonic send timestamps whose `STALE_ACK_TTL_S = 2.0 s` expiry is gated on
  subsequent telemetry observation (`_last_tel_at >= ts + STALE_ACK_TTL_S`) so
  unobserved sticky Teensy ack bytes can never expire during `> 2.0 s` telemetry
  stalls (`NEON-R30-2`, `OPUS-R30-1`), preserve any active overflow sentinel as
  an untracked FIFO drain barrier in `_cmd_inflight` / `_sync_inflight` across
  driver changes, disconnects, serial loss/reopen, and Teensy reboots (dropping
  unsent `FLAG_ENABLE` / `FLAG_RESUME` / `FLAG_CLEAR_FAULT` intents and old
  `Sync`s from both `self.tx` and backpressured `self.tx_buf` — dropping
  unstarted frames outright, aborting partially-written frames with an illegal
  SLIP escape trailer `ESC 0x00 END` so Teensy's `SlipDecoder` discards them
  cleanly at every split offset, scrubbing `client_seq` from retained plain
  stops in `self.tx` and overflow barriers, and pinning retained plain stops in
  `self.tx_buf` against TTL expiry while refreshing their wire-emission
  timestamp on write completion, rejecting untyped raw-bytes queue entries so
  every wire frame passes through both driver-change safety scrubs, `NEON-R30-4`,
  `NEON-R31-1`, `CARBON-R31-1`, `OPUS-R32-1`),
  and retire empty post-reset barriers once
  observation-gated TTL pruning frees bytes (keeping the retired sentinel
  quarantined until telemetry proves it cannot still be echoed) so permanent
  255-byte deadlock is impossible while buffered pre-reboot, pre-sync, or
  pre-takeover wire frames can never alias new commands (`NEON-R27-3`,
  `CARBON-R27-3`, `OPUS-R27-2`, `NEON-R28-1`, `CARBON-R28-1`, `NEON-R29-1`,
  `CARBON-R29-1`, `OPUS-R29-1`, `NEON-R29-2`, `NEON-R30-2`, `OPUS-R30-1`). `_alloc_seq()` strictly never
  transmits `0`, skips all stale/last acks and still-in-flight `u_seq`s, tracks
  the single free byte when the queue is empty (`stale_len == 254`,
  `CARBON-R29-1`), and under 254+ unacked-frame saturation transmits a single
  non-colliding overflow sentinel byte — or reuses `queue[-1][0]` directly at
  the contiguous tail of the wire FIFO when external unmatched acks leave zero
  free bytes, never stealing an un-expired quarantined byte from `_stale_*_acks`
  (`CARBON-R31-2`) — instead of evicting or duplicating any
  tracked in-flight `u_seq`. When a demoted client sends a plain stop inside
  `DEMOTED_GRACE_S`, the bridge re-sends `hello(driver: false, demoted: true)`
  so the viewer deterministically clears any speculative local disarm latch
  (`CARBON-R29-2`, `NEON-R29-4`, `CARBON-R33-2`).
  `INT16_MIN` (`-32768`, `kNoReadingMrad`) is reserved as **no reading** for
  any driver not yet heard, silent past `DRIVER_FEEDBACK_TIMEOUT_MS`, or with a
  lost turn, and for `roll` and `pitch` while IMU data is older than
  `IMU_STALE_MS` (status bit 7 `kStatusImuStale` set; also any non-finite
  angle); real readings clamp to `[-32767, 32767]`, the Pi bridge emits `null`,
  and the app shows `—` (and refuses joint mode until all 12 drivers report,
  D32). `range_mm = 0` means no fresh, valid ToF reading (sensor unseen, stale
  past `TOF_STALE_MS`, covered, or non-finite), and the app renders `0` as `—`.

Every valid command feeds the D22 watchdog, so a dropped Wi-Fi link or a dead
app ends in Holding within 300 ms. The app, the Pi bridge and the simulator
use the same layout, and the pytest suite checks the Python side against the
C++ side.

**Gait** (`firmware/src/gait.cpp`):

| Item | Value |
|---|---|
| Pattern | Trot: FL+BR and FR+BL alternate |
| Period, duty | 0.5 s (2 Hz), 0.5 |
| Foot neutral point | x = +/-230 mm (40 mm beyond the hip, D19), y = +/-182.5 mm, ball centre 280 mm below the torso reference plane |
| Stance | foot moves linearly from +s to -s |
| Swing | cycloid from -s to +s, lifted 40 mm |
| s | (v + w x r) x stance time / 2, clamped to 100 mm |
| Command limits | 600 mm/s planar speed norm (||(vx, vy)|| <= 600 mm/s, scaled proportionally), 1.0 rad/s, filtered with a 0.25 s time constant |
| Stop | on a stand request it keeps stepping until the speed has decayed, then stops at the next half-cycle boundary, where all four feet are down |

The yaw term w x r moves each foot along the tangent to the turn centre, which
is the spec's 45 deg tangent stepping (section 2) written for any turn rate.
At 0.4 m/s, s is 50 mm, half the D19 room. Every gait foot target goes
through the IK and the D22 guard, so a pose outside the limits is rejected and
the leg holds its last target. The firmware counts rejections and reports
them on USB serial.

**Joint mode** sends the 12 joint targets from the app straight to the guard,
so per-joint control obeys exactly the same limits.

---

## D24. Sensing: balance, obstacle stop, foot contact

The logic is in `firmware/src/sensing.cpp` (no Arduino, tested on the host).
The vendor drivers are in `firmware/lib/sensors_hw`: SparkFun BNO08x for the
IMU over SPI0 at 3 MHz, and Pololu VL53L1X for the range sensor over I2C0 at
400 kHz. The pin map is in `firmware/include/board_pins.h`.

**IMU and balance.**

- **Report.** The BNO086 game rotation vector (gyro and accelerometer, no
  magnetometer, so no magnetic disturbance from the motors). Requested at a
  2 ms interval via `imuhw::begin(uint16_t interval_ms)` (a whole-millisecond
  wrapper parameter over SH-2's microsecond `reportInterval_us`; the spec's
  400 Hz is 2.5 ms, and the sensor caps the rate at its own maximum).
- **Signs.** The axis signs in `board_pins.h` are set for the board flat with
  x forward. Calibration checks them.
- **Shift.** The spec's CoM shift, X = Z_nom tan(pitch) and Y = Z_nom tan(roll)
  toward the uphill side, is clamped to +/-30 mm and filtered with a 0.3 s time
  constant. It decays to zero if the IMU is missing or silent for 50 ms.
- **Stride budget.** The shift moves the feet by up to 30 mm on each axis
  (42 mm on a diagonal), which eats into the D19 reach, so the gait clamps the
  half-step to 100 mm minus the shift's length (|shift_x| alone before the Neon
  review 2026-12-02, M24). That is not enough: at 30 mm sideways the half-step
  that keeps every foot inside the joint limits is about 10.6 mm, and at 30/30 mm
  even a trot in place leaves them; standing is fine at any shift. The joint
  guard rejects those poses and the leg holds its last target, so the cost is
  uneven steps on a side slope, not a pose past a limit. Fitting it is the
  owner's call: a smaller `BALANCE_SHIFT_MAX` or a clamp on the shift's length,
  a shorter `GAIT_STEP_HALF_MAX`, or another neutral foot point
  (`test_the_stride_leaves_room_for_the_full_balance_shift` is a strict xfail
  until then).
- **Bad inputs.** A NaN or infinite speed, turn rate or shift counts as 0 and a
  NaN or negative time step as no step, in the gait and the balance filter;
  before, one such value left the gait moving with NaN feet until a reset (M24).

**Obstacle stop.**

- **Why not the beam centre.** The VL53L1X reports the strongest return in its
  field of view. At the D4 mount the 27 deg cone's lower edge reaches flat
  ground about 600 mm away, closer than the 965 mm centre ray, so a centre-ray
  model would stop on flat ground.
- **ROI.** The sensing area is narrowed to 8 x 8 of the 16 x 16 SPADs, about
  +/-6.75 deg (the SPAD-to-angle scaling is approximate).
- **Rule.** A reading is an obstacle when its range is more than 100 mm
  shorter than the nearest flat-ground return in the ROI, with body pitch
  included, and never beyond 1 m. On flat ground that triggers at about 630 mm
  range, about 1 s ahead at 0.6 m/s.
- **Effect.** Forward speed is forced to zero for 500 ms after the last
  obstacle reading. Backing up, sidestepping and turning stay free.
- **Fail-safe.** If the sensor never answers, or its last valid reading is older
  than 200 ms, forward motion is blocked. The sensor looks down at the floor, so a
  healthy one always has a return; a reading it marks invalid (covered, blinded, no
  return) is not counted as data (Neon review 2026-12-02, C29).
- **Range.** 25 Hz (40 ms period), 33 ms timing budget, Short distance mode
  (amended by D59 from the spec's 50 Hz / 15 ms / Long because ST UM2510 requires at
  least 20 ms Short or 33 ms Long plus a 4 ms inter-measurement guard, and
  Long drops to ~0.73 m in strong ambient, below the 0.965 m beam-centre
  slant range). ST DS12385 Table 4's Short-mode figures (1.36 m dark /
  1.35 m strong ambient) are measured at a **100 ms timing budget, full
  16 x 16 SPAD ROI, and an 88% white target**, not dog1's 33 ms budget and
  8 x 8 ROI (1/4 SPAD area) aimed at a floor 0.73–0.97 m away. Real floor
  range margin in bright ambient light and on dark floors is **unmeasured**
  until verified by the bench check in `docs/calibration.md` section 6
  (if returns drop out, raise `TOF_TIMING_BUDGET_US` and `TOF_PERIOD_MS` or
  widen `TOF_ROI_SPADS`, re-check the ground-clearance geometry above, and
  set `TOF_RANGE_MAX_MM` from the measured reliable range).

**Foot contact.** A foot is in contact when its FSR reads 400 counts (12-bit)
above its calibrated zero, or when |tau_A| + |tau_B| from the measured Iq
reaches 2.0 Nm (Kt = 8.27/KV, through 9.6:1 at the 0.9 rope efficiency; the
efficiency was left out before the Neon review 2026-12-02, M24, which read 11%
more torque than the rope delivers). It releases below 200 counts
and 1.0 Nm. Kt follows `MOTOR_KV` through the generated header (170 KV since D33). The
four contacts go to the app in telemetry. The gait does not use them for step
timing yet; that is a tuning task for after commissioning.

---

## D25. Camera computer software (Pi 4)

`firmware/pi/dog1_pi` runs on the Pi 4 as the `dog1-pi` systemd service
(`firmware/pi/setup_pi.sh` installs it). It has two jobs on one WebSocket
server, port 8765:

- **`/video`.** The Camera Module 3 Wide on the 15-pin CSI port runs in the
  IMX708's 2304 x 1296 binned mode, which keeps the full 120 deg field of view,
  scaled to 1280 x 720 at 30 fps. The Pi 4's hardware encoder (picamera2
  `MJPEGEncoder`, V4L2 M2M) turns each frame into a JPEG, sent as one binary
  message. Continuous autofocus is on. If the camera fails to start (missing
  sensor or loose CSI ribbon), the service logs a warning, sets `"video": false`
  in `hello`, closes `/video` with `1011 camera unavailable`, and keeps `/control`
  running normally so telemetry and Disarm stay available (OPUS-R21-1).
- **`/control`.** JSON from the app becomes D23 link commands on UART3, and
  telemetry from the Teensy becomes JSON for every connected client. The
  format is in `dog1_pi/protocol.py`. The tty is non-blocking: commands queue
  and go out as whole frames as it drains, and consecutive commands with the
  same flags collapse to the newest, so every change of the enable or clear
  bit, a disarm above all, reaches the Teensy in order. At end of file or a
  read error (the lead out, a Teensy reset) the bridge drops the link and
  reopens it with backoff instead of spinning on it (Neon review 2026-12-02,
  C30).

**Stream format (amends spec 4.1 "720p30 H.264/WebRTC" and D2).** JPEG frames
over WebSocket instead of H.264 over WebRTC. A browser shows each frame
directly, so neither the 2019 Pi nor the app needs a WebRTC signalling and ICE
stack, and the simulator feeds the same pipeline. The cost is bandwidth: about
2-4 MB/s at 720p30 against about 0.5 MB/s for H.264. That is fine on 5 GHz
Wi-Fi; on 2.4 GHz run `--fps 15`. The H.264 block on the same chip remains
an option later.

**Who drives.** The first `/control` client drives; later clients only receive
telemetry. Passive viewers are **never auto-promoted** when the driver
disconnects (Audit 2026-12-07, NEON-4): auto-promoting a disarmed viewer would
send `enable: false` within 50 ms and collapse an armed robot to limp `Idle`
instead of D22 closed-loop `Holding`. Instead, remaining viewers receive a
`hello` with `driver: false, has_driver: false, demoted: false` and must explicitly click
**Disarm** or reconnect (**Connect**) to claim control. The bridge stamps a per-process random `bridge_id` (`secrets.token_hex(8)`)
and a monotonic `driver_epoch` (incremented strictly on driver-seat transitions —
driver claim, takeover, and driver disconnect — never on serial link resets
while the same driver remains seated, so `hello` and telemetry epochs stay
aligned within a driver session) on both `hello` and telemetry messages, and sets
`demoted: true` only on explicit driver demotions and demoted-grace rejections
so reconnecting or bystander viewers never confuse prior-session acks or passive
broadcasts with post-takeover confirmation or demotion — and still recognize
fresh post-restart `ack`/`sync_ack` proof cleanly when `dog1-pi.service`
restarts and resets `driver_epoch` to 0 (`NEON-R33-1`, `OPUS-R33-1`,
`CARBON-R33-2`, `NEON-R34-1`, `CARBON-R34-1`, `OPUS-R34-1`, `OPUS-R37-1`). The bridge never makes
commands of its own, so if the app or the Wi-Fi drops, commands stop and the
Teensy holds within 300 ms (D22). A malformed text command, non-finite number,
or unexpected binary `/control` frame is dropped and counted in
`stats["rejected"]` without disconnecting the socket (OPUS-R4-5, CARBON-R5-5).
Any client can stop: a command with enable, resume, and clear_fault all off from a viewer
reaches the Teensy and makes that client the driver, so the old driver's next
enable cannot re-arm on the rising edge the supervisor arms on; both are told
by a new hello. A viewer's enable, resume, or clear_fault command still does nothing.
Telemetry is skipped for a client with 16 kB unsent (below `websockets`' 32 KiB
`write_limit`), so a stalled or vanished client cannot grow the bridge's memory
or pause the transport and block WebSocket keepalive (`ping_interval=5`,
`ping_timeout=5`, `close_timeout=2`), freeing a silent driver's seat in <= 12 s
instead of waiting for the kernel TCP retransmit timeout (Neon review
2026-12-02, M25; PI-MAJ-1).

**UART.** The bridge finds the tty that `dtoverlay=uart3` created from the
device-tree alias, so the `/dev/ttyAMA` number doesn't matter; `--serial`
overrides it. Bluetooth keeps the primary UART (D2).

**Memory.** Only the newest frame is kept, so a slow client skips frames
instead of queueing them, and the camera uses four buffers. A `/video` handler
also ends as soon as its client disconnects, even when no new frame arrives
(fixed in D30). The service unit
sets `MemoryMax=512M`, the `PI4_STREAMER_RSS_LIMIT_MB` budget. The pytest
suite measures peak RSS with the synthetic source.

**Shared values.** The Pi receives only `firmware/pi`, so `dog1_pi/config.py`
repeats the frame size, link baud and watchdog from `cad/parameters.py`. The
pytest suite checks that they match, and checks the Python link codec against
the C++ one byte for byte.

**Not testable on the Mac:** the picamera2 path, the hardware encoder's
throughput, the real UART3 and the Pi's temperature under load. The synthetic
source and a pseudo-terminal stand in for the camera and the serial port.

---

## D26. The simulator runs the firmware's code

The simulator does not reimplement the gait. `sim/firmware_lib.py` compiles
the firmware's Arduino-free sources (`kinematics`, `joints`, `link`, `gait`,
`sensing`, `safety`, `tx_pace`) plus a thin C wrapper, `firmware/host/dog1_host.cpp`, into a host
shared library with the firmware's warning flags (`-Wall -Wextra
-Wdouble-promotion -Werror`), and calls it through ctypes. So the gait that
walks in simulation, the IK, the joint limits and guard, the CoM shift, the
obstacle rule and forward-speed gating (`ObstacleStop::gateForwardSpeed`), and
the supervisor are the Teensy's code, line for line.

- **Build cache.** `sim/.build/<content hash>/`, git-ignored. The hash covers
  the resolved compiler path and `--version`, the flags, the sources, and the
  headers (including the generated `dog1_params.h`), so a change to `CXX` or
  `cad/parameters.py` rebuilds cleanly without deleting sibling hash folders.
- **What the simulator replaces.** CAN, the Teensy timers, the vendor sensor
  drivers and the XDrive position loops. MuJoCo position actuators capped at
  `JOINT_TORQUE_MAX` (9.4 Nm since D39; originally 12 Nm) stand in for the drivers; MuJoCo sensors stand in for the IMU,
  the range sensor and the foot contacts.
- **Needs a C++ compiler** on the host (Xcode command line tools on macOS).

---

## D27. MuJoCo model

`sim/model.py` writes the MJCF from `cad/parameters.py` each time the
simulator starts, so the model can't drift from the CAD. The generated file is
not committed. The spec layout lists `sim/dog1.urdf`, but URDF can't describe
the closed 5-bar, so dog1 uses MJCF; `python -m sim.model --write PATH` writes
it out for inspection.

**Legs.** Each leg is an ab/ad hinge along X at the D9 axis, carrying the
carrier and both pitch motors at their D12 clocks (rear carriers mirrored
fore-aft). Two coaxial crank hinges sit on the pitch axis, a passive hinge at
each crank tip carries the distal links, and a MuJoCo `connect` equality closes
the knee. The foot sphere sits at the D11 lateral offset. The 12 actuated joints
carry no MuJoCo `range` or `ctrlrange` hard stops (dog1 has no physical hard
stops, D43; OPUS-R4-7): the firmware joint guard and D44 arm-pose check are the
only joint limits, as on the robot, while actuator `forcerange` stays capped at
`JOINT_TORQUE_MAX`.

**Actuators.** Position actuators at the joints: kp 80 Nm/rad, kv 1 Nm s/rad,
force limited to `JOINT_TORQUE_MAX` (9.4 Nm since D39; originally the spec's 12 Nm peak), with 0.003 kg m^2 of armature for the
rotor inertia through the 9.6:1 capstan. They stand in for the XDrive position
loops. Timestep 1 ms, implicit-fast integration.

**Contacts.** Only the feet (squash balls, friction 1.0, slightly soft) and a
box hull for the torso, e-box, battery cradle and hip blocks collide, with the
floor and with obstacles. Part-to-part clashes are checked on the real CAD
solids (`cad/build_*.py`), not in the simulator.

**Mass.** 8.37 kg as first built, 7.53 kg since D33 (twelve 130 g motors instead of 200 g) *(updated to **8.94 kg** bottom-up CAD @ 75% fill + hardware in D59: 1.155 kg/corner, 0.800 kg/hip, 1.274 kg core)*: the spec's 8.3 kg CARA 2.0 target plus the D2 Pi 4
increase. Each corner gets its carrier structure, two pitch motors, four links
and a foot (0.835 kg as first built, 0.695 kg since D33); the torso gets the battery and adapter under the floor,
the e-box electronics, the hip blocks with the ab/ad motors, and the remainder
in the core. The inputs are in `cad/parameters.py`.

**Sensors.** IMU quaternion, gyro and accelerometer at the D8 IMU position; a
rangefinder along the D4 range sensor axis; a touch sensor around each foot;
the front camera at the spec mount, pitched 15 deg down. The camera's vertical
FOV, 80.7 deg, comes from the spec's 120 deg diagonal and the 16:9 image as a
rectilinear lens. The real Camera Module 3 Wide has some barrel distortion,
which the simulated camera does not model.

**Checks** (`python -m sim.model --check`): 12 actuators; model mass equals the
target; for 1200 random allowed poses the model's foot matches the firmware FK
within 0.1 mm and the knees close; 2 s standing on the firmware's neutral
stance holds the torso at 300 +/- 15 mm, within 2 deg, drifting under 10 mm,
with all four feet down and the joints under 80% of their torque limit.

---

## D28. Simulated walking run

`uv run python sim/dog1_sim.py --headless` runs the Teensy control loop on the
D27 model every 1 ms: IMU -> CoM shift and range sensor -> obstacle stop
(firmware sensing code), firmware trot gait -> firmware IK -> firmware joint
guard -> position actuators. The robot first settles standing for 0.5 s.

**Steps (amends spec check 6).** The spec runs `--steps 5000` and asks for at
least 5.0 m at 0.4 m/s or more. At the 1 ms timestep, which matches the 1 kHz
control loop, 5000 steps are 5 s, and 5 m in 5 s needs 1.0 m/s: above the gait's
600 mm/s command limit and CARA 2.0's 0.55 m/s. dog1 keeps every criterion and
walks 15000 steps (15 s) by default. `--steps 5000` still runs and reports the
distance shortfall rather than passing.

**Operator.** A forward command of 500 mm/s plus a heading hold,
wz = -1.0 x yaw error, stands in for the person steering; the firmware has no
heading controller of its own.

**Measured.** Forward distance along the starting heading; average speed =
distance / walking time; peak |pitch| and |roll| (plus peak 3D tilt); torso clearance = the lowest
point of any torso hull box (since D29 the hip block and ab/ad motor box) above the floor, the strictest
reading; guard rejections. A fall is a hull box touching the floor, the torso
below 150 mm or a 3D tilt over `TILT_FAULT_DEG` (45 deg, using the shared firmware
`bodyTiltRad`, D45). The script exits non-zero unless every
spec criterion passes.

---

## D29. Battery on top of the e-box (supersedes the D18 mounting)

**Why.** The first D28 run walked 6.45 m at 0.43 m/s without a fall, but the
under-floor cradle came down to 134.3 mm above the floor; the spec wants more
than 150 mm. D18 left the cradle only 2 mm clear at exactly 300 mm, and the
joints give a little under load: the torso stands at 293.5 mm and sinks about
11 mm more on two feet during the trot. Stiffer actuators would at best win
back a few millimetres, too thin a margin while the battery size is an
estimate. The spec's own baseline (section 2, CARA 2.0) is a "top e-box with
center battery", so the battery moves on top.

**Study (the model with only the battery box moved):**

| | Under the floor | On top |
|---|---|---|
| Walk, 15 s | 6.45 m, 0.430 m/s | 6.52 m, 0.435 m/s |
| Max tilt | 2.2 deg | 2.0 deg |
| Lowest torso point while walking | 134.3 mm (fail) | 188.8 mm |
| CoM above the floor at the nominal stance | 279.3 mm | 309.2 mm |

The 30 mm higher centre of mass made no measurable difference to tilt in the
trot. The lowest torso point is now the box around the hip blocks and the
ab/ad motors.

**Layout** (`cad/build_battery.py`):

- **Rails.** The same sleeve (open at -Y, adapter on the +X wall, strap
  through the ears) stands on two 12 mm rails along X at y = +/-43.6, over the
  e-box corner posts. They hold the sleeve 15 mm above the e-box lid
  (`CRADLE_RAIL_H`): sleeve z = 118-211 mm.
- **Fixing.** M3 x 25 screws through the rail ends and the lid go into the
  corner-post inserts, replacing the four lid screws.
- **Air.** The Pi 4 fan sits between the rails and exhausts into the 15 mm
  gap, out fore and aft (D2).
- **Lead.** The adapter lead drops through a 14 mm hole in the sleeve floor
  and a matching hole in the e-box lid at x = 50, next to the fuse and switch
  in the e-box.
- **Removed.** The D18 M4 holes and cable hole in the core floor.
- **Camera.** The cradle ends at x = 97.6, behind the lens at x = 195, so it
  stays out of the camera's view.

**Checks:** the rails stand on the lid; the fan lies between the rails; the
screws land on the corner posts; the lead hole clears the fan opening; the
cradle clears the core, e-box, lid, camera bracket, hip blocks and ab/ad
motors; the lowest fixed torso part is at least 150 mm up at the nominal
height (211.7 mm, the ab/ad motors); and the legs clear the cradle over the
workspace. The D28 walking run measures the dynamic clearance.

**D19 stays.** Its other reason, keeping the front and rear legs on one side
apart, does not depend on the battery.

---

## D30. Simulated camera

`sim/virtual_camera.py` renders the model's front camera (D27: spec mount,
15 deg down, 120 deg diagonal FOV) offscreen at 1280 x 720 and encodes JPEG
frames the way the Pi 4 streamer does (D25). The simulator server and the app
use the same frames.

**`--test` (spec check 8):**

- **Frame.** 1280 x 720 RGB; diagonal FOV within 0.5 deg of 120.
- **Pose.** The lens at (195, 0, 65) mm in the body frame, pitched 15 deg down,
  pointing straight ahead.
- **Content.** Sky at the top of the frame and floor in the lower centre.
- **Live.** Frames taken 0.3 s apart while the robot trots must differ.
- **Pipeline.** The frames go through the Pi software's own frame slot and
  `/video` WebSocket (`firmware/pi/dog1_pi`), arrive byte for byte, decode back
  to 720p and stay within 28 dB PSNR of the render.

**Model hull change (amends D27).** The hip block contact box in the model
reached z = +50 mm along its full length (x = 160-244), so it sat in front of
the lens. On the real part only the 8 mm end plate, behind the lens and beside
the core, rises that high; everything ahead of it is at or below the spine top
(z = -6). The model box now tops out at the spine top. The lowest torso point
and the walking results are unaffected (rerun in the same commit).

**Pipeline fix (amends D25).** The first `--test` run hung. `Bridge._video()`
only noticed a disconnected client when it next tried to send, so with no new
frame the handler waited forever and `server.wait_closed()` never returned. On
the Pi the camera never stops publishing, which hid the bug, but a dropped
client could still leave a stuck handler behind. The handler now waits for the
next frame or the client closing, whichever comes first. The camera test caps
the pipeline stage at 30 s, so a regression fails instead of hanging.

**Not modelled:** the lens's barrel distortion, autofocus, exposure, motion
blur and sensor noise.

---

## D31. Simulator server

`uv run python sim/sim_server.py` serves the simulated robot on
`ws://127.0.0.1:8765/video` and `/control`, so the app drives it exactly as it
drives the robot.

- **Same server code.** The WebSocket endpoints are the Pi's own `Bridge`
  (D25). Where the Teensy would be, the simulated robot sits on the other end
  of a socket pair carrying the D23 link bytes, so the JSON protocol, the
  driver/read-only rule and the link codec are all exercised.
- **Same firmware logic.** The firmware's supervisor (D22) is added to the
  host library and runs the command watchdog, the enable-edge arming and the
  Holding state. Gait, IK, guard, CoM shift and obstacle stop run as in D28.
  The simulated drivers always report healthy (no driver faults), while pose
  (D44), tilt, and following-error (D45) faults run through the firmware
  supervisor as on hardware.
- **Real time.** Physics, firmware logic and the camera run on one thread
  paced to the wall clock. Rendering is skipped when the host is late, and if
  the host falls more than 250 ms behind, the time is dropped and counted.
- **Idle differs from the robot.** On the robot, Idle and Fault make the
  drivers go limp. The simulator holds the last joint targets instead, as if
  the robot stood on a stand: a limp model collapses into a heap that tells
  the app nothing. The app shows the mode either way.
- **`--obstacle MM`** places a 100 x 600 x 300 mm box that far ahead of the
  start, to show the range sensor stop.

The check for this step drives the server in real time with a box 1.5 m
ahead: a 720p frame arrives; arming and trotting moves the dog; the obstacle
stop holds it short of the box; when commands stop it holds within 0.6 s;
enable without a fresh edge does not restart it; a re-arm lets it back away.

---

## D32. Control app

**Stack.** Plain browser ES modules in `app/src`, with no build step and no npm
dependencies. `app/serve.mjs` (Node 22+) serves them: run `npm start` in
`app/` or `node app/serve.mjs`, then open `http://127.0.0.1:8080/`. Add
`?robot=ws://HOST:8765` to point at the robot's Pi 4; the default is port 8765
on the page's host, which is where `sim/sim_server.py` listens. The app speaks
the D25 protocol, so it can't tell the robot from the simulator.

**Commands.** While it is the driver, the app sends a command every 50 ms
(`APP_COMMAND_PERIOD_MS`), six per 300 ms watchdog period. Closing the tab or
losing the link stops the commands, so the robot holds (D22).

- **Arm** from `Idle` sends two disabled commands, then enabled ones: the rising
  enable edge the supervisor needs to leave `Idle`. Pressing **Arm** while in
  `Holding` keeps `enable` true and sends a rising `resume` edge (`resume: false`
  for two commands, then `resume: true` for two commands, then `false`) so the
  robot transitions directly `Holding -> Active` without dropping to limp `Idle`
  (NEON-R5-1). Every outgoing driver command carries a monotonic positive integer
  `seq`, which the Pi bridge maps onto the D23 UART `seq` byte and translates
  back from Teensy's `cmd_ack`/`sync_ack` into telemetry JSON `"ack"` and
  `"sync_ack"` (emitting `null` before the active driver's first ack or across a
  Teensy reset). Every rising `enable: false -> true` from `Idle` and every
  rising `resume: false -> true` from `Holding` or paused/unstarted-prelude `Active`
  (`arm.arm("holding")`, `arm.arm("active")`, `adoptHolding()` — `adoptActive()` is
  removed so every armed entry is causally confirmed, NEON-R28-2, CARBON-R28-2) arms
  a causal `armConfirm` record (`{ pendingMode, cmdSeq, sinceAt }`) and records
  `armStartSeq` (also latched immediately on Ticks 1–2 of `"resuming"` as soon as
  `enable: true` leaves onto the wire, with `armIfNeutral()` clearing stale
  `armStartSeq` and `expireUnconfirmedArm()` passing `unconfirmedPowerSeq` on
  stale abort — never falling back to already-acked `armStartSeq`, so pre-outage
  buffered `Holding`/`Active` frames cannot bypass `awaitingSync` without
  `sync_ack`, `CARBON-R31-3`, `NEON-R45-1`) that keeps **Arm** idempotent and suppresses pre-command stale
  `Idle`/`Active`/`Holding` frames until resolved (OPUS-R21-2, OPUS-R26-1,
  CARBON-R26-1, OPUS-R27-1, CARBON-R27-1, NEON-R27-1, CARBON-R27-2):
  1. **Confirmed:** telemetry reports the post-command armed mode
     (`Active`/`Holding` for `pendingMode === "idle"`, or `Active` for
     `pendingMode === "holding"`) **with causal `ack >= cmdSeq`**, clearing
     `armConfirm`; and whenever causal `Active(ack >= armStartSeq)` arrives
     (during `resuming` Ticks 1–2 for `arm("active")` / `adoptHolding()` or
     after the Tick-3 resume edge, strictly on `Active` and never on causal
     `Holding` or pre-Tick-1 frames), `arm.confirm()` settles `ArmSequencer`
     out of `"resuming"` into `"on"` (`CARBON-R46-1`, `CARBON-R47-1`,
     `OPUS-R47-2`, so no late unsolicited `resume: true` edge can fire into a
     subsequent `Holding` stall past D22's 300 ms watchdog, and stale
     telemetry, `Idle`, or fresh `Holding` never abort an already-confirmed
     `Active` session, leave `#drive-readout` stuck on `"resuming"`, disable
     `#arm`, or fabricate `"Arm not confirmed"` / `"Arm confirmed late"`
     notices), while `armConfirmedAck = true` latches on `ack >= armFirstSeq`
     (so a subsequent `ack: null` `Idle` still disarms on genuine Teensy
     brownout/reset, MAJOR-3). Once confirmed `Active`, if downlink telemetry
     goes stale (`>= 500 ms`), the app keeps the confirmed session alive with
     `enable: true, resume: false` keepalives (never aborting or dropping limp)
     but zeroes commanded velocity (`vx = vy = wz = 0`) and drops `trot` to
     `stand` (preserving `joint` targets) so held keys or sticks never drive
     blindly into a stalled downlink (`OPUS-R53-1`). Stale pre-command frames with `ack < cmdSeq` (or `ack === null`
     before confirmation of an initial Arm from `Idle`) never confirm `armConfirm`,
     never trigger `leftArmed`, and never re-enable automatic `enable: false`
     keepalives; a Teensy brownout/reboot `Idle` (`ack: null`) arriving after
     the current driver session observed a valid causal ack (`sawDriverAck`) in
     confirmed `Active`/`Holding` during an unconfirmed `Holding -> Active`
     resume is never suppressed as `isPreArmFrame` — it disarms local `arm.state`
     immediately via `leftArmed` (even when preceded by a suppressed pre-resume
     `Idle` frame, since `leftArmed` checks `prevConfirmedMode` and pre-resume
     frames preserve `lastConfirmedMode`, covering both brownouts and causal
     `Idle(ack >= armStartSeq)` during `resuming` Ticks 1–2) and resets armed
     joint edits (`CARBON-R29-3`, `CARBON-R31-3`, `CARBON-R33-3`, `CARBON-R34-2`), while
     `lastConfirmedMode` also clears stale armed edits on pre-resume `Idle`
     frames (`ack < armStartSeq`) and during `awaitingSync` while preserving
     disarmed pre-arm edits across stale pre-Arm `Active -> Idle` frames
     (`OPUS-R28-1`, `NEON-R28-3`).
  2. **Causal non-confirmation:** telemetry reports `Idle` or `Holding` with
     `ack >= cmdSeq` (causal proof Teensy applied our rising-edge command and
     stayed disarmed/Holding), immediately disarming locally, updating the
     notice to `"Arm not confirmed: robot still Idle"` or `"Arm not confirmed:
     robot still Holding"`, keeping `allowDisarmSend = false` in `Holding`, and
     safely re-enabling **Arm** for retry.
  3. **Causal sync barrier on timeout or stale telemetry:** if telemetry goes
     stale (`>= 500 ms`) during an `"arming"`/`"resuming"` prelude or while
     `armConfirm` is active, or `arm_confirm_ms` (500 ms =
     `COMMAND_TIMEOUT_MS + DRIVER_FEEDBACK_TIMEOUT_MS`) elapses without
     `ack >= cmdSeq` (e.g. a 700–3000 ms buffered downlink queue or dropped
     uplink packet), the app immediately pauses locally (`arm.disarm()`,
     `armUnconfirmed = true`, `allowDisarmSend = false`, stopping both
     `enable: true` drive streaming and any `enable: false` keepalives), locks
     **Arm** disabled behind `awaitingSync`, and sends a side-effect-free
     `{"type": "sync", "seq": ...}` probe (retried every 250 ms while paused).
     **Arm** stays disabled across any lagging pre-command `Idle`/`Holding`/
     `Active` frames (with `awaitingSync` exclusively owning resolution so
     `leftArmed` never preempts causal `Idle` resolution and non-causal frames
     never overwrite `lastConfirmedMode`, `NEON-R35-1`, `CARBON-R35-1`) until
     causal proof (`ack >= cmdSeq` or `sync_ack >= awaitingSync.syncSeq`, or
     `Active`/`Holding` after an aborted zero-command `Idle` prelude / `Idle`
     reconnect with `requireSync: false`) resolves either (a) late armed
     confirmation (clearing `awaitingSync` and `armStartSeq` — plus
     `unconfirmedPowerSeq` once `sync_ack`- or `ack`-proven — so subsequent
     `Idle` frames with `ack < old armStartSeq` still transition cleanly via
     `leftArmed`, keeping commands paused with `"Arm confirmed late (link stall):
     ..."` and letting **Arm** resume without `enable: false`, `CARBON-R35-2`),
     or (b) confirmed `Idle`/`Holding` (clearing `awaitingSync`, clearing
     `unconfirmedPowerRisk` on `Idle` and `unconfirmedPowerSeq` on `sync_ack`-proven
     `Holding`, setting `"Arm not confirmed: robot still Idle"` or `"robot still
     Holding"`, and re-enabling **Arm**, `NEON-R35-1`, `NEON-R36-3`).
  Structurally, `currentCommand()` never emits an automatic background
  `enable: false` keepalive while `arm.state === "off"` and live telemetry
  reports `Active` or `Holding` unless the operator explicitly pressed
  **Disarm** (`localDisarmPending`), and defense-in-depth prelude guards still
  abort any `"arming"` prelude immediately if `Active`/`Holding` arrives
  (CARBON-R25-2, CARBON-R26-2, NEON-R26-1). Every explicit **Disarm** while
  armed, before first telemetry arrives (`telemetry === null`, `NEON-R31-2`),
  as a non-driver viewer in any mode (even while observing lagging `Idle` or
  `Fault` that may race an active driver's concurrent Clear fault + Arm,
  preserving disarmed pre-arm slider edits, `NEON-R32-2`, `NEON-R33-2`,
  `CARBON-R33-1`),
  arming, resuming, armed (`arm.state !== "off"`), paused (`armUnconfirmed`), or
  carrying `unconfirmedPowerRisk`
  (even when telemetry is still lagging `Idle`) latches `localDisarmPending`
  and `localDisarmSeq`, clears armed joint-slider edits immediately on the first
  Disarm click (preserving post-Disarm edits on repeat presses, CARBON-R15-1,
  CARBON-R28-3), keeps sending `enable: false` retries across lagging
  `Active`/`Holding` frames, appends `"Disarm not confirmed: robot still Active/Holding"`
  to `#drive-readout` while fresh telemetry is still powered (or `"Disarm not
  confirmed: waiting for robot state"` while waiting for first telemetry or
  causal post-Disarm `Idle`,
  or `"Disarm not confirmed: telemetry lost"` when prior telemetry goes stale, `OPUS-R29-3`,
  `CARBON-R30-1`, `NEON-R31-2`), appends `"robot Holding: press Arm to resume"` if fresh
  `Holding` arrives while `arm.state === "on"` with no in-flight `armConfirm`
  (prioritizing `"robot state unknown: telemetry lost"` over any stale
  non-`"telemetry lost"` `armNotice` — and over powered `Active`/`Holding`
  readouts whether `arm.state` is `"on"` or `"off"` — whenever telemetry goes
  stale, and clearing contradictory `robot still Idle/Holding` notices on
  powered telemetry, `OPUS-R28-2`, `OPUS-R29-3`, `NEON-R30-3`, `NEON-R47-1`,
  `CARBON-R47-3`), tracks `unconfirmedPowerRisk` once
  `enable: true` leaves onto the wire (or `Active`/`Holding` telemetry arrives)
  and `unconfirmedPowerSeq` (paired with `powerArmEdgeSeq` on every rising
  Idle->Active `enable` or Holding->Active `resume` edge — retired immediately
  on any non-`Idle` telemetry with `ack >= powerArmEdgeSeq` so an already-accepted
  edge never trips `idleEdgeRejected` on later pre-arm `Idle` frames,
  `NEON-R44-2`, `OPUS-R44-3` — and `powerSyncSeq` on the first driver `sync`
  probe sent while unresolved own-arm intent is active, cleared whenever a
  fresh driver `enable: true` leaves onto the wire so stale prior `sync_ack`
  never breaks demotion/reconnect/timeout barriers, `NEON-R44-1`, with both
  preserved across `disarmNow()`) until driver telemetry causally retires
  it via any of the four FIFO causal proofs — `ack >= unconfirmedPowerSeq`,
  `sync_ack >= powerSyncSeq` (also retiring `priorLinkPowerRisk`),
  `Idle(ack >= powerArmEdgeSeq)`, or `isRebootIdleFromArmed` (gated on
  `powerSyncSeq === null`, with `sawDriverAck` gated on
  `unconfirmedPowerSeq === null`, `CARBON-R43-2`) — latches
  `armConfirmedAck = true` on any non-`Fault` frame with
  `ack >= armFirstSeq` (where `armFirstSeq` anchors the current Arm/Resume
  attempt's first energizing `cmdSeq` from resume Tick 1 and is preserved —
  along with any Tick 1–2 `armConfirmedAck` — across the Tick 3 resume edge
  while `armStartSeq` advances to Tick 3 to keep gating non-null pre-resume
  acks, so once a non-`Fault` frame with `ack >= armFirstSeq` or
  `isRebootIdleFromArmed` via `sawDriverAck` has been observed, every pre- and
  post-Tick-3 serial-bounce or Teensy-reboot `Idle(ack: null)` across all RTT
  timings is never misclassified as `isPreArmFrame`, triggers `leftArmed` disarm
  cleanly, and emits zero post-`Idle` `enable: true` frames; otherwise a
  pre-causal-ack reboot `Idle(ack: null)` stays `isPreArmFrame`, the attempt
  continues until `arm_confirm_ms` after the Tick-3 resume edge (plus up to one
  confirm-check tick — `telemetry_period_ms`, `command_period_ms`, or the
  `100 ms` `everyTenth` poll — so up to `arm_confirm_ms` + 2 command periods +
  confirm-check cadence after the reboot `Idle`: measured up to `590 ms` and
  `<= 11` post-`Idle` `enable: true` frames under 20 ms telemetry / 50 ms
  command cadence at current limits, or bounded by `arm_confirm_ms` + 2 command
  periods + `100 ms` poll cadence), and then pauses for `sync_ack` recovery with
  `unconfirmedPowerRisk` still latched until `sync_ack` resolves and clears
  `unconfirmedPowerRisk` — while emitting zero `enable: false` frames and
  relying on the Teensy firmware (`firmware/include/safety.h`,
  `firmware/src/safety.cpp`, D22), which boots with `enable_ = true` and only
  arms out of `Idle` on a rising edge so repeated `enable: true` frames never
  re-arm (`CARBON-R43-1`, `OPUS-R44-1`, `OPUS-R45-1`, `OPUS-R46-3`), clears
  `unconfirmedPowerRisk` only on strict causal `Idle`/`Fault` confirmation
  through the single unified `Fault` and Block 6 paths (with `disarmConfirmed`
  and Blocks 1–2 clearing their latches and letting `Fault`/Block 6 perform the
  same-frame clear under `driverIdleSafe` / `viewerIdleSafe`, `CARBON-R43-3`,
  `OPUS-R43-1`, `OPUS-R43-2`, `NEON-R44-3`) — preserving `priorLinkPowerRisk`
  (`{ label, driverEpoch, bridgeId, unconfirmedArm }`) across `connect()` clicks
  (`"reconnecting: ... (may still be powered)"`) without inflating an existing
  `priorLinkPowerRisk.driverEpoch` on links that sent no `enable: true`, until
  fresh causal `Idle`/`Fault` telemetry arrives on the new link (`OPUS-R31-1`,
  `CARBON-R35-1`, `OPUS-R37-1`) — arming
  a side-effect-free causal `sync` barrier on driver `hello` unconditionally with
  `requireSync: true` for every `priorLinkPowerRisk.unconfirmedArm` reconnect
  (whether `label` is `Active`/`Holding` or `null` after an unconfirmed `Arm` from
  `Idle`, so buffered pre-sync `[Holding/Active(ack: null), Idle(ack: null)]` frames
  cannot prematurely clear `awaitingSync`, drop power warnings, unlock **Arm**, or
  emit an uncommanded `enable: false` limp drop before `sync_ack >= syncSeq`,
  `NEON-R38-1`), excluding `awaitingSyncProven` (`sync_ack >= awaitingSync.syncSeq`)
  from `isPreArmFrame` so late `sync_ack`-proven `Active`/`Holding` confirmations
  promote pre-arm joint-slider edits and set `sawDriverAck = true` for subsequent
  Teensy brownout detection (`NEON-R38-2`), and defines `hasUnconfirmedOwnArm()`
  as the exact 3-term causal predicate
  `Boolean(priorLinkPowerRisk?.unconfirmedArm || unconfirmedPowerSeq !== null || demotedUnconfirmed)`
  (clearing `unconfirmedPowerSeq` on non-driver `hello` after latching
  `demotedUnconfirmed`, and carrying `demotedUnconfirmed` into
  `unconfirmedPowerSeq = localDisarmSeq` on viewer-Disarm promotion to driver so
  all three terms remain mutually orthogonal and zero-enable prelude aborts,
  zero-send `Holding` clicks, late-confirmed Arms, and non-causal disarmed
  frames never fabricate `demotedUnconfirmed` or reconnect `requireSync`
  barriers, `NEON-R43-1`, `CARBON-R43-2`), latching `demotedUnconfirmed` on
  viewer `hello` strictly when demoted with `wasDriver && hasUnconfirmedOwnArm()`
  or on viewer reconnect carrying own `priorLinkPowerRisk.unconfirmedArm` (never on
  passive bystander broadcasts or grace-period `enable: false` rejections after
  causal retirement, `NEON-R36-2`, `OPUS-R36-1`, `CARBON-R37-2`, `CARBON-R38-2`),
  clearing `unconfirmedPowerEpoch` and `unconfirmedPowerBridgeId` on non-driver
  `hello` whenever `!demotedUnconfirmed` (`NEON-R42-1`), keeping
  own-intent `(bridgeId, driverEpoch)` separate from passive viewer-observed
  `Active`/`Holding` frames, retiring stale `demotedUnconfirmed` once a post-epoch
  (or post-bridge-restart) causal `ack`/`sync_ack` arrives in any mode (`Active`,
  `Holding`, `Idle`, or `Fault`, even during a grace-period viewer Disarm while
  keeping `unconfirmedPowerRisk` and `localDisarmPending` intact until Block 6 or
  grace-rejection `hello`, `CARBON-R37-2`, `CARBON-R38-1`), and immediately
  calling `clearPowerRisk()` on grace-rejection `hello(driver: false, demoted: true)`
  unconditionally when `state.telemetry.mode === "fault"` (FIFO WebSocket delivery
  from `Bridge` plus `_demoted.clear()` on any peer `enable: true` after **Clear fault**
  makes post-rearm grace rejection impossible, `CARBON-R40-1`), on a causal
  driver `Fault` (`ack !== null || sync_ack !== null`, any epoch: clearing both
  current-session and prior-link carried-over power risk because `Bridge`
  takeover/disconnect `_reset_acks` precedes `hello(driver: true)` and the first
  post-reset `ack`/`sync_ack`, so UART FIFO guarantees every older energizing
  frame was processed before the firmware-latched `Fault`, `NEON-R41-1`,
  `OPUS-R42-2`) or causal driver `Idle` (`ack !== null || sync_ack !== null || isRebootIdleFromArmed`,
  `NEON-R43-2`) with zero
  unresolved `enable: true` commands (`unconfirmedPowerSeq === null`) while
  keeping `localDisarmPending` and `#arm`/`#clear-fault` gating active until
  `ack >= localDisarmSeq`, or when
  `demotedUnconfirmed` is already retired and `state.telemetry` holds a causal
  `Idle` frame with `ack`/`sync_ack` at or after `helloEpoch` (whether the in-flight unconfirmed
  `enable: true` / Arm / Resume originated from `Idle`, `Holding`, or `Active`,
  never conflating `unconfirmedArm` with `label === null` in either causal
  barriers or UI copy — `reconnectPowerNotice()` and `renderDriveReadout()` gate
  `"prior Arm unconfirmed"` / `"Arm was not confirmed"` strictly on
  `hasUnconfirmedOwnArm()` / `priorLinkPowerRisk?.unconfirmedArm`, using neutral
  `"robot state unconfirmed (may still be powered)"` / `"waiting for robot state"`
  wording otherwise, `NEON-R43-2`), so lagging pre-Arm
  `Idle(ack: null)` or buffered `[Holding/Active, Idle(ack: null)]` frames
  stamped with a post-demotion `driver_epoch` on Pi UART receipt never clear
  power warnings, unlock **Arm**, or emit uncommanded `enable: false` limp drops
  (`NEON-R32-1`, `CARBON-R35-1`, `OPUS-R36-1`, `NEON-R37-1`), strictly
  requiring a post-epoch (or post-bridge-restart) causal `ack`/`sync_ack` (never
  unacked `prevMode -> Idle(ack: null)` transitions, same-epoch pre-Arm acks, or
  stale `sync_ack` while the prior socket is still `Bridge.driver`, `NEON-R33-1`,
  `OPUS-R33-1`, `NEON-R37-1`, `OPUS-R37-1`), or `Fault` for demoted/reconnected
  viewers rather than a wall-clock debounce (`NEON-R31-3`, `NEON-R32-1`), and
  routing `allowDisarmSend`, `leftArmed` (pausing behind `pauseForCausalSync`
  whenever an unacked `enable: true` is still in flight behind `Idle`, resetting
  armed joint-slider edits to the `Idle` snapshot per D32 / `CARBON-R15-1` so a
  subsequent late-confirm joint-mode resume targets that reset pose rather than
  carrying pre-pause armed slider edits, `CARBON-R37-2`, `OPUS-R38-1`), and
  general `Idle` power-risk clearing through one unified causal predicate
  (`viewerIdleSafe` for non-driver viewers, `OPUS-R35-1`, `NEON-R37-1`, and
  `driverIdleSafe` for drivers after FIFO causal retirement,
  `CARBON-R31-3`, `CARBON-R37-2`, `CARBON-R43-2`) — while dropping held drive inputs (`dropDrive()`)
  across every disarm, armed-exit, pause, and non-confirmation transition
  (`pauseForCausalSync()`, `Fault`, Block 1 causal Arm non-confirmation, Block 2
  `awaitingSync` causal resolution, Block 4 prelude abort, Block 5 `leftArmed`,
  demotion, disconnect, `disarmNow()`, and `connect()`) and clearing a dedicated
  `readoutCommand` across those transitions (with `disarmNow()` replacing it via
  immediate `sendNow()` when connected, and `armIfNeutral()` clearing it
  unconditionally) so held drive keys and stale pre-pause or pre-abort
  gait/velocities never stay latched into Idle keepalives, block subsequent
  **Arm** clicks, or reappear in `#drive-readout` on **Arm** or **Clear fault**
  clicks (`CARBON-R36-2`, `CARBON-R37-3`, `NEON-R38-3`, `CARBON-R38-3`,
  `OPUS-R38-2`, `NEON-R39-2`) — so
  WebSocket disconnect (`"link lost: ... (may still be powered)"` / `"link lost:
  Arm was not confirmed (robot may be powered)"`), reconnect attempts, and viewer demotion (`"viewer
  only: ..."` / `"viewer only: prior Arm unconfirmed ..."`) never drop power
  warnings even before the first `Active` frame returns (`NEON-R29-3`,
  `CARBON-R30-1`), ignores unrelated `/video` socket `open`/`error`/`close`
  status events and unsolicited bystander `hello(driver: false, demoted: false)`
  broadcasts while already a connected viewer so in-flight viewer Disarm
  takeover latches survive until `hello(driver: true)` (`NEON-R30-1`,
  `CARBON-R33-2`), clears
  non-driver `localDisarmPending` on driver demotion or explicit
  `hello(driver: false, demoted: true)` (never on pre-takeover `Idle` or `Fault`
  arriving before `hello(driver: true)` without causal `ack >= localDisarmSeq`,
  `NEON-R29-4`, `CARBON-R29-2`, `NEON-R31-4`, `CARBON-R33-1`), and keeps **Arm**
  and **Clear fault** disabled until causal `Idle` or `Fault` with
  `ack >= localDisarmSeq` confirms the disarm took effect (`NEON-R27-2`,
  `CARBON-R27-1`, `OPUS-R27-1`, `CARBON-R33-1`, `NEON-R39-1`).
- **Disarm** sends enable off, and the robot goes Idle. A dropped connection
  also disarms the app, so reconnecting never re-enables by itself; when
  reconnecting to a standing robot in `Holding`, the app suppresses automatic
  disarmed keepalives until telemetry confirms `Idle`/`Fault` or the operator
  explicitly presses **Arm** or **Disarm** (NEON-R5-1).
- **Clear fault** sets the clear bit for five commands.

**Driving.**

- **Gait picker:** stand, trot and joint.
- **Keyboard:** W/S, A/D and Q/E drive, T trots, Space stands (unless a button
  has keyboard focus, so Tab + Space on Disarm still disarms), Enter arms and
  Esc disarms. Esc works whatever has focus, the gait picker and text boxes
  included; Enter arms only when no control has focus, so Enter on a focused
  button presses that button. Only text boxes (`#robot-url`) treat W/A/S/D/Q/E,
  T, and Space as text input: `#gait` and range sliders leave arrow/Home/End/Enter/Tab
  navigation to the native control while drive keys, T, and Space act directly
  (so a no-op click on `#gait` never swallows Space-to-stand or drive keys, and
  `<select>` typeahead never hijacks drive letters). Pointer clicks on the action
  buttons and pointer-initiated changes on `#gait` blur the control, while
  keyboard focus on buttons and `#gait` stays put (OPUS-R21-3, CARBON-R22-1,
  OPUS-R22-3). Every disarm (Esc, the button, gamepad B) sends
  enable off at once instead of at the next 50 ms tick (Neon review 2026-12-02,
  C30).
- **Gamepad** (Gamepad API, standard mapping): left stick drives, right stick
  turns, and A/B/X/Y arm, disarm, stand and trot. The gamepad overrides the
  keys while a stick is outside the 12% deadzone. Drive commands, gamepad
  polling, and `armIfNeutral()` stick checks are gated off whenever the page is
  unfocused (`document.hidden || windowBlurred || !document.hasFocus()`, with
  `windowBlurred` seeded from `!document.hasFocus()` on startup and `wireInput()`),
  zeroing drive and clearing `padKey` so a frozen pre-blur stick snapshot never
  resumes driving or corrupts `state.pad` on blurred `#arm` clicks, and unfocused
  button presses cannot arm even when the page loads unfocused (NEON-R23-2,
  OPUS-R24-2, CARBON-R24-2, CARBON-R24-3). Buttons latch on initial connect, reconnect
  after a dropout (`gamepaddisconnected` / `gamepadconnected`), pad switch, tab
  return (`visibilitychange`), window blur/focus, or link reconnect so a button
  held across a dropout or focus change requires release-before-press and never
  triggers a fresh Arm (OPUS-R21-4, NEON-R22-1, OPUS-R22-1, NEON-R23-3).
- **Speed slider:** scales both inputs to a fraction of the gait limits.

**Per-joint control.** In joint mode, 12 sliders start from the telemetry
joint readings and, while disarmed (`idle` or `fault`), follow live readings on
each leg until the operator edits that leg's sliders (and resume following live
readings whenever leaving armed control via Disarm or Fault, whenever pre-arm
edits promoted into live `Active`/`Holding` control terminate via remote Disarm
demotion or disconnect, or whenever an in-flight arm attempt with armed slider
edits terminates via Fault, remote Disarm demotion, disconnect, or causal
`Idle` non-confirmation before the first `Active`/`Holding` frame arrives —
clearing `armedLegEdited` across every armed/in-flight termination path and on
settled `Idle` (`mode === "idle" && arm.state === "off" && !armUnconfirmed`,
covering post-demotion viewer edits made while observing a pre-Arm `Active`
frame) while gating armed classification in `setJoint()` on a connected link
without `localDisarmPending` so post-Disarm and intentional disarmed pre-arm
edits survive subsequent refused Arm attempts, and resetting unedited
null-reading legs via `resetJointLegToTelemetry()` whenever transitioning from
a live powered `prevTelMode` (`Active`/`Holding`) into `Fault` or `Idle` even
when `awaitingSync`/`isPreArmFrame` kept `lastConfirmedMode` `null`/`"idle"`
or during `localDisarmPending` while preserving intentional disarmed edits
where `legEdited[l] === true`, `CARBON-R36-1`, `NEON-R37-2`, `CARBON-R37-1`,
`OPUS-R37-2`, `OPUS-R38-1`, `CARBON-R46-2`). The app checks each leg
against the same per-joint, D12 and D19 limits as the firmware. If a leg's
measured reading while disarmed is outside the running limits, the app projects
that leg's starting target to the nearest allowed pose (unless the operator has
edited its sliders) and warns according to D44: within the D44 arming band
(`ARM_POSE_SCALE`), arming will settle it to that nearest allowed pose (or to
the edited slider pose); outside the D44 arming band, arming will refuse and
fault `pose` so the leg must be moved back by hand first. The pre-arm warning
derives directly from live telemetry while disarmed (`driverDisarmPending() || DISARMED_MODES.has(mode)`,
without `forceDisarmed` overrides so a viewer clicking **Disarm** during `Active`/`Holding`
never flashes or flickers a D44 pose-fault warning before `hello(driver: true)` seats it as
driver, `CARBON-R40-2`), so moving a leg back inside
the limits clears it (and `syncJointsFromTelemetry` re-syncs an unedited leg's
sliders and target under the same `driverDisarmPending() || DISARMED_MODES.has(mode)`
predicate so driver sliders track live readings mid-Disarm while unseated viewer
sliders hold until `hello(driver: true)`, `OPUS-R41-2`), moving
it back outside re-warns, and arming or leaving joint mode clears it. While
adjusting sliders, a leg moved outside the limits keeps sending its last allowed
pose, with a warning, instead of sending a pose the firmware guard would reject.
The guard stays the authority.

- **Where the limits come from.** `app/src/limits.json` is generated from
  `cad/parameters.py` by `app/gen_limits.py`. Because the app has no build
  step, the file is committed, and `gen_limits.py --check` fails when it is
  stale.

**Video.** The app draws each JPEG from `/video` on a canvas with
`createImageBitmap`. It keeps only the newest frame, so a slow decode skips
frames instead of queueing them. The spec's "live WebRTC camera view" became
JPEG over WebSocket in D25.

**Guards (Neon review 2026-12-02, M25).** The gamepad is read when each command
is built, not only on animation frames (which stop in a hidden tab while commands
go on), and a hidden page drives nothing. Arm does nothing while a drive key is
held or a stick is off centre. Joint mode needs a full set of telemetry readings
under 500 ms old. Reconnecting starts in stand with no old readings, and a
replaced connection's late events no longer touch the new one. The joint table
shows degrees, as the sliders do, a dash for a missing or bad reading, and the
panel says STALE when telemetry stops for 500 ms.

**Telemetry panel.** Mode (with the Holding hint), fault and node, obstacle
stop, the four foot contacts, roll and pitch, range and self-test.

**Tests.**

- `app/test/main_guards.test.mjs` covers the control-app safety state machine,
  reconnect cleanup, joint-slider guards, and closed abstract-state BFS
  harnesses over finite simulation quotients (sequence numbers collapse to
  causal-order, floor, wire-order `syncAfterCmd`, per-candidate edge-ack, and
  tier-3 `fallbackPreSeq` predicates; Parts A and D both track exact saturated
  timer ages — telemetry age capped at `500 ms`, `armConfirm` deadline age
  capped at `arm_confirm_ms = 500 ms`, and `awaitingSync` retry age capped at
  `250 ms` — alongside `armNotice` and `readoutCommand` so Parts A, C, and D
  each form a closed, forward-stable simulation quotient with 0 observable
  splits, 0 two-step Q1 forward-stability splits, and 0 quotient splits across
  Part B's 500,000-step fuzzer and Part D's 80,000-step fuzzer, `OPUS-R47-1`,
  `CARBON-R47-2`, `NEON-R48-1`, `CARBON-R48-1`, `OPUS-R48-1`; all three close
  without truncation, `truncated === false`:
  Part A 24-action causal/reconnect/demotion 281,529 abstract states / 6,756,696
  transitions (4,530,512 non-self-loop transitions) at max depth 39 < 99
  (253,419 post-reset pre-existing cmd acks, 105 post-reopen `Holding -> Arm ->
  Idle(ack < unconfirmedPowerSeq)` pause edges, 43,182 post-serial-reopen
  `Holding(ack: null) -> Fault(ack: null)` edges, 53,015 total driver
  `Holding(ack: null) -> Fault(ack: null)` edges, and 55,076 fresh-telemetry
  `arm_confirm_ms` deadline expiry edges, including guarded `clearFault` 5-command
  countdown and non-Fault reset verification, `OPUS-R49-1`), plus 500,000-step
  seeded Part B
  fuzzing (5,000 seeds x 100 steps) and strided two-step Q1 checks; Part C
  passive viewer 72 states / 792 transitions (368 non-self-loop transitions)
  with 100% two-step Q1 verification; Part D joint sliders 39,041 states /
  585,615 transitions (392,719 non-self-loop transitions) at max depth 35 < 99
  with strided two-step Q1 and 80,000-step fuzz verification;
  both Part A `abstractKey` and Part D `sliderKey` distinguish
  `resuming:${count}:${resumeHigh}` and `lastCommand.resume` (`CARBON-R46-1`);
  exact deterministic equality assertions on these state counts, non-self-loop
  edge counts, and post-reset/deadline transition counters — plus a doc-parity
  test pinning these figures in `docs/decisions.md` against `BFS_PINS`
  (`NEON-R45-2`, `CARBON-R45-1`) and pure wire-level oracle
  `!env.ownEnableUnresolved` equivalence checks on `demote`, `reconnectDriver`,
  `reconnectViewerSameEpoch`, and causal driver `Fault`/`Idle` mid-Disarm without
  `main.js`-latch carve-outs — reject narrower environment models, unreviewed
  model-size drift, and oracle regressions — `OPUS-R41-1`, `OPUS-R42-1`,
  `CARBON-R43-3`, `OPUS-R43-2`). Part A models
  `Bridge._reset_acks(link_reset=True)` on serial loss and reopen
  (unrestricted post-ack `Holding(ack: null, sync_ack: null)` at unchanged
  `driver_epoch`, `OPUS-R40-1`) using symmetric WebSocket/TX FIFO lower-bound
  floors over send order `__ord` anchored on each channel's highest pre-reset
  acked sequence or carried-over prior floor (`cmd` floor = `max(prior cmdFloor,
  pre-reset acked cmds, cmds sent before highest pre-reset acked sync / prior
  syncFloor)`; `sync` floor = `max(prior syncFloor, pre-reset acked syncs, syncs
  sent before highest pre-reset acked cmd / prior cmdFloor)`, `NEON-R41-2`,
  `OPUS-R42-2`) — a looser, sound over-approximation of the real `Bridge`
  post-reset ackable set (since `Bridge` also quarantines higher wire-written
  in-flight seqs, scrubs queued energizing/clear-fault/sync frames, and strips
  `client_seq` from queued stops) — with the `powPreSeq > pf.cmdFloor`
  discriminator in `abstractKey` (directly computed and asserted inside Part A:
  the remaining `abstractKey` components already distinguish all 58,213 reachable
  states where `powPreSeq > env.cmdAckFloor` differs from `powPreSeq > pf.cmdFloor`,
  so adding `powPreSeq > env.cmdAckFloor` splits 0 additional abstract states,
  `OPUS-R42-2`, `OPUS-R46-1`) so post-reopen
  `Holding -> Arm -> Idle(ack < unconfirmedPowerSeq)` pause edges are not pruned
  (`CARBON-R41-1`).
- `app/test/protocol.test.mjs` covers the limits, command clamping, the arm
  edge and the input mapping.
- `app/test/sim_link.test.mjs` drives `sim/sim_server.py` with the app's own
  connection code when `DOG1_ROBOT_URL` is set: it connects as driver,
  receives video frames, arms and moves a joint.
- A browser-level test, that the page itself draws a simulated frame, is part
  of the pytest suite.

---

## D33. Motor: MAD 5008 EEE V2.0, 170 KV (owner decision, 2026-11-18)

**Why.** A sourcing check found that neither spec motor exists as written. The SunnySky V5208 is sold only at
340 KV with a 4 mm shaft, and there is no FlashHobby D5010 (its MT5010 is 300 KV with six mount holes). No stocked
motor at 130-150 KV fits the 58 x 30 mm, 4x M3 on 25 mm, 5 mm shaft envelope. The owner chose the MAD 5008 EEE V2.0
at 170 KV over rewinding TYI 5008s (CARA 2's route, about 45-50 h of hand winding) and over a 340 KV motor at the
same 9.6:1 (12 Nm only at the driver's 57-60 A ceiling). Sources: `dog1-motor-options.md` and `sourcing-dog1.md`
(2026-11-18).

**Specs** (MAD Components USA product page, read 2026-11-18,
https://www.madcomponentsusa.com/mad-5008-eee-uav-drone-motor-170kv-240kv-300kv-340kv-400kv.html):

| Item | Value |
|---|---|
| Size | 56 mm diameter, 25.9 mm body, 30.7 mm overall |
| Mount | 4x M3x4 on 25 mm (also 4x M3x4 on 30 mm) |
| Shaft | 5 mm internal shaft on 685ZZ/695ZZ bearings; 4 mm stub, 3.5 mm long, on the bell side |
| Mass | 130 g |
| Resistance | 195 mOhm (line-to-line or per phase not stated) |
| Tested | 1.09 Nm at 20.6 A |
| Price | "as low as $76"; the 170 KV variant is listed, but its own price and stock were not shown |

**Torque.**

| Case | Motor | Joint (x 9.6 x 0.9) | Current |
|---|---|---|---|
| Vendor-tested maximum | 1.09 Nm | **9.4 Nm** | 20.6 A |
| Spec peak, 12 Nm at the joint | 1.389 Nm | 12 Nm | **26.2 A** (vendor Kt 0.053) to **28.6 A** (8.27/KV = 0.049) |
| XDrive practical burst | | about 16.8 Nm, linear | 40 A |

The 12 Nm figure is an **unverified linear extrapolation**, 1.27-1.39x the vendor's tested current; iron
saturation will make the real torque fall short of the line. It is under half the XDrive's 60 A firmware ceiling.
Copper loss at 12 Nm is about 119 W per motor if the 195 mOhm is line-to-line, twice that if it is per phase. No
driver current limit was set in the repo at D33 *(amended by D39 and D40:
`DRIVER_CURRENT_LIM_A` = 20.6 A is now set in `cad/parameters.py` and
`firmware/xdrive_config.py`; commissioning starts at half)*.

**Parameters.** `MOTOR_DIA` 58 -> 56, `MOTOR_KV` 150 -> 170, `MASS_MOTOR` 0.20 -> 0.13. `MOTOR_HEIGHT` 30 -> 30.7:
MAD's overall height, modelled as a full 56 mm cylinder from the mount face, with the 8 x 2.5 mm encoder magnet
(`ENCODER_MAGNET_H`) as a separate 8 mm cylinder beyond it. The bolt circle and the 5 mm shaft are unchanged. The
firmware's foot contact torque constant (`firmware/src/sensing.cpp`) is `MOTOR_KT_NM_PER_A` = 8.27 / `MOTOR_KV`
through the generated header, so it follows the new KV. The model is 0.84 kg lighter: 7.53 kg.

**Clearances (D12, D15),** now a permanent check, `cad/check_motor_clearance.py`, in the pytest suite:

| Envelope | Pitch motor gap (min 3.0) | Rim axial gap to pitch bodies (min 2.0) | Drum trim reaches rim | Worst swept pitch motor (min 2.0) | Left ab/ad motor to hip plate |
|---|---|---|---|---|---|
| Old 58 x 30.0 | 3.96 | 2.73 | no | 2.76 (ToF bracket) | 7.25 |
| **56 x 30.7 + magnet (chosen)** | **5.96** | **2.03** (magnet never near the rim) | **no** | **2.42** (ToF bracket) | **4.05** |
| 56 x 32.0, full diameter | 5.96 | 0.73 (fail) | yes (fail) | 1.21 (fail) | 5.25 |

The chosen envelope passes, but the rim gap clears the 2.0 mm rule by only 0.03 mm. That is against a conservative
envelope: the last 3.5 mm of the 30.7 is the 4 mm stub, not the 56 mm bell, so the real gap is about 3.5 mm more.
Measure the sample motors: a bell taller than about 26.7 mm from the mount face at full diameter would fail.

**Buy.** 12 plus 2 spares; order 2 first and check them before buying the rest (shaft, resistance, torque at 30 A,
temperature after repeated 1 s peaks).

---

## D34. Budget raised to $2,200 (owner decision, 2026-11-18)

**Change.** The owner raised the BOM budget from the spec's $1,500 to **$2,200**.

**Why.** The D33 motors list at about $76 each against the spec's $24.50. Fourteen of them (12 plus 2 spares)
cost about $1,064, against $294 for the spec's twelve, so about $770 more, and the $1,500 budget cannot hold that.

**What changes.** `BUDGET_USD` in `bom/total.py` is 2200.00, and `tests/test_bom.py` asserts it. Nothing else
about acceptance check 3 changes: both the as-bought total and the total with the owned Pi 4 at its replacement
price (D2) must be at or under the budget. The spec's section 4.2 table stays as the original estimate, with a note
pointing here.

---

## D35. BOM line fixes after the sourcing check (2026-11-18)

Source: `sourcing-dog1.md` and `dog1-motor-options.md` (2026-11-18). Prices were read then and are not live.

| Line | Was | Now | Why |
|---|---|---|---|
| Motor | 12x pancake 130-150 KV, $24.50, Amazon search | 12x MAD 5008 EEE V2.0 170 KV, $76.00, MAD product page | D33. $76 is the "as low as" list price; the 170 KV price and stock were not shown |
| Camera Module 3 Wide | Raspberry Pi reseller, $35.00 | DigiKey, $35.00 | Out of stock at Adafruit and PiShop; Amazon has it only at reseller prices ($63). Confirm DigiKey's SC1224 is the standard Wide, not NoIR |
| Encoder magnets | none | 12x Radial Magnets 9050, 8 x 2.5 mm diametric, $8.86 for 12, DigiKey | The XDrive Mini packing list has no magnet |
| Battery | Kobalt 24 V 3 Ah + charger, $59.65 | Kobalt 24 V 4 Ah KB 424-03, $48.08, plus charger KRC 2445-03, $34.99 | No genuine 3 Ah pack is sold alone |
| Rope | Dyneema DM20 1 mm (Mastrant-M) 31 m, $19.00 | Robline Dyneema SK78 1.0 mm x 50 m, $20.54 | Mastrant-M "31 m" is 1.3 mm with a cover, which doesn't fit `ROPE_DIAMETER` 1.0 or the 1.2 mm groove. Bare 1 mm DM20 is out of stock. SK78 creeps more than DM20, so pre-stretch it (`docs/rope_routing.md` section 3) |
| XDrive firmware wording | "Murshid `dev-get_iq`" | stock ODrive CANSimple, checked on the bench | See D20 and `docs/calibration.md` section 1 |

**Totals** (`bom/total.py`): $2,077.10 as bought and $2,132.10 with the Pi 4 at replacement price. Both are under
$2,200, leaving $67.90 of headroom on the replacement total.

**Not in the totals. Each of these can push the real spend over $2,200:**

- **The 2 spare motors D33 recommends**, $152. With them the totals are $2,229.10 and $2,284.10, over budget. They
  are left off the BOM so the check stays honest, and D33's "buy 2 samples first" still holds: the samples become
  2 of the 12.
- **XDrive landed cost.** The line stays at $40.99 (Makerbase's store price). The sourcing check found it only
  on AliExpress at $467-485 for 12 before import charges, about $467-679 with 0-40%. The upper end is $187 more
  than the BOM line. Amazon is $900.72.
- **Shipping:** DigiKey $6.99 once, Fisheries Supply about $9, MAD Components shipping not seen.

**Battery fit is not checked.** Neither report gives the KB 424-03's dimensions or mass, only "larger and heavier"
than the 3 Ah pack. `BATTERY_ENVELOPE_X/Y/Z` (115 x 130 x 85 mm) and `MASS_BATTERY` (0.82 kg) are unchanged
estimates. Measure the pack and adapter, update both, and rerun `cad/build_battery.py` and the simulator before
printing the cradle. Kobalt launched a Gen 3 24 V line in February 2026, so also check that the dock adapter fits
the pack you get.

---

## D36. Motor shaft and XDrive placement: open, flagged (2026-11-18)

Flag only; no geometry changed. Two things stand between D33 and a joint that can be built.

### 1. The motor has no output shaft on the mount side

dog1 passes a 5 mm shaft out of the stator mount face, through the 4 mm plate and a 1 mm gap, 7 mm into the
small drum's blind bore (D14, `MOTOR_SHAFT_LEN` 12). The MAD 5008 EEE has a 5 mm internal shaft on
685ZZ/695ZZ bearings and only a 4 mm stub, 3.5 mm long, on the bell side. Every drone motor checked is built
the same way (`dog1-motor-options.md` section 1).

| Path | What changes | Cost and risk |
|---|---|---|
| **(a) Longer through-shaft (superseded toward path (b) by D59 M1-M3)** | Replace the internal shaft with a **5 mm h6 hardened & ground precision linear shaft (52100/GCr15 bearing steel, 58-62 HRC, `Sy >= 1200 MPa`, abrasive cut-off with D-flat ground after hardening; or pre-hardened 4140 HT >= 34 HRC [`Sy >= 850 MPa`] / 17-4PH H900 [`Sy >= 1000 MPa`], dropping `800 MPa` grades that dip to `SF 1.248 < 1.25` at `E_petcf = 5000 MPa`; or O1/BS 1407 silver steel hardened & tempered to 45-50 HRC *after* machining the flat — NEVER as-supplied annealed drill rod, whose `Sy ~ 350-500 MPa` yields on the first landing and fails DE-Goodman fatigue at `SF = 0.54`)** reaching 12 mm past the mount face (D59 coupled beam analysis at the outer groove `z = 29.85 mm` and carrier floor `k_693 = 400 N/mm`, accounting for the `3.2 mm` PET-CF outer clearance bore, shows `596.4 MPa` bending / `624.8 MPa` von Mises at `345/32.3 N`, rising at `345/0 N` slack-out to `638.2 MPa` von Mises [`E_petcf = 3500 MPa`] and `640.8 MPa` von Mises [`E_petcf = 5000 MPa`, `SF = 1.326` at the `850 MPa` floor / `SF = 1.873` at `1200 MPa`] at `z = 0^-`, and `220.7-288.6 MPa` working-load rotating-bending amplitude + `46.6-58.5 MPa` mean torsion). Even with a 52100 H&G shaft (`SF = 1.88` at `E = 3500` / `1.873` at `E = 5000` static at `345/0 N`, `1.48` [`1.485`] DE-Goodman elastic-bearing fatigue with working mean torsion / `1.16` rigid clamp / `1.77` series shaft+bearing, and `1.17` [`1.173`] bonded / `1.07` unbonded physical slip-seated + sleeve-torsion DE-Goodman fatigue on the 304 SS M3 tap), cantilevered path (a) still statically overloads the motor's internal `685ZZ/695ZZ` bearings (`547-814 N` on Drum B [`810.0 N` @ `E=3500`, `813.2 N` @ `E=5000`], `630-707 N` on Drum A [`706.2-706.4 N`] at `s = 12 mm`, `1.3-2.9x C0`), elastic-motor-bearing / series-shaft / pinned / symmetric-gap `693ZZ` bearings (`151.4-177.6 N` at the `400 N/mm` floor; `155.1-181.2 N` at live coupled `k_b = 423.6 N/mm` clamped elastic/series, `194-280 N` pinned/symmetric > `150 N C0`), and the M3 set-screw pin (`1.0-3.3 kN` radial) | About 6 h for 12 swaps and ~$20 for 2 extra 300 mm hardened shafts (est.; not in BOM totals while D36 is open). Measure `MOTOR_SHAFT_FLAT_DEPTH`, internal bearing type (`685ZZ/695ZZ`) and spacing `s` on the 2 sample motors (D33, D35). Because M1-M3/m11, elastic `693ZZ` C0, and sub-1.5 fatigue cannot all clear simultaneously in cantilevered path (a), **D59 strongly favours path (b)** |
| (b) Drum on the bell | Bolt the small drum to the bell's M3 holes (12 mm and 18 mm circles). The motor body moves to the drum side of its plate and the magnet to the stator end | Carrier and hip-block redesign: the D12 and D15 sweeps and `cad/check_motor_clearance.py` all have to be rerun, and section 2 below changes completely. Use only if (a) fails on the samples |

### 2. The XDrive Mini does not fit coaxially behind its motor

The board is 63 x 58 x 27.8 mm (CARA 2's figure). Its AS5047P has to sit on the motor axis within a few mm of
the magnet. I modelled each board centred on its motor axis, 1 mm past the 8 x 2.5 mm magnet, in both
orthogonal orientations, against the CAD. This was a read-only study, not committed.

| Boards | Result | Clashes |
|---|---|---|
| Pitch A and B, inboard of the pitch motors (\|y\| 36.75-64.55) | **Fail** on all 4 carriers, both orientations | A and B overlap each other (7.4 cm3 with 63 mm along X, 4.7 cm3 with 58 mm). The motor axes are only 61.96 mm apart, on a diagonal. Board B cuts its own carrier on every corner (1.5-2.1 cm3), board A on the right carriers (4.9-5.9 cm3). Swept through ab/ad +/-30 deg: ToF bracket 3.3 cm3 (front B), right ab/ad motor 0.5-0.7 cm3, hip block 0.1-0.3 cm3 |
| Left ab/ad (motor aft of its plate) | **Fail**, both orientations | x 143.2-171.1 runs through the hip end plate (face at x 168.0) into the core: core 14.5 cm3, hip block 12.3-12.5 cm3 |
| Right ab/ad (motor ahead of its plate) | Clear of everything checked | 34.2 mm to the hip block; no carrier within 40 mm over ab/ad +/-30 deg. It reaches x 305.8, past the 571 mm overall length (x +/-285.5). Not checked against the legs, the links or the ToF field of view |

The ab/ad boards were run at the front end only. The rear is the fore-aft mirror (D15), so 10 of the 12 boards
clash: all 8 pitch boards and both left ab/ad boards.

**Options, not chosen:**

- **Turn the pitch boards** so their 58 mm side lies along the line between the two motors. That would leave
  about 4 mm between A and B (not modelled). The carrier, ToF bracket and hip block clashes still need checking.
- **Off-board encoder:** put a small AS5047P board behind each motor and mount the XDrive elsewhere (carrier or
  e-box), wired over SPI. It is not confirmed that the XDrive Mini accepts an external SPI encoder in place of
  its on-board AS5047P. Long SPI leads next to the motor phase wires would need shielding.
- **Shaft path (b)** moves every magnet, so settle section 1 first.

The simulator counts all 12 boards in the e-box mass (`MASS_EBOX_ELECTRONICS`). Wherever they go, move that
mass. Once a placement is chosen, add the board envelope to `cad/check_motor_clearance.py`.


## D37. Driver feedback is requested, not cyclic (amends D22; review 2026-12-01, D1E-7)

The XDrive Mini ships with an ODrive 0.5.1 fork (D20, D35). In ODrive `fw-v0.5.1` the only message a driver
sends unasked is its heartbeat (`interface_can.cpp`, `can_heartbeat_rate_ms`). Encoder estimates (0x009), like
Get_Iq, are sent only in answer to a remote frame (`can_simple.cpp`, `if (msg.rtr)`). Cyclic encoder messages and
the `axis0.config.can.*` setting names came in 0.5.2. The supervisor needs an encoder frame from all 12 nodes
before it arms (D22), so as first written the robot could never arm and every joint read 0.

The firmware now sends a remote frame for 0x009 to every node at `ENCODER_FEEDBACK_RATE_HZ` (100 Hz), next to
the Get_Iq poll. `docs/calibration.md` uses the 0.5.1 names (`axis0.config.can_node_id`,
`axis0.config.can_heartbeat_rate_ms`) and no longer sets an encoder rate.

Bus load, D22's encoder row replaced (a remote frame is about 50 bits with stuffing):

| Traffic | Rate per driver | Frames/s | Bits/s |
|---|---|---|---|
| Encoder request and reply | 100 Hz | 1200 + 1200 | 156 k + 60 k |
| **Total** | | | **about 600 kbit/s, 60% load** |

Settle it on the first board: read `odrv0.fw_version_minor` and `fw_version_revision`, and watch the bus for 5 s
with the Teensy off: only heartbeats (0x001) should appear.

## D38. Drivers stop on their own; Clear fault works (amends D22; review 2026-12-01, D1E-2, D1E-1, D1E-5)

**Watchdog.** As first written, every stop except the main switch went through the Teensy and one CAN pair: a
hung or reset Teensy, or a cut pair, left the drivers in closed loop on their last target. ODrive 0.5.1 has an
axis watchdog (`axis.hpp`: `enable_watchdog`, `watchdog_timeout`, off by default); every CAN frame addressed to
the axis feeds it (`can_simple.cpp`), and when it trips the axis leaves closed loop and sets
`ERROR_WATCHDOG_TIMER_EXPIRED`. Each driver now runs it at `DRIVER_WATCHDOG_S` = 0.1 s (`docs/calibration.md`
section 1). The Teensy addresses every node at least every 10 ms in every mode (encoder poll, D37), so only a
silent Teensy or a broken bus trips it. **Non-blocking `loop()` rule (Council R4, OPUS-R4-2):** no call in
`loop()` may block for more than a few ms; in particular, the 1 Hz USB debug report formats into a fixed stack
buffer and writes only when USB is connected (`bool(Serial)`) and `Serial.availableForWrite()` fits the entire
line, cleanly dropping the debug line otherwise rather than spinning on Teensy's 120 ms USB CDC TX timeout.

**Idle means idle.** The firmware sends Set_Axis_State(IDLE) to every node at boot, and every
100 ms while in Idle alternates Set_Axis_State(IDLE) with Clear_Errors to each idle-clearable node (D51: never an unheard driver). A lost Idle frame can no longer leave a joint powered while the app says idle, and the
watchdog bit a Teensy reset leaves behind does not block arming. The Idle repeat clears only a driver whose last
heartbeat holds nothing but its own watchdog bit (0x800) and the e-stop's (0x4000): a real fault such as
over-temperature or a failed encoder stays, refuses the arm with its node, and goes only with Clear fault (Neon
review 2026-12-02, minor; before, the repeat wiped it every 100 ms).

**Clear fault.** Fault e-stops every driver, and ODrive 0.5.1 latches `ERROR_ESTOP_REQUESTED` in each one's error
word until a Clear_Errors frame (`can_simple.cpp`). The old clear needed every driver error-free before it sent
Clear_Errors, so it could never succeed. Now leaving Fault needs every driver **answering** (heartbeat and encoder
fresh); the firmware clears their errors on the way to Idle, and arming needs every driver **error-free**.
The clear request is only latched when it arrives and done in the supervisor's next update, so Idle lasts at
least one tick and an enable edge read in the same pass is dropped. An arm after a clear waits for each driver's
first heartbeat since the clear and is judged on what that heartbeat carries, not on the word the clear zeroed
(Neon review 2026-12-02, C26).

**A refused arm enters Fault.** An arm request while a driver is silent or in error used to do nothing. It now
enters Fault, so the app shows the fault and the node (`docs/calibration.md` section 2 says so).

The heartbeat's axis state is read (Neon review 2026-12-02, C28). In Active or Holding, a heartbeat sent a
feedback timeout (200 ms) or more after arming that is not closed loop (8) faults `driver_idle` (7) with its node,
so a lost closed-loop request on arming, or a driver that drops to idle with no error, no longer leaves one joint
limp with no fault. Encoder, current and bus readings that are not finite numbers are refused, and a driver heard
again after a silence holds back its last trusted reading internally while telemetry reports the no-reading sentinel (-32768, shown as "—" in the app, D23) until its heartbeat judges it (D51).

## D39. Joint torque is 9.4 Nm, not 12 (amends spec 2 and 3, D33; review 2026-12-01, D1M-3)

**Why.** Spec 3 says the 9.6:1 capstan "delivers 12 Nm peak"; that is CARA 2's figure for a rewound 90 KV
motor. With the MAD 5008 EEE 170 KV (D33), 12 Nm at the joint is 1.389 Nm at the motor (x 9.6 x 0.9), which
needs 26.2 A (vendor Kt 1.09 / 20.6 = 0.053) to 28.6 A (8.27 / 170 = 0.049). Resellers list 20.6 A as the motor's
**maximum** current, not a test point. At 26-29 A the copper loss is 97-119 W if the 195 mOhm is line to line
(twice that per phase), in a 130 g motor with no propeller airflow, bolted to a 4 mm PETG plate. The thermal
figures are estimates (the review's: about 3-4 K/s at the stator, about 3 Nm at the joint continuous in still
air); the 26-29 A is arithmetic.

**Now.** `JOINT_TORQUE_MAX` = `MOTOR_TESTED_TORQUE_NM` x 9.6 x 0.9 = **9.4 Nm**, and the driver current limit
`DRIVER_CURRENT_LIM_A` = 20.6 A (`docs/calibration.md` section 1; commissioning starts at half). The simulator's
actuators are capped at the new figure.

**What it does to the spec's criteria** (section 6):

| Check | Effect |
|---|---|
| 6. Trot >= 5 m at >= 0.4 m/s, tilt, clearance | None. The 15 s run is unchanged: 432.18 mm/s, tilt 2.5 deg, clearance 190 mm. The trot's highest joint torque is 7.1 Nm (rms 2.6 Nm on the busiest joint), so it never reaches 9.4 |
| Standing (`sim.model --check`) | None: 1.74 Nm at the worst joint |
| 1-5, 7, 8 (CAD, STLs, BOM, firmware, app, clashes, camera) | None: no torque in them |

What is lost is headroom, not a criterion: at 9.4 Nm one leg pushes about 146 N down at the zero pose (2.0 times
the robot's weight), against about 186 N (2.5 times) at 12 Nm. Hard landings and recoveries have 1.3x over the trot's peak
instead of 1.7x.

**Not changed (the owner's call):** the motor plates stay PETG (D3), and there is no time-at-current limit in the
firmware yet (review D1E-4). Bench test to add to D33's on the sample motors: torque at 10, 15 and 20.6 A, and
10 minutes at 9 A with no airflow with the motor plate's temperature logged. If the plate passes 60 C, print the
carriers and hip blocks' motor plates in PET-CF, PC or PA-CF, or put a 3 mm aluminium disc under each motor.

**Corrected after the check (2026-12-02, C11).** 9.4 Nm is the vendor's test point (1.09 Nm at 20.6 A). By the
torque constant the driver is given, 8.27 / 170 KV = 0.0486 Nm/A, 20.6 A is 1.00 Nm at the motor and 8.7 Nm at the
joint; half current is 4.3 to 4.7 Nm. The docs quote both until a torque-against-current bench test (D33) measures it. The enforced
limit is the current, which is right either way.

## D40. Driver settings come from one script (review 2026-12-01, D1E-9)

The driver table in `docs/calibration.md` had seven rows. ODrive 0.5.1's defaults for the rest stop the robot or
leave the pack unprotected (`controller.hpp`, `motor.hpp`, `odrive_main.h` at `fw-v0.5.1`): `vel_limit` 2 turn/s
with the overspeed error on, against the trot's 11.2 motor turns/s and the 22.9 of the slew limit; 7 pole pairs
(the MAD 5008 has 14); `torque_constant` 0.04; an incremental encoder; a 2 ohm brake resistor that is not fitted;
an 8 V undervoltage and a 59.9 V overvoltage trip; no watchdog.

`firmware/xdrive_config.py NODE [--commissioning] [--stage settings|watchdog|check]` prints the `odrivetool` lines
for one board, every value from `cad/parameters.py`, in the three stages `docs/calibration.md` section 1 runs:
the settings before the calibration, the watchdog after it, and a read-back in which every line must print True.
Corrected after the check (2026-12-02): the CAN rate is set by `can.set_baud_rate()`, since 0.5.1's
`can.config.baud_rate` is read-only (C3); axis1, which stock 0.5.1 gives node id 1 and a 100 ms heartbeat on every
board, goes to id 63 with no heartbeat whether or not the board is thought to have one (C3); the watchdog comes
last because it stops a calibration that nothing feeds (C4); the read-back checks it on every board, and a stand
test pulls the CAN lead on the robot (C6). Corrected after the Neon review (2026-12-02, M24): the stage sets and
the check reads `control_mode` (position), `input_mode` (passthrough), `can.config.protocol` (CANSimple),
`can_node_id_extended` (False) and `motor_type` (high current), all 0.5.1 defaults, so a board left otherwise by
bench work fails the check; the watchdog timeout goes before the enable (the default timeout is 0 s); the encoder
CS pin is printed before it is written; the axis1 note precedes its lines and the check reads axis1 only where it
exists. Stage 2 keeps its `reboot()`: 0.5.1's `save_configuration()` does not reboot (`main.cpp` 43-61; only
`erase_configuration()` resets), contrary to the review. Values and reasons:

| Setting | Value | Why |
|---|---|---|
| `vel_limit` | 30 turn/s (`DRIVER_VEL_LIMIT_TURN_S`) | above the 22.9 turn/s slew limit; the overspeed trip is 1.2x that, 36 turn/s, below the 51 turn/s a 170 KV motor reaches at 18 V |
| `pos_gain`, `vel_gain`, `vel_integrator_gain` | 80, 0.0758, 0 | ODrive's position-velocity cascade with no integrator is a PD; these make it the simulator's joint PD (`SIM_JOINT_KP` 80, `SIM_JOINT_KV` 1) through 9.6:1 at 0.9. Starting values: tune on the stand |
| encoder | `ENCODER_MODE_SPI_ABS_AMS`, CS pin 7, cpr 16384 | the on-board AS5047P. The CS pin is from two community configurations of this board, not Makerbase: read the factory value first |
| `brake_resistance`, `dc_max_negative_current` | 0, -10 A (`DRIVER_REGEN_LIMIT_A`) | no resistor is fitted, so regenerated current goes back to the pack and the other drivers |
| bus trips | 18.0 V, 26.5 V | 6 cells at 3.0 V; a full pack is 25.2 V, and the LM2596 takes 40 V at most |
| `current_lim` | 20.6 A, half to commission | D39 |
| start-up | no calibration, no closed loop | nothing moves until the Teensy arms it |

**Bench, on the first board:** dump the factory configuration before writing; with the leg on the stand and the
pack full, swing a joint fast and stop it while reading `odrv0.vbus_voltage`. If the bus climbs toward 26.5 V the
pack is not taking the regenerated current, and a brake resistor is needed (the owner's call: the XDrive Mini's
AUX output is not confirmed).

## D41. The Pi's websocket needs a token (amends D25; review 2026-12-01, D1E-10)

The bridge listened on 0.0.0.0 with no check: any device on the Wi-Fi, and any web page open in a browser on it
(websockets are not held to the same-origin rule), could open `/control`, become the driver, arm the robot and
drive it.

Now `setup_pi.sh` writes a random token to `/opt/dog1/token` (mode 600, created
under `umask 077`) once without printing it to stdout/logs (read it locally on
the Pi with `sudo cat /opt/dog1/token`; Audit 2026-12-07, CROSS-13), the service
passes `--token-file`, and the bridge refuses the handshake (HTTP 403) on
`/control` and `/video` unless the URL carries `?token=`. The app takes it from
its own address: `?robot=ws://PI:8765&token=TOKEN`. `python -m dog1_pi`
refuses to start on a non-loopback address without a token. The simulator server stays on 127.0.0.1 with none.

On loopback with no token, a handshake whose `Origin` is not loopback is refused, so a web page open in the
operator's browser cannot drive the robot through an SSH forward or the simulator (Neon review 2026-12-02, M25).
A forgotten live tab still holds the controls, but any other client can stop the robot and take them, and a vanished or frozen peer loses the seat within 12 s (D25).

**Systemd sandboxing (Audit 2026-12-07, CROSS-13, PI-MIN-2).** `setup_pi.sh` refuses to run as root (`id -u == 0`) so
`firmware/pi/dog1-pi.service` always runs as the login user (with `SupplementaryGroups=dialout video` for UART3 and
the camera) under `CapabilityBoundingSet=`, `AmbientCapabilities=`, `NoNewPrivileges=yes`, `ProtectSystem=strict`,
`ProtectHome=yes`, `PrivateTmp=yes`, `ReadOnlyPaths=/opt/dog1`, `ProtectKernelTunables=yes`, `ProtectKernelModules=yes`,
`ProtectControlGroups=yes`, `RestrictSUIDSGID=yes`, `LockPersonality=yes`, and
`RestrictAddressFamilies=AF_INET AF_INET6 AF_UNIX AF_NETLINK`. That drops all Linux capabilities, keeps the root
filesystem, `/opt/dog1`, and user home directories read-only or hidden, blocks privilege escalation and kernel changes,
and restricts sockets to IP/Unix/netlink while preserving `/dev/video*` and `/dev/tty*`.

Not done, the owner's call: the token goes over the network in clear (`ws://`, in the URL and so in browser
history; the app strips `?token=` from the address bar with `history.replaceState` after reading it). Use a
network you control.

## D42. Main switch, fuse and trunk wire named (amends D29 wiring; review 2026-12-01, D1E-11)

The power path was "40 A blade fuse with inline holder and toggle switch" (a search link) and 16 AWG wire, with
no rating for the switch or the trunk. The switch has to close into 12 drivers' input capacitors with no
pre-charge and open the bus as the hard stop; a generic panel toggle is rated about 20 A at 12 V d.c.

**Now:** an **XT90-S anti-spark loop key** (90 A, built-in pre-charge resistor) is the main switch, **12 AWG**
runs from the adapter through the fuse and key to the star bus, and the fuse sits within 150 mm of the adapter
(`docs/wiring.md` section 1, BOM). The pack's energy is 86 Wh (6 cells, 21.6 V nominal x 4 Ah), not 72.

**The fuse against the current.** At the 20.6 A limit (D39) a motor dissipates 62 W if the 195 mOhm is line to
line, 124 W per phase. Eight pitch joints held at the limit draw 23-45 A from a 22 V pack, all twelve 34-68 A;
the trot draws 4-6.5 A. A pile-up or stall at the limit can blow the 40 A fuse or trip the pack and drop the
robot. ODrive 0.5.1 cannot share out a bus budget: `dc_max_positive_current` faults the driver when exceeded
(`low_level.cpp`), it does not limit it, so setting it low would drop the robot sooner. The bench test in
`docs/wiring.md` section 7 finds where the pack cuts out.

**The owner's call (not changed):** the two bucks hang on the switched bus, so the hard stop, a blown fuse or a
pack trip also cuts the Pi 4 mid-write and the Teensy. Feeding the bucks from before the key through their own
3 A fuse and a small switch (about 8 dollars) keeps the logic up when the motors are cut, but then the key no
longer removes all power, and the guides' "main switch off" before working on the robot would have to name
both switches.

What the fuse does not protect, and the branch fuses and bus clamp the owner may add: D52.

**The pack's cut-out: the owner's call** (Neon re-check 2026-12-02, dog1-hardware-4 R4-4). `docs/wiring.md` section 7
step 5 loads the pack at 20, 30 and 40 A only through a resistive load. The motors cannot stand in: 20 to 40 A needs
them stalled at the full 20.6 A limit, commissioning sets half that, and the firmware's following fault stops a held
joint after 0.1 s. No load tester is on the BOM; a 24 V battery load tester rated for 1 kW for a few seconds is an
estimated 30 to 60 USD. Without one the pack's cut-out at 20 to 40 A, which only a stall or a pile-up of landings
draws (trotting takes 4 to 6.5 A), stays unmeasured until the robot first works that hard.

## D43. Power-up pose rule for the single-turn encoders (review 2026-12-01, D1E-8)

**Why.** Each AS5047P is absolute over one motor turn. One motor turn is 360 / 9.6 = 37.5 deg at the joint, and
the pitch joints travel +/-60 deg (3.2 motor turns), ab/ad +/-30 deg (1.6). When a driver starts, its position
is within one turn, so it says nothing about which turn the joint is in. With one recorded `zero_turns` per
joint and no homing, a leg switched on 20 deg or more from where it was zeroed read 37.5 or 75 deg wrong, and the
joint guard (D12, D19) then passed poses past the crank spread.

**Now.**
- **Rule.** Every joint within +/-15 deg of the zero pose whenever the drivers or the Teensy start: main switch
  on, Teensy reflashed or reset. The zero pose is the standing pose, so the simplest way to keep it is a stand
  that holds the torso reference plane 300 mm above the floor with the feet resting on the floor under the hips
  (`docs/calibration.md` section 0, `docs/safety.md` section 5).
- **Firmware.** On a driver's first encoder reading after the Teensy starts, the Teensy adds the whole number of
  turns that puts the joint within half a motor turn (+/-18.75 deg) of its zero, and takes the same turns off every
  position it
  commands: one class, `DriverJoint`, does both conversions, and main.cpp converts through nothing else
  (host-tested). Without it a zero that happens to sit near a turn boundary reads a leg 2 deg off zero as 35 deg
  off.
- **Corrected after the check (2026-12-02, C1).** As first committed, the turns were added to readings but not
  taken off commands: a zero of 0.40 turn with the joint at +10 deg would have armed with a 37.5 deg jump, a zero
  of 3.3 turns with three turns (112.5 deg). Neither had reached hardware.
- **Corrected after the check (2026-12-02, C2).** As first committed, the Teensy also took the turn again after any
  200 ms silence, which puts a joint that only went quiet a whole turn wrong. It now takes it once; D51 says how a
  restart is told from a quiet bus.
- **Bench, on the first board** (`docs/calibration.md` section 1): the board must start at the encoder's absolute
  angle, and `pre_calibrated` must survive a reboot. One community report says the stock Makerbase build starts
  at 0 and recalibrates the encoder at every boot; then the rule cannot work, and the fork's `encoder.cpp` change
  needs an ST-Link (not in the BOM).

**What the rule cannot do.** A joint started 20-37.5 deg from zero reads within +/-18.75 deg and looks fine; the
firmware cannot detect it. Calibration is still not stored in the firmware (`docs/calibration.md` section 0).

**The owner's call, if the rule is not enough:**

| Option | What it needs | Cost |
|---|---|---|
| Stall homing (the spec's) | A hard stop per joint for the leg to be driven into at about 3 A, and a homing sequence that moves each leg alone. dog1 has no hard stops today: the limits are software (D12, D19) | Firmware and CAD for 12 stops; no parts |
| An absolute sensor on each joint's output | 12 magnetic angle sensors (AS5600-class boards) with magnets on the large drum axes, wired to the Teensy's analog inputs | About 40-80 dollars of parts, past the budget headroom, plus CAD in the carriers and hip blocks |

## D44. Arming settles slowly and only from a sane pose (amends D22; review 2026-12-01, D1E-3)

**Why.** On Idle to Active the targets were set to the measured pose and, in the same tick, every leg stepped
toward the gait's stance (or the joint sliders) at the full 15 rad/s: a 60 deg move in 70 ms, the foot at about
4 m/s. D22's convexity argument (every step between two allowed poses is allowed) holds only when the start is
allowed, and a limp leg on the stand or folded under a robot lying down usually is not.

**Now.**
- From arming until every leg's target has reached its first request, the slew limit is
  `ARM_SPEED_MAX_RAD_S` (1 rad/s) and the gait holds the neutral stance; then the gait runs at the usual
  15 rad/s limit. A 40 deg move takes about 0.7 s.
- An arm request whose measured pose is outside the allowed set dilated about the zero pose by
  1 / `ARM_POSE_SCALE` (about 11%) enters Fault with the new code `pose` (3) and the leg's ab/ad node. A leg
  resting just past a limit may arm; one folded far outside may not, and the operator moves it back by hand.
- The per-leg stepping moved into pure code (`stepTargets`, `armPoseAllowed`), tested on the host.
- **Corrected after the check (2026-12-02, C10, C12).** The pose check sees a folded leg only while the drivers
  have counted since the Teensy started: at a start every joint reads within 18.75 deg of its zero (D43), and
  every pose in that box passes `armPoseAllowed` (2,916 of 2,916 in the check), so a leg folded at a start is
  the power-up rule's to prevent, not this check's. Back from Holding the gait restarts as well, so that entry
  settles at 1 rad/s too.

Not done: a "recover" mode that brings a folded leg back one joint at a time.

## D45. Tilt and following-error faults; battery and IMU status in telemetry (amends D22; review 2026-12-01, D1E-4)

**Why.** The supervisor faulted only on a silent driver or an axis error. A robot on its side kept trotting, a
jammed rope or a joint against a stop sat at the current limit with no time limit, the first sign of a flat pack
was a driver undervoltage error that dropped the robot, and the app kept showing the last roll and pitch after
the IMU stopped.

**Now.**
- `Supervisor::onMotion` takes, every control tick, the body tilt (true 3D inclination `acosf(cosf(roll) * cosf(pitch))`, NaN/unknown
  while the IMU is stale per C31 below) and the largest joint following error (|target - measured|, only in Active
  and Holding) with
  its node. Tilt past `TILT_FAULT_DEG` (45) for `TILT_FAULT_MS` (200 ms) enters Fault `tilt` (4); a following
  error past `FOLLOW_ERROR_MAX_RAD` (0.15 rad, lowered from 0.25 rad per R2 below) accumulating `FOLLOW_ERROR_MS`
  (100 ms) within `FOLLOW_ERROR_WINDOW_MS` (1 s, per C5 below) enters Fault `following` (5) with
  the node. Fault e-stops every driver, so a fallen or jammed robot goes limp. The simulated trot at 600 mm/s
  peaks at 0.098 rad of counted following error (below 1 rad/s) and 2.5 deg of tilt.
- The firmware requests `Get_Vbus_Voltage` (0x017) from node 1 at `VBUS_POLL_RATE_HZ` (2 Hz); every driver is
  on the same bus. `BatteryMonitor` (`firmware/src/sensing.cpp`) keeps `ext_flags` bit 0 (`kExtBatteryKnown`)
  clear until the first finite `Get_Vbus` reply arrives (so the app reports `"unknown (no voltage reading)"`,
  never false `"ok"` from no data, `OPUS-R53-2`). Once seen, telemetry status bit 6 is set below
  `BATTERY_LOW_V` (20.4 V, 3.4 V a cell) or if bus-voltage replies stop for 2 s, and bit 7 while
  the IMU data is older than `IMU_STALE_MS`. The app shows "Battery LOW", "unknown", and "IMU stale".
- The simulator server feeds the same checks (`sim/sim_server.py`).
- **No IMU, no arming (Neon review 2026-12-02, C31).** The tilt passed while the IMU is stale or missing is now
  NaN (unknown), not 0: before, the robot armed and trotted with the tilt fault silently off, and a hang mid-walk
  cleared a tilt already counting. An arm request with the tilt unknown enters Fault `imu_stale` (8); armed, an
  unknown tilt for `TILT_FAULT_MS` does the same. An arm request with the body already past `TILT_FAULT_DEG`
  enters Fault `tilt` instead of energising every joint for a tick first.
- **Runaways count (Neon review 2026-12-02, M24).** The speed gate skipped every joint at 1 rad/s or more, so a
  joint running away from its target (a reversed motor, a limp leg falling) never counted, nor did
  a NaN rate or position. A slipping or broken rope is not among them: the encoder is on the motor, which keeps
  following its target while the joint slips (Neon re-check 2026-12-02, dog1-code-3). One host-tested rule, `countedFollowError` in `joints.cpp`, now serves the firmware, the
  simulator server and the sim test: a slow joint counts as before, a fast one counts unless it moves toward its
  target, and an unreadable one is NaN, which counts as past the limit. The healthy trot and the fast slider moves
  still do not fault. The window stays one sum over all twelve joints (a per-joint window is not needed for the
  jams tested and would let two joints each under 100 ms pass).
- **Corrected after the check (2026-12-02, C5).** A continuous 500 ms never tripped in a trot: the target swings
  back past a stuck joint every 0.5 s period, so the longest stretch past the limit was 320 to 434 ms. Now the
  time past `FOLLOW_ERROR_MAX_RAD` is summed over the last `FOLLOW_ERROR_WINDOW_MS` (1 s, ten 100 ms slots) and
  faults at `FOLLOW_ERROR_MS` (100 ms); a jam in a trot is past the limit for 12 to 70% of the time. Only joints
  slower than `FOLLOW_STALL_RAD_S` (1 rad/s at the joint, from the driver's own velocity estimate) count: a
  healthy joint lags a fast target by more than 0.25 rad for 20 to 40 ms while it moves (a 0.6 rad joint-mode
  step at the 15 rad/s slew limit), and three such moves a second would otherwise fault. Arming clears the sum.
  Host test: one pitch joint or both frozen at 20 points of the cycle on a front and a back leg at 120, 300 and
  600 mm/s, every freeze the target leaves by more than 0.3 rad (265 of 360) faults with its node, in 0.2 to
  0.9 s. Sim test: a 600 mm/s trot (peak 0.13 rad) and twelve fast 0.6 rad slider moves do not fault; without
  the speed gate the moves do. A joint frozen where the target never passes it by 0.3 rad (most freezes at
  120 mm/s) is not caught: its error stays near the healthy trot's.
- **Lowered after the second check (2026-12-02, R2).** `FOLLOW_ERROR_MAX_RAD` is 0.15 rad, not 0.25. The driver's
  position loop is 80 Nm/rad against 8.66 Nm at the current limit, so a stalled joint is at its current limit
  from 0.108 rad of error: at 0.25 the check found a third to a half of slow-trot jams sitting at the current
  limit 28 to 76% of the time with no fault. The healthy trot's counted error (joints under 1 rad/s) peaks at
  0.098 rad at 600 mm/s in the simulator, and the sim test passes unchanged. The host test now asks for every
  freeze the target leaves by more than 0.20 rad: 348 of 360 (all at 300 and 600 mm/s, 108 of 120 at 120 mm/s)
  fault with their node in 0.12 to 0.9 s. The 0.05 rad between 0.098 and 0.15 is a simulator margin: a loaded
  stand-up, rope stretch and friction on hardware are not in it, and a false trip goes limp. Commissioning
  decides whether it holds. To make that a reading, not a guess, the supervisor keeps the largest counted
  error since arming with its node and the USB serial line prints it once a second (`follow peak`;
  `docs/calibration.md` section 8). The limit itself and a current-based stall check stay the owner's call
  (Neon review 2026-12-02, C31 (4), which put the margin at 0.052 rad).

Not done, the owner's call: a time limit on Holding after which the robot lowers itself and idles (D22 says
Holding lasts); a "sit and idle" battery level, which needs a sit motion; a stall check on time at the current
limit apart from the following error; a snapped rope, which needs a joint-side sensor (D1E-8).

## D46. Two bearings in every link joint, longer knee pins, and the parts the BOM lacked; the BOM is over budget (review 2026-12-01, D1M-5, D1M-8, D1E-15)

**Why.** The links cut two MR106 seats at every elbow and knee, but the BOM and the guide bought and fitted one
bearing per joint, and the outboard foot loads those joints in tilt. The knee spans 25.5 mm (rear distal link
144.5 to 152.5, front distal link 127.0 to 135.0, `KNEE_SPACER_L` 9.5 mm between), so a 6 x 20 pin pressed
flush outboard ended 2.5 mm into the outer bearing. The guide named a knee spacer, a shaft collar and an E-clip
that nothing bought, and parts the design needs were missing: PET-CF for the small drums, a second PLA+ spool,
nuts and washers, threadlocker, the FSR resistors, a Qwiic-to-pin cable, Teensy headers, epoxy and spare
magnets. Two prices were stale (the Waveshare board at $4.99, the magnets at $0.89 each).

**Now.**
- 24 MR106, both seats of every crank elbow and front distal knee. 6 x 20 pins at the eight elbows, 6 x 30 at
  the four knees, pressed flush with the rear distal link's outboard face; the 4.5 mm that stands proud inboard
  is in crank A's plane at the knee, which crank A's elbow (radius 128 mm) never reaches (D11).
- Six M6 washers (9.6 mm) make each knee spacer; a 20 mm shaft collar and a 12 mm E-clip as the guide said.
  After the check (2026-12-02, C13): the washers are 0.1 mm over the 9.5 mm gap, and a DIN 125 M6 washer (12 mm)
  is wider than the MR106 (10 mm), so it bears on the outer race and the link face too: build one knee first;
  6 x 8 mm shims against the bearing if it binds. (Replaced by D58: a 7 mm brass tube spacer; an 8 mm shim
  also reaches past the inner ring's 7 mm land.) `tests/test_bom.py` now checks the pin lengths against the
  stacks and the bearing and pin counts against the seats.
- The BOM lists every part above with a search link and an estimated price where none was fetched.
- `bom/total.py`: $2,241.24 as bought and $2,296.24 with the Pi 4 at replacement price when this was written,
  $2,277.19 and $2,332.19 after D49 and D50 (README), against $2,200. The
  check fails honestly; the two budget tests are marked strict expected failures that name this entry, so the
  suite stays green and turns red the day the BOM fits again.

The owner's call: raise the ceiling or cut. Not in the totals: D35's own list (two spare motors, the drivers'
landed cost, shipping), the motor-shaft or encoder-board parts of D36, and whatever the D36 and D1M-1 changes
add. The review's rough floor with those is about $2,330. Not bought unless needed: an ST-Link (driver
recovery) and the 3 A fuse of the Pi's header fallback.

Not done, the owner's call: two bearings 12 mm or more apart at the knee and the rear elbow, or flanged
6 x 12 x 4 bearings, which change `LINK_THICK` locally and the D11 stack. Two MR106 5 mm apart see roughly
160 to 270 N in a hard trot step against about 220 N static rating.

## D47. Open with D36: rope travel, the small drum's drive, the drivers' place; the main switch outside the e-box; what to print now (review 2026-12-01, D1M-1, D1M-4, D1M-6)

Flag and options; the one change made is where the main switch sits. The rest is the owner's call, because each
fix moves the parts D36 moves.

**Rope travel on the small drum (D1M-1).** The rope is pinned at the middle of a 6.5 mm core, 2.5 wraps each
way. A pitch joint's +/-60 deg is +/-1.6 motor turns (ab/ad +/-0.8), and each turn moves one wrap from one half
to the other, so a half must hold 4.1 turns where 3.25 mm of core holds 2.5 at the 1.3 mm pitch: the winding
strand reaches the flange at once and rides on itself. The core is also a plain cylinder; the groove pitch is
never cut. `tests/test_rope_travel.py` checks core >= (wraps + 2 x travel + 1) x pitch and is a strict
expected failure until fixed: pitch joints need 12.0 mm with 5 wraps or 10.7 mm with 4; ab/ad 9.9 mm. (Corrected
by D56, Neon review 2026-12-02, C32: 4 wraps leave 0.4 turn on the unwinding half at full pitch travel, under the
0.5 turn the same test file asks, so the 4-wrap option fails it.) Three
wraps (9.4 mm) do not work: the unwinding half would run out of turns at 1.6 turns of travel. Lengthening the
core moves `PITCH_MOTOR_PLATE_Y1` inboard about 2 to 2.75 mm, which fails the rim axial gap in
`cad/check_motor_clearance.py` (2.03 mm today), and moves the 693 housings, both small drums, all four
carriers and both hip blocks. The review also asks for a cut helical groove and two grooves on the large drum
rim (or a helical rim) to keep the fleet angle under 2 deg (3.6 deg at mid-range today, about 5.9 at the ends).
Settle it on the bench: wind one printed drum and turn it 1.6 turns each way.

**Torque into the small drum (D1M-4).** 1.25 to 1.39 Nm at the joint limit is 500 to 556 N at the flat of a
5 mm shaft, originally held by one M3 grub in 3.5 mm of printed PET-CF thread (on D59's sleeved small drums — all 12/12
`capstan_small_drum_a` and `capstan_small_drum_b` — the M3 grub engages `1.5 mm` of pre-tapped `M3 x 0.5` 304 SS sleeve wall
with a `0.5 mm` steel end ligament at `z = 2.0 mm`, accessed cleanly through the `3.2 mm` close M3 clearance bore
`SMALL_DRUM_SET_SCREW_CLEAR_D` in the `2.0 mm` PET-CF outer hub wall leaving `0.4 mm` PET-CF rims at `z = 0.0..0.4` and `3.6..4.0 mm`); D14's insert does not fit a 4 mm long hub.

**Options, with D36:**

| | What | Cost |
|---|---|---|
| D36 path (a), as preferred today | New 5 mm through-shafts; the small drum needs a hub at least 16 mm across and 8 mm long with a cross pin, or a bought clamp hub (D1M-4); magnet stays on the bell, so the boards still clash (D36 section 2); the core change above on its own | About 6 h and $10 of shaft stock, plus hubs; the board placement stays unsolved |
| Path (b), the review's recommendation | Small drum bolted to the bell's four M3 holes; each motor turns round on its plate; magnet on the stator end of the shaft. Motor plates move about 26 mm inboard, carriers, hip blocks and small drums redrawn together with the longer core; left ab/ad motor moves forward about 7 mm or bolts to the hip end plate | CAD work, no parts; rope planes, large drums, links, shafts and the ratio stay |
| Drivers off the motors | A small AS5047P encoder board behind each plate, the 12 XDrive Minis in the chassis core (two stacks of three per half, needs air), 0.36 kg moved in the simulator; first prove on the samples that the Mini takes an outside encoder (SPI absolute avoids an index search at every power-up) | About $100 to $180 of boards and cable, on top of a BOM already over the ceiling (D46); 12 motor leads extended |
| Six XDrive 3.6 two-axis boards | No on-board encoder, same firmware family, in place of the 12 Minis | Not priced |
| Boards stay on the motors with path (b) | Each board on the back of its plate, the two pitch boards with their 58 mm sides along the line between the motors, 3.96 mm apart | Not modelled; D36's clashes need running again |

**Electronics in the e-box (D1M-6).** Nothing holds the Teensy, the bucks or the CAN board, and twelve 63 x 58 mm
drivers need 438 cm2 against about 186 cm2 of e-box floor. Where the drivers go is D36; a tray or standoffs
for the rest are drawn once that is settled.

**Changed: the main switch is outside the e-box.** D29 put the fuse and switch in the e-box under the lid,
which the battery cradle's screws hold: reaching the switch meant removing the battery, four screws, the cradle
and the lid. The fuse holder and the XT90-S loop key (D42) now sit in the adapter's lead before it drops
through the cradle floor, tied to the outside of the cradle's +X wall beside the adapter, so the key can be
pulled from above with the battery in place (`docs/wiring.md` section 1, `docs/assembly.md` section 9). No
part changes. A panel cut-out in `cad/build_ebox.py` is the owner's alternative. **Temporary** (check 2026-12-02,
C14): nothing on the wall held them, since `cad/build_battery.py` cut only the adapter's slots there, so a
pull on the key landed on the lead through the lid hole. Tie pads on the wall's outer face now hold them (D53).

**What to print now** (`docs/assembly.md` section 1): the parts no option above changes. Hold the carriers
(with the ab/ad drums), hip blocks, small drums and the eight pitch drums.

## D48. Small corrections from the review (review 2026-12-01, D1E-6, D1E-12, D1E-13, D1E-14, D1E-15, D1M-9, D1M-10, D1M-12)

- **Joint readings in the app (D1E-6).** The telemetry panel shows the 12 joint values in **degrees**
  (`Joints (deg: ab/ad, A, B)`, matching the sliders, D32; raw WebSocket JSON `joints` stays in radians), one row
  per leg, so calibration section 3 can be done with the app alone using `motor turns = value_deg * 9.6 / 360`
  (Audit 2026-12-07, NEON-R5-2 / CARBON-R5-2).
- **Teensy VIN and USB (D1E-12).** VIN and VUSB are joined on the board; `docs/wiring.md` says to cut the pads
  (or the cable's 5 V wire) before USB meets the buck.
- **Termination (D1E-13).** The SN65HVD230 board probably carries its own 120 ohm; measure it alone, count it as
  the Teensy-end terminator, one at the last XDrive, the others off.
- **What the simulator proves (D1E-14).** The README says next to check 6 what the model leaves out (rope
  stretch and slip, motor curve, bus voltage, current-limit dynamics, driver faults, the shared bus, sensor
  error) and that the pass is tuned to one stiffness: 0.4 m/s stays open until the hardware trots. The driver
  gains already come from the simulator's (D40). Not done: a motor model and a 5 ms command hold in the
  simulator.
- **Stale numbers (D1E-15).** The spec's section 4.5 budget points at D2, D35 and the BOM; the 86 Wh and 7.5 kg
  were corrected in D42 and D39; the BOM lines are in D46.
- **Motor screws (D1M-9).** The vendor's "M3x4" is four holes, not a depth. The guide sizes the screw from the
  measured thread depth (M3 x 8 with a washer at 3.5 mm or more, M3 x 6 below) and calibration section 7 asks for
  the measurement.
- **Shaft stock (D1M-10).** The BOM prefers ground h6 shaft, and the guide says to try the bearings before
  cutting and to cross-drill on a drill press in a V-block.
- **Mass (D1M-12).** 7.53 kg was the initial top-down figure (CARA 2's mass with D33 motor corrections) and the early bottom-up estimate was 7.0 to 7.4 kg *(superseded by D59's bottom-up CAD + hardware model synced to `stl/manifest.csv`: **8.94 kg** total at 75% print fill, `MASS_HIP_BLOCK = 0.54 kg`, `MASS_CARRIER_STRUCTURE = 0.71 kg`)*. Weigh parts as they arrive.

**Implemented (Audit 2026-12-07, NEON-1 / OPUS-3 / R16 / R17): D1E-16 FlexCAN3 RX FIFO and single-MB strict-FIFO TX.**
`firmware/lib/can_hw/src/can_hw.cpp` enables FlexCAN3's hardware RX FIFO and interrupt (`enableFIFO`,
`enableFIFOInterrupt`, `onReceive(FIFO, onRx)`) into a 256-slot SPSC RX ring with ISR arrival timestamps, clears
`CTRL2[MRP]` and `MCR[AEN]` (NXP i.MX RT1062 erratum **ERR009527**, never writing `TX_ABORT`) in freeze mode with
`RXIMR[8..15] = 0xFFFFFFFF`, and counts both ring-full and
hardware `BUF7I` FIFO overflows via a CAN3 ISR wrapper without calling `events()` or `FlexCAN_T4::write()`. For TX, it
masks `IRQ_CAN3` around a dedicated single hardware mailbox (`MB9`) fed in strict FIFO order from a 64-slot software
ring (63 usable slots + `MB9` = 64 frames; `TxPacer` conservatively models 40) with exact `abortTx()` / `txIdle()`, and
reserves `MB8` permanently as `TX_INACTIVE` (written twice after each `MB9` activation) for NXP i.MX RT1062 erratum
**ERR005829**. Left for the bench: run the 10-minute armed stand check with all 12 drivers on CAN3 confirming zero
`driver_silent` faults and `CAN rx dropped 0` (`docs/calibration.md` section 2 step 3).

## D49. Large drum rope terminations take the rope and the jackscrew (amends D13 and the spec 4.1 item 3 wording; review 2026-12-01, D1M-2)

**Why.** The web refilled each end block's M3 bore, the radial rope hole stopped 0.8 mm short of the groove floor
(r 68.2 against 69.0) and ran into the bore, and the guide's M3 x 20 left none of the 8 mm travel: no drive could
be roped as written. Reproduced on the solids of `capstan_drum_fl_a` and the left ab/ad drum: every point along
the bores was solid, and the rope hole was blind before the groove.

**Now.** Both ends of every large drum are the same (`build_capstan._terminate`, `tensioner_layout()`; the
ab/ad drums in `build_carrier.py` use it too). The rim ends in a grooved half-round cap the rope turns round, so
nothing is threaded through a hole. A 7 mm end block carries an ISO 4017 M3 x 25 hex head screw at r 54.9 mm;
pockets through the web hold the clamp and its travel, the nylon-insert nut with a spanner jaw, and the tail;
the bore is cut after every union. The rope goes two turns round the screw between two washers, clamped by a
nut: no knot. The screw length is the shortest stocked one that takes the stack (`P.tensioner_screw_length()`:
washers, rope, clamp nut, 8 mm travel, block, nylon-insert nut, 1 mm of thread). Two 5.5 mm spanners from either
face do all of it; an Allen key cannot reach the ab/ad end next to the pitch motors. The fixed end runs its
screw fully in; on the ab/ad drums that is the end next to the pitch motors, and its screw goes in before they
do (`docs/assembly.md` section 5). Sectors, clocks, diameters, rope planes and the ratio are unchanged. The
BOM adds 24 M3 x 25 hex screws, 72 washers, 24 nuts, 24 nylon-insert nuts and two thin 5.5 mm spanners: $2,267.20
as bought and $2,322.20 with the Pi 4 at replacement price (D46).

**Checks** (`cad/build_capstan.py`, `cad/build_carrier.py`, `tests/test_cad.py`): the bore and the screw's
surface are empty; the block is solid round the bore; the hardware is clear over the whole travel; the rope path
from the groove round the cap into the washer gap is open at slack and at full travel; the screw takes the stack;
the ab/ad hardware clears the pitch motors (8.9 mm left, 5.5 mm right with the screw drawn in; at full slack the
right one would touch the motor, so that end is the fixed one). A refilled bore or a blocked rope path fails them.

**Risk.** The rope bears on a 3.2 mm groove radius at the cap: about 50 MPa at 190 N and 26 MPa at the 100 N
preload, near PETG's limit. Corrected by D55 (Neon review 2026-12-02, C33): those figures used the rope's
centreline (3.8 mm); at the groove root (3.3 mm) it is 30 MPa at the preload, 51 MPa at the torque limit, 91 MPa at
the 300 N proof pull and 105 MPa at a 345 N landing, so the proof pull itself dents the cap. The jackscrew is now
M3 x 30: the stack counts both rope turns (D55). The rim end is a 15 mm cantilever at about 10 MPa, and the web between the ab/ad
tensioner pocket and its lightening hole is 2.4 mm (`LARGE_DRUM_WEB_MIN`; the holes are sized to keep it, D55). Proof-pull one printed drum (`docs/rope_routing.md`
section 3) before printing all twelve; if the cap groove dents, sleeve it or deepen the rim. Spanner reach past
the cranks and plates on an assembled leg is not checked.

## D50. Rope strength is tested, not quoted (review 2026-12-01, D1M-7)

**Why.** The guide said the tight strand stays "well under the cord's 30 kg working load (spec 2)". Those are
Mastrant DM20 figures; the BOM rope is Robline 1.0 mm Dyneema twine (D35), whose maker gives no breaking load
(one retailer lists about 890 N, several list the white 1 mm twine as SK75). The ends were knots, which keep 40
to 50% of the rope; a landing that back-drives a joint to 24 Nm puts about 345 N on one strand.

**Now** (`docs/rope_routing.md` section 3). The ends are clamped, not knotted (D49). Before the 12 lengths are
cut, three samples clamped as at the drums hang 600 N for 10 s; every large drum end is proof-pulled to 300 N
with a spare piece before it is roped, which also tests the cap groove D49 flags (now 170 N on every end and
300 N on the first drum only, since 300 N dents the PETG cap, D55). The small drum's cross hole
has its edges broken. A 50 kg luggage scale is in the BOM for the tension and proof pulls: $2,277.19 as bought
and $2,332.19 with the Pi 4 at replacement price (D46).

The owner's call if the break test fails: 1.2 to 1.5 mm rope, which changes the grooves, the pitch and the core
lengths of D47. Expect creep: at about 11% of break, of the order of 1% a year, so the preload falls by about a
quarter in three months; the re-tension schedule in section 6 and the 8 mm of travel cover it.

## D51. Each driver's turn is taken once; its own watchdog error tells a quiet bus from a restart (amends D43; check 2026-12-02, C2)

**Was.** On the first reading after a silence of `DRIVER_FEEDBACK_TIMEOUT_MS` the Teensy took the turn again, as if
the driver had restarted. A driver that only went quiet keeps counting, so a joint that had moved more than
18.75 deg from zero came back a whole turn wrong (the check: -7.5 deg believed at +30 deg), inside the arm-pose
window, and Clear and Arm would have driven it there.

**What 0.5.1 offers.** No restart marker over CAN: no uptime, no Set_Linear_Count, and nothing written over CAN
can be read back except errors and state (the heartbeat). But every axis error latches until Clear_Errors, a
restart clears them all, and a running driver that hears no frame addressed to it for `DRIVER_WATCHDOG_S` (0.1 s)
latches `AXIS_ERROR_WATCHDOG_TIMER_EXPIRED` (0x800) itself, in any state (`axis.cpp` 213-230, `axis.hpp` 144-161).
The Teensy clears errors on leaving Fault and every 100 ms in Idle (D38), but never a driver it has not heard
for 100 ms, whose last heartbeat is 200 ms old or that has sent none, whose silence is not judged yet, or whose
turn is lost (`DriverJoint::mayClear`), so no clear wipes that evidence (the last two added after the Neon
review 2026-12-02, M24: a lost driver's error word was cleared, and so was one whose heartbeats had stopped while
its encoder answers went on).

**Now** (`DriverJoint` in `firmware/src/joints.cpp`).
- The Teensy takes each driver's turn once, at the driver's first reading after the Teensy starts.
- A driver heard again after `DRIVER_FEEDBACK_TIMEOUT_MS` (200 ms, longer than its watchdog) with no frame at all
  is judged at its next heartbeat. With 0x800 it ran on through the silence, deaf to the Teensy: it keeps its turn.
  Without, it restarted, or it heard the Teensy all along while the Teensy could not hear it. Either way its turn
  is in doubt: fault `turn_lost` (6) with the node, and Clear is refused. Reset the Teensy with the robot in the
  power-up pose (D43); that takes every turn again.
- A gap of `DRIVER_RESTART_GAP_MS` (1 s) or more between two heartbeats of a driver is `turn_lost` whatever the
  heartbeat carries (second check 2026-12-02, R1). The 0x800 rule alone was wrong: a restarted 0.5.1 driver that
  hears nothing addressed to it latches 0x800 by itself about 1.6 s after its power returns (its axis thread, which
  runs the watchdog down and sends the heartbeat, starts 1.5 s after boot), so a power lead reseated before the
  CAN lead was believed: +30 deg read as -7.5 deg, Clear accepted, armed. Every restart leaves a heartbeat gap of
  1.5 s or more, so the gap catches it however it comes back. Cost: a bus quiet for a second or more (a CAN lead
  pulled by hand) needs a Teensy reset in the power-up pose though no driver restarted.
- Host tests: a quiet bus keeps +30 and -45 deg in both directions; a restart at 0, 10 and 30 deg loses the
  turn; a silence shorter than the timeout, or readings that stop while heartbeats go on, are not judged; Clear is
  refused; every fault code has its name in the app.

**What it cannot do.**
- It rests on the driver sending no heartbeat for more than 1 s after any restart. That is stock 0.5.1's source
  (1.5 s), not measured on Makerbase's build: the bench step in `docs/calibration.md` section 2 restarts one
  driver three ways and must see `turn_lost` each time. A build that heartbeats sooner than 1 s after a restart
  and has heard nothing from the Teensy for 0.1 s would keep a turn that may be wrong.
- A one-way silence (the Teensy deaf, the driver not) costs a Teensy reset though the turn was right.
- It needs the watchdog on and shorter than 200 ms. With it off every silence reads as a restart (safe, a reset
  each time); `firmware/xdrive_config.py` reads it back (the check's C6).

## D52. What the 40 A fuse protects; branch fuses and a bus clamp are the owner's call (amends D42; Neon review 2026-12-02, C31 (1))

**Why.** One 40 A blade fuse sits between the pack and a 12 AWG star bus that feeds twelve 16 AWG driver drops and
both bucks. The review said a partial fault on a branch never opens it, that the fuse had no d.c. or interrupting
rating, and that nothing clamps the bus when the pack is cut off while a driver brakes.

**The numbers** (Littelfuse ATOF sheet, the 257 ATO series' successor, same ratings): a 35 or 40 A blade carries its
rating for 100 h, opens in 0.75 to 600 s at 135% (54 A) and in 0.15 to 5 s at 200% (80 A); it is rated 32 V d.c. and
1000 A interrupting. So a fault of 25 to 40 A on a 16 AWG drop or a buck feed never opens it, and one of 54 A may run
for ten minutes: the fuse protects the 12 AWG trunk, not the branches. The first draft of D42 did not say so, and a
buck fed from the wiring lot's 24 AWG would have had no protection at all.

The wire figures are assumed, not sourced. The BOM buys the 12 and 16 AWG silicone wire by search link and no maker's
sheet gives its current: listings for 16 AWG silicone hook-up wire say 12 to 20 A, and none found for 12 AWG gives
one. A 40 A fuse on the trunk takes 12 AWG to carry about 40 A, as the common chassis-wiring tables have it (about
41 A), unconfirmed for the wire bought, and the fuse lets 54 A run for up to ten minutes, a third over that figure
(Neon re-check 2026-12-02, dog1-hardware-2 R2-2). So the trunk is protected only against a fault well past 54 A.
`docs/wiring.md` section 7 now reads the wire's listing and strand count before first power; a 30 A or 35 A blade
would cover the 12 AWG figure but sits under the 34 to 68 A of joints held at their limit (section 1), so the
rating stays the owner's call with the branch fuses below. Read the figure on the wire that arrives before choosing
branch fuses.

Regenerated energy: a full pack is 25.2 V and every driver trips at 26.5 V (D40) and goes idle, which stops it
braking. A coasting motor cannot lift the bus by itself: at the 15 rad/s slew limit the motor turns 22.9 turn/s,
1375 rpm, which at 170 KV is 8.1 V of back-EMF, under the pack. The bus rises only while a driver brakes with the
pack cut off (key pulled, fuse open, the pack's own cut-out), into the drivers' own capacitors, until its 26.5 V trip.
The LM2596 takes 40 V; a generic module's input capacitor may be rated 35 V or lower, and so may the Pi buck's.

**Now** (`docs/wiring.md` section 1 and 7, `docs/safety.md` section 4, BOM): both bucks are fed with 16 AWG from the
star bus; the fuse is a branded ATO or ATOF blade marked 32 V; the guides say what the fuse does not cover; the key
is the e-stop, and an ordinary switch-off disarms first; before the bucks are powered their input capacitors and
rated input are read (35 V or more); after each of the first powered sessions the drops, the buck feeds and the
e-box walls are looked over for heat marks. D40's bench test (swing and stop a joint with the pack full, read
`vbus_voltage`) stays the check on regeneration.

**The owner's call** (each part adds to a BOM already over the ceiling, D46):

| Option | What | Cost (estimates) |
|---|---|---|
| Buck branch fuses | An inline ATM or ATO holder with a 2 A fuse on each buck's 16 AWG feed, at the star bus | about 6 dollars |
| Driver branch fuses | A 12-way ATO block at the star bus with a 15 A fuse per drop: a stalled driver at its limit draws about 6 A from the bus (D42), and a 15 A blade lets 20 A run for up to 10 min, which a 16 AWG wire listed at 20 A carries; on wire listed lower, a 10 A blade. Needs floor space the e-box lacks until D36 places the drivers | about 20 to 25 dollars |
| Bus clamp | A 5KP26A TVS (26 V stand-off, 28.9 V breakdown, up to 42.1 V clamping at its rated pulse current) and a 470 uF 50 V low-ESR capacitor across the star bus, for a driver that does not trip in time. At full pulse current it clamps above the LM2596's 40 V and the 35 V capacitor floor, so it takes a spike's energy rather than holding the bus under them; the drivers' 26.5 V trip stays the first line | about 3 to 5 dollars |

All three: about 30 to 36 dollars.

## D53. The main switch is tied to the cradle wall (amends D47; Neon review 2026-12-02, C31 (2))

**Why.** D47 put the 40 A fuse and the XT90-S loop key outside the cradle's +X wall but nothing held them, and the
guides said to hold the key's fixed half while pulling it: two hands for the one stop that needs neither the
Teensy nor the drivers, or a one-handed yank on the lead through the lid hole. The review also placed the key
"above the front hips": it is not. The wall's outer face is at x = 61.5 mm, the front hip blocks start at 160 mm,
and no leg pose comes within 99 mm of the cradle or of the key (`leg_clearance`).

**Now** (`cad/build_battery.py`, `KEY_TIE_*` in `cad/parameters.py`). Five pads on the wall's outer face, 24 x 10
mm and 4.5 mm proud, each with a 5.5 x 2 mm tunnel along Y against the wall for a 4.8 mm cable tie (the adapter
covers the wall's inside, so a tie cannot pass through the wall itself). Two at y = 0 take the fixed half,
mating face up, the third below them its two leads, the two at y = +45 mm the fuse holder. The pads at y = 0
clear the adapter screw heads by 10.2 mm, those at y = +45 mm by 5.2 mm (the check asks 3 mm). The route: the adapter's leads drop through the cradle floor hole into the 15 mm gap
over the lid; the positive comes out at the gap's +X end, rises through the fuse and the key and goes back under the
cradle and down the lid hole with the negative; its unfused run from the floor hole to the fuse holder is 122 mm
as straight runs.
After the re-check (2026-12-02, dog1-hardware-1 F2, dog1-hardware-2 R2-1): that sum started at the floor hole,
but the guides keep the fuse within 150 mm of the adapter. Counted from the adapter (taken at the middle of its
slots; no drawing gives where its lead leaves), `fuse_lead_mm()` is 173.5 mm, and the +Y rail runs under the
fuse pads (y = 37.6 to 49.6 mm, out 36 mm past the +X wall), so the lead also bends round it.
`test_the_fuse_sits_within_150_mm_of_the_adapter` is a strict expected failure until the owner chooses:

| Option | What | Cost |
|---|---|---|
| A wall pass-through | A slot in the +X wall beside the adapter, so the positive leaves the cradle there and reaches the fuse in about 60 to 80 mm; checked against the pads and the adapter screws once the adapter's lead exit is measured | cradle reprint (PETG, about 295 cm3) |
| The fuse on the y = 0 pads | The fuse holder where the key's lead pad is, the key's fixed half on the y = +45 pads: about 128 mm; the key envelope and leg clearance checked again | CAD hours, cradle reprint |
| A shorter rule | Take the run as it is and write the guides' limit as 180 mm | none; a longer unfused lead |

Until then `docs/wiring.md` section 1 says to measure the run and not put the pack on over 150 mm. The cradle
prints on its closed +Y wall (`stl/manifest.csv`), with supports under both rails' full length and the tie pads: with Z up, the key's pull
lifts each pad's bridge across its layers, and a ±X wall, first chosen for that, touches the bed only at the
rails' ends, 36 mm out from it (Neon re-check 2026-12-02, dog1-hardware-3 R3-2). With Y up the key's pull (+Z) and
the ties' (+X) both lie in the layers, and the tunnels along Y print upright. The price: the two battery strap ears
at the open -Y end bridge 22 mm over their slots, and a pack thrown forward in a fall pulls them across the layers
(re-check dog1-hardware-4 R4-5); look at them after any fall. The key is pulled straight up from above
the cradle. Checks: the
tunnels are open end to end and closed on the outside, the pads stand on the wall clear of the adapter screws,
and a box round the pads, the fixed half, the key with its loop and the fuse holder (`key_envelope`) is clear of
the legs over the workspace, the camera bracket, the front hip block and the front core half
(`tests/test_cad.py`). The cradle grows from 291.2 to 294.9 cm3; nothing else moves.

**What it does not do.** A tie round the housing holds it by friction: there is no positive stop on the housing
along the pull, because the XT90-S's outline is not drawn. Two cinched ties should hold more than the key's
pull-off force (about 60 N by one seller's figure); `docs/wiring.md` section 7 step 4 measures that force with the
luggage scale and proves the ties at twice it before the pack goes on. Pull the key under load only to stop
the robot: disarm first for an ordinary switch-off (D52).

**If the tie test fails, the owner's call:** a printed clamp drawn from the measured housing (a block on the wall
and a cap pulled down by two M3 screws into heat-set inserts, both in the BOM; about an hour of CAD and a reprint
of the cradle), or decision 7's panel opening in the e-box.

## D54. The ab/ad bearings carry the rope's pull (amends D15, D17; Neon review 2026-12-02, C34)

**Why.** The review found the front 6801 of each ab/ad shaft loaded to 97% of its static rating by the rope preload
alone. Its inputs were off (both strands taken as parallel, 200 N; a 1.25 kN rating), but the conclusion holds.

**The numbers** (`cad/parameters.py`). The two strands leave the large drum asin((69.6 - 7.25) / 80.95) = 50.4 deg off the
line to the small drum, so their net pull on the ab/ad drum is 2 T cos 50.4 = 127.6 N at the 100 N preload
(`docs/rope_routing.md` section 5), and 164.7 N at the 9.4 Nm limit (167.7 and 32.3 N strands). The 6801s sit at
x = 162.5 and 173.5 mm (`ABAD_BOSS_L` 16, span 11 mm); the rope planes are at 219.5 (left) and 229.5 mm (right). The
shaft is a beam on the two bearings, so the front one takes the pull times (rope plane - 162.5) / 11:

| | Left | Right |
|---|---|---|
| Front 6801, 100 N preload | 661 N | 777 N |
| Front 6801, torque limit | 854 N | 1003 N |

A 6801's static rating C0 is 0.67 kN (FBJ), 0.915 kN (SKF) or 1.04 kN (NSK, NTN); the BOM's unbranded 10-pack could be
any of them. So the preload alone is 64 to 116% of C0 and the torque limit 82 to 150%, before a foot load. A
vertical load F at the foot, at x along the body, turns about the aft 6801 (x = 162.5 mm) and puts about
(x - 162.5) / 11 times F on the front one 11 mm ahead (x = 173.5 mm), roughly across the rope's pull: 2.5 F with the foot under
the hip at zero pose (x = 190 mm), 6.1 F at the gait's neutral point (230 mm) and 15.2 F at full forward stride
(330 mm). A 75 N stance load there adds 460 to 1140 N, a 160 N landing 980 to 2440 N (Neon re-check 2026-12-02,
dog1-hardware-1 F5: this said 2.5 F, the zero pose only). A static
safety factor of 1 or more is the usual floor for a ball bearing, more under shock. The PETG seat sees about
10 MPa over the bearing's 21 x 5 mm. The review's "3 mm PETG stub" is not real: the shaft ends 3 mm short of the
drum inside the carrier hub, a 32 mm PETG cylinder that runs to the drum face (D17). Probed on both carriers'
solids: all 144 points at radii 0 to 15.5 mm between the shaft's end (x = 212 and 222 mm) and the drum face (215
and 225 mm) are inside the part. That section carries the 164.7 N pull 7.5 mm from the rope plane, 1.24 Nm: about
0.4 MPa of bending over 32 mm of PETG.

**The owner's call** (carriers and hip blocks are held under D47 already):

| Option | What it changes | Front bearing, right side (preload / limit) | Cost |
|---|---|---|---|
| 6901-2RS (12x24x6, C0 1.46 kN NSK, NTN) | Boss bore 21 to 24 mm in both hip blocks, 3 mm wall; seats 6 mm, span 10 mm | 849 / 1095 N, 58 / 75% of C0 from the rope alone; a walking foot load adds more than that again, past C0 | about 15 dollars for a 10-pack (estimate), hip block reprints |
| Branded 6801 (NSK, NTN, SKF) | Nothing in the CAD | 777 / 1003 N, 75 / 96 to 110% of C0 | about 40 to 60 dollars for 8 (estimate) |
| A third bearing ahead of the drum | The shaft through the drum to a bearing in a bracket off the hip block frame; the front 6801 then carries a fraction. With the foot loads above, this or a wider bearing span is the only option here that keeps a walking robot's bearing inside C0 | not computed | CAD days, hip block and carrier reprints |
| Full-complement 6801 MAX (`12x21x5`, e.g., Enduro `6801 LLU MAX`, published `C0 = 1,272 N`) | Drop-in `12x21x5` cageless oscillating-pivot bearing on D59's 57 mm aft-extended boss (no CAD change; verify `da` abutment/seal clearance) — **insufficient under the governing self-consistent 259.6 N landing (`OPUS-R7-1`)** | `1,128 N` (non-self-consistent 160 N@330 only); **1,461 N** governing self-consistent 259.6 N@330 -> **114.9% of C0 (`s0 = 0.871`) — FAILS** | ~65 to 90 dollars for 8 (estimate), no CAD change |
| Higher-C0 boss bearing (`6001-2RSH` `12x28x8`, SKF `C0 = 2,360 N`; twin paired front bearings; or `HK1212` drawn-cup needle `C0 = 7,350 N` + axial thrust on hardened shaft) | Hip-block boss bore/length redraw on D59's 57 mm aft-extended boss (`6901-2RS` `12x24x6` `C0 = 1,460-1,470 N` sits at `99.4-100.1%`, `s0 ~ 1.00`, zero shock margin; `6001-2RSH` gives `s0 = 1.62`; needle rollers require `58-62 HRC` raceway and carry zero axial thrust so need separate axial location) | **1,461 N** governing -> **61.9% of `6001-2RSH` C0 (`s0 = 1.62`)** | ~25 to 60 dollars for 8 (estimate), hip block redraw/reprint |
| A longer boss | Blocked forward by the 20 mm pitch shaft at x = 180-200 (D17), **extended aft in D59**: extending the 6801 bosses 46 mm aft along the chassis core sides (`x = 114..176 mm`, **57.0 mm** bearing span, `102/112 mm` 12 mm hardened steel shafts with DIN 6799-9 E-clips + `12 x 13.7 x 0.5 mm` thrust washers) cuts front 6801 rope preload from 661/777 N down to **231/253 N**, torque-limit load from 854/1003 N down to **298/327 N**, and gait-neutral 75 N foot lever from 6.1 F (460 N) down to **1.99 F (149 N)**. By **exact 2D (Y, Z) vector addition** (`cad/build_hip.py:abad_6801_bearing_loads`; resisting outward roll tightens the lower ab/ad strand at `u_yz = (-/+0.840, +0.543)`, `57.1 deg` from `+Z` — NOT orthogonal), combined working loads are **406 N** (`75 N` @ `x = 230 mm`), **504 N** (`75 N` @ `330 mm`), and **782 N** (`160 N` @ `330 mm`), D50 rope alone is **615-684 N** (`<= 75%` SKF C0), and self-consistent `160 N` (`212.6/0 N` rope) at `x = 330 mm` is **900.6 N** (`98.4%` SKF / `86.6%` NSK C0). However, under the **governing D50 self-consistent roll-equilibrium landing** (`345/0 N -> F_z = 259.6 N`, the same load case that sizes the 12 mm shaft; `OPUS-R7-1`), the front 6801 reaches **`1,057.7 N`** at gait-neutral `x = 230 mm` (**115.6%** SKF / **101.7%** NSK C0; non-self-consistent `160 N` is `813-898 N`) and **`1,461.2 N`** at full forward stride `x = 330 mm` (non-self-consistent `160 N` is `1,039-1,128 N`, `123.3%` SKF / `108.4%` NSK), exceeding generic `670 N` (`218%`), branded SKF 61801-2RS1 (`915 N`, **159.7% of C0**, `s0 = 0.626`), NSK 6801DDU (`1,040 N`, **140.5% of C0**, `s0 = 0.712`), AND drop-in `6801 LLU MAX` (`1,272 N`, **114.9% of C0**, `s0 = 0.871`) — while `6901-2RS` (`1,460-1,470 N`) sits at `s0 ~ 1.00` (zero margin)! Branded 6801s remain **HELD** under D59 (`pytest.mark.xfail(strict=True)` on `front_governing_n = 1,461.2 N`) pending owner choice of a **third outboard bearing**, **wider bearing span**, **higher-C0 bearing** (`6001-2RSH` `C0 = 2,360 N -> 61.9%`, twin front bearings, or `HK1212` needle + axial thrust), or an explicit **owner landing/torque cap** (`160 N -> 212.6 N` rope -> `900.6 N <= 915 N` SKF) | 253 / 327 N working; **684 N** D50 rope; **901 N** self-consistent 160 N@330 (`<= 915 N`); **1,058 N** self-consistent 259.6 N@230 (**115.6% SKF / 101.7% NSK**); **1,461 N** governing 259.6 N@330 (**159.7% SKF / 140.5% NSK / 114.9% LLU MAX — HELD**) | +$40.01 branded 6801s (held) + $9.99 second 12 mm rod + 1 PETG spool (D59) |

**Until then** (`docs/rope_routing.md` sections 5 and 6): after roping each ab/ad drive, and before every session,
turn the ab/ad joint by hand through its range and rock the carrier on its shaft. A notch, roughness or play means
the front 6801 has dented its races or crept in its PETG seat: stop and replace it, and take one of the options above.

## D55. Large drum ends: both rope turns in the stack, the cap's pressure, the proof pull (amends D49, D50; Neon review 2026-12-02, C33)

**Why.** The review found three weaknesses at every large drum end: the jackscrew stack, the PETG cap and the ab/ad
drum's thin web.

**The stack: fixed.** `tensioner_stack_mm()` counted one rope thickness between the washers. A DIN 125 M3 washer
(7.0 mm across, 3.2 mm bore) leaves a 1.9 mm ledge, under two rope diameters, and the clamped rope flattens wider,
so the second turn may lie on the first. Counting both (`TENSIONER_ROPE_LAYERS`) makes the stack 25.9 mm, past
the M3 x 25 (which had 0.1 mm to spare with one layer), and `tensioner_screw_length()` picks M3 x 30 from the
stocked lengths. The builders' checks pass with it: the screw passes the block, the hardware is clear over the
travel, and the ab/ad fixed ends clear the pitch motors by 8.83 mm (left) and 5.37 mm (right) drawn fully in
(with the screw axis then; once it came 0.6 mm lower, below, the re-check measured 8.54 and 4.93 mm).
The BOM line is now M3 x 30 at the same price; `tests/test_bom.py` checks the line against the computed length.
Larger washers (DIN 9021, 9 mm) would keep the turns side by side but add 0.6 mm and would need the pockets checked.
After the re-check (2026-12-02, dog1-hardware-1 F3): the screw length counted both turns but `tensioner_layout()` did
not, so the CAD's head sat one rope diameter nearer the block than the fitted one; counted, the rope's line from the
cap into the clamp crossed the hex head's corners by up to 0.5 mm with DIN 125 washers. DIN 9021 washers (9 mm)
were fitted for it, but that line ended 0.5 mm inside the washer's rim, through its steel (re-check 2026-12-02,
dog1-hardware-3 R3-1). The rope really passes over the head-side washer's rim and turns down between the washers
(`rope_into_clamp()`), and the screw axis left only 0.5 mm, half a rope, between that rim and the rim's inner face.
The axis now keeps a rope diameter more there (0.6 mm lower), the washers are DIN 125 again
(7.0 x 0.5 mm: 0.37 mm from the rope to the head's corners on the real path, at full slack and full travel, over both
turns; 1 mm in from both drum faces, where the 9 mm washer was flush), the DIN 9021 pack is off the BOM, and the
tail's pocket is 1.3 mm longer for two turns lying side by side and flattened. The stack is 25.9 mm, M3 x 30.
Drums and carriers are regenerated and the termination checks pass for the screw, the block and the hardware. The
rope's path off the cap does not: see the next paragraph.

**The rope off the cap and into the clamp: the owner's call, with the cap.** Asked over its surface, not only its
centre line, the rope's straight run off the cap crosses the corner where the rim's inner face begins: at full slack
its surface overlaps the corner by less than 0.15 mm, and with the screw drawn fully in the centre line reaches it
and the surface overlaps it by 0.505 mm, measured toward the drum's axis (`rope_corner_overlap_mm()`, the same on
the pitch drum and both ab/ad drums; one strand comes off the cap whichever turn it becomes, re-check
dog1-hardware-4 R4-2). So the rope bears on that printed corner as it leaves the cap. A test holds the overlap to
`ROPE_CORNER_BOUND`, 0.6 mm, so a change cannot deepen it unseen (re-check dog1-hardware-5 R5-2; reduced to 0.195 mm after D59 lowered `axis_r` to 52.46 mm). It then turns 54.5 to 75.9 deg over the head-side washer's stamped rim into the clamp (was 74 to 85 deg before D59 lowered `axis_r` for 5.5 mm spanner clearance). Neither is
in any check that passes: `rope_surface_open()` is a strict expected failure (`tests/test_cad.py`), and only the
overlap's bound passes. A relief along
the rope's run in the rim's inner face (a CAD change, the 8 pitch drums and 4 carriers reprinted, all held under
D47) or the steel pin below, with the rope led off the pin clear of the rim, would take the first; a washer with a
rolled rim or a printed saddle over the head-side washer would take the second. Until then, after the 300 N pull on
the first drum (`docs/rope_routing.md` section 3), cut the rope out and look at it where it left the cap and where
it crossed the washer: a flattened, glazed or cut strand there means the change is needed before any rope is
tensioned for use.

**The cap: the owner's call.** The rope turns round a 3.9 mm half-round cap whose groove root is 3.3 mm from its
centre (D/d 6.6). The line pressure T / (r d) is 30 MPa at the 100 N preload, 51 MPa at the torque limit's 168 N,
58 MPa at 190 N, 91 MPa at the 300 N proof pull of D50 and 105 MPa at a 345 N landing (D50). Printed PETG yields at
about 50 MPa in compression, so the torque limit is at the yield and the proof pull and a hard landing are past it.
The 600 N break test runs round a 6 mm steel bar and never loads the cap. The proof pull now goes to 170 N on every
end and to 300 N on the first drum only, as a test that is expected to dent it (`docs/rope_routing.md` section 3).
That lowers D50's proof: 170 N is 1% over the 168 N tight strand at the torque limit, so 23 of the 24 ends are
proven only to their working peak, never above it, until the caps change.

| Option | What | Cost (estimates) |
|---|---|---|
| Steel pin in each cap | A 6 mm hardened dowel pin pressed across each rim end so the rope turns on steel, as in the break test; the rim band (8 mm) leaves 1 mm round the pin, so the end grows | about 8 dollars for 24 pins; CAD and reprints of the 8 pitch drums and 4 carriers (all held under D47) |
| Spliced eyes on steel pins | The review's: a locked Brummel eye round a steel pin at each rope end, no washer clamp; the jackscrew pulls the pin | CAD for a new end, splicing 24 eyes; reprints as above |
| A metal sleeve on each cap | D49's fallback: thin brass tube over the cap | about 5 dollars of tube; fitting by hand, no CAD |
| Keep the PETG cap | Stand tests only stay under 170 N; walking and landings dent the caps; look at them every session | none |

**The ab/ad web** (D49): the web between the ab/ad tensioner pocket and the drum's outer lightening hole was
2.4 mm (the review says 2.48). Lowering the screw axis for the rope over the washer (above) took it to 1.46 mm
(re-check 2026-12-02, dog1-hardware-4 R4-1). The lightening holes are now sized from the pockets (`abad_holes()`):
the outer two shrink from 12.57 to 11.65 mm radius and every hole keeps `LARGE_DRUM_WEB_MIN`, 2.4 mm, to every pocket.
The design check and its test ask the built drum, with a negative (re-check dog1-hardware-5 R5-1). The carriers are regenerated, still held under D47; the 170 N proof pull loads that end
before roping.

**The ab/ad drum's layers: the owner's call, with the carriers.** The carriers print with Y up (D17), so the layers
run across the ab/ad drum's plane. The drum's ends originally sat at 113 and 282 deg (92 to 98% across layers; amended by
D59's `159.3 deg` sector / `ABAD_DRUM_FIXED_LAND_DEG = 5.0 deg` to **122.9 and 282.1 deg** on the left leg, mirrored on
the right, so **84 to 98%** of the rope's pull at each end still acts across the layers), where printed PETG is weakest. The 170 N proof pull
loads each ab/ad end that way before roping. A print direction with the drum's plane in the layers, or a metal end
piece, goes with the carrier changes D47 holds. D17's "standing on its pitch motor plate" does not match the solid
either: the plate (y = 98.75 to 102.75 mm) lies between the hub and drum (down to y = 20.3) and the 693 housings
(out to 145.75), so with Y up the only flat at an end is the two housings' backs, 241 mm2 under a part 125 mm tall.
Settle the print direction with the carrier redraw.

## D56. Small drum: the turns left at full travel, the rope's anchor and the set screw (amends D47; Neon review 2026-12-02, C32)

**Why.** The review found that the unwinding half of a pitch small drum has 0.9 turn left at full travel, too few
for friction to hold the rope, so the 1.4 mm cross hole takes the load, and that the set-screw hub is thin.

**The numbers** (`cad/parameters.py`). A pitch joint's +/-60 deg is 1.6 motor turns at 9.6:1, ab/ad's +/-30 deg 0.8.
With 5 wraps centred on the cross hole, the unwinding half keeps 2.5 - 1.6 = 0.9 turn (pitch) and 1.7 (ab/ad);
D47's 4-wrap option keeps 0.4, 6 wraps 1.4, 7 wraps 1.9 (cores 10.7, 13.3 and 14.6 mm by D47's formula). Friction
holds a tension ratio of e^(mu 2 pi n). Nobody gives mu for SK78 on printed PET-CF; at 0.05 to 0.10 (Dyneema on
smooth polymer) 0.9 turn holds 1.33 to 1.76, 1.9 turns 1.82 to 3.30, against 5.2 at the torque limit (strands of
167.7 and 32.3 N, `docs/rope_routing.md` section 5). So with the joint at the end of its travel the cross hole
carries 95 to 126 N of the tight strand at the torque limit and 196 to 260 N in a 345 N landing (D50). The rope
bends through a 1.4 mm hole in PET-CF there, and neither the break test nor the proof pulls load it.

The hub: 4 mm long and 12 mm across, the M3 tapped hole at its middle leaves 0.75 mm of PET-CF on each side, and
printed axis vertical the layers run across the screw (D47 gives 500 to 556 N at the shaft flat on one M3
originally in 3.5 mm of printed PET-CF thread; D59's sleeved `capstan_small_drum_a` and `capstan_small_drum_b` both
engage `1.5 mm` of pre-tapped `M3 x 0.5` 304 SS sleeve wall [`0.5 mm` steel end ligament at `z = 2.0 mm`] accessed through the `3.2 mm` close M3 clearance bore in the `2.0 mm` PET-CF outer hub wall [`0.4 mm` PET-CF rims]). The 5.1 mm bore is `SMALL_DRUM_BORE_D + 2 * PRESS_FIT`, a bearing-seat parameter used
as clearance; printed holes come out small, so it is not a fault by itself. The BOM had no grub screws for the
hubs: M3 x 4 cup-point set screws are added (M27).

**The owner's call, with D36 and D47** (the small drums, motor plates and carriers are held):

| Option | What | Cost (estimates) |
|---|---|---|
| Turned 6061 small drums | A cut helical groove, a core for 7 wraps (1.9 turns left at full travel), the rope clamped by a screw instead of the cross hole, two set screws on a D-flat | about 60 to 150 dollars for 12 from an online turning service (quote needed); drops the PET-CF and hardened nozzle lines (49.98 dollars); the motor plates move with D36 |
| Printed, longer core and hub | 6 or 7 wraps, a hub 8 mm or longer with a captive nut or a cross pin (D47) | CAD with D36, no parts |
| As drawn | 0.9 turn left; the cross hole carries the rope at the ends of travel | none; the bench test below decides |

**Bench, before any drive is roped** (`docs/rope_routing.md` section 3): measure mu on a printed small drum, and
pull the rope through the cross hole of a spare printed drum with 0.9 turn wound, to 170 N and then 345 N, the
strand of a hard landing (196 to 260 N on the hole after the turn's friction), *(amended by D59: never clamp the 22 mm
hub in vice jaws — support the steel-sleeved `capstan_small_drum_b` across its real `z = 0..38.0 mm` bearing span on a
**5 mm h6 hardened & ground 52100/GCr15 linear shaft** (58-62 HRC, or pre-hardened 4140 HT >= 34 HRC [Sy >= 850 MPa] / 17-4PH H900 [Sy >= 1000 MPa] — never
as-supplied annealed drill rod) clamped flush at `z = 0` and a spare 693 bearing at `z = 38.0 mm` so the pull applies 100%
of the real bending moment, `docs/rope_routing.md` section 3)*. Then, on a second spare drum
held only by its set screw on the same **5 mm h6 hardened & ground 52100/GCr15 linear shaft** with a ground flat (never mild steel, annealed drill rod, or a motor's shaft), clamped at the hub
face: 185 N against 32 N is 1.1 Nm on the hub, the motor's tested 1.09 Nm (D39), and 345 N is 2.3 Nm, about 900 N at
the flat, 2.1 times it. Slipping below 185 N means the hub cannot carry the motor's torque; between 185 and 345 N, a
hard landing moves the joint's zero, which a mark across drum and shaft shows and calibration section 3 resets by
hand (Neon re-check 2026-12-02, dog1-hardware-3 R3-3 and dog1-hardware-4 R4-3: the 345 N pull ran through the set
screw, the jaws then crushed the 4 mm hub that test (3) used, a rod held by its far end bent, and the pull stopped
under the motor's torque).

## D57. Electrical integration: CAN ground, the 5 V buck, the Teensy's USB, the Pi's supply, the FSR wires (Neon review 2026-12-02, M26 electrical half, dog1 minors)

**What the review found, and what holds.**
- **CAN ground.** There is no signal ground in the CAN cable. The drivers' grounds are their 16 AWG returns to the
  star bus; at 20 A a 0.3 m drop lifts a driver's ground about 80 mV, against the SN65HVD230's -2 to +7 V. A plain
  ground wire in the CAN cable is not the fix: if a driver's XT60 negative came loose, that wire would carry its
  return behind the 40 A fuse that does not protect it (D52). Now: the guide says why there is none, stubs under
  0.3 m and fine-stranded wire across the ab/ad hinges, and section 8 measures the ground offset under load.
- **The LM2596's trimmer.** Real: an adjustable module can creep, and an open wiper sends the input to the output;
  the Teensy 4.1 takes 5.5 V at VIN. Now: lock the trimmer with a dab of epoxy (not threadlocker: an anaerobic one
  stays liquid on plastic and can run into the trimmer), and read the output again before the Teensy goes on and
  after the first session.
- **The Teensy's VUSB-VIN trace.** The guide allowed a cut USB cable instead of cutting the pads; the pad cut is
  now required and section 7 checks it with a meter.
- **The Pi's supply.** Its 0.3 m USB-C lead drops about 0.26 V at 2 A on 28 AWG conductors, leaving 4.84 V from the 5.1 V buck; section 8
  reads `vcgencmd get_throttled` to confirm. The bucks on the switched bus are D42's owner's call, unchanged. The
  header fallback shared pins 4 and 6 with the fan; it is now pin 2 and pin 14. The review's "a 3 A fuse will
  nuisance-blow" is not real: the Pi, camera and fan draw about 2 A, and a blade fuse carries its rating.
- **The FSR wires.** Real: each foot's two wires run down the leg near the 24 V drops, and a chafe would put 24 V
  on the Teensy's 3.3 V rail (the divider's feed) or an analog pin. Now: the tails go in their own bundle,
  sleeved across the ab/ad hinge.

**The owner's call.**

| Option | What | Cost (estimates) |
|---|---|---|
| Fixed 5 V regulator for the Teensy | A fixed-output buck rated 36 V in (for example Pololu D24V22F5) instead of the adjustable LM2596 | about 12 to 15 dollars against 7.99 |
| Series resistors on the FSR and UART wires | 10 kohm in each FSR signal at the Teensy pin (a 100 nF capacitor there keeps the ADC settled), 1 kohm in each foot's 3.3 V feed, 1 kohm in the Pi-Teensy TX and RX; a resistor assortment instead of the 10 kohm kit. The feed resistor moves the counts `FSR_CONTACT_ON_COUNTS` and `_OFF_COUNTS` (D24) are set against: recheck them in calibration section 5 | about 7 to 10 dollars |
| An isolated CAN transceiver at the Teensy | Removes the Teensy from the drivers' ground path | about 10 to 20 dollars, plus an isolated 3.3 V supply |

## D58. BOM fixes and the link joints' numbers (amends D46; Neon review 2026-12-02, M27)

**Fixed.**
- **Knee spacer.** The BOM still bought DIN 125 M6 washers, 12 mm across, for a spacer that must bear on the MR106's
  inner ring only; D46's fallback, 6 x 8 mm shims, also reaches past the ring's land (about 7 mm, Chenghui's MR106ZZ
  sheet; the ZZ shield starts there). Now a 9.4 mm length of K&S 9825 brass tube, 7 mm across with a 6.1 mm bore,
  cut four times from a 300 mm piece: it slides on the 6 mm pin and touches only the inner ring. 11.99 dollars
  against 5.99. `tests/test_bom.py` checks the tube against `MR106_INNER_LAND_D` and the knee gap.
- **Set screws.** Nothing bought the small drums' grub screws (the M3 assortment is socket heads): M3 x 4 cup
  point set screws (DIN 916), 12 needed; the hub wall is 3.45 mm. 5.99 dollars.
- Totals: **$2,304.16** as bought and **$2,359.16** with the Pi 4 at replacement price (README), against $2,200.

**The owner's call (your decision 6, with new numbers).**
- **Knee pin.** The 6 x 30 pin is pressed into the rear distal link's 8 mm PETG hole and loaded 17.5 mm out, at
  the front distal link's midplane. At 160 N at the knee that is 2.8 Nm, and the edge pressure in the hole,
  6 M / (d L^2) + F / (d L), is about 47 MPa, near PETG's yield: the hole ovalises into play. A steel or brass
  bushing in a wider boss, or the two-bearing span of decision 6, is the fix.
- **Foot offset.** The foot ball sits 34 mm outboard of the rear distal link's plane. At 160 N that bends the
  16 x 8 mm link out of its plane with 5.44 Nm, 32 MPa in the solid section; the 1.5 mm FSR wire groove is on the
  inboard face, where that stress peaks, and a square groove raises it further. A shorter spigot, the groove
  moved to the link's edge or replaced by clips, or a thicker link near the foot (reprints of the four rear
  distal links, which no hold covers) are the options.
- **Shafts.** D48 stands: try the bearings on the bought bar before cutting. A ground 20 mm h6 shaft is steel,
  about 460 g more across the four pitch shafts than 6061.
- **Motor price.** MAD's own store lists the 5008 EEE V2.0 at 76 dollars; resellers ask up to 107. D35's two
  samples first stands; the 2 spares are outside the totals.

## D59. 2026-12-07 full-audit CAD, BOM, timing and documentation fixes

**Fixed in CAD (`cad/`):**
- **Crank A bolt clash & pitch-shaft axial stack (`DOG1-CAD-BOM-DOCS-1`).**
  `leg_crank` had plain 3.4 mm through-holes, so ISO 4762 M3 socket heads (3.0 mm tall)
  collided 2.0 mm into Drum B's 56 mm hub across `LINK_PLANE_GAP` (1.0 mm); `CRANK_BORE_D`
  (22.0 mm) rubbed the stationary 6704-2RS inner rings and seals; and the stationary 20 mm
  shaft collar bore directly on rotating Crank B with no inner-ring spacers. Now:
  `leg_crank` cuts 6.0 x 3.5 mm counterbores on `+Z` (0.5 mm below outboard face; 4.5 mm
  flange; symmetric 180 deg flip around `+X` serves both left and right legs), `CRANK_BORE_D`
  is 25.5 mm, `large_drum` adds a coaxial 3.4 mm clearance bore behind its 5.7 mm inserts
  so M3 x 10 (or M3 x 12) screws never bottom out, `PITCH_COLLAR_L` is set to the real
  DIN 705 Form A 20 mm bore collar width (**14.0 mm**, 32 mm OD, M6 set screw at mid-width;
  `PITCH_COLLAR_OD = 32.0`, `PITCH_COLLAR_CLEAR = 0.5`), lengthening `PITCH_SHAFT_L` from
  71.5 to **80.0 mm** (`y = 78.0..158.0`, clearing the rear distal link by 90.1 mm and bought
  as qty 2 of 20 mm x 300 mm bar stock), and five 22 mm OD x 0.9 mm wall (20.2 mm ID) inner-ring
  spacers per leg clamp only the stationary 6704 inner rings.
- **E-box Pi 4 chirality & M3 x 25 corner-post relief (`DOG1-CAD-BOM-DOCS-2`, `-12`).**
  Mounting a Pi 4 components-up (`+Z`) with USB/Ethernet aft (`-X`) is a 180 deg rotation
  about `+Z`, putting the 40-pin GPIO header on `-Y`, the USB-C power port on `+Y`, and the
  SoC at `y = +4.0 mm` (not `-4.0 mm`). `cad/build_ebox.py` moves the USB-C cutout to `+Y`,
  flips `soc_position()` Y to `+4.0 mm`, and adds a 4.0 mm coaxial M3 clearance relief below
  each 5.7 mm corner-post insert so the battery cradle's M3 x 25 screws have 4.2 mm bottoming
  margin instead of 0.20 mm.
- **Hip block aft-extended 6801 solid torsion-box saddle, ungrounded self-equilibrated 3D Q6 FEA, elastic-core compliance & M3 hex-key corridors (`DOG1-CAD-BOM-DOCS-3`, Council R3-R5 `NEON-R3-3`, `CARBON-R3-2`, `NEON-R4-2`, `NEON-R4-5`, `OPUS-R4-4`, `NEON-R5-3/4/5`, `CARBON-R5-1/4`).**
  Each original 20 x 4 mm ab/ad motor-plate web overhung the 28 mm spine by 8.8 mm into air (`73 MPa` preload), Round 3 exact-volume 3D Q6 FEA showed the unbraced spine/struts collapsed `0.96-2.08 mm`, Round 4's portal walls obstructed straight M3 hex-key access to 5/8 bolts, Blind Opus R4 (`OPUS-R4-4`) proved fixing all `x <= 160.5` nodes illegally grounded the ab/ad bearing bosses while omitting the 11 mm-span 6801 large-drum reaction (`4.1-8.9 mm` gap collapse), and Round 5 (`NEON-R5-3`/`CARBON-R5-1`) caught two hermetically sealed `15.85 cm3` internal voids (`Shells=3`) inside the hollow torsion-box arms.
  `cad/build_hip.py` and `cad/build_chassis.py` now build a single-shell (`Solids=1, Shells=1`, 1 STL component, zero sealed internal voids, guarded in `cad/export_all.py` and `tests/test_cad.py`) aft-extended monolithic saddle (`470.1 cm3`, `hip_block_front` prints `x-up rot 0 deg` on `x = +114 mm`, `+X up`; `hip_block_rear` prints on its inboard/fore boss/saddle face `x = -114 mm`, `-X up`; `5.9 deg >= 2.0 deg` ToF FOV margin, zero web overhang, `>= 2.11 mm` rope / `>= 2.25 mm` ab/ad rim / `>= 25.8 mm` core sweep clearance, `>= 0.500 mm` carrier clearance and `>= 1.800 mm` clearance to all 12 M4 hip fasteners across `[-30, +30] deg`, `>= 1.5 mm` clearance around all 8 ab/ad M3 motor washers and all 12 M4 washers/hex keys, and straight coaxial `6.0 mm` dia M3 corridors through `hip_block` with `30.50 mm` exact plate-to-plate / `23.50 mm` ring-to-ring inter-plate room — installing Left first via its 4 core-clear `+X` straight corridors and Right second with a short-arm 2.5 mm L-key, or mounting Right before bolting `hip_block` to `chassis_core` with `>= 40 mm` M4 bolt clearance):
  - **Aft-extended 6801 bosses, exact 2D YZ 6801 C0 audit, hardened 12 mm shaft grade, DIN 6799-9 aft retention & solid torsion-box arms:** both 6801 bosses extend `ABAD_BOSS_AFT_EXT = 46.0 mm` aft along the chassis core sides (`x = 114.0..176.0 mm`, keeping forward `ABAD_BOSS_L = 16.0 mm` so `CARRIER_X0 = 176.5 mm` is unchanged), expanding the 6801 bearing span 5.2x from `11.0 mm` to **`57.0 mm`** (`ABAD_BEARING_SPAN`, slashing D54 front 6801 preload from `661/777 N` to **`231/253 N`**, working torque limit from `854/1003 N` to **`298/327 N`**, working + foot exact 2D YZ vector loads to `406 N` [`75 N` @ `230 mm`] / `504 N` [`75 N` @ `330 mm`] / `782 N` [`160 N` @ `330 mm`], D50 landing rope alone to **`615/675 N`** [`345/32.3 N`] / **`623/684 N`** [`345/0 N`], and self-consistent `160 N` [`212.6/0 N` rope] at `x = 330 mm` to **`900.6 N`** [`98.4%` SKF / `86.6%` NSK C0]). However, because resisting outward landing roll tightens the lower ab/ad strand (`u_yz = (-/+0.840, +0.543)`, `57.1 deg` from `+Z` — NOT orthogonal), exact 2D `(Y, Z)` vector addition (`cad/build_hip.py:abad_6801_bearing_loads`) under the **governing D50 self-consistent roll-equilibrium landing** (`345/0 N -> F_z = 259.6 N`, the same load case that sizes the 12 mm shaft; `OPUS-R7-1`) reaches **`1,057.7 N`** at gait-neutral `x = 230 mm` (**`115.6%`** SKF `915 N`, `s0 = 0.865` / **`101.7%`** NSK `1,040 N`, `s0 = 0.983`; non-self-consistent `160 N` is `813-898 N`) and **`1,461.2 N`** at full forward stride `x = 330 mm` (non-self-consistent `160 N` is `1,039-1,074 N` left / `1,090-1,128 N` right = `123.3%` SKF / `108.4%` NSK), exceeding generic `670 N` (`218%`), branded **SKF 61801-2RS1 (`C0 = 915 N`, `159.7%`, `s0 = 0.626`)**, **NSK 6801DDU (`C0 = 1,040 N`, `140.5%`, `s0 = 0.712`)**, AND drop-in full-complement **`Enduro 6801 LLU MAX` (`C0 = 1,272 N`, `114.9%`, `s0 = 0.871`)** — while even `6901-2RS` (`12x24x6`, `C0 = 1,460-1,470 N`) sits at `99.4-100.1%` (`s0 ~ 1.00`, zero shock margin)! Branded 6801s therefore remain **HELD** alongside the hip blocks and carriers (`test_front_6801_within_branded_c0_under_d50_landing_full_stride_x330` strict xfail gated on `front_governing_n = 1,461.2 N` and `front_self_consistent_260n_x230_n = 1,057.7 N`, so entering `6801 LLU MAX` still fails!) pending owner choice of a **third outboard bearing**, **wider bearing span**, a **higher-C0 bearing upgrade** (`6001-2RSH` `12x28x8`, SKF `C0 = 2,360 N -> 61.9%`, `s0 = 1.62`; twin paired front bearings; or `HK1212` drawn-cup needle `C0 = 7,350 N` on a hardened shaft + separate axial thrust bearing), or an explicit **owner landing/torque cap** (`160 N -> 212.6 N` rope -> `900.6 N <= 915 N` SKF). Meanwhile the `12 mm` ab/ad shaft sees **`39.06 N*m` (`230.2 MPa`)** bending at `x_front` under `345/0 + 160 N @ x = 330 mm` and **`53.63 N*m` (`316.1 MPa`)** under self-consistent `259.6 N`, so `bom/bom.csv` and `cad/parameters.py` (`ABAD_SHAFT_SY_MIN_MPA = 650.0 MPa`, `NEON-R6-1`) mandate **pre-hardened 4140 HT (28-32 HRC, `Sy >= 655 MPa`, lathe-groovable for the aft E-clip) or hardened 52100/SUJ2/CF53 (`Sy >= 700-1200 MPa`)** (`SF = 2.82` at `230.2 MPa`, `SF = 2.06 >= 2.0` at `316.1 MPa`, vs generic mild steel yielding below 316 MPa). 12 mm steel ab/ad shafts lengthen to **`102 / 112 mm`** with `ABAD_SHAFT_X0 = 110.0 mm`, a **`12 x 13.7 x 0.5 mm`** inner-ring thrust washer keeping the **`DIN 6799-9`** E-clip [`9.0 mm` groove x `1.15 mm` wide, `OD 18.8 mm`] off the 2RS1 seal and leaving **`2.35 mm >= 2.0 mm`** aft groove end land. Each boss ties into the chassis core through a solid monolithic torsion-box arm (`z = -55..-21 mm`, zero enclosed voids), an 8 mm under-core cross-tie saddle (`z = -63..-55 mm`, 237 mm ground clearance >= 150 mm), and 8 mm side-wall cheek bolt flanges (`|y| = 50..58 mm`, `z = -55..-3 mm`), bolted to `chassis_core_front/rear` with **12x M4** through-bolts per hip block (`4x M4 x 25` end wall + `4x M4 x 20` floor + `4x M4 x 20` side wall at `x = +/-121, +/-140 mm, z = -12 mm`, tightened to **each DIN 985 nylock's measured running prevailing torque `T_p` + `0.5-0.7 N*m`** — read `T_p` on the last free turn before seating per ISO 2320, or use plain DIN 934 nuts + medium threadlocker at `0.5-0.7 N*m` — giving `625-875 N` preload at `K = 0.20`, exceeding `>= 1.25x` the `cad/build_hip.py` FEA peak single-bolt landing tension of `170-187 N` rope-only / `214-225 N` with self-consistent `259.6 N @ x = 330 mm` foot load [`SF = 2.78-2.92`], while keeping DIN 125 M4 flat washers over the `4.5 mm` `M4_CLEAR` clearance hole [`A = 47.71 mm^2`] `<= 18.34 MPa < 20 MPa` PETG/PLA+ creep; `OPUS-R8-1 / NEON-R9-4`). **D59-HELD unkeyed M4 shear-slip & `x = 0` central chassis-splice redraw requirements (`NEON-R9-1`):** because every M4 hole is an unkeyed `4.5 mm` clearance hole, `cad/build_hip.py` FEA shows hip-to-core single-bolt shear reaches **`362.9-387.3 N`** under rope-only D50 landing (`mu_req = 0.60-0.64 @ 625 N` / `0.43-0.45 @ 875 N`) and **`716.8-748.2 N`** under `259.6 N @ x = 330 mm` (`mu_req = 1.56-1.60 @ 625 N` / `1.01-1.04 @ 875 N >> 0.25` dry polymer friction, with `37.4-39.5 MPa` M4 thread bearing on `4.0 mm` PLA+ walls), AND `cad/build_chassis.py:chassis_splice_bolt_metrics()` shows BOTH (a) eccentric **1-leg diagonal-trot / 1-leg landing** (`259.6 N` at `y_foot = 182.5 mm`, roll torsion **`M_x = 47.4 N*m`** [`47.38 N*m`] across `J_p = 16,000 mm^2`; `NEON-R10-2`) loads the loaded-side bottom corner bolt to **`200.4 N/bolt`** resultant shear (**`mu_req = 0.68-0.74 > 0.25`** at `625 N` / `0.37-0.38` at `875 N`; even 1-leg `160 N @ x = 330 mm` reaches `123.5 N/bolt`, `mu_req = 0.29-0.30 > 0.25`), AND (b) two-front-leg full-stride landing (`2 x 259.6 N @ x = 330 mm`, `M_y = 171.3 N*m`) loads the bottom `z = -40 mm` bolts of the `6x M4 x 20` central splice at `x = 0` to **`663.0 N`** (top outer edge `z = +55 mm` pivot, `SF = 0.94 < 1.0`) to **`708.5 N`** (top lip centroid `z = +51 mm` pivot, `SF = 0.88 < 1.0`) — separating the lower splice face at `F_pre_min = 625 N` under `519.2 N` unkeyed vertical shear (`86.5 N/bolt`; bottom-bolt `mu_req = inf @ 625 N` / `0.41-0.52 @ 875 N`; 1-leg `259.6 N @ x = 330 mm` tension alone is `331.5-354.3 N`, `SF = 1.76-1.89`, and 2-leg `160 N @ x = 330 mm` is `408.6-436.7 N`, `SF = 1.43-1.53`). Both failure modes are gated via `hip_bolt_friction_slip_gate_passes()` and `chassis_splice_bolt_gate_passes()` under a dedicated strict-xfail hold test in `tests/test_audit_20261207_cad.py`; the D59 redraw of the held `chassis_core` and `hip_block` MUST add positive mechanical shear keys / steel dowel pins on both the hip-to-core and `x = 0` splice interfaces plus upgraded lower `x = 0` splice bolts (`F_pre_min >= 1.25 * F_splice_2leg`). `sim/model.py` spans `hip_front`/`hip_rear` from `ABAD_BOSS_X0 = 114.0 mm` (`NEON-R5-5`).
  - **Stiffened ab/ad drive box:** keeps the tapered dorsal spine (`x = 160..220`, `z <= +6.0 mm`), lateral root gussets, deepened `-Y` keel, cross-tied 693-to-opposite-plate portal shear walls (`z >= -78 mm`), and `3.5 mm` drum-side outer stiffening rings (`ABAD_PLATE_RING_T = 3.5 mm`).
  Verified by strictly ungrounded, self-equilibrated exact-volume 3D Wilson Q6 FEA (`cad/build_hip.py:hip_block_fea_metrics`, gated across BOTH `h = 2.0 mm` [`58,681` hex, `V_vox/V_cad = 0.999`] AND `h = 1.5 mm` [`136,367` hex, `V_vox/V_cad = 0.979`], `odd_ray_cols = 0`, `max|y|_BC <= 50.0 mm` — ZERO boss grounding, motor shaft root `p_n` anchored on the single physical motor-mounting face grid plane closest to `motor_face_x` [`186` nodes/side at `h = 2.0`, `328` nodes/side at `h = 1.5`, eliminating 2-vs-3 X-plane thickness aliasing, `NEON-R10-3`] with 2D centroid-matched weights at exact `(y_m, z_m)`, 693 bearing reaction `l_n` restricted to the physical bearing seat `[brg0, brg1]` with 3D max-entropy centroid-matched weights at exact `(x_brg, y_m, z_m)`, BOTH 6801 bearing seats (`s_rear`, `s_front`) weighted in `(Y, Z)` via `_centroid_matched_weights` at exact `(y_a, z_a)` with work-conjugate dual projections so spurious roll moment `M_x` vanishes across all mesh resolutions (`CARBON-R14-2`), plus exact 2x2 motor-pad moment tensor across BOTH base and outer-groove `"M"` columns (`NEON-R12-3 / OPUS-R13-1`), `force_eq_res < 1e-9 N`, gated full 3-axis `(M_x, M_y, M_z)` `moment_eq_res < 1e-9 N*mm` across ALL base, outer-groove (`L/P/M/SF/SR/T/FZ330`), and monolithic columns [`< 1e-12 N*mm` at both `h = 2.0` and `h = 1.5`], exact DIN 125 washer pad radius `r = 4.5 mm`, `SA-PCG`, plain PETG `E = 2100 MPa`, zero Al stator credit, `0.75x` printed `E_eff = 1575 MPa`, all 24 simultaneous D50 landing states including `345/0 N` slack-out vectors, flange-edge `rope_x +/- 4.5 mm`, physical motor-stator reaction torque `Mx = -(f_tan / cos(theta)) * r_small`, build-axis `+sigma_xx` interlayer tension gated uniformly across bonded, bolt+bearing, and bolt-only BCs on element-max-GP `p99.5` against ONE material-derived constant `P.PETG_INTERLAYER_TENSION_ALLOW_MPA = 10.0 MPa` [conservative `20 MPa` printed PETG Z-axis interlayer tensile floor / `SF = 2.0`, `OPUS-R10-1 / NEON-R12-2 / OPUS-R12-1`] PLUS total away-element volume exceeding `10.0 MPa` gated `<= P.PETG_INTERLAYER_HOT_VOL_MAX_CM3 = 0.25 cm^3` so localized sub-0.5% hot zones cannot hide below `p99.5` [`OPUS-R11-3`] with raw re-entrant-corner peak `*_sigma_xx_max_mpa` recorded honestly as a diagnostic, AND analytical bare 12 mm steel ab/ad shaft elastic flex `+0.074 / +0.140 mm` added in series to every gated total, `OPUS-R5-1 / OPUS-R5-6 / I5`):
  - **Pad-only fixed ab/ad 693 portals (real solve mandatory whenever `run_bolt_bcs=True`, zero hard-coded fallbacks, `OPUS-R10-7 / NEON-R11-1 / OPUS-R11-2 / NEON-R12-3`):** at `h = 2.0 mm`, Left `k_printed = 493.1 N/mm`, Right `k_printed = 529.2 N/mm` (landing GP VM `27.9 / 24.5 MPa`); at `h = 1.5 mm`, Left `k_printed = 487.9 N/mm`, Right `k_printed = 482.6 N/mm` — all `>= 450.0 N/mm` (`P.ABAD_693_STIFFNESS_FLOOR_N_PER_MM`, coupled directly to `cad/build_capstan.py`, matching `m13` on carriers), and missing pad keys fail `hip_fea_gate_checks()`.
  - **Ungrounded core-footprint bonded (`|y| <= 50 mm`, end wall + floor + side walls):** static pinned relative `0.75x` printed FE gap loss is `0.242 / 0.374 mm` (`h = 2.0`), giving **`0.316 mm` preload / `0.514 mm` D50 landing total with bare shaft flex** (GP VM **`8.7 MPa`** peak, **`p99.5 = 4.1 MPa`**, build-axis interlayer tension element-max-GP **`p99.5 +sigma_xx = 2.15 MPa <= 10.0 MPa`**, `vol>10 = 0.000 cm^3 <= 0.25 cm^3` [raw corner peak `8.0 MPa`]); at `h = 1.5 mm`, total is **`0.328 / 0.520 mm`** (`1.2%` mesh delta, VM `11.2 MPa`, `p99.5 = 4.0 MPa`, element-max-GP **`p99.5 +sigma_xx = 2.23 MPa <= 10.0 MPa`**, `vol>10 = 0.010 cm^3 <= 0.25 cm^3` [`+4.0%` mesh delta; raw corner peak `12.23 MPa`]).
  - **12x M4 DIN 125 washer-pad BCs (`r = 4.5 mm` exact washer radius at end/floor/side bolts, `max|y|_BC <= 50.0 mm`):** against a **rigid** chassis core, bilateral frictionless core normal bearing (`endX, floorZ, sideY`; unconservative for prying because normal constraints act bilaterally, `I5a`) gives pinned total with bare shaft flex **`0.324 mm` preload / `0.526 mm` landing** (`h = 2.0`, GP VM `9.1 MPa`, `p99.5 = 4.2 MPa`, element-max-GP `p99.5 +sigma_xx = 2.18 MPa`, `vol>10 = 0.000 cm^3`) and **`0.337 / 0.546 mm`** (`h = 1.5`, `3.8%` delta, GP VM `11.5 MPa`, `p99.5 = 4.2 MPa`, element-max-GP `p99.5 +sigma_xx = 2.26 MPa`, `vol>10 = 0.014 cm^3` [raw `12.21 MPa`]). With ZERO face-contact credit (**12x M4 DIN 125 washer pads ONLY — rigid-core extreme prying bound**), pinned total with bare shaft flex is **`0.398 mm` preload / `0.741 mm` landing** at `h = 2.0` (FE `0.324 / 0.601 mm`, GP VM **`13.4 MPa`**, `p99.5 = 5.7 MPa`, element-max-GP **`p99.5 +sigma_xx = 3.54 MPa <= 10.0 MPa`**, **`vol>10 = 0.056 cm^3 <= 0.25 cm^3`** [7 free-surface edge elements; raw corner peak `13.00 MPa`]) and **`0.408 mm` preload / `0.774 mm` landing** at `h = 1.5` (FE `0.334 / 0.634 mm`, GP VM `16.6 MPa`, `p99.5 = 6.0 MPa`, element-max-GP **`p99.5 +sigma_xx = 3.71 MPa <= 10.0 MPa`**, **`vol>10 = 0.047 cm^3 <= 0.25 cm^3`** [`+4.7%` mesh delta vs `+25%` raw corner peak `16.30 MPa`], **`4.5%` gap mesh delta**) — all three rigid-core pinned BCs pass `<= 0.45 / <= 0.80 mm` across both gated Q6 voxel levels (`h = 2.0` and `h = 1.5 mm`). **Ab/ad `+/-2.6 mm` 5-turn outer-groove offset, coupled motor-shaft reactions, matched-X monolithic 3D+1D FBD & Q6 mesh refinement (`CARBON-R8-2 / NEON-R9-2 / OPUS-R9-3 / OPUS-R9-5 / NEON-R10-3 / NEON-R11-4 / OPUS-R13-1 / OPUS-R13-2 / CARBON-R14-2`):** applying the same `+/-2.0 * ROPE_GROOVE_PITCH = +/-2.6 mm` 4-handedness `(hl, hr)` outer-groove + coupled-shaft + Small Drum A flex + exact matched-X (`zq = -facing * (xq - motor_end)`) monolithic 3D-hip + 4-beam coupling (exact 2x2 pad-covariance `"M"` couples + 3D/2D centroid-matched 693/6801 seat & pad weights + exact rigid-body 1D beam condensation giving full 3-axis `(M_x, M_y, M_z)` production 3D moment equilibrium `< 1e-12 N*mm` across all base, outer-groove, and monolithic columns at both `h = 2.0` and `h = 1.5` (gated `< 1e-9 N*mm` in `hip_fea_gate_checks` and pinned `< 1e-12 N*mm` in tests); zero-artificial-spring PDAS + L-BFGS-B bounded-QP + Dual Active-Set slip solver converged with `viol = 0.0` across symmetric and one-sided `0.05 mm` bore slip) across `h = 2.0 mm` (`58,681` hex, `V_vox/V_cad = 0.999`) and `h = 1.5 mm` (`136,367` hex, `0.979`) shows unconstrained `all4` handedness breaches `0.800 mm` at `h = 1.5 mm` (`0.830 mm` `coupled_clamped`, `0.805 mm` `coupled_elast20k`) because the right ab/ad motor sits `23.0 mm` outboard of its 693 bearing. Mandating the single physical ab/ad winding rule in `docs/rope_routing.md` section 4 — **upper (`+Z`, spine-side) strand wound inboard** toward the `|x| = 160 mm` chassis core (`|x| = 216.9 mm` left / `|x| = 226.9 mm` right; `(hl = -1, hr = -1)`) — keeps **every** rigid-core `bolt_only` outer-groove total strictly `<= 0.784 mm <= 0.800 mm` across both gated mesh levels: `h = 2.0 mm` (`0.750 mm` pinned+slip, `0.729 mm` clamped, `0.720 mm` elast20k, `0.713 mm` series, `0.710 mm` monolithic series [`0.725 mm` matched-X slip05, Right `0.725 mm`], `0.730 mm` monolithic pinned [`0.746 mm` slip05, `* 1.055 = 0.787 <= 0.800 mm`]) and `h = 1.5 mm` (**`0.784 mm`** pinned+slip, **`0.760 mm`** clamped, **`0.737 mm`** elast20k, **`0.720 mm`** series, **`0.744 mm`** monolithic series [`0.744 mm` slip05, Right `0.714 mm`], **`0.763 mm`** monolithic pinned [`0.780 mm` slip05]). `cad/build_hip.py:__main__` runs `hip_fea_gate_checks()` on `h = 2.0 mm` with a documented **`+5.5%` Q6 discretization factor** (`<= 0.800 mm`, strictly upper-bounding all 11 `h = 1.5 mm` landing keys — 3 pinned landing totals + 8 upper-inboard keys, including `coupled_clamped` `0.729 * 1.055 = 0.769 >= 0.760 mm`), while `tests/test_audit_20261207_cad.py` routes BOTH `h = 2.0 mm` and `h = 1.5 mm` (with real `run_pad_checks=True`) directly through `hip_fea_gate_checks()`. **Coupled multi-material elastic `chassis_core_front` (4 mm PLA+, `E = 3000 MPa`, `0.75x`) + `hip_block_front` (`E = 2100 MPa`, `0.75x`, anchored only at `x = 0` splice; `hip_block_elastic_core_fea_metrics`, body-aware SA-PCG `rtol = 1e-6`, single-plane `motor_face_x` `p_n` `120 / 120` nodes at `h = 2.5` and `186 / 186` at `h = 2.0`, 3D/2D centroid-matched bearing-seat-only `l_n` & `p_n` with exact moment equilibrium `< 1e-9 N*mm` on all base and outer-groove `c_dx` columns, `OPUS-R6-3 / NEON-R11-3 / CARBON-R11-2 / NEON-R12-3 / OPUS-R13-1`):** brackets the true preloaded unilateral-contact interface cleanly between two bounds: (1) **fully bonded interface** gives `0.582 + 0.140 = 0.721 mm` (`h = 2.5 mm`, `52,569` hex, PLA+ core GP VM `11.0 MPa`; `0.769 mm <= 0.800 mm` including `+/-2.6 mm` outer-groove + `0.05 mm` Small Drum A bore slip) and **`0.570 + 0.140 = 0.709 mm`** (`h = 2.0 mm`, `99,541` hex; `0.760 mm <= 0.800 mm` outer-groove) — passes `<= 0.800 mm`; (2) **12x M4 DIN 125 washer pads ONLY (zero face-contact credit prying bound)** gives `0.751 + 0.140 = 0.891 mm` (`h = 2.5 mm`, `112` merged pad nodes, PLA+ core GP VM `11.1 MPa`; `0.939-0.941 mm` with `+/-2.6 mm` outer-groove + `0.05 mm` Small Drum A bore slip) and **`0.732 + 0.140 = 0.871 mm`** (`h = 2.0 mm`, `216` merged pad nodes, PLA+ core GP VM `15.6 MPa`; `0.908-0.923 mm` outer-groove) — `9-11%` above the `0.800 mm` (80% of 1.0 mm running gap) gate, leaving `0.11-0.13 mm` clearance instead of `>= 0.20 mm`. Because true M4-preloaded unilateral contact lies between the `0.709-0.721 mm` bonded bound and the `0.871-0.891 mm` washer-pads-only bound (and because of the `NEON-R9-1` unkeyed M4 shear-slip & `x = 0` splice separation holds above), `chassis_core_front/rear` are moved from "Safe to print now" to **HELD** (`docs/assembly.md` section 1; strict xfails `test_hip_block_elastic_core_washer_pads_only_within_80pct_running_gap` and `test_unkeyed_m4_hip_shear_slip_and_x0_chassis_splice_within_limits`) until preloaded unilateral-contact verification, core interface stiffening, positive shear keys, and lower `x = 0` splice bolt upgrades clear alongside D59. **Unpinned-cantilever sensitivity (zero 693 bearing credit):** once bare shaft flex (`+0.074 / +0.140 mm`) and `r = 4.5 mm` pads are included, unpinned 100%-cantilever landing totals reach `0.810-0.956 mm` at `h = 2.0 mm` (and `0.874-0.935 mm` printed FE elastic-core) — proving the monolithic 693 outboard bearings are structurally load-bearing and must stay seated under D50 landing (D59 gates the physical pinned totals and never claims unpinned cantilever passes). Disabling the 6801 boss reaction (`include_boss_reaction=False`) drops `h = 3.0 mm` landing gap loss by `> 0.08 mm`, verified by a revert-killing unit test.
- **Carrier Joint A & Joint B 693 portals, M4-cleared wrapped bypass box, integral 6801 inner-ring step, coaxial set-screw windows & exact-volume 3D Q6 FEA (`DOG1-CAD-BOM-DOCS-6`, R1-R5 `OPUS-R1-3`, `NEON-R2-1/2`, `OPUS-R2-1/2/3`, `CARBON-R2-1/2`, `NEON-R3-1/2/4`, `CARBON-R3-1/3`, `NEON-R4-1/5`, `CARBON-R4-1`, `CARBON-R5-2`, `NEON-R5-5`).**
  Joint B's original 39 mm cantilevered 6 x 8 mm PETG strut (`15.3 N/mm`) and Round 3's unbraced Joint A cap neck (`k_v = 97.6 N/mm`, `50.1-94.1 MPa` D50 sideways) failed D50 landing loads; Round 3's flared outboard arm sealed Small Drum B's M3 set screw (`y = 105.75 mm`, `0/72` open coaxial angles); Round 4's `CARRIER_UPPER_X0 = 168.0 mm` aft trim rubbed coplanar against the `x = 168.0 mm` hip end plate (`0.000 mm` gap) and collided `129 mm3` into the upper M4 x 25 hip-block socket head + DIN 125 washer (`x = 168.0..172.8 mm`); and Round 5's removed-feeler-gauge retention left `0.5 mm` inward axial play (`CARBON-R5-2`).
  `cad/build_carrier.py` now builds (`308.4 / 308.5 cm3` FL/FR, overall robot length `2 * 289.7 = 579.4 mm`, `>= 2.0 mm` 3D link clearance to Crank A, `1.75 mm >= 1.0 mm` 3D pitch-rope clearance, `>= 1.5 mm` clearance to all 8 M3 washers, unobstructed M3 hex-key corridors to `y = 160 mm`, and verified exact B-Rep clearance **`>= 0.500 mm`** to the hip block — `0.945 mm` to the upper end plate, zero rubbing — and **`>= 1.800 mm >= 1.50 mm`** to all 12 M4 hip-block socket-head + DIN 125 washer envelopes across `[-30, +30] deg` on all 4 legs):
  - **Closed full-height portal frames around BOTH Joint A and Joint B 693 housings:** Joint B keeps its twin 8 mm smooth-ramped cheeks, 14 mm rear tie flange, and 9 mm top portal bridge; Joint A adds asymmetric twin cheeks (`4.5 mm` on `-v_a` clearing Crank A by `>= 2.0 mm`, `8.0 mm` on `+v_a`), a 9 mm rear tie flange, and a 7 mm top portal cross-bridge (`u_a = -2.0..+5.0`), tied by the 8 mm A-to-B triangulation bridge on its 100% supported base plate (`|u_b . n| = [0.000, 1.000]`).
  - **M4-cleared continuous wrapped inboard/outboard bypass box & integral 6801 inner-ring step:** aft trim above `z = CARRIER_HUB_TRIM_Z = -8.0 mm` stands back to **`CARRIER_UPPER_X0 = 169.0 mm`** (`1.0 mm` nominal off the hip end plate; `0.945 mm >= 0.90 mm` B-Rep), with a bounded upper M4 fastener relief pocket (`x <= 174.6`, `|y| <= 89.0`, `z in [46.8, 63.5]`) clearing the upper M4 x 25 socket head & washer across `[-30, +30] deg`, compensated by widening the forward `-v_b` inboard bypass beam to `PITCH_B_NEG_BYPASS_W = 43.0 mm` alongside the `PITCH_B_BYPASS_HALF_W = 36.0 mm` `+v_b` wrap (`32 mm` inboard A-to-B tie web, `24 mm` inboard pitch-boss collar). A monolithic **`13.7 mm` OD x `0.5 mm`** axial inner-ring standoff boss (`CARRIER_6801_STEP_D = 13.7 mm` inside SKF 61801-2RS1 shaft abutment `da = 13.6-13.8 mm`, concentric with the `11.90 mm` ab/ad shaft bore, `3.60 mm` clear of the `20.9 mm` hip-boss seat bore and `>= 0.20 mm` clear of the `6801-2RS1` rubber seal lip land `d2 ~ 14.1 mm` and outer race; `CARBON-R5-2 / m5`) seats directly on the front `6801-2RS1` inner ring at `x = +/-176.0 mm`, positively locking `CARRIER_X0 = 176.5 mm` with zero inward axial play when retained aft by the `12 x 13.7 x 0.5 mm` thrust washer and `DIN 6799-9` E-clip (`m6`).
  - **Radial coaxial hex-key access windows (`y >= 103.5 mm`) on BOTH small drums:** opens **`60 deg`** (`12/72` directions) on Small Drum A and **`40-45 deg`** on Small Drum B for an unobstructed `0 deg`-tilt, `1.7 mm` dia x `100 mm` hex key at `y = 105.75 mm`.
  Verified by exact centre-inside ray-parity 3D Wilson Q6 FEA (`odd_ray_cols = 0`, aligned to `PITCH_MOTOR_FACE_Y = 98.75` so the 4.0 mm motor plate has exact thickness at `h = 2.00 mm` [2 elements, `V_vox/V_cad = 0.985`, gated as the conservative mesh] and `h = 4/3 mm` [3 elements, `118,953` hex, `V_vox/V_cad = 1.0105`, SA-PCG `rtol = 1e-9` verification below]; `h = 2.50 mm` coarse sensitivity stays within a 30-35% band; Joint A gated `>= 450 N/mm` and Joint B gated `>= 400 N/mm` printed floor coupled directly to `cad/build_capstan.py`, `m13`) with full condensed-bubble Gauss-point stress recovery, all vector rope loads (`100/100 N` preload, D52 `167.7/32.3 N +/-`, D50 `345/32.3 N +/-` and `345/0 N +/-`), the **full 64-combination `B x A` Cartesian load product** (`{0, pre, work+/-, 32+/-, 0+/-} x {0, pre, work+/-, 32+/-, 0+/-}`, explicitly including worst-case `(B32+, A0-)` and `(B0+, A32+)`), BOTH Joint B (`y = 135.5 mm`) and Joint A (`y = 117.5 mm`) flange-to-rim overlap stations, and `0.75x` printed PETG `E_eff = 1575 MPa`:
  - **Joint A motor-pad-fixed:** at exact-plate `h = 2.00 mm` (`34,369` hex, `V_vox/V_cad = 0.985`): **`k_u = 842.7 N/mm`**, **`k_v = 744.8 N/mm`**, **`k_dir_min = 709.8 N/mm`** (**`532.3 N/mm`** at `0.75x` printed `E_eff`), GP VM **`11.0 MPa` preload / `12.6 MPa` D52 working / `p99.5 = 7.7 MPa` D50 landing** (`25.2 MPa` peak).
  - **Joint B motor-pad-fixed:** at exact-plate `h = 2.00 mm` (`34,369` hex, `V_vox/V_cad = 0.985`): **`k_u = 849.5 N/mm`**, **`k_v = 501.0 N/mm`**, **`k_dir_min = 564.8 N/mm`** (**`423.6 N/mm`** at `0.75x` printed `E_eff`; FR mirror `k_u = 848.1 / k_v = 500.6 / k_printed = 422.8 N/mm`), GP VM **`5.3 MPa` preload / `7.7 MPa` D52 working / `p99.5 = 6.8 MPa` D50 landing** (`15.5 MPa` peak).
  - **Physical pitch-boss-anchored FBD (plain PETG, zero Al stator credit, full 64-combination `B x A` product, single-plane `y_mot = 98.750 mm` motor face with 2D centroid-matched weights + 3D centroid-matched 693 bearing seats with exact 3D moment equilibrium (`Mx = My = Mz < 1e-9 N*mm`: `2.8e-14 N*mm` FL / `1.5e-14 N*mm` FR against exact `-R_L / cos(theta)`) + Small Drum B rigid-support beam flex evaluated at the exact FEA rim-overlap station `z = 31.75 mm` and across both flange-to-rim overlaps `[22.75, 24.00]` & `[30.50, 31.75] mm` under governing `345/0 N`, `0.75x` printed `E_eff`; `NEON-R6-5 / OPUS-R7-3 / CARBON-R11-2 / OPUS-R13-1`):** at exact-plate `h = 2.00 mm`, Small Drum B inward radial gap loss is **`0.213 mm` solid (`0.285 mm` printed)** at simultaneous A+B preload (`y = 131.0 mm`), **`0.362 mm` solid (`0.482 mm` printed)** at worst-vector B-only D50 landing (`y = 131.0 mm`; `0.545 mm` printed at flange `y = 135.5 mm`), and **`0.548 mm` solid (`0.731 mm` printed; FR `0.732 mm`)** under worst-case simultaneous A+B D50 landing (`(B32+, A0-)`) at `y = 135.5 mm` (`z = 31.75 mm`); adding Small Drum B's own beam flex at the exact same station `z = 31.75 mm` (`+0.0052 mm` clamped / `+0.0167 mm` pinned at `gap = 0.05 mm`, `345/0 N`) yields **`0.736 mm` (clamped) / `0.748 mm` (pinned)** (FR `0.737 / 0.749 mm`; inboard overlap `[22.75, 24.00] mm` stays `<= 0.593 / 0.618 mm` — all `<= 0.80 * CAPSTAN_RUNNING_GAP = 0.800 mm`). Accounting for the physical 5-turn outer strand groove offset (`+/-2.0 * ROPE_GROOVE_PITCH = +/-2.6 mm`, `NEON-R7-2 / NEON-R8-1 / CARBON-R8-3 / OPUS-R8-3 / OPUS-R8-4 / OPUS-R13-1`) via the **exact monolithic Schur-complement 3D-carrier + 4-beam coupled solver** (coupling the symmetric `12x12` printed carrier compliance `C_car` including the `4.0 mm` PETG motor-plate rotational stiffness `k_theta = 354.8 / 221.1 kN*mm/rad` on Joint B1/A1, directly evaluating coupled drum displacement on BOTH Small Drum B `w_drum_B(z = 31.75 mm)` AND Small Drum A `w_drum_A(z = 13.75 mm)` on the physical 693 bearing seat `[brg0-1, brg1+1]` 3D centroid-matched to exact `(c_j, y_brg = 141.750 / 123.750 mm)` with 2D centroid-matched `y_pad = 98.750 mm` motor pads and exact 2x2 pad-covariance `"M"` couples + exact rigid-body 1D beam condensation, exact 3D moment equilibrium `4.3e-14 N*mm` FL / `3.6e-14 N*mm` FR `< 1e-9 N*mm` on all production monolithic reactions, and exhaustive 128-state symmetric & one-sided bore slip-fit clearance `gap = 0.025..0.05 mm` with guaranteed zero-artificial-spring PDAS + L-BFGS-B bounded-QP + Dual Active-Set convergence `viol = 0.0`) shows that at the gated conservative `h = 2.0 mm` mesh, winding `A-` outboard (`all4`) exceeds `0.800 mm` under monolithic pinned (`0.803 mm` FL / `0.804 mm` FR at `gap = 0`, `0.813 / 0.814 mm` at `gap = 0.05 mm`) and reaches `0.806 mm` (`0.828 / 0.829 mm` at `gap = 0.05 mm`) under conservative back-wall-included `coupled_series` (coupled `R_693_B = 224.0-239.5 N`, `R_693_A = 144.8 / 155.0 / 162.4 / 232.5 N` FL and `143.3 / 153.6 / 161.0 / 232.5 N` FR across clamped / elast20k / series / pinned, inside the D36 path (a) held band), so winding **`A+` outboard** (physically: the strand leaving Small Drum A's cross hole on the **Motor-B / `8 mm` thick-cheek side** wound onto the outboard half of the core at `y = +115.6 mm` left `FL`/`BL` and `y = -115.6 mm` right `FR`/`BR`, with `A-` inboard at `y = +110.4 / -110.4 mm` per `docs/rope_routing.md` section 4) is mandated for conservative-mesh gate compliance and extra running-gap margin (note that at the finer exact-plate `h = 4/3 mm` mesh below, unconstrained `all4` itself drops to `0.643-0.662 mm <= 0.800 mm`; `OPUS-R10-8`), whereas **mandatory `A+` outboard (`ha = +1`)** passes `<= 0.800 mm` across **every** BC, bore slip-fit, and **both** Small Drum B and Small Drum A on BOTH `FL` and `FR`: Small Drum B **`0.680 mm`** clamped (`0.688 mm` slip05; FR `0.681 / 0.689 mm`), **`0.687 mm`** elastic `20k` (`0.689 mm` slip05; FR `0.688 / 0.690 mm`), **`0.692 mm`** series `10,560` (`0.692 mm` slip025 / `0.692 mm` slip05; FR `0.692 / 0.693 / 0.692 mm`), and **`0.729 mm`** pinned (`0.739 mm` slip05; FR `0.730 / 0.740 mm`) on the exact bearing seat (and **`0.735 mm`** / **`0.740 mm`** slip05 series, **`0.788 mm`** zero-gap / **`0.793 mm`** slip025 / **`0.798 mm`** slip05 pinned under the conservative back-wall-included sensitivity, FR `0.736 / 0.740 / 0.787 / 0.793 / 0.798 mm`), and coupled Small Drum A **`0.475 / 0.491 / 0.503 mm`** clamped/elast20k/series (`0.637 / 0.655 mm` pinned/slip05; FR `0.504 / 0.638 / 0.656 mm`) on the bearing seat and **`0.542 / 0.702 / 0.720 mm`** series/pinned/slip05 under back-wall sensitivity (FR `0.536 / 0.693 / 0.711 mm`) — **all 27 keys in `CARRIER_A_POS_GAP_KEYS`** enforced on **BOTH `FL` and `FR`** in `cad/build_carrier.py:carrier_fea_gate_checks()` and `__main__` (`OPUS-R9-1 / OPUS-R9-2 / OPUS-R9-3`). **Finer exact-plate carrier mesh verification (`h = 4/3 mm`, `118,953` hex, `V_vox/V_cad = 1.0105`, `odd = 0`, 3 exact elements across the 4.0 mm motor plate, SA-PCG `rtol = 1e-9`, reproducible via `python -m cad.build_carrier --check-refinement`, `OPUS-R9-5 / OPUS-R10-8`):** characterizes the `2-12 um` back-wall A+ pinned margin at `h = 2.0 mm` (`0.788 / 0.798 mm`): at `h = 4/3 mm`, the finer mesh captures thicker outboard portal cheeks (`vol_out = 110.2` vs `103.5 cm3`) and `k_theta_B1 = 412.8 / k_theta_A1 = 250.1 kN*mm/rad`, lowering mandatory `A+` Drum B totals to **`0.560-0.569 mm`** coupled / **`0.595 mm`** (`0.605 mm` slip05) pinned on the bearing seat and **`0.589 mm`** series / **`0.620 mm`** (`0.625 mm` slip025 / **`0.630 mm`** slip05) pinned under back-wall sensitivity, while unconstrained `all4` also drops well below `0.800 mm` to **`0.643 mm`** (`0.656 mm` slip05) back-wall series and **`0.652 mm`** (`0.662 mm` slip05) bearing-seat pinned (and even restricting `boss_nodes` strictly inside `[Y0, Y1]` with `r <= 10.73 mm` stays at `0.577 / 0.602 mm` bearing seat and `0.598 / 0.628 mm` back-wall), confirming `h = 2.0 mm` is conservative by `~16-21%` and the back-wall pinned+slip05 margin widens to `~170 um` under refinement. Small Drum A boss-fixed gap loss at `y = 117.5 mm` stays **`0.157 mm` solid (`0.209 mm` printed; FR `0.211 mm` <= 0.45 mm)** at preload and **`0.424 mm` solid (`0.565 mm` printed; FR `0.566 mm` <= 0.80 mm)** under worst-case landing, with motor pad tilt `0.29 deg` preload / `0.72 deg` landing, preload GP VM **`9.2 MPa`**, and worst combined A+B D50 landing GP VM **`24.4 MPa`** raw peak (**`p99.5 = 7.0 MPa`**; FR `24.4 / 7.0 MPa`). Positive bidirectional axial carrier retention uses the integral `13.7 mm` OD x `0.5 mm` inner-ring standoff boss on the front 6801-2RS1 inner race plus the aft `12 x 13.7 x 0.5 mm` thrust washer and `DIN 6799-9` E-clip (`docs/assembly.md` section 5). Carriers remain held with D36/D47/D54/D55/D56/D59.
- **Large-drum jackscrew spanner room & monolithic 6-flat hex-socket anti-rotation on all 24/24 ends (`DOG1-CAD-BOM-DOCS-7`, `NEON-R3-5`, `NEON-R4-3`, `CARBON-R4-4`, `NEON-R5-2`).**
  `tensioner_layout()` reserves full `below = 5.75 mm` rim-side spanner clearance at the hex head and clamp nut (`axis_r = 52.46 mm`, D55 rope-corner overlap `0.195 mm`, washer bend angle `54.5-75.9 deg`, full-slack M3 x 30 protrusion `5.1 mm` past the nylock nut). `_terminate()` builds a **monolithic 6-flat `5.70 mm` AF hexagonal socket** (`TENSIONER_ANTIROT_CLEAR = 0.10 mm`, flats at `+/-n` and `+/-60 deg`, `3.5 mm` `-s` collar extension, full-height `9 mm` `-n` tie beam into the end block, twin `3.75 mm` rim shoulders framing the `1.50 mm` open rope slot, tapered rope-clear roof, and straight axial hex-head insertion from `-s`). To eliminate Round 5's Pitch Motor B/A fixed-end interference on the ab/ad carriers (`NEON-R5-2`: `74 mm3` cut severing flat `k = 5` on `carrier_fl/bl` -> `53.1 MPa` Q6 stress, and 4/6 walls cut on `carrier_fr/br`), `cad/parameters.py` trims the ab/ad fixed-end anchor land from `15.0 deg` to **`ABAD_DRUM_FIXED_LAND_DEG = 5.0 deg`** (`abad_drum_sector(side)`, `ABAD_DRUM_SECTOR_DEG = 159.3 deg`, keeping `1.60 deg` of grooved cylindrical rim past the extreme `-30 deg` tangent before the `3.40 deg` half-round cap while keeping full `15.0 deg` on the tensioning end). Verified by multi-plane `hex_socket_wall_checks()` (3 axial planes + `-s` collar) and exact-volume 3D Wilson Q6 FEA (`cad/build_capstan.py:jackscrew_antirot_fea_metrics`, `h = 0.5 mm`, `T = 0.50 N*m`): **ALL 24/24 large-drum ends** (all 16 pitch-drum ends + all 8 ab/ad ends across `carrier_fl/fr/bl/br`) retain **6/6 intact hex-socket walls and 6/6 intact `-s` collar walls** (`>= 2.71 mm` wall backing on right fixed end, `0.0 mm3` motor cut on left fixed end, `>= 6.0 mm` full-slack hardware clearance to pitch motors), with nominal ISO 4017 (`e = 6.35 mm`) `0.75x` opening `0.166-0.169 mm` and away GP VM **`23.7-23.9 MPa`**, and ISO 4017 `e_min = 6.01 mm` `eff_AF = 5.939-5.942 < 6.01 mm` and away GP VM **`28.5-28.7 MPa`** (`<= 35 MPa`, `<< 50 MPa` PETG yield).
- **All 12 small drums (`capstan_small_drum_a` & `capstan_small_drum_b`) full-length bonded 8 x 5 mm seamless 304 SS sleeves, non-tautological FE beam solver, torsion-included fatigue & consistent elastic motor-bearing C0 audit (`CARBON-R3-5`, `NEON-R4-4`, `CARBON-R4-2`, `OPUS-R4-3`, `NEON-R5-1`, `CARBON-R5-3`, `NEON-R5-5`, `OPUS-R5-2/4/5`, Deep Formal `M1..M6 / m1..m4 / m8..m13`, `CARBON-R6-2`, `NEON-R6-3/4`).**
  Un-sleeved `capstan_small_drum_a` (8 of 12 small drums) reached `11.63 MPa` (clamped ab/ad at `450.0 N/mm` gate floor; `12.24 MPa` at live `h = 1.5` Right `482.6 N/mm`, `12.43-13.07 MPa` at live `h = 2.0` `493.1-529.2 N/mm`), `13.18 MPa` (`elast20k` at floor; `13.78-14.58 MPa` live), `16.89-19.39 MPa` (D56 fixture), and `23.90 MPa` (in-situ pinned) notched PET-CF interlayer `sigma_zz` (`> 12 MPa` across `elast20k`/D56/pinned, `NEON-R6-3 / NEON-R11-1 / OPUS-R11-2 / NEON-R12-3`). Therefore **all 12/12 small drums** (`8x capstan_small_drum_a` at `17.5 mm` + `4x capstan_small_drum_b` at `35.5 mm`, with `12.0 mm` outboard bosses clearing carriers and hip blocks by `0.500 mm`, and stepped `16.0 mm` upper hub on Drum B) now carry a full-length **`8.00 mm` H7-reamed bonded slip/light-transition bore** with a **continuous seamless 8 mm OD x 5 mm ID 304 stainless steel reinforcement sleeve** (`E_sleeve = 193 GPa`) bonded into PET-CF with **plastic-rated structural 2-part epoxy ONLY** (never anaerobic methacrylate retaining compound on PET-CF thermoplastic; `<= 8.3 MPa` Lamé hoop at max `0.015 mm` residual interference / `0.0 MPa` nominal vs `55 MPa` / `165 MPa` notched splitting stress on the old `7.90 mm` press fit; governing `345/0 N` slack-out landing bond shear `1.46 MPa` -> `SF = 6.86` on Drum A and `0.71 MPa` -> `SF = 14.1` on Drum B at `10 MPa` adhesive, `OPUS-R5-4 / CARBON-R6-2 / NEON-R6-3 / NEON-R7-1 / OPUS-R8-2`), a **`3.2 mm` close M3 clearance bore** (`SMALL_DRUM_SET_SCREW_CLEAR_D = 3.2 mm`, `z = 0.4..3.6 mm`, preserving `0.4 mm` PET-CF rims) through the printed PET-CF outer hub wall (`r = 4.0..6.0 mm`) so both the M3 alignment screw during bonding and the `M3 x 4` DIN 916 set screw pass cleanly into the pre-tapped `M3 x 0.5` 304 SS sleeve (`NEON-R7-1`).
  Outboard (`z = 11.0..17.5 mm` on Drum A, `z = 29.0..35.5 mm` on Drum B), each sleeve carries a **6.5 mm 5 mm OD x 3 mm ID 304 SS dowel bushing** lapped to `0.01-0.03 mm` diametral slip fit and bonded steel-in-steel (2-part epoxy or Loctite 638 + Henkel SF 7649 activator for passive stainless; zero steel-in-steel hoop yielding).
  Per `CARBON-R5-3 / NEON-R7-1 / NEON-R7-3 / OPUS-R8-2`, `docs/assembly.md` section 2 and `docs/rope_routing.md` section 3 mandate machining and deburring every 304 SS sleeve **before** bonding into PET-CF and **before** bonding the `5 x 3 mm` bushing: cross-drill `1.4 mm` at `z = 9.25 / 27.25 mm`, drill **`2.5 mm`** (`M3_TAP_D`) before tapping `M3 x 0.5` at `z = 2.0 mm`, countersink/file all outer steel edges, ream and deburr the open **`5.0 mm`** through-bore and polish all four internal rope-hole edges smooth with abrasive cord/diamond needle file, H7-ream and bond the sleeve with plastic-rated structural 2-part epoxy using a 1.4 mm rope-hole pin and an M3 screw through the `3.2 mm` PET-CF clearance bore into the tapped sleeve, and bond the lapped `5 x 3 mm` bushing + check/ream its commercial `3 mm` ID and bond the `3 x 12 mm` dowel steel-in-steel whenever slip-fit last.
  Solved via the physical coupled two-body contact Euler-Bernoulli solver (`cad/build_capstan.py:small_drum_b_beam_analysis`, `small_drum_a_beam_analysis`, & `small_drum_a_interlayer_metrics`, converged with non-tautological FE nodal reaction `kc @ u - fc` equilibrium residuals `< 1e-4 N` force and `< 1e-3 N*mm` moment [`< 1e-7` relative], exact closed-form 2D transformed-section subtraction of BOTH the `3.0 mm` steel M3 tap and the `3.2 mm` PET-CF outer clearance bore across `z = 0.4..3.6 mm`, `E_shaft = 210 GPa`, `E_sleeve = 193 GPa`, coupled to the guaranteed carrier & hip gate floors `k_693 = 450 / 400 / 450 N/mm` (`P.JOINT_A/JOINT_B/ABAD_693_STIFFNESS_FLOOR_N_PER_MM`; live carrier `423.6 N/mm` and live hip `h = 1.5/2.0` `482.6-529.2 N/mm`), swept across all rope groove stations, tight / one-sided set-screw-seated contact with zero rotational weld at `z = 0`, exact rotating D-flat section modulus for `MOTOR_SHAFT_FLAT_DEPTH = 0.65 mm`, sleeve closed-tube + M3-net-section torsional shear VM, and BOTH D50 landing states: `345/32.3 N` [`340.5 N`, `2.27 N*m`] AND `345/0 N` slack-out [`345.0 N`, `2.50 N*m`], `CARBON-R6-2 / NEON-R6-3 / NEON-R6-4 / NEON-R8-2 / CARBON-R8-1 / NEON-R11-1 / OPUS-R11-2`):
  - **PET-CF notched inter-layer `sigma_zz` (`K_t = 2.28` at rope cross hole):** **`0.83-4.01 MPa`** on sleeved `capstan_small_drum_a` (`1.92 MPa` working; `<= 5.39 MPa` at `E_petcf = 5000 MPa`; vs `13.18-23.90 MPa` `elast20k`/D56/pinned un-sleeved failure!) and **`0.68-6.63 MPa`** on sleeved `capstan_small_drum_b` across all nominal D56 clamped/pinned and in-situ groove/floor/elastic bounds including `345/0 N` slack-out (rising to **`6.78 MPa`** D56-pinned / **`7.09 MPa`** in-situ pinned at `E_petcf = 5000 MPa`, returned directly by `small_drum_b_bending_stress_mpa()`, `NEON-R7-3 / NEON-R8-2`) — all `<= 12 MPa` (`>= 1.7-3.0x` margin; un-sleeved Drum B fails at `29.4 MPa` D56 rigid-clamp / `31.9 MPa` in-situ pinned), keeping D36 path (a)'s uniform `12 mm` shaft protrusion (`7.0 mm` engagement). The 8 x 5 mm 304 SS sleeve carries ~85-92% of the bending moment in the sleeved core and boss sections (0% at the hub mouth `z = 0^-`, where the bare 5 mm shaft carries 100%).
  - **304 SS sleeve bending, torsion VM & fatigue (`Sy ~ 205 MPa`, `Su = 515 MPa`, `Se ~ 190 MPa`, `NEON-R8-2 / CARBON-R8-1 / NEON-R9-3`):** on Drum A, worst-case D50 combined bending + torsion VM stays `<= 112.5 MPa`; on Drum B, `9.7-75.7 MPa` bending at the `z = 27.25 mm` cross hole and `2.6-189.5 MPa` bending / **`<= 198.7 MPa` combined bending + torsion VM** (`198.62 MPa` exact, 96.9% of annealed 304 `Sy = 205 MPa`; `tau_nom = 26.6-29.4 MPa`, M3-net-section amplified) when bonded across the full `3.2 mm`-cleared circular-chord `z = 2.0 mm` M3 tap span (`Kt = 2.2` localized hole-edge shakedown at landing) — rising to `208.5 MPa` bending / **`216.8 MPa` VM** (`E_petcf = 3500 MPa`) to **`217.8 MPa` VM** (`E_petcf = 5000 MPa`, both `> 205 MPa` annealed 304 yield) if epoxy is kept clear of `z <= 3.6 mm` (unbonded M3 keep-out sensitivity, so use full-length bonding right up to the thread relief and cold-drawn/1/8-hard 304 `Sy >= 310-380 MPa` or 17-4PH if D36 path (a) is ever pursued!). Under physical one-sided set-screw slip-fit seating (`gap_mm >= 0.005 mm`, `>= 10 um` diametral clearance) WITH working closed-tube sleeve torsion (`tau_nom = 11.52 MPa`, Peterson hole-in-tube torsion `Kt_t = 2.0`; `NEON-R6-4`), the bonded M3 tap cycles `+90.50 / -30.97 MPa` (`sigma_alt = 60.74 MPa`, `sigma_mean = 29.77 MPa`), giving **DE-Goodman fatigue `SF = 1.17`** (`1.173` bonded; bending-only `1.20`, peak `0.94`, zero-gap `1.42`; **`1.07`** if `z <= 3.6 mm` unbonded) — folded into the D36 path (a) strict-xfail hold (`CARBON-R6-2 / NEON-R6-4 / NEON-R8-2 / CARBON-R8-1`).
  - **Bare 5.0 mm motor shaft (`z = 0^-` D-flat & `z = -5 mm` root) & 3 mm dowel (`NEON-R9-3 / NEON-R9-4 / OPUS-R10-2`):** in-situ clamped tight D-flat at `345/32.3 N` is **`534.0 MPa` bending / `565.5 MPa` von Mises** (`515.7 / 539.9 MPa` root) at `z = 27.25 mm, k = 423.6 N/mm`, rising to **`596.4 MPa` bending / `624.8 MPa` von Mises** (`561.8 / 584.2 MPa` root) at `z = 29.85 mm, k = 400.0 N/mm`, and at `345/0 N` slack-out reaching **`638.2 MPa` von Mises** (`596.0 MPa` root VM, `SF = 1.332` at the `850 MPa` floor / `SF = 1.880` at `1200 MPa`) at `E_petcf = 3500 MPa` and **`640.8 MPa` von Mises** (`598.3 MPa` root VM, `SF = 1.326` at the `850 MPa` floor / `SF = 1.873` at `1200 MPa`) at stiffer dry `E_petcf = 5000 MPa` — gated uniformly across BOTH Drum A and Drum B at BOTH moduli against ONE shared allowable `P.MOTOR_SHAFT_SY_MIN_MPA / P.SHAFT_STATIC_SF = 850.0 / 1.25 = 680.0 MPa` (`SF >= 1.25`, dropping `800 MPa` grades that dip to `1.248 < 1.25` at `E = 5000`; `99-264 MPa` in the 3 mm hardened dowel; Drum A D-flat VM `397.144 MPa` at `E = 3500` / `397.305 MPa` (`<= 397.31 MPa`) at `E = 5000 MPa`). At working load (`164.8 N`, `t_wrk = 981.65 N*mm`, `z = 29.85 mm`, `k = 400 N/mm`), rotating-bending amplitude is `288.6 MPa` rigid clamp / **`220.7 MPa`** (`220.70 MPa` exact) elastic motor bearings (`223.5 MPa` at standing preload) with `46.55 MPa` (arc) / `58.45 MPa` (flat) mean torsion. Applying Shigley Distortion-Energy-Goodman (`Su = 2,000 MPa`, `K_fsm = 1.5`) proves D36 path (a) MUST use a **5 mm h6 hardened & ground 52100/GCr15 linear shaft (`58-62 HRC`, `Sy >= 1200 MPa`, static `SF = 1.88` at `E = 3500` / `SF = 1.873` at `E = 5000` under `345/0 N`, Marin `Se = 540 MPa`, DE-Goodman elastic-bearing fatigue `SF = 1.48` [`1.485`], rigid-clamp `SF = 1.16`, series bearing+internal-shaft `SF = 1.77` [pure bending `1.63 / 1.25`])** or verified **pre-hardened 4140 HT >= 34 HRC (`Sy >= 850 MPa`, static `SF = 1.33` at `E = 3500` & `E = 5000`) / 17-4PH H900 (`Sy >= 1000 MPa`, static `SF = 1.56-1.57`)** — NEVER as-supplied annealed O1/4140/silver-steel drill rod (`Sy ~ 350-500 MPa`, DE-Goodman fatigue `SF = 0.54`), recorded in D36, `bom/bom.csv`, `docs/assembly.md`, and `docs/rope_routing.md`.
  - **D36 path (a) consistent elastic bearing C0, set-screw pin & sub-1.5 fatigue hold findings (`OPUS-R5-2`, Deep Formal `M3 / m11`, `CARBON-R6-2`, `NEON-R6-4`, `NEON-R8-3`, `NEON-R9-4`, `OPUS-R9-4`):** rigid-clamp tight/one-sided in-situ `693ZZ` reactions stay `96-125 N <= 150 N`, **but** under the consistent elastic motor-bearing (`k_r = 20,000 N/mm`) and series bearing+internal-shaft-bending (`k_r_series = 10,560 N/mm`) BCs required to relax shaft bending, clamped in-situ `693ZZ` reactions jump to **`151.4-177.6 N`** at the `400 N/mm` floor (**`151.4-158.2 N`** `elast20k`, `101-105% C0`, and **`172.1-177.6 N`** `series`, `115-118% C0`) and **`155.1-181.2 N`** at live coupled `k_b = 423.6 N/mm` (**`155.1-161.9 N`** `elast20k` and **`175.6-181.2 N`** `series`) — breaching `C0 = 150 N` alongside symmetric `0.05 mm` gap (`203.2 N`) and pinned (`194-280 N`)! Moreover, by static equilibrium (`M_root + 43 R_693 = 10,981 N*mm`), cantilevered D36 path (a) statically overloads EITHER the motor's internal `685ZZ/695ZZ` front bearing (`547-814 N` on Drum B [`810.0 N` @ `E=3500`, `813.2 N` @ `E=5000`] and `630-707 N` on Drum A at `s = 12 mm` [`706.2-706.4 N` peak at `345/0 N` outer groove `z = 11.85 mm` at the `450 N/mm` floor; `699.1-699.4 N` at live `h = 1.5` `482.6 N/mm`; rising to `741.8 N` / `119.0 MPa` sleeve VM / `417.8 MPa` shaft D-flat VM only if a degraded hip pad ever softened to `300 N/mm`], i.e., `1.3-2.9x C0`, plus `299 N` on Drum B at standing preload `1.06x 685ZZ C0`) OR `693ZZ` (`151.4-280 N > 150 N C0`), puts `1.0-3.3 kN` radial force on the M3 set-screw pin (`> 0.6-1.0 kN` holding power), and falls below `1.5` working fatigue under rigid/20k BCs (`SF = 1.17` bonded / `1.07` unbonded 304 SS M3 tap DE-Goodman, `1.48` 52100 shaft DE-Goodman). Enforced as strict-xfail hold tests in `tests/test_audit_20261207_cad.py` alongside the 12-motor Catch-22, with post-landing hand-turn small-drum inspection added to `docs/rope_routing.md` section 5 — decisively settling D36 in favor of **path (b)**!
- **Chassis core cable pass-throughs (`DOG1-CAD-BOM-DOCS-8`).** `cad/build_chassis.py` cuts
  an aligned 12 x 8 mm ToF cable slot through the front core end wall and `tof_mount` flange
  (inside the hip block's ToF notch) and self-supporting 45 deg-roofed leg harness cutouts in
  all four core side walls.

**Fixed in parameters, BOM and docs:**
- **VL53L1X timing & Short distance mode (`DOG1-FIRMWARE-PI-SIM-APP-3`, Council R2 `OPUS-2`, R3 `OPUS-R3-6/7`).**
  `TOF_TIMING_BUDGET_US` raised from 15000 to **33000 us**, `TOF_PERIOD_MS` from 20 to **40 ms**
  (25 Hz), and `TOF_DISTANCE_MODE = "short"` made the single source of truth in `cad/parameters.py`
  (firmware-side `gen_params.py` validation, `tof_hw.cpp` `static_assert`s, `xdrive_config.py --cs-pin`,
  `CAN rx dropped`, and `, fsr` telemetry live on the parallel `firmware-pi-sim-app` slice merged at
  integration). Satisfies the VL53L1X timing minimum plus 4 ms
  inter-measurement guard; per the ST VL53L1X datasheet (measured on an 88% white target at
  100 ms timing budget and full 16 x 16 SPAD array), Short mode reaches 136 cm dark /
  135 cm in strong ambient light whereas Long mode drops to 73 cm in strong ambient light;
  actual outdoor range at our 33 ms budget, 8 x 8 SPAD ROI, and 20-33.5 deg grazing dark ground
  is unmeasured until verified in `docs/calibration.md` section 6 step 4 (supersedes D24's 50 Hz / 15 ms /
  Long mode and spec 4.1/4.3's 50 Hz / <30 ms latency; `docs/perception.md`, `docs/spec.md` and
  D24 updated). Worst-case obstacle-to-data latency rises from ~35 ms to **~73 ms** (40 ms period
  + 33 ms integration); at `GAIT_SPEED_MAX_MM_S = 600 mm/s` the extra ~38 ms adds only **~23 mm**
  of travel out of the ~633 mm flat-ground trigger range (D24).
- **BOM shortfalls (`DOG1-CAD-BOM-DOCS-1`, `-8`, `-12`).** Added the 22 mm OD x 0.9 mm wall
  pitch-shaft spacer tube, replaced retired `PRT-14425` with active `SparkFun PRT-17912`
  (150 mm flexible Qwiic-to-male-pin jumper) extended with 4 of the BOM's 200 mm
  female-to-female Dupont jumpers (heat-shrunk inline) for a 350 mm Qwiic-to-female-socket
  VL53L1X lead mating with Teensy 4.1 male headers, added the 40-pack of 200 mm
  female-to-female Dupont jumpers covering the 8-wire SPI0 BNO086 IMU, VL53L1X extension,
  UART3 and fan leads, bumped DIN 125
  M3 washers to qty 2 (200 >= 128 needed), added dedicated M3 x 8, M3 x 10 and M3 x 25/30
  socket-head screw packs, replaced the generic M4 assortment with dedicated ISO 4762
  **M4 x 20** (22 needed: 6x core splice at 10.0 mm grip -> 16.6 mm stack, 16x hip-saddle floor/side at 12.0 mm grip -> 18.6 mm stack) and **M4 x 25** (8 needed,
  16.0 mm hip-block end wall -> 22.6 mm stack) bolt packs plus **DIN 125 M4 flat washers**
  (60 needed) and **DIN 985 M4 nylon-insert locknuts** (30 needed; `CARBON-R3-4`, `OPUS-R4-4`), upgraded the
  8x 6801 bearings to **branded SKF 61801-2RS1 (`C0 = 915 N`) / NSK 6801DDU (`C0 = 1040 N`)** (HELD from ordering per `CARBON-R6-1 / OPUS-R6-1 / OPUS-R7-1` until D54/D59 settles governing `1,461 N` self-consistent `259.6 N` landing C0 via third bearing / wider span / `6001-2RSH` or owner `160 N` cap),
  replaced the generic "12 mm E-clip" line with exact **`DIN 6799-9` E-clips** (`9.0 mm` groove for 10-14 mm shafts)
  plus **`12 x 13.7 x 0.5 mm` stainless inner-ring thrust shim washers** (`m6`), replaced annealed drill rod with a
  **5 mm h6 hardened & ground 52100/GCr15 linear shaft (58-62 HRC)** (`M5`), added `qty 2` of the `8 mm OD x 5 mm ID` and `qty 1` of the
  `5 mm OD x 3 mm ID` seamless 304 stainless steel tubes covering bonded sleeves and dowel bushings for **all 12/12 small drums** (`NEON-R4-4`,
  `CARBON-R4-2`, `OPUS-R5-4`, `NEON-R6-3`), upgraded the `qty 2` 12 mm x 300 mm ab/ad shaft bars (for 2x 102 and 2x 112 mm shafts) to **pre-hardened 4140 HT (28-32 HRC) or hardened 52100/SUJ2/CF53 (`Sy >= 650 MPa`, `SF >= 2.06` at `316.1 MPa`, `NEON-R6-1`)**,
  bumped PETG filament to qty 4 and synced its basis to `3399 cm3` (`~3.24 kg` printed at 75% fill) and synced
  `cad/parameters.py` / `sim/model.py` bottom-up masses (`MASS_HIP_BLOCK = 0.54 kg`, `MASS_CARRIER_STRUCTURE = 0.71 kg`,
  `MASS_TOTAL_TARGET = 9.71` -> `8.94 kg` total, `579 x 405 mm` overall length; `NEON-R4-6`, `CARBON-R4-3`, `OPUS-R4-4`, `NEON-R5-3`),
  specified the DIN 705 20 x 32 x 14 mm shaft collar and bumped the 20 mm x 300 mm pitch-shaft bar to qty 2
  (for 4x 80.0 mm + kerfs), upgraded line 62 from generic 5-minute epoxy to toughened plastic-rated structural 2-part epoxy (`Loctite EA E-20HP` 50 ml, `>= 20 min` work life; `NEON-R9-4`) paired with its required 50 ml 2:1 manual applicator gun and 10-pack of 2:1 static mixing nozzles (`OPUS-R10-4 / NEON-R10-1`), and fixed a stray "forearm" typo. Totals (`bom/total.py`, 74 lines):
  **$2,536.43** as bought and **$2,591.43** with Pi 4 replacement (over the $2,200 D34 ceiling, D46 owner's call).
- **Calibration, wiring, safety and assembly docs (`DOG1-CAD-BOM-DOCS-4`, `-9`, `-10`, `-11`,
  `-13`, firmware R2/R3 handoffs).** Fixed `docs/calibration.md` section 3 from radians to
  degrees (`value_deg x 9.6 / 360`) matching `app/src/main.js` M25; removed `docs/wiring.md`
  section 8's live-stall contradiction with section 7; updated `docs/calibration.md` section 1
  for `xdrive_config.py --cs-pin`, section 2 for `CAN rx dropped 0` + 10-minute 12-driver
  CAN3 bench gate (D1E-16), section 4 for the mid-run BNO086 `RST` pulse recovery check, and
  section 5 for the 1 Hz USB serial `, fsr <FL> <FR> <BL> <BR>` readout (`firmware/src/main.cpp`);
  updated D25 ("Who drives") for no passive viewer auto-promotion on driver disconnect; removed
  `docs/safety.md:85`'s stale "slipping joint" claim; and updated stale cross-references and
  elbow pin press directions.

**New owner-decision hold folded into D36/D47 (`DOG1-CAD-BOM-DOCS-5`, `-15`):**
- **12-motor small-drum assembly Catch-22.** Monolithic 693 housings leave 11.0 / 29.0 mm past
  the 8.0 mm shaft (6.5 mm short of the 17.5 / 35.5 mm drums), while drum-first assembly places
  the 20.5 mm flange 5.0 mm off the plate overlapping the M3 motor washers/heads. Enforced as a
  strict xfail in `tests/test_audit_20261207_cad.py` alongside the governing `1,461 N` self-consistent (`1,128 N` @ `160 N`) front-6801 C0 hold (`CARBON-R6-1 / OPUS-R6-1 / OPUS-R7-1`), elastic-core washer-pads-only `0.871-0.891 mm` prying hold (`OPUS-R6-3`), unkeyed M4 hip shear-slip (`363-748 N`, `mu_req = 0.60-1.60`) & `x = 0` 1-leg roll-torsion (`M_x = 47.4 N*m`, `200.4 N/bolt`, `mu_req = 0.74`) / 2-leg chassis-splice separation (`663.0-708.5 N > 625 N`) hold (`NEON-R9-1 / NEON-R10-2`), and D36 path-(a) bearing/pin/fatigue holds (`OPUS-R5-2 / CARBON-R6-2`). Chassis core halves, hip blocks, carriers, small drums, pitch drums and 6801 bearings remain **HELD** until resolved together with D36/D47/D54/D55/D56 (strongly favouring
  D36 path (b) bell-mounted drums + bolted outboard bearing bridges + 7-wrap turned 6061 drums +
  third ab/ad bearing / wider span / `6001-2RSH` (or owner `160 N` cap) + positive hip/splice shear keys & upgraded lower `x = 0` splice bolts + unilateral-contact core check/stiffening + steel-pin cap ends in one cohesive redraw).
