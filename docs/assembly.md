# dog1 assembly

This guide takes dog1 from printed parts to a robot ready for calibration.
Read `docs/safety.md` first. Roping is in `docs/rope_routing.md`, wiring in
`docs/wiring.md`, and commissioning in `docs/calibration.md`. The reasons for
the geometry are in `docs/decisions.md` (D3, D5, D7-D19, D29). Corners are
FL, FR, BL, BR (front/back, left/right).

---

## 0. Open items (read first)

- **XDrive mounts are not designed, and the obvious place doesn't fit.** Each
  MKS XDrive Mini reads its motor's rotor magnet with its on-board AS5047P, so
  the board must sit on the back of its motor. Modelled there, 10 of the 12
  boards clash (D36). Settle a placement before the final build.
- **Motor shaft.** The MAD 5008 EEE has no output shaft on the mount side.
  Swap in a longer 5 mm shaft (D36, path (a)) after trying it on the 2 sample
  motors, or bolt the small drum to the bell (path (b)). The small drum's
  core is also too short for the rope's travel (D47). D47 lists the options
  and costs; print nothing that depends on them yet (section 1).
- **Small hardware that has no STL:** the knee spacer is a 9.4 mm length of
  7 mm brass tube (D58), the collar outboard of crank B on each pitch shaft is a 20 mm
  shaft collar, and the clip behind each ab/ad shaft is a 12 mm E-clip (groove
  the shaft). All three are in the BOM (D46).
- **Not in the BOM; buy only if needed:** an ST-Link V2 to recover a driver
  whose firmware was overwritten (`docs/calibration.md` section 1), and a 3 A
  inline fuse for the Pi's header fallback (`docs/wiring.md` section 1).
  Check the XDrive Mini's CAN and power connectors on arrival; the wiring lot
  assumes XT60 and loose CAN pins.
- **Measure before printing** the values listed in `docs/calibration.md`
  section 7: camera lens, battery envelope, motor, Pi 4 SoC position.

---

## 1. Print

`uv run python cad/export_all.py` writes every part to `stl/` (and STEP to
`stl/step/`), with quantities and materials in `stl/manifest.csv`. Every STL
is checked watertight and fits a 220 x 220 x 250 mm bed.

| Group | Parts (qty) | Material |
|---|---|---|
| Chassis | `chassis_core_front` (1), `chassis_core_rear` (1), `cam_mount` (1), `tof_mount` (1) | PLA+ |
| E-box | `ebox` (1), `ebox_lid` (1) | PLA+ |
| Battery | `battery_cradle` (1) | PETG |
| Hips | `hip_block_front` (1), `hip_block_rear` (1) | PETG |
| Carriers | `carrier_fl`, `carrier_fr`, `carrier_bl`, `carrier_br` (1 each) | PETG |
| Pitch drums | `capstan_drum_fl_a`, `capstan_drum_fl_b`, `capstan_drum_fr_a`, `capstan_drum_fr_b`, `capstan_drum_bl_a`, `capstan_drum_bl_b`, `capstan_drum_br_a`, `capstan_drum_br_b` (1 each) | PETG |
| Small drums | `capstan_small_drum_a` (8), `capstan_small_drum_b` (4) | PET-CF, 100% infill |
| Legs | `leg_crank` (8), `leg_distal_front` (4), `leg_distal_rear_left` (2), `leg_distal_rear_right` (2) | PETG |
| Feet | `leg_foot_cup` (4) | TPU 95A |

**Safe to print now:** `chassis_core_front`, `chassis_core_rear`, `cam_mount`,
`tof_mount`, `ebox`, `ebox_lid`, `leg_crank` and `leg_foot_cup`. **Hold** the
distal links (`leg_distal_front`, `leg_distal_rear_left`, `leg_distal_rear_right`):
the knee pin's edge pressure and the rear links' bending at the FSR groove are
the owner's call (D58, decision 6), and either fix redraws them. **Hold**
`battery_cradle` while where the fuse goes is open (D53). **Hold** the carriers (they carry the ab/ad drums), both hip
blocks, both small drums and the eight pitch drums: the small drum's rope
travel, its drive and where the drivers go are open (D36, D47), and each fix
moves or redraws them. Buy two motors and two drivers first, not twelve.

Print rope-loaded PETG parts with at least 4 perimeters and 40% infill.
`stl/manifest.csv` says how each loaded part goes on the bed
(`print_orientation`: links flat, drums flat, hip blocks as in D16; the
carriers' orientation is not settled, D55, and the battery cradle prints on its
closed +Y wall, supports under both rails' full length and the tie pads), and `fits_bed_as` the turn on the bed in that orientation:
the 228 mm rear distal links lie flat at 26 deg across a 220 mm bed, inboard
face down for the foot spigot. At 26 deg they leave 1 mm of the bed: with a
skirt or brim, turn them to 45 deg instead, which leaves 36 mm. The core halves stand on their splice faces
(D8), so the four IMU standoffs on the front half's floor print as sideways
pegs: turn on supports under them, and check the IMU sits flat on all four
before fitting it. Label the corner-specific parts as they come off the bed: the eight pitch
drums and four carriers are all different.

---

## 2. Prepare

- **Heat-set inserts** (M3 unless noted): crank bolt holes in each pitch
  drum hub (3 per drum), e-box corner posts (4), IMU standoffs (4), camera
  bracket and e-box lips in the core halves, ToF bracket holes in the front
  end wall (2), and M2.5 inserts in the four Pi 4 standoffs.
- **Bearings:** 16x 6704 (two per pitch drum), 24x MR106 (both seats of
  each crank elbow and front distal knee, D46), 8x 6801 (two per hip boss), 12x 693 (small drum
  outboard supports). Press them square with a vice and a socket on the outer
  ring only.
- **Shafts:** cut four 20 mm pitch shafts to **71.5 mm** and cross-drill each
  **12.2 mm** through, centred **12 mm** from its inboard end. Cut the 12 mm
  ab/ad shafts to **54 mm** (left legs) and **64 mm** (right legs). Deburr.
  Bought bar is rarely within the bearings' fit: slide a 6704 and a 6801 on
  before cutting, and turn or lap to fit if they bind or rock. Drill the cross
  hole on a drill press with the shaft in a V-block.
- **Small drums:** press a 3 x 12 mm hardened dowel 6.5 mm into each boss,
  except where section 5 says to fit it later.

---

## 3. Chassis core

1. Join `chassis_core_front` and `chassis_core_rear` at the splice with
   **6x M4** through-bolts, nuts inside.
2. IMU: SparkFun BNO086 on the four standoffs in the front half, flat, x
   forward (D8).
3. `tof_mount` on the front end wall with 2x M3 into the inserts; VL53L1X on
   its plate.
4. `cam_mount` on the front half's top lips with 4x M3; Camera Module 3 Wide
   on its plate with M2 screws and 3 mm standoffs.

---

## 4. Hip blocks

1. Press two 6801s into each boss of both blocks.
2. Bolt `hip_block_front` to the front end wall and `hip_block_rear` to the
   rear one, **4x M4** each. The rear block is the front block mirrored
   fore-aft (D15); do not swap them.
3. Ab/ad motors and their small drums, in the D16 order: press the 693 into
   its housing, place the small drum without its dowel, shim the hub 1 mm off
   the plate, press the dowel through the housing into the boss, then fit the
   motor from the far side, bolt it and tighten the set screw. Motor screws: M3, the length that leaves no more thread in
   the motor than its mount holes are deep (measure it on a sample, section
   7 of `docs/calibration.md`): M3 x 8 with a washer on the 4 mm plate for 3.5
   mm or more, M3 x 6 below that. A longer screw reaches the windings.

---

## 5. Carriers

1. Press the pitch shaft into the carrier's pitch boss from the outboard side,
   cross hole lined up with the carrier's ab/ad bore.
2. First fit the carrier ab/ad drum's fixed-end jackscrew, at the end next to
   the pitch motors, and run its nylon-insert nut on until the clamp nut sits
   against the block (`docs/rope_routing.md` section 4 step 4): it cannot go
   in once the motors are on (D49). Then bolt both pitch motors to the
   carrier's motor plate (4x M3 each, heads on the drum side; length as in
   section 4 step 3).
3. Fit the pitch small drums: `capstan_small_drum_a` on motor A,
   `capstan_small_drum_b` (long hub) on motor B, each with its dowel in the
   693 in its carrier housing. Fit the dowel last, as in section 4.
4. Offer the carrier to its hip boss and slide the ab/ad shaft in from the
   aft side through both 6801s, the pitch shaft's cross hole and into the
   carrier hub (press fit). Fit the retaining clip behind the aft bearing. The
   ab/ad shaft now locks the pitch shaft.
5. Check that the carrier swings freely through +/-30 deg of ab/ad.

---

## 6. Pitch stack and links (D11)

From inboard to outboard on each pitch shaft:

1. Pitch drum A (`capstan_drum_<corner>_a`) with its two 6704s.
2. `leg_crank` (A), bolted face to face onto drum A's hub with 3x M3.
3. Pitch drum B (`capstan_drum_<corner>_b`) with its two 6704s.
4. `leg_crank` (B), bolted onto drum B.
5. The shaft collar, snug but not preloading the bearings.

Then the 5-bar: `leg_distal_front` on crank A's elbow, the rear distal link
on crank B's elbow (6 x 20 mm pins pressed into the distal links run in the
two MR106s in each crank elbow). Use `leg_distal_rear_left` on FL and BL and
`leg_distal_rear_right` on FR and BR; the foot spigot always points outboard.
At the knee, the rear distal link's pressed pin runs in the front distal
link's two MR106s, with a 9.4 mm spacer cut from the 7 mm brass tube (deburr both ends, and file a small chamfer on the outer rim if the cut flared it: the tube is as wide as the bearing's inner land and must not touch its shield) between
the links (D58). The knee
pin is **6 x 30 mm**: the span is 25.5 mm, so a 20 mm pin pressed flush
outboard would never reach the inner bearing. Press it flush with the rear
link's outboard face; it stands 4.5 mm proud inboard, where nothing passes at
the knee (D11, D46). Cut each spacer square with a tube cutter, deburr both
ends and check it slides on the pin: 7 mm across, it touches only the
bearing's inner ring (the ring's land is about 7 mm; a wider washer presses on
the shield, the outer race or the link face, D58). The gap is 9.5 mm; the
link must swing freely with 0.1 mm of end play.

Check each leg by hand through its range: the cranks must never cross and
nothing may rub.

---

## 7. Feet

FSR402 in the pocket of `leg_foot_cup`, tail out through the slot. Cup on the
spigot, then the squash ball, clamped by 2x M3 through the ball shell with
washers inside and nylock nuts in the traps on the link's inboard face (D7).
Run the FSR tail in the link's groove.

---

## 8. Ropes

Rope all 12 drives and tension them as in `docs/rope_routing.md`.

---

## 9. E-box, electronics and battery

1. Pi 4 on its M2.5 standoffs, ports through the aft wall; heatsink on the
   SoC. Teensy 4.1, both bucks and the CAN board in the fore part. Nothing
   holds them yet (D47): pad them so they cannot rattle. The fuse and the loop
   key go outside, step 5.
2. Bolt `ebox` to the core lips with 4x M3 at x = +/-80, y = +/-38 mm.
3. Wire everything as in `docs/wiring.md`; camera flex through the fore-wall
   slot.
4. Fan in `ebox_lid`. Do not fit the lid screws yet.
5. `battery_cradle` on the lid: **M3 x 25** screws through the rail ends and
   the lid into the corner posts, in place of the lid screws (D29). Battery
   leads from the adapter down through the cradle floor hole; the positive
   out under the cradle's +X end, up through the 40 A fuse and the XT90-S
   loop key, both tied to the pads on the outside of the cradle's +X wall
   where the key can be pulled with the battery in place, then back under the
   cradle and down the lid hole (`docs/wiring.md` section 1, D47, D53). Do
   the tie test in `docs/wiring.md` section 7 before the pack goes on.

---

## 10. Next

Commission and calibrate on the stand: `docs/calibration.md`, following the
test order in `docs/safety.md`.
