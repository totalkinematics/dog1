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
- **Motor shaft, rope travel, and motor/small-drum assembly Catch-22 (D36, D47, D59).**
  The MAD 5008 EEE has no output shaft on the mount side (D36), the small
  drum's core is too short for the rope's travel (D47), and the monolithic
  693 outboard housings create an assembly deadlock on all 12 drives (D59):
  bolting the motor first leaves only 11.0 / 29.0 mm past the 8.0 mm shaft
  for 17.5 / 35.5 mm drums (6.5 mm short), while capturing the small drum
  first puts its 20.5 mm flange 5.0 mm off the plate overlapping the M3 motor
  washers and socket heads. Solve all three together in the D36/D47 drive
  redraw (bolted 693 bearing caps or D36 path (b) bell-mounted drums with a
  bolted outboard bridge); print nothing that depends on them yet (section 1).
- **Small hardware that has no STL:** the knee spacer is a 9.4 mm length of
  7 mm brass tube (D58), the pitch-shaft axial spacers are cut from 22 mm OD
  x 0.9 mm wall (20.2 mm ID) aluminum tube (per leg: 3x 1.0 mm, 1x 9.0 mm,
  1x 8.5 mm; D59), the collar outboard of crank B on each pitch shaft is a
  20 mm DIN 705 shaft collar (32 mm OD x 14 mm wide, M6 set screw), the clip
  behind each ab/ad shaft is a **DIN 6799-9 E-clip** (9.0 mm groove x 1.15 mm
  wide for 10-14 mm shafts, paired with a **12 x 13.7 x 0.5 mm** steel inner-ring
  thrust washer so the 18.8 mm OD clip clears the 6801-2RS1 rubber seal; groove
  starts 0.5 mm aft of the bearing face leaving 2.35 mm >= 2.0 mm aft end land),
  and all twelve small drums (8x `capstan_small_drum_a` at 17.5 mm and 4x
  `capstan_small_drum_b` at 35.5 mm) take a full-length seamless 8 mm OD x 5 mm
  ID 304 stainless steel reinforcement sleeve (bonded in an H7-reamed 8.00 mm
  bore) plus a 6.5 mm outboard 5 mm OD x 3 mm ID 304 SS dowel bushing
  (slip-fit bonded; D59). All are in the BOM (D46, D58, D59).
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
`stl/step/`), with quantities, materials, bed orientations, and `print_status`
(`PRINTABLE` vs `HELD`) in `stl/manifest.csv`. Every STL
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

**Safe to print now** (after regenerating `stl/` from this revision and
measuring the section 7 parts for `cam_mount` and `ebox_lid`):
`cam_mount`, `tof_mount`, `ebox`,
`ebox_lid`, `leg_crank` (with counterbored M3 bolt holes and 25.5 mm seal
clearance bore, D59), and `leg_foot_cup`. **Hold** `chassis_core_front` and
`chassis_core_rear` alongside the hip blocks: (1) coupled multi-material elastic-core
3D Q6 FEA (`cad/build_hip.py:hip_block_elastic_core_fea_metrics`) brackets D50
landing capstan gap loss between `0.709-0.721 mm` (fully bonded interface,
passes `<= 0.800 mm`) and `0.871-0.891 mm` (12x M4 DIN 125 washer pads only,
zero face-contact credit, above `0.800 mm`); (2) unkeyed `4.5 mm` clearance-hole
M4 hip-to-core shear reaches `363-387 N` rope-only (`mu_req = 0.60-0.64`) and
`717-748 N` under self-consistent `259.6 N @ x = 330 mm` landing (`mu_req =
1.56-1.60 @ 625 N` / `1.01-1.04 @ 875 N`, `37.4-39.5 MPa` thread bearing on
`4.0 mm` PLA+ walls); and (3) at the `x = 0` central chassis splice, eccentric 1-leg diagonal-trot /
1-leg landing (`259.6 N @ y = 182.5 mm`, roll torsion `M_x = 47.4 N*m`) loads
the loaded-side lower corner bolt to `200.4 N` resultant shear (`mu_req =
0.68-0.74 @ 625 N` / `0.37-0.38 @ 875 N > 0.25`; even 1-leg `160 N` reaches
`123.5 N/bolt`, `mu_req = 0.29-0.30 > 0.25`), and two-front-leg
`259.6 N @ x = 330 mm` landing loads
the lower `x = 0` central chassis-splice M4 bolts to `663.0-708.5 N > 625 N`
minimum preload (`SF = 0.88-0.94 < 1.0` separation + `519.2 N` unkeyed vertical
shear). Hold printing the core halves and hip blocks until the D59 redraw adds
positive mechanical shear keys / dowel pins on both the hip-to-core and `x = 0`
splice interfaces, upgrades the lower `x = 0` splice bolts, and clears
unilateral-contact core stiffening. **Hold** the
distal links (`leg_distal_front`, `leg_distal_rear_left`, `leg_distal_rear_right`):
the knee pin's edge pressure and the rear links' bending at the FSR groove are
the owner's call (D58, decision 6), and either fix redraws them. **Hold**
`battery_cradle` while where the fuse goes is open (D53). **Hold** the
carriers (they carry the ab/ad drums), both hip blocks, both small drums and
the eight pitch drums: even though the hip-block structural frame, straight
coaxial M3 hex-key access corridors & 693 portals, carrier Joint A & B 693
portals, M4-cleared wrapped bypass box & coaxial set-screw windows, steel-
sleeved Small Drums A & B (all 12/12 small drums), and large-drum jackscrew spanner/6-flat hex-socket
anti-rotation bugs are fixed in CAD (D59), the small drum's rope travel,
its drive, where
the XDrive boards go, and the 12-motor small-drum assembly Catch-22 remain
blocked on the unified D36/D47/D54/D55/D56 drive redraw. Buy two motors and
two drivers first, not twelve.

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
  each crank elbow and front distal knee, D46), 8x **branded SKF 61801-2RS1 or
  NSK 6801DDU** (`C0 = 915-1040 N`, two per hip boss — never unbranded 670 N C0
  bearings; HELD from ordering with hip blocks/carriers until D54/D59 settles
  the governing D50 self-consistent `259.6 N` landing C0 margin: `1,058 N` at
  `x = 230 mm` and `1,461 N` at full-stride `x = 330 mm`, `159.7%` SKF /
  `140.5%` NSK / `114.9%` `6801 LLU MAX`), 12x 693 (small drum
  outboard supports). Press them square
  with a vice and a socket on the outer ring only.
- **Shafts and pitch-shaft spacers:** cut four 20 mm pitch shafts to
  **80.0 mm** (includes the 0.5 mm running gap between rotating Crank B and
  the 14 mm wide DIN 705 shaft collar, D59) and cross-drill each **12.2 mm** through,
  centred **12 mm** from its inboard end. Cut the 12 mm h6 **pre-hardened
  4140 HT (28-32 HRC, Sy >= 655 MPa)** or **hardened 52100/SUJ2/CF53 (Sy >=
  700-1200 MPa)** ab/ad shafts (never unspecified mild steel; D59) to
  **102 mm** (left legs) and **112 mm** (right legs; `ABAD_SHAFT_X0 = 110.0 mm`
  for the aft-extended 57 mm 6801 bearing span plus 0.5 mm thrust washer,
  1.15 mm DIN 6799-9 E-clip groove and 2.35 mm >= 2.0 mm aft end land, D59).
  Cut a **9.0 mm diameter x 1.15 mm wide** E-clip groove starting 0.5 mm aft of
  the rear 6801 bearing face (`x = 112.35..113.50 mm`, leaving 2.35 mm to the
  shaft end at `x = 110.0 mm`; carbide/HSS lathe grooving on 4140 HT or
  carbide/abrasive grooving on 52100/CF53). From the 22 mm OD x
  0.9 mm wall (20.2 mm ID) aluminum tube, cut five inner-ring spacers per leg
  (square ends, deburred, sliding freely on the 20 mm shaft): **3x 1.0 mm**
  (carrier boss to Drum A, and between the two 6704s inside Drum A and
  Drum B), **1x 9.0 mm** (through Crank A's 25.5 mm bore), and **1x 8.5 mm**
  (through Crank B's 25.5 mm bore so the stationary collar bears only on the
  inner-ring stack). Bought bar is rarely within the bearings' fit: slide a
  6704 and a 6801 on before cutting, and turn or lap to fit if they bind or
  rock. Drill the cross hole on a drill press with the shaft in a V-block.
- **Small drums:** for **all twelve small drums** (8x `capstan_small_drum_a` at
  **17.5 mm** and 4x `capstan_small_drum_b` at **35.5 mm**), machine and deburr
  the full-length 8 mm OD x 5 mm ID seamless 304 stainless steel sleeve
  **before** bonding it into the PET-CF drum and **before** bonding the
  5 x 3 mm dowel bushing (D59):
  1. Cut 8x **17.5 mm** (Drum A) and 4x **35.5 mm** (Drum B) lengths of 8 x 5 mm
     304 stainless tube and square/deburr both ends.
  2. Clamp each sleeve in a V-block on a drill press: cross-drill the **1.4 mm**
     rope hole through both walls at `z = 9.25 mm` (Drum A) or `z = 27.25 mm`
     (Drum B, using cutting oil), then drill a **2.5 mm** (`M3_TAP_D`) tap-drill
     hole through **one wall** at `z = 2.0 mm` (clocked 90 deg from the rope
     hole to match the `3.2 mm` PET-CF outer clearance bore) **before** tapping **M3 x 0.5** through
     that steel wall (never tap undrilled 304 stainless).
  3. Chamfer and deburr all outer steel edges of the 1.4 mm and M3 holes with a
     countersink or deburring tool/needle file (never attempt to pass a 2 mm
     drill through the 1.4 mm PET-CF hole to deburr internal steel), then ream
     and deburr the open **5.0 mm** through-bore with a 5.0 mm reamer/drill and
     polish all four internal 1.4 mm steel rope-hole edges glass-smooth with
     fine abrasive cord or a diamond needle file **before** fitting the bushing
     (confirm a 5.00 mm test shaft slides cleanly without binding).
  4. Ream each printed **8.00 mm** PET-CF bore with an **8.0 mm H7 hand reamer**
     to a clean slip / light-transition fit (`0.00 to +0.03 mm` clearance; max
     `0.015 mm` interference — **never** force-press into an unreamed 7.90 mm
     bore, which induces ~55 MPa hoop splitting stress at the cross hole, D59).
     Degrease the sleeve OD, apply a thin even coat of **plastic-rated
     structural 2-part epoxy ONLY** (toughened structural epoxy with `>= 20 min`
     open time such as `Loctite EA E-20HP` or `3M Scotch-Weld DP420/DP460` —
     never consumer 5-minute epoxy and never anaerobic retaining compound on
     thermoplastic PET-CF, which risks stress-crazing at the notched cross hole
     and slow/incomplete cure on passive 304 stainless) dispensed through the
     BOM's **50 ml 2:1 manual applicator gun and a 2:1 static mixing nozzle**
     (never push both barrels equally by hand, which ruins the 2:1 volumetric
     mix ratio; purge the first ~2 ml of unmixed bead onto scrap with each fresh
     nozzle and budget `>= 6` nozzles across staged 20-min batches for the 12
     sleeves, magnets, and LM2596 trimmer), slide the finished
     17.5 / 35.5 mm 304 SS sleeve flush into the PET-CF bore using a 1.4 mm
     alignment pin through the rope hole and an M3 screw passing cleanly
     through the **3.2 mm** (`SMALL_DRUM_SET_SCREW_CLEAR_D`) PET-CF outer
     clearance bore into the pre-tapped `M3 x 0.5` 304 SS sleeve (wetting the
     hub bond line right up to the M3 thread relief — keeping epoxy clear of
     the threads themselves without leaving `z = 0..3.6 mm` unbonded), wipe any
     adhesive squeeze-out from the threads before curing, let cure fully, and
     lightly break the outer PET-CF rope-hole mouth.
  5. **Last**, lap/polish 12x 6.5 mm lengths of 5 mm OD x 3 mm ID 304 stainless
     bushing OD to a **0.01-0.03 mm diametral slip fit** inside the reamed
     5.0 mm sleeve bore (zero steel-in-steel press interference that would yield
     the 304 SS wall), bond each steel-in-steel flush into the outboard end
     (`z = 11.0..17.5 mm` on Drum A, `z = 29.0..35.5 mm` on Drum B) with 2-part
     epoxy or **Loctite 638 + Henkel SF 7649 activator** (required for passive
     stainless steel; keep anaerobic compound strictly on steel-in-steel joints
     and off PET-CF), and check/ream the commercial 5 x 3 mm seamless tube's
     3 mm ID (typically +/-0.05..0.10 mm, not an H7 press-fit bore) before
     seating the 3 x 12 mm hardened dowel 6.5 mm deep — bonding the dowel
     steel-in-steel with 2-part epoxy or Loctite 638 + SF 7649 activator
     whenever slip-fit (except where section 5 says to fit it later; D59).
  *(If D36 path (a) is chosen after testing the two sample motors, replace the
  internal motor shafts ONLY with 5 mm h6 hardened & ground 52100/GCr15 linear
  shafting at 58-62 HRC [Sy >= 1200 MPa, abrasive cut-off & ground D-flat] or
  pre-hardened 4140 HT >= 34 HRC [Sy >= 850 MPa] / 17-4PH H900 [Sy >= 1000 MPa] — NEVER
  as-supplied annealed O1/4140/silver-steel drill rod; see D36/D59.)*

---

## 3. Chassis core

1. Join `chassis_core_front` and `chassis_core_rear` at the splice with
   **6x M4 x 20** ISO 4762 socket-head through-bolts, two **DIN 125 M4 flat
   washers** per bolt (under head and nut), and **DIN 985 M4 nylon-insert
   locknuts** inside (10.0 mm grip + 1.6 mm washers + 5.0 mm nylock = 16.6 mm
   stack). Tighten all structural M4 printed-plastic joints to **each nut's
   measured running (prevailing) torque `T_p` + 0.5-0.7 N*m** (read `T_p` on
   the last free turn before the DIN 985 nylock seats — ISO 2320 allows up to
   `0.9-1.2 N*m` first-on prevailing torque on M4, so torquing to a flat
   `0.5-0.7 N*m` without adding `T_p` can leave zero clamp preload! — or
   substitute plain DIN 934 M4 nuts with medium-strength threadlocker so
   `T_seat = 0.5-0.7 N*m` directly satisfies `F = T_seat / (K * d)` with
   `K = 0.20`, giving **`625-875 N`** clamp preload and keeping DIN 125 washer
   polymer bearing stress over the `4.5 mm` `M4_CLEAR` hole at
   **`<= 18.34 MPa < 20 MPa`** [`A = 47.71 mm^2`] PETG/PLA+ creep; never
   over-torque and crush the printed walls). **D59-HELD `x = 0` central-splice
   redraw requirement (`cad/build_chassis.py:chassis_splice_bolt_metrics`,
   `NEON-R9-1 / NEON-R10-2`):** while `625-875 N` preload clears 1-leg
   `259.6 N @ x = 330 mm` (`331.5-354.3 N`, `SF = 1.76-1.89`) and 2-leg
   `160 N @ x = 330 mm` (`408.6-436.7 N`, `SF = 1.43-1.53`) overturning tension
   alone, **eccentric 1-leg diagonal-trot / 1-leg landing** (`259.6 N` at
   `y_foot = 182.5 mm`) transfers **`M_x = 47.4 N*m`** (`47.38 N*m`) of roll
   torsion across `x = 0` (`J_p = 16,000 mm^2`), adding `V_tor_y = V_tor_z =
   118.4 N` onto `V_z_direct = 43.3 N` at the loaded-side bottom corner bolt
   for **`200.4 N/bolt`** resultant shear (**`mu_req = 0.68-0.74 > 0.25`** at
   `625 N` preload, `0.37-0.38 > 0.25` even at `875 N`; 1-leg `160 N @ x =
   330 mm` reaches `123.5 N/bolt`, `mu_req = 0.29-0.30 > 0.25`), AND
   two-front-leg full-stride landing (`2 x 259.6 N @ x = 330 mm`,
   `M_y = 171.3 N*m`) loads the bottom `z = -40 mm` splice bolts to
   **`663.0 N`** (top outer edge `z = +55 mm` pivot, `SF = 0.94 < 1.0`) to
   **`708.5 N`** (top lip centroid `z = +51 mm` pivot, `SF = 0.88 < 1.0`) —
   separating the lower splice face at `F_pre_min = 625 N` under **`519.2 N`**
   unkeyed vertical shear (`86.5 N` per bolt; bottom-bolt `mu_req = inf @ 625 N`,
   `0.41-0.52 @ 875 N`). Do not print the core halves until the D59 redraw adds
   positive mechanical shear keys / dowel pins at `x = 0` and upgrades the lower
   splice bolt capacity (`F_pre_min >= 1.25 * F_splice_2leg`).
2. IMU: SparkFun BNO086 on the four standoffs in the front half, flat, x
   forward (D8).
3. `tof_mount` on the front end wall with 2x M3 into the inserts; VL53L1X on
   its plate.
4. `cam_mount` on the front half's top lips with 4x M3; Camera Module 3 Wide
   on its plate with M2 screws and 3 mm standoffs.

---

## 4. Hip blocks

1. Press two 6801s into each boss of both blocks.
2. Bolt `hip_block_front` to the front core half and `hip_block_rear` to the
   rear one with **12x M4** ISO 4762 socket-head through-bolts each (two
   **DIN 125 M4 flat washers** and one **DIN 985 M4 nylon-insert locknut** per
   bolt inside the core): **4x M4 x 25** through the end wall (16.0 mm grip +
   1.6 mm washers + 5.0 mm nylock = 22.6 mm stack), **4x M4 x 20** up through
   the under-core saddle and core floor (`x = +/-121, +/-140 mm`, 12.0 mm grip
   -> 18.6 mm stack), and **4x M4 x 20** through the side-wall cheek flanges
   and core side walls (`x = +/-121, +/-140 mm`, `z = -12 mm`, 12.0 mm grip ->
   18.6 mm stack; tighten to **measured prevailing torque `T_p` + 0.5-0.7 N*m**
   per section 3, or plain DIN 934 nuts + medium threadlocker at `0.5-0.7 N*m`,
   so clamp preload is `625-875 N` — exceeding `>= 1.25x` the `cad/build_hip.py`
   FEA peak single-bolt hip landing tension of `170-187 N` rope-only / `214-225 N`
   with `259.6 N @ x = 330 mm` foot load — and DIN 125 washers stay
   `<= 18.34 MPa < 20 MPa` PETG/PLA+ creep over the `4.5 mm` clearance hole;
   **D59-HELD hip-to-core shear-key requirement (`NEON-R9-1`):** unkeyed
   `4.5 mm` clearance-hole shear reaches `363-387 N` rope-only
   [`mu_req = 0.60-0.64 @ 625 N`] and `717-748 N` under `259.6 N @ x = 330 mm`
   [`mu_req = 1.56-1.60 @ 625 N` / `1.01-1.04 @ 875 N > 0.25`, `37.4-39.5 MPa`
   M4 thread bearing on `4.0 mm` PLA+ walls], so add interlocking printed shear
   keys or steel dowel pins on the hip-to-core interface in the D59 redraw;
   D59). The rear block is the front block mirrored fore-aft
   (D15); do not swap them.
3. **Ab/ad motors and small drums (BLOCKED on D36/D47/D59 — do not print hip
   blocks yet):** the monolithic 693 housings create an assembly Catch-22
   (section 0): capturing the drum first puts its 20.5 mm flange 5.0 mm off
   the plate overlapping the M3 motor washers/heads, while bolting the motor
   first leaves only 11.0 mm past the 8.0 mm shaft for the 17.5 mm drum.
   Once the D36/D47 redraw adds removable 693 bearing caps or bell-mounted
   drums, bolt each motor **before fitting the carriers in section 5** (the
   Left `+X` corridors pass through the carrier envelope at `x = 209-309 mm`, so
   carriers must be off when installing ab/ad motors) through the hip block's 6.0 mm coaxial M3 socket-head
   and 2.5 mm hex-key access corridors. Note that once `hip_block` is bolted to
   `chassis_core`, the core end wall (`x = +/-160 mm`) and floor (`z = -55 mm`)
   sit behind the two upper `-X` Right (`side = -1`) straight corridors, while
   the axial room between the two opposing motor plates is **`30.5 mm`**
   (**`23.5 mm`** between the 3.5 mm stiffening rings, relieved around the M3
   washers to the full 30.5 mm span). Either: (a) bolt `hip_block` to
   `chassis_core` first (step 2), install the **Left (`side = +1`)** ab/ad
   motor first via its four straight unobstructed `+X` corridors (clearing both
   `hip_block` and `chassis_core`), and then install the **Right (`side = -1`)**
   ab/ad motor second using a standard short-arm `2.5 mm` hex L-key (`<= 20 mm`
   short arm) inside the `30.5 mm` (`23.5 mm` ring-to-ring) inter-plate gap; OR
   (b) bolt the **Right (`side = -1`)** ab/ad motor onto `hip_block` **before**
   step 2 using a straight `-X` hex driver (all 12 M4 hip-block bolts clear the
   installed Right motor by `>= 40 mm`), bolt `hip_block` to `chassis_core`,
   and then install the Left motor (straight `+X` for its outer two bolts,
   short-arm `2.5 mm` L-key for its inner two). In either order, use M3 screws
   whose length leaves no more thread in the motor than its mount holes are deep
   (measure on a sample, section 7 of `docs/calibration.md`: M3 x 8 with a
   DIN 125 washer on the 4 mm plate for 3.5 mm or more, M3 x 6 below that; a
   longer screw reaches the windings).

---

## 5. Carriers

1. Press the pitch shaft into the carrier's pitch boss from the outboard side,
   cross hole lined up with the carrier's ab/ad bore.
2. First fit the carrier ab/ad drum's fixed-end jackscrew (at the end next to
   the pitch motors) and clamp the fixed end of the 700 mm ab/ad rope at full
   slack before drawing its clamp nut against the block (`docs/rope_routing.md`
   section 4 step 4): the screw cannot go in once the pitch motors are on
   (D49), and clamping before bolting the motors avoids working beside them
   (D59).
3. **Pitch motors and small drums (BLOCKED on D36/D47/D59 — do not print
   carriers yet):** bolting the pitch motors first (4x M3 each, heads on the
   drum side; length as in section 4 step 3) leaves only 11.0 mm (joint A)
   and 29.0 mm (joint B) past the 8.0 mm shaft — 6.5 mm too short to fit
   `capstan_small_drum_a` (17.5 mm) or `capstan_small_drum_b` (35.5 mm)
   against the monolithic 693 housings, while drum-first assembly blocks the
   M3 screws/washers behind the 20.5 mm flange (section 0). Settle with the
   D36/D47 redraw (removable 693 caps or path (b) bell-mounted drums).
4. Offer the carrier to its hip boss so its integral **13.7 mm OD x 0.5 mm**
   inner-ring standoff boss (`CARRIER_6801_STEP_D = 13.7 mm`, inside SKF
   61801-2RS1 shaft abutment `da = 13.6-13.8 mm`, strictly clearing the rubber
   seal lip land `d2 ~ 14.1 mm`, outer race and 20.9 mm hip-boss bore) seats
   squarely against the front 6801-2RS1 inner race. This positively locks the
   32 mm carrier hub at `CARRIER_X0 = 176.5 mm` with a permanent 0.50 mm axial
   running gap off the stationary hip boss and 6801 seal (zero inward axial
   play, no loose shim required) and keeps the upper carrier **1.0 mm nominal**
   (`CARRIER_UPPER_X0 = 169.0 mm`, `>= 0.90 mm` B-Rep / after print tolerance)
   off the stationary hip end plate. Slide the ab/ad shaft in from the aft side
   through both 6801s, the pitch shaft's cross hole and into the carrier hub
   (press fit) until the standoff boss is seated against the front 6801 inner
   ring, slip the **12 x 13.7 x 0.5 mm steel thrust washer** against the aft
   6801 inner ring (keeping the clip off the rubber seal), and snap the **DIN
   6799-9 E-clip** (9.0 mm groove x 1.15 mm wide, 2.35 mm >= 2.0 mm aft end
   land) into the shaft groove behind the washer. The ab/ad shaft now locks the
   pitch shaft and positively locates the carrier axially in both directions
   (D59).
5. Check that the carrier swings freely through +/-30 deg of ab/ad.

---

## 6. Pitch stack and links (D11)

From inboard to outboard on each 20 mm pitch shaft (using the 22 mm OD x
0.9 mm wall inner-ring spacers from section 2 so the stationary shaft collar
clamps only the stationary 6704 inner rings and never rubs the seals or
rotating cranks, D59):

1. **1.0 mm** inner-ring spacer against the carrier pitch boss face.
2. Pitch drum A (`capstan_drum_<corner>_a`) with its two 6704s and a
   **1.0 mm** inner-ring spacer between the two 6704s inside the hub.
3. `leg_crank` (A), bolted face to face onto drum A's hub with **3x M3 x 10**
   socket head cap screws seated inside the 3.5 mm counterbores (0.5 mm below
   the outboard face, clearing Drum B across the 1.0 mm gap; flip the same
   `leg_crank` STL 180 deg around its arm on right legs so the counterbores
   always face outboard), with the **9.0 mm** inner-ring spacer sleeve
   sliding inside Crank A's 25.5 mm bore between Drum A and Drum B.
4. Pitch drum B (`capstan_drum_<corner>_b`) with its two 6704s and a
   **1.0 mm** inner-ring spacer between them.
5. `leg_crank` (B), bolted onto drum B with **3x M3 x 10** in its
   counterbores, with the **8.5 mm** inner-ring spacer sleeve inside Crank B's
   25.5 mm bore (standing 0.5 mm proud of Crank B's outboard face).
6. The 20 mm DIN 705 shaft collar (32 mm OD x 14 mm wide), tightened firmly against the 8.5 mm spacer sleeve
   (0.5 mm clear of rotating Crank B, with its M6 set screw 7 mm from the face seated squarely on the 80.0 mm shaft; spin both drums by hand to confirm zero
   seal drag and zero axial play).

Then the 5-bar: `leg_distal_front` on crank A's elbow, the rear distal link
on crank B's elbow (**6 x 20 mm** pins pressed into the distal links run in
the two MR106s in each crank elbow; press every 6 x 20 mm elbow pin **flush
with the distal link's outboard face**, leaving the 2.5 mm overhang at
elbow A and 3.0 mm at elbow B on the inboard side so elbow B's pin stays
clear of the FSR tail and elbow A's stays out of crank B's plane). Use
`leg_distal_rear_left` on FL and BL and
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

1. Pi 4 on its M2.5 standoffs, components up, USB/Ethernet ports through the
   aft (`-X`) wall, USB-C power plug through the **`+Y` (left)** wall cutout,
   and 40-pin GPIO header along the **`-Y` (right)** side (D59); heatsink on
   the SoC. Teensy 4.1, both bucks and the CAN board in the fore part.
   Nothing holds them yet (D47): pad them so they cannot rattle. The fuse and
   the loop key go outside, step 5.
2. Bolt `ebox` to the core lips with 4x M3 at x = +/-80, y = +/-38 mm.
3. Wire everything as in `docs/wiring.md`; camera flex through the fore-wall
   slot.
4. Fan in `ebox_lid`. Do not fit the lid screws yet.
5. `battery_cradle` on the lid: **M3 x 25** screws through the rail ends and
   the lid into the corner posts, in place of the lid screws (D29; each
   corner post has a 4 mm clearance bore below the 5.7 mm insert so M3 x 25
   never bottoms out, D59). Battery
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
