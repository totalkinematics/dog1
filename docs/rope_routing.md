# dog1 rope routing and tensioning

Every joint of dog1 is driven by a 9.6:1 capstan: a small drum on the motor
shaft and a large sector drum on the joint, joined by 1.0 mm Dyneema cord
(Robline SK78 in the BOM; the spec names DM20, which is out of stock at 1 mm, D35).
This guide covers roping all 12 drives, tensioning them and keeping them in
shape. Main switch off and eye protection on for all of it
(`docs/safety.md`). Geometry and reasons: `docs/decisions.md` D7, D10,
D13-D17. Numbers: `cad/parameters.py`.

---

## 1. Geometry

| Item | Value |
|---|---|
| Ratio | 9.6:1 (139.2 / 14.5 mm rope-centreline diameters) |
| Centre distance, small to large drum | 80.95 mm |
| Rope tangent angle on the large drum | 39.6 deg either side of the line to the small drum |
| Free strand length (each of two) | 51.6 mm |
| Wraps on the small drum | 5 turns, centred on the 1.4 mm cross hole |
| Large drum sector | 229.3 deg (pitch), 159.3 deg (ab/ad) |
| Rope in the drive (anchor to anchor) | about 489 mm (pitch), 404 mm (ab/ad) |
| Cut length per drive | 700 mm (leaves tails for both ends) |

The drive is an **open** loop: both strands run on the same side of the line
between the drum centres, at the external tangents, and both drums turn the
same way. The rope leaves the large drum at the tangent points, wraps the
small drum, and returns; each end runs along the rim groove, round the
half-round cap at the end of the rim, and back inside the rim to its jackscrew.
The builder checks that both tangent points stay on the rim over the whole
joint range (D13), and that the screw, its nuts and the rope's path round the
cap into the clamp are clear over the jackscrew's whole travel.

---

## 2. The 12 drives

| Drive | Small drum (STL) | Large drum | Rope plane |
|---|---|---|---|
| FL, FR, BL, BR joint A | `capstan_small_drum_a` | `capstan_drum_<corner>_a` | y = +/-113.0 mm |
| FL, FR, BL, BR joint B | `capstan_small_drum_b` (long hub) | `capstan_drum_<corner>_b` | y = +/-131.0 mm |
| FL, FR, BL, BR ab/ad | `capstan_small_drum_a` | the drum printed on `carrier_<corner>` | x = +/-219.5 (left), +/-229.5 (right) |

The eight pitch drums are all different parts (D13); check the corner and
joint in the file name against the leg before roping.

---

## 3. Pre-stretch

Dyneema creeps when new, and SK78 creeps more than the spec's DM20 (D35), so
do not skip this step. Before cutting, hang about 10 m of the cord
under **20 kg** for **24 hours** (spec 4.1): loop it over a smooth bar, hang
the weight, keep people clear. Then cut 12 lengths of 700 mm, and heat-seal
each end briefly with a lighter so it does not fray.

**Break test, before cutting the 12 lengths (D50).** Nobody publishes this
twine's breaking load: the 100 kg break and 30 kg working load in spec 2 are
DM20 figures, one retailer lists about 890 N for the 1 mm Robline twine, and
a clamped end keeps less than the straight rope. Take three 300 mm samples
of the pre-stretched cord. Clamp each at both ends as the drums do (round a
6 mm bar, as round a cap, then two turns round an M3 screw between two
washers, clamped by a nut) and hang **61 kg (600 N)** from it for 10 s,
people clear. A hard landing that back-drives a joint can put about 345 N on
one strand. If all three hold, the 1.0 mm rope stays. If one breaks or slips,
stop: the drives need 1.2 to 1.5 mm rope, which changes the grooves and the
pitch (the owner's call, D50).

**Proof pull, every large drum end, before roping it (D49, D50, D55).** Clamp
a spare 400 mm piece at that end as in section 4 step 4, lead it out along
the groove, hold the drum and pull **170 N** (17.3 kg on the luggage scale,
the tight strand at the torque limit) along the groove for 10 s. Mark the
rope at the washer first: it must not move, and the cap groove must not dent.
170 N is only 1% over that working peak (168 N), so it proves an end to the
torque limit, not past it, and nothing short of the 300 N pull below proves
a landing (D55). The ab/ad drums print as part of the carriers, whose ends
are pulled across the print layers (D55): a pitch drum that passes 300 N
says nothing about them, so pull one ab/ad drum end of the first carrier to
300 N too, under the same rules.

On the **first printed drum only**, then pull the same end to **300 N**
(30.6 kg) for 10 s. The rope then presses about 91 MPa on the cap's 3.3 mm
groove, past PETG's yield of about 50 MPa, so expect a dent (D55): that is
why the other ends are pulled to 170 N only. The rope must still not move at
the washer. If the cap cracks or the end block moves, stop before printing
the others. First cut that rope out and look at it where it left the cap
and where it crossed the head-side washer's rim into the clamp (it turns
54.5 to 75.9 deg over the rim and bears on the rim's inner corner, D55/D59). A
flattened, glazed or cut strand there means the end needs the change D55
lists before any rope is tensioned for use: stop and tell the owner. If the
strand is sound and the cap only dents, the drums may be roped for the
tests on the stand, but no floor test (a hard landing can put about 345 N
on a strand, D50) until the caps are changed (the owner's call, D55).

**Small drum friction, anchor and set screw (D56), on two spare printed
small drums.** Never use a motor's shaft for these: at 345 N the drum turns
its shaft with 2.3 Nm and pushes it sideways with 345 N.
For (1) and (2) take a spare joint-B drum (`capstan_small_drum_b`, and note all
eight `capstan_small_drum_a` drums now use the same bonded `8 x 5 mm` 304 SS
sleeve at `17.5 mm` length + `6.5 mm` `5 x 3 mm` dowel bushing + `12 mm` boss,
cutting Drum A's D50 PET-CF notched `sigma_zz` from `13.18-23.90 MPa` un-sleeved
(`elast20k`/D56/pinned; `11.63-11.79 MPa` clamped at `k = 450.0-458.6 N/mm`)
down to `<= 4.01 MPa` at `E_petcf = 3500 MPa` (`<= 5.39 MPa` at `E_petcf = 5000 MPa`,
`<= 12 MPa`), `SF = 6.86` bond shear, D59): Drum B's hub
is 22 mm long (12 mm OD set-screw boss for the first 5 mm, stepped to 16 mm OD
above, with a 12 mm outboard boss and a full-length 8.00 mm H7-reamed bonded
slip/light-transition bore carrying a continuous **35.5 mm seamless 8 mm OD x
5 mm ID 304 stainless steel reinforcement sleeve** bonded into PET-CF with
**plastic-rated structural 2-part epoxy ONLY** (never anaerobic retaining
compound on thermoplastic PET-CF), plus a **6.5 mm outboard 5 mm OD x 3 mm ID
304 stainless dowel bushing** lapped to 0.01-0.03 mm slip fit and bonded
steel-in-steel with 2-part epoxy or Loctite 638 + Henkel SF 7649 activator; per
`docs/assembly.md` section 2, each sleeve is cross-drilled 1.4 mm at
`z = 9.25 / 27.25 mm`, drilled **2.5 mm** before M3 tapping at `z = 2.0 mm`,
outer-countersunk, **5.0 mm** through-bore reamed and internal rope edges
polished smooth with abrasive cord **before** bonding into the PET-CF drum and
bonding the 5 x 3 mm bushing last, D59). Under a 345 N D50 landing across the
real bearing span, the physical coupled two-body contact beam solver
(`E_sleeve = 193 GPa` 304 SS, `E_shaft = 210 GPa` hardened linear steel, exact
closed-form 2D subtraction of both the `3.0 mm` steel M3 tap and the `3.2 mm`
PET-CF outer clearance bore across `z = 0.4..3.6 mm`, zero rotational weld at
`z = 0`, coupled to the carrier's guaranteed `k_693 = 400.0 N/mm` floor and
live `423.6 N/mm`, swept across all rope grooves `z = 24.65..29.85 mm` and
set-screw-seated one-sided/tight contact) shows an un-sleeved PET-CF drum
reaches 29.4 MPa (D56 rigid-clamp `340.5 N` mid-groove; up to `31.9 MPa`
in-situ pinned at `345/0 N`) notched rotating inter-layer bending at the cross
hole (`13.18-23.90 MPa` `elast20k`/D56/pinned on un-sleeved Drum A;
`11.63-11.79 MPa` clamped at `k = 450.0-458.6 N/mm`), whereas the full-length
8 x 5 mm 304 SS sleeve carries ~85-92% of the bending moment in the sleeved
core and boss sections (0% at the hub mouth `z = 0^-`, where the bare 5 mm
shaft carries 100%) and cuts notched PET-CF `sigma_zz` to **0.68 to 6.63 MPa**
on Drum B (rising to `6.78 MPa` D56-pinned / `7.09 MPa` in-situ pinned at
`E_petcf = 5000 MPa`, still `<= 12 MPa`) (**0.83 to 4.01 MPa** on Drum A;
`<= 5.39 MPa` at `E_petcf = 5000 MPa`) across all clamped/pinned D56 and
in-situ bounds (304 SS sleeve nominal net-section peak `9.7 to 75.7 MPa` at the
rope cross hole and `2.6 to 189.5 MPa` bending / **`<= 198.7 MPa` combined
bending + torsion VM** [`198.62 MPa` exact, 96.9% of annealed 304 `Sy = 205 MPa`]
when bonded across the `z = 2.0 mm` `3.2 mm`-cleared M3 tap — rising to
`208.5 MPa` bending / **`216.8 MPa` VM** [`E_petcf = 3500 MPa`] to **`217.8 MPa`
VM** [`E_petcf = 5000 MPa`, both `> 205 MPa` annealed 304 yield] if
epoxy is kept clear of `z <= 3.6 mm`, so bond right up to the M3 thread relief
or use cold-drawn/1/8-hard 304 or 17-4PH if D36 path (a) is ever built — with
physical one-sided slip-fit + working sleeve torsion `tau = 11.52 MPa`
DE-Goodman working-load fatigue **`SF = 1.17`** [`1.173` bonded, bending-only
`1.20`, peak `0.94`, zero-gap `1.42`; **`1.07`** if `z <= 3.6 mm` unbonded] at
`Kt = 2.2`, `Kt_t = 2.0`; bare 5 mm shaft D-flat at `z = 0^-` sees **`534.0 MPa`
bending / `565.5 MPa` von Mises** at `z = 27.25 mm, k = 423.6 N/mm` and up to
**`596.4 MPa` bending / `624.8 MPa` von Mises** [`584.2 MPa` root VM] at
`345/32.3 N` — rising to **`638.2 MPa` von Mises** [`596.0 MPa` root VM,
`E_petcf = 3500 MPa`] and **`640.8 MPa` von Mises** [`598.3 MPa` root VM,
`E_petcf = 5000 MPa`, `SF = 1.326` at the `850 MPa` floor / `SF = 1.873` at `1200 MPa`] at
`345/0 N` slack-out — at the outer groove `z = 29.85 mm` and `k = 400.0 N/mm`
carrier floor, plus `220.7-288.6 MPa` fully-reversed working-load bending amplitude
and `46.6-58.5 MPa` mean torsion — confirming D36 path (a) MUST use a **5 mm h6
hardened & ground 52100/GCr15 linear shaft [58-62 HRC, `Sy >= 1200 MPa`, static
`SF >= 1.88` at `E = 3500` / `SF >= 1.87` (`1.873`) at `E = 5000`, DE-Goodman
elastic-bearing fatigue `SF = 1.48` (`1.485`) with
working mean torsion (`1.16` rigid clamp; `1.77` series shaft+bearing; `1.63`
pure bending only)]** or verified **pre-hardened 4140 HT >= 34 HRC [`Sy >= 850 MPa`,
`SF = 1.33` at `E = 3500` & `E = 5000`] / 17-4PH H900 [`Sy >= 1000 MPa`,
`SF = 1.57` at `E = 3500` / `1.56` at `E = 5000`]** (uniform `SF >= 1.25`
across both drums and moduli; dropping `800 MPa` grades that dip to `1.248 < 1.25`
at `E = 5000`) and NEVER as-supplied annealed
O1/4140/silver-steel drill rod [`Sy ~ 350-500 MPa`, DE-Goodman fatigue
`SF = 0.54`]; dowel stress `99 to 264 MPa`, while under consistent elastic motor
bearings `k_r = 20,000 N/mm` and series internal shaft bending
`k_r_series = 10,560 N/mm`, clamped in-situ `693ZZ` reactions reach
**`151.4-177.6 N`** at the `400 N/mm` floor [`151.4-158.2 N` `elast20k`,
`172.1-177.6 N` `series`] and **`155.1-181.2 N`** at live coupled
`k_b = 423.6 N/mm` [`155.1-161.9 N` `elast20k`, `175.6-181.2 N` `series`]
(`> 150 N C0`) alongside motor internal `685ZZ/695ZZ` C0
overload and sub-`1.5` working fatigue per D36/D59, decisively favoring D36
path (b)). Support the sleeved drum across its **real in-situ bearing span**
(`z = 0` to `z = 38.0 mm`, **never** clamping the hub out to `z = 22 mm`, which
would shorten the bending lever arm to 5.25 mm and test only 22% of the real
bending moment): check/ream the commercial 5 x 3 mm steel bushing's 3 mm ID and
seat a 3 x 12 mm dowel 6.5 mm deep (bonding steel-in-steel with 2-part epoxy or
Loctite 638 + Henkel SF 7649 activator if slip-fit) in a spare 693 bearing held
in a rigid wood/metal support block at `z = 38.0 mm`, insert a **5 mm h6 hardened & ground 52100/GCr15
linear shaft** (58-62 HRC; or pre-hardened 4140 HT >= 34 HRC [Sy >= 850 MPa] / 17-4PH H900 —
never annealed drill rod) into the 5 mm sleeve bore to the standard **7.0 mm**
shaft engagement (`MOTOR_SHAFT_LEN = 12.0 mm` per D36 path (a); optional deeper
insertion up to 25.0 mm gives the same low PET-CF stress because the continuous
8 x 5 mm 304 SS sleeve carries ~85-92% of the bending moment in the sleeved
sections), clamp the rod in vice jaws flush with the `z = 0` motor face (never
past `z = 0`), and lock rotation at the `z = 0..4 mm` hub face with a pin/flat
or set screw left un-loaded in pure bending (for pure cross-hole tear without
set-screw slip, grind a small flat over `z = 0..4 mm` and seat a temporary M3
pin/screw, or clamp only the first 4 mm hub collar at `z = 0..4 mm` while
keeping `z = 4..38.0 mm` 100% unsupported between the `z = 0..4 mm` root and
the `z = 38.0 mm` 693 bearing). Mark the drum and rod; if that mark moves,
re-seat and restart the test.
(1) Friction: wrap the pre-stretched cord two full turns round the core,
hang 1 kg (9.8 N) from one end, and pull the other end with the luggage
scale until the cord slips; note the force F. mu is ln(F / 9.8) / 12.6; at
0.9 turn friction holds e^(5.65 mu). (2) Anchor and full-span inter-layer
bending: thread the cord through the 1.4 mm cross hole as in section 4 step 1
and wind the halves in opposite directions as a pitch joint leaves them at the
end of its travel: 0.9 turn on one, 4.1 on the other (they ride on each other
until the core is lengthened, D47). Hang 3.3 kg (32 N, the slack strand at the
torque limit) on the 4.1-turn half and pull the 0.9-turn half along its tangent
to **170 N** (17.3 kg) for 10 s, the tight strand at the torque limit, then
**345 N** (35.2 kg), the strand of a hard landing (D50): across the full
bearing span (`z = 0` to `38.0 mm`), this applies the real full-span bending
moment (`2121 to 2625 N*mm` at the cross hole -> `3.7 to 6.6 MPa` notched
PET-CF `sigma_zz` with the bonded 8 x 5 mm 304 SS sleeve, vs `24.2 to 30.1 MPa`
un-sleeved) and puts 196 to 260 N on the hole after the 0.9 turn's friction
(D56, D59). The cord must not cut, the hole's edges must not crack or tear,
the sleeve must not slip in the PET-CF bore, and the PET-CF layers must show
zero delamination at the cross hole or hub step. If it fails at 170 N, do not
rope the drives with these drums (the owner's call, D56); if only at 345 N,
rope them for the stand tests and hold the floor tests.
(3) Set screw, on a second spare drum (`capstan_small_drum_a`, never one
that has been in the jaws): slide it onto the **5 mm h6 hardened & ground
52100/GCr15 linear shaft** (58-62 HRC, with a ground flat only over the drum's
bore length; or pre-hardened 4140 HT >= 34 HRC [Sy >= 850 MPa] / 17-4PH H900 — never mild steel
or as-supplied annealed drill rod), and tighten its M3 set screw on the flat. Clamp the rod in the vice with the drum's hub face against the
jaws, so only the drum stands out: the rope pulls 9.25 mm from the jaws, and
at 345 N the rod sees about 290 MPa there, more across the flat. Mark the
drum and the rod. Wind the cord as in (2) and pull the 0.9-turn half to
**185 N** with 32 N hanging (1.1 Nm on the hub, the motor's tested 1.09 Nm,
D39), then **345 N** (2.3 Nm, a hard landing, 2.1 times the motor's
torque). The mark must not move at 185 N: if it does, the set screw cannot
hold the motor's torque, and the drums are not roped (D56). If it moves only
between 185 and 345 N, a hard landing turns the drum on its shaft and the
joint's zero moves with it: rope them for the stand tests, paint a mark
across each drum and its motor's shaft, look at it after any fall, and if
it has moved set that joint's zero again by hand (`docs/calibration.md`
section 3; there is no homing routine), and hold the floor tests (D56).

---

## 4. Roping one drive

Set the joint at the middle of its range first: the zero pose (D5) for the
pitch joints, leg plane vertical for ab/ad. With the motor unpowered the drums
turn freely; tape the large drum in place so it stays there.

1. **Small drum.** Pass the rope through the small drum's 1.4 mm cross hole
   at the middle of its rope core and pull it through to the middle of the
   length (all 12 small drums' 304 stainless sleeve edges are already
   countersunk, reamed and polished with abrasive cord before bonding per
   `docs/assembly.md` section 2; lightly break only the outer PET-CF mouth). Wind 2.5 turns of each half, in opposite directions, outward from
   the hole, wraps lying side by side between the flanges. **Mandatory winding
   handedness rules (all four corners `FL`, `FR`, `BL`, `BR`; D59):**
   - **Pitch Joint A (`A+` outboard mandatory):** physically, the **`A+` strand**
     is the rope half leaving Small Drum A's `1.4 mm` cross hole on the
     **Motor-B / `8 mm` thick-cheek side** (`+v_a` on front carriers `FL`/`FR`,
     mirrored to `-v_a` on rear carriers `BL`/`BR`, still the Motor-B / `8 mm`
     cheek side on every corner). You **MUST** wind the **`A+` (Motor-B-side)
     strand onto the outboard half** of Small Drum A's core (toward the 693
     bearing: `y = +115.6 mm` on left carriers `FL`/`BL`, `y = -115.6 mm` on
     right carriers `FR`/`BR`) and the opposite **`A-` (Crank-A / `4.5 mm`
     thin-cheek side) strand onto the inboard half** (toward the motor plate:
     `y = +110.4 mm` left, `y = -110.4 mm` right). Under exact monolithic 3D
     carrier + 4-beam coupling (including the 4.0 mm PETG motor-plate rotational
     compliance and bore slip-fit clearance) at the gated conservative
     `h = 2.0 mm` mesh, winding `A-` outboard (`all4`) exceeds the `0.800 mm`
     running-gap gate (`0.803-0.816 mm` pinned; `0.807-0.829 mm` under
     back-wall-included `coupled_series` + slip; at the finer exact-plate
     `h = 4/3 mm` mesh unconstrained `all4` drops to `0.644-0.662 mm <=
     0.800 mm`, so `A+` outboard is mandated for conservative-mesh gate
     compliance and extra running-gap margin rather than physical necessity),
     whereas mandatory `A+` outboard clears `<= 0.800 mm` across **every** BC
     and **both** Small Drum B and Small Drum A on both `FL` and `FR`
     (`0.681-0.695 mm` coupled / `0.729-0.741 mm` pinned on exact bearing seat;
     `<= 0.740 mm` coupled / `0.787-0.788 mm` zero-gap / `0.798 mm` `slip05`
     pinned under back-wall sensitivity at `h = 2.0 mm`, dropping to
     `0.561-0.630 mm` at finer exact-plate `h = 4/3 mm`; coupled Small Drum A
     `0.470-0.659 mm` bearing seat / `0.502-0.719 mm` back-wall; D59).
   - **Ab/ad drives (upper `+Z` strand inboard mandatory):** physically, on
     every ab/ad small drum (front and rear, left and right), you **MUST** wind
     the **upper (`+Z`, hip-spine-side) strand onto the inboard half** of the
     core (closer to the `|x| = 160 mm` chassis core: `|x| = 216.9 mm`
     motor-plate side on left drives `FL`/`BL`, `|x| = 226.9 mm` 693-bearing
     side on right drives `FR`/`BR`) and the **lower (`-Z`, ground-side) strand
     onto the outboard half** (away from the chassis core: `|x| = 222.1 mm`
     693-bearing side on left drives, `|x| = 232.1 mm` motor-plate side on
     right drives). This keeps rigid-core `bolt_only` outer-groove totals
     strictly `<= 0.800 mm` across both gated Q6 voxel levels (`h = 2.0` and
     `1.5 mm`) and all BCs (`static_pinned` + 0.05 mm bore slip,
     `coupled_clamped`, `coupled_elast20k`, `coupled_series`, and matched-X
     monolithic 3D+1D `series` and `pinned` coupling; D59).

   ```text
   Pitch Joint A Small Drum (left FL/BL shown; right FR/BR mirrors y -> -y):
     Motor plate (|y|=102.75)           Cross hole           693 brg (|y|=123.75)
            |---- A- (Crank-A / 4.5 mm cheek) --|-- A+ (Motor-B / 8 mm cheek) ----|
            |       inboard |y| = 110.4 mm      |     outboard |y| = 115.6 mm     |

   Ab/Ad Small Drums (front +X shown; rear mirrors x -> -x):
     Chassis core (|x|=160) <--- INBOARD (upper +Z spine-side strand) | OUTBOARD (lower -Z strand) --->
       Left  (FL/BL): motor plate |x|=207.25 | upper +Z @ 216.9 | hole 219.5 | lower -Z @ 222.1 | 693 @ 230.25
       Right (FR/BR): 693 bearing |x|=218.75 | upper +Z @ 226.9 | hole 229.5 | lower -Z @ 232.1 | plate @ 241.75
   ```

   The 6.5 mm core holds exactly 5 wraps at 1.3 mm pitch; no wrap may ride on
   another. It has no room for the joint's travel, so wraps ride beyond about
   28 deg of joint angle until the core is lengthened (D47).
2. **Strands.** Lead each half from the small drum to the large drum along
   the external tangents, into the rim groove.
3. **Rim.** Lay each half along the groove toward its end of the sector.
   Keep it in the groove; it must not cross itself.
4. **Fixed end.** Both ends of every large drum are built with the same
   termination geometry: the rim stops in a grooved half-round cap, and just
   inside it an end block carries an M3 x 30 hex head jackscrew (in order:
   head, washer, washer, clamp nut, the block, washer, nylon-insert nut; screw
   axis at r = 52.46 mm, leaving full 5.5 mm spanner clearance to the rim over
   the whole stroke, D59); the washers are 7 mm DIN 125. On the ab/ad drums
   the fixed end is the one next to the pitch motors; on the pitch drums,
   either. Slide the M3 x 30 screw straight in axially from the rim-end (`-s`)
   side through the **monolithic 6-flat 5.70 mm AF hexagonal socket** (0.10 mm
   per side sliding clearance on the 5.50 mm AF ISO 4017 hex head, flats
   aligned along `+/-n` and `+/-60 deg` with a 1.50 mm open central rope slot
   framed by twin 3.75 mm rim shoulders and a full-height 9 mm `-n` tie beam
   into the end block, D59). At full slack (clamp nut 8 mm off the block), the
   socket captures all six corners of the hex head symmetrically (`23.7 MPa`
   away von Mises and `5.87 mm` printed effective AF at `0.5 N*m`; `28.5 MPa`
   and `5.94 < 6.01 mm` even at ISO 4017 `e_min`) so the head cannot rotate or
   cam out while you tighten the clamp nut — no spanner needs to cross the
   routed rope over the hex head. Lead the rope along the groove to the end of
   the rim, round the cap in its groove, and back inside the rim to the screw.
   Lay the rope two turns round the screw between the two washers, clockwise
   seen from the block (the washers are too small for both turns side by side,
   so the second may lie on the first; the screw is long enough for that, D55),
   pull it snug and tighten the clamp nut (2 mm clear of the routed rope) with
   a 5.5 mm spanner. Cut the tail to 10 mm and heat-seal it. Then draw the
   fixed end fully in (holding the **clamp nut** with one 5.5 mm spanner while
   turning the nylon-insert nut with the other) until the clamp nut sits
   against the block. On the ab/ad carriers, clamp and draw the fixed end in
   **before bolting the pitch motors** for comfortable spanner access: trimming
   the ab/ad fixed-end anchor land to `5.0 deg` (`ABAD_DRUM_FIXED_LAND_DEG = 5.0`,
   leaving `1.60 deg` of grooved cylindrical rim past the extreme `-30 deg`
   tangent before the `3.40 deg` cap) moves the fixed-end hex socket clear of
   both Pitch Motor A and Pitch Motor B across **all four carriers**
   (`carrier_fl/fr/bl/br`), so **all 24 large-drum ends** (all 16 pitch-drum
   ends plus all 8 ab/ad drum ends) retain **all six hex-socket walls and the
   full `-s` collar intact** (`23.7 to 23.9 MPa` nominal / `28.5 to 28.7 MPa`
   `e_min` 3D Q6 FEA, zero Motor A/B socket cut, and `>= 6.0 mm` full-slack
   hardware clearance to the pitch motors).
5. **Jackscrew end.** At the other end start at full slack: the clamp nut 8 mm
   off the block, the hex head seated inside its 6-flat 5.70 mm AF hex socket,
   and the nylon-insert nut threaded on to the end block (for an M3 x 30 screw
   at full slack, **~5 mm (`5.1 mm`)** of screw thread protrudes past the
   nylon-insert nut's outboard face into the tail pocket). Lead the rope round
   that cap and back to the screw as in step 4, pull the slack out by hand,
   and tighten the clamp nut with one 5.5 mm spanner.
6. **Draw it up.** Hold the **clamp nut** (clear of the routed rope) with one
   5.5 mm spanner and turn the nylon-insert nut with the other, from either
   face of the drum through the pocket. Each turn draws the screw and the
   rope 0.5 mm toward the block, 16 turns for the full 8 mm. Tension it as in
   section 5.

The jackscrews go in at assembly, each sliding in along its own line from the
rim-end side of its block. The ab/ad drum's screw next to the pitch motors
cannot go in once those motors are on.

---

## 5. Tension

**Target preload: 100 N** on each strand. At the 9.4 Nm joint limit (D39)
the rope carries 135 N of torque load, split 68 N up on one strand and down
on the other. A 100 N preload keeps the slack strand taut at peak torque, so
the drive never loses contact or gains backlash, and the tight strand stays
near 168 N, a third of the 600 N the break test in section 3 proves. The 100 N is a
dog1 choice: the smallest round figure above 86 N.

**Measuring it.** Push the middle of a free strand sideways with a 1 kg
force (a luggage scale with a hook, or a 1 kg weight on a thread). At 100 N
the strand deflects about **1.3 mm**; more deflection means less tension.
Adjust the jackscrew's nylon-insert nut a quarter turn at a time and check
both strands.
This is an approximation for a short strand between two drums; the feel test
below is the real check.

**Feel test.** With the motor unpowered, hold the motor still and try to
turn the joint: there must be no free play at all, and both strands must stay
straight. Then turn the joint through its full range by hand: smooth, no
rope jumping out of the groove, no wraps riding over each other.

**Ab/ad bearings and 12 mm shafts (D54, amended by D59).** D59's aft-extended hip boss
(`x = 114..176 mm`, 57 mm bearing span) reduces the front 6801 preload from
D54's original 0.66-0.78 kN down to 231-253 N and torque-limit load to
298-327 N (exact 2D YZ vector sum: 406 N with gait-neutral 75 N foot at
`x = 230 mm`, 504 N at `x = 330 mm`, and 782 N with 160 N foot at `x = 330 mm`).
Under a D50 hard landing, resisting outward roll tightens the lower ab/ad
strand (`u_yz = (-/+0.840, +0.543)`, `57.1 deg` from `+Z`, not orthogonal), so
its `+Z` pull adds directly to an upward foot reaction: rope pull alone
reaches **615-684 N** (`345/32.3 N` to `345/0 N` slack-out, `<= 75%` SKF C0),
and a self-consistent `160 N` landing (`212.6/0 N` roll-equilibrium rope) at
`x = 330 mm` reaches **900.6 N** (`98.4%` SKF / `86.6%` NSK C0). However,
under the **governing D50 self-consistent roll-equilibrium landing**
(`345/0 N -> F_z = 259.6 N`, the same load case that sizes the 12 mm shaft;
`OPUS-R7-1`), the front 6801 reaches **1,057.7 N** at gait-neutral `x = 230 mm`
(**115.6%** SKF `915 N`, `s0 = 0.865`; **101.7%** NSK `1,040 N`, `s0 = 0.983`;
non-self-consistent `160 N` is `813-898 N`) and **1,461.2 N** at full forward
stride `x = 330 mm` (non-self-consistent `160 N` is `1,039-1,128 N`, `123%` SKF /
`108%` NSK), exceeding generic `670 N` (`218%`), branded SKF 61801-2RS1
(`C0 = 915 N`, **159.7% of C0**, `s0 = 0.626`), branded NSK 6801DDU
(`C0 = 1,040 N`, **140.5% of C0**, `s0 = 0.712`), AND drop-in full-complement
Enduro `6801 LLU MAX` (`C0 = 1,272 N`, **114.9% of C0**, `s0 = 0.871`) — while
even `6901-2RS` (`12x24x6`, `C0 = 1,460-1,470 N`) sits at `99.4-100.1%`
(`s0 ~ 1.00`, zero shock margin)! Meanwhile the
12 mm ab/ad shaft experiences **`39.06 N*m` (`230.2 MPa`)** at `x_front` under
`345/0 + 160 N @ x = 330 mm` and **`53.63 N*m` (`316.1 MPa`)** under
self-consistent `259.6 N`, so `bom/bom.csv` mandates **pre-hardened 4140 HT
(28-32 HRC, `Sy >= 655 MPa`) or hardened 52100/SUJ2/CF53 (`Sy >= 700-1200 MPa`,
`SF >= 2.06` at `316.1 MPa` and `SF >= 2.82` at `230.2 MPa`)** — never generic
mild steel. Therefore 6801 bearings remain HELD with the
hip blocks and carriers under D54/D59 pending owner choice of a **third outboard
bearing** or **wider bearing span**, a higher-C0 bearing upgrade in the redraw
(e.g., `6001-2RSH` `12x28x8`, SKF `C0 = 2,360 N` -> `61.9%`, `s0 = 1.62`; twin
paired front bearings; or `HK1212` drawn-cup needle `C0 = 7,350 N` on a hardened
shaft + separate axial thrust bearing), or an explicit owner landing/torque cap
(`160 N` -> `212.6 N` rope -> `900.6 N <= 915 N` SKF). After
roping an ab/ad drive, before every session, and after any hard landing, turn
the joint through +/-30 deg by hand: it must turn evenly, with no notch or
rough spot. Then rock the carrier on its shaft up and down and side to side: no
play you can feel or see. Write down how it felt; a notch or play that appears
later means the bearing is damaged or its seat has crept. Stop and replace it
(D54, D59).

**Small-drum 693ZZ and motor-bearing post-landing inspection (OPUS-R5-2 / M3 / NEON-R6-4).**
In the held D36 path (a) cantilevered-shaft layout, a D50 hard landing
statically overloads the motor's internal `685ZZ/695ZZ` bearings AND the
outboard `693ZZ` bearings (`C0 = 150 N`: `151.4-177.6 N` at the `400 N/mm` floor
and `155.1-181.2 N` at live coupled `k_b = 423.6 N/mm` clamped under elastic
motor-bearing/internal-shaft compliance, `194-280 N` pinned/symmetric gap) on
both `capstan_small_drum_a` and `capstan_small_drum_b`. After roping and after
every hard landing or fall,
turn all 12 small drums by hand (motors unpowered) and check radially for play,
grittiness, or brinell notchiness at both the outboard 693 and motor bearings;
stop and replace any notched bearing (and resolve permanently in the D36 path
(b) bell-mounted drive redraw).

The nylon-insert nut holds where it is left; no lock nut is needed.

---

## 6. Keeping it in shape

| When | Check |
|---|---|
| After the first 30 min of walking | Re-tension every drive (section 5) |
| After each of the first three sessions | Re-tension; new rope settles in the clamps |
| Before every session | Deflection and feel test on every drive; look at the rope round the caps and at the clamps for fraying; the ab/ad bearing check (section 5) on all four ab/ad joints |
| Any fraying, a flattened rope, or a drive that will not hold tension | Replace that rope; never splice |

A drive that keeps losing tension usually has rope slipping in a clamp: mark
the rope at the washer to see it, then re-clamp with the turns snug and the
clamp nut tight. When the jackscrew's clamp nut reaches the block, its travel is
used up: back the nylon-insert nut off to full slack, re-clamp the rope 8 mm
further along, and tension again. A rope that frays at a cap means a rough
groove: smooth it with fine abrasive paper.
