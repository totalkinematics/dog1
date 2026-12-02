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
| Large drum sector | 229.3 deg (pitch), 169.3 deg (ab/ad) |
| Rope in the drive (anchor to anchor) | about 489 mm (pitch), 416 mm (ab/ad) |
| Cut length per drive | 700 mm (leaves tails for both ends) |

The drive is an **open** loop: both strands run on the same side of the line
between the drum centres, at the external tangents, and both drums turn the
same way. The rope leaves the large drum at the tangent points, wraps the
small drum, and returns; each end runs along the rim groove to its end block.
The builder checks that both tangent points stay on the rim over the whole
joint range (D13).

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

---

## 4. Roping one drive

Set the joint at the middle of its range first: the zero pose (D5) for the
pitch joints, leg plane vertical for ab/ad. With the motor unpowered the drums
turn freely; tape the large drum in place so it stays there.

1. **Small drum.** Pass the rope through the small drum's 1.4 mm cross hole
   at the middle of its rope core and pull it through to the middle of the
   length. Wind 2.5 turns of each half, in opposite directions, outward from
   the hole, wraps lying side by side between the flanges. The 6.5 mm core
   holds exactly 5 wraps at 1.3 mm pitch; no wrap may ride on another.
2. **Strands.** Lead each half from the small drum to the large drum along
   the external tangents, into the rim groove.
3. **Rim.** Lay each half along the groove toward its end of the sector.
   Keep it in the groove; it must not cross itself.
4. **Fixed end.** At one end block, pass the rope inward through the 1.4 mm
   radial hole in the rim. Tie a double overhand stopper knot against the
   block, leave a 15 mm tail and heat-seal it. The knot cannot pull through
   the hole.
5. **Jackscrew end.** At the other block, pass the rope through its radial
   hole and tie it with a clove hitch and two half hitches around the shank of
   an M3 x 20 screw, clamped between two washers by a nut. Push the screw
   through the block's M3 hole and put a nut on the far side. Tightening that
   nut draws the screw, and the rope, through the block: 8 mm of travel.
   Start with the screw nearly fully out, so the travel is there to use.
6. Use the same block as the jackscrew on every drive, the one you can reach
   with a hex key with the leg assembled.

---

## 5. Tension

**Target preload: 100 N** on each strand. At the 9.4 Nm joint limit (D39)
the rope carries 135 N of torque load, split 68 N up on one strand and down
on the other. A 100 N preload keeps the slack strand taut at peak torque, so
the drive never loses contact or gains backlash, and the tight strand stays
near 168 N, well under the cord's 30 kg working load (spec 2). The 100 N is a
dog1 choice: the smallest round figure above 86 N.

**Measuring it.** Push the middle of a free strand sideways with a 1 kg
force (a luggage scale with a hook, or a 1 kg weight on a thread). At 100 N
the strand deflects about **1.3 mm**; more deflection means less tension.
Adjust the jackscrew nut a quarter turn at a time and check both strands.
This is an approximation for a short strand between two drums; the feel test
below is the real check.

**Feel test.** With the motor unpowered, hold the motor still and try to
turn the joint: there must be no free play at all, and both strands must stay
straight. Then turn the joint through its full range by hand: smooth, no
rope jumping out of the groove, no wraps riding over each other.

Lock the jackscrew nut with a second nut when the drive is done.

---

## 6. Keeping it in shape

| When | Check |
|---|---|
| After the first 30 min of walking | Re-tension every drive (section 5) |
| After each of the first three sessions | Re-tension; new rope settles at the knots |
| Before every session | Deflection and feel test on every drive; look at the radial holes and knots for fraying |
| Any fraying, a flattened rope, or a drive that will not hold tension | Replace that rope; never splice |

A drive that keeps losing tension usually has a knot creeping. Re-tie it with
a longer tail. A rope that frays at a radial hole means a sharp hole edge:
chamfer it lightly with a 2 mm drill turned by hand.
