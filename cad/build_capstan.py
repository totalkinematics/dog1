"""Capstan transmission parts: the small (motor) drum and the pitch large drums.

Every dimension comes from cad/parameters.py. The small drum is a smooth core
whose radius puts the rope centreline on CAPSTAN_SMALL_DRUM_D_EFF. A large
drum is a sector whose rim groove puts the rope centreline on
CAPSTAN_LARGE_DRUM_D_EFF. Both rope ends terminate on the large drum: one in a
fixed anchor block, the other in an M3 jackscrew tensioner block.

The crank (cad/build_leg.py) bolts face to face onto the large drum hub's +Z
face with 3x M3 into heat-set inserts on CRANK_BOLT_CIRCLE_D, clocked from
CRANK_DRUM_CLOCK_DEG (decisions D7). The sector is centred on the motor
direction, not the crank arm, and spans the joint ROM plus both rope tangent
angles plus the anchor lands (decisions D13). The inserts make the drum
chiral, so each corner and joint gets its own part: left drums are built from
their sector offset, right drums are the left ones mirrored through the drum
plane (sketch +Z is outboard on the left legs).
"""

import math
import sys

import cadquery as cq

from cad import parameters as P

CORNERS = ("FL", "FR", "BL", "BR")
JOINTS = ("A", "B")


def small_drum_core_mid(hub_ext: float = 0.0) -> float:
    """Rope core mid-plane, measured from the motor end of the drum."""
    return P.SMALL_DRUM_HUB_LEN + hub_ext + P.SMALL_DRUM_FLANGE_T + P.SMALL_DRUM_WRAPS * P.ROPE_GROOVE_PITCH / 2


def small_drum(hub_ext: float = 0.0) -> cq.Workplane:
    """Motor drum, built from the motor end (z = 0) outboard: set-screw hub
    (extended by hub_ext on joint B), flange, rope core, flange, dowel boss.
    A blind 5 mm bore takes the motor shaft; a 3 mm steel dowel pressed into
    the boss runs in a 693 bearing on a bracket (decisions D14)."""
    ft = P.SMALL_DRUM_FLANGE_T
    hub_len = P.SMALL_DRUM_HUB_LEN + hub_ext
    core_len = P.SMALL_DRUM_WRAPS * P.ROPE_GROOVE_PITCH
    total = P.small_drum_length(hub_ext)
    drum = (
        cq.Workplane("XY")
        .circle(P.SMALL_DRUM_HUB_D / 2).extrude(hub_len)
        .faces(">Z").workplane().circle(P.SMALL_DRUM_FLANGE_D / 2).extrude(ft)
        .faces(">Z").workplane().circle(P.SMALL_DRUM_CORE_D / 2).extrude(core_len)
        .faces(">Z").workplane().circle(P.SMALL_DRUM_FLANGE_D / 2).extrude(ft)
        .faces(">Z").workplane().circle(P.SMALL_DRUM_BOSS_D / 2).extrude(P.SMALL_DRUM_BOSS_L)
    )
    bore = cq.Solid.makeCylinder(
        (P.SMALL_DRUM_BORE_D + 2 * P.PRESS_FIT) / 2, P.SMALL_DRUM_BORE_DEPTH,
        cq.Vector(0, 0, 0), cq.Vector(0, 0, 1),
    )
    set_screw = cq.Solid.makeCylinder(
        P.M3_TAP_D / 2, P.SMALL_DRUM_HUB_D, cq.Vector(0, 0, P.SMALL_DRUM_SET_SCREW_Z), cq.Vector(1, 0, 0)
    )
    rope_anchor = cq.Solid.makeCylinder(
        P.ROPE_HOLE_D / 2, P.SMALL_DRUM_FLANGE_D,
        cq.Vector(0, -P.SMALL_DRUM_FLANGE_D / 2, small_drum_core_mid(hub_ext)), cq.Vector(0, 1, 0),
    )
    dowel = cq.Solid.makeCylinder(
        P.SMALL_DRUM_DOWEL_HOLE_D / 2, P.SMALL_DRUM_DOWEL_PRESS_DEPTH,
        cq.Vector(0, 0, total - P.SMALL_DRUM_DOWEL_PRESS_DEPTH), cq.Vector(0, 0, 1),
    )
    return drum.cut(bore).cut(set_screw).cut(rope_anchor).cut(dowel)


def small_drum_checks() -> dict[str, bool]:
    """Fit checks for both small drum variants; every value must be True."""
    gap, t = P.ABAD_DRUM_GAP, P.PITCH_MOTOR_PLATE_T
    ext_b = P.SMALL_DRUM_B_HUB_EXT
    rope_a = P.PITCH_MOTOR_PLATE_Y1 + gap + small_drum_core_mid(0.0)
    rope_b = P.PITCH_MOTOR_PLATE_Y1 + gap + small_drum_core_mid(ext_b)
    checks = {
        "drum A core on rope plane A": abs(rope_a - P.ROPE_PLANE_A_Y) < 1e-6,
        "drum B core on rope plane B": abs(rope_b - P.ROPE_PLANE_B_Y) < 1e-6,
        "bore takes the full shaft engagement": P.SMALL_DRUM_BORE_DEPTH >= P.SMALL_DRUM_SHAFT_ENGAGE
        and P.SMALL_DRUM_SHAFT_ENGAGE == P.MOTOR_SHAFT_LEN - t - gap,
        "set screw bears on the shaft": P.SMALL_DRUM_SET_SCREW_Z + P.M3_TAP_D / 2 <= P.SMALL_DRUM_SHAFT_ENGAGE
        and P.SMALL_DRUM_SET_SCREW_Z + P.M3_TAP_D / 2 <= P.SMALL_DRUM_HUB_LEN,
        "dowel passes through the 693": P.SMALL_DRUM_DOWEL_PROTRUSION >= P.BEARING_693[2] + P.OUTBOARD_BEARING_GAP,
    }
    for side, tag in ((1, "left"), (-1, "right")):
        dv = P.abad_drive(side)
        core = dv["plate_inner_x"] - dv["facing"] * (gap + small_drum_core_mid(0.0))
        checks[f"{tag} ab/ad drum core on its rope plane"] = abs(core - dv["rope_x"]) < 1e-6
    for label, ext in (("A", 0.0), ("B", ext_b)):
        total = P.small_drum_length(ext)
        dowel0 = total - P.SMALL_DRUM_DOWEL_PRESS_DEPTH
        anchor = small_drum_core_mid(ext)
        checks[f"drum {label}: wall between bore and dowel >= 2 mm"] = dowel0 - P.SMALL_DRUM_BORE_DEPTH >= 2.0
        checks[f"drum {label}: anchor hole clear of bore and dowel"] = (
            anchor - P.ROPE_HOLE_D / 2 - P.SMALL_DRUM_BORE_DEPTH >= 0.5
            and dowel0 - (anchor + P.ROPE_HOLE_D / 2) >= 0.5
        )
    return checks


def _sector(r: float, half_deg: float, t: float, z0: float, centre_deg: float) -> cq.Workplane:
    a0 = math.radians(centre_deg - half_deg)
    am = math.radians(centre_deg)
    a1 = math.radians(centre_deg + half_deg)
    return (
        cq.Workplane("XY").workplane(offset=z0)
        .moveTo(0, 0)
        .lineTo(r * math.cos(a0), r * math.sin(a0))
        .threePointArc((r * math.cos(am), r * math.sin(am)), (r * math.cos(a1), r * math.sin(a1)))
        .close()
        .extrude(t)
    )


def _end_block(angle_deg: float, r_c: float, z_mid: float) -> cq.Workplane:
    """Tangential block with an M3 through hole (anchor or jackscrew)."""
    blk = (
        cq.Workplane("XY")
        .box(P.TENSIONER_BLOCK_L, P.TENSIONER_BLOCK_H, P.TENSIONER_BLOCK_W)
        .faces(">X").workplane().hole(P.M3_CLEAR)
    )
    a = math.radians(angle_deg)
    return blk.rotate((0, 0, 0), (0, 0, 1), angle_deg + 90.0).translate(
        (r_c * math.cos(a), r_c * math.sin(a), z_mid)
    )


def crank_bolt_angles_deg() -> list[float]:
    """Crank bolt clock in the drum frame: half-pitch offset from the crank arm."""
    n = P.CRANK_BOLT_COUNT
    return [P.CRANK_DRUM_CLOCK_DEG + 360.0 * (i + 0.5) / n for i in range(n)]


def large_drum(centre_deg: float, sector_deg: float) -> cq.Workplane:
    """Output drum: full hub on the joint axis, web and grooved rim over the sector."""
    r_eff = P.CAPSTAN_LARGE_DRUM_D_EFF / 2
    r_rim = P.LARGE_DRUM_RIM_R
    r_rim_in = r_rim - P.LARGE_DRUM_RIM_BAND
    half = sector_deg / 2
    t_rim = P.LARGE_DRUM_RIM_THICK
    t_web = P.LARGE_DRUM_WEB_THICK
    z_mid = t_rim / 2

    rim = _sector(r_rim, half, t_rim, 0.0, centre_deg).cut(
        _sector(r_rim_in, half + 1.0, t_rim, 0.0, centre_deg)
    )
    web = _sector(r_rim_in + 0.5, half, t_web, (t_rim - t_web) / 2, centre_deg)
    hub = cq.Workplane("XY").circle(P.LARGE_DRUM_HUB_D / 2).extrude(t_rim)
    drum = rim.union(web).union(hub)

    # Lightening holes on the web's mid radius.
    r_hole_c = (P.LARGE_DRUM_HUB_D / 2 + r_rim_in) / 2
    hole_d = 0.55 * (r_rim_in - P.LARGE_DRUM_HUB_D / 2)
    for k in (-1, 0, 1):
        a = math.radians(centre_deg + k * half / 2)
        drum = drum.cut(
            cq.Workplane("XY").center(r_hole_c * math.cos(a), r_hole_c * math.sin(a))
            .circle(hole_d / 2).extrude(t_rim)
        )

    # Rope groove: half-round channel on the rope centreline, around the rim.
    groove = cq.Solid.makeTorus(r_eff, P.ROPE_DIAMETER / 2 + 0.1).translate(cq.Vector(0, 0, z_mid))
    drum = drum.cut(groove)

    # Bearing seats (6704) from both faces, with a shoulder between them.
    seat_d = P.BEARING_6704[1] - 2 * P.PRESS_FIT
    seat_h = P.BEARING_6704[2]
    drum = drum.cut(cq.Workplane("XY").circle(P.BEARING_6704[1] / 2 - 2.0).extrude(t_rim))
    drum = drum.cut(cq.Workplane("XY").circle(seat_d / 2).extrude(seat_h))
    drum = drum.cut(cq.Workplane("XY").workplane(offset=t_rim - seat_h).circle(seat_d / 2).extrude(seat_h))

    # Crank bolt heat-set insert holes, from the +Z (crank) face.
    r_bolt = P.CRANK_BOLT_CIRCLE_D / 2
    for ang in crank_bolt_angles_deg():
        a = math.radians(ang)
        drum = drum.cut(
            cq.Workplane("XY").workplane(offset=t_rim - P.M3_INSERT_DEPTH)
            .center(r_bolt * math.cos(a), r_bolt * math.sin(a))
            .circle(P.M3_INSERT_D / 2).extrude(P.M3_INSERT_DEPTH)
        )

    # Anchor block (one rope end) and jackscrew block (other end), inside the rim.
    r_blk = r_rim_in - P.TENSIONER_BLOCK_H / 2 + 0.5
    a_end = half - 10.0
    for ang in (centre_deg - a_end, centre_deg + a_end):
        drum = drum.union(_end_block(ang, r_blk, z_mid))
        a = math.radians(ang)
        rope_pass = cq.Solid.makeCylinder(
            P.ROPE_HOLE_D / 2, P.LARGE_DRUM_RIM_BAND + 2.0,
            cq.Vector(r_blk * math.cos(a), r_blk * math.sin(a), z_mid),
            cq.Vector(math.cos(a), math.sin(a), 0),
        )
        drum = drum.cut(rope_pass)
    return drum


def pitch_drum_centre_deg(corner: str, joint: str) -> float:
    """Sector centre in the drum sketch frame. Viewed from the crank face the
    clock sense is negative, so the motor sits at the crank arm minus the offset."""
    end = "front" if corner[0] == "F" else "rear"
    return P.CRANK_DRUM_CLOCK_DEG - P.pitch_drum_sector_offset_deg(end, joint)


def pitch_drum(corner: str, joint: str) -> cq.Workplane:
    wp = large_drum(pitch_drum_centre_deg(corner, joint), P.PITCH_DRUM_SECTOR_DEG)
    return wp if corner[1] == "L" else wp.mirror("XY")


def pitch_drum_name(corner: str, joint: str) -> str:
    return f"capstan_drum_{corner.lower()}_{joint.lower()}"


# Printed quantity per robot. Small drum A: 4 pitch joint A + 4 ab/ad; small
# drum B (long hub): 4 pitch joint B (D14). Pitch large drums: one per corner
# and joint. The 4 ab/ad large drums are built with the carrier.
PART_QTY = {"capstan_small_drum_a": 8, "capstan_small_drum_b": 4}
PART_QTY.update({pitch_drum_name(c, j): 1 for c in CORNERS for j in JOINTS})


def parts() -> dict[str, cq.Workplane]:
    out = {
        "capstan_small_drum_a": small_drum(),
        "capstan_small_drum_b": small_drum(P.SMALL_DRUM_B_HUB_EXT),
    }
    for c in CORNERS:
        for j in JOINTS:
            out[pitch_drum_name(c, j)] = pitch_drum(c, j)
    return out


def rope_on_rim(solid, corner: str, joint: str, samples: int = 25) -> bool:
    """Rim material exists at both rope tangent points over the whole joint range."""
    centre = pitch_drum_centre_deg(corner, joint)
    rng = P.JOINT_A_RANGE_DEG if joint == "A" else P.JOINT_B_RANGE_DEG
    z = P.LARGE_DRUM_RIM_THICK / 2 * (1 if corner[1] == "L" else -1)
    r = P.LARGE_DRUM_RIM_R - 2.0
    for i in range(samples):
        q = -rng + 2 * rng * i / (samples - 1)
        for s in (-1, 1):
            a = math.radians(centre + q + s * P.CAPSTAN_TANGENT_DEG)
            if not solid.isInside(cq.Vector(r * math.cos(a), r * math.sin(a), z)):
                return False
    return True


if __name__ == "__main__":
    failures = []
    built = parts()
    t_rim = P.LARGE_DRUM_RIM_THICK
    for name, wp in built.items():
        s = wp.val()
        bb = s.BoundingBox()
        if not (s.isValid() and s.Volume() > 0):
            failures.append(name)
        print(
            f"{name}: valid={s.isValid()} vol={s.Volume():.0f} mm3 "
            f"bbox={bb.xlen:.1f}x{bb.ylen:.1f}x{bb.zlen:.1f} z=[{bb.zmin:.2f},{bb.zmax:.2f}] qty={PART_QTY[name]}"
        )
    print(f"rope tangent angle {P.CAPSTAN_TANGENT_DEG:.2f} deg; pitch sector {P.PITCH_DRUM_SECTOR_DEG:.1f} deg; "
          f"ab/ad sector {P.ABAD_DRUM_SECTOR_DEG:.1f} deg")
    margin = P.PITCH_DRUM_SECTOR_DEG / 2 - P.LARGE_DRUM_ANCHOR_LAND_DEG - (
        max(P.JOINT_A_RANGE_DEG, P.JOINT_B_RANGE_DEG) + P.CAPSTAN_TANGENT_DEG)
    if margin < -1e-9:
        failures.append("sector smaller than ROM + tangents + lands")
    for c in CORNERS:
        for j in JOINTS:
            name = pitch_drum_name(c, j)
            s = built[name].val()
            bb = s.BoundingBox()
            side_ok = bb.zmin >= -1e-6 if c[1] == "L" else bb.zmax <= 1e-6
            flush = bb.zlen <= t_rim + 1e-6 and side_ok
            on_rim = rope_on_rim(s, c, j)
            end = "front" if c[0] == "F" else "rear"
            print(f"{name}: offset {P.pitch_drum_sector_offset_deg(end, j):+7.2f} deg, "
                  f"sketch centre {pitch_drum_centre_deg(c, j):+7.2f} deg, flush={flush}, rope on rim={on_rim}")
            if not flush:
                failures.append(f"{name} not flush")
            if not on_rim:
                failures.append(f"{name} rope leaves the rim")
    for c_left, c_right in (("FL", "FR"), ("BL", "BR")):
        for j in JOINTS:
            vl = built[pitch_drum_name(c_left, j)].val().Volume()
            vr = built[pitch_drum_name(c_right, j)].val().Volume()
            if abs(vl - vr) > 1e-6 * vl:
                failures.append(f"{c_left}/{c_right} {j} mirror volume mismatch")
    r_bolt = P.CRANK_BOLT_CIRCLE_D / 2
    clear_seat = r_bolt - P.M3_INSERT_D / 2 - P.BEARING_6704[1] / 2
    clear_edge = P.LARGE_DRUM_HUB_D / 2 - (r_bolt + P.M3_INSERT_D / 2)
    print(f"insert wall to bearing seat: {clear_seat:.1f} mm, to hub edge: {clear_edge:.1f} mm")
    if clear_seat < 1.5 or clear_edge < 1.5:
        failures.append("insert wall too thin")
    print(f"small drums: A {P.small_drum_length():.1f} mm, B {P.small_drum_length(P.SMALL_DRUM_B_HUB_EXT):.1f} mm; "
          f"shaft engagement {P.SMALL_DRUM_SHAFT_ENGAGE:.1f} mm, dowel protrusion {P.SMALL_DRUM_DOWEL_PROTRUSION:.1f} mm")
    for check, ok in small_drum_checks().items():
        print(f"check {check}: {ok}")
        if not ok:
            failures.append(check)
    if failures:
        print("FAILED:", ", ".join(failures))
        sys.exit(1)
