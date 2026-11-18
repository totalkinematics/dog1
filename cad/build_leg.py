"""Leg parts for the coaxial 5-bar: crank, distal links and the foot cup.

Every dimension comes from cad/parameters.py (decisions D5, D7). Parts are
sketched in the XY plane with the link along +X and extruded along +Z, the
hip pitch axis. +Z is outboard for the left legs. The right rear distal link
is the left one mirrored through the XY plane, so its outboard side is -Z.

Pin plan: each crank carries an MR106 bearing at its elbow, and each distal
link has the 6 mm pin pressed in at its elbow. At the knee the front distal
link carries the bearing and the rear distal link takes the pressed pin.
"""

import math
import sys

import cadquery as cq

from cad import parameters as P


def _disc(x: float, y: float, d: float, h: float, z0: float = 0.0) -> cq.Workplane:
    return cq.Workplane("XY").workplane(offset=z0).center(x, y).circle(d / 2).extrude(h)


def _bar(x0: float, x1: float, width: float, h: float) -> cq.Workplane:
    return cq.Workplane("XY").center((x0 + x1) / 2, 0).rect(x1 - x0, width).extrude(h)


def _bearing_seat(body: cq.Workplane, x: float, bearing: tuple, h: float) -> cq.Workplane:
    """Press seats from both faces with a 1 mm retaining shoulder between them."""
    _bore, od, w = bearing
    seat = od - 2 * P.PRESS_FIT
    body = body.cut(_disc(x, 0, od - 2.0, h))
    body = body.cut(_disc(x, 0, seat, w))
    return body.cut(_disc(x, 0, seat, w, z0=h - w))


def crank() -> cq.Workplane:
    """Upper link c: hub bolted to the large drum, MR106 bearing at the elbow."""
    c, t = P.LEG_UPPER_LINK_C, P.LINK_THICK
    body = (
        _bar(0, c, P.LINK_WIDTH, t)
        .union(_disc(0, 0, P.CRANK_HUB_D, t))
        .union(_disc(c, 0, P.LINK_BOSS_D, t))
        .cut(_disc(0, 0, P.CRANK_BORE_D, t))
    )
    r = P.CRANK_BOLT_CIRCLE_D / 2
    for i in range(P.CRANK_BOLT_COUNT):
        # Offset half a pitch so no bolt lands under the arm.
        a = 2 * math.pi * i / P.CRANK_BOLT_COUNT + math.pi / P.CRANK_BOLT_COUNT
        body = body.cut(_disc(r * math.cos(a), r * math.sin(a), P.M3_CLEAR, t))
    return _bearing_seat(body, c, P.BEARING_MR106, t)


def distal_front() -> cq.Workplane:
    """Front lower link d: pressed pin at the elbow, MR106 bearing at the knee."""
    d, t = P.LEG_LOWER_LINK_D, P.LINK_THICK
    body = (
        _bar(0, d, P.LINK_WIDTH, t)
        .union(_disc(0, 0, P.LINK_BOSS_D, t))
        .union(_disc(d, 0, P.LINK_BOSS_D, t))
        .cut(_disc(0, 0, P.LINK_PIN_PRESS_D, t))
    )
    return _bearing_seat(body, d, P.BEARING_MR106, t)


def foot_centre_in_link() -> tuple[float, float]:
    """Foot boss centre in the rear distal link sketch: m from the knee at -phi."""
    phi = math.radians(P.FOOT_ANGLE_PHI)
    return (
        P.LEG_LOWER_LINK_D + P.FOOT_BALL_OFFSET_M * math.cos(phi),
        -P.FOOT_BALL_OFFSET_M * math.sin(phi),
    )


def distal_rear_left() -> cq.Workplane:
    """Rear lower link d with the foot arm, outboard spigot, nut traps, wire groove."""
    d, t, m = P.LEG_LOWER_LINK_D, P.LINK_THICK, P.FOOT_BALL_OFFSET_M
    fx, fy = foot_centre_in_link()
    arm = (
        _bar(0, m, P.LINK_WIDTH, t)
        .rotate((0, 0, 0), (0, 0, 1), -P.FOOT_ANGLE_PHI)
        .translate((d, 0, 0))
    )
    body = (
        _bar(0, d, P.LINK_WIDTH, t)
        .union(_disc(0, 0, P.LINK_BOSS_D, t))
        .union(_disc(d, 0, P.LINK_BOSS_D, t))
        .union(arm)
        .union(_disc(fx, fy, P.FOOT_MOUNT_BOSS_D, t))
        .union(_disc(fx, fy, P.FOOT_MOUNT_BOSS_D, P.FOOT_SPIGOT_LEN, z0=t))
    )
    body = body.cut(_disc(0, 0, P.LINK_PIN_PRESS_D, t)).cut(_disc(d, 0, P.LINK_PIN_PRESS_D, t))

    # Two M3 ball bolts through boss and spigot, hex nut traps on the inboard face.
    nut_d = P.M3_NUT_AF / math.cos(math.pi / 6)
    for s in (-1, 1):
        bx = fx + s * P.FOOT_BOLT_RADIUS
        body = body.cut(_disc(bx, fy, P.M3_CLEAR, t + P.FOOT_SPIGOT_LEN))
        body = body.cut(cq.Workplane("XY").center(bx, fy).polygon(6, nut_d).extrude(P.M3_NUT_THICK))

    # FSR wire groove on the inboard face, beside the knee pin, toward the elbow.
    x0 = P.LINK_BOSS_D
    x1 = fx - P.FOOT_BOLT_RADIUS - P.M3_NUT_AF
    groove = (
        cq.Workplane("XY")
        .center((x0 + x1) / 2, P.FSR_WIRE_GROOVE_Y)
        .rect(x1 - x0, P.FSR_WIRE_GROOVE_W)
        .extrude(P.FSR_WIRE_GROOVE_DEPTH)
    )
    return body.cut(groove)


def distal_rear_right() -> cq.Workplane:
    """Mirror of the left part through the link plane (sagittal mirror)."""
    return distal_rear_left().mirror("XY")


def foot_cup() -> cq.Workplane:
    """TPU cup between spigot and ball: FSR402 pocket and tail slot on the ball face."""
    t = P.FOOT_CUP_THICK
    cup = _disc(0, 0, P.FOOT_CUP_OD, t)
    for s in (-1, 1):
        cup = cup.cut(_disc(s * P.FOOT_BOLT_RADIUS, 0, P.M3_CLEAR, t))
    z_pocket = t - P.FSR_POCKET_DEPTH
    cup = cup.cut(_disc(0, 0, P.FSR_PAD_D + 2 * P.CLEARANCE, P.FSR_POCKET_DEPTH, z0=z_pocket))
    slot_len = P.FOOT_CUP_OD / 2 + 2.0
    slot = (
        cq.Workplane("XY").workplane(offset=z_pocket)
        .center(0, slot_len / 2)
        .rect(P.FSR_TAIL_SLOT_W, slot_len)
        .extrude(P.FSR_POCKET_DEPTH)
    )
    return cup.cut(slot)


# Printed quantity per robot.
PART_QTY = {
    "leg_crank": 8,
    "leg_distal_front": 4,
    "leg_distal_rear_left": 2,
    "leg_distal_rear_right": 2,
    "leg_foot_cup": 4,
}


def parts() -> dict[str, cq.Workplane]:
    return {
        "leg_crank": crank(),
        "leg_distal_front": distal_front(),
        "leg_distal_rear_left": distal_rear_left(),
        "leg_distal_rear_right": distal_rear_right(),
        "leg_foot_cup": foot_cup(),
    }


if __name__ == "__main__":
    built = parts()
    failures = []
    for name, wp in built.items():
        s = wp.val()
        bb = s.BoundingBox()
        ok = s.isValid() and s.Volume() > 0
        if not ok:
            failures.append(name)
        print(
            f"{name}: valid={s.isValid()} vol={s.Volume():.0f} mm3 "
            f"bbox={bb.xlen:.1f}x{bb.ylen:.1f}x{bb.zlen:.1f} z=[{bb.zmin:.1f},{bb.zmax:.1f}] qty={PART_QTY[name]}"
        )
    left = built["leg_distal_rear_left"].val()
    right = built["leg_distal_rear_right"].val()
    same_vol = abs(left.Volume() - right.Volume()) < 1e-6 * left.Volume()
    flipped = left.BoundingBox().zmin >= -1e-6 and right.BoundingBox().zmax <= 1e-6
    print(f"mirror check: same_volume={same_vol} outboard_flipped={flipped}")
    if not (same_vol and flipped):
        failures.append("mirror")
    print(f"foot lateral offset: {P.FOOT_LATERAL_OFFSET:.1f} mm")
    if failures:
        print("FAILED:", ", ".join(failures))
        sys.exit(1)
