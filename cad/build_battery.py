"""Battery cradle under the chassis core floor (decisions D18).

Every dimension comes from cad/parameters.py. Body frame. The cradle is a
sleeve open at -Y: the Kobalt pack lies on its side and slides along +Y into
the Power Wheels adapter, which screws to the +X wall. A top plate with bolt
flanges beyond both X walls takes 4x M4 through the core floor (nuts inside the
core). A strap through the ears at the open end retains the pack. The adapter
lead rises through a hole in the top plate and the front core half floor.
"""

import math
import sys

import cadquery as cq
import numpy as np

from cad import parameters as P
from cad.build_carrier import link_poses
from cad.build_chassis import core_half
from cad.build_ebox import fits_bed
from cad.build_hip import _box, abad_motor, hip_block_front, hip_block_rear

TOL_MM3 = 0.01
Z_TOP = -P.BODY_HEIGHT / 2
CX = P.BATTERY_ENVELOPE_X / 2 + P.BATTERY_FIT_CLEAR
Y0 = -(P.BATTERY_ENVELOPE_Y / 2 + P.BATTERY_FIT_CLEAR)
Y1 = -Y0
Z_CEIL = Z_TOP - P.CRADLE_TOP_T
Z_CAV0 = Z_CEIL - P.BATTERY_ENVELOPE_Z - P.BATTERY_FIT_CLEAR
Z_BOT = Z_CAV0 - P.CRADLE_FLOOR
W = P.CRADLE_WALL
FX = CX + W + P.CRADLE_FLANGE_EXT
Z_MID = (Z_CAV0 + Z_CEIL) / 2


def _zrod(x, y, z0, z1, d) -> cq.Solid:
    return cq.Solid.makeCylinder(d / 2, z1 - z0, cq.Vector(x, y, z0), cq.Vector(0, 0, 1))


def battery_cradle() -> cq.Workplane:
    body = _box(-CX - W, CX + W, Y0, Y1 + W, Z_BOT, Z_TOP)
    body = body.union(_box(-FX, FX, Y0, Y1 + W, Z_CEIL, Z_TOP))
    for s in (-1, 1):
        body = body.union(_box(s * CX, s * (CX + W), Y0 - P.CRADLE_EAR_L, Y0, Z_CAV0, Z_CEIL))
    body = body.cut(_box(-CX, CX, Y0 - P.CRADLE_EAR_L - 1, Y1, Z_CAV0, Z_CEIL))

    # Strap slots through both ears, across the open end.
    yc = Y0 - P.CRADLE_EAR_L / 2
    for s in (-1, 1):
        body = body.cut(_box(s * (CX - 1), s * (CX + W + 1), yc - P.CRADLE_STRAP_SLOT / 2,
                             yc + P.CRADLE_STRAP_SLOT / 2, Z_MID - P.CRADLE_STRAP_W / 2,
                             Z_MID + P.CRADLE_STRAP_W / 2))
    # Adapter M3 slots in the +X wall.
    for sy in (-1, 1):
        y = sy * P.CRADLE_ADAPTER_SLOT_Y
        body = body.cut(_box(CX - 1, CX + W + 1, y - P.M3_CLEAR / 2, y + P.M3_CLEAR / 2,
                             Z_MID - P.CRADLE_ADAPTER_SLOT_L / 2, Z_MID + P.CRADLE_ADAPTER_SLOT_L / 2))
    # M4 flange bolts and the battery lead hole.
    for sx in (-1, 1):
        for sy in (-1, 1):
            body = body.cut(_zrod(sx * P.CRADLE_BOLT_X, sy * P.CRADLE_BOLT_Y, Z_CEIL - 1, Z_TOP + 1, P.M4_CLEAR))
    body = body.cut(_zrod(P.BATTERY_CABLE_HOLE_X, 0.0, Z_CEIL - 1, Z_TOP + 1, P.BATTERY_CABLE_HOLE_D))
    return body


PART_QTY = {"battery_cradle": 1}


def parts() -> dict[str, cq.Workplane]:
    return {"battery_cradle": battery_cradle()}


def box_dist(pts, lo, hi):
    out = np.maximum(np.maximum(lo - pts, pts - hi), 0.0)
    d = np.linalg.norm(out, axis=1)
    inside = np.all((pts >= lo) & (pts <= hi), axis=1)
    pen = np.minimum(pts - lo, hi - pts).min(axis=1)
    return np.where(inside, -pen, d)


def _leg_groups(end: str) -> list:
    """Sample points of every leg part (pitch plane, relative to the hip) over
    the poses allowed at this end (D12 + D19): (name, uw, y, radius)."""
    ea, eb, k, f = link_poses(end)
    o = np.zeros_like(ea)
    t = np.linspace(0.0, 1.0, 9)[None, :, None]
    lt, hw = P.LINK_THICK, P.LINK_WIDTH / 2
    rl = math.hypot(hw, lt / 2)
    groups = []
    for name, a, b, y in (("crank A", o, ea, P.CRANK_A_Y0), ("front distal link", ea, k, P.DISTAL_FRONT_Y0),
                          ("crank B", o, eb, P.CRANK_B_Y0), ("rear distal link", eb, k, P.DISTAL_REAR_Y0),
                          ("foot arm", k, f, P.DISTAL_REAR_Y0)):
        pts = (a[:, None, :] + t * (b - a)[:, None, :]).reshape(-1, 2)
        groups.append((name, pts, y + lt / 2, rl))
    groups.append(("foot ball", f, P.FOOT_CENTRE_Y, P.FOOT_BALL_DIAMETER / 2))
    return groups


def leg_clearance() -> tuple[float, str]:
    """Closest approach of links and feet to the cradle bounding box, every pose
    allowed at each end (D12 + D19) x ab/ad +/-30 deg, both ends, both sides."""
    lo = np.array([-FX, Y0 - P.CRADLE_EAR_L, Z_BOT])
    hi = np.array([FX, Y1 + W, Z_TOP])
    za = P.ABAD_AXIS_Z
    best = (99.0, "none")
    for end, xh in (("front", P.BODY_LENGTH / 2), ("rear", -P.BODY_LENGTH / 2)):
        groups = _leg_groups(end)
        for side in (1, -1):
            ya = side * P.ABAD_AXIS_Y
            for a in np.linspace(-P.ABAD_RANGE_DEG, P.ABAD_RANGE_DEG, 13):
                ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
                for name, uw, y, r in groups:
                    x = xh + uw[:, 0]
                    dy = side * y - ya
                    dz = uw[:, 1]
                    y2 = ya + dy * ca - dz * sa
                    z2 = za + dy * sa + dz * ca
                    d = box_dist(np.stack([x, y2, z2], axis=1), lo, hi) - r
                    v = float(d.min())
                    if v < best[0]:
                        best = (v, f"{end} {'left' if side > 0 else 'right'} {name} @ abad {a:+.0f}")
    return best


def same_side_leg_gap() -> float:
    """X gap between the rearmost point of a front leg and the foremost point of
    the rear leg on the same side, link width and ball radius included (D19).
    Ab/ad turns about X, so the gap holds at every ab/ad angle."""
    f_min = min(float((uw[:, 0] - r).min()) for _n, uw, _y, r in _leg_groups("front"))
    r_max = max(float((uw[:, 0] + r).max()) for _n, uw, _y, r in _leg_groups("rear"))
    return (P.BODY_LENGTH / 2 + f_min) - (-P.BODY_LENGTH / 2 + r_max)


def standing_stride() -> dict[str, tuple[float, float, bool]]:
    """Foot x range (relative to the hip) at the nominal standing depth per end,
    and whether +/-GAIT_STEP_HALF_MAX about the gait neutral point fits (D19)."""
    depth = P.STANDING_HEIGHT_NOM - P.LEG_PIVOT_OFFSET_H - P.FOOT_BALL_DIAMETER / 2
    out = {}
    for end, sgn in (("front", 1.0), ("rear", -1.0)):
        _ea, _eb, _k, f = link_poses(end)
        u = f[np.abs(f[:, 1] + depth) < 5.0, 0]
        c = sgn * P.GAIT_FOOT_NEUTRAL_OFFSET_X
        fits = bool(u.size) and u.min() <= c - P.GAIT_STEP_HALF_MAX and u.max() >= c + P.GAIT_STEP_HALF_MAX
        out[end] = (float(u.min()), float(u.max()), fits)
    return out


def design_checks(cradle: cq.Workplane) -> dict[str, bool]:
    s = cradle.val()
    nut_r = P.M4_NUT_AF / 2 / math.cos(math.pi / 6)
    inner_y = P.CHASSIS_CORE_WIDTH / 2 - P.CHASSIS_WALL
    imu_x1 = P.IMU_MOUNT_X + P.IMU_HOLE_SPACING / 2 + P.IMU_STANDOFF_D / 2
    rear_motor = abad_motor(1).mirror("YZ")
    checks = {
        f"ground clearance at nominal height >= {P.TORSO_GROUND_CLEARANCE_MIN:.0f} mm":
            P.STANDING_HEIGHT_NOM + Z_BOT >= P.TORSO_GROUND_CLEARANCE_MIN,
        "bottom matches CRADLE_Z_BOTTOM": abs(Z_BOT - P.CRADLE_Z_BOTTOM) < 1e-9,
        "bolt heads clear the X walls and stay on the flange":
            P.CRADLE_BOLT_X - nut_r >= CX + W and P.CRADLE_BOLT_X + nut_r <= FX,
        "nuts inside the core clear side walls and splice wall":
            P.CRADLE_BOLT_Y + nut_r <= inner_y - 1.0
            and P.CRADLE_BOLT_X - nut_r >= P.CHASSIS_SPLIT_FLANGE / 2 + 1.0,
        "battery lead hole over the cavity": P.BATTERY_CABLE_HOLE_X + P.BATTERY_CABLE_HOLE_D / 2 <= CX,
        "battery lead hole clear of the IMU standoffs (>= 2 mm)":
            P.BATTERY_CABLE_HOLE_X - P.BATTERY_CABLE_HOLE_D / 2 - imu_x1 >= 2.0,
        "adapter slots inside the +X wall": P.CRADLE_ADAPTER_SLOT_Y + P.M3_CLEAR / 2 <= Y1 - 2.0
            and Z_MID - P.CRADLE_ADAPTER_SLOT_L / 2 >= Z_CAV0 + 2.0,
    }
    for name, other in (("front core half", core_half(front=True).val()), ("rear core half", core_half(front=False).val()),
                        ("front hip block", hip_block_front().val()), ("rear hip block", hip_block_rear().val()),
                        ("front left ab/ad motor", abad_motor(1)), ("front right ab/ad motor", abad_motor(-1)),
                        ("rear left ab/ad motor", rear_motor)):
        checks[f"clear of the {name}"] = s.intersect(other).Volume() < TOL_MM3
    clear, _who = leg_clearance()
    checks[f"legs and feet clear by >= {P.CRADLE_LEG_CLEARANCE_MIN} mm over the workspace"] = (
        clear >= P.CRADLE_LEG_CLEARANCE_MIN
    )
    checks[f"same-side front and rear legs clear by >= {P.CRADLE_LEG_CLEARANCE_MIN} mm in x"] = (
        same_side_leg_gap() >= P.CRADLE_LEG_CLEARANCE_MIN
    )
    for end, (_lo, _hi, fits) in standing_stride().items():
        checks[f"{end} legs reach +/-{P.GAIT_STEP_HALF_MAX:.0f} mm about the gait neutral point"] = fits
    return checks


if __name__ == "__main__":
    failures = []
    cradle = battery_cradle()
    s = cradle.val()
    bb = s.BoundingBox()
    if not (s.isValid() and len(s.Solids()) == 1 and s.Volume() > 0 and fits_bed(bb)):
        failures.append(f"battery_cradle (solids={len(s.Solids())})")
    print(f"battery_cradle: valid={s.isValid()} solids={len(s.Solids())} vol={s.Volume():.0f} mm3 "
          f"bbox={bb.xlen:.1f}x{bb.ylen:.1f}x{bb.zlen:.1f} x=[{bb.xmin:.1f},{bb.xmax:.1f}] "
          f"y=[{bb.ymin:.1f},{bb.ymax:.1f}] z=[{bb.zmin:.1f},{bb.zmax:.1f}] bed={fits_bed(bb)} qty=1")
    clear, who = leg_clearance()
    print(f"ground clearance at nominal height: {P.STANDING_HEIGHT_NOM + Z_BOT:.1f} mm "
          f"(min {P.TORSO_GROUND_CLEARANCE_MIN:.0f}); leg workspace clearance: {clear:+.1f} mm ({who})")
    print(f"same-side front/rear leg x gap: {same_side_leg_gap():+.1f} mm")
    for end, (lo, hi, _fits) in standing_stride().items():
        c = (1 if end == "front" else -1) * P.GAIT_FOOT_NEUTRAL_OFFSET_X
        print(f"{end} foot x at standing depth: {lo:+.0f}..{hi:+.0f} mm; gait needs "
              f"{c - P.GAIT_STEP_HALF_MAX:+.0f}..{c + P.GAIT_STEP_HALF_MAX:+.0f}")
    for check, ok in design_checks(cradle).items():
        print(f"check {check}: {ok}")
        if not ok:
            failures.append(check)
    if failures:
        print("FAILED:", ", ".join(failures))
        sys.exit(1)
