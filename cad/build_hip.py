"""Hip block: one per core end wall, carrying both ab/ad bearing bosses and both
ab/ad motors at that end (decisions D9, D10).

Every dimension comes from cad/parameters.py. Built in the body frame at the
front end (+X). The rear block is the same part turned 180 deg about Z. Each
ab/ad shaft runs along X at y = +/-ABAD_AXIS_Y, z = ABAD_AXIS_Z, in two 6801
bearings seated at the ends of its boss. Each ab/ad motor bolts to a plate on
a web from its boss, CAPSTAN_CENTRE_DIST from the axis at ABAD_MOTOR_CLOCK_DEG,
so its small drum lies in the ab/ad rope plane just ahead of the boss.
"""

import math
import sys

import cadquery as cq
import numpy as np

from cad import parameters as P
from cad.build_chassis import cam_mount, core_half, tof_mount
from cad.build_ebox import fits_bed

X0 = P.HIP_BLOCK_X0
TOL_MM3 = 0.01


def _box(x0, x1, y0, y1, z0, z1) -> cq.Workplane:
    y0, y1 = sorted((y0, y1))
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def _rod(x, y, z, d, h) -> cq.Solid:
    """Cylinder along +X starting at (x, y, z)."""
    return cq.Solid.makeCylinder(d / 2, h, cq.Vector(x, y, z), cq.Vector(1, 0, 0))


def axis_yz(side: int) -> tuple[float, float]:
    """Ab/ad axis position; side +1 is the left leg, -1 the right."""
    return side * P.ABAD_AXIS_Y, P.ABAD_AXIS_Z


def motor_yz(side: int) -> tuple[float, float]:
    a = math.radians(P.ABAD_MOTOR_CLOCK_DEG)
    y, z = axis_yz(side)
    return y + side * P.CAPSTAN_CENTRE_DIST * math.cos(a), z + P.CAPSTAN_CENTRE_DIST * math.sin(a)


def hip_block() -> cq.Workplane:
    hw = P.HIP_BLOCK_PLATE_HALF_W
    t_plate = P.HIP_BLOCK_PLATE_T
    body = _box(X0, X0 + t_plate, -hw, hw, P.HIP_BLOCK_PLATE_Z0, P.HIP_BLOCK_PLATE_Z1)

    # Notch around the ToF bracket flange, which bolts to the same end wall.
    nw = P.TOF_BRACKET_FLANGE_W / 2 + P.HIP_BLOCK_TOF_NOTCH_CLEAR
    nz = P.TOF_MOUNT_Z - P.TOF_BRACKET_FLANGE_H / 2 - P.HIP_BLOCK_TOF_NOTCH_CLEAR
    body = body.cut(_box(X0 - 1, X0 + t_plate + 1, -nw, nw, nz, P.HIP_BLOCK_PLATE_Z1 + 1))

    fm, t = P.ABAD_MOTOR_FACE_X, P.ABAD_MOTOR_PLATE_T
    for side in (1, -1):
        ya, za = axis_yz(side)
        ym, zm = motor_yz(side)
        body = body.union(_rod(X0, ya, za, 2 * P.ABAD_BOSS_R, P.ABAD_BOSS_L))
        body = body.union(
            _box(X0, X0 + P.ABAD_BOSS_L, side * (hw - 1), ya, za - P.HIP_ARM_H / 2, za + P.HIP_ARM_H / 2)
        )
        dy, dz = ym - ya, zm - za
        web = (
            cq.Workplane("XY").box(t, math.hypot(dy, dz), P.ABAD_MOTOR_WEB_W)
            .rotate((0, 0, 0), (1, 0, 0), math.degrees(math.atan2(dz, dy)))
            .translate((fm + t / 2, (ya + ym) / 2, (za + zm) / 2))
        )
        body = body.union(web)
        body = body.union(_rod(fm, ym, zm, P.ABAD_MOTOR_PLATE_D, t))

    od, w = P.BEARING_6801[1], P.BEARING_6801[2]
    seat = od - 2 * P.PRESS_FIT
    for side in (1, -1):
        ya, za = axis_yz(side)
        ym, zm = motor_yz(side)
        # 6801 seats at both boss ends with a 1 mm shoulder bore between them.
        body = body.cut(_rod(X0 - 1, ya, za, od - 2.0, P.ABAD_BOSS_L + 2))
        body = body.cut(_rod(X0 - 1, ya, za, seat, w + 1))
        body = body.cut(_rod(X0 + P.ABAD_BOSS_L - w, ya, za, seat, w + 1))
        # Motor pilot and 4x M3 on the stator bolt circle.
        body = body.cut(_rod(fm - 1, ym, zm, P.MOTOR_PILOT_D, t + 2))
        r = P.MOTOR_BOLT_CIRCLE / 2
        for i in range(P.MOTOR_BOLT_COUNT):
            a = 2 * math.pi * i / P.MOTOR_BOLT_COUNT + math.pi / 4
            body = body.cut(_rod(fm - 1, ym + r * math.cos(a), zm + r * math.sin(a), P.M3_CLEAR, t + 2))

    # 4x M4 through the plate into the core end wall.
    for sy in (-1, 1):
        for sz in (-1, 1):
            body = body.cut(
                _rod(X0 - 1, sy * P.HIP_BLOCK_BOLT_Y, sz * P.HIP_BLOCK_BOLT_Z, P.M4_CLEAR, t_plate + 2)
            )
    return body


def pitch_envelope(side: int, abad_deg: float) -> cq.Shape:
    """Everything that turns about the pitch axis, as one cylinder, at an ab/ad angle."""
    r = P.LARGE_DRUM_RIM_R + P.HIP_SWEEP_MARGIN
    length = P.LINK_PLANE_Y - P.PITCH_DRUM_INNER_Y
    y0 = P.PITCH_DRUM_INNER_Y if side > 0 else -P.LINK_PLANE_Y
    cyl = cq.Solid.makeCylinder(
        r, length, cq.Vector(P.BODY_LENGTH / 2, y0, P.ABAD_AXIS_Z), cq.Vector(0, 1, 0)
    )
    ya, za = axis_yz(side)
    return cyl.rotate(cq.Vector(0, ya, za), cq.Vector(1, ya, za), abad_deg)


def core_sweep_clearance() -> float:
    """D9 check: closest approach of the pitch drum sweep to the core side wall."""
    hx, hy, hz = P.CHASSIS_CORE_LENGTH / 2, P.CHASSIS_CORE_WIDTH / 2, P.BODY_HEIGHT / 2
    th = np.radians(np.linspace(-P.ABAD_RANGE_DEG, P.ABAD_RANGE_DEG, 61))[:, None, None]
    rr = np.linspace(0, P.LARGE_DRUM_RIM_R, 15)[None, :, None]
    ph = np.radians(np.arange(0, 360, 5))[None, None, :]
    x = P.BODY_LENGTH / 2 + rr * np.cos(ph) + 0 * th
    dy = P.PITCH_DRUM_INNER_Y - P.ABAD_AXIS_Y
    dz = rr * np.sin(ph)
    y = P.ABAD_AXIS_Y + dy * np.cos(th) - dz * np.sin(th)
    z = P.ABAD_AXIS_Z + dy * np.sin(th) + dz * np.cos(th)
    over = (x <= hx) & (np.abs(z) <= hz)
    return float(y[over].min()) - hy


def design_checks(block: cq.Workplane) -> dict[str, bool]:
    s = block.val()
    bb = s.BoundingBox()
    fm, t = P.ABAD_MOTOR_FACE_X, P.ABAD_MOTOR_PLATE_T
    worst = 0.0
    for side in (1, -1):
        for deg in np.linspace(-P.ABAD_RANGE_DEG, P.ABAD_RANGE_DEG, 13):
            worst = max(worst, s.intersect(pitch_envelope(side, float(deg))).Volume())
    motors = []
    for side in (1, -1):
        ym, zm = motor_yz(side)
        motors.append(cq.Solid.makeCylinder(
            P.MOTOR_DIA / 2, P.MOTOR_HEIGHT, cq.Vector(fm - P.MOTOR_HEIGHT, ym, zm), cq.Vector(1, 0, 0)
        ))
    ym, zm = motor_yz(1)
    checks = {
        "pitch drum envelope clear at every ab/ad angle": worst < TOL_MM3,
        "motor bodies clear the hip block": all(s.intersect(m).Volume() < TOL_MM3 for m in motors),
        "motor bodies below the core": zm + P.MOTOR_DIA / 2 <= -P.BODY_HEIGHT / 2 - 2.0,
        "left and right motors >= 5 mm apart": 2 * abs(ym) - P.MOTOR_DIA >= 5.0,
        "small drum flange clears large drum rim":
            P.CAPSTAN_CENTRE_DIST - P.LARGE_DRUM_RIM_R - P.SMALL_DRUM_FLANGE_D / 2 >= 0.5,
        "motor shaft reaches through the small drum hub":
            P.MOTOR_SHAFT_LEN >= t + P.ABAD_DRUM_GAP + P.SMALL_DRUM_HUB_LEN,
        "boss inside the ab/ad envelope, drums outside it":
            P.ABAD_BOSS_R < P.ABAD_ENVELOPE_R < P.PITCH_DRUM_INNER_Y - P.ABAD_AXIS_Y
            and P.PITCH_DRUM_INNER_Y >= P.PITCH_DRUM_MIN_Y,
        "hip block behind the ab/ad drum plane": bb.xmax <= P.ABAD_DRUM_X0 - 0.5,
        "pitch drum sweep to core side >= minimum": core_sweep_clearance() >= P.HIP_SWEEP_CLEARANCE_MIN,
    }
    for name, other in (("front core half", core_half(front=True)), ("ToF bracket", tof_mount()),
                        ("camera bracket", cam_mount())):
        checks[f"hip block clear of the {name}"] = s.intersect(other.val()).Volume() < TOL_MM3
    return checks


PART_QTY = {"hip_block": 2}


def parts() -> dict[str, cq.Workplane]:
    return {"hip_block": hip_block()}


if __name__ == "__main__":
    failures = []
    block = hip_block()
    s = block.val()
    bb = s.BoundingBox()
    if not (s.isValid() and s.Volume() > 0 and fits_bed(bb)):
        failures.append("hip_block")
    print(
        f"hip_block: valid={s.isValid()} vol={s.Volume():.0f} mm3 bbox={bb.xlen:.1f}x{bb.ylen:.1f}x{bb.zlen:.1f} "
        f"x=[{bb.xmin:.1f},{bb.xmax:.1f}] z=[{bb.zmin:.1f},{bb.zmax:.1f}] bed={fits_bed(bb)} qty={PART_QTY['hip_block']}"
    )
    ym, zm = motor_yz(1)
    print(f"ab/ad axis y=+/-{P.ABAD_AXIS_Y:.1f}, pitch drum inner face y={P.PITCH_DRUM_INNER_Y:.1f}, "
          f"capstan centre distance {P.CAPSTAN_CENTRE_DIST:.2f} mm")
    print(f"ab/ad motor axis (y, z) = (+/-{abs(ym):.1f}, {zm:.1f}), mount face x={P.ABAD_MOTOR_FACE_X:.2f}, "
          f"ab/ad rope plane x={P.ABAD_ROPE_PLANE_X:.2f}")
    print(f"pitch drum sweep clearance to core side: {core_sweep_clearance():.1f} mm "
          f"(min {P.HIP_SWEEP_CLEARANCE_MIN:.0f})")
    for check, ok in design_checks(block).items():
        print(f"check {check}: {ok}")
        if not ok:
            failures.append(check)
    if failures:
        print("FAILED:", ", ".join(failures))
        sys.exit(1)
