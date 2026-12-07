"""Hip blocks: one per core end wall (decisions D9, D10, D15, D16).

Each block carries both ab/ad bearing bosses at its end, both ab/ad motors on
plates hung from a central spine, and the 693 outboard supports of both ab/ad
small drums. Every dimension comes from cad/parameters.py. Built in the body
frame at the front end (+X); the rear block is the front block mirrored
fore-aft (D15), matching the mirrored rear carriers.

Each ab/ad shaft runs along X at y = +/-ABAD_AXIS_Y, z = ABAD_AXIS_Z, in two
6801 bearings seated at the ends of its boss. Each ab/ad motor sits
CAPSTAN_CENTRE_DIST from its axis at ABAD_DRIVE_CLOCK_DEG, on the X stations
from abad_drive(). A strut from each motor plate runs past the small drum to a
housing that holds the 693 the drum's steel dowel turns in (D14).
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
SIDES = (1, -1)
ABAD_SWEEP = np.linspace(-P.ABAD_RANGE_DEG, P.ABAD_RANGE_DEG, 13)


def _box(x0, x1, y0, y1, z0, z1) -> cq.Workplane:
    x0, x1 = sorted((x0, x1))
    y0, y1 = sorted((y0, y1))
    z0, z1 = sorted((z0, z1))
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def _xcyl(x0, x1, y, z, r) -> cq.Solid:
    """Cylinder of radius r along X between x0 and x1."""
    x0, x1 = sorted((x0, x1))
    return cq.Solid.makeCylinder(r, x1 - x0, cq.Vector(x0, y, z), cq.Vector(1, 0, 0))


def _ycyl(y0, y1, x, z, r) -> cq.Solid:
    """Cylinder of radius r along Y between y0 and y1."""
    y0, y1 = sorted((y0, y1))
    return cq.Solid.makeCylinder(r, y1 - y0, cq.Vector(x, y0, z), cq.Vector(0, 1, 0))


def axis_yz(side: int) -> tuple[float, float]:
    """Ab/ad axis position; side +1 is the left leg, -1 the right."""
    return side * P.ABAD_AXIS_Y, P.ABAD_AXIS_Z


def side_clock(side: int, clock_deg: float) -> float:
    """A left-leg clock (from +Y toward +Z) mirrored to the given side."""
    return clock_deg if side > 0 else 180.0 - clock_deg


def _swept(shape, side: int, abad_deg: float):
    ya, za = axis_yz(side)
    return shape.rotate(cq.Vector(0, ya, za), cq.Vector(1, ya, za), float(abad_deg))


def drive_stations(side: int) -> dict:
    """abad_drive() plus the small drum, 693 and housing stations along X."""
    v = dict(P.abad_drive(side))
    s = v["facing"]
    motor_end = v["plate_inner_x"] - s * P.ABAD_DRUM_GAP
    boss_end = motor_end - s * P.small_drum_length()
    brg0 = boss_end - s * P.OUTBOARD_BEARING_GAP
    brg1 = brg0 - s * P.BEARING_693[2]
    v.update(
        motor_end=motor_end, boss_end=boss_end, brg0=brg0, brg1=brg1,
        back=brg1 - s * P.OUTBOARD_HOUSING_WALL,
        plate=(v["motor_face_x"], v["plate_inner_x"]),
        motor=(v["motor_face_x"], v["motor_face_x"] + s * P.MOTOR_HEIGHT),
    )
    return v


def _strut_box(side: int, v: dict, x0: float, x1: float, r0: float, r1: float) -> cq.Workplane:
    """Box from r0 to r1 off the small drum axis along the strut clock, OUTBOARD_STRUT_W wide."""
    beta = side_clock(side, P.OUTBOARD_STRUT_CLOCK_DEG)
    x0, x1 = sorted((x0, x1))
    return (
        cq.Workplane("XY").box(x1 - x0, r1 - r0, P.OUTBOARD_STRUT_W)
        .translate(((x0 + x1) / 2, (r0 + r1) / 2, 0.0))
        .rotate((0, 0, 0), (1, 0, 0), beta)
        .translate((0.0, v["motor_y"], v["motor_z"]))
    )


def hip_block_front() -> cq.Workplane:
    hw = P.HIP_BLOCK_PLATE_HALF_W
    t_plate = P.HIP_BLOCK_PLATE_T
    body = _box(X0, X0 + t_plate, -hw, hw, P.HIP_BLOCK_PLATE_Z0, P.HIP_BLOCK_PLATE_Z1)

    # Notch around the ToF bracket flange, which bolts to the same end wall.
    nw = P.TOF_BRACKET_FLANGE_W / 2 + P.HIP_BLOCK_TOF_NOTCH_CLEAR
    nz = P.TOF_MOUNT_Z - P.TOF_BRACKET_FLANGE_H / 2 - P.HIP_BLOCK_TOF_NOTCH_CLEAR
    body = body.cut(_box(X0 - 1, X0 + t_plate + 1, -nw, nw, nz, P.HIP_BLOCK_PLATE_Z1 + 1))

    # Ab/ad bearing bosses, each on an arm from the end plate (inboard side).
    for side in SIDES:
        ya, za = axis_yz(side)
        body = body.union(_xcyl(X0, X0 + P.ABAD_BOSS_L, ya, za, P.ABAD_BOSS_R))
        body = body.union(
            _box(X0, X0 + P.ABAD_BOSS_L, side * (hw - 1), ya, za - P.HIP_ARM_H / 2, za + P.HIP_ARM_H / 2)
        )

    # Central spine from the end plate to the foremost ab/ad motor plate.
    st = {side: drive_stations(side) for side in SIDES}
    spine_x1 = max(max(v["plate"]) for v in st.values())
    body = body.union(
        _box(X0, spine_x1, -P.HIP_SPINE_HALF_W, P.HIP_SPINE_HALF_W, P.HIP_SPINE_Z0, P.HIP_SPINE_Z1)
    )

    # Motor plates, reinforced webs seated 100% under the spine (zero overhang), struts and 693 housings.
    for side, v in st.items():
        ym, zm = v["motor_y"], v["motor_z"]
        p0, p1 = sorted(v["plate"])
        s = v["facing"]
        gx0, gx1 = (p0, p1 + P.ABAD_PLATE_GUSSET_T) if s < 0 else (p0 - P.ABAD_PLATE_GUSSET_T, p1)
        gy0, gy1 = (-P.ABAD_PLATE_WEB_Y_IN, P.HIP_SPINE_HALF_W) if side > 0 else (-P.HIP_SPINE_HALF_W, P.ABAD_PLATE_WEB_Y_IN)
        body = body.union(_xcyl(p0, p1, ym, zm, P.ABAD_MOTOR_PLATE_D / 2))
        body = body.union(_box(gx0, gx1, gy0, gy1, P.ABAD_PLATE_WEB_Z0, P.HIP_SPINE_Z0 + 1.0))
        body = body.union(_strut_box(side, v, (p0 + p1) / 2, v["back"], P.OUTBOARD_STRUT_R0, P.OUTBOARD_STRUT_R1))
        body = body.union(_xcyl(v["brg0"], v["back"], ym, zm, P.OUTBOARD_HOUSING_R))
        body = body.union(_strut_box(side, v, v["brg0"], v["back"], 0.0, P.OUTBOARD_STRUT_R1))

    # 6801 seats at both boss ends with a 1 mm shoulder bore between them.
    od, w = P.BEARING_6801[1], P.BEARING_6801[2]
    seat = od - 2 * P.PRESS_FIT
    for side in SIDES:
        ya, za = axis_yz(side)
        body = body.cut(_xcyl(X0 - 1, X0 + P.ABAD_BOSS_L + 1, ya, za, (od - 2.0) / 2))
        body = body.cut(_xcyl(X0 - 1, X0 + w, ya, za, seat / 2))
        body = body.cut(_xcyl(X0 + P.ABAD_BOSS_L - w, X0 + P.ABAD_BOSS_L + 1, ya, za, seat / 2))

    # Motor pilot and 4x M3 (heads on the drum side, clear of the strut); 693 seat and shoulder.
    seat693 = P.BEARING_693[1] - 2 * P.PRESS_FIT
    for side, v in st.items():
        ym, zm = v["motor_y"], v["motor_z"]
        p0, p1 = sorted(v["plate"])
        body = body.cut(_xcyl(p0 - 1, p1 + 1, ym, zm, P.MOTOR_PILOT_D / 2))
        r = P.MOTOR_BOLT_CIRCLE / 2
        for i in range(P.MOTOR_BOLT_COUNT):
            a = 2 * math.pi * i / P.MOTOR_BOLT_COUNT + math.pi / 4
            body = body.cut(_xcyl(p0 - 1, p1 + 1, ym + r * math.cos(a), zm + r * math.sin(a), P.M3_CLEAR / 2))
        s = v["facing"]
        body = body.cut(_xcyl(v["brg0"] + s * 1.0, v["brg1"], ym, zm, seat693 / 2))
        body = body.cut(_xcyl(v["brg1"], v["back"] - s * 1.0, ym, zm, P.OUTBOARD_SHOULDER_D / 2))

    # 4x M4 through the end plate into the core end wall.
    for sy in (-1, 1):
        for sz in (-1, 1):
            body = body.cut(_xcyl(X0 - 1, X0 + t_plate + 1, sy * P.HIP_BLOCK_BOLT_Y,
                                  sz * P.HIP_BLOCK_BOLT_Z, P.M4_CLEAR / 2))
    return body


def hip_block_rear() -> cq.Workplane:
    """The front block mirrored fore-aft (D15)."""
    return hip_block_front().mirror("YZ")


# --------------------------------------------------------------------------
# Envelopes of the parts around the hip block (front end)
# --------------------------------------------------------------------------
def pitch_envelope(side: int, abad_deg: float):
    """Everything that turns about the pitch axis, as one cylinder, at an ab/ad angle."""
    r = P.LARGE_DRUM_RIM_R + P.HIP_SWEEP_MARGIN
    length = P.PITCH_STACK_Y1 - P.PITCH_DRUM_INNER_Y
    y0 = P.PITCH_DRUM_INNER_Y if side > 0 else -P.PITCH_STACK_Y1
    cyl = cq.Solid.makeCylinder(r, length, cq.Vector(P.BODY_LENGTH / 2, y0, P.ABAD_AXIS_Z), cq.Vector(0, 1, 0))
    return _swept(cyl, side, abad_deg)


def abad_rim_envelope(side: int, margin: float = P.HIP_SWEEP_MARGIN):
    """The ab/ad large drum as a full sector disc of rim radius + margin, at ab/ad 0."""
    v = P.abad_drive(side)
    ya, za = axis_yz(side)
    r = P.LARGE_DRUM_RIM_R + margin
    c = side_clock(side, P.ABAD_DRIVE_CLOCK_DEG)
    half = P.ABAD_DRUM_SECTOR_DEG / 2 + math.degrees(margin / P.LARGE_DRUM_RIM_R)
    a0, am, a1 = (math.radians(c + k * half) for k in (-1, 0, 1))
    plane = cq.Plane(origin=(v["drum_x0"] - margin, ya, za), xDir=(0, 1, 0), normal=(1, 0, 0))
    return (
        cq.Workplane(plane).moveTo(0, 0)
        .lineTo(r * math.cos(a0), r * math.sin(a0))
        .threePointArc((r * math.cos(am), r * math.sin(am)), (r * math.cos(a1), r * math.sin(a1)))
        .close()
        .extrude(P.LARGE_DRUM_RIM_THICK + 2 * margin)
        .val()
    )


def carrier_hub_envelope(side: int):
    """The carrier hub on the ab/ad shaft, from the boss end to the ab/ad drum."""
    v = P.abad_drive(side)
    ya, za = axis_yz(side)
    return _xcyl(X0 + P.ABAD_BOSS_L + 0.5, v["drum_x0"] + P.LARGE_DRUM_RIM_THICK, ya, za, P.ABAD_ENVELOPE_R)


def rope_strands(side: int, margin: float = P.ROPE_STRAND_MARGIN) -> list:
    """Ab/ad rope strands between the tangent points, from both core ends and the middle."""
    v = drive_stations(side)
    ya, za = axis_yz(side)
    c = side_clock(side, P.ABAD_DRIVE_CLOCK_DEG)
    rl, rs = P.CAPSTAN_LARGE_DRUM_D_EFF / 2, P.CAPSTAN_SMALL_DRUM_D_EFF / 2
    r = P.ROPE_DIAMETER / 2 + margin
    half_core = P.SMALL_DRUM_WRAPS * P.ROPE_GROOVE_PITCH / 2
    out = []
    for sgn in (-1, 1):
        a = math.radians(c + sgn * P.CAPSTAN_TANGENT_DEG)
        pl = cq.Vector(v["rope_x"], ya + rl * math.cos(a), za + rl * math.sin(a))
        for dx in (-half_core, 0.0, half_core):
            ps = cq.Vector(v["rope_x"] + dx, v["motor_y"] + rs * math.cos(a), v["motor_z"] + rs * math.sin(a))
            out.append(cq.Solid.makeCylinder(r, (pl - ps).Length, ps, pl - ps))
    return out


def small_drum_envelope(side: int, margin: float = P.HIP_DRIVE_CLEARANCE_MIN):
    v = drive_stations(side)
    return _xcyl(v["motor_end"], v["boss_end"], v["motor_y"], v["motor_z"], P.SMALL_DRUM_FLANGE_D / 2 + margin)


def abad_motor(side: int):
    v = drive_stations(side)
    return _xcyl(v["motor"][0], v["motor"][1], v["motor_y"], v["motor_z"], P.MOTOR_DIA / 2)


def pitch_parts(side: int) -> list:
    """Pitch motors (with plate) and small drums at ab/ad 0: (name, solid, is_motor)."""
    y_sd = P.PITCH_MOTOR_PLATE_Y1 + P.ABAD_DRUM_GAP
    out = []
    for j, ext in (("A", 0.0), ("B", P.SMALL_DRUM_B_HUB_EXT)):
        psi = math.radians(P.pitch_motor_clock_deg("front", j))
        x = P.BODY_LENGTH / 2 + P.CAPSTAN_CENTRE_DIST * math.sin(psi)
        z = P.ABAD_AXIS_Z - P.CAPSTAN_CENTRE_DIST * math.cos(psi)
        y0, y1 = P.PITCH_MOTOR_FACE_Y - P.MOTOR_HEIGHT, P.PITCH_MOTOR_PLATE_Y1
        out.append((f"pitch motor {j}", _ycyl(side * y0, side * y1, x, z, P.MOTOR_DIA / 2), True))
        y0, y1 = y_sd, y_sd + P.small_drum_length(ext)
        out.append((f"pitch small drum {j}", _ycyl(side * y0, side * y1, x, z, P.SMALL_DRUM_FLANGE_D / 2), False))
    return out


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


def tof_fov_margin_deg() -> float:
    """Angle outside the ToF cone of the spine top and the ab/ad motor surfaces, minus the half FOV."""
    o = np.array([P.TOF_MOUNT_X, P.TOF_MOUNT_Y, P.TOF_MOUNT_Z])
    p = math.radians(P.TOF_PITCH_DEG)
    ax = np.array([math.cos(p), 0.0, math.sin(p)])
    st = [drive_stations(side) for side in SIDES]
    x1 = max(max(v["plate"]) for v in st)
    pts = [(x, y, P.HIP_SPINE_Z1) for x in np.linspace(X0, x1, 25)
           for y in np.linspace(-P.HIP_SPINE_HALF_W, P.HIP_SPINE_HALF_W, 9)]
    for v in st:
        for x in np.linspace(min(v["motor"]), max(v["motor"]), 7):
            for a in np.radians(np.arange(0.0, 360.0, 10.0)):
                pts.append((x, v["motor_y"] + P.MOTOR_DIA / 2 * math.cos(a),
                            v["motor_z"] + P.MOTOR_DIA / 2 * math.sin(a)))
    d = np.array(pts) - o
    ang = np.degrees(np.arccos(np.clip(d @ ax / np.linalg.norm(d, axis=1), -1.0, 1.0)))
    return float(ang.min() - P.TOF_FOV_DEG / 2)


def abad_neck_stress_mpa() -> tuple[float, float]:
    """Analytical von Mises stress (MPa) at the ab/ad motor-plate web neck (z = HIP_SPINE_Z0)
    under 100 N rope preload and under 9.4 Nm working torque."""
    v = drive_stations(1)
    p0, p1 = sorted(v["plate"])
    neck_t = P.ABAD_MOTOR_PLATE_T + P.ABAD_PLATE_GUSSET_T
    web_w = P.HIP_SPINE_HALF_W + P.ABAD_PLATE_WEB_Y_IN
    x_mid = (p0 + (p1 + P.ABAD_PLATE_GUSSET_T)) / 2
    arm_z = P.HIP_SPINE_Z0 - v["motor_z"]
    arm_x = abs(v["rope_x"] - x_mid)
    # Bending modulus about X (for lateral rope force Fy) and Saint-Venant rectangular torsion modulus.
    sx = neck_t * (web_w ** 2) / 6.0
    b, t = max(web_w, neck_t), min(web_w, neck_t)
    # Roark's approximation for thin/medium rectangular bar in torsion: alpha = 1 / (3 + 1.8 * t / b)
    wt = b * (t ** 2) / (3.0 + 1.8 * t / b)
    # Rope resultant at 100 N preload (symmetric strands) and 9.4 Nm working torque.
    cos_half = math.sin(math.radians(P.CAPSTAN_TANGENT_DEG))
    f_rad_pre = 2.0 * 100.0 * cos_half
    d_t = P.JOINT_TORQUE_MAX / (P.CAPSTAN_LARGE_DRUM_D_EFF / 2000.0) / 2.0
    f_tan_work = 2.0 * d_t * math.cos(math.radians(P.CAPSTAN_TANGENT_DEG))
    f_res_work = math.hypot(f_rad_pre, f_tan_work)
    motor_torque_nmm = P.MOTOR_TESTED_TORQUE_NM * 1000.0
    fy_pre = f_rad_pre * abs(math.cos(math.radians(P.ABAD_DRIVE_CLOCK_DEG)))
    fy_work = f_res_work * abs(math.cos(math.radians(P.ABAD_DRIVE_CLOCK_DEG)))

    def vm(fy, m_extra):
        sigma_b = (fy * arm_z + m_extra) / sx
        tau_t = (fy * arm_x) / wt
        return math.hypot(sigma_b, math.sqrt(3.0) * tau_t)

    return vm(fy_pre, 0.0), vm(fy_work, motor_torque_nmm)


def design_checks(front: cq.Workplane, rear: cq.Workplane) -> dict[str, bool]:
    s = front.val()

    def clear(shape) -> bool:
        return s.intersect(shape).Volume() < TOL_MM3

    st = {side: drive_stations(side) for side in SIDES}
    motors = {side: abad_motor(side) for side in SIDES}
    lm, rm = sorted(st[1]["motor"]), sorted(st[-1]["motor"])
    checks = {
        "pitch drum envelope clear at every ab/ad angle":
            all(clear(pitch_envelope(side, a)) for side in SIDES for a in ABAD_SWEEP),
        "ab/ad large drums clear at every ab/ad angle":
            all(clear(_swept(abad_rim_envelope(side), side, a)) for side in SIDES for a in ABAD_SWEEP),
        "ab/ad carrier hub envelopes clear": all(clear(carrier_hub_envelope(side)) for side in SIDES),
        "ab/ad rope strands clear (1 mm margin)": all(clear(x) for side in SIDES for x in rope_strands(side)),
        "ab/ad small drums clear (1.5 mm margin)": all(clear(small_drum_envelope(side)) for side in SIDES),
        "ab/ad motor bodies clear the hip block": all(clear(m) for m in motors.values()),
        "left and right ab/ad motors do not overlap": lm[1] <= rm[0] or rm[1] <= lm[0],
    }
    pitch_ok, pitch_vs_abad = True, True
    for side in SIDES:
        for _name, solid, is_motor in pitch_parts(side):
            for a in ABAD_SWEEP:
                sw = _swept(solid, side, a)
                if not clear(sw):
                    pitch_ok = False
                if is_motor and any(sw.intersect(m).Volume() >= TOL_MM3 for m in motors.values()):
                    pitch_vs_abad = False
    checks["swept pitch motors and small drums clear the hip block"] = pitch_ok
    checks["swept pitch motors clear the ab/ad motors"] = pitch_vs_abad
    checks["small drum flange clears large drum rim"] = (
        P.CAPSTAN_CENTRE_DIST - P.LARGE_DRUM_RIM_R - P.SMALL_DRUM_FLANGE_D / 2 >= 0.5
    )
    checks["motor shaft reaches through the small drum hub"] = (
        P.MOTOR_SHAFT_LEN >= P.ABAD_MOTOR_PLATE_T + P.ABAD_DRUM_GAP + P.SMALL_DRUM_HUB_LEN
    )
    checks["boss inside the ab/ad envelope, drums outside it"] = (
        P.ABAD_BOSS_R < P.ABAD_ENVELOPE_R < P.PITCH_DRUM_INNER_Y - P.ABAD_AXIS_Y
        and P.PITCH_DRUM_INNER_Y >= P.PITCH_DRUM_MIN_Y
    )
    checks["pitch drum sweep to core side >= minimum"] = core_sweep_clearance() >= P.HIP_SWEEP_CLEARANCE_MIN
    checks["spine and ab/ad motors outside the ToF field of view (>= 2 deg)"] = tof_fov_margin_deg() >= 2.0
    for name, other in (("front core half", core_half(front=True)), ("ToF bracket", tof_mount()),
                        ("camera bracket", cam_mount())):
        o = other.val()
        checks[f"hip block clear of the {name}"] = clear(o)
        checks[f"ab/ad motors clear of the {name}"] = all(m.intersect(o).Volume() < TOL_MM3 for m in motors.values())
    r = rear.val()
    checks["rear block clear of the rear core half"] = (
        r.intersect(core_half(front=False).val()).Volume() < TOL_MM3
    )
    checks["rear block mirrors the front block"] = (
        abs(r.Volume() - s.Volume()) <= 1e-6 * s.Volume()
        and abs(r.BoundingBox().xmax + s.BoundingBox().xmin) < 1e-6
    )
    web_overhang_ok = True
    for side, v in st.items():
        p0, p1 = sorted(v["plate"])
        xm = (p0 + p1) / 2
        for y in np.linspace(-30.0, 30.0, 121):
            if s.isInside(cq.Vector(xm, float(y), P.HIP_SPINE_Z0 - 0.5)):
                if not s.isInside(cq.Vector(xm, float(y), P.HIP_SPINE_Z0 + 2.0)):
                    web_overhang_ok = False
    vm_pre, vm_work = abad_neck_stress_mpa()
    checks["ab/ad motor-plate webs seat inside the spine (zero overhang)"] = web_overhang_ok
    checks["ab/ad motor-plate web neck stress <= 25 MPa preload / 35 MPa working"] = (
        vm_pre <= 25.0 and vm_work <= 35.0
    )
    return checks


PART_QTY = {"hip_block_front": 1, "hip_block_rear": 1}


def parts() -> dict[str, cq.Workplane]:
    return {"hip_block_front": hip_block_front(), "hip_block_rear": hip_block_rear()}


if __name__ == "__main__":
    failures = []
    front, rear = hip_block_front(), hip_block_rear()
    for name, wp in (("hip_block_front", front), ("hip_block_rear", rear)):
        s = wp.val()
        bb = s.BoundingBox()
        if not (s.isValid() and s.Volume() > 0 and fits_bed(bb)):
            failures.append(name)
        print(
            f"{name}: valid={s.isValid()} vol={s.Volume():.0f} mm3 bbox={bb.xlen:.1f}x{bb.ylen:.1f}x{bb.zlen:.1f} "
            f"x=[{bb.xmin:.1f},{bb.xmax:.1f}] z=[{bb.zmin:.1f},{bb.zmax:.1f}] bed={fits_bed(bb)} qty={PART_QTY[name]}"
        )
    for side in SIDES:
        v = drive_stations(side)
        sd = sorted((v["motor_end"], v["boss_end"]))
        br = sorted((v["brg0"], v["brg1"]))
        print(
            f"{'left ' if side > 0 else 'right'} ab/ad drive: motor (y, z) = ({v['motor_y']:+.1f}, {v['motor_z']:.1f}), "
            f"motor x {min(v['motor']):.2f}-{max(v['motor']):.2f}, plate x {min(v['plate']):.2f}-{max(v['plate']):.2f}, "
            f"small drum x {sd[0]:.2f}-{sd[1]:.2f}, 693 x {br[0]:.2f}-{br[1]:.2f}, housing back x {v['back']:.2f}"
        )
    s = front.val()
    gaps = {
        "rope strand surfaces": min(s.distance(x) for side in SIDES for x in rope_strands(side, 0.0)),
        "small drum flanges": min(s.distance(small_drum_envelope(side, 0.0)) for side in SIDES),
        "ab/ad large drums (ab/ad -30/0/+30)": min(
            s.distance(_swept(abad_rim_envelope(side, 0.0), side, a)) for side in SIDES for a in (-30.0, 0.0, 30.0)
        ),
    }
    for k, g in gaps.items():
        print(f"hip block to {k}: {g:.2f} mm")
    print(f"pitch drum sweep clearance to core side: {core_sweep_clearance():.1f} mm (min {P.HIP_SWEEP_CLEARANCE_MIN:.0f})")
    print(f"ToF field of view margin: {tof_fov_margin_deg():.1f} deg")
    for check, ok in design_checks(front, rear).items():
        print(f"check {check}: {ok}")
        if not ok:
            failures.append(check)
    if failures:
        print("FAILED:", ", ".join(failures))
        sys.exit(1)
