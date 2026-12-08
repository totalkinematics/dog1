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

    # Central spine from the end plate to the foremost ab/ad motor plate, reinforced with a tapered
    # dorsal rib, lateral root gussets to the end plate/arms, a lower right-side longitudinal keel,
    # and monolithic cross-tied portal shear walls connecting both 693 housings and both motor plates
    # into a closed box frame (Audit 2026-12-07, DOG1-CAD-BOM-DOCS-3, NEON-R3-3, CARBON-R3-2).
    st = {side: drive_stations(side) for side in SIDES}
    spine_x1 = max(max(v["plate"]) for v in st.values())
    body = body.union(
        _box(X0, spine_x1, -P.HIP_SPINE_HALF_W, P.HIP_SPINE_HALF_W, P.HIP_SPINE_Z0, P.HIP_SPINE_Z1)
    )
    body = body.union(_box(X0, P.HIP_DORSAL_X1, -P.HIP_SPINE_HALF_W, P.HIP_SPINE_HALF_W,
                           P.HIP_SPINE_Z1 - 1.0, P.HIP_DORSAL_Z1))
    dorsal_ramp = (
        cq.Workplane("XZ")
        .polyline([(P.HIP_DORSAL_X1, P.HIP_SPINE_Z1 - 1.0), (P.HIP_DORSAL_RAMP_X1, P.HIP_SPINE_Z1 - 1.0),
                   (P.HIP_DORSAL_RAMP_X1, P.HIP_SPINE_Z1), (P.HIP_DORSAL_X1, P.HIP_DORSAL_Z1)])
        .close().extrude(P.HIP_SPINE_HALF_W, both=True)
    )
    body = body.union(dorsal_ramp)
    for sgn in (-1, 1):
        lat_pts = [
            (X0, sgn * 12.0), (212.0, sgn * 12.0),
            (212.0, sgn * 26.5 if sgn < 0 else sgn * 20.0),
            (194.0, sgn * 32.0), (176.0, sgn * (hw - 2.0)), (X0, sgn * (hw - 2.0)),
        ]
        body = body.union(
            cq.Workplane("XY").workplane(offset=P.HIP_SPINE_Z0)
            .polyline(lat_pts).close().extrude(P.HIP_SPINE_Z1 - P.HIP_SPINE_Z0)
        )
    keel_pts = [
        (X0, -25.5), (211.0, -25.5), (st[-1]["back"], -18.5), (st[-1]["brg0"], -18.5),
        (st[-1]["brg0"], -14.0), (206.0, -17.5), (X0, -17.5),
    ]
    body = body.union(
        cq.Workplane("XY").workplane(offset=P.HIP_KEEL_Z0)
        .polyline(keel_pts).close().extrude(P.HIP_SPINE_Z0 + 1.0 - P.HIP_KEEL_Z0)
    )
    # Cross-tied portal shear walls: Left 693 <-> Right motor plate (+Y) and Right 693 <-> Left motor plate (-Y).
    w_in, w_out = P.HIP_PORTAL_WALL_Y_IN, P.HIP_SPINE_HALF_W
    body = body.union(_box(st[1]["brg0"], max(st[-1]["plate"]), w_in, w_out, P.HIP_PORTAL_WALL_Z0, P.HIP_SPINE_Z0 + 1.0))
    body = body.union(_box(st[1]["brg0"], st[1]["back"], w_in, P.HIP_PORTAL_COLLAR_Y_OUT,
                           P.HIP_PORTAL_COLLAR_Z0, P.HIP_SPINE_Z0 + 1.0))
    body = body.union(_box(min(st[1]["plate"]), st[-1]["brg0"], -w_out, -w_in, P.HIP_PORTAL_WALL_Z0, P.HIP_SPINE_Z0 + 1.0))
    body = body.union(_box(st[-1]["back"], st[-1]["brg0"], -P.HIP_PORTAL_COLLAR_Y_OUT, -w_in,
                           P.HIP_PORTAL_COLLAR_Z0, P.HIP_SPINE_Z0 + 1.0))

    # Motor plates, reinforced webs seated 100% under the spine (zero overhang), struts and 693 housings.
    r_strut_out = P.OUTBOARD_STRUT_R1 + P.HIP_OUTBOARD_STRUT_EXTRA_D
    for side, v in st.items():
        ym, zm = v["motor_y"], v["motor_z"]
        p0, p1 = sorted(v["plate"])
        s = v["facing"]
        gx0, gx1 = (p0, p1 + P.ABAD_PLATE_GUSSET_T) if s < 0 else (p0 - P.ABAD_PLATE_GUSSET_T, p1)
        gy0, gy1 = (-P.ABAD_PLATE_WEB_Y_IN, P.HIP_SPINE_HALF_W) if side > 0 else (-P.HIP_SPINE_HALF_W, P.ABAD_PLATE_WEB_Y_IN)
        body = body.union(_xcyl(p0, p1, ym, zm, P.ABAD_MOTOR_PLATE_D / 2))
        body = body.union(_box(gx0, gx1, gy0, gy1, P.ABAD_PLATE_WEB_Z0, P.HIP_SPINE_Z0 + 1.0))
        # Center gusset rib between the two upper M3 washers, clamped inside |y| <= HIP_SPINE_HALF_W (zero overhang).
        ry0 = max(-P.HIP_SPINE_HALF_W, ym - 3.5)
        ry1 = min(P.HIP_SPINE_HALF_W, ym + 3.5)
        body = body.union(_box(gx0, gx1, ry0, ry1, -47.5, P.HIP_SPINE_Z0 + 1.0))
        body = body.union(_strut_box(side, v, (p0 + p1) / 2, v["back"], P.OUTBOARD_STRUT_R0, r_strut_out))
        body = body.union(_xcyl(v["brg0"], v["back"], ym, zm, P.OUTBOARD_HOUSING_R))
        body = body.union(_strut_box(side, v, v["brg0"], v["back"], 0.0, r_strut_out))

    # 6801 seats at both boss ends with a 1 mm shoulder bore between them.
    od, w = P.BEARING_6801[1], P.BEARING_6801[2]
    seat = od - 2 * P.PRESS_FIT
    for side in SIDES:
        ya, za = axis_yz(side)
        body = body.cut(_xcyl(X0 - 1, X0 + P.ABAD_BOSS_L + 1, ya, za, (od - 2.0) / 2))
        body = body.cut(_xcyl(X0 - 1, X0 + w, ya, za, seat / 2))
        body = body.cut(_xcyl(X0 + P.ABAD_BOSS_L - w, X0 + P.ABAD_BOSS_L + 1, ya, za, seat / 2))

    # Motor pilot and 4x M3 (heads on the drum side, clear of the strut) + straight coaxial 6.0 mm socket-head/hex-key
    # access corridors through obstructing portal walls, -Y keel, opposite plate and end plate (NEON-R4-2); 693 seat.
    seat693 = P.BEARING_693[1] - 2 * P.PRESS_FIT
    r_key_corridor = P.M3_HEAD_D / 2 + 0.25
    for side, v in st.items():
        ym, zm = v["motor_y"], v["motor_z"]
        p0, p1 = sorted(v["plate"])
        s = v["facing"]
        df = v["plate_inner_x"]
        opp = st[-side]
        opp_p0, opp_p1 = sorted(opp["plate"])
        body = body.cut(_xcyl(p0 - 1, p1 + 1, ym, zm, P.MOTOR_PILOT_D / 2))
        r = P.MOTOR_BOLT_CIRCLE / 2
        for i in range(P.MOTOR_BOLT_COUNT):
            a = 2 * math.pi * i / P.MOTOR_BOLT_COUNT + math.pi / 4
            by, bz = ym + r * math.cos(a), zm + r * math.sin(a)
            body = body.cut(_xcyl(p0 - 1, p1 + 1, by, bz, P.M3_CLEAR / 2))
            body = body.cut(_xcyl(df - s * 0.1, df - s * 100.0, by, bz, r_key_corridor))
            # Clean rim breakout across the opposite motor plate so no 0.06 mm perimeter sliver forms.
            if math.hypot(by - opp["motor_y"], bz - opp["motor_z"]) < P.ABAD_MOTOR_PLATE_D / 2 + r_key_corridor:
                body = body.cut(_xcyl(opp_p0 - 0.5, opp_p1 + 0.5, by, bz, r_key_corridor + 0.25))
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
    # Include the reinforced dorsal spine & taper ramp top edge in the ToF FOV check.
    for x in np.linspace(X0, P.HIP_DORSAL_RAMP_X1, 21):
        z_top = (P.HIP_DORSAL_Z1 if x <= P.HIP_DORSAL_X1 else
                 P.HIP_DORSAL_Z1 + (P.HIP_SPINE_Z1 - P.HIP_DORSAL_Z1)
                 * (x - P.HIP_DORSAL_X1) / (P.HIP_DORSAL_RAMP_X1 - P.HIP_DORSAL_X1))
        for y in np.linspace(-P.HIP_SPINE_HALF_W, P.HIP_SPINE_HALF_W, 9):
            pts.append((float(x), float(y), float(z_top)))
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
    m3_washer_ok = True
    m3_key_ok = True
    for side, v in st.items():
        ym, zm, sf, df = v["motor_y"], v["motor_z"], v["facing"], v["plate_inner_x"]
        r_bc = P.MOTOR_BOLT_CIRCLE / 2
        for i in range(P.MOTOR_BOLT_COUNT):
            a = 2 * math.pi * i / P.MOTOR_BOLT_COUNT + math.pi / 4
            by, bz = ym + r_bc * math.cos(a), zm + r_bc * math.sin(a)
            wc = _xcyl(df - sf * 0.1, df - sf * 4.1, by, bz, P.TENSIONER_WASHER_D / 2 + 1.5)
            if not clear(wc):
                m3_washer_ok = False
            kc = _xcyl(df - sf * 0.1, df - sf * 100.0, by, bz, P.M3_HEAD_D / 2 + 0.25)
            if not clear(kc):
                m3_key_ok = False
    m4_washer_ok = True
    for sy in (-1, 1):
        for sz in (-1, 1):
            wc = _xcyl(X0 + P.HIP_BLOCK_PLATE_T + 0.1, X0 + P.HIP_BLOCK_PLATE_T + 10.0,
                       sy * P.HIP_BLOCK_BOLT_Y, sz * P.HIP_BLOCK_BOLT_Z, P.M4_WASHER_D / 2 + 1.0)
            if not clear(wc):
                m4_washer_ok = False
    checks["hip block clears all 8 ab/ad motor M3 washers by >= 1.5 mm"] = m3_washer_ok
    checks["hip block clears all 8 ab/ad motor M3 head/hex-key axial corridors"] = m3_key_ok
    checks["hip block clears all 4 end-plate M4 washers"] = m4_washer_ok
    return checks


def hip_block_fea_metrics(wp: cq.Workplane | None = None, voxel_mm: float = 2.0) -> dict[str, float]:
    """Exact-volume 3D Wilson Q6 solid linear-elasticity FEA of hip_block_front (Council R3 NEON-R3-3, CARBON-R3-2):
    - Exact centre-inside ray-parity voxelizer (asserted within 4% of CAD volume, 0 odd ray columns).
    - Pad-only fixed 693 outboard stiffness & GP von Mises stress on both left (+1) and right (-1) drives.
    - End-plate-fixed (x <= HIP_BLOCK_X0 + 0.5, plain PETG E = 2100 MPa, zero Al stator credit, plus 0.75x
      4-perimeter/40%-infill printed E_eff = 1575 MPa) under BOTH static pinned 693+plate split AND conservative
      100% motor-plate cantilever upper bound across simultaneous preload, single-side roping, D52 working,
      and asymmetric/simultaneous D50 hard landings (345/32.3 N)."""
    import scipy.sparse as sp
    import scipy.sparse.linalg as spla

    from cad.build_carrier import _hex8_q6_element, _vmises, _voxelize_solid_exact

    sol = (hip_block_front() if wp is None else wp).val()
    bb = sol.BoundingBox()
    roi = (bb.xmin - 2.0, bb.xmax + 2.0, bb.ymin - 2.0, bb.ymax + 2.0, bb.zmin - 2.0, bb.zmax + 2.0)
    cad_vol = float(sol.Volume())
    idx_all, el_xyz, origin, vox_vol, odd_cols = _voxelize_solid_exact(sol, roi, voxel_mm, y_align=0.0)
    vol_ratio = vox_vol / cad_vol
    if odd_cols != 0:
        raise ValueError(f"non-watertight ray parity in hip FEA voxelizer: odd_cols={odd_cols}")
    if abs(vol_ratio - 1.0) > 0.05:
        raise ValueError(f"hip FEA voxel volume {vox_vol:.0f} diverges from CAD {cad_vol:.0f} (ratio={vol_ratio:.3f})")

    offs = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]])
    uniq_ijk, inv = np.unique((idx_all[:, None, :] + offs[None, :, :]).reshape(-1, 3), axis=0, return_inverse=True)
    el_nodes = inv.reshape(-1, 8)
    ne, nn = len(idx_all), len(uniq_ijk)
    node_xyz = origin + uniq_ijk * voxel_mm

    e_petg = 2100.0
    printed_e_factor = 0.75
    ke, _db0, db_gps = _hex8_q6_element(voxel_mm, e_mod=e_petg, nu=0.35)
    edofs = np.empty((ne, 24), dtype=np.int32)
    for a in range(8):
        edofs[:, 3 * a] = 3 * el_nodes[:, a]
        edofs[:, 3 * a + 1] = 3 * el_nodes[:, a] + 1
        edofs[:, 3 * a + 2] = 3 * el_nodes[:, a] + 2
    kmat = sp.coo_matrix(
        (np.tile(ke.ravel(), ne), (np.repeat(edofs, 24, axis=1).ravel(), np.tile(edofs, (1, 24)).ravel())),
        shape=(3 * nn, 3 * nn),
    ).tocsc()

    fix_end = np.where(node_xyz[:, 0] <= X0 + 0.5)[0]
    th = math.radians(P.CAPSTAN_TANGENT_DEG)
    s_th, c_th = math.sin(th), math.cos(th)
    r_cap = P.CAPSTAN_CENTRE_DIST
    st_d = {side: drive_stations(side) for side in SIDES}
    nodes = {}
    for side, v in st_d.items():
        ym, zm = v["motor_y"], v["motor_z"]
        p0, p1 = sorted(v["plate"])
        b0, b1 = sorted((v["brg0"], v["back"]))
        d_yz = np.hypot(node_xyz[:, 1] - ym, node_xyz[:, 2] - zm)
        l_n = np.where((d_yz <= P.OUTBOARD_HOUSING_R + 1.0) & (node_xyz[:, 0] >= b0 - 1.0) & (node_xyz[:, 0] <= b1 + 1.0))[0]
        p_n = np.where((d_yz <= P.MOTOR_BOLT_CIRCLE / 2 + 3.5) & (node_xyz[:, 0] >= p0 - 0.5) & (node_xyz[:, 0] <= p1 + 0.5))[0]
        ya, za = axis_yz(side)
        dy, dz = ya - ym, za - zm
        ln_yz = math.hypot(dy, dz)
        e1 = np.array([dy / ln_yz, dz / ln_yz])
        e2 = np.array([-e1[1], e1[0]])
        x_mot = 0.5 * (p0 + p1)
        x_brg = 0.5 * (v["brg0"] + v["brg1"])
        frac_b = (v["rope_x"] - x_mot) / (x_brg - x_mot)
        nodes[side] = (l_n, p_n, e1, e2, frac_b, ym, zm, b0, b1, p0, p1)

    out: dict[str, float] = {
        "vox_vol_ratio": vol_ratio,
        "odd_ray_cols": float(odd_cols),
        "voxel_mm": voxel_mm,
        "elements": float(ne),
    }

    # 1. Pad-only fixed 693 stiffness & GP von Mises stress on both Left (+1) and Right (-1).
    for side, tag in ((1, "left"), (-1, "right")):
        l_n, p_n, e1, e2, _fb, ym, zm, b0, b1, p0, p1 = nodes[side]
        fd = np.concatenate([3 * p_n, 3 * p_n + 1, 3 * p_n + 2])
        fr = np.setdiff1d(np.arange(3 * nn), fd)
        fp = np.zeros((3 * nn, 2))
        for jj, e in enumerate((e1, e2)):
            fp[3 * l_n + 1, jj] = e[0] / len(l_n)
            fp[3 * l_n + 2, jj] = e[1] / len(l_n)
        up = np.zeros((3 * nn, 2))
        up[fr] = spla.splu(kmat[fr][:, fr].tocsc()).solve(fp[fr])
        uy, uz = up[3 * l_n + 1].mean(0), up[3 * l_n + 2].mean(0)
        cm = np.array([[uy[jj] * e[0] + uz[jj] * e[1] for jj in range(2)] for e in (e1, e2)])
        de_yz = np.hypot(el_xyz[:, 1] - ym, el_xyz[:, 2] - zm)
        away = (
            ((de_yz > P.OUTBOARD_HOUSING_R + 3.0) | (el_xyz[:, 0] < b0 - 2.0) | (el_xyz[:, 0] > b1 + 2.0))
            & ~((de_yz <= P.MOTOR_BOLT_CIRCLE / 2 + 5.0) & (el_xyz[:, 0] >= p0 - 2.5) & (el_xyz[:, 0] <= p1 + 2.5))
        )
        sgp = [[up[edofs, jj] @ dbg.T for dbg in db_gps] for jj in range(2)]

        def _ev(a: float, b: float):
            d = np.array([a, b]) / math.hypot(a, b)
            kd = 1.0 / float(d @ cm @ d)
            vmg = np.max([_vmises(a * sgp[0][g] + b * sgp[1][g]) for g in range(8)], axis=0)
            return kd, float(vmg[away].max()), float(np.percentile(vmg[away], 99.5))

        pre = _ev(200.0 * s_th, 0.0)
        wrk = [_ev(200.0 * s_th, sg * (167.7 - 32.3) * c_th) for sg in (1.0, -1.0)]
        lnd = (
            [_ev((345.0 + 32.3) * s_th, sg * (345.0 - 32.3) * c_th) for sg in (1.0, -1.0)]
            + [_ev(345.0 * s_th, sg * 345.0 * c_th) for sg in (1.0, -1.0)]
        )
        kmin = min(r[0] for r in [pre] + wrk + lnd)
        out[f"pad_{tag}_k_u_n_per_mm"] = 1.0 / float(cm[0, 0])
        out[f"pad_{tag}_k_v_n_per_mm"] = 1.0 / float(cm[1, 1])
        out[f"pad_{tag}_k_dir_min_n_per_mm"] = kmin
        out[f"pad_{tag}_k_printed_dir_min_n_per_mm"] = printed_e_factor * kmin
        out[f"pad_{tag}_stress_preload_gp_mpa"] = pre[1]
        out[f"pad_{tag}_stress_working_gp_mpa"] = max(r[1] for r in wrk)
        out[f"pad_{tag}_stress_landing_gp_mpa"] = max(r[1] for r in lnd)
        out[f"pad_{tag}_stress_landing_p995_gp_mpa"] = max(r[2] for r in lnd)

    # 2. End-plate-fixed FBD: single LU factorization solving BOTH pinned (cols 0..3) and cantilever (cols 4..7).
    fd_end = np.concatenate([3 * fix_end, 3 * fix_end + 1, 3 * fix_end + 2])
    fr_end = np.setdiff1d(np.arange(3 * nn), fd_end)
    f_all = np.zeros((3 * nn, 8))
    for idx_s, side in enumerate(SIDES):
        l_n, p_n, e1, e2, frac_b, ym, zm, _b0, _b1, p0, p1 = nodes[side]
        frac_m = 1.0 - frac_b
        dx_arm = st_d[side]["rope_x"] - 0.5 * (p0 + p1)
        ry, rz = node_xyz[p_n, 1] - ym, node_xyz[p_n, 2] - zm
        for j2, e in enumerate((e1, e2)):
            c_pin = 2 * idx_s + j2
            f_all[3 * l_n + 1, c_pin] = e[0] * frac_b / len(l_n)
            f_all[3 * l_n + 2, c_pin] = e[1] * frac_b / len(l_n)
            f_all[3 * p_n + 1, c_pin] = e[0] * frac_m / len(p_n)
            f_all[3 * p_n + 2, c_pin] = e[1] * frac_m / len(p_n)
            c_cnt = 4 + 2 * idx_s + j2
            f_all[3 * p_n + 1, c_cnt] = e[0] / len(p_n)
            f_all[3 * p_n + 2, c_cnt] = e[1] / len(p_n)
            re = ry * e[0] + rz * e[1]
            re_c = re - re.mean()
            f_all[3 * p_n, c_cnt] = -dx_arm * re_c / float((re_c ** 2).sum())

    u_all = np.zeros((3 * nn, 8))
    u_all[fr_end] = spla.splu(kmat[fr_end][:, fr_end].tocsc()).solve(f_all[fr_end])
    u_pin, u_cnt = u_all[:, :4], u_all[:, 4:]
    sgp_pin = [[u_pin[edofs, jj] @ dbg.T for dbg in db_gps] for jj in range(4)]
    sgp_cnt = [[u_cnt[edofs, jj] @ dbg.T for dbg in db_gps] for jj in range(4)]

    away_pin = el_xyz[:, 0] > X0 + 3.0
    away_cnt = el_xyz[:, 0] > X0 + 3.0
    for side in SIDES:
        _l, _p, _e1, _e2, _fb, ym, zm, b0, b1, p0, p1 = nodes[side]
        de_yz = np.hypot(el_xyz[:, 1] - ym, el_xyz[:, 2] - zm)
        away_pin &= (de_yz > P.OUTBOARD_HOUSING_R + 3.0) | (el_xyz[:, 0] < b0 - 2.0) | (el_xyz[:, 0] > b1 + 2.0)
        away_cnt &= ~((de_yz <= P.MOTOR_BOLT_CIRCLE / 2 + 4.0) & (el_xyz[:, 0] >= p0 - 2.0) & (el_xyz[:, 0] <= p1 + 2.0))

    pre_vecs = [
        [200.0 * s_th, 0.0, 200.0 * s_th, 0.0],
        [200.0 * s_th, 0.0, 0.0, 0.0],
        [0.0, 0.0, 200.0 * s_th, 0.0],
    ]
    land_vecs = [
        [200.0 * s_th, 0.0, 377.3 * s_th, -312.7 * c_th],
        [200.0 * s_th, 0.0, 377.3 * s_th, +312.7 * c_th],
        [377.3 * s_th, -312.7 * c_th, 200.0 * s_th, 0.0],
        [377.3 * s_th, +312.7 * c_th, 200.0 * s_th, 0.0],
        [377.3 * s_th, -312.7 * c_th, 377.3 * s_th, -312.7 * c_th],
        [377.3 * s_th, +312.7 * c_th, 377.3 * s_th, +312.7 * c_th],
        [377.3 * s_th, -312.7 * c_th, 377.3 * s_th, +312.7 * c_th],
        [377.3 * s_th, +312.7 * c_th, 377.3 * s_th, -312.7 * c_th],
    ]

    def _pin_gap_loss(u: np.ndarray) -> float:
        worst = 0.0
        for side in SIDES:
            l_n, p_n, e1, e2, frac_b, *_ = nodes[side]
            dm1 = float(u[3 * p_n + 1].mean() * e1[0] + u[3 * p_n + 2].mean() * e1[1])
            db1 = float(u[3 * l_n + 1].mean() * e1[0] + u[3 * l_n + 2].mean() * e1[1])
            dm2 = float(u[3 * p_n + 1].mean() * e2[0] + u[3 * p_n + 2].mean() * e2[1])
            db2 = float(u[3 * l_n + 1].mean() * e2[0] + u[3 * l_n + 2].mean() * e2[1])
            du = dm1 + frac_b * (db1 - dm1)
            dv = dm2 + frac_b * (db2 - dm2)
            worst = max(worst, r_cap - math.hypot(r_cap - du, dv))
        return worst

    def _cnt_gap_loss(u: np.ndarray) -> float:
        worst = 0.0
        for side in SIDES:
            _l, p_n, e1, e2, _fb, ym, zm, _b0, _b1, p0, p1 = nodes[side]
            dx_arm = st_d[side]["rope_x"] - 0.5 * (p0 + p1)
            ry, rz = node_xyz[p_n, 1] - ym, node_xyz[p_n, 2] - zm
            du0 = float(u[3 * p_n + 1].mean() * e1[0] + u[3 * p_n + 2].mean() * e1[1])
            dv0 = float(u[3 * p_n + 1].mean() * e2[0] + u[3 * p_n + 2].mean() * e2[1])
            tilt1 = -float(np.polyfit(ry * e1[0] + rz * e1[1], u[3 * p_n], 1)[0])
            tilt2 = -float(np.polyfit(ry * e2[0] + rz * e2[1], u[3 * p_n], 1)[0])
            du = du0 + tilt1 * dx_arm
            dv = dv0 + tilt2 * dx_arm
            worst = max(worst, r_cap - math.hypot(r_cap - du, dv))
        return worst

    pin_pre_gl = max(_pin_gap_loss(u_pin @ np.array(w)) for w in pre_vecs)
    pin_lnd_gl = max(_pin_gap_loss(u_pin @ np.array(w)) for w in land_vecs)
    cnt_pre_gl = max(_cnt_gap_loss(u_cnt @ np.array(w)) for w in pre_vecs)
    cnt_lnd_gl = max(_cnt_gap_loss(u_cnt @ np.array(w)) for w in land_vecs)

    def _max_vm(sgp_list, away_mask, vecs):
        mx, p995 = 0.0, 0.0
        for w in vecs:
            vm = np.max([_vmises(sum(w[jj] * sgp_list[jj][g] for jj in range(4))) for g in range(8)], axis=0)
            mx = max(mx, float(vm[away_mask].max()))
            p995 = max(p995, float(np.percentile(vm[away_mask], 99.5)))
        return mx, p995

    pin_pre_vm, _ = _max_vm(sgp_pin, away_pin, pre_vecs)
    pin_lnd_vm, pin_lnd_p995 = _max_vm(sgp_pin, away_pin, land_vecs)
    cnt_pre_vm, _ = _max_vm(sgp_cnt, away_cnt, pre_vecs)
    cnt_lnd_vm, cnt_lnd_p995 = _max_vm(sgp_cnt, away_cnt, land_vecs)

    # 3. Realistic 4x M4 bolt-washer pad boundary conditions (NEON-R4-5):
    #    (a) 4x M4 washer pads fixed (r <= 7.0 mm at (+/-38, +/-40), x <= X0 + 0.5) + frictionless back-face X-bearing
    #        (u_x = 0 across x <= X0 + 0.5, capturing physical end-plate seating against the core end wall);
    #    (b) 4x M4 washer pads ONLY (worst-case prying upper bound without back-face X-bearing).
    bolt_mask = np.zeros(nn, dtype=bool)
    for sy in (-1, 1):
        for sz in (-1, 1):
            bolt_mask |= (
                (node_xyz[:, 0] <= X0 + 0.5)
                & (np.hypot(node_xyz[:, 1] - sy * P.HIP_BLOCK_BOLT_Y, node_xyz[:, 2] - sz * P.HIP_BLOCK_BOLT_Z) <= 7.0)
            )
    fix_bolts = np.where(bolt_mask)[0]

    def _solve_bc(fd_dofs: np.ndarray) -> tuple[float, float, float, float, float, float]:
        fr_bc = np.setdiff1d(np.arange(3 * nn), np.unique(fd_dofs))
        u_bc = np.zeros((3 * nn, 8))
        u_bc[fr_bc] = spla.splu(kmat[fr_bc][:, fr_bc].tocsc()).solve(f_all[fr_bc])
        up_bc, uc_bc = u_bc[:, :4], u_bc[:, 4:]
        pp = max(_pin_gap_loss(up_bc @ np.array(w)) for w in pre_vecs) / printed_e_factor
        pl = max(_pin_gap_loss(up_bc @ np.array(w)) for w in land_vecs) / printed_e_factor
        cp = max(_cnt_gap_loss(uc_bc @ np.array(w)) for w in pre_vecs) / printed_e_factor
        cl = max(_cnt_gap_loss(uc_bc @ np.array(w)) for w in land_vecs) / printed_e_factor
        sgp_p = [[up_bc[edofs, jj] @ dbg.T for dbg in db_gps] for jj in range(4)]
        sgp_c = [[uc_bc[edofs, jj] @ dbg.T for dbg in db_gps] for jj in range(4)]
        pv, _ = _max_vm(sgp_p, away_pin, land_vecs)
        cv, _ = _max_vm(sgp_c, away_cnt, land_vecs)
        return pp, pl, cp, cl, pv, cv

    bx_pp, bx_pl, bx_cp, bx_cl, bx_pvm, bx_cvm = _solve_bc(
        np.concatenate([3 * fix_end, 3 * fix_bolts, 3 * fix_bolts + 1, 3 * fix_bolts + 2])
    )
    bo_pp, bo_pl, bo_cp, bo_cl, bo_pvm, bo_cvm = _solve_bc(
        np.concatenate([3 * fix_bolts, 3 * fix_bolts + 1, 3 * fix_bolts + 2])
    )

    out.update({
        "pinned_preload_gap_loss_mm": pin_pre_gl,
        "pinned_preload_printed_gap_loss_mm": pin_pre_gl / printed_e_factor,
        "pinned_landing_gap_loss_mm": pin_lnd_gl,
        "pinned_landing_printed_gap_loss_mm": pin_lnd_gl / printed_e_factor,
        "pinned_preload_stress_gp_mpa": pin_pre_vm,
        "pinned_landing_stress_gp_mpa": pin_lnd_vm,
        "pinned_landing_stress_p995_gp_mpa": pin_lnd_p995,
        "cantilever_preload_gap_loss_mm": cnt_pre_gl,
        "cantilever_preload_printed_gap_loss_mm": cnt_pre_gl / printed_e_factor,
        "cantilever_landing_gap_loss_mm": cnt_lnd_gl,
        "cantilever_landing_printed_gap_loss_mm": cnt_lnd_gl / printed_e_factor,
        "cantilever_preload_stress_gp_mpa": cnt_pre_vm,
        "cantilever_landing_stress_gp_mpa": cnt_lnd_vm,
        "cantilever_landing_stress_p995_gp_mpa": cnt_lnd_p995,
        "bolt_x_pinned_preload_printed_gap_loss_mm": bx_pp,
        "bolt_x_pinned_landing_printed_gap_loss_mm": bx_pl,
        "bolt_x_cantilever_preload_printed_gap_loss_mm": bx_cp,
        "bolt_x_cantilever_landing_printed_gap_loss_mm": bx_cl,
        "bolt_x_pinned_landing_stress_gp_mpa": bx_pvm,
        "bolt_x_cantilever_landing_stress_gp_mpa": bx_cvm,
        "bolt_only_pinned_preload_printed_gap_loss_mm": bo_pp,
        "bolt_only_pinned_landing_printed_gap_loss_mm": bo_pl,
        "bolt_only_cantilever_preload_printed_gap_loss_mm": bo_cp,
        "bolt_only_cantilever_landing_printed_gap_loss_mm": bo_cl,
        "bolt_only_pinned_landing_stress_gp_mpa": bo_pvm,
        "bolt_only_cantilever_landing_stress_gp_mpa": bo_cvm,
    })
    return out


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
    checks_all = design_checks(front, rear)
    mh = hip_block_fea_metrics(front, voxel_mm=2.0)
    print(
        f"hip_block exact-volume 3D Q6 FEA (h={mh['voxel_mm']:.1f} mm, {int(mh['elements'])} hex, "
        f"V_vox/V_cad={mh['vox_vol_ratio']:.3f}): "
        f"693 pad k_printed L={mh['pad_left_k_printed_dir_min_n_per_mm']:.1f} R={mh['pad_right_k_printed_dir_min_n_per_mm']:.1f} N/mm; "
        f"pinned 0.75x gap_loss pre={mh['pinned_preload_printed_gap_loss_mm']:.3f} / land={mh['pinned_landing_printed_gap_loss_mm']:.3f} mm "
        f"(VM={mh['pinned_landing_stress_gp_mpa']:.1f} MPa, p99.5={mh['pinned_landing_stress_p995_gp_mpa']:.1f}); "
        f"cantilever 0.75x gap_loss pre={mh['cantilever_preload_printed_gap_loss_mm']:.3f} / land={mh['cantilever_landing_printed_gap_loss_mm']:.3f} mm "
        f"(VM={mh['cantilever_landing_stress_gp_mpa']:.1f} MPa, p99.5={mh['cantilever_landing_stress_p995_gp_mpa']:.1f}); "
        f"4x M4 bolt-pads+X-bear 0.75x pin={mh['bolt_x_pinned_landing_printed_gap_loss_mm']:.3f} / "
        f"cnt={mh['bolt_x_cantilever_landing_printed_gap_loss_mm']:.3f} mm "
        f"(bolt-pads-only pin={mh['bolt_only_pinned_landing_printed_gap_loss_mm']:.3f} / cnt={mh['bolt_only_cantilever_landing_printed_gap_loss_mm']:.3f} mm)"
    )
    fea_ok = (
        mh["odd_ray_cols"] == 0.0 and abs(mh["vox_vol_ratio"] - 1.0) <= 0.04
        and mh["pad_left_k_printed_dir_min_n_per_mm"] >= 300.0
        and mh["pad_right_k_printed_dir_min_n_per_mm"] >= 300.0
        and mh["pinned_preload_printed_gap_loss_mm"] <= 0.45
        and mh["pinned_landing_printed_gap_loss_mm"] <= 0.80 * P.CAPSTAN_RUNNING_GAP
        and mh["pinned_landing_stress_gp_mpa"] <= 30.0
        and mh["cantilever_preload_printed_gap_loss_mm"] <= 0.45
        and mh["cantilever_landing_printed_gap_loss_mm"] <= 0.80 * P.CAPSTAN_RUNNING_GAP
        and mh["cantilever_landing_stress_gp_mpa"] <= 30.0
        and mh["bolt_x_pinned_landing_printed_gap_loss_mm"] <= 0.80 * P.CAPSTAN_RUNNING_GAP
        and mh["bolt_x_cantilever_preload_printed_gap_loss_mm"] <= 0.45
        and mh["bolt_x_cantilever_landing_printed_gap_loss_mm"] <= 0.80 * P.CAPSTAN_RUNNING_GAP
        and mh["bolt_only_pinned_landing_printed_gap_loss_mm"] <= 0.80 * P.CAPSTAN_RUNNING_GAP
    )
    checks_all["hip block passes exact-volume 3D Q6 FEA (693 pads, pinned & cantilever D50 landing @ 0.75x)"] = fea_ok
    for check, ok in checks_all.items():
        print(f"check {check}: {ok}")
        if not ok:
            failures.append(check)
    if failures:
        print("FAILED:", ", ".join(failures))
        sys.exit(1)
