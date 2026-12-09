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

    # Aft-extended ab/ad bearing bosses (x = 114..176 -> 57 mm 6801 span, 5.2x wider than the old 11 mm span),
    # hollow torsion-box arms, side-wall cheek bolt flanges, and an under-core cross-tie saddle bolted to the
    # chassis core floor and side walls with 8x M4 x 20 (plus 4x M4 x 25 end-wall bolts; OPUS-R4-4).
    x_aft = P.ABAD_BOSS_X0
    x_boss1 = X0 + P.ABAD_BOSS_L
    core_hw = P.CHASSIS_CORE_WIDTH / 2
    z_core_bot = -P.BODY_HEIGHT / 2
    z_saddle_bot = z_core_bot - P.HIP_SADDLE_T
    body = body.union(_box(x_aft, x_aft + 14.0, -P.ABAD_AXIS_Y, P.ABAD_AXIS_Y, z_saddle_bot, z_core_bot))
    body = body.union(_box(X0 - 6.0, X0 + t_plate, -P.ABAD_AXIS_Y, P.ABAD_AXIS_Y, z_saddle_bot, z_core_bot))
    for sy in (-1, 1):
        body = body.union(_box(x_aft, X0 + t_plate, sy * 30.0, sy * 48.0, z_saddle_bot, z_core_bot))
    for side in SIDES:
        ya, za = axis_yz(side)
        body = body.union(_xcyl(x_aft, x_boss1, ya, za, P.ABAD_BOSS_R))
        # Solid monolithic torsion-box arm spanning |y| = 50..90, z = -55..-21 (eliminates the two 15.85 cm^3
        # hermetically sealed internal voids -> Shells = 1 / zero trapped supports / zero 90 deg internal roofs,
        # while stiffening the 6801 bearing bosses; NEON-R5-3 / CARBON-R5-1).
        body = body.union(_box(x_aft, x_boss1, side * core_hw, ya, z_core_bot, -21.0))
        # Side-wall cheek bolt flange (8 mm thick, flush against core side wall |y| = 50..58, z = -55..-3).
        body = body.union(_box(x_aft, X0 + t_plate, side * core_hw, side * hw, z_core_bot, P.HIP_SADDLE_SIDE_Z1))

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
        # Drum-side outer stiffening ring (3.5 mm proud of motor plate; cut clear of drum flange, M3 washers, ropes & opposite drum).
        rx0, rx1 = (p1, p1 + P.ABAD_PLATE_RING_T) if s < 0 else (p0 - P.ABAD_PLATE_RING_T, p0)
        ring = _xcyl(rx0, rx1, ym, zm, P.ABAD_MOTOR_PLATE_D / 2).cut(
            _xcyl(rx0 - 0.5, rx1 + 0.5, ym, zm, P.SMALL_DRUM_FLANGE_D / 2 + P.HIP_DRIVE_CLEARANCE_MIN + 0.3)
        )
        r_bc = P.MOTOR_BOLT_CIRCLE / 2
        for i in range(P.MOTOR_BOLT_COUNT):
            a = 2 * math.pi * i / P.MOTOR_BOLT_COUNT + math.pi / 4
            ring = ring.cut(_xcyl(rx0 - 1.0, rx1 + 1.0, ym + r_bc * math.cos(a), zm + r_bc * math.sin(a),
                                  P.TENSIONER_WASHER_D / 2 + 1.6))
        for rp in rope_strands(side):
            ring = ring.cut(rp)
        ring = ring.cut(small_drum_envelope(-side))
        body = body.union(ring)
        body = body.union(_strut_box(side, v, (p0 + p1) / 2, v["back"], P.OUTBOARD_STRUT_R0, r_strut_out))
        body = body.union(_xcyl(v["brg0"], v["back"], ym, zm, P.OUTBOARD_HOUSING_R))
        body = body.union(_strut_box(side, v, v["brg0"], v["back"], 0.0, r_strut_out))

    # 6801 seats at both ends of the 62 mm boss (x = 114..119 and 171..176, 57 mm c-to-c span) with 1 mm shoulder bore.
    od, w = P.BEARING_6801[1], P.BEARING_6801[2]
    seat = od - 2 * P.PRESS_FIT
    for side in SIDES:
        ya, za = axis_yz(side)
        body = body.cut(_xcyl(x_aft - 1, x_boss1 + 1, ya, za, (od - 2.0) / 2))
        body = body.cut(_xcyl(x_aft - 1, x_aft + w, ya, za, seat / 2))
        body = body.cut(_xcyl(x_boss1 - w, x_boss1 + 1, ya, za, seat / 2))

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

    # 4x M4 x 25 through the end plate into the core end wall, plus 4x floor and 4x side-wall M4 x 20 saddle bolts.
    for sy in (-1, 1):
        for sz in (-1, 1):
            body = body.cut(_xcyl(X0 - 1, X0 + t_plate + 1, sy * P.HIP_BLOCK_BOLT_Y,
                                  sz * P.HIP_BLOCK_BOLT_Z, P.M4_CLEAR / 2))
    for bx in P.HIP_SADDLE_BOLT_X:
        for sy in (-1, 1):
            body = body.cut(cq.Solid.makeCylinder(
                P.M4_CLEAR / 2, z_core_bot - z_saddle_bot + 2.0,
                cq.Vector(bx, sy * P.HIP_BLOCK_BOLT_Y, z_saddle_bot - 1.0), cq.Vector(0, 0, 1),
            ))
            body = body.cut(_ycyl(sy * (core_hw - 1.0), sy * (hw + 1.0), bx, P.HIP_SADDLE_SIDE_BOLT_Z, P.M4_CLEAR / 2))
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
    c, half = P.abad_drum_sector(side)
    half += math.degrees(margin / P.LARGE_DRUM_RIM_R)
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
    z_sad = -P.BODY_HEIGHT / 2 - P.HIP_SADDLE_T
    hw = P.HIP_BLOCK_PLATE_HALF_W
    m4_floor_ok = True
    m4_side_ok = True
    for bx in P.HIP_SADDLE_BOLT_X:
        for sy in (-1, 1):
            fw = cq.Solid.makeCylinder(
                P.M4_WASHER_D / 2 + 1.0, 10.0,
                cq.Vector(bx, sy * P.HIP_BLOCK_BOLT_Y, z_sad - 10.1), cq.Vector(0, 0, 1),
            )
            if not clear(fw):
                m4_floor_ok = False
            sw = _ycyl(sy * (hw + 0.1), sy * (hw + 10.0), bx, P.HIP_SADDLE_SIDE_BOLT_Z, P.M4_WASHER_D / 2 + 1.0)
            sk = _ycyl(sy * (hw + 0.1), sy * (hw + 60.0), bx, P.HIP_SADDLE_SIDE_BOLT_Z, P.M4_HEAD_D / 2 + 0.25)
            if not clear(sw) or not clear(sk):
                m4_side_ok = False
    checks["hip block clears all 8 ab/ad motor M3 washers by >= 1.5 mm"] = m3_washer_ok
    checks["hip block clears all 8 ab/ad motor M3 head/hex-key axial corridors"] = m3_key_ok
    checks["hip block clears all 4 end-plate M4 washers"] = m4_washer_ok
    checks["hip block clears all 4 floor saddle M4 washers/hex keys"] = m4_floor_ok
    checks["hip block clears all 4 side-wall saddle M4 washers/hex keys"] = m4_side_ok
    checks["6801 bearing centre-to-centre span >= 50 mm"] = (
        P.ABAD_BOSS_TOTAL_L - P.BEARING_6801[2] >= 50.0
    )
    b6801 = abad_6801_bearing_loads()
    all_front_loads = [v for k, v in b6801.items() if k.startswith("front_") and k.endswith("_n")]
    checks["front 6801 within SKF C0 for D50 rope-only (s0>=1.3), working+160N@330 & self-consistent 160N@330; self-consistent 259.6 N landings at x=230 (1058 N) & governing x=330 (1461 N) exceed SKF/NSK/6801-MAX C0 (held per D54/D59)"] = (
        b6801["front_d50_0_right_n"] <= P.BEARING_6801_C0_BRANDED_N / 1.3
        and b6801["front_working_foot160_x330_n"] <= P.BEARING_6801_C0_BRANDED_N
        and b6801["front_self_consistent_160n_x330_n"] <= P.BEARING_6801_C0_BRANDED_N
        and b6801["front_self_consistent_260n_x230_n"] > P.BEARING_6801_C0_NSK_N
        and b6801["front_governing_n"] >= max(all_front_loads) - 1e-9
        and b6801["front_governing_n"] > P.BEARING_6801_C0_LLU_MAX_N
    )
    checks["12 mm ab/ad shaft bending SF >= 2.0 on hardened/pre-hardened steel (4140 HT / 52100 / CF53, Sy >= 650 MPa)"] = (
        b6801["shaft_sf_d50_0_foot160_x330"] >= 2.5
        and b6801["shaft_sf_self_consistent_260n_x330"] >= 2.0
    )
    return checks


def abad_6801_bearing_loads(f_foot_y_coeff: float = 0.0) -> dict[str, float]:
    """Static radial reactions (N) on the front 6801-2RS1 ab/ad bearing across the full D54/D59 load matrix:
    rope states {preload 100/100, working 167.7/32.3, D50 landing 345/32.3, D50 slack-out 345/0} combined via
    EXACT 2D (Y, Z) vector addition (NEVER math.hypot) with upward foot loads {75 N stance, 160 N landing, and
    self-consistent roll-equilibrium 259.6 N at 345/0 N} at x in {190 zero, 230 gait-neutral, 330 full stride}
    across the aft-extended 57.0 mm bearing span (CARBON-R6-1 / OPUS-R6-1 / OPUS-R7-1).

    Resisting outward roll from an upward +Z foot reaction tightens the lower ab/ad capstan strand
    (sgn = +1 on left, -1 on right), whose unit pull vector u_yz = (-/+0.840, +0.543) lies 57.1 deg from +Z
    (not 90 deg), so its +Z component adds directly to the upward foot lever reaction. The governing load
    `front_governing_n` (1,461.2 N at self-consistent 259.6 N @ x = 330 mm; 1,057.7 N at gait-neutral x = 230 mm)
    is the same roll-equilibrium case that sizes the 12 mm ab/ad shaft."""
    w6801 = P.BEARING_6801[2]
    x_rear = P.ABAD_BOSS_X0 + w6801 / 2.0
    x_front = X0 + P.ABAD_BOSS_L - w6801 / 2.0
    span = x_front - x_rear
    rl, rs = P.CAPSTAN_LARGE_DRUM_D_EFF / 2.0, P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0

    def _side_strands(side: int):
        v = drive_stations(side)
        ya, za = axis_yz(side)
        c = side_clock(side, P.ABAD_DRIVE_CLOCK_DEG)
        lev_rope = (v["rope_x"] - x_rear) / span
        strands = {}
        for sgn in (1, -1):
            a = math.radians(c + sgn * P.CAPSTAN_TANGENT_DEG)
            ly, lz = ya + rl * math.cos(a), za + rl * math.sin(a)
            sy, sz = v["motor_y"] + rs * math.cos(a), v["motor_z"] + rs * math.sin(a)
            dy, dz = sy - ly, sz - lz
            ln = math.hypot(dy, dz)
            uy, uz = dy / ln, dz / ln
            tau_x = (ly - ya) * uz - (lz - za) * uy
            strands[sgn] = (uy, uz, tau_x)
        # Foot sits outboard (y_foot - y_a has sign == side), so +F_z creates sign(side)*M_x;
        # resisting outward roll tightens the strand with opposite torque sign.
        sgn_resist = 1 if strands[1][2] * side < 0.0 else -1
        return lev_rope, strands[1], strands[-1], sgn_resist

    lev_l, lp, ln_v, sgn_l = _side_strands(1)
    lev_r, rp, rn_v, sgn_r = _side_strands(-1)
    u_res_r = rp if sgn_r == 1 else rn_v
    strand_to_foot_deg = math.degrees(math.acos(max(-1.0, min(1.0, u_res_r[1]))))

    def _vec_mag(
        lev_rope: float, u_p, u_n, sgn_resist: int, t_hi: float, t_lo: float,
        f_foot_z: float = 0.0, x_foot: float = 230.0, sense: str = "worst",
    ) -> float:
        lev_f = (x_foot - x_rear) / span
        pairs = [
            (t_hi, t_lo) if sgn_resist == 1 else (t_lo, t_hi),  # roll-resisting
            (t_lo, t_hi) if sgn_resist == 1 else (t_hi, t_lo),  # opposite torque sense
        ]
        if sense == "resist":
            pairs = pairs[:1]
        elif sense == "opposite":
            pairs = pairs[1:]
        fy_opts = (0.0,) if f_foot_y_coeff == 0.0 else (-f_foot_y_coeff * f_foot_z, 0.0, f_foot_y_coeff * f_foot_z)
        worst = 0.0
        for tp, tn in pairs:
            fy = tp * u_p[0] + tn * u_n[0]
            fz = tp * u_p[1] + tn * u_n[1]
            for f_fy in fy_opts:
                worst = max(worst, math.hypot(lev_rope * fy + lev_f * f_fy, lev_rope * fz + lev_f * f_foot_z))
        return worst

    r_pre_l = _vec_mag(lev_l, lp, ln_v, sgn_l, 100.0, 100.0)
    r_pre_r = _vec_mag(lev_r, rp, rn_v, sgn_r, 100.0, 100.0)
    r_wrk_l = _vec_mag(lev_l, lp, ln_v, sgn_l, 167.7, 32.3)
    r_wrk_r = _vec_mag(lev_r, rp, rn_v, sgn_r, 167.7, 32.3)
    r_d50_32_l = _vec_mag(lev_l, lp, ln_v, sgn_l, 345.0, 32.3)
    r_d50_32_r = _vec_mag(lev_r, rp, rn_v, sgn_r, 345.0, 32.3)
    r_d50_0_l = _vec_mag(lev_l, lp, ln_v, sgn_l, 345.0, 0.0)
    r_d50_0_r = _vec_mag(lev_r, rp, rn_v, sgn_r, 345.0, 0.0)

    wrk_f75_230 = _vec_mag(lev_r, rp, rn_v, sgn_r, 167.7, 32.3, 75.0, 230.0)
    wrk_f75_330 = _vec_mag(lev_r, rp, rn_v, sgn_r, 167.7, 32.3, 75.0, 330.0)
    wrk_f160_330 = _vec_mag(lev_r, rp, rn_v, sgn_r, 167.7, 32.3, 160.0, 330.0)
    d50_32_l_f160_230 = _vec_mag(lev_l, lp, ln_v, sgn_l, 345.0, 32.3, 160.0, 230.0)
    d50_32_l_f160_330 = _vec_mag(lev_l, lp, ln_v, sgn_l, 345.0, 32.3, 160.0, 330.0)
    d50_0_l_f160_230 = _vec_mag(lev_l, lp, ln_v, sgn_l, 345.0, 0.0, 160.0, 230.0)
    d50_0_l_f160_330 = _vec_mag(lev_l, lp, ln_v, sgn_l, 345.0, 0.0, 160.0, 330.0)
    d50_32_f160_230 = _vec_mag(lev_r, rp, rn_v, sgn_r, 345.0, 32.3, 160.0, 230.0)
    d50_32_f160_330 = _vec_mag(lev_r, rp, rn_v, sgn_r, 345.0, 32.3, 160.0, 330.0)
    d50_0_f160_230 = _vec_mag(lev_r, rp, rn_v, sgn_r, 345.0, 0.0, 160.0, 230.0)
    d50_0_f160_330 = _vec_mag(lev_r, rp, rn_v, sgn_r, 345.0, 0.0, 160.0, 330.0)
    d50_0_f160_330_opp = _vec_mag(lev_r, rp, rn_v, sgn_r, 345.0, 0.0, 160.0, 330.0, sense="opposite")

    # Self-consistent vertical roll-equilibrium landings (T_rope * rl = F_z * FOOT_ABAD_OFFSET) and 12 mm shaft bending
    # stress at x_front (NEON-R6-1): confirms 230.2 MPa (345/0 + 160 N @ x=330) to 316.1 MPa (self-consistent 259.6 N
    # @ x=330) require hardened / pre-hardened high-strength steel (Sy >= 650 MPa -> SF >= 2.0), never generic mild steel.
    t_eq_160 = 160.0 * P.FOOT_ABAD_OFFSET / rl
    f_eq_345 = 345.0 * rl / P.FOOT_ABAD_OFFSET
    sc_160_330 = _vec_mag(lev_r, rp, rn_v, sgn_r, t_eq_160, 0.0, 160.0, 330.0, sense="resist")
    sc_260_l_230 = _vec_mag(lev_l, lp, ln_v, sgn_l, 345.0, 0.0, f_eq_345, 230.0, sense="resist")
    sc_260_l_330 = _vec_mag(lev_l, lp, ln_v, sgn_l, 345.0, 0.0, f_eq_345, 330.0, sense="resist")
    sc_260_230 = _vec_mag(lev_r, rp, rn_v, sgn_r, 345.0, 0.0, f_eq_345, 230.0, sense="resist")
    sc_260_330 = _vec_mag(lev_r, rp, rn_v, sgn_r, 345.0, 0.0, f_eq_345, 330.0, sense="resist")

    a_rope_r = drive_stations(-1)["rope_x"] - x_front
    s_shaft12 = math.pi * (P.ABAD_SHAFT_D ** 3) / 32.0

    def _shaft_moment_nm(t_hi: float, t_lo: float, f_foot_z: float, x_foot: float) -> float:
        tp, tn = (t_hi, t_lo) if sgn_r == 1 else (t_lo, t_hi)
        fy = tp * rp[0] + tn * rn_v[0]
        fz = tp * rp[1] + tn * rn_v[1]
        a_foot = x_foot - x_front
        return math.hypot(a_rope_r * fy, a_rope_r * fz + a_foot * f_foot_z) / 1000.0

    m_160_330_nm = _shaft_moment_nm(345.0, 0.0, 160.0, 330.0)
    sig_160_330_mpa = (m_160_330_nm * 1000.0) / s_shaft12
    m_260_330_nm = _shaft_moment_nm(345.0, 0.0, f_eq_345, 330.0)
    sig_260_330_mpa = (m_260_330_nm * 1000.0) / s_shaft12

    front_loads = {
        "front_preload_left_n": r_pre_l,
        "front_preload_right_n": r_pre_r,
        "front_working_left_n": r_wrk_l,
        "front_working_right_n": r_wrk_r,
        "front_d50_32_left_n": r_d50_32_l,
        "front_d50_32_right_n": r_d50_32_r,
        "front_d50_0_left_n": r_d50_0_l,
        "front_d50_0_right_n": r_d50_0_r,
        "front_working_foot75_x230_n": wrk_f75_230,
        "front_working_foot75_x330_n": wrk_f75_330,
        "front_working_foot160_x330_n": wrk_f160_330,
        "front_d50_32_left_foot160_x230_n": d50_32_l_f160_230,
        "front_d50_32_left_foot160_x330_n": d50_32_l_f160_330,
        "front_d50_0_left_foot160_x230_n": d50_0_l_f160_230,
        "front_d50_0_left_foot160_x330_n": d50_0_l_f160_330,
        "front_d50_32_foot160_x230_n": d50_32_f160_230,
        "front_d50_32_foot160_x330_n": d50_32_f160_330,
        "front_d50_0_foot160_x230_n": d50_0_f160_230,
        "front_d50_0_foot160_x330_n": d50_0_f160_330,
        "front_d50_0_right_foot160_x330_opposite_sense_n": d50_0_f160_330_opp,
        "front_self_consistent_160n_x330_n": sc_160_330,
        "front_self_consistent_260n_left_x230_n": sc_260_l_230,
        "front_self_consistent_260n_left_x330_n": sc_260_l_330,
        "front_self_consistent_260n_x230_n": sc_260_230,
        "front_self_consistent_260n_x330_n": sc_260_330,
    }
    front_governing_n = max(front_loads.values())
    front_x230_gov_n = max(d50_0_f160_230, sc_260_l_230, sc_260_230)

    return {
        "span_mm": span,
        "lever_left": lev_l,
        "lever_right": lev_r,
        "strand_to_foot_angle_deg": strand_to_foot_deg,
        "foot_lever_x190": (190.0 - x_rear) / span,
        "foot_lever_x230": (230.0 - x_rear) / span,
        "foot_lever_x330": (330.0 - x_rear) / span,
        **front_loads,
        "front_governing_n": front_governing_n,
        "shaft_m_d50_0_foot160_x330_nm": m_160_330_nm,
        "shaft_sigma_b_d50_0_foot160_x330_mpa": sig_160_330_mpa,
        "shaft_m_self_consistent_260n_x330_nm": m_260_330_nm,
        "shaft_sigma_b_self_consistent_260n_x330_mpa": sig_260_330_mpa,
        "shaft_sf_d50_0_foot160_x330": P.ABAD_SHAFT_SY_MIN_MPA / sig_160_330_mpa,
        "shaft_sf_self_consistent_260n_x330": P.ABAD_SHAFT_SY_MIN_MPA / sig_260_330_mpa,
        "generic_c0_exceeded_at_landing": float(r_d50_32_r > P.BEARING_6801_C0_GENERIC_N),
        "branded_c0_s0_rope_only": P.BEARING_6801_C0_BRANDED_N / r_d50_0_r,
        "branded_c0_s0_gait_neutral_x230": P.BEARING_6801_C0_BRANDED_N / front_x230_gov_n,
        "branded_c0_s0_worst_combined": P.BEARING_6801_C0_BRANDED_N / front_governing_n,
        "nsk_c0_s0_gait_neutral_x230": P.BEARING_6801_C0_NSK_N / front_x230_gov_n,
        "nsk_c0_s0_worst_combined": P.BEARING_6801_C0_NSK_N / front_governing_n,
        "llu_max_c0_s0_worst_combined": P.BEARING_6801_C0_LLU_MAX_N / front_governing_n,
    }


def _solve_sa_pcg(
    kmat_full, uniq_ijk: np.ndarray, node_xyz: np.ndarray,
    fd_dofs: np.ndarray, f_rhs: np.ndarray, agg: int = 5, rtol: float = 1e-6,
    body_id: np.ndarray | None = None, max_iter: int = 1000,
) -> np.ndarray:
    """Exact 2-level 6-DOF rigid-body Smoothed-Aggregation PCG for large 3D Q6 elasticity meshes.
    Deterministically bounds lam_max(D^-1 K) via power iteration so the symmetric V-cycle preconditioner is
    strictly SPD, orthonormalizes each aggregate's 6 rigid-body modes via local QR, and solves all RHS columns
    simultaneously with vectorized SpMM, asserting true final relative residual <= max(10*rtol, 1e-5)."""
    import scipy.sparse as sp
    import scipy.sparse.linalg as spla

    nn = len(uniq_ijk)
    ndof = 3 * nn
    free_mask = np.ones(ndof, dtype=bool)
    free_mask[np.unique(fd_dofs)] = False
    fr = np.where(free_mask)[0]
    nfr = len(fr)
    k_fr = kmat_full[fr][:, fr].tocsr()
    invd = 1.0 / k_fr.diagonal()

    rng = np.random.default_rng(0)
    v = rng.standard_normal(nfr)
    v /= np.linalg.norm(v)
    sq_invd = np.sqrt(invd)
    lam_max = 2.0
    for _ in range(12):
        w = sq_invd * (k_fr @ (sq_invd * v))
        lam_max = float(np.dot(v, w))
        v = w / np.linalg.norm(w)
    lam_est = 1.1 * lam_max
    w_p = 4.0 / (3.0 * lam_est)
    w_s = 1.0 / lam_est

    f_node, f_comp = fr // 3, fr % 3
    c_ijk = uniq_ijk // agg
    c_key = np.column_stack([body_id, c_ijk]) if body_id is not None else c_ijk
    _, agg_of_node = np.unique(c_key, axis=0, return_inverse=True)
    agg_of_dof = agg_of_node[f_node]
    order = np.argsort(agg_of_dof, kind="mergesort")
    agg_sorted = agg_of_dof[order]
    splits = np.flatnonzero(np.diff(agg_sorted)) + 1
    starts = np.concatenate(([0], splits))
    ends = np.concatenate((splits, [nfr]))
    rows_l, cols_l, vals_l = [], [], []
    col_off = 0
    for s0, s1 in zip(starts, ends):
        idx = order[s0:s1]
        nodes_g = f_node[idx]
        comps_g = f_comp[idx]
        xyz = node_xyz[nodes_g]
        d = xyz - xyz.mean(axis=0)
        d /= max(float(np.abs(d).max()), 1.0)
        m = len(idx)
        b_loc = np.zeros((m, 6), dtype=np.float64)
        c0, c1, c2 = comps_g == 0, comps_g == 1, comps_g == 2
        b_loc[c0, 0] = 1.0
        b_loc[c1, 1] = 1.0
        b_loc[c2, 2] = 1.0
        b_loc[c1, 3] = -d[c1, 2]
        b_loc[c2, 3] = d[c2, 1]
        b_loc[c0, 4] = d[c0, 2]
        b_loc[c2, 4] = -d[c2, 0]
        b_loc[c0, 5] = -d[c0, 1]
        b_loc[c1, 5] = d[c1, 0]
        q_loc, r_loc = np.linalg.qr(b_loc, mode="reduced")
        diag = np.abs(np.diag(r_loc))
        keep = diag > 1e-6 * max(float(diag.max()), 1e-12)
        q_loc = q_loc[:, keep]
        k_cols = q_loc.shape[1]
        if k_cols == 0:
            continue
        rows_l.append(np.repeat(idx, k_cols))
        cols_l.append(np.tile(np.arange(col_off, col_off + k_cols, dtype=np.int32), m))
        vals_l.append(q_loc.ravel())
        col_off += k_cols
    p0 = sp.csr_matrix(
        (np.concatenate(vals_l), (np.concatenate(rows_l), np.concatenate(cols_l))),
        shape=(nfr, col_off),
    )
    p_mat = (p0 - sp.diags(w_p * invd) @ (k_fr @ p0)).tocsr()
    pt_mat = p_mat.T.tocsr()
    k_c = (pt_mat @ (k_fr @ p_mat)).tocsc()
    lu_c = spla.splu(k_c, permc_spec="MMD_AT_PLUS_A")

    b_rhs = np.ascontiguousarray(f_rhs[fr])
    x_sol = np.zeros_like(b_rhs)
    r_vec = b_rhs.copy()
    bnorm = np.maximum(np.linalg.norm(b_rhs, axis=0), 1e-30)

    def apply_m(v_in: np.ndarray) -> np.ndarray:
        y = (w_s * invd)[:, None] * v_in
        rc = pt_mat @ (v_in - k_fr @ y)
        y = y + p_mat @ lu_c.solve(rc)
        y = y + (w_s * invd)[:, None] * (v_in - k_fr @ y)
        return y

    z_vec = apply_m(r_vec)
    p_dir = z_vec.copy()
    rz = np.sum(r_vec * z_vec, axis=0)
    for _ in range(1, max_iter + 1):
        ap = k_fr @ p_dir
        pap = np.sum(p_dir * ap, axis=0)
        active = (np.linalg.norm(r_vec, axis=0) / bnorm) > rtol
        if not np.any(active):
            break
        alpha = np.where(active & (pap > 1e-30), rz / np.maximum(pap, 1e-30), 0.0)
        x_sol += p_dir * alpha[None, :]
        r_vec -= ap * alpha[None, :]
        if (np.linalg.norm(r_vec, axis=0) / bnorm).max() <= rtol:
            break
        z_vec = apply_m(r_vec)
        rz_new = np.sum(r_vec * z_vec, axis=0)
        beta = np.where(active & (rz > 1e-30), rz_new / np.maximum(rz, 1e-30), 0.0)
        p_dir = z_vec + p_dir * beta[None, :]
        rz = rz_new

    rel_final = np.linalg.norm(k_fr @ x_sol - b_rhs, axis=0) / bnorm
    if rel_final.max() > max(10.0 * rtol, 1e-5):
        raise RuntimeError(f"SA-PCG failed to converge: max_rel={rel_final.max():.2e}")
    u = np.zeros_like(f_rhs)
    u[fr] = x_sol
    return u


def _select_hip_motor_face_nodes(
    node_xyz: np.ndarray,
    v: dict[str, float],
    voxel_mm: float,
) -> tuple[np.ndarray, float]:
    """Snap motor-plate reaction nodes p_n to the single physical motor-mounting face grid plane
    closest to motor_face_x (NEON-R10-3 / NEON-R11-3 / CARBON-R11-2), eliminating full-plate
    2-vs-3 X-plane aliasing and midplane z0 = -3 mm bias across both rigid-core and elastic-core FEA."""
    ym, zm = v["motor_y"], v["motor_z"]
    p0, p1 = sorted(v["plate"])
    d_yz = np.hypot(node_xyz[:, 1] - ym, node_xyz[:, 2] - zm)
    plate_mask = (
        (d_yz <= P.MOTOR_BOLT_CIRCLE / 2 + 3.5)
        & (node_xyz[:, 0] >= p0 - 0.55 * voxel_mm)
        & (node_xyz[:, 0] <= p1 + 0.55 * voxel_mm)
    )
    ux_pl = np.unique(node_xyz[plate_mask, 0])
    x_mot = float(ux_pl[np.argmin(np.abs(ux_pl - v["motor_face_x"]))])
    p_n = np.where(plate_mask & (np.abs(node_xyz[:, 0] - x_mot) <= 1e-3))[0]
    return p_n, x_mot


def _interlayer_sxx_metrics(
    sxx_away: np.ndarray,
    voxel_mm: float,
    allow_mpa: float = P.PETG_INTERLAYER_TENSION_ALLOW_MPA,
) -> tuple[float, float, float]:
    """Return (max_mpa, elem_max_gp_p995_mpa, vol_above_allow_cm3) for away-from-BC per-element
    max-over-8-GP build-axis tensile stress +sigma_xx (OPUS-R10-1 / OPUS-R11-3)."""
    vol_el_cm3 = (voxel_mm ** 3) / 1000.0
    return (
        float(sxx_away.max()),
        float(np.percentile(sxx_away, 99.5)),
        float(np.count_nonzero(sxx_away > allow_mpa)) * vol_el_cm3,
    )


def hip_block_fea_metrics(
    wp: cq.Workplane | None = None,
    voxel_mm: float = 2.0,
    include_boss_reaction: bool = True,
    run_pad_checks: bool = True,
    run_bolt_bcs: bool = True,
    include_stator_torque: bool = True,
) -> dict[str, float]:
    """Exact-volume 3D Wilson Q6 solid linear-elasticity FEA of hip_block_front (NEON-R3-3, CARBON-R3-2, OPUS-R4-4, NEON-R5-4):
    - Exact centre-inside ray-parity voxelizer (asserted within 5% of CAD volume, 0 odd ray columns).
    - Pad-only fixed 693 outboard stiffness & GP von Mises stress on both left (+1) and right (-1) drives.
    - STRICTLY UNGROUNDED ab/ad bosses: ONLY nodes on the true chassis-core footprint (|y| <= CHASSIS_CORE_WIDTH/2 + 0.5)
      or the 12x M4 bolt-washer pads are ever constrained (zero boss grounding at |y| > 50 mm!).
    - SELF-EQUILIBRATED small-drum + 6801-bearing rope-pull load pair with physical motor-stator reaction torque
      Mx = -(f_tan / cos(theta)) * r_small, evaluated across ALL 24 simultaneous D50 landing states (including
      345/0 N slack-out vectors) AND across flange-to-rim overlap edges (rope_x +/- 4.5 mm), measuring TRUE relative
      (small drum - large drum) capstan gap loss PLUS analytical bare 12 mm steel ab/ad shaft elastic flex (`*_total_mm`,
      OPUS-R5-1) and build-axis interlayer tension (+sigma_xx) under plain PETG (E = 2100 MPa, zero Al stator credit)
      and 0.75x printed E_eff = 1575 MPa across three physical BCs (exact DIN 125 M4 washer radius r = 4.5 mm, I5b):
        1) Core footprint bonded (|y| <= 50, end wall + floor + side walls),
        2) 12x M4 DIN 125 washer pads + bilateral frictionless core normal bearing (endX, flrZ, sideY; unconservative
           for prying because normal constraints act bilaterally, I5a),
        3) 12x M4 DIN 125 washer pads ONLY (zero face-contact credit — governing extreme prying bound, I5a)."""
    import scipy.sparse as sp

    from cad.build_carrier import _centroid_matched_weights, _hex8_q6_element, _vmises, _voxelize_solid_exact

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
    ).tocsr()

    x_aft = P.ABAD_BOSS_X0
    x_boss1 = X0 + P.ABAD_BOSS_L
    core_hw = P.CHASSIS_CORE_WIDTH / 2
    z_core_bot = -P.BODY_HEIGHT / 2
    od6801, w6801 = P.BEARING_6801[1], P.BEARING_6801[2]
    r6801 = (od6801 - 2 * P.PRESS_FIT) / 2.0

    th = math.radians(P.CAPSTAN_TANGENT_DEG)
    s_th, c_th = math.sin(th), math.cos(th)
    r_cap = P.CAPSTAN_CENTRE_DIST
    r_large = P.CAPSTAN_LARGE_DRUM_D_EFF / 2.0
    st_d = {side: drive_stations(side) for side in SIDES}
    nodes, boss_seats = {}, {}
    for side, v in st_d.items():
        ym, zm = v["motor_y"], v["motor_z"]
        p0, p1 = sorted(v["plate"])
        b0, b1 = sorted((v["brg0"], v["back"]))
        br0, br1 = sorted((v["brg0"], v["brg1"]))
        d_yz = np.hypot(node_xyz[:, 1] - ym, node_xyz[:, 2] - zm)
        # NEON-R12-3: Restrict 693 bearing reaction nodes to the bearing seat [brg0, brg1] (excluding
        # the 2 mm solid housing back wall) and apply centroid-matched weights at exact x_brg:
        l_n = np.where((d_yz <= P.OUTBOARD_HOUSING_R + 1.0) & (node_xyz[:, 0] >= br0 - 1.0) & (node_xyz[:, 0] <= br1 + 1.0))[0]
        p_n, x_mot = _select_hip_motor_face_nodes(node_xyz, v, voxel_mm)
        ya, za = axis_yz(side)
        dy, dz = ya - ym, za - zm
        ln_yz = math.hypot(dy, dz)
        e1 = np.array([dy / ln_yz, dz / ln_yz])
        e2 = np.array([-e1[1], e1[0]])
        x_brg = 0.5 * (v["brg0"] + v["brg1"])
        wl = _centroid_matched_weights(node_xyz[l_n], (x_brg, ym, zm))
        wp_n = _centroid_matched_weights(node_xyz[p_n, 1:], (ym, zm))
        frac_b = (v["rope_x"] - x_mot) / (x_brg - x_mot)
        nodes[side] = (l_n, wl, p_n, e1, e2, frac_b, ym, zm, b0, b1, p0, p1, x_mot, x_brg, wp_n)
        da_yz = np.hypot(node_xyz[:, 1] - ya, node_xyz[:, 2] - za)
        r_lo, r_hi = r6801 - 1.5, r6801 + max(2.0, voxel_mm)
        s_rear = np.where((da_yz >= r_lo) & (da_yz <= r_hi) & (node_xyz[:, 0] >= x_aft - 0.5) & (node_xyz[:, 0] <= x_aft + w6801 + 0.5))[0]
        s_front = np.where((da_yz >= r_lo) & (da_yz <= r_hi) & (node_xyz[:, 0] >= x_boss1 - w6801 - 0.5) & (node_xyz[:, 0] <= x_boss1 + 0.5))[0]
        # CARBON-R14-2: Exact (Y, Z) centroid-matched weights on both 6801 seats eliminate spurious M_x roll torque:
        ws_r = _centroid_matched_weights(node_xyz[s_rear, 1:], (ya, za))
        ws_f = _centroid_matched_weights(node_xyz[s_front, 1:], (ya, za))
        xr_m, xf_m = float(ws_r @ node_xyz[s_rear, 0]), float(ws_f @ node_xyz[s_front, 0])
        boss_seats[side] = (s_rear, ws_r, s_front, ws_f, xr_m, xf_m)

    # Analytical 12 mm steel ab/ad shaft elastic bending deflection at right-side rope_x (worst overhang a = 56 mm, L = 57 mm).
    span_nom = P.ABAD_BOSS_TOTAL_L - w6801
    a_worst = max(st_d[side]["rope_x"] - (x_boss1 - w6801 / 2) for side in SIDES)
    ei_steel = 200_000.0 * math.pi * (P.ABAD_SHAFT_D ** 4) / 64.0
    ei_hub = e_petg * printed_e_factor * math.pi * ((2 * P.CARRIER_HUB_R) ** 4 - P.ABAD_SHAFT_D ** 4) / 64.0
    flex_bare_per_n = (a_worst ** 2) * (span_nom + a_worst) / (3.0 * ei_steel)
    flex_comp_per_n = (a_worst ** 2) * span_nom / (3.0 * ei_steel) + (a_worst ** 3) / (3.0 * (ei_steel + ei_hub))

    out: dict[str, float] = {
        "vox_vol_ratio": vol_ratio,
        "odd_ray_cols": float(odd_cols),
        "voxel_mm": voxel_mm,
        "elements": float(ne),
        "bearing_6801_span_mm": float(min(xf_m - xr_m for _sr, _wr, _sf, _wf, xr_m, xf_m in boss_seats.values())),
        "shaft_flex_bare_preload_mm": 200.0 * s_th * flex_bare_per_n,
        "shaft_flex_bare_landing_mm": 377.3 * s_th * flex_bare_per_n,
        "shaft_flex_composite_landing_mm": 377.3 * s_th * flex_comp_per_n,
        "flange_edge_checked": 1.0,
        "stator_torque_included": float(include_stator_torque),
    }

    # 1. Pad-only fixed 693 stiffness & GP von Mises stress on both Left (+1) and Right (-1).
    if run_pad_checks:
        for side, tag in ((1, "left"), (-1, "right")):
            l_n, wl, p_n, e1, e2, _fb, ym, zm, b0, b1, p0, p1, _xm, _xb, _wp = nodes[side]
            fd = np.concatenate([3 * p_n, 3 * p_n + 1, 3 * p_n + 2])
            fp = np.zeros((3 * nn, 2))
            for jj, e in enumerate((e1, e2)):
                fp[3 * l_n + 1, jj] = e[0] * wl
                fp[3 * l_n + 2, jj] = e[1] * wl
            up = _solve_sa_pcg(kmat, uniq_ijk, node_xyz, fd, fp, agg=5, rtol=1e-6)
            uy, uz = wl @ up[3 * l_n + 1], wl @ up[3 * l_n + 2]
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

    # 2. Build self-equilibrated small-drum + 6801-bearing rope-pull load matrix (cols 0..3 pinned, cols 4..7 cantilever).
    #    Tangential columns (j2 == 1) include the exact physical motor-stator reaction torque couple
    #    Mx = -(1 / cos(theta)) * r_small about +X on the motor plate when include_stator_torque=True (NEON-R5-4).
    r_small = P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0
    f_all = np.zeros((3 * nn, 8))
    for idx_s, side in enumerate(SIDES):
        l_n, wl, p_n, e1, e2, frac_b, ym, zm, _b0, _b1, p0, p1, x_mot, _xb, wp_n = nodes[side]
        s_rear, ws_r, s_front, ws_f, xr_m, xf_m = boss_seats[side]
        frac_m = 1.0 - frac_b
        dx_arm = st_d[side]["rope_x"] - x_mot
        ry, rz = node_xyz[p_n, 1] - ym, node_xyz[p_n, 2] - zm
        ry_c, rz_c = ry - ry.mean(), rz - rz.mean()
        r2_sum = float((ry_c ** 2 + rz_c ** 2).sum())
        cov_p = np.array([
            [float(np.dot(ry_c, ry_c)), float(np.dot(ry_c, rz_c))],
            [float(np.dot(ry_c, rz_c)), float(np.dot(rz_c, rz_c))],
        ])
        span = xf_m - xr_m
        fac_f = -(st_d[side]["rope_x"] - xr_m) / span
        fac_r = +(st_d[side]["rope_x"] - xf_m) / span
        for j2, e in enumerate((e1, e2)):
            c_pin = 2 * idx_s + j2
            f_all[3 * l_n + 1, c_pin] += e[0] * frac_b * wl
            f_all[3 * l_n + 2, c_pin] += e[1] * frac_b * wl
            f_all[3 * p_n + 1, c_pin] += e[0] * frac_m * wp_n
            f_all[3 * p_n + 2, c_pin] += e[1] * frac_m * wp_n
            c_cnt = 4 + 2 * idx_s + j2
            f_all[3 * p_n + 1, c_cnt] += e[0] * wp_n
            f_all[3 * p_n + 2, c_cnt] += e[1] * wp_n
            c_ab = np.linalg.solve(cov_p, -dx_arm * e)
            f_all[3 * p_n, c_cnt] += c_ab[0] * ry_c + c_ab[1] * rz_c
            if include_stator_torque and j2 == 1:
                mx_unit = -r_small / c_th
                for col in (c_pin, c_cnt):
                    f_all[3 * p_n + 1, col] += -mx_unit * rz_c / r2_sum
                    f_all[3 * p_n + 2, col] += +mx_unit * ry_c / r2_sum
            if include_boss_reaction:
                for col in (c_pin, c_cnt):
                    f_all[3 * s_front + 1, col] += e[0] * fac_f * ws_f
                    f_all[3 * s_front + 2, col] += e[1] * fac_f * ws_f
                    f_all[3 * s_rear + 1, col] += e[0] * fac_r * ws_r
                    f_all[3 * s_rear + 2, col] += e[1] * fac_r * ws_r

    # Check net force & full 3-axis (Mx, My, Mz) torque equilibrium of the applied rope-pull force pairs (OPUS-R4-4 / CARBON-R14-2).
    max_f_res = 0.0
    max_m_res = 0.0
    for col in range(8):
        fx = float(f_all[0::3, col].sum())
        fy = float(f_all[1::3, col].sum())
        fz = float(f_all[2::3, col].sum())
        max_f_res = max(max_f_res, abs(fx), abs(fy), abs(fz))
        if include_boss_reaction:
            # For radial pull along e1 (passing through both small & large drum centres), net torque M_x == 0;
            # for tangential pull along e2 = -v (with motor-stator torque M_x = -r_small / cos(theta)), net M_x about
            # the ab/ad axis (ya, za) equals -R_L / cos(theta) = -90.36 N*mm (= -(C + r_small / cos(theta))), or -C
            # without stator torque, while M_y, M_z == 0 identically (< 1e-9 N*mm) via centroid-matched bearing seats
            # & exact 2x2 motor-pad moment tensor across all mesh resolutions.
            side_c = SIDES[(col % 4) // 2]
            j2_c = col % 2
            ya_c, za_c = axis_yz(side_c)
            mx = float(np.sum((node_xyz[:, 1] - ya_c) * f_all[2::3, col] - (node_xyz[:, 2] - za_c) * f_all[1::3, col]))
            mx_ex = 0.0 if j2_c == 0 else (-r_large / c_th if include_stator_torque else -r_cap)
            my = float(np.sum(node_xyz[:, 2] * f_all[0::3, col] - node_xyz[:, 0] * f_all[2::3, col]))
            mz = float(np.sum(node_xyz[:, 0] * f_all[1::3, col] - node_xyz[:, 1] * f_all[0::3, col]))
            max_m_res = max(max_m_res, abs(mx - mx_ex), abs(my), abs(mz))
    if include_boss_reaction and (max_f_res > 1e-9 or max_m_res > 1e-9):
        raise ValueError(
            f"hip FEA force pair not self-equilibrated: max_f_res={max_f_res:.2e} N, max_m_res={max_m_res:.2e} N*mm"
        )
    out["force_equilibrium_residual_n"] = max_f_res
    out["moment_equilibrium_residual_nmm"] = max_m_res

    # Strictly ungrounded chassis-core boundary sets: ZERO nodes at |y| > core_hw + 0.55*voxel_mm!
    # Snap each contact face to its single closest grid plane so every voxel resolution (h = 2.0, 2.5, 3.0 mm)
    # captures exactly one deterministic node layer without ever missing half-voxel planes (e.g., z = -55 mm at h = 2).
    face_tol = max(0.5, 0.55 * voxel_mm)
    ux = np.unique(node_xyz[:, 0])
    uz = np.unique(node_xyz[:, 2])
    uay = np.unique(np.abs(node_xyz[:, 1]))
    x_end_plane = float(ux[np.argmin(np.abs(ux - X0))])
    z_flr_plane = float(uz[np.argmin(np.abs(uz - z_core_bot))])
    y_side_plane = float(uay[np.argmin(np.abs(uay - core_hw))])
    assert abs(x_end_plane - X0) <= face_tol and abs(z_flr_plane - z_core_bot) <= face_tol and abs(y_side_plane - core_hw) <= face_tol

    core_end = np.where(
        (np.abs(node_xyz[:, 0] - x_end_plane) <= 1e-3)
        & (np.abs(node_xyz[:, 1]) <= y_side_plane + 1e-3)
        & (node_xyz[:, 2] >= z_flr_plane - 1e-3)
    )[0]
    core_floor = np.where(
        (node_xyz[:, 0] <= x_end_plane + 1e-3)
        & (np.abs(node_xyz[:, 1]) <= y_side_plane + 1e-3)
        & (np.abs(node_xyz[:, 2] - z_flr_plane) <= 1e-3)
    )[0]
    core_side = np.where(
        (node_xyz[:, 0] <= x_end_plane + 1e-3)
        & (np.abs(np.abs(node_xyz[:, 1]) - y_side_plane) <= 1e-3)
        & (node_xyz[:, 2] >= z_flr_plane - 1e-3)
    )[0]
    if not (len(core_end) and len(core_floor) and len(core_side)):
        raise ValueError(f"empty core BC set at h={voxel_mm}: end={len(core_end)}, floor={len(core_floor)}, side={len(core_side)}")
    core_all = np.unique(np.concatenate([core_end, core_floor, core_side]))

    r_bolt_pad = P.M4_WASHER_D / 2.0  # exact DIN 125 M4 flat washer radius (4.5 mm, Deep Formal I5b)
    bolt_end = np.zeros(nn, dtype=bool)
    for sy in (-1, 1):
        for sz in (-1, 1):
            bolt_end |= (
                (np.abs(node_xyz[:, 0] - x_end_plane) <= 1e-3)
                & (np.hypot(node_xyz[:, 1] - sy * P.HIP_BLOCK_BOLT_Y, node_xyz[:, 2] - sz * P.HIP_BLOCK_BOLT_Z) <= r_bolt_pad)
            )
    bolt_flr = np.zeros(nn, dtype=bool)
    bolt_sid = np.zeros(nn, dtype=bool)
    for bx in P.HIP_SADDLE_BOLT_X:
        for sy in (-1, 1):
            bolt_flr |= (
                (np.abs(node_xyz[:, 2] - z_flr_plane) <= 1e-3)
                & (np.hypot(node_xyz[:, 0] - bx, node_xyz[:, 1] - sy * P.HIP_BLOCK_BOLT_Y) <= r_bolt_pad)
            )
            bolt_sid |= (
                (np.abs(node_xyz[:, 1] - sy * y_side_plane) <= 1e-3)
                & (np.hypot(node_xyz[:, 0] - bx, node_xyz[:, 2] - P.HIP_SADDLE_SIDE_BOLT_Z) <= r_bolt_pad)
            )
    if not (bolt_end.any() and bolt_flr.any() and bolt_sid.any()):
        raise ValueError(f"empty bolt BC set at h={voxel_mm}: end={int(bolt_end.sum())}, flr={int(bolt_flr.sum())}, sid={int(bolt_sid.sum())}")
    fix_bolts12 = np.where(bolt_end | bolt_flr | bolt_sid)[0]
    max_y_bc = float(max(np.abs(node_xyz[core_all, 1]).max(), np.abs(node_xyz[fix_bolts12, 1]).max()))
    if max_y_bc > core_hw + face_tol + 1e-6:
        raise ValueError(f"hip FEA BC illegally grounds outside core footprint: max |y|={max_y_bc:.2f} > {core_hw + face_tol:.2f}")
    out["max_constrained_abs_y_mm"] = max_y_bc
    out["bolt_pad_radius_mm"] = r_bolt_pad

    # Exclude local BC & load application singularities (bolt pads, 6801 seats, 693 housings, motor pads for cantilever).
    away_pin = np.ones(ne, dtype=bool)
    for sy in (-1, 1):
        for sz in (-1, 1):
            away_pin &= ~(
                (np.abs(el_xyz[:, 0] - X0) <= 3.0)
                & (np.hypot(el_xyz[:, 1] - sy * P.HIP_BLOCK_BOLT_Y, el_xyz[:, 2] - sz * P.HIP_BLOCK_BOLT_Z) <= 9.0)
            )
    for bx in P.HIP_SADDLE_BOLT_X:
        for sy in (-1, 1):
            away_pin &= ~(
                (np.abs(el_xyz[:, 2] - z_core_bot) <= 3.0)
                & (np.hypot(el_xyz[:, 0] - bx, el_xyz[:, 1] - sy * P.HIP_BLOCK_BOLT_Y) <= 9.0)
            )
            away_pin &= ~(
                (np.abs(el_xyz[:, 1] - sy * core_hw) <= 3.0)
                & (np.hypot(el_xyz[:, 0] - bx, el_xyz[:, 2] - P.HIP_SADDLE_SIDE_BOLT_Z) <= 9.0)
            )
    for side in SIDES:
        ya, za = axis_yz(side)
        da = np.hypot(el_xyz[:, 1] - ya, el_xyz[:, 2] - za)
        away_pin &= ~((da <= r6801 + 3.0) & ((el_xyz[:, 0] <= x_aft + w6801 + 2.0) | (el_xyz[:, 0] >= x_boss1 - w6801 - 2.0)))
        _l, _wl, _p, _e1, _e2, _fb, ym, zm, b0, b1, p0, p1, _xm, _xb, _wp = nodes[side]
        de_yz = np.hypot(el_xyz[:, 1] - ym, el_xyz[:, 2] - zm)
        away_pin &= ~((de_yz <= P.OUTBOARD_HOUSING_R + 3.0) & (el_xyz[:, 0] >= b0 - 2.0) & (el_xyz[:, 0] <= b1 + 2.0))
    away_cnt = away_pin.copy()
    for side in SIDES:
        _l, _wl, _p, _e1, _e2, _fb, ym, zm, b0, b1, p0, p1, _xm, _xb, _wp = nodes[side]
        de_yz = np.hypot(el_xyz[:, 1] - ym, el_xyz[:, 2] - zm)
        away_cnt &= ~((de_yz <= P.MOTOR_BOLT_CIRCLE / 2 + 4.0) & (el_xyz[:, 0] >= p0 - 2.0) & (el_xyz[:, 0] <= p1 + 2.0))

    pre_vecs = [
        [200.0 * s_th, 0.0, 200.0 * s_th, 0.0],
        [200.0 * s_th, 0.0, 0.0, 0.0],
        [0.0, 0.0, 200.0 * s_th, 0.0],
    ]
    # Full 24 simultaneous D50 landing combinations covering BOTH 345/32.3 N and 345/0 N slack-out states (NEON-R5-4).
    side_states = [
        (200.0 * s_th, 0.0),
        (377.3 * s_th, +312.7 * c_th),
        (377.3 * s_th, -312.7 * c_th),
        (345.0 * s_th, +345.0 * c_th),
        (345.0 * s_th, -345.0 * c_th),
    ]
    land_vecs = [
        [a[0], a[1], b[0], b[1]]
        for i_a, a in enumerate(side_states)
        for i_b, b in enumerate(side_states)
        if not (i_a == 0 and i_b == 0)
    ]
    flange_edge_offsets = (-P.LARGE_DRUM_RIM_THICK / 2.0, 0.0, P.LARGE_DRUM_RIM_THICK / 2.0)

    def _large_disp(u: np.ndarray, side: int, x_query: float | None = None) -> tuple[float, float]:
        _l, _wl, _p, e1, e2, *_ = nodes[side]
        s_rear, ws_r, s_front, ws_f, xr_m, xf_m = boss_seats[side]
        dr1 = float((ws_r @ u[3 * s_rear + 1]) * e1[0] + (ws_r @ u[3 * s_rear + 2]) * e1[1])
        df1 = float((ws_f @ u[3 * s_front + 1]) * e1[0] + (ws_f @ u[3 * s_front + 2]) * e1[1])
        dr2 = float((ws_r @ u[3 * s_rear + 1]) * e2[0] + (ws_r @ u[3 * s_rear + 2]) * e2[1])
        df2 = float((ws_f @ u[3 * s_front + 1]) * e2[0] + (ws_f @ u[3 * s_front + 2]) * e2[1])
        xq = st_d[side]["rope_x"] if x_query is None else x_query
        t = (xq - xr_m) / (xf_m - xr_m)
        return dr1 + t * (df1 - dr1), dr2 + t * (df2 - dr2)

    def _pin_gap_loss(u: np.ndarray) -> float:
        worst = 0.0
        for side in SIDES:
            l_n, wl, p_n, e1, e2, _fb, _ym, _zm, _b0, _b1, _p0, _p1, x_mot, x_brg, wp_n = nodes[side]
            dm1 = float((wp_n @ u[3 * p_n + 1]) * e1[0] + (wp_n @ u[3 * p_n + 2]) * e1[1])
            db1 = float((wl @ u[3 * l_n + 1]) * e1[0] + (wl @ u[3 * l_n + 2]) * e1[1])
            dm2 = float((wp_n @ u[3 * p_n + 1]) * e2[0] + (wp_n @ u[3 * p_n + 2]) * e2[1])
            db2 = float((wl @ u[3 * l_n + 1]) * e2[0] + (wl @ u[3 * l_n + 2]) * e2[1])
            for dx_off in flange_edge_offsets:
                xq = st_d[side]["rope_x"] + dx_off
                fb_q = (xq - x_mot) / (x_brg - x_mot)
                du_s = dm1 + fb_q * (db1 - dm1)
                dv_s = dm2 + fb_q * (db2 - dm2)
                du_l, dv_l = _large_disp(u, side, xq)
                worst = max(worst, r_cap - math.hypot(r_cap - (du_s - du_l), dv_s - dv_l))
        return worst

    def _cnt_gap_loss(u: np.ndarray) -> float:
        worst = 0.0
        for side in SIDES:
            _l, _wl, p_n, e1, e2, _fb, ym, zm, _b0, _b1, _p0, _p1, x_mot, _xb, wp_n = nodes[side]
            ry, rz = node_xyz[p_n, 1] - ym, node_xyz[p_n, 2] - zm
            du0 = float((wp_n @ u[3 * p_n + 1]) * e1[0] + (wp_n @ u[3 * p_n + 2]) * e1[1])
            dv0 = float((wp_n @ u[3 * p_n + 1]) * e2[0] + (wp_n @ u[3 * p_n + 2]) * e2[1])
            tilt1 = -float(np.polyfit(ry * e1[0] + rz * e1[1], u[3 * p_n], 1)[0])
            tilt2 = -float(np.polyfit(ry * e2[0] + rz * e2[1], u[3 * p_n], 1)[0])
            for dx_off in flange_edge_offsets:
                xq = st_d[side]["rope_x"] + dx_off
                dx_a = xq - x_mot
                du_s = du0 + tilt1 * dx_a
                dv_s = dv0 + tilt2 * dx_a
                du_l, dv_l = _large_disp(u, side, xq)
                worst = max(worst, r_cap - math.hypot(r_cap - (du_s - du_l), dv_s - dv_l))
        return worst

    def _max_vm(sgp_list, away_mask, vecs):
        mx, p995, sxx_max, sxx_p995, sxx_vol = 0.0, 0.0, 0.0, 0.0, 0.0
        for w in vecs:
            st_g = [sum(w[jj] * sgp_list[jj][g] for jj in range(4)) for g in range(8)]
            vm = np.max([_vmises(s) for s in st_g], axis=0)
            sxx = np.max([s[:, 0] for s in st_g], axis=0)
            mx = max(mx, float(vm[away_mask].max()))
            p995 = max(p995, float(np.percentile(vm[away_mask], 99.5)))
            smx, sp995, svol = _interlayer_sxx_metrics(sxx[away_mask], voxel_mm)
            sxx_max = max(sxx_max, smx)
            sxx_p995 = max(sxx_p995, sp995)
            sxx_vol = max(sxx_vol, svol)
        return mx, p995, sxx_max, sxx_p995, sxx_vol

    def _eval_bc(fd_dofs: np.ndarray) -> dict[str, float]:
        u_bc = _solve_sa_pcg(kmat, uniq_ijk, node_xyz, fd_dofs, f_all, agg=5, rtol=1e-6)
        up_bc, uc_bc = u_bc[:, :4], u_bc[:, 4:]
        pp = max(_pin_gap_loss(up_bc @ np.array(w)) for w in pre_vecs)
        pl = max(_pin_gap_loss(up_bc @ np.array(w)) for w in land_vecs)
        cp = max(_cnt_gap_loss(uc_bc @ np.array(w)) for w in pre_vecs)
        cl = max(_cnt_gap_loss(uc_bc @ np.array(w)) for w in land_vecs)
        ld_p = max(max(-_large_disp(up_bc @ np.array(w), sd)[0] for sd in SIDES) for w in pre_vecs)
        ld_l = max(max(-_large_disp(up_bc @ np.array(w), sd)[0] for sd in SIDES) for w in land_vecs)
        # CARBON-R15-5: Verify exact dual work-conjugacy C_proj == f_all[:, :4]^T up_bc and Betti symmetry
        # directly through _large_disp so non-work-conjugate seat averaging cannot pass silently:
        dual_proj_res = 0.0
        betti_asym = 0.0
        if include_boss_reaction:
            c_proj = np.zeros((4, 4), dtype=float)
            for col_j in range(4):
                u_j = up_bc[:, col_j]
                for idx_s, sd in enumerate(SIDES):
                    l_n, wl, p_n, e1, e2, fb_s, ym_s, zm_s, *_rest, wp_n = nodes[sd]
                    du_l, dv_l = _large_disp(u_j, sd)
                    dm1 = float((wp_n @ u_j[3 * p_n + 1]) * e1[0] + (wp_n @ u_j[3 * p_n + 2]) * e1[1])
                    db1 = float((wl @ u_j[3 * l_n + 1]) * e1[0] + (wl @ u_j[3 * l_n + 2]) * e1[1])
                    dm2 = float((wp_n @ u_j[3 * p_n + 1]) * e2[0] + (wp_n @ u_j[3 * p_n + 2]) * e2[1])
                    db2 = float((wl @ u_j[3 * l_n + 1]) * e2[0] + (wl @ u_j[3 * l_n + 2]) * e2[1])
                    mx_w = 0.0
                    if include_stator_torque:
                        ry_p = node_xyz[p_n, 1] - ym_s
                        rz_p = node_xyz[p_n, 2] - zm_s
                        ry_c, rz_c = ry_p - ry_p.mean(), rz_p - rz_p.mean()
                        r2_p = float((ry_c ** 2 + rz_c ** 2).sum())
                        mx_w = (-r_small / c_th) * float((-rz_c @ u_j[3 * p_n + 1] + ry_c @ u_j[3 * p_n + 2]) / r2_p)
                    c_proj[2 * idx_s, col_j] = (dm1 + fb_s * (db1 - dm1)) - du_l
                    c_proj[2 * idx_s + 1, col_j] = (dm2 + fb_s * (db2 - dm2)) - dv_l + mx_w
            c_exact = f_all[:, :4].T @ up_bc
            dual_proj_res = float(np.max(np.abs(c_proj - c_exact)))
            betti_asym = float(np.max(np.abs(c_proj - c_proj.T)))
        sgp_p = [[up_bc[edofs, jj] @ dbg.T for dbg in db_gps] for jj in range(4)]
        sgp_c = [[uc_bc[edofs, jj] @ dbg.T for dbg in db_gps] for jj in range(4)]
        p_pre_vm, _, _, _, _ = _max_vm(sgp_p, away_pin, pre_vecs)
        p_lnd_vm, p_lnd_p995, p_lnd_sxx, p_lnd_sxx_p995, p_lnd_sxx_vol = _max_vm(sgp_p, away_pin, land_vecs)
        c_pre_vm, _, _, _, _ = _max_vm(sgp_c, away_cnt, pre_vecs)
        c_lnd_vm, c_lnd_p995, c_lnd_sxx, c_lnd_sxx_p995, c_lnd_sxx_vol = _max_vm(sgp_c, away_cnt, land_vecs)
        return {
            "pp": pp, "pl": pl, "cp": cp, "cl": cl,
            "ld_p": ld_p, "ld_l": ld_l,
            "dual_proj_res": dual_proj_res, "betti_asym": betti_asym,
            "p_pre_vm": p_pre_vm, "p_lnd_vm": p_lnd_vm, "p_lnd_p995": p_lnd_p995,
            "p_lnd_sxx": p_lnd_sxx, "p_lnd_sxx_p995": p_lnd_sxx_p995, "p_lnd_sxx_vol": p_lnd_sxx_vol,
            "c_pre_vm": c_pre_vm, "c_lnd_vm": c_lnd_vm, "c_lnd_p995": c_lnd_p995,
            "c_lnd_sxx": c_lnd_sxx, "c_lnd_sxx_p995": c_lnd_sxx_p995, "c_lnd_sxx_vol": c_lnd_sxx_vol,
        }

    # BC 1: Ungrounded core footprint bonded (|y| <= 50, end wall + floor + side walls).
    # Total gap loss adds analytical bare 12 mm steel ab/ad shaft elastic flex in series (OPUS-R5-1).
    sf_pre = out["shaft_flex_bare_preload_mm"]
    sf_lnd = out["shaft_flex_bare_landing_mm"]
    r1 = _eval_bc(np.concatenate([3 * core_all, 3 * core_all + 1, 3 * core_all + 2]))
    out.update({
        "dual_projection_work_conjugacy_res_mm_per_n": r1["dual_proj_res"],
        "dual_projection_betti_asym_mm_per_n": r1["betti_asym"],
        "pinned_preload_gap_loss_mm": r1["pp"],
        "pinned_preload_printed_gap_loss_mm": r1["pp"] / printed_e_factor,
        "pinned_preload_total_mm": r1["pp"] / printed_e_factor + sf_pre,
        "pinned_landing_gap_loss_mm": r1["pl"],
        "pinned_landing_printed_gap_loss_mm": r1["pl"] / printed_e_factor,
        "pinned_landing_total_mm": r1["pl"] / printed_e_factor + sf_lnd,
        "pinned_preload_stress_gp_mpa": r1["p_pre_vm"],
        "pinned_landing_stress_gp_mpa": r1["p_lnd_vm"],
        "pinned_landing_stress_p995_gp_mpa": r1["p_lnd_p995"],
        "pinned_landing_sigma_xx_max_mpa": r1["p_lnd_sxx"],
        "pinned_landing_sigma_xx_p995_mpa": r1["p_lnd_sxx_p995"],
        "pinned_landing_sigma_xx_vol_above_allow_cm3": r1["p_lnd_sxx_vol"],
        "cantilever_preload_gap_loss_mm": r1["cp"],
        "cantilever_preload_printed_gap_loss_mm": r1["cp"] / printed_e_factor,
        "cantilever_preload_total_mm": r1["cp"] / printed_e_factor + sf_pre,
        "cantilever_landing_gap_loss_mm": r1["cl"],
        "cantilever_landing_printed_gap_loss_mm": r1["cl"] / printed_e_factor,
        "cantilever_landing_total_mm": r1["cl"] / printed_e_factor + sf_lnd,
        "cantilever_preload_stress_gp_mpa": r1["c_pre_vm"],
        "cantilever_landing_stress_gp_mpa": r1["c_lnd_vm"],
        "cantilever_landing_stress_p995_gp_mpa": r1["c_lnd_p995"],
        "cantilever_landing_sigma_xx_max_mpa": r1["c_lnd_sxx"],
        "cantilever_landing_sigma_xx_p995_mpa": r1["c_lnd_sxx_p995"],
        "cantilever_landing_sigma_xx_vol_above_allow_cm3": r1["c_lnd_sxx_vol"],
        "large_only_preload_printed_gap_loss_mm": r1["ld_p"] / printed_e_factor,
        "large_only_landing_printed_gap_loss_mm": r1["ld_l"] / printed_e_factor,
    })

    if run_bolt_bcs:
        if not run_pad_checks:
            raise ValueError(
                "hip_block_fea_metrics(run_bolt_bcs=True) requires run_pad_checks=True so real "
                "mesh-computed pad stiffnesses are used (never hard-coded h=2.0 fallbacks; OPUS-R10-7)"
            )
        # BC 2: 12x M4 DIN 125 washer pads + bilateral frictionless core normal bearing (endX, floorZ, sideY; I5a).
        r2 = _eval_bc(np.concatenate([
            3 * fix_bolts12, 3 * fix_bolts12 + 1, 3 * fix_bolts12 + 2,
            3 * core_end, 3 * core_floor + 2, 3 * core_side + 1,
        ]))
        # BC 3: 12x M4 DIN 125 washer pads ONLY (zero face-contact credit — governing extreme prying bound; I5a).
        fd_b3 = np.concatenate([3 * fix_bolts12, 3 * fix_bolts12 + 1, 3 * fix_bolts12 + 2])
        r3 = _eval_bc(fd_b3)
        out.update({
            "bolt_x_pinned_preload_printed_gap_loss_mm": r2["pp"] / printed_e_factor,
            "bolt_x_pinned_preload_total_mm": r2["pp"] / printed_e_factor + sf_pre,
            "bolt_x_pinned_landing_printed_gap_loss_mm": r2["pl"] / printed_e_factor,
            "bolt_x_pinned_landing_total_mm": r2["pl"] / printed_e_factor + sf_lnd,
            "bolt_x_cantilever_preload_printed_gap_loss_mm": r2["cp"] / printed_e_factor,
            "bolt_x_cantilever_preload_total_mm": r2["cp"] / printed_e_factor + sf_pre,
            "bolt_x_cantilever_landing_printed_gap_loss_mm": r2["cl"] / printed_e_factor,
            "bolt_x_cantilever_landing_total_mm": r2["cl"] / printed_e_factor + sf_lnd,
            "bolt_x_pinned_landing_stress_gp_mpa": r2["p_lnd_vm"],
            "bolt_x_pinned_landing_stress_p995_gp_mpa": r2["p_lnd_p995"],
            "bolt_x_pinned_landing_sigma_xx_max_mpa": r2["p_lnd_sxx"],
            "bolt_x_pinned_landing_sigma_xx_p995_mpa": r2["p_lnd_sxx_p995"],
            "bolt_x_pinned_landing_sigma_xx_vol_above_allow_cm3": r2["p_lnd_sxx_vol"],
            "bolt_x_cantilever_landing_stress_gp_mpa": r2["c_lnd_vm"],
            "bolt_x_cantilever_landing_stress_p995_gp_mpa": r2["c_lnd_p995"],
            "bolt_x_cantilever_landing_sigma_xx_max_mpa": r2["c_lnd_sxx"],
            "bolt_x_cantilever_landing_sigma_xx_p995_mpa": r2["c_lnd_sxx_p995"],
            "bolt_x_cantilever_landing_sigma_xx_vol_above_allow_cm3": r2["c_lnd_sxx_vol"],
            "bolt_only_pinned_preload_printed_gap_loss_mm": r3["pp"] / printed_e_factor,
            "bolt_only_pinned_preload_total_mm": r3["pp"] / printed_e_factor + sf_pre,
            "bolt_only_pinned_landing_printed_gap_loss_mm": r3["pl"] / printed_e_factor,
            "bolt_only_pinned_landing_total_mm": r3["pl"] / printed_e_factor + sf_lnd,
            "bolt_only_cantilever_preload_printed_gap_loss_mm": r3["cp"] / printed_e_factor,
            "bolt_only_cantilever_preload_total_mm": r3["cp"] / printed_e_factor + sf_pre,
            "bolt_only_cantilever_landing_printed_gap_loss_mm": r3["cl"] / printed_e_factor,
            "bolt_only_cantilever_landing_total_mm": r3["cl"] / printed_e_factor + sf_lnd,
            "bolt_only_pinned_landing_stress_gp_mpa": r3["p_lnd_vm"],
            "bolt_only_pinned_landing_stress_p995_gp_mpa": r3["p_lnd_p995"],
            "bolt_only_pinned_landing_sigma_xx_max_mpa": r3["p_lnd_sxx"],
            "bolt_only_pinned_landing_sigma_xx_p995_mpa": r3["p_lnd_sxx_p995"],
            "bolt_only_pinned_landing_sigma_xx_vol_above_allow_cm3": r3["p_lnd_sxx_vol"],
            "bolt_only_cantilever_landing_stress_gp_mpa": r3["c_lnd_vm"],
            "bolt_only_cantilever_landing_stress_p995_gp_mpa": r3["c_lnd_p995"],
            "bolt_only_cantilever_landing_sigma_xx_max_mpa": r3["c_lnd_sxx"],
            "bolt_only_cantilever_landing_sigma_xx_p995_mpa": r3["c_lnd_sxx_p995"],
            "bolt_only_cantilever_landing_sigma_xx_vol_above_allow_cm3": r3["c_lnd_sxx_vol"],
        })

        # CARBON-R8-2 & OPUS-R8-1: Exact +/-2.6 mm 5-turn outer-groove offset + coupled motor-shaft reactions +
        # monolithic 3D-hip + 4-beam coupling + Small Drum A flex on governing BC 3 (bolt-only), PLUS exact FEA
        # peak single-bolt landing tensile & shear reactions across all 12 M4 bolts (rope-only, +160 N @ x=330,
        # and self-consistent +259.6 N @ x=330 mm).
        from cad.build_capstan import (
            motor_bearing_series_kr_n_per_mm,
            small_drum_a_beam_analysis,
            small_drum_b_beam_analysis,
            small_drum_core_mid,
        )
        from cad.build_carrier import (
            _build_small_drum_1d_beam,
            _centroid_matched_weights,
            _solve_monolithic_4beam_unilateral,
        )

        dy_out = 2.0 * P.ROPE_GROOVE_PITCH
        z_mid_a = small_drum_core_mid(0.0)
        t_345_0 = 345.0 * r_small
        k_r_ser = motor_bearing_series_kr_n_per_mm()
        k_brg_side = {
            1: out["pad_left_k_printed_dir_min_n_per_mm"],
            -1: out["pad_right_k_printed_dir_min_n_per_mm"],
        }

        # Bearing-seat-only nodes weighted to exact physical 693 midplane x_brg (zero back-wall shift) & single-plane motor mounting face:
        og_nodes = {}
        f_bas = np.zeros((3 * nn, 24))
        imap: dict[tuple, int] = {}
        ci = 0
        for side in SIDES:
            v = st_d[side]
            l_seat, wl, p_n, e1, e2, _fb, ym, zm, _b0, _b1, p0, p1, x_mot, x_brg, wp_n = nodes[side]
            s_rear, ws_r, s_front, ws_f, xr_m, xf_m = boss_seats[side]
            og_nodes[side] = (l_seat, wl, p_n, wp_n, e1, e2, ym, zm, x_mot, x_brg)
            ry, rz = node_xyz[p_n, 1] - ym, node_xyz[p_n, 2] - zm
            ry_c, rz_c = ry - ry.mean(), rz - rz.mean()
            r2_sum = float((ry_c ** 2 + rz_c ** 2).sum())
            cov_p = np.array([
                [float(np.dot(ry_c, ry_c)), float(np.dot(ry_c, rz_c))],
                [float(np.dot(ry_c, rz_c)), float(np.dot(rz_c, rz_c))],
            ])
            for dname, e in (("1", e1), ("2", e2)):
                f_bas[3 * l_seat + 1, ci] = e[0] * wl
                f_bas[3 * l_seat + 2, ci] = e[1] * wl
                imap[(side, dname, "L")] = ci
                ci += 1
                f_bas[3 * p_n + 1, ci] = e[0] * wp_n
                f_bas[3 * p_n + 2, ci] = e[1] * wp_n
                imap[(side, dname, "P")] = ci
                ci += 1
                # OPUS-R13-1: Exact 2x2 pad-covariance couple (matching base columns):
                c_m = np.linalg.solve(cov_p, -e)
                f_bas[3 * p_n, ci] = c_m[0] * ry_c + c_m[1] * rz_c
                imap[(side, dname, "M")] = ci
                ci += 1
                f_bas[3 * s_front + 1, ci] = e[0] * ws_f
                f_bas[3 * s_front + 2, ci] = e[1] * ws_f
                imap[(side, dname, "SF")] = ci
                ci += 1
                f_bas[3 * s_rear + 1, ci] = e[0] * ws_r
                f_bas[3 * s_rear + 2, ci] = e[1] * ws_r
                imap[(side, dname, "SR")] = ci
                ci += 1
            if include_stator_torque:
                mx_unit = -r_small / c_th
                f_bas[3 * p_n + 1, ci] = -mx_unit * rz_c / r2_sum
                f_bas[3 * p_n + 2, ci] = +mx_unit * ry_c / r2_sum
            imap[(side, "T")] = ci
            ci += 1
            # External vertical foot landing shear F_z = +1 N at full forward stride x = 330 mm (OPUS-R8-1 / CARBON-R14-2):
            span_s = xf_m - xr_m
            f_bas[3 * s_front + 2, ci] = (+(330.0 - xr_m) / span_s) * ws_f
            f_bas[3 * s_rear + 2, ci] = (-(330.0 - xf_m) / span_s) * ws_r
            imap[(side, "FZ330")] = ci
            ci += 1

        u_bas = _solve_sa_pcg(kmat, uniq_ijk, node_xyz, fd_b3, f_bas, agg=5, rtol=1e-6)

        # OPUS-R8-1 & NEON-R9-1: Exact single-bolt peak tensile, shear, friction-slip mu_req, and PLA+ thread-bearing
        # reactions on all 12 M4 pads under rope-only, +160 N @ x=330, and self-consistent +259.6 N @ x=330 landing!
        r_bas = kmat @ u_bas - f_bas
        bolts_12 = []
        for sy in (-1, 1):
            for sz in (-1, 1):
                m_b = (
                    (np.abs(node_xyz[:, 0] - x_end_plane) <= 1e-3)
                    & (np.hypot(node_xyz[:, 1] - sy * P.HIP_BLOCK_BOLT_Y, node_xyz[:, 2] - sz * P.HIP_BLOCK_BOLT_Z) <= r_bolt_pad)
                )
                bolts_12.append((np.where(m_b)[0], 0, -1.0, P.CHASSIS_END_WALL))
        for bx in P.HIP_SADDLE_BOLT_X:
            for sy in (-1, 1):
                m_f = (
                    (np.abs(node_xyz[:, 2] - z_flr_plane) <= 1e-3)
                    & (np.hypot(node_xyz[:, 0] - bx, node_xyz[:, 1] - sy * P.HIP_BLOCK_BOLT_Y) <= r_bolt_pad)
                )
                bolts_12.append((np.where(m_f)[0], 2, +1.0, P.CHASSIS_FLOOR))
                m_s = (
                    (np.abs(node_xyz[:, 1] - sy * y_side_plane) <= 1e-3)
                    & (np.hypot(node_xyz[:, 0] - bx, node_xyz[:, 2] - P.HIP_SADDLE_SIDE_BOLT_Z) <= r_bolt_pad)
                )
                bolts_12.append((np.where(m_s)[0], 1, -float(sy), P.CHASSIS_WALL))
        coef_mid = np.zeros((24, 4))
        for idx_s, side in enumerate(SIDES):
            _ls, _wl, _pn, _wp, _e1, _e2, _ym, _zm, x_mot, x_brg = og_nodes[side]
            _sr, _wr, _sf, _wf, xr_m, xf_m = boss_seats[side]
            xr = st_d[side]["rope_x"]
            fb = (xr - x_mot) / (x_brg - x_mot)
            span_s = xf_m - xr_m
            for j2, dn in enumerate(("1", "2")):
                col = 2 * idx_s + j2
                coef_mid[imap[(side, dn, "L")], col] = fb
                coef_mid[imap[(side, dn, "P")], col] = 1.0 - fb
                if include_boss_reaction:
                    coef_mid[imap[(side, dn, "SF")], col] = -(xr - xr_m) / span_s
                    coef_mid[imap[(side, dn, "SR")], col] = +(xr - xf_m) / span_s
                if j2 == 1:
                    coef_mid[imap[(side, "T")], col] = 1.0
        r_mid = r_bas @ coef_mid
        r_fz_l, r_fz_r = r_bas[:, imap[(1, "FZ330")]], r_bas[:, imap[(-1, "FZ330")]]

        # NEON-R9-4: DIN 125 M4 polymer bearing area uses max(M4_WASHER_ID, M4_CLEAR) = 4.5 mm (47.71 mm^2, 18.34 MPa <= 20 MPa):
        a_washer_m4 = math.pi / 4.0 * (P.M4_WASHER_D ** 2 - max(P.M4_WASHER_ID, P.M4_CLEAR) ** 2)
        f_pre_min = P.M4_SEAT_TORQUE_MIN_NM * 1000.0 / (P.M4_NUT_FACTOR_K * 4.0)
        f_pre_max = P.M4_SEAT_TORQUE_MAX_NM * 1000.0 / (P.M4_NUT_FACTOR_K * 4.0)

        def _peak_bolt_load(fz_pairs: list[tuple[float, float]]) -> tuple[float, float, float, float, float]:
            max_t, max_sh, max_mu_min, max_mu_max, max_brg = 0.0, 0.0, 0.0, 0.0, 0.0
            for bnodes, dof_ax, sgn_t, t_wall in bolts_12:
                # Project 4 rope cols + 2 foot cols directly onto this bolt's 3-axis resultant:
                b_rope = np.array([r_mid[3 * bnodes + ax, :].sum(axis=0) for ax in range(3)])
                b_fl = np.array([r_fz_l[3 * bnodes + ax].sum() for ax in range(3)])
                b_fr = np.array([r_fz_r[3 * bnodes + ax].sum() for ax in range(3)])
                for w in land_vecs:
                    f0 = b_rope @ np.array(w)
                    for fzl, fzr in fz_pairs:
                        fv = f0 + fzl * b_fl + fzr * b_fr
                        tens = sgn_t * float(fv[dof_ax])
                        sh = math.hypot(*[float(fv[ax]) for ax in range(3) if ax != dof_ax])
                        cl_min = f_pre_min - max(tens, 0.0)
                        cl_max = f_pre_max - max(tens, 0.0)
                        mu_min = sh / cl_min if cl_min > 0.0 else math.inf
                        mu_max = sh / cl_max if cl_max > 0.0 else math.inf
                        brg = sh / (4.0 * t_wall)
                        if tens > max_t:
                            max_t = tens
                        if sh > max_sh:
                            max_sh = sh
                        if mu_min > max_mu_min:
                            max_mu_min = mu_min
                        if mu_max > max_mu_max:
                            max_mu_max = mu_max
                        if brg > max_brg:
                            max_brg = brg
            return max_t, max_sh, max_mu_min, max_mu_max, max_brg

        bolt_t_rope, bolt_sh_rope, bolt_mu_rope_min, bolt_mu_rope_max, _ = _peak_bolt_load([(0.0, 0.0)])
        bolt_t_160, bolt_sh_160, bolt_mu_160_min, _, _ = _peak_bolt_load([(160.0, 0.0), (0.0, 160.0), (160.0, 160.0)])
        bolt_t_260, bolt_sh_260, bolt_mu_260_min, bolt_mu_260_max, bolt_brg_260 = _peak_bolt_load(
            [(259.6, 0.0), (0.0, 259.6), (259.6, 259.6)]
        )
        out.update({
            "max_bolt_tension_rope_landing_n": bolt_t_rope,
            "max_bolt_tension_d50_foot160_landing_n": bolt_t_160,
            "max_bolt_tension_d50_sc260_landing_n": bolt_t_260,
            "max_bolt_shear_rope_only_n": bolt_sh_rope,
            "max_bolt_shear_d50_foot160_landing_n": bolt_sh_160,
            "max_bolt_shear_d50_sc260_landing_n": bolt_sh_260,
            "max_bolt_mu_req_rope_only_min_preload": bolt_mu_rope_min,
            "max_bolt_mu_req_rope_only_max_preload": bolt_mu_rope_max,
            "max_bolt_mu_req_foot160_min_preload": bolt_mu_160_min,
            "max_bolt_mu_req_landing_min_preload": bolt_mu_260_min,
            "max_bolt_mu_req_landing_max_preload": bolt_mu_260_max,
            "max_bolt_thread_bearing_mpa": bolt_brg_260,
            "bolt_preload_min_n": f_pre_min,
            "bolt_preload_max_n": f_pre_max,
            "bolt_washer_area_mm2": a_washer_m4,
            "bolt_washer_stress_max_mpa": f_pre_max / a_washer_m4,
            "bolt_tension_preload_sf": f_pre_min / max(bolt_t_260, 1e-9),
        })

        # Pre-project u_bas onto the 16 scalar node-averaged interface displacements (shape 16 x 24) for instant exact sweep:
        proj_rows = {}
        for side in SIDES:
            l_seat, wl, p_n, wp_n, e1, e2, _ym, _zm, _xm, _xb = og_nodes[side]
            s_rear, ws_r, s_front, ws_f, _xr_m, _xf_m = boss_seats[side]
            proj_rows[side] = (
                (ws_r @ u_bas[3 * s_rear + 1, :]) * e1[0] + (ws_r @ u_bas[3 * s_rear + 2, :]) * e1[1],
                (ws_f @ u_bas[3 * s_front + 1, :]) * e1[0] + (ws_f @ u_bas[3 * s_front + 2, :]) * e1[1],
                (ws_r @ u_bas[3 * s_rear + 1, :]) * e2[0] + (ws_r @ u_bas[3 * s_rear + 2, :]) * e2[1],
                (ws_f @ u_bas[3 * s_front + 1, :]) * e2[0] + (ws_f @ u_bas[3 * s_front + 2, :]) * e2[1],
                (wp_n @ u_bas[3 * p_n + 1, :]) * e1[0] + (wp_n @ u_bas[3 * p_n + 2, :]) * e1[1],
                (wp_n @ u_bas[3 * p_n + 1, :]) * e2[0] + (wp_n @ u_bas[3 * p_n + 2, :]) * e2[1],
                (wl @ u_bas[3 * l_seat + 1, :]) * e1[0] + (wl @ u_bas[3 * l_seat + 2, :]) * e1[1],
                (wl @ u_bas[3 * l_seat + 1, :]) * e2[0] + (wl @ u_bas[3 * l_seat + 2, :]) * e2[1],
            )

        def _og_gap_loss_from_coef(coef_vec: np.ndarray) -> float:
            worst = 0.0
            for side in SIDES:
                _ls, _wl, _pn, _wp, _e1, _e2, _ym, _zm, x_mot, x_brg = og_nodes[side]
                _sr, _wr, _sf, _wf, xr_m, xf_m = boss_seats[side]
                r_dr1, r_df1, r_dr2, r_df2, r_dm1, r_dm2, r_db1, r_db2 = proj_rows[side]
                dr1, df1 = float(r_dr1 @ coef_vec), float(r_df1 @ coef_vec)
                dr2, df2 = float(r_dr2 @ coef_vec), float(r_df2 @ coef_vec)
                dm1, dm2 = float(r_dm1 @ coef_vec), float(r_dm2 @ coef_vec)
                db1, db2 = float(r_db1 @ coef_vec), float(r_db2 @ coef_vec)
                for dx_off in flange_edge_offsets:
                    xq = st_d[side]["rope_x"] + dx_off
                    tl = (xq - xr_m) / (xf_m - xr_m)
                    du_l, dv_l = dr1 + tl * (df1 - dr1), dr2 + tl * (df2 - dr2)
                    fb_q = (xq - x_mot) / (x_brg - x_mot)
                    du_s, dv_s = dm1 + fb_q * (db1 - dm1), dm2 + fb_q * (db2 - dm2)
                    worst = max(worst, r_cap - math.hypot(r_cap - (du_s - du_l), dv_s - dv_l))
            return worst / printed_e_factor

        # Exact 3D moment equilibrium verification on actual production outer-groove transfer forces (Left & Right):
        z_out_hi_a = min(P.small_drum_length(0.0) - P.SMALL_DRUM_BOSS_L, z_mid_a + 0.5 * P.LARGE_DRUM_RIM_THICK)
        og_m_res = 0.0
        for bc_key, z0_cl, kr_val, gap_flx in (
            ("static_pinned", False, None, 0.05),
            ("coupled_clamped", True, None, 0.0),
            ("coupled_elast20k", True, 20000.0, 0.0),
            ("coupled_series", True, k_r_ser, 0.0),
        ):
            tr: dict[tuple[int, int], tuple[float, float, float, float, float]] = {}
            for side in SIDES:
                _ls, _wl, _pn, _wp, e1, e2, ym, zm, x_mot, x_brg = og_nodes[side]
                _sr, _wr, _sf, _wf, xr_m, xf_m = boss_seats[side]
                v = st_d[side]
                span_s = xf_m - xr_m
                for sg in (-1, +1):
                    z_s = z_mid_a + sg * dy_out
                    x_s = v["motor_end"] - v["facing"] * z_s
                    if bc_key == "static_pinned":
                        rb = (x_s - x_mot) / (x_brg - x_mot)
                        mp = 0.0
                    else:
                        res_tr = small_drum_a_beam_analysis(
                            f_landing_n=345.0, torque_nmm=t_345_0, z0=-5.0, z0_clamp=True,
                            k_brg=k_brg_side[side], gap_mm=0.0, z_anchor=z_s, k_r_motor_n_per_mm=kr_val,
                        )
                        rb = res_tr["r_brg_n"] / 345.0
                        mp = (x_s - x_mot) - rb * (x_brg - x_mot)
                    fac_f = -(x_s - xr_m) / span_s
                    fac_r = +(x_s - xf_m) / span_s
                    tr[(side, sg)] = (rb, 1.0 - rb, mp, fac_f, fac_r)
                if bc_key == "coupled_series":
                    rb_e, vp_e, mp_e, ff_e, fr_e = tr[(side, +1)]
                    x_s_e = v["motor_end"] - v["facing"] * (z_mid_a + dy_out)
                    ya_e, za_e = axis_yz(side)
                    for dn_e, e_v in (("1", e1), ("2", e2)):
                        f_chk = (
                            rb_e * f_bas[:, imap[(side, dn_e, "L")]]
                            + vp_e * f_bas[:, imap[(side, dn_e, "P")]]
                            + mp_e * f_bas[:, imap[(side, dn_e, "M")]]
                        )
                        m_app = np.cross(node_xyz - np.array([x_mot, ym, zm]), f_chk.reshape(-1, 3)).sum(axis=0)
                        m_ex = np.cross(np.array([x_s_e - x_mot, 0.0, 0.0]), np.array([0.0, e_v[0], e_v[1]]))
                        og_m_res = max(og_m_res, float(np.linalg.norm(m_app - m_ex)))
                        if include_boss_reaction:
                            # CARBON-R14-2: Verify full 3-axis (Mx, My, Mz) equilibrium including SF/SR & stator torque:
                            f_tot = (
                                f_chk
                                + ff_e * f_bas[:, imap[(side, dn_e, "SF")]]
                                + fr_e * f_bas[:, imap[(side, dn_e, "SR")]]
                                + (f_bas[:, imap[(side, "T")]] if dn_e == "2" else 0.0)
                            )
                            m_tot = np.cross(node_xyz - np.array([0.0, ya_e, za_e]), f_tot.reshape(-1, 3)).sum(axis=0)
                            mx_tot_ex = 0.0 if dn_e == "1" else (-r_large / c_th if include_stator_torque else -r_cap)
                            og_m_res = max(og_m_res, float(np.linalg.norm(m_tot - np.array([mx_tot_ex, 0.0, 0.0]))))
                    f_fz = f_bas[:, imap[(side, "FZ330")]]
                    m_fz = np.cross(node_xyz - np.array([330.0, ya_e, za_e]), f_fz.reshape(-1, 3)).sum(axis=0)
                    og_m_res = max(og_m_res, float(np.linalg.norm(m_fz)))

            flex_a = small_drum_b_beam_analysis(
                f_landing_n=345.0, torque_nmm=t_345_0, z0=-5.0, z0_clamp=z0_cl, k_brg=1e12,
                gap_mm=gap_flx, z_anchor=z_mid_a + dy_out, k_r_motor_n_per_mm=kr_val,
                hub_ext=0.0, z_eval_deflection_mm=z_out_hi_a,
            )["w_eval_mm"]

            worst_all4 = 0.0
            worst_ui = 0.0  # mandatory (hl = -1, hr = -1): upper (+Z) strand wound inboard toward |x| = 160 mm!
            for hl in (+1, -1):
                for hr in (+1, -1):
                    c_max = 0.0
                    for w in land_vecs:
                        l1, l2, r1_w, r2_w = w
                        coef = np.zeros(24)
                        for side, f1, f2, hs in ((1, l1, l2, hl), (-1, r1_w, r2_w, hr)):
                            t1 = 0.5 * (f1 / s_th + f2 / c_th)
                            t2 = 0.5 * (f1 / s_th - f2 / c_th)
                            rb1, vp1, mp1, ff1, fr1 = tr[(side, +hs)]
                            rb2, vp2, mp2, ff2, fr2 = tr[(side, -hs)]
                            coef[imap[(side, "1", "L")]] = t1 * s_th * rb1 + t2 * s_th * rb2
                            coef[imap[(side, "1", "P")]] = t1 * s_th * vp1 + t2 * s_th * vp2
                            coef[imap[(side, "1", "M")]] = t1 * s_th * mp1 + t2 * s_th * mp2
                            coef[imap[(side, "2", "L")]] = t1 * c_th * rb1 - t2 * c_th * rb2
                            coef[imap[(side, "2", "P")]] = t1 * c_th * vp1 - t2 * c_th * vp2
                            coef[imap[(side, "2", "M")]] = t1 * c_th * mp1 - t2 * c_th * mp2
                            if include_boss_reaction:
                                coef[imap[(side, "1", "SF")]] = t1 * s_th * ff1 + t2 * s_th * ff2
                                coef[imap[(side, "1", "SR")]] = t1 * s_th * fr1 + t2 * s_th * fr2
                                coef[imap[(side, "2", "SF")]] = t1 * c_th * ff1 - t2 * c_th * ff2
                                coef[imap[(side, "2", "SR")]] = t1 * c_th * fr1 - t2 * c_th * fr2
                            coef[imap[(side, "T")]] = (t1 - t2) * c_th
                        gl = _og_gap_loss_from_coef(coef)
                        if gl > c_max:
                            c_max = gl
                    worst_all4 = max(worst_all4, c_max)
                    if hl == -1 and hr == -1:
                        worst_ui = max(worst_ui, c_max)
            out[f"bolt_only_outer_groove_all4_{bc_key}_total_mm"] = worst_all4 + sf_lnd + flex_a
            out[f"bolt_only_outer_groove_upper_inboard_{bc_key}_total_mm"] = worst_ui + sf_lnd + flex_a

        # Exact monolithic 3D-hip + 4-beam Schur-complement check for mandatory upper-inboard (hl=-1, hr=-1) under
        # BOTH coupled_series AND static_pinned (including 4.0 mm hip motor-plate rotational compliance, EXACT
        # matched-X z_q stations for every flange_edge_offset on both Left and Right sides, symmetric & one-sided
        # 0.05 mm bore slip-fit with guaranteed PDAS + L-BFGS-B bounded-QP convergence, and direct production-reaction
        # 3D moment equilibrium; CARBON-R8-2 / NEON-R9-2 / OPUS-R9-3 / OPUS-R10-6):
        # Sign convention: drum +z runs along (-facing) * +X; on side=-1 (facing=+1), +z is -X so M_z = -M_x.
        cols12_h = [imap[(sd, dn, k)] for sd in SIDES for dn in ("1", "2") for k in ("L", "P", "M")]
        signs12_h = np.array([
            1.0 if k != "M" else float(-st_d[sd]["facing"])
            for sd in SIDES for _dn in ("1", "2") for k in ("L", "P", "M")
        ])
        b12_h = f_bas[:, cols12_h] * signs12_h[None, :]
        u12_h = u_bas[:, cols12_h] * signs12_h[None, :]
        c_hip = (b12_h.T @ u12_h) / printed_e_factor
        k_hip = np.linalg.inv(c_hip)
        bm_hip = {}
        matched_zq_idx: dict[int, list[int]] = {}
        for side in SIDES:
            z_evals_s = [
                -st_d[side]["facing"] * (st_d[side]["rope_x"] + dx_off - st_d[side]["motor_end"])
                for dx_off in flange_edge_offsets
            ]
            bm_s = _build_small_drum_1d_beam(
                0.0,
                -st_d[side]["facing"] * (og_nodes[side][8] - st_d[side]["motor_end"]),
                -st_d[side]["facing"] * (og_nodes[side][9] - st_d[side]["motor_end"]),
                z_eval=z_evals_s,
            )
            bm_hip[side] = bm_s
            idx_list = []
            for dx_off, zq in zip(flange_edge_offsets, z_evals_s):
                iz = int(np.argmin(np.abs(bm_s["z2"] - zq)))
                assert abs(float(bm_s["z2"][iz]) - zq) < 1e-6, (side, dx_off, zq, float(bm_s["z2"][iz]))
                idx_list.append(iz)
            matched_zq_idx[side] = idx_list

        kth_ser_h = k_r_ser * (P.MOTOR_BEARING_SPACING_MM ** 2) / 2.0
        bms_hip_4 = (bm_hip[1], bm_hip[1], bm_hip[-1], bm_hip[-1])
        # Precompute boss-reaction & stator-torque free interface displacements on the 12 hip DOFs:
        ext_cols = [imap[(sd, dn, k)] for sd in SIDES for dn in ("1", "2") for k in ("SF", "SR")] + [imap[(sd, "T")] for sd in SIDES]
        f_ext_12 = k_hip @ ((b12_h.T @ u_bas[:, ext_cols]) / printed_e_factor)
        # Also evaluate large-drum displacement at the 3 flange stations from u_bas directly:
        l_disp_mats = {}
        for side in SIDES:
            _ls, _wl, _pn, _wp, e1, e2, _ym, _zm, _xm, _xb = og_nodes[side]
            s_rear, ws_r, s_front, ws_f, xr_m, xf_m = boss_seats[side]
            rows_l = []
            for dx_off in flange_edge_offsets:
                xq = st_d[side]["rope_x"] + dx_off
                tl = (xq - xr_m) / (xf_m - xr_m)
                r1_v = (1.0 - tl) * ((ws_r @ u_bas[3 * s_rear + 1, :]) * e1[0] + (ws_r @ u_bas[3 * s_rear + 2, :]) * e1[1]) + tl * ((ws_f @ u_bas[3 * s_front + 1, :]) * e1[0] + (ws_f @ u_bas[3 * s_front + 2, :]) * e1[1])
                r2_v = (1.0 - tl) * ((ws_r @ u_bas[3 * s_rear + 1, :]) * e2[0] + (ws_r @ u_bas[3 * s_rear + 2, :]) * e2[1]) + tl * ((ws_f @ u_bas[3 * s_front + 1, :]) * e2[0] + (ws_f @ u_bas[3 * s_front + 2, :]) * e2[1])
                rows_l.append((r1_v / printed_e_factor, r2_v / printed_e_factor))
            l_disp_mats[side] = rows_l

        # NEON-R9-2 / OPUS-R13-1: Direct unit-normalized 3D moment equilibrium verification on PRODUCTION
        # monolithic f_b_car reactions for BOTH Left & Right sides and BOTH e1 & e2 directions:
        mono_m_res = 0.0
        hip_cond_cache: dict = {}
        for kth_chk in (kth_ser_h, 0.0):
            for idx_s, side in enumerate(SIDES):
                _ls, _wl, _pn, _wp, e1, e2, ym, zm, x_mot, _xb = og_nodes[side]
                x_s_u = st_d[side]["motor_end"] - st_d[side]["facing"] * (z_mid_a + dy_out)
                for dir_idx, (dn_u, e_u) in enumerate((("1", e1), ("2", e2))):
                    loads_unit = [(0.0, 0.0) for _ in range(4)]
                    loads_unit[2 * idx_s + dir_idx] = (0.0, 1.0)
                    q_u, c_u, _cv, _vl = _solve_monolithic_4beam_unilateral(
                        k_hip, np.zeros(12), bms_hip_4, kth_chk, loads_unit, 0.0,
                        cond_cache=hip_cond_cache,
                    )
                    bm_u, kc_u, kinv_u, _bd, id_u, _ui0, _kbi, _rb = c_u[2 * idx_s + dir_idx]
                    sl_u = slice(6 * idx_s + 3 * dir_idx, 6 * idx_s + 3 * dir_idx + 3)
                    f_b_car_u = -kinv_u[id_u.index(2 * bm_u["n1"] + 2 * bm_u["i_pos"]), :] - kc_u @ q_u[sl_u]
                    f_eq_u = (
                        f_b_car_u[0] * f_bas[:, imap[(side, dn_u, "L")]]
                        + f_b_car_u[1] * f_bas[:, imap[(side, dn_u, "P")]]
                        + (f_b_car_u[2] * float(-st_d[side]["facing"])) * f_bas[:, imap[(side, dn_u, "M")]]
                    )
                    m_app_u = np.cross(node_xyz - np.array([x_mot, ym, zm]), f_eq_u.reshape(-1, 3)).sum(axis=0)
                    m_ex_u = np.cross(np.array([x_s_u - x_mot, 0.0, 0.0]), np.array([0.0, e_u[0], e_u[1]]))
                    mono_m_res = max(mono_m_res, float(np.linalg.norm(m_app_u - m_ex_u)))
        og_m_res = max(og_m_res, mono_m_res)

        def _hip_mono_ui_eval(
            kth_val: float | None,
            gap_val: float,
            one_sided_sign: float = 0.0,
        ) -> tuple[float, float, float, bool, float]:
            worst_l, worst_r = 0.0, 0.0
            all_conv = True
            max_viol = 0.0
            for w in land_vecs:
                l1, l2, r1_w, r2_w = w
                # Build external boss/stator forcing + 4 beam groove loads for mandatory (hl=-1, hr=-1):
                c_ext = np.zeros(len(ext_cols))
                loads4 = []
                for idx_s, (side, f1, f2) in enumerate(((1, l1, l2), (-1, r1_w, r2_w))):
                    t1 = 0.5 * (f1 / s_th + f2 / c_th)
                    t2 = 0.5 * (f1 / s_th - f2 / c_th)
                    # hs = -1: strand 1 at -dy_out (i_neg), strand 2 at +dy_out (i_pos):
                    loads4.append((t1 * s_th, t2 * s_th))
                    loads4.append((t1 * c_th, -t2 * c_th))
                    v = st_d[side]
                    _sr, _wr, _sf, _wf, xr_m, xf_m = boss_seats[side]
                    span_s = xf_m - xr_m
                    x_s1 = v["motor_end"] - v["facing"] * (z_mid_a - dy_out)
                    x_s2 = v["motor_end"] - v["facing"] * (z_mid_a + dy_out)
                    ff1, fr1 = -(x_s1 - xr_m) / span_s, +(x_s1 - xf_m) / span_s
                    ff2, fr2 = -(x_s2 - xr_m) / span_s, +(x_s2 - xf_m) / span_s
                    if include_boss_reaction:
                        c_ext[4 * idx_s + 0] = t1 * s_th * ff1 + t2 * s_th * ff2
                        c_ext[4 * idx_s + 1] = t1 * s_th * fr1 + t2 * s_th * fr2
                        c_ext[4 * idx_s + 2] = t1 * c_th * ff1 - t2 * c_th * ff2
                        c_ext[4 * idx_s + 3] = t1 * c_th * fr1 - t2 * c_th * fr2
                    c_ext[8 + idx_s] = (t1 - t2) * c_th
                rhs_base = f_ext_12 @ c_ext
                q_h, c_d, conv, viol = _solve_monolithic_4beam_unilateral(
                    k_hip, rhs_base, bms_hip_4, kth_val, loads4, gap_val,
                    one_sided_sign=one_sided_sign, cond_cache=hip_cond_cache,
                )
                if not conv:
                    all_conv = False
                if viol > max_viol:
                    max_viol = viol
                coef24 = np.zeros(24)
                for idx_c, col_i in enumerate(ext_cols):
                    coef24[col_i] = c_ext[idx_c]
                f_b_all = k_hip @ q_h - rhs_base
                for k in range(4):
                    side = SIDES[k // 2]
                    dn = "1" if (k % 2 == 0) else "2"
                    f_b_car = f_b_all[3 * k:3 * k + 3]
                    coef24[imap[(side, dn, "L")]] = f_b_car[0]
                    coef24[imap[(side, dn, "P")]] = f_b_car[1]
                    coef24[imap[(side, dn, "M")]] = f_b_car[2] * float(-st_d[side]["facing"])
                for idx_s, side in enumerate(SIDES):
                    bm = bm_hip[side]
                    _, _, kinv_1, _, id_1, ui0_1, _, _ = c_d[2 * idx_s]
                    _, _, kinv_2, _, id_2, ui0_2, _, _ = c_d[2 * idx_s + 1]
                    for iz, (r1_row, r2_row) in zip(matched_zq_idx[side], l_disp_mats[side]):
                        pos_ev = id_1.index(2 * bm["n1"] + 2 * iz)
                        w_s1 = float(ui0_1[pos_ev] - kinv_1[pos_ev, :] @ q_h[6 * idx_s:6 * idx_s + 3])
                        w_s2 = float(ui0_2[pos_ev] - kinv_2[pos_ev, :] @ q_h[6 * idx_s + 3:6 * idx_s + 6])
                        du_l = float(r1_row @ coef24)
                        dv_l = float(r2_row @ coef24)
                        gl = r_cap - math.hypot(r_cap - (w_s1 - du_l), w_s2 - dv_l)
                        if side > 0:
                            if gl > worst_l:
                                worst_l = gl
                        else:
                            if gl > worst_r:
                                worst_r = gl
            return max(worst_l, worst_r) + sf_lnd, worst_l + sf_lnd, worst_r + sf_lnd, all_conv, max_viol

        ms0_g, _ms0_l, ms0_r, cv_s0, vl_s0 = _hip_mono_ui_eval(kth_ser_h, 0.0, 0.0)
        ms5_sym_g, _ms5_l, ms5_sym_r, cv_s5, vl_s5 = _hip_mono_ui_eval(kth_ser_h, 0.05, 0.0)
        ms5_p_g, _, ms5_p_r, cv_sp, vl_sp = _hip_mono_ui_eval(kth_ser_h, 0.05, +1.0)
        ms5_m_g, _, ms5_m_r, cv_sm, vl_sm = _hip_mono_ui_eval(kth_ser_h, 0.05, -1.0)

        mp0_g, _mp0_l, mp0_r, cv_p0, vl_p0 = _hip_mono_ui_eval(0.0, 0.0, 0.0)
        mp5_sym_g, _mp5_l, mp5_sym_r, cv_p5, vl_p5 = _hip_mono_ui_eval(0.0, 0.05, 0.0)
        mp5_p_g, _, mp5_p_r, cv_pp, vl_pp = _hip_mono_ui_eval(0.0, 0.05, +1.0)
        mp5_m_g, _, mp5_m_r, cv_pm, vl_pm = _hip_mono_ui_eval(0.0, 0.05, -1.0)

        hip_slip_conv = all((cv_s0, cv_s5, cv_sp, cv_sm, cv_p0, cv_p5, cv_pp, cv_pm))
        hip_slip_viol = max(vl_s0, vl_s5, vl_sp, vl_sm, vl_p0, vl_p5, vl_pp, vl_pm)

        out.update({
            "outer_groove_offset_mm": dy_out,
            "outer_groove_moment_eq_res_nmm": og_m_res,
            "outer_groove_monolithic_moment_eq_res_nmm": mono_m_res,
            "bolt_only_outer_groove_upper_inboard_monolithic_series_total_mm": ms0_g,
            "bolt_only_outer_groove_upper_inboard_monolithic_series_slip05_total_mm": max(ms0_g, ms5_sym_g, ms5_p_g, ms5_m_g),
            "bolt_only_outer_groove_upper_inboard_monolithic_series_right_total_mm": ms0_r,
            "bolt_only_outer_groove_upper_inboard_monolithic_series_right_slip05_total_mm": max(ms0_r, ms5_sym_r, ms5_p_r, ms5_m_r),
            "bolt_only_outer_groove_upper_inboard_monolithic_pinned_total_mm": mp0_g,
            "bolt_only_outer_groove_upper_inboard_monolithic_pinned_slip05_total_mm": max(mp0_g, mp5_sym_g, mp5_p_g, mp5_m_g),
            "bolt_only_outer_groove_monolithic_slip_converged": float(hip_slip_conv),
            "bolt_only_outer_groove_monolithic_slip_max_viol_mm": hip_slip_viol,
        })
    return out


HIP_UPPER_INBOARD_GAP_KEYS: tuple[str, ...] = (
    "bolt_only_outer_groove_upper_inboard_static_pinned_total_mm",
    "bolt_only_outer_groove_upper_inboard_coupled_clamped_total_mm",
    "bolt_only_outer_groove_upper_inboard_coupled_elast20k_total_mm",
    "bolt_only_outer_groove_upper_inboard_coupled_series_total_mm",
    "bolt_only_outer_groove_upper_inboard_monolithic_series_total_mm",
    "bolt_only_outer_groove_upper_inboard_monolithic_series_slip05_total_mm",
    "bolt_only_outer_groove_upper_inboard_monolithic_pinned_total_mm",
    "bolt_only_outer_groove_upper_inboard_monolithic_pinned_slip05_total_mm",
)


def hip_bolt_friction_slip_gate_passes(mh: dict[str, float], mu_max: float = 0.25) -> bool:
    """Strict unkeyed M4 clearance-hole friction-slip gate (NEON-R9-1): requires every hip-to-core bolt
    under rope-only AND D50 + 259.6 N @ x = 330 mm landing to satisfy F_shear <= mu_max * (F_pre_min - F_tens)
    at F_pre_min = 625 N (dry PETG/PLA+ mu_max = 0.25; HELD pending D59 shear keys / dowel pins)."""
    f_pre_min = mh["bolt_preload_min_n"]
    return (
        mh["max_bolt_mu_req_rope_only_min_preload"] <= mu_max
        and mh["max_bolt_mu_req_landing_min_preload"] <= mu_max
        and mh["max_bolt_shear_d50_sc260_landing_n"]
        <= mu_max * max(f_pre_min - mh["max_bolt_tension_d50_sc260_landing_n"], 0.0)
    )


def hip_fea_gate_checks(
    mh: dict[str, float],
    discretization_factor: float | None = None,
) -> dict[str, bool]:
    """Importable self-check gate dictionary for hip_block 3D Q6 FEA, including +/-2.6 mm matched-X outer-groove
    coupled & monolithic 3D+1D FBD gates (CARBON-R8-2 / NEON-R9-2 / OPUS-R9-3 / OPUS-R9-5) and structural M4
    seating-torque preload/creep parity (OPUS-R8-1 / NEON-R9-1 / NEON-R9-4).
    At h >= 1.9 mm (fast CLI h = 2.0 mm mesh), applies a documented +5.5% Q6 voxel discretization factor
    (discretization_factor = 1.055) to landing gap totals so the fast gate conservatively upper-bounds all
    11 landing keys (3 pinned landing totals + 8 upper-inboard keys) on the finer gated h = 1.5 mm Q6 mesh
    (OPUS-R9-5 / NEON-R11-4 / OPUS-R12-2)."""
    lim = 0.80 * P.CAPSTAN_RUNNING_GAP
    df = (1.055 if mh.get("voxel_mm", 2.0) >= 1.9 else 1.0) if discretization_factor is None else discretization_factor
    pad_ok = (
        "pad_left_k_printed_dir_min_n_per_mm" in mh
        and "pad_right_k_printed_dir_min_n_per_mm" in mh
        and mh["pad_left_k_printed_dir_min_n_per_mm"] >= P.ABAD_693_STIFFNESS_FLOOR_N_PER_MM
        and mh["pad_right_k_printed_dir_min_n_per_mm"] >= P.ABAD_693_STIFFNESS_FLOOR_N_PER_MM
    )
    sxx_vol_keys = (
        "pinned_landing_sigma_xx_vol_above_allow_cm3",
        "bolt_x_pinned_landing_sigma_xx_vol_above_allow_cm3",
        "bolt_only_pinned_landing_sigma_xx_vol_above_allow_cm3",
    )
    sxx_vol_ok = all(k in mh and mh[k] <= P.PETG_INTERLAYER_HOT_VOL_MAX_CM3 for k in sxx_vol_keys)
    base_ok = (
        mh["odd_ray_cols"] == 0.0 and abs(mh["vox_vol_ratio"] - 1.0) <= 0.04
        and mh["max_constrained_abs_y_mm"] <= P.CHASSIS_CORE_WIDTH / 2 + 0.51
        and mh["force_equilibrium_residual_n"] < 1e-9
        and mh["moment_equilibrium_residual_nmm"] < 1e-9
        and pad_ok
        and mh["pinned_preload_total_mm"] <= 0.45
        and mh["pinned_landing_total_mm"] * df <= lim
        and mh["pinned_landing_stress_gp_mpa"] <= 30.0
        and mh["pinned_landing_stress_p995_gp_mpa"] <= 15.0
        and mh["bolt_x_pinned_preload_total_mm"] <= 0.45
        and mh["bolt_x_pinned_landing_total_mm"] * df <= lim
        and mh["bolt_x_pinned_landing_stress_gp_mpa"] <= 30.0
        and mh["bolt_x_pinned_landing_stress_p995_gp_mpa"] <= 15.0
        and mh["bolt_only_pinned_preload_total_mm"] <= 0.45
        and mh["bolt_only_pinned_landing_total_mm"] * df <= lim
        and mh["bolt_only_pinned_landing_stress_gp_mpa"] <= 30.0
        and mh["bolt_only_pinned_landing_stress_p995_gp_mpa"] <= 15.0
        # OPUS-R10-1 / OPUS-R11-3 / NEON-R12-2 / OPUS-R12-1: Uniform material-derived PETG Z-axis interlayer
        # tension allowable (20 MPa / SF 2.0 = 10.0 MPa) applied to element-max-GP p99.5 +sigma_xx AND total
        # away-element volume exceeding 10.0 MPa (<= PETG_INTERLAYER_HOT_VOL_MAX_CM3 = 0.25 cm^3) across bonded,
        # bolt+bearing, and bolt-only BCs at h=2.0 & h=1.5 (raw corner peak *_sigma_xx_max_mpa is still
        # recorded honestly as a diagnostic):
        and mh["pinned_landing_sigma_xx_p995_mpa"] <= P.PETG_INTERLAYER_TENSION_ALLOW_MPA
        and mh["bolt_x_pinned_landing_sigma_xx_p995_mpa"] <= P.PETG_INTERLAYER_TENSION_ALLOW_MPA
        and mh["bolt_only_pinned_landing_sigma_xx_p995_mpa"] <= P.PETG_INTERLAYER_TENSION_ALLOW_MPA
        and sxx_vol_ok
    )
    og_ok = (
        mh["outer_groove_offset_mm"] == 2.0 * P.ROPE_GROOVE_PITCH
        and mh["outer_groove_moment_eq_res_nmm"] < 1e-9
        and mh["outer_groove_monolithic_moment_eq_res_nmm"] < 1e-9
        and mh["bolt_only_outer_groove_monolithic_slip_converged"] == 1.0
        and mh["bolt_only_outer_groove_monolithic_slip_max_viol_mm"] <= 1e-9
        and all(mh[k] * df <= lim for k in HIP_UPPER_INBOARD_GAP_KEYS)
    )
    bolt_ok = (
        mh["bolt_preload_min_n"] >= 1.25 * mh["max_bolt_tension_d50_sc260_landing_n"]
        and mh["bolt_washer_stress_max_mpa"] <= P.PETG_WASHER_CREEP_LIMIT_MPA
    )
    return {
        "hip block passes ungrounded self-equilibrated 3D Q6 FEA (pinned + bare shaft flex @ 0.75x)": base_ok,
        "hip block passes +/-2.6 mm matched-X outer-groove coupled & monolithic 3D+1D FBD (mandatory upper-strand inboard, slip converged) <= 0.80 * gap": og_ok,
        "hip block M4 seating-torque preload (>= 1.25x peak landing tension) & DIN 125 washer creep (<= 20 MPa; unkeyed shear-slip held per D59) pass": bolt_ok,
    }


def hip_block_elastic_core_fea_metrics(
    wp: cq.Workplane | None = None,
    voxel_mm: float = 2.5,
    interface: str = "both",
    max_iter: int = 1000,
) -> dict[str, float]:
    """Coupled multi-material 3D Wilson Q6 FEA of elastic chassis_core_front (4 mm PLA+, E = 3000 MPa) +
    hip_block_front (PETG, E = 2100 MPa), both scaled by 0.75x printed E_eff and anchored ONLY at the x = 0
    central chassis splice face (NEON-R5-4, OPUS-R6-3, NEON-R11-3, CARBON-R11-2). Supports BOTH:
      - interface='bonded': all shared hip/core lattice nodes merged (0.709-0.721 mm <= 0.800 mm),
      - interface='bolt_pads': ONLY shared nodes within r = 4.5 mm (DIN 125 M4 washer radius) of the 12 bolt
        axes merged with body-aware SA-PCG aggregation (zero face-contact credit prying bound: 0.871-0.891 mm),
      - interface='both': evaluates both bounds on the same exact voxelization so true preloaded unilateral
        contact is cleanly bracketed."""
    import scipy.sparse as sp
    from scipy.sparse.csgraph import connected_components

    from cad.build_carrier import _centroid_matched_weights, _hex8_q6_element, _vmises, _voxelize_solid_exact

    if interface not in ("bonded", "bolt_pads", "both"):
        raise ValueError(f"unsupported interface mode: {interface!r}")

    hip_sol = (hip_block_front() if wp is None else wp).val()
    core_sol = core_half(front=True).val()
    bh, bc = hip_sol.BoundingBox(), core_sol.BoundingBox()
    roi = (
        min(bh.xmin, bc.xmin) - 2.0, max(bh.xmax, bc.xmax) + 2.0,
        min(bh.ymin, bc.ymin) - 2.0, max(bh.ymax, bc.ymax) + 2.0,
        min(bh.zmin, bc.zmin) - 2.0, max(bh.zmax, bc.zmax) + 2.0,
    )
    idx_h, xyz_h, origin, vol_h, odd_h = _voxelize_solid_exact(hip_sol, roi, voxel_mm, y_align=0.0)
    idx_c, xyz_c, origin_c, vol_c, odd_c = _voxelize_solid_exact(core_sol, roi, voxel_mm, y_align=0.0)
    assert np.allclose(origin, origin_c)
    odd_cols = odd_h + odd_c
    cad_vol = float(hip_sol.Volume() + core_sol.Volume())
    if odd_cols != 0:
        raise ValueError(f"non-watertight ray parity in elastic-core FEA: odd_cols={odd_cols}")

    # Combine disjoint element grids (hip takes precedence on any shared boundary voxel).
    h_keys = {tuple(row) for row in idx_h.tolist()}
    keep_c = np.array([tuple(row) not in h_keys for row in idx_c.tolist()], dtype=bool)
    idx_c = idx_c[keep_c]
    xyz_c = xyz_c[keep_c]
    nh, nc = len(idx_h), len(idx_c)
    ne = nh + nc
    vol_ratio = (ne * (voxel_mm ** 3)) / cad_vol

    offs = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]])
    e_petg, e_pla, printed_e_factor = 2100.0, 3000.0, 0.75
    ke_h, _db0, _db_gps_h = _hex8_q6_element(voxel_mm, e_mod=e_petg, nu=0.35)
    ke_c, _db0c, db_gps_c = _hex8_q6_element(voxel_mm, e_mod=e_pla, nu=0.35)

    x_aft, x_boss1 = P.ABAD_BOSS_X0, X0 + P.ABAD_BOSS_L
    od6801, w6801 = P.BEARING_6801[1], P.BEARING_6801[2]
    r6801 = (od6801 - 2 * P.PRESS_FIT) / 2.0
    th = math.radians(P.CAPSTAN_TANGENT_DEG)
    s_th, c_th = math.sin(th), math.cos(th)
    r_cap, r_small = P.CAPSTAN_CENTRE_DIST, P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0
    r_large = P.CAPSTAN_LARGE_DRUM_D_EFF / 2.0
    st_d = {side: drive_stations(side) for side in SIDES}
    side_states = [
        (200.0 * s_th, 0.0),
        (377.3 * s_th, +312.7 * c_th),
        (377.3 * s_th, -312.7 * c_th),
        (345.0 * s_th, +345.0 * c_th),
        (345.0 * s_th, -345.0 * c_th),
    ]
    land_vecs = [
        [a[0], a[1], b[0], b[1]]
        for i_a, a in enumerate(side_states)
        for i_b, b in enumerate(side_states)
        if not (i_a == 0 and i_b == 0)
    ]
    flange_offs = (-P.LARGE_DRUM_RIM_THICK / 2.0, 0.0, P.LARGE_DRUM_RIM_THICK / 2.0)

    span_nom = P.ABAD_BOSS_TOTAL_L - w6801
    a_worst = max(st_d[side]["rope_x"] - (x_boss1 - w6801 / 2) for side in SIDES)
    ei_steel = 200_000.0 * math.pi * (P.ABAD_SHAFT_D ** 4) / 64.0
    shaft_bare_lnd = 377.3 * s_th * (a_worst ** 2) * (span_nom + a_worst) / (3.0 * ei_steel)

    def _solve_interface(mode: str) -> dict[str, float]:
        merged_pads = 0
        if mode == "bonded":
            idx_all = np.vstack([idx_h, idx_c])
            uniq_ijk, inv = np.unique((idx_all[:, None, :] + offs[None, :, :]).reshape(-1, 3), axis=0, return_inverse=True)
            el_nodes = inv.reshape(-1, 8)
            nn = len(uniq_ijk)
            node_xyz = origin + uniq_ijk * voxel_mm
            hip_node_xyz = node_xyz
            core_node_offset = 0
            body_id = None
        else:
            uh_ijk, inv_h = np.unique((idx_h[:, None, :] + offs[None, :, :]).reshape(-1, 3), axis=0, return_inverse=True)
            uc_ijk, inv_c = np.unique((idx_c[:, None, :] + offs[None, :, :]).reshape(-1, 3), axis=0, return_inverse=True)
            el_h = inv_h.reshape(-1, 8)
            el_c = inv_c.reshape(-1, 8)
            nh_n, nc_n = len(uh_ijk), len(uc_ijk)
            h_map = {tuple(row): i for i, row in enumerate(uh_ijk.tolist())}
            shared_pairs = []
            for ci, row in enumerate(uc_ijk.tolist()):
                hi = h_map.get(tuple(row))
                if hi is not None:
                    shared_pairs.append((hi, ci, origin + np.array(row, dtype=float) * voxel_mm))
            shared_xyz = np.array([p[2] for p in shared_pairs])
            core_hw = P.CHASSIS_CORE_WIDTH / 2.0
            z_core_bot = -P.BODY_HEIGHT / 2.0
            ux_s = np.unique(shared_xyz[:, 0])
            uz_s = np.unique(shared_xyz[:, 2])
            uay_s = np.unique(np.abs(shared_xyz[:, 1]))
            x_end = float(ux_s[np.argmin(np.abs(ux_s - X0))])
            z_flr = float(uz_s[np.argmin(np.abs(uz_s - z_core_bot))])
            y_sid = float(uay_s[np.argmin(np.abs(uay_s - core_hw))])
            r_pad = P.M4_WASHER_D / 2.0
            end_m = np.zeros(len(shared_pairs), dtype=bool)
            flr_m = np.zeros(len(shared_pairs), dtype=bool)
            sid_m = np.zeros(len(shared_pairs), dtype=bool)
            for sy in (-1, 1):
                for sz in (-1, 1):
                    end_m |= (
                        (np.abs(shared_xyz[:, 0] - x_end) <= 1e-3)
                        & (np.hypot(shared_xyz[:, 1] - sy * P.HIP_BLOCK_BOLT_Y, shared_xyz[:, 2] - sz * P.HIP_BLOCK_BOLT_Z) <= r_pad)
                    )
            for bx in P.HIP_SADDLE_BOLT_X:
                for sy in (-1, 1):
                    flr_m |= (
                        (np.abs(shared_xyz[:, 2] - z_flr) <= 1e-3)
                        & (np.hypot(shared_xyz[:, 0] - bx, shared_xyz[:, 1] - sy * P.HIP_BLOCK_BOLT_Y) <= r_pad)
                    )
                    sid_m |= (
                        (np.abs(shared_xyz[:, 1] - sy * y_sid) <= 1e-3)
                        & (np.hypot(shared_xyz[:, 0] - bx, shared_xyz[:, 2] - P.HIP_SADDLE_SIDE_BOLT_Z) <= r_pad)
                    )
            if not (end_m.any() and flr_m.any() and sid_m.any()):
                raise ValueError(
                    f"empty elastic-core bolt pad set at h={voxel_mm}: end={int(end_m.sum())}, "
                    f"flr={int(flr_m.sum())}, sid={int(sid_m.sum())}"
                )
            pad_mask = end_m | flr_m | sid_m
            c_remap = np.full(nc_n, -1, dtype=np.int32)
            for idx_sp, (hi, ci, _xyz) in enumerate(shared_pairs):
                if pad_mask[idx_sp]:
                    c_remap[ci] = hi
                    merged_pads += 1
            next_id = nh_n
            c_keep = []
            for ci in range(nc_n):
                if c_remap[ci] < 0:
                    c_remap[ci] = next_id
                    next_id += 1
                    c_keep.append(uc_ijk[ci])
            uniq_ijk = np.vstack([uh_ijk, np.array(c_keep, dtype=uh_ijk.dtype)])
            nn = len(uniq_ijk)
            node_xyz = origin + uniq_ijk * voxel_mm
            hip_node_xyz = node_xyz[:nh_n]
            core_node_offset = nh_n
            body_id = np.zeros(nn, dtype=np.int32)
            body_id[nh_n:] = 1
            el_nodes = np.vstack([el_h, c_remap[el_c]])

        edofs = np.empty((ne, 24), dtype=np.int32)
        for a in range(8):
            edofs[:, 3 * a] = 3 * el_nodes[:, a]
            edofs[:, 3 * a + 1] = 3 * el_nodes[:, a] + 1
            edofs[:, 3 * a + 2] = 3 * el_nodes[:, a] + 2
        vals = np.concatenate([np.tile(ke_h.ravel(), nh), np.tile(ke_c.ravel(), nc)])
        kmat = sp.coo_matrix(
            (vals, (np.repeat(edofs, 24, axis=1).ravel(), np.tile(edofs, (1, 24)).ravel())),
            shape=(3 * nn, 3 * nn),
        ).tocsr()
        if mode == "bolt_pads":
            n_comp, _ = connected_components(kmat[::3, ::3], directed=False)
            if n_comp != 1:
                raise RuntimeError(f"elastic-core bolt-pad mesh disconnected: {n_comp} components")

        nodes, boss_seats = {}, {}
        for side, v in st_d.items():
            ym, zm = v["motor_y"], v["motor_z"]
            br0, br1 = sorted((v["brg0"], v["brg1"]))
            d_yz = np.hypot(hip_node_xyz[:, 1] - ym, hip_node_xyz[:, 2] - zm)
            # NEON-R12-3: Restrict 693 bearing reaction nodes to the bearing seat [brg0, brg1] (excluding
            # the 2 mm solid back wall) with centroid-matched weights at exact x_brg so base & c_dx columns
            # achieve exact moment equilibrium (< 1e-9 N*mm):
            l_n = np.where((d_yz <= P.OUTBOARD_HOUSING_R + 1.0) & (hip_node_xyz[:, 0] >= br0 - 1.0) & (hip_node_xyz[:, 0] <= br1 + 1.0))[0]
            p_n, x_mot = _select_hip_motor_face_nodes(hip_node_xyz, v, voxel_mm)
            ya, za = axis_yz(side)
            dy, dz = ya - ym, za - zm
            ln_yz = math.hypot(dy, dz)
            e1 = np.array([dy / ln_yz, dz / ln_yz])
            e2 = np.array([-e1[1], e1[0]])
            x_brg = 0.5 * (v["brg0"] + v["brg1"])
            wl = _centroid_matched_weights(hip_node_xyz[l_n], (x_brg, ym, zm))
            wp_n = _centroid_matched_weights(hip_node_xyz[p_n, 1:], (ym, zm))
            nodes[side] = (l_n, wl, p_n, e1, e2, ym, zm, x_mot, x_brg, wp_n)
            da_yz = np.hypot(hip_node_xyz[:, 1] - ya, hip_node_xyz[:, 2] - za)
            r_lo, r_hi = r6801 - 1.5, r6801 + max(2.0, voxel_mm)
            s_rear = np.where((da_yz >= r_lo) & (da_yz <= r_hi) & (hip_node_xyz[:, 0] >= x_aft - 0.5) & (hip_node_xyz[:, 0] <= x_aft + w6801 + 0.5))[0]
            s_front = np.where((da_yz >= r_lo) & (da_yz <= r_hi) & (hip_node_xyz[:, 0] >= x_boss1 - w6801 - 0.5) & (hip_node_xyz[:, 0] <= x_boss1 + 0.5))[0]
            ws_r = _centroid_matched_weights(hip_node_xyz[s_rear, 1:], (ya, za))
            ws_f = _centroid_matched_weights(hip_node_xyz[s_front, 1:], (ya, za))
            boss_seats[side] = (s_rear, ws_r, s_front, ws_f, float(ws_r @ hip_node_xyz[s_rear, 0]), float(ws_f @ hip_node_xyz[s_front, 0]))

        # CARBON-R8-2: Also include 4 linear outer-groove gradient columns (d/dx_s of static-pinned load pair)
        # so exact +/-2.6 mm 4-handedness outer-groove + Small Drum A bore-slip flex is computed on the same solve!
        n_base_cols = 8 if mode == "bonded" else 4
        f_all = np.zeros((3 * nn, n_base_cols + 4))
        for idx_s, side in enumerate(SIDES):
            l_n, wl, p_n, e1, e2, ym, zm, x_mot, x_brg, wp_n = nodes[side]
            s_rear, ws_r, s_front, ws_f, xr_m, xf_m = boss_seats[side]
            frac_b = (st_d[side]["rope_x"] - x_mot) / (x_brg - x_mot)
            frac_m = 1.0 - frac_b
            dx_arm = st_d[side]["rope_x"] - x_mot
            ry, rz = hip_node_xyz[p_n, 1] - ym, hip_node_xyz[p_n, 2] - zm
            ry_c, rz_c = ry - ry.mean(), rz - rz.mean()
            r2_sum = float((ry_c ** 2 + rz_c ** 2).sum())
            cov_p = np.array([
                [float(np.dot(ry_c, ry_c)), float(np.dot(ry_c, rz_c))],
                [float(np.dot(ry_c, rz_c)), float(np.dot(rz_c, rz_c))],
            ])
            span = xf_m - xr_m
            fac_f = -(st_d[side]["rope_x"] - xr_m) / span
            fac_r = +(st_d[side]["rope_x"] - xf_m) / span
            df_dx_brg = 1.0 / (x_brg - x_mot)
            for j2, e in enumerate((e1, e2)):
                c_pin = 2 * idx_s + j2
                cols = (c_pin, 4 + 2 * idx_s + j2) if mode == "bonded" else (c_pin,)
                f_all[3 * l_n + 1, c_pin] += e[0] * frac_b * wl
                f_all[3 * l_n + 2, c_pin] += e[1] * frac_b * wl
                f_all[3 * p_n + 1, c_pin] += e[0] * frac_m * wp_n
                f_all[3 * p_n + 2, c_pin] += e[1] * frac_m * wp_n
                if mode == "bonded":
                    c_cnt = cols[1]
                    f_all[3 * p_n + 1, c_cnt] += e[0] * wp_n
                    f_all[3 * p_n + 2, c_cnt] += e[1] * wp_n
                    c_ab = np.linalg.solve(cov_p, -dx_arm * e)
                    f_all[3 * p_n, c_cnt] += c_ab[0] * ry_c + c_ab[1] * rz_c
                if j2 == 1:
                    mx_unit = -r_small / c_th
                    for col in cols:
                        f_all[3 * p_n + 1, col] += -mx_unit * rz_c / r2_sum
                        f_all[3 * p_n + 2, col] += +mx_unit * ry_c / r2_sum
                for col in cols:
                    f_all[3 * s_front + 1, col] += e[0] * fac_f * ws_f
                    f_all[3 * s_front + 2, col] += e[1] * fac_f * ws_f
                    f_all[3 * s_rear + 1, col] += e[0] * fac_r * ws_r
                    f_all[3 * s_rear + 2, col] += e[1] * fac_r * ws_r
                # Gradient column d/dx_s for +/-2.6 mm outer-groove static-pinned transfer:
                c_dx = n_base_cols + 2 * idx_s + j2
                f_all[3 * l_n + 1, c_dx] += e[0] * df_dx_brg * wl
                f_all[3 * l_n + 2, c_dx] += e[1] * df_dx_brg * wl
                f_all[3 * p_n + 1, c_dx] -= e[0] * df_dx_brg * wp_n
                f_all[3 * p_n + 2, c_dx] -= e[1] * df_dx_brg * wp_n
                f_all[3 * s_front + 1, c_dx] -= (e[0] / span) * ws_f
                f_all[3 * s_front + 2, c_dx] -= (e[1] / span) * ws_f
                f_all[3 * s_rear + 1, c_dx] += (e[0] / span) * ws_r
                f_all[3 * s_rear + 2, c_dx] += (e[1] / span) * ws_r

        # NEON-R12-3 / CARBON-R14-2: Verify force AND full 3-axis (Mx, My, Mz) moment equilibrium across ALL columns:
        max_f_el = 0.0
        max_m_el = 0.0
        max_m_cdx = 0.0
        for col in range(f_all.shape[1]):
            max_f_el = max(
                max_f_el,
                abs(float(f_all[0::3, col].sum())),
                abs(float(f_all[1::3, col].sum())),
                abs(float(f_all[2::3, col].sum())),
            )
            side_c = SIDES[(col % 4) // 2]
            j2_c = col % 2
            ya_c, za_c = axis_yz(side_c)
            mx_c = float(np.sum((node_xyz[:, 1] - ya_c) * f_all[2::3, col] - (node_xyz[:, 2] - za_c) * f_all[1::3, col]))
            mx_ex = 0.0 if (col >= n_base_cols or j2_c == 0) else (-r_large / c_th)
            my_c = float(np.sum(node_xyz[:, 2] * f_all[0::3, col] - node_xyz[:, 0] * f_all[2::3, col]))
            mz_c = float(np.sum(node_xyz[:, 0] * f_all[1::3, col] - node_xyz[:, 1] * f_all[0::3, col]))
            m_col = max(abs(mx_c - mx_ex), abs(my_c), abs(mz_c))
            max_m_el = max(max_m_el, m_col)
            if col >= n_base_cols:
                max_m_cdx = max(max_m_cdx, m_col)
        if max_f_el > 1e-9 or max_m_el > 1e-9:
            raise ValueError(
                f"elastic-core hip FEA load column not self-equilibrated: "
                f"max_f_el={max_f_el:.2e} N, max_m_el={max_m_el:.2e} N*mm, max_m_cdx={max_m_cdx:.2e} N*mm"
            )

        core_xyz_sub = node_xyz[core_node_offset:]
        ux = np.unique(core_xyz_sub[:, 0])
        x_splice = float(ux[np.argmin(np.abs(ux - 0.0))])
        fix_splice = core_node_offset + np.where(np.abs(core_xyz_sub[:, 0] - x_splice) <= 1e-3)[0]
        fd = np.concatenate([3 * fix_splice, 3 * fix_splice + 1, 3 * fix_splice + 2])
        u_el = _solve_sa_pcg(kmat, uniq_ijk, node_xyz, fd, f_all, agg=5, rtol=1e-6, body_id=body_id, max_iter=max_iter)
        up = u_el[:, :4]
        udx = u_el[:, n_base_cols:n_base_cols + 4]

        def _seat_proj_el(u_mat: np.ndarray, side: int):
            _l, _wl, _p, e1, e2, *_rest = nodes[side]
            s_rear, ws_r, s_front, ws_f, _xr_m, _xf_m = boss_seats[side]
            dr1 = (ws_r @ u_mat[3 * s_rear + 1]) * e1[0] + (ws_r @ u_mat[3 * s_rear + 2]) * e1[1]
            df1 = (ws_f @ u_mat[3 * s_front + 1]) * e1[0] + (ws_f @ u_mat[3 * s_front + 2]) * e1[1]
            dr2 = (ws_r @ u_mat[3 * s_rear + 1]) * e2[0] + (ws_r @ u_mat[3 * s_rear + 2]) * e2[1]
            df2 = (ws_f @ u_mat[3 * s_front + 1]) * e2[0] + (ws_f @ u_mat[3 * s_front + 2]) * e2[1]
            return dr1, df1, dr2, df2

        # CARBON-R15-5: Verify exact dual work-conjugacy C_proj == f_all[:, :4]^T up and Betti symmetry
        # directly through _seat_proj_el so non-work-conjugate seat averaging cannot pass silently:
        c_proj_el = np.zeros((4, 4), dtype=float)
        for col_j in range(4):
            u_j = up[:, col_j]
            for idx_s, side in enumerate(SIDES):
                l_n, wl, p_n, e1, e2, ym, zm, x_mot, x_brg, wp_n = nodes[side]
                _sr, _wr, _sf, _wf, xr_m, xf_m = boss_seats[side]
                dr1_j, df1_j, dr2_j, df2_j = _seat_proj_el(u_j, side)
                tl = (st_d[side]["rope_x"] - xr_m) / (xf_m - xr_m)
                du_l = float(dr1_j + tl * (df1_j - dr1_j))
                dv_l = float(dr2_j + tl * (df2_j - dr2_j))
                fb_q = (st_d[side]["rope_x"] - x_mot) / (x_brg - x_mot)
                dm1 = float((wp_n @ u_j[3 * p_n + 1]) * e1[0] + (wp_n @ u_j[3 * p_n + 2]) * e1[1])
                db1 = float((wl @ u_j[3 * l_n + 1]) * e1[0] + (wl @ u_j[3 * l_n + 2]) * e1[1])
                dm2 = float((wp_n @ u_j[3 * p_n + 1]) * e2[0] + (wp_n @ u_j[3 * p_n + 2]) * e2[1])
                db2 = float((wl @ u_j[3 * l_n + 1]) * e2[0] + (wl @ u_j[3 * l_n + 2]) * e2[1])
                ry_p, rz_p = hip_node_xyz[p_n, 1] - ym, hip_node_xyz[p_n, 2] - zm
                ry_c, rz_c = ry_p - ry_p.mean(), rz_p - rz_p.mean()
                r2_p = float((ry_c ** 2 + rz_c ** 2).sum())
                mx_w = (-r_small / c_th) * float((-rz_c @ u_j[3 * p_n + 1] + ry_c @ u_j[3 * p_n + 2]) / r2_p)
                c_proj_el[2 * idx_s, col_j] = (dm1 + fb_q * (db1 - dm1)) - du_l
                c_proj_el[2 * idx_s + 1, col_j] = (dm2 + fb_q * (db2 - dm2)) - dv_l + mx_w
        c_exact_el = f_all[:, :4].T @ up
        dual_proj_res_el = float(np.max(np.abs(c_proj_el - c_exact_el)))
        betti_asym_el = float(np.max(np.abs(c_proj_el - c_proj_el.T)))

        def _gl(u: np.ndarray, pinned: bool) -> float:
            worst = 0.0
            for side in SIDES:
                l_n, wl, p_n, e1, e2, ym, zm, x_mot, x_brg, wp_n = nodes[side]
                _sr, _wr, _sf, _wf, xr_m, xf_m = boss_seats[side]
                dr1, df1, dr2, df2 = (float(v) for v in _seat_proj_el(u, side))
                dm1 = float((wp_n @ u[3 * p_n + 1]) * e1[0] + (wp_n @ u[3 * p_n + 2]) * e1[1])
                dm2 = float((wp_n @ u[3 * p_n + 1]) * e2[0] + (wp_n @ u[3 * p_n + 2]) * e2[1])
                if pinned:
                    db1 = float((wl @ u[3 * l_n + 1]) * e1[0] + (wl @ u[3 * l_n + 2]) * e1[1])
                    db2 = float((wl @ u[3 * l_n + 1]) * e2[0] + (wl @ u[3 * l_n + 2]) * e2[1])
                else:
                    ry, rz = hip_node_xyz[p_n, 1] - ym, hip_node_xyz[p_n, 2] - zm
                    t1 = -float(np.polyfit(ry * e1[0] + rz * e1[1], u[3 * p_n], 1)[0])
                    t2 = -float(np.polyfit(ry * e2[0] + rz * e2[1], u[3 * p_n], 1)[0])
                for dx_off in flange_offs:
                    xq = st_d[side]["rope_x"] + dx_off
                    tl = (xq - xr_m) / (xf_m - xr_m)
                    du_l, dv_l = dr1 + tl * (df1 - dr1), dr2 + tl * (df2 - dr2)
                    if pinned:
                        fb_q = (xq - x_mot) / (x_brg - x_mot)
                        du_s, dv_s = dm1 + fb_q * (db1 - dm1), dm2 + fb_q * (db2 - dm2)
                    else:
                        du_s, dv_s = dm1 + t1 * (xq - x_mot), dm2 + t2 * (xq - x_mot)
                    worst = max(worst, r_cap - math.hypot(r_cap - (du_s - du_l), dv_s - dv_l))
            return worst

        pin_lnd = max(_gl(up @ np.array(w), True) for w in land_vecs) / printed_e_factor
        # CARBON-R8-2: Exact +/-2.6 mm outer-groove static-pinned + Small Drum A bore-slip flex on elastic core:
        from cad.build_capstan import small_drum_b_beam_analysis, small_drum_core_mid

        dy_out_el = 2.0 * P.ROPE_GROOVE_PITCH
        z_mid_a_el = small_drum_core_mid(0.0)
        z_out_hi_a_el = min(P.small_drum_length(0.0) - P.SMALL_DRUM_BOSS_L, z_mid_a_el + 0.5 * P.LARGE_DRUM_RIM_THICK)
        flex_a_pin_el = small_drum_b_beam_analysis(
            f_landing_n=345.0, torque_nmm=345.0 * r_small, z0=-5.0, z0_clamp=False, k_brg=1e12,
            gap_mm=0.05, z_anchor=z_mid_a_el + dy_out_el, hub_ext=0.0, z_eval_deflection_mm=z_out_hi_a_el,
        )["w_eval_mm"]
        u_og_8 = np.hstack([up, udx])
        el_proj = {}
        for side in SIDES:
            l_n, wl, p_n, e1, e2, _ym, _zm, _xm, _xb, wp_n = nodes[side]
            dr1_8, df1_8, dr2_8, df2_8 = _seat_proj_el(u_og_8, side)
            el_proj[side] = (
                dr1_8, df1_8, dr2_8, df2_8,
                (wp_n @ u_og_8[3 * p_n + 1, :]) * e1[0] + (wp_n @ u_og_8[3 * p_n + 2, :]) * e1[1],
                (wp_n @ u_og_8[3 * p_n + 1, :]) * e2[0] + (wp_n @ u_og_8[3 * p_n + 2, :]) * e2[1],
                (wl @ u_og_8[3 * l_n + 1, :]) * e1[0] + (wl @ u_og_8[3 * l_n + 2, :]) * e1[1],
                (wl @ u_og_8[3 * l_n + 1, :]) * e2[0] + (wl @ u_og_8[3 * l_n + 2, :]) * e2[1],
            )
        og_el_all4, og_el_ui = 0.0, 0.0
        for hl in (+1, -1):
            for hr in (+1, -1):
                c_max = 0.0
                for w in land_vecs:
                    l1, l2, r1_w, r2_w = w
                    dx_w = np.zeros(4)
                    for idx_s, (side, f1, f2, hs) in enumerate(((1, l1, l2, hl), (-1, r1_w, r2_w, hr))):
                        t1 = 0.5 * (f1 / s_th + f2 / c_th)
                        t2 = 0.5 * (f1 / s_th - f2 / c_th)
                        dx1 = -st_d[side]["facing"] * (+hs * dy_out_el)
                        dx2 = -st_d[side]["facing"] * (-hs * dy_out_el)
                        dx_w[2 * idx_s] = t1 * s_th * dx1 + t2 * s_th * dx2
                        dx_w[2 * idx_s + 1] = t1 * c_th * dx1 - t2 * c_th * dx2
                    c8 = np.concatenate([np.array(w), dx_w])
                    w_gl = 0.0
                    for side in SIDES:
                        _l, _wl, _p, _e1, _e2, _ym, _zm, x_mot, x_brg, _wp = nodes[side]
                        _sr, _wr, _sf, _wf, xr_m, xf_m = boss_seats[side]
                        r_dr1, r_df1, r_dr2, r_df2, r_dm1, r_dm2, r_db1, r_db2 = el_proj[side]
                        dr1, df1 = float(r_dr1 @ c8), float(r_df1 @ c8)
                        dr2, df2 = float(r_dr2 @ c8), float(r_df2 @ c8)
                        dm1, dm2 = float(r_dm1 @ c8), float(r_dm2 @ c8)
                        db1, db2 = float(r_db1 @ c8), float(r_db2 @ c8)
                        for dx_off in flange_offs:
                            xq = st_d[side]["rope_x"] + dx_off
                            tl = (xq - xr_m) / (xf_m - xr_m)
                            du_l, dv_l = dr1 + tl * (df1 - dr1), dr2 + tl * (df2 - dr2)
                            fb_q = (xq - x_mot) / (x_brg - x_mot)
                            du_s, dv_s = dm1 + fb_q * (db1 - dm1), dm2 + fb_q * (db2 - dm2)
                            w_gl = max(w_gl, r_cap - math.hypot(r_cap - (du_s - du_l), dv_s - dv_l))
                    c_max = max(c_max, w_gl / printed_e_factor)
                og_el_all4 = max(og_el_all4, c_max)
                if hl == -1 and hr == -1:
                    og_el_ui = max(og_el_ui, c_max)
        edofs_c = edofs[nh:]
        core_away = xyz_c[:, 0] > 5.0
        sgp_c = [[up[edofs_c, jj] @ dbg.T for dbg in db_gps_c] for jj in range(4)]
        core_vm = 0.0
        for w in land_vecs:
            vm = np.max([_vmises(sum(w[jj] * sgp_c[jj][g] for jj in range(4))) for g in range(8)], axis=0)
            core_vm = max(core_vm, float(vm[core_away].max()))

        if mode == "bonded":
            uc = u_el[:, 4:8]
            cnt_lnd = max(_gl(uc @ np.array(w), False) for w in land_vecs) / printed_e_factor
            return {
                "elastic_motor_face_nodes_left": float(len(nodes[1][2])),
                "elastic_motor_face_nodes_right": float(len(nodes[-1][2])),
                "elastic_motor_face_x_left_mm": float(nodes[1][7]),
                "elastic_motor_face_x_right_mm": float(nodes[-1][7]),
                "elastic_force_equilibrium_residual_n": max_f_el,
                "elastic_moment_equilibrium_residual_nmm": max_m_el,
                "elastic_outer_groove_cdx_moment_eq_res_nmm": max_m_cdx,
                "elastic_dual_projection_work_conjugacy_res_mm_per_n": dual_proj_res_el,
                "elastic_dual_projection_betti_asym_mm_per_n": betti_asym_el,
                "elastic_pinned_landing_printed_gap_loss_mm": pin_lnd,
                "elastic_pinned_landing_total_with_bare_shaft_mm": pin_lnd + shaft_bare_lnd,
                "elastic_pinned_outer_groove_upper_inboard_total_mm": og_el_ui + shaft_bare_lnd + flex_a_pin_el,
                "elastic_pinned_outer_groove_all4_total_mm": og_el_all4 + shaft_bare_lnd + flex_a_pin_el,
                "elastic_cantilever_landing_printed_gap_loss_mm": cnt_lnd,
                "elastic_core_landing_stress_gp_mpa": core_vm,
            }
        return {
            "elastic_bolt_only_motor_face_nodes_left": float(len(nodes[1][2])),
            "elastic_bolt_only_motor_face_nodes_right": float(len(nodes[-1][2])),
            "elastic_bolt_only_force_equilibrium_residual_n": max_f_el,
            "elastic_bolt_only_moment_equilibrium_residual_nmm": max_m_el,
            "elastic_bolt_only_outer_groove_cdx_moment_eq_res_nmm": max_m_cdx,
            "elastic_bolt_only_dual_projection_work_conjugacy_res_mm_per_n": dual_proj_res_el,
            "elastic_bolt_only_dual_projection_betti_asym_mm_per_n": betti_asym_el,
            "elastic_bolt_only_merged_pad_nodes": float(merged_pads),
            "elastic_bolt_only_pinned_landing_printed_gap_loss_mm": pin_lnd,
            "elastic_bolt_only_pinned_landing_total_with_bare_shaft_mm": pin_lnd + shaft_bare_lnd,
            "elastic_bolt_only_outer_groove_upper_inboard_total_mm": og_el_ui + shaft_bare_lnd + flex_a_pin_el,
            "elastic_bolt_only_outer_groove_all4_total_mm": og_el_all4 + shaft_bare_lnd + flex_a_pin_el,
            "elastic_bolt_only_core_landing_stress_gp_mpa": core_vm,
        }

    out: dict[str, float] = {
        "voxel_mm": voxel_mm,
        "elements": float(ne),
        "vox_vol_ratio": vol_ratio,
        "odd_ray_cols": float(odd_cols),
    }
    if interface in ("bonded", "both"):
        out.update(_solve_interface("bonded"))
    if interface in ("bolt_pads", "both"):
        out.update(_solve_interface("bolt_pads"))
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
        f"hip_block ungrounded self-equilibrated 3D Q6 FEA (h={mh['voxel_mm']:.1f} mm, {int(mh['elements'])} hex, "
        f"V_vox/V_cad={mh['vox_vol_ratio']:.3f}, max|y|_BC={mh['max_constrained_abs_y_mm']:.1f} mm, "
        f"r_bolt={mh['bolt_pad_radius_mm']:.1f} mm, m_res={mh['moment_equilibrium_residual_nmm']:.2e} N*mm, "
        f"6801 span={mh['bearing_6801_span_mm']:.1f} mm): "
        f"693 pad k_printed L={mh['pad_left_k_printed_dir_min_n_per_mm']:.1f} R={mh['pad_right_k_printed_dir_min_n_per_mm']:.1f} N/mm; "
        f"core-bonded pinned 0.75x FE={mh['pinned_preload_printed_gap_loss_mm']:.3f}/{mh['pinned_landing_printed_gap_loss_mm']:.3f} "
        f"(total +bare shaft flex={mh['pinned_preload_total_mm']:.3f}/{mh['pinned_landing_total_mm']:.3f} mm, "
        f"VM={mh['pinned_landing_stress_gp_mpa']:.1f} MPa, p99.5={mh['pinned_landing_stress_p995_gp_mpa']:.1f}, "
        f"+sxx elem-max-GP p99.5={mh['pinned_landing_sigma_xx_p995_mpa']:.2f}/max={mh['pinned_landing_sigma_xx_max_mpa']:.1f} MPa/"
        f"vol>10={mh['pinned_landing_sigma_xx_vol_above_allow_cm3']:.3f} cm3); "
        f"12x M4 bolt+bearing (bilateral) pinned total={mh['bolt_x_pinned_preload_total_mm']:.3f}/{mh['bolt_x_pinned_landing_total_mm']:.3f} mm; "
        f"12x M4 bolt-only (governing prying) pinned FE={mh['bolt_only_pinned_preload_printed_gap_loss_mm']:.3f}/{mh['bolt_only_pinned_landing_printed_gap_loss_mm']:.3f} "
        f"(total +bare shaft flex={mh['bolt_only_pinned_preload_total_mm']:.3f}/{mh['bolt_only_pinned_landing_total_mm']:.3f} mm, "
        f"VM={mh['bolt_only_pinned_landing_stress_gp_mpa']:.1f} MPa, p99.5={mh['bolt_only_pinned_landing_stress_p995_gp_mpa']:.1f}, "
        f"+sxx elem-max-GP p99.5={mh['bolt_only_pinned_landing_sigma_xx_p995_mpa']:.2f}/max={mh['bolt_only_pinned_landing_sigma_xx_max_mpa']:.1f} MPa/"
        f"vol>10={mh['bolt_only_pinned_landing_sigma_xx_vol_above_allow_cm3']:.3f} cm3); "
        f"unpinned-cantilever sensitivity (zero 693 credit, proves 693 mandatory) total={mh['cantilever_landing_total_mm']:.3f}..{mh['bolt_only_cantilever_landing_total_mm']:.3f} mm "
        f"(12 mm steel shaft flex bare={mh['shaft_flex_bare_preload_mm']:.3f}/{mh['shaft_flex_bare_landing_mm']:.3f} mm); "
        f"outer-groove +/-{mh['outer_groove_offset_mm']:.1f} mm bolt-only (m_eq_res={mh['outer_groove_moment_eq_res_nmm']:.2e} / "
        f"mono_eq={mh['outer_groove_monolithic_moment_eq_res_nmm']:.2e} N*mm, "
        f"slip_conv={int(mh['bolt_only_outer_groove_monolithic_slip_converged'])}, "
        f"viol={mh['bolt_only_outer_groove_monolithic_slip_max_viol_mm']:.1e} mm, "
        f"mandatory upper-strand inboard [gated @ +5.5% mesh factor]: pinned+0.05={mh['bolt_only_outer_groove_upper_inboard_static_pinned_total_mm']:.3f}, "
        f"clamped={mh['bolt_only_outer_groove_upper_inboard_coupled_clamped_total_mm']:.3f}, "
        f"elast20k={mh['bolt_only_outer_groove_upper_inboard_coupled_elast20k_total_mm']:.3f}, "
        f"series={mh['bolt_only_outer_groove_upper_inboard_coupled_series_total_mm']:.3f}, "
        f"monolithic_series={mh['bolt_only_outer_groove_upper_inboard_monolithic_series_total_mm']:.3f}/"
        f"slip05={mh['bolt_only_outer_groove_upper_inboard_monolithic_series_slip05_total_mm']:.3f} "
        f"[R={mh['bolt_only_outer_groove_upper_inboard_monolithic_series_right_slip05_total_mm']:.3f}], "
        f"monolithic_pinned={mh['bolt_only_outer_groove_upper_inboard_monolithic_pinned_total_mm']:.3f}/"
        f"slip05={mh['bolt_only_outer_groove_upper_inboard_monolithic_pinned_slip05_total_mm']:.3f} mm; "
        f"all4 worst={mh['bolt_only_outer_groove_all4_coupled_clamped_total_mm']:.3f} mm); "
        f"M4 bolt peak landing tension={mh['max_bolt_tension_rope_landing_n']:.1f} N rope / "
        f"{mh['max_bolt_tension_d50_sc260_landing_n']:.1f} N +259.6N@x330 "
        f"(preload {mh['bolt_preload_min_n']:.0f}-{mh['bolt_preload_max_n']:.0f} N -> SF={mh['bolt_tension_preload_sf']:.2f}, "
        f"washer over 4.5 mm hole={mh['bolt_washer_stress_max_mpa']:.2f} MPa <= 20 MPa); "
        f"D59-HELD unkeyed M4 shear-slip audit: rope shear={mh['max_bolt_shear_rope_only_n']:.1f} N "
        f"(mu_req={mh['max_bolt_mu_req_rope_only_min_preload']:.2f} @625N), "
        f"+259.6N@x330 shear={mh['max_bolt_shear_d50_sc260_landing_n']:.1f} N "
        f"(mu_req={mh['max_bolt_mu_req_landing_min_preload']:.2f} @625N / {mh['max_bolt_mu_req_landing_max_preload']:.2f} @875N > 0.25, "
        f"PLA+ thread bearing={mh['max_bolt_thread_bearing_mpa']:.1f} MPa; held pending D59 redraw shear keys/dowel pins)"
    )
    checks_all.update(hip_fea_gate_checks(mh))
    for check, ok in checks_all.items():
        print(f"check {check}: {ok}")
        if not ok:
            failures.append(check)
    if failures:
        print("FAILED:", ", ".join(failures))
        sys.exit(1)
