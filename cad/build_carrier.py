"""Leg carriers: the parts that turn about the ab/ad axes (decisions D12-D17).

Every dimension comes from cad/parameters.py. A carrier is built in the body
frame at the front end. The rear carriers are the front ones mirrored
fore-aft (D12); side -1 builds the right carriers with their own ab/ad drum
plane (D15). One printed part per corner holds:

- the ab/ad hub on the ab/ad shaft and the ab/ad large drum (D13 sector
  centred on the ab/ad motor, hub at the D10 envelope radius, web cut back
  around the pitch motors);
- the seat of the 20 mm pitch shaft, which the ab/ad shaft crosses through a
  cross hole (D17);
- the shared pitch motor plate (D12);
- struts and 693 housings for the outboard dowels of both pitch small drums (D14).
"""

import math
import sys

import cadquery as cq
import numpy as np

from cad import parameters as P
from cad.build_capstan import _end_frame, _sector, _terminate, hardware_span, tensioner_layout, termination_checks
from cad.build_chassis import cam_mount, core_half, tof_mount
from cad.build_ebox import fits_bed
from cad.build_hip import (
    _box, _swept, _xcyl, _ycyl, abad_motor, axis_yz, hip_block_front, side_clock, small_drum_envelope,
)

CORNERS = {"FL": ("front", 1), "FR": ("front", -1), "BL": ("rear", 1), "BR": ("rear", -1)}
SIDES = (1, -1)
JOINTS = ("A", "B")
TOL_MM3 = 0.01
SWEEP = np.linspace(-P.ABAD_RANGE_DEG, P.ABAD_RANGE_DEG, 7)
XH = P.BODY_LENGTH / 2
ZA = P.ABAD_AXIS_Z
T = P.LARGE_DRUM_RIM_THICK
R = P.CAPSTAN_CENTRE_DIST


def _wp(shape) -> cq.Workplane:
    return cq.Workplane("XY").newObject([shape])


def _xz_box(cx, cz, ux, uz, along, across, y0, y1) -> cq.Workplane:
    """Box in the pitch plane: `along` mm in direction (ux, uz), `across` mm normal to it, from y0 to y1."""
    y0, y1 = sorted((y0, y1))
    ang = -math.degrees(math.atan2(uz, ux))
    return (
        cq.Workplane("XY").box(along, y1 - y0, across)
        .rotate((0, 0, 0), (0, 1, 0), ang)
        .translate((cx, (y0 + y1) / 2, cz))
    )


def pitch_xz(r: float, clock: float) -> tuple[float, float]:
    """Body x, z of a point at radius r and clock (0 down, 90 forward) about the front pitch axis."""
    t = math.radians(clock)
    return XH + r * math.sin(t), ZA - r * math.cos(t)


def outward(clock: float) -> tuple[float, float]:
    t = math.radians(clock)
    return math.sin(t), -math.cos(t)


def pitch_stations(joint: str) -> dict:
    """Small drum, 693 and housing stations along Y (left leg) for a pitch joint."""
    ext = 0.0 if joint == "A" else P.SMALL_DRUM_B_HUB_EXT
    y_sd0 = P.PITCH_MOTOR_PLATE_Y1 + P.ABAD_DRUM_GAP
    boss_end = y_sd0 + P.small_drum_length(ext)
    brg0 = boss_end + P.OUTBOARD_BEARING_GAP
    brg1 = brg0 + P.BEARING_693[2]
    return {
        "clock": P.pitch_motor_clock_deg("front", joint), "ext": ext, "y_sd0": y_sd0,
        "boss_end": boss_end, "brg0": brg0, "brg1": brg1, "back": brg1 + P.OUTBOARD_HOUSING_WALL,
    }


def abad_shaft_x1(side: int) -> float:
    return P.abad_drive(side)["drum_x0"] - P.ABAD_SHAFT_END_GAP


def pitch_motor_envelope(side: int, joint: str, margin: float = 0.0):
    cx, cz = pitch_xz(R, pitch_stations(joint)["clock"])
    y0 = P.PITCH_MOTOR_FACE_Y - P.MOTOR_HEIGHT - margin
    return _ycyl(side * y0, side * P.PITCH_MOTOR_FACE_Y, cx, cz, P.MOTOR_DIA / 2 + margin)


def _pocket_outline(centre: float, half: float) -> list[tuple[float, float]]:
    """Points along the edges of the tensioner pockets at both ends of a large drum sector, in the drum's sketch frame,
    as _terminate cuts them (inside the rim's inner face)."""
    lay = tensioner_layout()
    r_in = P.LARGE_DRUM_RIM_R - P.LARGE_DRUM_RIM_BAND
    pts = []
    for end in (1, -1):
        xy, _ = _end_frame(centre, half, end)
        for s0, s1, depth in lay["pockets"]:
            n0 = lay["axis_r"] - depth
            for i in range(81):
                f = i / 80
                for s, n in ((s0 + (s1 - s0) * f, n0), (s0 + (s1 - s0) * f, r_in), (s0, n0 + (r_in - n0) * f),
                             (s1, n0 + (r_in - n0) * f)):
                    x, y = xy(s, n)
                    if math.hypot(x, y) <= r_in:
                        pts.append((x, y))
    return pts


def abad_holes(side: int) -> list[tuple[float, float, float]]:
    """The ab/ad drum's three lightening holes (x, y, radius) in its sketch frame: each at most 0.55 of the web's span
    across, and small enough to leave LARGE_DRUM_WEB_MIN to every tensioner pocket. The pockets moved when the screw
    axis came down for the rope over the washer, and the outer holes left 1.46 mm (Neon re-check 2026-12-02,
    dog1-hardware-4 R4-1)."""
    centre, half = side_clock(side, P.ABAD_DRIVE_CLOCK_DEG), P.ABAD_DRUM_SECTOR_DEG / 2
    r_in = P.LARGE_DRUM_RIM_R - P.LARGE_DRUM_RIM_BAND
    r_hc = (P.CARRIER_HUB_R + r_in) / 2
    hole_r = 0.55 * (r_in - P.CARRIER_HUB_R) / 2
    pts = _pocket_outline(centre, half)
    out = []
    for k in (-1, 0, 1):
        a = math.radians(centre + k * half / 2)
        x, y = r_hc * math.cos(a), r_hc * math.sin(a)
        room = min(math.hypot(px - x, py - y) for px, py in pts) - P.LARGE_DRUM_WEB_MIN
        r = min(hole_r, room)
        if r < 1.0:  # pockets too close for a hole: a negative radius built nothing and passed (dog1-hardware-5 R5-1)
            raise ValueError(f"no room for an ab/ad lightening hole at {x:.1f}, {y:.1f}: {r:.2f} mm")
        out.append((x, y, r))
    return out


def abad_web_missing_mm3(side: int, drum=None) -> float:
    """PETG missing from a LARGE_DRUM_WEB_MIN band round each lightening hole, through the web, in the built ab/ad
    drum: 0 when every pocket, groove and motor cut stands that far off the holes. Measured on the solid, so a cut
    from any feature counts (Neon re-check 2026-12-02, dog1-hardware-5 R5-1; abad_holes sizes the holes)."""
    drum = abad_drum(side) if drum is None else drum
    tw = P.LARGE_DRUM_WEB_THICK
    rG = abad_drum_plane(side).rG
    missing = 0.0
    for x, y, r in abad_holes(side):
        band = (cq.Workplane("XY").workplane(offset=(T - tw) / 2 + 0.05).center(x, y)
                .circle(r + P.LARGE_DRUM_WEB_MIN).circle(r + 0.05).extrude(tw - 0.1)).val().transformShape(rG)
        missing += band.cut(drum).Volume()
    return missing


def abad_drum(side: int):
    """Ab/ad large drum in the body frame (front end)."""
    centre = side_clock(side, P.ABAD_DRIVE_CLOCK_DEG)
    r_eff = P.CAPSTAN_LARGE_DRUM_D_EFF / 2
    r_rim = P.LARGE_DRUM_RIM_R
    r_in = r_rim - P.LARGE_DRUM_RIM_BAND
    half = P.ABAD_DRUM_SECTOR_DEG / 2
    tw = P.LARGE_DRUM_WEB_THICK
    rim = _sector(r_rim, half, T, 0.0, centre).cut(_sector(r_in, half + 1.0, T, 0.0, centre))
    web = _sector(r_in + 0.5, half, tw, (T - tw) / 2, centre)
    hub = cq.Workplane("XY").circle(P.CARRIER_HUB_R).extrude(T)
    drum = rim.union(web).union(hub)
    for x, y, r in abad_holes(side):
        drum = drum.cut(cq.Workplane("XY").center(x, y).circle(r).extrude(T))
    drum = drum.cut(cq.Solid.makeTorus(r_eff, P.ROPE_DIAMETER / 2 + 0.1).translate(cq.Vector(0, 0, T / 2)))
    drum = _terminate(drum, centre, half)
    shape = drum.val().transformShape(abad_drum_plane(side).rG)
    for j in JOINTS:
        shape = shape.cut(pitch_motor_envelope(side, j, P.ABAD_DRUM_MOTOR_CUT))
    return shape


def abad_drum_plane(side: int) -> cq.Plane:
    """The ab/ad drum's sketch frame in the body frame (front end)."""
    ya, za = axis_yz(side)
    return cq.Plane(origin=(P.abad_drive(side)["drum_x0"], ya, za), xDir=(0, 1, 0), normal=(1, 0, 0))


def abad_tensioner_clearances(side: int) -> tuple[float, float]:
    """Pitch motors to the ab/ad drum's screw hardware (review 2026-12-01, D1M-2): at the
    jackscrew end over the whole travel, and at the fixed end, the one nearer the motors,
    with its screw drawn fully in."""
    centre, half = side_clock(side, P.ABAD_DRIVE_CLOCK_DEG), P.ABAD_DRUM_SECTOR_DEG / 2
    lay, plane = tensioner_layout(), abad_drum_plane(side)
    motors = [pitch_motor_envelope(side, j) for j in JOINTS]

    def gap(end, t0, t1):
        xy, t = _end_frame(centre, half, end)
        cyls = [cq.Solid.makeCylinder(rad, s1 - s0, cq.Vector(*xy(s0, lay["axis_r"]), T / 2), cq.Vector(*t, 0))
                for s0, s1, rad in hardware_span(lay, t0, t1)]
        return min(c.transformShape(plane.rG).distance(m) for c in cyls for m in motors)

    slack = {end: gap(end, 0.0, P.TENSIONER_TRAVEL) for end in (1, -1)}
    jack = max(slack, key=slack.get)
    return slack[jack], gap(-jack, P.TENSIONER_TRAVEL, P.TENSIONER_TRAVEL)


def carrier_front(side: int) -> cq.Workplane:
    ya, za = axis_yz(side)
    s = side
    x0 = P.CARRIER_X0
    dv = P.abad_drive(side)
    body = _wp(_xcyl(x0, dv["drum_x0"] + T, ya, za, P.CARRIER_HUB_R))
    body = body.union(_ycyl(s * P.CARRIER_PITCH_BOSS_Y0, s * P.CARRIER_PITCH_BOSS_Y1, XH, za, P.CARRIER_PITCH_BOSS_R))
    body = body.union(abad_drum(side))

    py0, py1 = P.PITCH_MOTOR_FACE_Y, P.PITCH_MOTOR_PLATE_Y1
    centres = {}
    for j in JOINTS:
        st = pitch_stations(j)
        cx, cz = pitch_xz(R, st["clock"])
        centres[j] = (cx, cz)
        ux, uz = outward(st["clock"])
        body = body.union(_ycyl(s * py0, s * py1, cx, cz, P.PITCH_MOTOR_PLATE_DISC_D / 2))
        dx, dz = cx - XH, cz - za
        ln = math.hypot(dx, dz)
        body = body.union(_xz_box((XH + cx) / 2, (za + cz) / 2, dx / ln, dz / ln, ln, P.CARRIER_WEB_W, s * py0, s * py1))
        # Inboard & outboard stiffening ribs on boss-to-motor webs (clear of motors, washers, small drums & Drum A).
        body = body.union(_xz_box(XH + ux * (10.0 + P.PITCH_WEB_INBOARD_R1) / 2,
                                  za + uz * (10.0 + P.PITCH_WEB_INBOARD_R1) / 2,
                                  ux, uz, P.PITCH_WEB_INBOARD_R1 - 10.0, P.PITCH_WEB_INBOARD_W,
                                  s * P.CARRIER_PITCH_BOSS_Y0, s * py0))
        body = body.union(_xz_box(XH + ux * (10.0 + P.PITCH_WEB_OUTBOARD_R1) / 2,
                                  za + uz * (10.0 + P.PITCH_WEB_OUTBOARD_R1) / 2,
                                  ux, uz, P.PITCH_WEB_OUTBOARD_R1 - 10.0, P.CARRIER_WEB_W,
                                  s * py1, s * P.CARRIER_PITCH_BOSS_Y1))
        r0 = P.OUTBOARD_STRUT_R0
        depth = P.PITCH_B_STRUT_DEPTH if j == "B" else P.PITCH_A_STRUT_DEPTH
        r1 = r0 + depth
        sw = P.PITCH_B_STRUT_W if j == "B" else P.OUTBOARD_STRUT_W
        rm = (r0 + r1) / 2
        body = body.union(_xz_box(cx + ux * rm, cz + uz * rm, ux, uz, r1 - r0, sw,
                                  s * py0, s * st["back"]))
        body = body.union(_ycyl(s * st["brg0"], s * st["back"], cx, cz, P.OUTBOARD_HOUSING_R))
        body = body.union(_xz_box(cx + ux * r1 / 2, cz + uz * r1 / 2, ux, uz, r1, sw,
                                  s * st["brg0"], s * st["back"]))
    (ax, az), (bx, bz) = centres["A"], centres["B"]
    ln = math.hypot(bx - ax, bz - az)
    body = body.union(_xz_box((ax + bx) / 2, (az + bz) / 2, (bx - ax) / ln, (bz - az) / ln, ln,
                              P.CARRIER_WEB_W, s * py0, s * py1))
    # Full-chord base support plate + A-to-B triangulation bridge at PITCH_STRUT_BRIDGE_R (clear of M3 motor washers),
    # plus in-plane radial cheek gussets and rear flange flanking Joint B along u_b (|u_b . n| = 0;
    # Audit 2026-12-07, DOG1-CAD-BOM-DOCS-6 & Council R1 OPUS-R1-3).
    st_a = pitch_stations("A")
    u_a, u_b = outward(st_a["clock"]), outward(pitch_stations("B")["clock"])
    v_b = (-u_b[1], u_b[0])
    rm_br = P.PITCH_STRUT_BRIDGE_R
    pa = (ax + u_a[0] * rm_br, az + u_a[1] * rm_br)
    pb = (bx + u_b[0] * rm_br, bz + u_b[1] * rm_br)
    bdx, bdz = pb[0] - pa[0], pb[1] - pa[1]
    bln = math.hypot(bdx, bdz)
    bux, buz = bdx / bln, bdz / bln
    mid_m = ((ax + bx) / 2, (az + bz) / 2)
    mid_b = ((pa[0] + pb[0]) / 2, (pa[1] + pb[1]) / 2)
    nox, noz = mid_b[0] - mid_m[0], mid_b[1] - mid_m[1]
    nd = math.hypot(nox, noz)
    span_n = nd + P.PITCH_STRUT_BRIDGE_T / 2 + 4.0
    cpx, cpz = mid_m[0] + (nox / nd) * (span_n / 2 - 2.0), mid_m[1] + (noz / nd) * (span_n / 2 - 2.0)
    body = body.union(_xz_box(cpx, cpz, bux, buz, bln + 12.0, span_n, s * py0, s * py1))
    body = body.union(_xz_box(mid_b[0], mid_b[1], bux, buz, bln, P.PITCH_STRUT_BRIDGE_T, s * py0, s * st_a["back"]))

    r_b1 = P.OUTBOARD_STRUT_R0 + P.PITCH_B_STRUT_DEPTH
    cheek_span_v = 2 * P.PITCH_B_CHEEK_OFFSET + P.PITCH_B_CHEEK_T
    for sgn in (-1, 1):
        u_low_mid = (P.PITCH_B_CHEEK_U0_LOW + r_b1) / 2
        body = body.union(_xz_box(bx + sgn * P.PITCH_B_CHEEK_OFFSET * v_b[0] + u_low_mid * u_b[0],
                                  bz + sgn * P.PITCH_B_CHEEK_OFFSET * v_b[1] + u_low_mid * u_b[1],
                                  u_b[0], u_b[1], r_b1 - P.PITCH_B_CHEEK_U0_LOW, P.PITCH_B_CHEEK_T,
                                  s * py0, s * P.CARRIER_PITCH_BOSS_Y1))
        u_hi_mid = (P.PITCH_B_CHEEK_U0_HI + r_b1) / 2
        body = body.union(_xz_box(bx + sgn * P.PITCH_B_CHEEK_OFFSET * v_b[0] + u_hi_mid * u_b[0],
                                  bz + sgn * P.PITCH_B_CHEEK_OFFSET * v_b[1] + u_hi_mid * u_b[1],
                                  u_b[0], u_b[1], r_b1 - P.PITCH_B_CHEEK_U0_HI, P.PITCH_B_CHEEK_T,
                                  s * py0, s * st_a["back"]))
    u_tie_mid = r_b1 - P.PITCH_B_REAR_TIE_DEPTH / 2
    body = body.union(_xz_box(bx + u_tie_mid * u_b[0], bz + u_tie_mid * u_b[1],
                              u_b[0], u_b[1], P.PITCH_B_REAR_TIE_DEPTH, cheek_span_v, s * py0, s * st_a["back"]))
    body = body.union(_xz_box(bx + (r_b1 / 2) * u_b[0], bz + (r_b1 / 2) * u_b[1],
                              u_b[0], u_b[1], r_b1, cheek_span_v, s * py0, s * py1))

    # Nothing aft of the hub face: the hip boss is there.
    body = body.cut(_box(x0 - 100.0, x0, -400.0, 400.0, -400.0, 400.0))

    # Pitch shaft seat (press fit, open outboard) and the ab/ad shaft bore that crosses it.
    body = body.cut(_ycyl(s * P.PITCH_SHAFT_Y0, s * (P.CARRIER_PITCH_BOSS_Y1 + 1.0), XH, za,
                          P.HIP_SHAFT_D / 2 - P.PRESS_FIT))
    body = body.cut(_xcyl(x0 - 1.0, abad_shaft_x1(side), ya, za, P.ABAD_SHAFT_D / 2 - P.PRESS_FIT))

    seat693 = P.BEARING_693[1] - 2 * P.PRESS_FIT
    for j in JOINTS:
        st = pitch_stations(j)
        cx, cz = centres[j]
        ux, uz = outward(st["clock"])
        body = body.cut(_ycyl(s * (py0 - 1.0), s * (py1 + 1.0), cx, cz, P.MOTOR_PILOT_D / 2))
        r = P.MOTOR_BOLT_CIRCLE / 2
        for a_deg in (45.0, 135.0, 225.0, 315.0):
            a = math.radians(a_deg)
            bx_, bz_ = cx + r * (math.cos(a) * ux - math.sin(a) * uz), cz + r * (math.cos(a) * uz + math.sin(a) * ux)
            body = body.cut(_ycyl(s * (py0 - 1.0), s * (py1 + 1.0), bx_, bz_, P.M3_CLEAR / 2))
        body = body.cut(_ycyl(s * (st["brg0"] - 1.0), s * st["brg1"], cx, cz, seat693 / 2))
        body = body.cut(_ycyl(s * st["brg1"], s * (st["back"] + 1.0), cx, cz, P.OUTBOARD_SHOULDER_D / 2))
    return body


PART_QTY = {f"carrier_{c.lower()}": 1 for c in CORNERS}


def parts(fronts=None) -> dict[str, cq.Workplane]:
    fronts = fronts or {side: carrier_front(side) for side in SIDES}
    return {
        f"carrier_{c.lower()}": (fronts[side] if end == "front" else fronts[side].mirror("YZ"))
        for c, (end, side) in CORNERS.items()
    }


# --------------------------------------------------------------------------
# Checks
# --------------------------------------------------------------------------
def pitch_drum_bands(side: int) -> list:
    """Swept pitch drum discs and crank hub discs about the pitch axis, carrier frame."""
    out = []
    r = P.LARGE_DRUM_RIM_R + P.CARRIER_PART_MARGIN
    for y0 in (P.PITCH_DRUM_INNER_Y, P.DRUM_B_Y0):
        out.append(_ycyl(side * (y0 - 0.5), side * (y0 + T + 0.5), XH, ZA, r))
    rc = P.CRANK_HUB_D / 2 + P.CARRIER_PART_MARGIN
    for y0 in (P.CRANK_A_Y0, P.CRANK_B_Y0):
        out.append(_ycyl(side * (y0 - 0.5), side * (y0 + P.LINK_THICK + 0.5), XH, ZA, rc))
    return out


def pitch_drive_solids(side: int) -> list:
    out = []
    for j in JOINTS:
        st = pitch_stations(j)
        cx, cz = pitch_xz(R, st["clock"])
        out.append((f"pitch motor {j}", pitch_motor_envelope(side, j)))
        out.append((f"pitch small drum {j}", _ycyl(side * st["y_sd0"], side * st["boss_end"], cx, cz,
                                                  P.SMALL_DRUM_FLANGE_D / 2 + 0.5)))
    return out


def abad_strands(side: int, trim: float) -> list:
    """Ab/ad rope strands (body-fixed, front end), with the first `trim` mm off the large drum end."""
    v = P.abad_drive(side)
    ya, za = axis_yz(side)
    c = side_clock(side, P.ABAD_DRIVE_CLOCK_DEG)
    rl, rs = P.CAPSTAN_LARGE_DRUM_D_EFF / 2, P.CAPSTAN_SMALL_DRUM_D_EFF / 2
    r = P.ROPE_DIAMETER / 2 + P.ROPE_STRAND_MARGIN
    half_core = P.SMALL_DRUM_WRAPS * P.ROPE_GROOVE_PITCH / 2
    out = []
    for sgn in (-1, 1):
        a = math.radians(c + sgn * P.CAPSTAN_TANGENT_DEG)
        pl = cq.Vector(v["rope_x"], ya + rl * math.cos(a), za + rl * math.sin(a))
        for dx in (-half_core, 0.0, half_core):
            ps = cq.Vector(v["rope_x"] + dx, v["motor_y"] + rs * math.cos(a), v["motor_z"] + rs * math.sin(a))
            d = ps - pl
            u = d.normalized()
            out.append(cq.Solid.makeCylinder(r, d.Length - trim, pl + u * trim, u))
    return out


def pitch_shaft(side: int):
    return _ycyl(side * P.PITCH_SHAFT_Y0, side * P.PITCH_SHAFT_Y1, XH, ZA, P.HIP_SHAFT_D / 2)


def pitch_collar(side: int):
    y0 = P.CRANK_B_Y0 + P.LINK_THICK + P.PITCH_COLLAR_CLEAR
    return _ycyl(side * y0, side * (y0 + P.PITCH_COLLAR_L), XH, ZA, P.PITCH_COLLAR_OD / 2)


def _bb_overlap(a, b) -> bool:
    p, q = a.BoundingBox(), b.BoundingBox()
    return not (p.xmax < q.xmin or q.xmax < p.xmin or p.ymax < q.ymin or q.ymax < p.ymin
                or p.zmax < q.zmin or q.zmax < p.zmin)


def _hits(a, b) -> bool:
    return _bb_overlap(a, b) and a.intersect(b).Volume() >= TOL_MM3


def design_checks(side: int, wp: cq.Workplane, hip) -> dict[str, bool]:
    s = wp.val()
    statics = [("hip block", hip), ("front core half", core_half(front=True).val()),
               ("ToF bracket", tof_mount().val()), ("camera bracket", cam_mount().val())]
    drives = [("left ab/ad motor", abad_motor(1)), ("right ab/ad motor", abad_motor(-1)),
              ("own ab/ad small drum (0.5 mm)", small_drum_envelope(side, 0.5)),
              ("other ab/ad small drum (1.5 mm)", small_drum_envelope(-side))]
    strands = abad_strands(side, P.ABAD_STRAND_TRIM) + abad_strands(-side, 0.0)
    shaft = pitch_shaft(side)
    collar = pitch_collar(side)
    hit = set()
    for a in SWEEP:
        sw = _swept(s, side, float(a))
        sh = _swept(shaft, side, float(a))
        cl = _swept(collar, side, float(a))
        for name, o in statics + drives:
            if name not in hit and (_hits(sw, o) or _hits(sh, o) or _hits(cl, o)):
                hit.add(name)
        if "strands" not in hit and any(_hits(sw, x) for x in strands):
            hit.add("strands")
    checks = {f"carrier and pitch shaft clear of the {n} at every ab/ad angle": n not in hit for n, _ in statics + drives}
    checks["carrier clear of the ab/ad rope strands at every ab/ad angle"] = "strands" not in hit
    checks["carrier clear of the pitch drum and crank hub sweeps"] = not any(_hits(s, b) for b in pitch_drum_bands(side))
    checks["carrier clear of the pitch motors and small drums"] = not any(_hits(s, o) for _n, o in pitch_drive_solids(side))
    washer_clear = True
    for j in JOINTS:
        st = pitch_stations(j)
        cx, cz = pitch_xz(R, st["clock"])
        ux, uz = outward(st["clock"])
        r_bc = P.MOTOR_BOLT_CIRCLE / 2
        for a_deg in (45.0, 135.0, 225.0, 315.0):
            a = math.radians(a_deg)
            bx_ = cx + r_bc * (math.cos(a) * ux - math.sin(a) * uz)
            bz_ = cz + r_bc * (math.cos(a) * uz + math.sin(a) * ux)
            wc = _ycyl(side * (P.PITCH_MOTOR_PLATE_Y1 + 0.1), side * (P.PITCH_MOTOR_PLATE_Y1 + 4.1),
                       bx_, bz_, P.TENSIONER_WASHER_D / 2 + 1.5)
            if _hits(s, wc):
                washer_clear = False
    checks["carrier clears all 8 pitch-motor M3 washers by >= 1.5 mm"] = washer_clear
    checks[f"ab/ad drum keeps {P.LARGE_DRUM_WEB_MIN} mm between its pockets and lightening holes"] = (
        abad_web_missing_mm3(side) < TOL_MM3)
    return checks


# 2D sweep of the links and pitch rope strands against the struts and housings.
def _pol(r, th):
    t = np.radians(th)
    return np.stack([r * np.sin(t), -r * np.cos(t)], axis=-1)


def _rot90(v):
    return np.stack([-v[..., 1], v[..., 0]], axis=-1)


def link_poses(end=None):
    """Link points for every allowed pose; end applies the D19 toward-centre limit."""
    c, d, m = P.LEG_UPPER_LINK_C, P.LEG_LOWER_LINK_D, P.FOOT_BALL_OFFSET_M
    d0 = P.zero_pose_crank_half_angle_deg()
    qs = np.arange(-P.JOINT_A_RANGE_DEG, P.JOINT_A_RANGE_DEG + 1e-6, 2.5)
    qa_g, qb_g = np.meshgrid(qs, qs, indexing="ij")
    ok = np.vectorize(lambda a, b: P.joint_pose_allowed(a, b, end))(qa_g, qb_g)
    qa, qb = qa_g[ok], qb_g[ok]
    ea, eb = _pol(c, d0 + qa), _pol(c, -d0 + qb)
    half = np.linalg.norm(eb - ea, axis=-1, keepdims=True) / 2
    ex = (eb - ea) / (2 * half)
    hgt = np.sqrt(d * d - half ** 2)
    mid = (ea + eb) / 2
    k1, k2 = mid + hgt * _rot90(ex), mid - hgt * _rot90(ex)
    far = np.linalg.norm(k1, axis=-1) > np.linalg.norm(k2, axis=-1)
    k = np.where(far[..., None], k1, k2)
    el = (k - eb) / d
    phi = math.radians(P.FOOT_ANGLE_PHI)
    f = k + m * math.cos(phi) * el + m * math.sin(phi) * _rot90(el)
    return ea, eb, k, f


def _seg(q, a, b):
    qe, a, ab = q[:, None, :], a[None], (b - a)[None]
    t = np.clip(((qe - a) * ab).sum(-1) / (ab * ab).sum(-1), 0.0, 1.0)
    return np.linalg.norm(qe - (a + t[..., None] * ab), axis=-1)


def _disc(q, cc):
    return np.linalg.norm(q[:, None, :] - cc[None], axis=-1)


def _seg1(q, a, b):
    ab = b - a
    t = np.clip(((q - a) @ ab) / (ab @ ab), 0.0, 1.0)
    return np.linalg.norm(q - (a + t[:, None] * ab), axis=1)


def link_bodies() -> list:
    ea, eb, k, f = link_poses()
    o = np.zeros_like(ea)
    hw, boss, hub, fb = P.LINK_WIDTH / 2, P.LINK_BOSS_D / 2, P.CRANK_HUB_D / 2, P.FOOT_MOUNT_BOSS_D / 2
    lt = P.LINK_THICK

    def mn(*xs):
        return np.minimum.reduce(xs)

    return [
        ("crank A", P.CRANK_A_Y0, P.CRANK_A_Y0 + lt,
         lambda q: mn(_disc(q, o) - hub, _seg(q, o, ea) - hw, _disc(q, ea) - boss)),
        ("front distal link", P.DISTAL_FRONT_Y0, P.DISTAL_FRONT_Y0 + lt,
         lambda q: mn(_seg(q, ea, k) - hw, _disc(q, ea) - boss, _disc(q, k) - boss)),
        ("crank B", P.CRANK_B_Y0, P.CRANK_B_Y0 + lt,
         lambda q: mn(_disc(q, o) - hub, _seg(q, o, eb) - hw, _disc(q, eb) - boss)),
        ("rear distal link", P.DISTAL_REAR_Y0, P.PITCH_STACK_Y1,
         lambda q: mn(_seg(q, eb, k) - hw, _seg(q, k, f) - hw, _disc(q, eb) - boss, _disc(q, k) - boss,
                      _disc(q, f) - fb)),
        ("foot spigot and cup", P.PITCH_STACK_Y1, P.PITCH_STACK_Y1 + P.FOOT_SPIGOT_LEN + P.FOOT_CUP_THICK,
         lambda q: _disc(q, f) - fb),
    ]


def rope_strand_segments(end: str) -> list:
    rl, rs = P.CAPSTAN_LARGE_DRUM_D_EFF / 2, P.CAPSTAN_SMALL_DRUM_D_EFF / 2
    w = P.SMALL_DRUM_WRAPS * P.ROPE_GROOVE_PITCH / 2 + P.ROPE_DIAMETER / 2
    out = []
    for j, yp in (("A", P.ROPE_PLANE_A_Y), ("B", P.ROPE_PLANE_B_Y)):
        psi = P.pitch_motor_clock_deg(end, j)
        cs = _pol(R, psi)
        for sgn in (-1, 1):
            n = _pol(1.0, psi + sgn * P.CAPSTAN_TANGENT_DEG)
            out.append((f"rope {j}", yp - w, yp + w, rl * n, cs + rs * n))
    return out


def joint_b_brace_normals() -> list[tuple[str, tuple[float, float]]]:
    """Unit pitch-plane normals (nx, nz) of every brace wall supporting Joint B's 693 strut."""
    st_a, st_b = pitch_stations("A"), pitch_stations("B")
    c_a = pitch_xz(R, st_a["clock"])
    c_b = pitch_xz(R, st_b["clock"])
    u_a, u_b = outward(st_a["clock"]), outward(st_b["clock"])
    v_b = (-u_b[1], u_b[0])
    rm = P.PITCH_STRUT_BRIDGE_R
    bdx = (c_b[0] + u_b[0] * rm) - (c_a[0] + u_a[0] * rm)
    bdz = (c_b[1] + u_b[1] * rm) - (c_a[1] + u_a[1] * rm)
    bln = math.hypot(bdx, bdz)
    n_bridge = (-bdz / bln, bdx / bln)
    return [
        ("radial spine B", v_b),
        ("twin cheek gussets B", v_b),
        ("A-B bridge", n_bridge),
    ]


def _hex8_q6_ke(h: float, e_mod: float = 2100.0, nu: float = 0.35) -> tuple[np.ndarray, np.ndarray]:
    """Wilson Q6 incompatible-modes 8-node hexahedral stiffness matrix (static condensation of 9 bubble DOFs)
    and centroid stress matrix D*B0. Eliminates parasitic shear locking in bending."""
    lam = e_mod * nu / ((1.0 + nu) * (1.0 - 2.0 * nu))
    mu = e_mod / (2.0 * (1.0 + nu))
    d_mat = np.array([
        [lam + 2 * mu, lam, lam, 0, 0, 0],
        [lam, lam + 2 * mu, lam, 0, 0, 0],
        [lam, lam, lam + 2 * mu, 0, 0, 0],
        [0, 0, 0, mu, 0, 0],
        [0, 0, 0, 0, mu, 0],
        [0, 0, 0, 0, 0, mu],
    ], dtype=float)
    nc = np.array([[-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1],
                   [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]], dtype=float)
    kuu = np.zeros((24, 24))
    kua = np.zeros((24, 9))
    kaa = np.zeros((9, 9))
    gp = (-1.0 / math.sqrt(3.0), 1.0 / math.sqrt(3.0))
    det_j, inv_j = (h / 2.0) ** 3, 2.0 / h
    for xi in gp:
        for eta in gp:
            for zeta in gp:
                dn = np.zeros((8, 3))
                for i in range(8):
                    sx, sy, sz = nc[i]
                    dn[i, 0] = 0.125 * sx * (1.0 + sy * eta) * (1.0 + sz * zeta) * inv_j
                    dn[i, 1] = 0.125 * (1.0 + sx * xi) * sy * (1.0 + sz * zeta) * inv_j
                    dn[i, 2] = 0.125 * (1.0 + sx * xi) * (1.0 + sy * eta) * sz * inv_j
                bu = np.zeros((6, 24))
                for i in range(8):
                    bu[0, 3 * i] = dn[i, 0]
                    bu[1, 3 * i + 1] = dn[i, 1]
                    bu[2, 3 * i + 2] = dn[i, 2]
                    bu[3, 3 * i] = dn[i, 1]
                    bu[3, 3 * i + 1] = dn[i, 0]
                    bu[4, 3 * i + 1] = dn[i, 2]
                    bu[4, 3 * i + 2] = dn[i, 1]
                    bu[5, 3 * i] = dn[i, 2]
                    bu[5, 3 * i + 2] = dn[i, 0]
                dp = (-2.0 * xi * inv_j, -2.0 * eta * inv_j, -2.0 * zeta * inv_j)
                ba = np.zeros((6, 9))
                ba[0, 0] = dp[0]; ba[3, 1] = dp[0]; ba[5, 2] = dp[0]
                ba[3, 3] = dp[1]; ba[1, 4] = dp[1]; ba[4, 5] = dp[1]
                ba[5, 6] = dp[2]; ba[4, 7] = dp[2]; ba[2, 8] = dp[2]
                kuu += (bu.T @ d_mat @ bu) * det_j
                kua += (bu.T @ d_mat @ ba) * det_j
                kaa += (ba.T @ d_mat @ ba) * det_j
    ke = kuu - kua @ np.linalg.solve(kaa, kua.T)
    dn0 = 0.125 * nc * inv_j
    b0 = np.zeros((6, 24))
    for i in range(8):
        b0[0, 3 * i] = dn0[i, 0]
        b0[1, 3 * i + 1] = dn0[i, 1]
        b0[2, 3 * i + 2] = dn0[i, 2]
        b0[3, 3 * i] = dn0[i, 1]
        b0[3, 3 * i + 1] = dn0[i, 0]
        b0[4, 3 * i + 1] = dn0[i, 2]
        b0[4, 3 * i + 2] = dn0[i, 1]
        b0[5, 3 * i] = dn0[i, 2]
        b0[5, 3 * i + 2] = dn0[i, 0]
    return ke, d_mat @ b0


def joint_b_strut_metrics(wp: cq.Workplane | None = None, voxel_mm: float = 2.5) -> dict[str, float]:
    """3D Wilson Q6 solid linear-elasticity FEA of Joint B's 693 support directly on the built left carrier,
    anchored at Motor B's mount pad (capturing full 4 mm motor-plate, radial-spine, cheek-gusset, and A-B bridge
    compliance under preload 127.6 N, working 1.29x, and landing 1.88x rope resultants; Council R1 OPUS-R1-3)."""
    import scipy.sparse as sp
    import scipy.sparse.linalg as spla
    import trimesh

    solid = (carrier_front(1) if wp is None else wp).val()
    st_a, st_b = pitch_stations("A"), pitch_stations("B")
    c_a = pitch_xz(R, st_a["clock"])
    c_b = pitch_xz(R, st_b["clock"])
    u_a, u_b = outward(st_a["clock"]), outward(st_b["clock"])
    rm = P.PITCH_STRUT_BRIDGE_R
    p_a = (c_a[0] + u_a[0] * rm, c_a[1] + u_a[1] * rm)
    p_b = (c_b[0] + u_b[0] * rm, c_b[1] + u_b[1] * rm)
    base_hits = [
        solid.isInside(cq.Vector(p_a[0] + t * (p_b[0] - p_a[0]), P.PITCH_MOTOR_PLATE_Y1 - 1.0,
                                 p_a[1] + t * (p_b[1] - p_a[1])))
        for t in np.linspace(0.0, 1.0, 41)
    ]
    min_dot = min(abs(u_b[0] * nx + u_b[1] * nz) for _name, (nx, nz) in joint_b_brace_normals())

    verts, tris = solid.tessellate(0.15)
    mesh = trimesh.Trimesh(vertices=[(v.x, v.y, v.z) for v in verts], faces=tris, process=True)
    vox = mesh.voxelized(pitch=voxel_mm).fill()
    vc = vox.points
    mask_roi = (
        (vc[:, 0] >= 174.0) & (vc[:, 0] <= 290.0)
        & (vc[:, 1] >= 74.0) & (vc[:, 1] <= 148.0)
        & (vc[:, 2] >= -56.0) & (vc[:, 2] <= 100.0)
    )
    idx_all = vox.sparse_indices[mask_roi]
    offs = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]])
    uniq_ijk, inv = np.unique((idx_all[:, None, :] + offs[None, :, :]).reshape(-1, 3), axis=0, return_inverse=True)
    el_nodes = inv.reshape(-1, 8)
    ne, nn = len(idx_all), len(uniq_ijk)
    node_xyz = (vox.transform[:3, :3] @ (uniq_ijk - 0.5).T + vox.transform[:3, 3:4]).T
    el_xyz = vc[mask_roi]

    ke, db0 = _hex8_q6_ke(voxel_mm, e_mod=2100.0, nu=0.35)
    edofs = np.empty((ne, 24), dtype=np.int32)
    for a in range(8):
        edofs[:, 3 * a] = 3 * el_nodes[:, a]
        edofs[:, 3 * a + 1] = 3 * el_nodes[:, a] + 1
        edofs[:, 3 * a + 2] = 3 * el_nodes[:, a] + 2
    kmat = sp.coo_matrix(
        (np.tile(ke.ravel(), ne), (np.repeat(edofs, 24, axis=1).ravel(), np.tile(edofs, (1, 24)).ravel())),
        shape=(3 * nn, 3 * nn),
    ).tocsc()

    f_preload = 2.0 * 100.0 * math.sin(math.radians(P.CAPSTAN_TANGENT_DEG))
    dist_brg = np.hypot(node_xyz[:, 0] - c_b[0], node_xyz[:, 2] - c_b[1])
    load_nodes = np.where(
        (dist_brg <= P.OUTBOARD_HOUSING_R + 1.0)
        & (node_xyz[:, 1] >= st_b["brg0"] - 1.0)
        & (node_xyz[:, 1] <= st_b["back"] + 1.0)
    )[0]
    f_vec = np.zeros(3 * nn)
    for n in load_nodes:
        f_vec[3 * n] = -u_b[0] * f_preload / len(load_nodes)
        f_vec[3 * n + 2] = -u_b[1] * f_preload / len(load_nodes)

    # Anchor Motor B's stator mount bolt pad (true 693-vs-motor-shaft relative stiffness including 4 mm plate bending).
    motor_pad = (
        (np.hypot(node_xyz[:, 0] - c_b[0], node_xyz[:, 2] - c_b[1]) <= P.MOTOR_BOLT_CIRCLE / 2 + 3.5)
        & (node_xyz[:, 1] <= P.PITCH_MOTOR_FACE_Y + 1.0)
    )
    fn = np.where(motor_pad)[0]
    fd = np.concatenate([3 * fn, 3 * fn + 1, 3 * fn + 2])
    fr = np.setdiff1d(np.arange(3 * nn), fd)
    u = np.zeros(3 * nn)
    u[fr] = spla.spsolve(kmat[fr][:, fr], f_vec[fr])
    disp = -(float(u[3 * load_nodes].mean()) * u_b[0] + float(u[3 * load_nodes + 2].mean()) * u_b[1])
    stiffness = f_preload / disp

    sig = u[edofs] @ db0.T
    vm = np.sqrt(
        0.5 * ((sig[:, 0] - sig[:, 1]) ** 2 + (sig[:, 1] - sig[:, 2]) ** 2 + (sig[:, 2] - sig[:, 0]) ** 2)
        + 3.0 * (sig[:, 3] ** 2 + sig[:, 4] ** 2 + sig[:, 5] ** 2)
    )
    away = (
        (np.hypot(el_xyz[:, 0] - c_b[0], el_xyz[:, 2] - c_b[1]) > P.OUTBOARD_HOUSING_R + 3.0)
        | (el_xyz[:, 1] < st_b["brg0"] - 2.0)
    )
    away &= ~(
        (np.hypot(el_xyz[:, 0] - c_b[0], el_xyz[:, 2] - c_b[1]) <= P.MOTOR_BOLT_CIRCLE / 2 + 5.0)
        & (el_xyz[:, 1] <= P.PITCH_MOTOR_FACE_Y + 2.5)
    )
    vm_pre = float(vm[away].max())
    return {
        "stiffness_n_per_mm": stiffness,
        "stress_preload_mpa": vm_pre,
        "stress_working_mpa": 1.29 * vm_pre,
        "stress_landing_mpa": 1.88 * vm_pre,
        "bridge_base_supported_frac": sum(base_hits) / len(base_hits),
        "min_brace_normal_dot_ub": min_dot,
        "voxel_mm": voxel_mm,
        "elements": float(ne),
    }


def plane_samples(clock: float, joint: str = "A"):
    c = _pol(R, clock)
    u = _pol(1.0, clock)
    v = np.array([-u[1], u[0]])
    a = np.radians(np.arange(0.0, 360.0, 5.0))
    w = P.PITCH_B_STRUT_W if joint == "B" else P.OUTBOARD_STRUT_W
    r0 = P.OUTBOARD_STRUT_R0
    r1 = r0 + (P.PITCH_B_STRUT_DEPTH if joint == "B" else P.PITCH_A_STRUT_DEPTH)
    housing = [c + P.OUTBOARD_HOUSING_R * np.array([math.cos(t), math.sin(t)]) for t in a] + [c]
    housing += [c + u * r + v * q for r in np.linspace(0.0, r1, 9) for q in (-w / 2, w / 2)]
    strut = [c + u * r + v * q for r in np.linspace(r0, r1, 9) for q in (-w / 2, w / 2)]
    strut += [c + u * r + v * q for r in (r0, r1) for q in np.linspace(-w / 2, w / 2, 5)]
    return np.array(housing), np.array(strut)


def bridge_samples(end: str) -> np.ndarray:
    """2D pitch-plane samples of the A-to-B 693 strut triangulation bridge."""
    rm = P.PITCH_STRUT_BRIDGE_R
    pa = _pol(R + rm, P.pitch_motor_clock_deg(end, "A"))
    pb = _pol(R + rm, P.pitch_motor_clock_deg(end, "B"))
    d = pb - pa
    u = d / np.linalg.norm(d)
    n = np.array([-u[1], u[0]])
    t_vals = np.linspace(0.0, 1.0, 21)
    hw = P.PITCH_STRUT_BRIDGE_T / 2
    return np.array([pa + t * d + sgn * hw * n for t in t_vals for sgn in (-1.0, 0.0, 1.0)])


def joint_b_gusset_samples(end: str) -> np.ndarray:
    """2D pitch-plane samples of Joint B's twin cheek gussets and outer rear flange."""
    clock = P.pitch_motor_clock_deg(end, "B")
    c = _pol(R, clock)
    u = _pol(1.0, clock)
    v = np.array([-u[1], u[0]])
    r_b1 = P.OUTBOARD_STRUT_R0 + P.PITCH_B_STRUT_DEPTH
    off, ht = P.PITCH_B_CHEEK_OFFSET, P.PITCH_B_CHEEK_T / 2
    pts = []
    for sgn in (-1.0, 1.0):
        for ru in np.linspace(P.PITCH_B_CHEEK_U0_HI, r_b1, 13):
            for rv in (sgn * (off - ht), sgn * off, sgn * (off + ht)):
                pts.append(c + ru * u + rv * v)
    for ru in np.linspace(r_b1 - P.PITCH_B_REAR_TIE_DEPTH, r_b1, 5):
        for rv in np.linspace(-(off + ht), off + ht, 15):
            pts.append(c + ru * u + rv * v)
    return np.array(pts)


def plane_clearances(end: str, links: list):
    worst_link, worst_rope = (99.0, "none"), (99.0, "none")
    strands = rope_strand_segments(end)
    st_a = pitch_stations("A")
    y_col0 = P.CRANK_B_Y0 + P.LINK_THICK + P.PITCH_COLLAR_CLEAR
    a_col = np.radians(np.arange(0.0, 360.0, 10.0))
    collar_pts = np.array([[P.PITCH_COLLAR_OD / 2 * math.cos(t), P.PITCH_COLLAR_OD / 2 * math.sin(t)] for t in a_col])
    components = [
        ("strut bridge A-B", P.PITCH_MOTOR_PLATE_Y1, st_a["back"], bridge_samples(end)),
        ("joint B cheek gussets", P.PITCH_MOTOR_PLATE_Y1, st_a["back"], joint_b_gusset_samples(end)),
        ("pitch shaft collar", y_col0, y_col0 + P.PITCH_COLLAR_L, collar_pts),
    ]
    for j in JOINTS:
        st = pitch_stations(j)
        housing, strut = plane_samples(P.pitch_motor_clock_deg(end, j), j)
        components.append((f"693 housing {j}", st["brg0"], st["back"], housing))
        components.append((f"strut {j}", P.PITCH_MOTOR_PLATE_Y1, st["back"], strut))
    for cname, y0, y1, q in components:
        for lname, ly0, ly1, fn in links:
            if y0 < ly1 and y1 > ly0:
                val = float(fn(q).min())
                if val < worst_link[0]:
                    worst_link = (val, f"{cname} vs {lname}")
        for sname, sy0, sy1, a, b in strands:
            if y0 < sy1 and y1 > sy0:
                val = float(_seg1(q, a, b).min()) - P.ROPE_DIAMETER / 2
                if val < worst_rope[0]:
                    worst_rope = (val, f"{cname} vs {sname}")
    return worst_link, worst_rope


if __name__ == "__main__":
    failures = []
    fronts = {side: carrier_front(side) for side in SIDES}
    built = parts(fronts)
    for name, wp in built.items():
        s = wp.val()
        bb = s.BoundingBox()
        if not (s.isValid() and len(s.Solids()) == 1 and s.Volume() > 0 and fits_bed(bb)):
            failures.append(f"{name} (solids={len(s.Solids())})")
        print(f"{name}: valid={s.isValid()} vol={s.Volume():.0f} mm3 bbox={bb.xlen:.1f}x{bb.ylen:.1f}x{bb.zlen:.1f} "
              f"x=[{bb.xmin:.1f},{bb.xmax:.1f}] y=[{bb.ymin:.1f},{bb.ymax:.1f}] z=[{bb.zmin:.1f},{bb.zmax:.1f}] "
              f"bed={fits_bed(bb)} qty={PART_QTY[name]}")
    for c_front, c_rear in (("fl", "bl"), ("fr", "br")):
        f, r = built[f"carrier_{c_front}"].val(), built[f"carrier_{c_rear}"].val()
        if not (abs(f.Volume() - r.Volume()) <= 1e-6 * f.Volume()
                and abs(f.BoundingBox().xmin + r.BoundingBox().xmax) < 1e-6):
            failures.append(f"carrier_{c_rear} is not the fore-aft mirror of carrier_{c_front}")
    print(f"pitch shaft y {P.PITCH_SHAFT_Y0:.1f}-{P.PITCH_SHAFT_Y1:.1f} ({P.PITCH_SHAFT_L:.1f} mm), "
          f"ab/ad shafts x {P.ABAD_SHAFT_X0:.1f}-{abad_shaft_x1(1):.1f} (left) / -{abad_shaft_x1(-1):.1f} (right), "
          f"strand trim {P.ABAD_STRAND_TRIM:.1f} mm")
    m_b = joint_b_strut_metrics(fronts[1])
    print(f"joint B 693 3D Q6 FEA (h={m_b['voxel_mm']:.1f} mm, {int(m_b['elements'])} hex): "
          f"k={m_b['stiffness_n_per_mm']:.1f} N/mm, VM pre={m_b['stress_preload_mpa']:.1f} / "
          f"work={m_b['stress_working_mpa']:.1f} / land={m_b['stress_landing_mpa']:.1f} MPa, "
          f"bridge_base={100*m_b['bridge_base_supported_frac']:.0f}%, min|u_b.n|={m_b['min_brace_normal_dot_ub']:.3f}")
    geom = {
        "pitch boss radius differs from the ab/ad hub radius": abs(P.CARRIER_PITCH_BOSS_R - P.CARRIER_HUB_R) >= 0.5,
        "pitch shaft wall beyond the cross hole >= 4 mm":
            P.ABAD_AXIS_Y - P.ABAD_SHAFT_CROSS_HOLE_D / 2 - P.PITCH_SHAFT_Y0 >= 4.0,
        "carrier wall aft of the pitch shaft >= 3 mm": XH - P.HIP_SHAFT_D / 2 - P.CARRIER_X0 >= 3.0,
        "6801 seats and shoulder fit the shortened boss": P.ABAD_BOSS_L >= 2 * P.BEARING_6801[2] + 4.0,
        "joint B 693 support braced in-plane with 100% bridge base and 3D FEA k >= 300 N/mm, landing VM <= 15 MPa":
            m_b["bridge_base_supported_frac"] == 1.0 and m_b["min_brace_normal_dot_ub"] <= 0.5
            and m_b["stiffness_n_per_mm"] >= 300.0 and m_b["stress_landing_mpa"] <= 15.0,
    }
    hip = hip_block_front().val()
    for side in SIDES:
        tag = "left " if side > 0 else "right"
        d_motor = min(abad_drum(side).distance(pitch_motor_envelope(side, j)) for j in JOINTS)
        print(f"{tag} carrier: ab/ad drum plane x {P.abad_drive(side)['drum_x0']:.1f}, ab/ad drum to pitch motors {d_motor:.2f} mm")
        geom[f"{tag} ab/ad drum clears the pitch motors by >= 1.5 mm"] = d_motor >= P.ABAD_DRUM_MOTOR_CUT - 0.5
        front, plane = fronts[side].val(), abad_drum_plane(side)
        ends = termination_checks(lambda x, y, z: front.isInside(plane.toWorldCoords((x, y, z))),
                                  side_clock(side, P.ABAD_DRIVE_CLOCK_DEG), P.ABAD_DRUM_SECTOR_DEG / 2)
        geom.update({f"{tag} ab/ad drum {k}": ok for k, ok in ends.items()})
        jack, fixed = abad_tensioner_clearances(side)
        print(f"{tag} ab/ad screw hardware to the pitch motors: jackscrew end {jack:.2f} mm over the travel, "
              f"fixed end {fixed:.2f} mm drawn fully in")
        geom[f"{tag} ab/ad screw hardware clears the pitch motors"] = min(jack, fixed) >= P.TENSIONER_CLEAR
        for check, ok in design_checks(side, fronts[side], hip).items():
            print(f"check {tag} {check}: {ok}")
            if not ok:
                failures.append(f"{tag} {check}")
    links = link_bodies()
    for end in ("front", "rear"):
        (lv, lw), (rv, rw) = plane_clearances(end, links)
        print(f"{end} links vs struts/housings: {lv:+.1f} mm ({lw}); pitch rope strands: {rv:+.1f} mm ({rw})")
        geom[f"{end}: links clear struts and housings by >= {P.CARRIER_LINK_CLEARANCE_MIN} mm"] = lv >= P.CARRIER_LINK_CLEARANCE_MIN
        geom[f"{end}: pitch rope strands clear by >= {P.ROPE_STRAND_MARGIN} mm"] = rv >= P.ROPE_STRAND_MARGIN
    for check, ok in geom.items():
        print(f"check {check}: {ok}")
        if not ok:
            failures.append(check)
    if failures:
        print("FAILED:", ", ".join(failures))
        sys.exit(1)
