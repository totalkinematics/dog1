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
from cad.build_capstan import (
    _end_frame, _sector, _terminate, hardware_span, hex_socket_wall_checks, tensioner_layout, termination_checks,
)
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
    centre, half = P.abad_drum_sector(side)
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
    centre, half = P.abad_drum_sector(side)
    r_eff = P.CAPSTAN_LARGE_DRUM_D_EFF / 2
    r_rim = P.LARGE_DRUM_RIM_R
    r_in = r_rim - P.LARGE_DRUM_RIM_BAND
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
    centre, half = P.abad_drum_sector(side)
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
    y_boss1 = P.CARRIER_PITCH_BOSS_Y1
    st_a, st_b = pitch_stations("A"), pitch_stations("B")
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
        # Outboard boss-to-motor webs (clear of washers, small drums, Pitch Drum A & 3D pitch ropes).
        # Joint B's arm flares to 2 * PITCH_B_BYPASS_HALF_W to bridge seamlessly into the twin cheek shoulders
        # and outer bypass flanges, eliminating the 4 mm motor-plate hinge at r_boss = 65-68 mm (NEON-R2-2).
        if j == "A":
            body = body.union(_xz_box(XH + ux * (10.0 + P.PITCH_WEB_OUTBOARD_R1) / 2,
                                      za + uz * (10.0 + P.PITCH_WEB_OUTBOARD_R1) / 2,
                                      ux, uz, P.PITCH_WEB_OUTBOARD_R1 - 10.0, P.PITCH_WEB_A_OUTBOARD_W,
                                      s * py0, s * y_boss1))
            inb_a = _xz_box(XH + ux * (P.PITCH_WEB_A_INBOARD_R1 / 2),
                            za + uz * (P.PITCH_WEB_A_INBOARD_R1 / 2),
                            ux, uz, P.PITCH_WEB_A_INBOARD_R1, P.PITCH_WEB_A_INBOARD_W,
                            s * P.CARRIER_PITCH_BOSS_Y0, s * py0)
            inb_a = inb_a.cut(pitch_motor_envelope(side, "A", P.PITCH_WEB_INBOARD_CUT_MARGIN))
            inb_a = inb_a.cut(pitch_motor_envelope(side, "B", P.PITCH_WEB_INBOARD_CUT_MARGIN))
            body = body.union(inb_a)
        else:
            body = body.union(_xz_box(XH + ux * (10.0 + P.PITCH_WEB_OUTBOARD_R1) / 2,
                                      za + uz * (10.0 + P.PITCH_WEB_OUTBOARD_R1) / 2,
                                      ux, uz, P.PITCH_WEB_OUTBOARD_R1 - 10.0, 2.0 * P.PITCH_B_BYPASS_HALF_W,
                                      s * py0, s * y_boss1))
        r0 = P.OUTBOARD_STRUT_R0
        depth = P.PITCH_B_STRUT_DEPTH if j == "B" else P.PITCH_A_STRUT_DEPTH
        r1 = r0 + depth
        sw = P.PITCH_B_STRUT_W if j == "B" else P.PITCH_A_STRUT_W
        rm = (r0 + r1) / 2
        body = body.union(_xz_box(cx + ux * rm, cz + uz * rm, ux, uz, r1 - r0, sw,
                                  s * py0, s * st["back"]))
        body = body.union(_ycyl(s * st["brg0"], s * st["back"], cx, cz, P.OUTBOARD_HOUSING_R))
        cap_w = P.PITCH_B_CAP_NECK_W
        body = body.union(_xz_box(cx + ux * r1 / 2, cz + uz * r1 / 2, ux, uz, r1, cap_w,
                                  s * st["brg0"], s * st["back"]))
    (ax, az), (bx, bz) = centres["A"], centres["B"]
    ln = math.hypot(bx - ax, bz - az)
    body = body.union(_xz_box((ax + bx) / 2, (az + bz) / 2, (bx - ax) / ln, (bz - az) / ln, ln,
                              P.CARRIER_WEB_W, s * py0, s * py1))
    # Full-chord base support plate + A-to-B triangulation bridge at PITCH_STRUT_BRIDGE_R (seated on top of the
    # base plate at y = py1 - 0.1 so base-support sampling strictly below the bridge bottom is non-tautological),
    # continuous full-depth wrapped inboard/outboard boss-to-Motor-B bypass box (6.0 mm solid arch around both
    # +/-v_b flanks of Motor B, trimmed at CARRIER_UPPER_X0 = 169 mm above z = CARRIER_HUB_TRIM_Z with a bounded
    # upper M4 fastener relief pocket clearing the hip-block M4x25 heads/washers across [-30, +30] deg), closed
    # full-height portal frames around BOTH Joint A and Joint B 693 housings, and radial coaxial set-screw
    # hex-key access windows on both small drums (Audit 2026-12-07, DOG1-CAD-BOM-DOCS-6, R1-R4).
    u_a, u_b = outward(st_a["clock"]), outward(st_b["clock"])
    v_a, v_b = (-u_a[1], u_a[0]), (-u_b[1], u_b[0])
    r_a1 = P.OUTBOARD_STRUT_R0 + P.PITCH_A_STRUT_DEPTH
    r_b1 = P.OUTBOARD_STRUT_R0 + P.PITCH_B_STRUT_DEPTH
    bw = P.PITCH_B_BYPASS_HALF_W
    cheek_outer = P.PITCH_B_CHEEK_INNER + P.PITCH_B_CHEEK_T

    # Continuous full-depth inboard bypass beams flanking Motor B on BOTH -v_b and +v_b (y = BOSS_Y0..py0 = 22.75 mm),
    # inboard A-to-B tie web, and inboard pitch-boss reinforcement collar (circularly trimmed around 56 mm motors).
    u_in0, u_in1 = P.PITCH_B_INBOARD_U0, P.PITCH_B_INBOARD_U1
    inb_b = _xz_box(bx + (u_in0 + u_in1) / 2 * u_b[0],
                    bz + (u_in0 + u_in1) / 2 * u_b[1],
                    u_b[0], u_b[1], u_in1 - u_in0, 2.0 * bw, s * P.CARRIER_PITCH_BOSS_Y0, s * py0)
    inb_b = inb_b.cut(pitch_motor_envelope(side, "B", P.PITCH_WEB_INBOARD_CUT_MARGIN))
    inb_b = inb_b.cut(pitch_motor_envelope(side, "A", P.PITCH_WEB_INBOARD_CUT_MARGIN))
    body = body.union(inb_b)

    v_neg_lo, v_neg_hi = -P.PITCH_B_NEG_BYPASS_W, -(bw - 1.0)
    inb_b_neg = _xz_box(bx + (u_in0 + u_in1) / 2 * u_b[0] + (v_neg_lo + v_neg_hi) / 2 * v_b[0],
                        bz + (u_in0 + u_in1) / 2 * u_b[1] + (v_neg_lo + v_neg_hi) / 2 * v_b[1],
                        u_b[0], u_b[1], u_in1 - u_in0, v_neg_hi - v_neg_lo,
                        s * P.CARRIER_PITCH_BOSS_Y0, s * py1)
    inb_b_neg = inb_b_neg.cut(pitch_motor_envelope(side, "B", P.PITCH_WEB_INBOARD_CUT_MARGIN))
    inb_b_neg = inb_b_neg.cut(pitch_motor_envelope(side, "A", P.PITCH_WEB_INBOARD_CUT_MARGIN))
    body = body.union(inb_b_neg)

    inb_ab = _xz_box((ax + bx) / 2, (az + bz) / 2, (bx - ax) / ln, (bz - az) / ln,
                     ln + 20.0, P.PITCH_AB_INBOARD_W, s * P.CARRIER_PITCH_BOSS_Y0, s * py0)
    inb_ab = inb_ab.cut(pitch_motor_envelope(side, "A", P.PITCH_WEB_INBOARD_CUT_MARGIN))
    inb_ab = inb_ab.cut(pitch_motor_envelope(side, "B", P.PITCH_WEB_INBOARD_CUT_MARGIN))
    body = body.union(inb_ab)

    boss_col = _wp(_ycyl(s * P.CARRIER_PITCH_BOSS_Y0, s * py0, XH, za, P.PITCH_BOSS_INBOARD_COLLAR_R))
    boss_col = boss_col.cut(pitch_motor_envelope(side, "A", P.PITCH_WEB_INBOARD_CUT_MARGIN))
    boss_col = boss_col.cut(pitch_motor_envelope(side, "B", P.PITCH_WEB_INBOARD_CUT_MARGIN))
    body = body.union(boss_col)

    # Outboard bypass flanges flanking Joint B cheeks at |v_b| in [cheek_outer - 0.5, bw] (y = py0..y_boss1).
    flange_in = cheek_outer - 0.5
    for v_lo, v_hi in ((-bw, -flange_in), (flange_in, bw)):
        body = body.union(_xz_box(bx + (P.PITCH_B_CHEEK_U0_LOW + u_in1) / 2 * u_b[0] + (v_lo + v_hi) / 2 * v_b[0],
                                  bz + (P.PITCH_B_CHEEK_U0_LOW + u_in1) / 2 * u_b[1] + (v_lo + v_hi) / 2 * v_b[1],
                                  u_b[0], u_b[1], u_in1 - P.PITCH_B_CHEEK_U0_LOW, v_hi - v_lo, s * py0, s * y_boss1))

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
    # Thickened clear central span between Motor A and Motor B (clear of both motors' M3 washers & Pitch Drum A).
    body = body.union(_xz_box((ax + bx) / 2, (az + bz) / 2, (bx - ax) / ln, (bz - az) / ln,
                              ln - 36.0, 26.0, s * py0, s * y_boss1))
    # Bridge wall starts at py1 - 0.1 (seated on top of the base plate, 2.9 mm above the py0 + 1.0 base-support plane).
    body = body.union(_xz_box(mid_b[0], mid_b[1], bux, buz, bln, P.PITCH_STRUT_BRIDGE_T,
                              s * (py1 - 0.1), s * st_a["back"]))

    cheek_span_v = 2.0 * cheek_outer
    u_pb = P.PITCH_B_PORTAL_BRIDGE_U / 2.0
    cheek_pts_uy = [
        (P.PITCH_B_CHEEK_U0_LOW, py0),
        (r_b1, py0),
        (r_b1, st_b["back"]),
        (-u_pb, st_b["back"]),
        (-u_pb, st_b["brg0"]),
        (P.PITCH_B_CHEEK_U0_HI, st_b["brg0"] - 3.25),
        (P.PITCH_B_CHEEK_U0_HI, P.PITCH_B_CHEEK_Y_RAMP),
        (P.PITCH_B_CHEEK_U0_RAMP, y_boss1),
        (P.PITCH_B_CHEEK_U0_LOW, y_boss1),
    ]
    for sgn in (-1, 1):
        v_start = sgn * P.PITCH_B_CHEEK_INNER if sgn > 0 else -cheek_outer
        v0 = v_start if s > 0 else (v_start + P.PITCH_B_CHEEK_T)
        orig = (bx + v0 * v_b[0], 0.0, bz + v0 * v_b[1])
        plane = cq.Plane(origin=orig, xDir=(u_b[0], 0.0, u_b[1]), normal=(-s * u_b[1], 0.0, s * u_b[0]))
        body = body.union(cq.Workplane(plane).polyline(cheek_pts_uy).close().extrude(P.PITCH_B_CHEEK_T))

    # Full-height rear tie flange (py0..st_b["back"]), thickened spine base (u_b=R0..r_b1, py0..y_boss1),
    # motor-plate base under cheeks, and top portal cross-bridge tying the 693 housing directly to both cheeks.
    u_tie_mid = r_b1 - P.PITCH_B_REAR_TIE_DEPTH / 2
    body = body.union(_xz_box(bx + u_tie_mid * u_b[0], bz + u_tie_mid * u_b[1],
                              u_b[0], u_b[1], P.PITCH_B_REAR_TIE_DEPTH, cheek_span_v, s * py0, s * st_b["back"]))
    body = body.union(_xz_box(bx + (P.OUTBOARD_STRUT_R0 + r_b1) / 2 * u_b[0],
                              bz + (P.OUTBOARD_STRUT_R0 + r_b1) / 2 * u_b[1],
                              u_b[0], u_b[1], r_b1 - P.OUTBOARD_STRUT_R0, cheek_span_v, s * py0, s * y_boss1))
    body = body.union(_xz_box(bx + (r_b1 / 2) * u_b[0], bz + (r_b1 / 2) * u_b[1],
                              u_b[0], u_b[1], r_b1, cheek_span_v, s * py0, s * py1))
    body = body.union(_xz_box(bx, bz, u_b[0], u_b[1], P.PITCH_B_PORTAL_BRIDGE_U, cheek_span_v,
                              s * st_b["brg0"], s * st_b["back"]))

    # Closed portal frame around Joint A's 693 housing (NEON-R3-4, CARBON-R3-3): twin cheek gussets clear of
    # Rope A (> 5 mm), M3 washers (>= 1.5 mm), M3 hex-key corridors, Small Drum A, and Crank A (>= 2.5 mm).
    a_v_lo = -(P.PITCH_A_CHEEK_INNER + P.PITCH_A_CHEEK_NEG_T)
    a_v_hi = P.PITCH_A_CHEEK_INNER + P.PITCH_A_CHEEK_POS_T
    a_v_mid, a_span_v = (a_v_lo + a_v_hi) / 2.0, a_v_hi - a_v_lo
    a_cheek_pts = [
        (P.PITCH_A_CHEEK_U0_LOW, py0),
        (r_a1, py0),
        (r_a1, st_a["back"]),
        (P.PITCH_A_PORTAL_U0, st_a["back"]),
        (P.PITCH_A_PORTAL_U0, st_a["brg0"]),
        (P.PITCH_A_CHEEK_U0_HI, st_a["brg0"] - 2.0),
        (P.PITCH_A_CHEEK_U0_HI, y_boss1),
        (P.PITCH_A_CHEEK_U0_LOW, y_boss1),
    ]
    for sgn, a_ct in ((-1, P.PITCH_A_CHEEK_NEG_T), (1, P.PITCH_A_CHEEK_POS_T)):
        v_start = P.PITCH_A_CHEEK_INNER if sgn > 0 else a_v_lo
        v0 = v_start if s > 0 else (v_start + a_ct)
        orig = (ax + v0 * v_a[0], 0.0, az + v0 * v_a[1])
        plane = cq.Plane(origin=orig, xDir=(u_a[0], 0.0, u_a[1]), normal=(-s * u_a[1], 0.0, s * u_a[0]))
        body = body.union(cq.Workplane(plane).polyline(a_cheek_pts).close().extrude(a_ct))
    u_a_tie = r_a1 - P.PITCH_A_REAR_TIE_DEPTH / 2
    body = body.union(_xz_box(ax + u_a_tie * u_a[0] + a_v_mid * v_a[0], az + u_a_tie * u_a[1] + a_v_mid * v_a[1],
                              u_a[0], u_a[1], P.PITCH_A_REAR_TIE_DEPTH, a_span_v, s * py0, s * st_a["back"]))
    body = body.union(_xz_box(ax + (r_a1 / 2) * u_a[0] + a_v_mid * v_a[0], az + (r_a1 / 2) * u_a[1] + a_v_mid * v_a[1],
                              u_a[0], u_a[1], r_a1, a_span_v, s * py0, s * py1))
    u_ap_mid = (P.PITCH_A_PORTAL_U0 + P.PITCH_A_PORTAL_U1) / 2.0
    body = body.union(_xz_box(ax + u_ap_mid * u_a[0] + a_v_mid * v_a[0], az + u_ap_mid * u_a[1] + a_v_mid * v_a[1],
                              u_a[0], u_a[1], P.PITCH_A_PORTAL_U1 - P.PITCH_A_PORTAL_U0, a_span_v,
                              s * st_a["brg0"], s * st_a["back"]))

    # Radial coaxial hex-key access windows to Small Drum A & Small Drum B M3 set screws (y = 105.75 mm; NEON-R3-1).
    for cx_w, cz_w, ux_w, uz_w, (deg0, deg1) in (
        (ax, az, u_a[0], u_a[1], P.PITCH_A_SETSCREW_WIN_DEG),
        (bx, bz, u_b[0], u_b[1], P.PITCH_B_SETSCREW_WIN_DEG),
    ):
        a0, a1 = math.radians(deg0), math.radians(deg1)
        am = 0.5 * (a0 + a1)
        r_w = 68.0
        # Plane normal=(0, 1, 0) with xDir=(ux, 0, uz) has yDir = (uz, 0, -ux) = -v, so negate sin() for +v.
        win_pts = [(0.0, 0.0), (r_w * math.cos(a0), -r_w * math.sin(a0)),
                   (r_w * math.cos(am), -r_w * math.sin(am)), (r_w * math.cos(a1), -r_w * math.sin(a1))]
        yw0, yw1 = sorted((s * P.PITCH_SETSCREW_WIN_Y0, s * (y_boss1 + 0.5)))
        w_plane = cq.Plane(origin=(cx_w, yw0, cz_w), xDir=(ux_w, 0.0, uz_w), normal=(0.0, 1.0, 0.0))
        body = body.cut(cq.Workplane(w_plane).polyline(win_pts).close().extrude(yw1 - yw0))

    # Aft trim: clear the hip boss (x < CARRIER_X0 below z = CARRIER_HUB_TRIM_Z), keep >= 1.0 mm axial
    # running clearance to the hip end-plate front face (x >= CARRIER_UPPER_X0 = 169.0 mm), and cut the
    # bounded upper M4 fastener relief pocket clearing the M4x25 socket heads & washers across +/-30 deg.
    body = body.cut(_box(x0 - 100.0, x0, -400.0, 400.0, -400.0, P.CARRIER_HUB_TRIM_Z))
    body = body.cut(_box(x0 - 100.0, P.CARRIER_UPPER_X0, -400.0, 400.0, -400.0, 400.0))
    m4_y0, m4_y1 = sorted((0.0, s * P.CARRIER_M4_POCKET_Y1))
    body = body.cut(_box(x0 - 100.0, P.CARRIER_M4_POCKET_X1, m4_y0, m4_y1,
                         P.CARRIER_M4_POCKET_Z0, P.CARRIER_M4_POCKET_Z1))

    # Integral 13.7 mm OD x 0.5 mm inner-ring standoff boss bearing strictly on the front 6801-2RS1 inner ring
    # (SKF da = 13.6-13.8 mm, clearing seal lip land d2 ~ 14.1 mm), positively locking CARRIER_X0 = 176.5 mm
    # with zero inward axial play and zero seal/boss rub (CARBON-R5-2 / m5).
    body = body.union(_xcyl(x0 - P.CARRIER_6801_STEP_L, x0 + 0.5, ya, za, P.CARRIER_6801_STEP_D / 2))

    # Pitch shaft seat (press fit, open outboard) and the ab/ad shaft bore that crosses it.
    body = body.cut(_ycyl(s * P.PITCH_SHAFT_Y0, s * (P.CARRIER_PITCH_BOSS_Y1 + 1.0), XH, za,
                          P.HIP_SHAFT_D / 2 - P.PRESS_FIT))
    body = body.cut(_xcyl(x0 - P.CARRIER_6801_STEP_L - 1.0, abad_shaft_x1(side), ya, za, P.ABAD_SHAFT_D / 2 - P.PRESS_FIT))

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


def pitch_rope_strands(side: int, margin: float = P.ROPE_STRAND_MARGIN) -> list[tuple[str, cq.Solid]]:
    """3D pitch rope strand cylinders (Joints A & B, both tangents across +/-half_core; Council R2 CARBON-R2-2)."""
    rl, rs = P.CAPSTAN_LARGE_DRUM_D_EFF / 2, P.CAPSTAN_SMALL_DRUM_D_EFF / 2
    r = P.ROPE_DIAMETER / 2 + margin
    half_core = P.SMALL_DRUM_WRAPS * P.ROPE_GROOVE_PITCH / 2
    out = []
    for j, yp in (("A", P.ROPE_PLANE_A_Y), ("B", P.ROPE_PLANE_B_Y)):
        psi = P.pitch_motor_clock_deg("front", j)
        cs = _pol(R, psi)
        for sgn in (-1, 1):
            n = _pol(1.0, psi + sgn * P.CAPSTAN_TANGENT_DEG)
            p_l = np.array([XH, ZA]) + rl * n
            p_s = np.array([XH, ZA]) + cs + rs * n
            for dy in (-half_core, 0.0, half_core):
                # Conservative horizontal envelope at yp + dy covers full helical wrap sweep along the core.
                pl = cq.Vector(float(p_l[0]), side * (yp + dy), float(p_l[1]))
                ps = cq.Vector(float(p_s[0]), side * (yp + dy), float(p_s[1]))
                d = ps - pl
                out.append((f"rope {j} sgn={sgn:+d} dy={dy:+.2f}",
                            cq.Solid.makeCylinder(r, d.Length, pl, d.normalized())))
    return out


def min_pitch_rope_clearance_mm(side: int, wp: cq.Workplane) -> tuple[float, str]:
    """Exact minimum 3D surface-to-surface clearance (mm) from a carrier solid to the 1.0 mm pitch rope strands."""
    s = wp.val()
    best = (999.0, "none")
    for label, cyl in pitch_rope_strands(side, margin=0.0):
        d = 0.0 if _hits(s, cyl) else s.distance(cyl)
        if d < best[0]:
            best = (d, label)
    return best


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


def set_screw_coaxial_open_angles_deg(
    side: int, joint: str, wp: cq.Workplane | None = None, key_d: float = 1.7, length: float = 100.0
) -> list[int]:
    """Local (u, v) ray angles (0..355 deg at 5 deg steps) where a 0-deg coaxial M3 hex-key cylinder
    (`key_d` mm dia, `length` mm long) clears the carrier solid from r = 6.5 mm at y = y_sd0 + SMALL_DRUM_SET_SCREW_Z
    (Council R3 NEON-R3-1)."""
    solid = (carrier_front(side) if wp is None else wp).val()
    st = pitch_stations(joint)
    cx, cz = pitch_xz(R, st["clock"])
    ux, uz = outward(st["clock"])
    vx, vz = -uz, ux
    y_set = side * (st["y_sd0"] + P.SMALL_DRUM_SET_SCREW_Z)
    open_angles = []
    for deg in range(0, 360, 5):
        a = math.radians(deg)
        dx = math.cos(a) * ux + math.sin(a) * vx
        dz = math.cos(a) * uz + math.sin(a) * vz
        cyl = cq.Solid.makeCylinder(
            key_d / 2.0, length, cq.Vector(cx + 6.5 * dx, y_set, cz + 6.5 * dz), cq.Vector(dx, 0.0, dz)
        )
        if not _hits(solid, cyl):
            open_angles.append(deg)
    return open_angles


def hip_m4_fastener_envelopes() -> list[tuple[str, cq.Solid]]:
    """All 12 ISO 4762 M4 socket-head + DIN 125 flat washer envelopes proud of the front hip block:
    4x M4 x 25 on the end plate (x = 168.0..172.8 mm) plus 4x floor and 4x side-wall M4 x 20 saddle bolts
    (NEON-R4-1 / CARBON-R4-1 / OPUS-R4-4)."""
    x_face = P.HIP_BLOCK_X0 + P.HIP_BLOCK_PLATE_T
    x_wash = x_face + P.M4_WASHER_T
    x_head = x_wash + P.M4_HEAD_H
    out = []
    for sy in (-1, 1):
        for sz in (-1, 1):
            by, bz = sy * P.HIP_BLOCK_BOLT_Y, sz * P.HIP_BLOCK_BOLT_Z
            washer = _xcyl(x_face, x_wash, by, bz, P.M4_WASHER_D / 2)
            head = _xcyl(x_wash, x_head, by, bz, P.M4_HEAD_D / 2)
            out.append((f"hip M4 end fastener ({sy:+d},{sz:+d})", washer.fuse(head)))
    z_sad = -P.BODY_HEIGHT / 2 - P.HIP_SADDLE_T
    hw = P.HIP_BLOCK_PLATE_HALF_W
    for bx in P.HIP_SADDLE_BOLT_X:
        for sy in (-1, 1):
            fw = cq.Solid.makeCylinder(P.M4_WASHER_D / 2, P.M4_WASHER_T,
                                       cq.Vector(bx, sy * P.HIP_BLOCK_BOLT_Y, z_sad - P.M4_WASHER_T), cq.Vector(0, 0, 1))
            fh = cq.Solid.makeCylinder(P.M4_HEAD_D / 2, P.M4_HEAD_H,
                                       cq.Vector(bx, sy * P.HIP_BLOCK_BOLT_Y, z_sad - P.M4_WASHER_T - P.M4_HEAD_H),
                                       cq.Vector(0, 0, 1))
            out.append((f"hip M4 floor fastener (x={bx:.0f},{sy:+d})", fw.fuse(fh)))
            sw = _ycyl(sy * hw, sy * (hw + P.M4_WASHER_T), bx, P.HIP_SADDLE_SIDE_BOLT_Z, P.M4_WASHER_D / 2)
            sh = _ycyl(sy * (hw + P.M4_WASHER_T), sy * (hw + P.M4_WASHER_T + P.M4_HEAD_H),
                       bx, P.HIP_SADDLE_SIDE_BOLT_Z, P.M4_HEAD_D / 2)
            out.append((f"hip M4 side fastener (x={bx:.0f},{sy:+d})", sw.fuse(sh)))
    return out


def design_checks(side: int, wp: cq.Workplane, hip) -> dict[str, bool]:
    s = wp.val()
    m4_fasteners = hip_m4_fastener_envelopes()
    statics = [("hip block", hip), ("front core half", core_half(front=True).val()),
               ("ToF bracket", tof_mount().val()), ("camera bracket", cam_mount().val())] + m4_fasteners
    drives = [("left ab/ad motor", abad_motor(1)), ("right ab/ad motor", abad_motor(-1)),
              ("own ab/ad small drum (0.5 mm)", small_drum_envelope(side, 0.5)),
              ("other ab/ad small drum (1.5 mm)", small_drum_envelope(-side))]
    strands = abad_strands(side, P.ABAD_STRAND_TRIM) + abad_strands(-side, 0.0)
    shaft = pitch_shaft(side)
    collar = pitch_collar(side)
    hit = set()
    min_hip_dist = 999.0
    min_m4_dist = 999.0
    for a in SWEEP:
        sw = _swept(s, side, float(a))
        sh = _swept(shaft, side, float(a))
        cl = _swept(collar, side, float(a))
        for name, o in statics + drives:
            if name not in hit and (_hits(sw, o) or _hits(sh, o) or _hits(cl, o)):
                hit.add(name)
        if "strands" not in hit and any(_hits(sw, x) for x in strands):
            hit.add("strands")
        d_hip = 0.0 if _hits(sw, hip) else sw.distance(hip)
        min_hip_dist = min(min_hip_dist, d_hip)
        for _fn, mf in m4_fasteners:
            d_mf = 0.0 if _hits(sw, mf) else sw.distance(mf)
            min_m4_dist = min(min_m4_dist, d_mf)
    checks = {f"carrier and pitch shaft clear of the {n} at every ab/ad angle": n not in hit for n, _ in statics + drives}
    checks["carrier clears hip block by >= 0.5 mm across ab/ad sweep (zero rubbing)"] = min_hip_dist >= 0.5 - 1e-4
    checks["carrier clears all 12 hip M4 fasteners by >= 1.5 mm across ab/ad sweep"] = min_m4_dist >= 1.5 - 1e-4
    checks["carrier clear of the ab/ad rope strands at every ab/ad angle"] = "strands" not in hit
    checks["carrier clear of the pitch drum and crank hub sweeps"] = not any(_hits(s, b) for b in pitch_drum_bands(side))
    checks["carrier clear of the pitch motors and small drums"] = not any(_hits(s, o) for _n, o in pitch_drive_solids(side))
    checks["carrier clear of the 3D pitch rope strands (A and B)"] = (
        not any(_hits(s, r) for _name, r in pitch_rope_strands(side))
    )
    washer_clear = True
    key_clear = True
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
            kc = _ycyl(side * (P.PITCH_MOTOR_PLATE_Y1 + 0.1), side * 160.0,
                       bx_, bz_, P.M3_HEAD_D / 2 + 0.25)
            if _hits(s, kc):
                key_clear = False
    checks["carrier clears all 8 pitch-motor M3 washers by >= 1.5 mm"] = washer_clear
    checks["carrier clears all 8 pitch-motor M3 head/hex-key insertion paths"] = key_clear
    for j in JOINTS:
        checks[f"small drum {j} M3 set screw has >= 35 deg coaxial hex-key access"] = (
            len(set_screw_coaxial_open_angles_deg(side, j, wp)) * 5 >= 35
        )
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


def bridge_base_supported_frac(wp: cq.Workplane) -> float:
    """Fraction of the A-to-B bridge chord supported strictly BELOW the bridge wall bottom (at y = py0 + 1.0,
    2.9 mm below the bridge wall's y = py1 - 0.1 base) across the chord and +/- (T/2 + 1) mm beside its
    footprint, so the bridge wall alone scores 0.0 (Council R2 OPUS-R2-2)."""
    solid = wp.val()
    st_a, st_b = pitch_stations("A"), pitch_stations("B")
    c_a = pitch_xz(R, st_a["clock"])
    c_b = pitch_xz(R, st_b["clock"])
    u_a, u_b = outward(st_a["clock"]), outward(st_b["clock"])
    rm = P.PITCH_STRUT_BRIDGE_R
    p_a = (c_a[0] + u_a[0] * rm, c_a[1] + u_a[1] * rm)
    p_b = (c_b[0] + u_b[0] * rm, c_b[1] + u_b[1] * rm)
    bdx, bdz = p_b[0] - p_a[0], p_b[1] - p_a[1]
    bln = math.hypot(bdx, bdz)
    nx, nz = -bdz / bln, bdx / bln
    y_probe = P.PITCH_MOTOR_FACE_Y + 1.0  # strictly below bridge wall bottom (PITCH_MOTOR_PLATE_Y1 - 0.1)
    lat = P.PITCH_STRUT_BRIDGE_T / 2.0 + 1.0
    hits = 0
    ts = np.linspace(0.0, 1.0, 41)
    for t in ts:
        x = p_a[0] + float(t) * bdx
        z = p_a[1] + float(t) * bdz
        if (solid.isInside(cq.Vector(x, y_probe, z))
                and solid.isInside(cq.Vector(x + lat * nx, y_probe, z + lat * nz))
                and solid.isInside(cq.Vector(x - lat * nx, y_probe, z - lat * nz))):
            hits += 1
    return hits / len(ts)


def joint_b_brace_normals(wp: cq.Workplane | None = None) -> list[tuple[str, tuple[float, float], float, float, float]]:
    """Derive actual pitch-plane unit normals (nx, nz), face areas (mm^2), and |u_b . n| / |v_b . n| projections
    directly from the built B-Rep vertical wall faces supporting Joint B's 693 strut (Council R2 OPUS-R2-2)."""
    solid = (carrier_front(1) if wp is None else wp).val()
    st_b = pitch_stations("B")
    c_b = pitch_xz(R, st_b["clock"])
    u_b = outward(st_b["clock"])
    v_b = (-u_b[1], u_b[0])
    out = []
    for f in solid.Faces():
        if f.geomType() != "PLANE":
            continue
        area = float(f.Area())
        bb = f.BoundingBox()
        if area < 250.0 or math.hypot(bb.xlen, bb.zlen) < 12.0:
            continue
        c = f.Center()
        if c.y <= P.PITCH_MOTOR_PLATE_Y1 + 1.0 or c.y >= st_b["back"] - 0.5:
            continue
        dx, dz = c.x - c_b[0], c.z - c_b[1]
        cu = dx * u_b[0] + dz * u_b[1]
        if cu < -20.0:
            continue
        n = f.normalAt()
        if abs(n.y) > 0.15:
            continue
        nh = math.hypot(n.x, n.z)
        if nh < 0.5:
            continue
        nx, nz = n.x / nh, n.z / nh
        dot_u = abs(u_b[0] * nx + u_b[1] * nz)
        dot_v = abs(v_b[0] * nx + v_b[1] * nz)
        if dot_u <= 0.15:
            label = "in-plane radial web"
        elif dot_v <= 0.15:
            label = "tangential shear web"
        else:
            label = "diagonal bridge/strut web"
        out.append((label, (nx, nz), area, dot_u, dot_v))
    out.sort(key=lambda item: item[2], reverse=True)
    return out


def _hex8_q6_element(h: float, e_mod: float = 2100.0, nu: float = 0.35):
    """Wilson Q6 incompatible-modes 8-node hexahedral element: returns (Ke, D*B0, [D*(Bu + Ba*A_cond) at 8 GPs]).
    Statically condenses 9 quadratic bubble DOFs to eliminate shear locking and recovers full Gauss-point bending
    strains including the condensed bubble modes (NEON-R2-1, CARBON-R2-1)."""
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
    bu_list, ba_list = [], []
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
                bu_list.append(bu)
                ba_list.append(ba)
    a_cond = -np.linalg.solve(kaa, kua.T)
    ke = kuu + kua @ a_cond
    db_gps = [d_mat @ (bu + ba @ a_cond) for bu, ba in zip(bu_list, ba_list)]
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
    return ke, d_mat @ b0, db_gps


def _hex8_q6_ke(h: float, e_mod: float = 2100.0, nu: float = 0.35) -> tuple[np.ndarray, np.ndarray]:
    """Backwards-compatible wrapper returning (Ke, D*B0) for Wilson Q6 hex8."""
    ke, db0, _db_gps = _hex8_q6_element(h, e_mod, nu)
    return ke, db0


def _voxelize_solid_exact(solid, roi: tuple[float, float, float, float, float, float],
                          h: float, y_align: float = P.PITCH_MOTOR_FACE_Y):
    """Exact centre-inside ray-parity voxelizer on the watertight CAD tessellation (replaces surface-dilating
    trimesh.voxelized().fill(), which inflated solid volume by 25-45%). Grid Y faces align to `y_align` so thin
    motor plates have exact thickness at h = 2.0 / 1.333 mm; keeps largest 6-connected component."""
    import scipy.ndimage as ndi
    import trimesh

    verts, tris = solid.tessellate(0.15)
    mesh = trimesh.Trimesh(vertices=[(v.x, v.y, v.z) for v in verts], faces=tris, process=True)
    x0, x1, y0, y1, z0, z1 = roi
    ix0, ix1 = math.floor(x0 / h), math.ceil(x1 / h)
    iy0, iy1 = math.floor((y0 - y_align) / h), math.ceil((y1 - y_align) / h)
    iz0, iz1 = math.floor(z0 / h), math.ceil(z1 / h)
    xs = (np.arange(ix0, ix1) + 0.5) * h
    ys = y_align + (np.arange(iy0, iy1) + 0.5) * h
    zs = (np.arange(iz0, iz1) + 0.5) * h

    tx, ty, tz = mesh.triangles[:, :, 0], mesh.triangles[:, :, 1], mesh.triangles[:, :, 2]
    dx, dz = 1.37e-4, 2.71e-4  # irrational micro-offset prevents ray grazing CAD edges/vertices
    x0t, x1t, x2t = tx[:, 0], tx[:, 1], tx[:, 2]
    y0t, y1t, y2t = ty[:, 0], ty[:, 1], ty[:, 2]
    z0t, z1t, z2t = tz[:, 0], tz[:, 1], tz[:, 2]
    det = (x1t - x0t) * (z2t - z0t) - (x2t - x0t) * (z1t - z0t)
    ok = np.abs(det) > 1e-12
    x0t, x1t, x2t = x0t[ok], x1t[ok], x2t[ok]
    y0t, y1t, y2t = y0t[ok], y1t[ok], y2t[ok]
    z0t, z1t, z2t = z0t[ok], z1t[ok], z2t[ok]
    inv_det = 1.0 / det[ok]

    xmn = np.minimum(np.minimum(x0t, x1t), x2t)
    xmx = np.maximum(np.maximum(x0t, x1t), x2t)
    zmn = np.minimum(np.minimum(z0t, z1t), z2t)
    zmx = np.maximum(np.maximum(z0t, z1t), z2t)
    nx, ny, nz = len(xs), len(ys), len(zs)
    ix_lo = np.maximum(0, np.searchsorted(xs + dx, xmn, side="left"))
    ix_hi = np.minimum(nx, np.searchsorted(xs + dx, xmx, side="right"))
    iz_lo = np.maximum(0, np.searchsorted(zs + dz, zmn, side="left"))
    iz_hi = np.minimum(nz, np.searchsorted(zs + dz, zmx, side="right"))
    keep_t = (ix_hi > ix_lo) & (iz_hi > iz_lo)

    col_hits: dict[tuple[int, int], list[float]] = {}
    for t in np.nonzero(keep_t)[0]:
        xg, zg = np.meshgrid(xs[ix_lo[t]:ix_hi[t]] + dx, zs[iz_lo[t]:iz_hi[t]] + dz, indexing="ij")
        l1 = ((xg - x0t[t]) * (z2t[t] - z0t[t]) - (x2t[t] - x0t[t]) * (zg - z0t[t])) * inv_det[t]
        l2 = ((x1t[t] - x0t[t]) * (zg - z0t[t]) - (xg - x0t[t]) * (z1t[t] - z0t[t])) * inv_det[t]
        l0 = 1.0 - l1 - l2
        m = (l0 >= 0.0) & (l1 >= 0.0) & (l2 >= 0.0)
        if not m.any():
            continue
        ii_h, kk_h = np.nonzero(m)
        yh = l0[m] * y0t[t] + l1[m] * y1t[t] + l2[m] * y2t[t]
        i0_t, k0_t = int(ix_lo[t]), int(iz_lo[t])
        for a in range(len(yh)):
            key = (i0_t + int(ii_h[a]), k0_t + int(kk_h[a]))
            col_hits.setdefault(key, []).append(float(yh[a]))

    grid = np.zeros((nx, ny, nz), dtype=bool)
    odd_cols = 0
    for (i, k), hl in col_hits.items():
        odd_cols += len(hl) % 2
        hl.sort()
        grid[i, :, k] = (np.searchsorted(hl, ys) % 2) == 1

    lab, nlab = ndi.label(grid)
    if nlab > 1:
        counts = np.bincount(lab.ravel())
        counts[0] = 0
        grid = lab == counts.argmax()
    ii, jj, kk = np.nonzero(grid)
    idx = np.stack([ii, jj, kk], axis=1)
    el_xyz = np.stack([xs[ii], ys[jj], zs[kk]], axis=1)
    origin = np.array([ix0 * h, y_align + iy0 * h, iz0 * h], dtype=float)
    vox_vol = float(len(idx)) * (h ** 3)
    return idx, el_xyz, origin, vox_vol, odd_cols


def _vmises(sig: np.ndarray) -> np.ndarray:
    return np.sqrt(
        0.5 * ((sig[:, 0] - sig[:, 1]) ** 2 + (sig[:, 1] - sig[:, 2]) ** 2 + (sig[:, 2] - sig[:, 0]) ** 2)
        + 3.0 * (sig[:, 3] ** 2 + sig[:, 4] ** 2 + sig[:, 5] ** 2)
    )


def _carrier_fea_setup(wp: cq.Workplane | None, voxel_mm: float, side: int):
    """Shared exact-volume Wilson Q6 mesh + stiffness assembly for left (+1) or right (-1) carrier.
    For right carriers (side = -1), mirrors across XZ (y -> -y) into the canonical +Y frame."""
    import scipy.sparse as sp

    wp_in = carrier_front(side) if wp is None else wp
    if side < 0:
        wp_in = wp_in.mirror("XZ")
    solid = wp_in.val()
    st_a, st_b = pitch_stations("A"), pitch_stations("B")
    c_a = pitch_xz(R, st_a["clock"])
    c_b = pitch_xz(R, st_b["clock"])
    u_a, u_b = outward(st_a["clock"]), outward(st_b["clock"])
    v_a, v_b = (-u_a[1], u_a[0]), (-u_b[1], u_b[0])

    bb = solid.BoundingBox()
    roi = (bb.xmin - 2.0, bb.xmax + 2.0,
           P.CARRIER_PITCH_BOSS_Y0 - 2.0, st_b["back"] + 6.0,
           ZA - 24.0, bb.zmax + 4.0)
    roi_box = cq.Solid.makeBox(roi[1] - roi[0], roi[3] - roi[2], roi[5] - roi[4],
                               cq.Vector(roi[0], roi[2], roi[4]))
    cad_roi_vol = float(solid.intersect(roi_box).Volume())

    idx_all, el_xyz, origin, vox_vol, odd_cols = _voxelize_solid_exact(
        solid, roi, voxel_mm, y_align=P.PITCH_MOTOR_FACE_Y
    )
    vol_ratio = vox_vol / cad_roi_vol
    if odd_cols != 0:
        raise ValueError(f"non-watertight ray parity in FEA voxelizer: odd_cols={odd_cols}")
    if abs(vol_ratio - 1.0) > 0.05:
        raise ValueError(f"FEA voxel volume {vox_vol:.0f} diverges from CAD ROI {cad_roi_vol:.0f} (ratio={vol_ratio:.3f})")

    offs = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]])
    uniq_ijk, inv = np.unique((idx_all[:, None, :] + offs[None, :, :]).reshape(-1, 3), axis=0, return_inverse=True)
    el_nodes = inv.reshape(-1, 8)
    ne, nn = len(idx_all), len(uniq_ijk)
    node_xyz = origin + uniq_ijk * voxel_mm

    ke, db0, db_gps = _hex8_q6_element(voxel_mm, e_mod=2100.0, nu=0.35)
    edofs = np.empty((ne, 24), dtype=np.int32)
    for a in range(8):
        edofs[:, 3 * a] = 3 * el_nodes[:, a]
        edofs[:, 3 * a + 1] = 3 * el_nodes[:, a] + 1
        edofs[:, 3 * a + 2] = 3 * el_nodes[:, a] + 2
    kmat = sp.coo_matrix(
        (np.tile(ke.ravel(), ne), (np.repeat(edofs, 24, axis=1).ravel(), np.tile(edofs, (1, 24)).ravel())),
        shape=(3 * nn, 3 * nn),
    ).tocsc()

    dist_a = np.hypot(node_xyz[:, 0] - c_a[0], node_xyz[:, 2] - c_a[1])
    dist_b = np.hypot(node_xyz[:, 0] - c_b[0], node_xyz[:, 2] - c_b[1])
    dist_boss = np.hypot(node_xyz[:, 0] - XH, node_xyz[:, 2] - ZA)
    load_a = np.where((dist_a <= P.OUTBOARD_HOUSING_R + 1.0) & (node_xyz[:, 1] >= st_a["brg0"] - 1.0)
                      & (node_xyz[:, 1] <= st_a["back"] + 1.0))[0]
    pad_a = np.where((dist_a <= P.MOTOR_BOLT_CIRCLE / 2 + 3.5) & (node_xyz[:, 1] <= P.PITCH_MOTOR_FACE_Y + 0.5))[0]
    load_b = np.where((dist_b <= P.OUTBOARD_HOUSING_R + 1.0) & (node_xyz[:, 1] >= st_b["brg0"] - 1.0)
                      & (node_xyz[:, 1] <= st_b["back"] + 1.0))[0]
    pad_b = np.where((dist_b <= P.MOTOR_BOLT_CIRCLE / 2 + 3.5) & (node_xyz[:, 1] <= P.PITCH_MOTOR_FACE_Y + 0.5))[0]
    boss_nodes = np.where((dist_boss <= P.HIP_SHAFT_D / 2 + 1.5) & (node_xyz[:, 1] >= P.CARRIER_PITCH_BOSS_Y0 - 1.0)
                          & (node_xyz[:, 1] <= P.CARRIER_PITCH_BOSS_Y1 + 1.0))[0]

    for tag, l_n, st_j, p_n, c_j in (("A", load_a, st_a, pad_a, c_a), ("B", load_b, st_b, pad_b, c_b)):
        ln_yspan = float(node_xyz[l_n, 1].max() - node_xyz[l_n, 1].min())
        assert ln_yspan >= 0.65 * (st_j["back"] - st_j["brg0"]), f"{tag} incomplete load_nodes Y span: {ln_yspan:.2f}"
        for lbl, nchk in ((f"load_{tag}", l_n), (f"pad_{tag}", p_n)):
            dx_n, dz_n = node_xyz[nchk, 0] - c_j[0], node_xyz[nchk, 2] - c_j[1]
            quads = sum([bool(((dx_n >= 0) & (dz_n >= 0)).any()), bool(((dx_n < 0) & (dz_n >= 0)).any()),
                         bool(((dx_n < 0) & (dz_n < 0)).any()), bool(((dx_n >= 0) & (dz_n < 0)).any())])
            assert quads == 4, f"{lbl} node set misses quadrants ({quads}/4)"
    dx_b, dz_b = node_xyz[boss_nodes, 0] - XH, node_xyz[boss_nodes, 2] - ZA
    assert sum([bool(((dx_b >= 0) & (dz_b >= 0)).any()), bool(((dx_b < 0) & (dz_b >= 0)).any()),
                bool(((dx_b < 0) & (dz_b < 0)).any()), bool(((dx_b >= 0) & (dz_b < 0)).any())]) == 4

    return {
        "wp": wp_in, "st_a": st_a, "st_b": st_b, "c_a": c_a, "c_b": c_b,
        "u_a": u_a, "u_b": u_b, "v_a": v_a, "v_b": v_b,
        "el_xyz": el_xyz, "node_xyz": node_xyz, "uniq_ijk": uniq_ijk, "edofs": edofs, "ne": ne, "nn": nn,
        "kmat": kmat, "kmat_csr": kmat.tocsr(), "db0": db0, "db_gps": db_gps,
        "load_a": load_a, "pad_a": pad_a, "load_b": load_b, "pad_b": pad_b, "boss_nodes": boss_nodes,
        "vol_ratio": vol_ratio, "odd_cols": odd_cols,
    }


class _SAPCGSolver:
    """Reusable Smoothed-Aggregation AMG Preconditioned Conjugate Gradient solver for 3D Q6 elasticity.
    Factorizes the coarse rigid-body aggregate operator once and reuses it across multiple RHS batches
    (achieving ~1e-9 relative accuracy matching direct splu while cutting FL+FR runtime and RAM by >5x)."""

    def __init__(
        self,
        kmat_csr,
        uniq_ijk: np.ndarray,
        node_xyz: np.ndarray,
        fd: np.ndarray,
        fr: np.ndarray,
        agg: int = 5,
        rtol: float = 1e-9,
        max_iter: int = 500,
    ):
        import scipy.sparse as sp
        import scipy.sparse.linalg as spla

        self.fr = fr
        self.rtol = rtol
        self.max_iter = max_iter
        nfr = len(fr)
        k_fr = kmat_csr[fr][:, fr].tocsr()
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
        self.w_s = 1.0 / lam_est
        self.k_fr = k_fr
        self.invd = invd

        f_node, f_comp = fr // 3, fr % 3
        c_ijk = uniq_ijk // agg
        _, agg_of_node = np.unique(c_ijk, axis=0, return_inverse=True)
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
        self.p_mat = (p0 - sp.diags(w_p * invd) @ (k_fr @ p0)).tocsr()
        self.pt_mat = self.p_mat.T.tocsr()
        k_c = (self.pt_mat @ (k_fr @ self.p_mat)).tocsc()
        self.lu_c = spla.splu(k_c, permc_spec="MMD_AT_PLUS_A")

    def solve(self, rhs_fr: np.ndarray) -> np.ndarray:
        b_rhs = np.ascontiguousarray(rhs_fr, dtype=np.float64)
        is_1d = b_rhs.ndim == 1
        if is_1d:
            b_rhs = b_rhs[:, None]
        x_sol = np.zeros_like(b_rhs)
        r_vec = b_rhs.copy()
        bnorm = np.maximum(np.linalg.norm(b_rhs, axis=0), 1e-30)
        k_fr, invd, w_s = self.k_fr, self.invd, self.w_s
        p_mat, pt_mat, lu_c = self.p_mat, self.pt_mat, self.lu_c

        def apply_m(v_in: np.ndarray) -> np.ndarray:
            y = (w_s * invd)[:, None] * v_in
            rc = pt_mat @ (v_in - k_fr @ y)
            y = y + p_mat @ lu_c.solve(rc)
            y = y + (w_s * invd)[:, None] * (v_in - k_fr @ y)
            return y

        z_vec = apply_m(r_vec)
        p_dir = z_vec.copy()
        rz = np.sum(r_vec * z_vec, axis=0)
        for _ in range(1, self.max_iter + 1):
            ap = k_fr @ p_dir
            pap = np.sum(p_dir * ap, axis=0)
            active = (np.linalg.norm(r_vec, axis=0) / bnorm) > self.rtol
            if not np.any(active):
                break
            alpha = np.where(active & (pap > 1e-30), rz / np.maximum(pap, 1e-30), 0.0)
            x_sol += p_dir * alpha[None, :]
            r_vec -= ap * alpha[None, :]
            if (np.linalg.norm(r_vec, axis=0) / bnorm).max() <= self.rtol:
                break
            z_vec = apply_m(r_vec)
            rz_new = np.sum(r_vec * z_vec, axis=0)
            beta = np.where(active & (rz > 1e-30), rz_new / np.maximum(rz, 1e-30), 0.0)
            p_dir = z_vec + p_dir * beta[None, :]
            rz = rz_new

        rel_final = np.linalg.norm(k_fr @ x_sol - b_rhs, axis=0) / bnorm
        if rel_final.max() > max(10.0 * self.rtol, 1e-7):
            raise RuntimeError(f"carrier SA-PCG failed to converge: max_rel={rel_final.max():.2e}")
        return x_sol[:, 0] if is_1d else x_sol


def _solve_pad_fixed_joint(ctx: dict, joint: str, printed_e_factor: float = 0.75) -> dict[str, float]:
    import scipy.sparse.linalg as spla

    st_j = ctx["st_a"] if joint == "A" else ctx["st_b"]
    c_j = ctx["c_a"] if joint == "A" else ctx["c_b"]
    u_j = ctx["u_a"] if joint == "A" else ctx["u_b"]
    v_j = ctx["v_a"] if joint == "A" else ctx["v_b"]
    load_n = ctx["load_a"] if joint == "A" else ctx["load_b"]
    pad_n = ctx["pad_a"] if joint == "A" else ctx["pad_b"]
    nn, kmat, edofs = ctx["nn"], ctx["kmat"], ctx["edofs"]
    el_xyz, db0, db_gps = ctx["el_xyz"], ctx["db0"], ctx["db_gps"]

    e1 = np.array([-u_j[0], -u_j[1]])
    e2 = np.array([v_j[0], v_j[1]])
    th = math.radians(P.CAPSTAN_TANGENT_DEG)
    s_th, c_th = math.sin(th), math.cos(th)

    fd_pad = np.concatenate([3 * pad_n, 3 * pad_n + 1, 3 * pad_n + 2])
    fr_pad = np.setdiff1d(np.arange(3 * nn), fd_pad)
    f_pad = np.zeros((3 * nn, 2))
    for jj, e in enumerate((e1, e2)):
        f_pad[3 * load_n, jj] = e[0] / len(load_n)
        f_pad[3 * load_n + 2, jj] = e[1] / len(load_n)
    u_pad = np.zeros((3 * nn, 2))
    pad_solver = _SAPCGSolver(ctx["kmat_csr"], ctx["uniq_ijk"], ctx["node_xyz"], fd_pad, fr_pad, agg=5, rtol=1e-9)
    u_pad[fr_pad] = pad_solver.solve(f_pad[fr_pad])
    ux, uz = u_pad[3 * load_n].mean(0), u_pad[3 * load_n + 2].mean(0)
    cm = np.array([[ux[jj] * e[0] + uz[jj] * e[1] for jj in range(2)] for e in (e1, e2)])
    k_u = 1.0 / float(cm[0, 0])
    k_v = 1.0 / float(cm[1, 1])

    de_j = np.hypot(el_xyz[:, 0] - c_j[0], el_xyz[:, 2] - c_j[1])
    away_pad = (de_j > P.OUTBOARD_HOUSING_R + 3.0) | (el_xyz[:, 1] < st_j["brg0"] - 2.0)
    away_pad &= ~((de_j <= P.MOTOR_BOLT_CIRCLE / 2 + 5.0) & (el_xyz[:, 1] <= P.PITCH_MOTOR_FACE_Y + 2.5))

    s0_pad = [u_pad[edofs, jj] @ db0.T for jj in range(2)]
    sgp_pad = [[u_pad[edofs, jj] @ dbg.T for dbg in db_gps] for jj in range(2)]

    def _eval_vec(a: float, b: float):
        fm = math.hypot(a, b)
        dhat = np.array([a, b]) / fm
        k_dir = 1.0 / float(dhat @ cm @ dhat)
        vm0 = float(_vmises(a * s0_pad[0] + b * s0_pad[1])[away_pad].max())
        vmg_arr = np.max([_vmises(a * sgp_pad[0][g] + b * sgp_pad[1][g]) for g in range(8)], axis=0)
        return k_dir, vm0, float(vmg_arr[away_pad].max()), float(np.percentile(vmg_arr[away_pad], 99.5))

    k_pre, vm0_pre, vmg_pre, vmg_pre_p995 = _eval_vec(200.0 * s_th, 0.0)
    work_res = [_eval_vec(200.0 * s_th, sgn * (167.7 - 32.3) * c_th) for sgn in (1.0, -1.0)]
    land32_res = [_eval_vec((345.0 + 32.3) * s_th, sgn * (345.0 - 32.3) * c_th) for sgn in (1.0, -1.0)]
    land0_res = [_eval_vec(345.0 * s_th, sgn * 345.0 * c_th) for sgn in (1.0, -1.0)]
    all_res = [(k_pre, vm0_pre, vmg_pre, vmg_pre_p995)] + work_res + land32_res + land0_res
    k_dir_min = min(r[0] for r in all_res)
    return {
        "stiffness_n_per_mm": k_u,
        "stiffness_v_n_per_mm": k_v,
        "stiffness_dir_min_n_per_mm": k_dir_min,
        "stiffness_printed_dir_min_n_per_mm": printed_e_factor * k_dir_min,
        "stress_preload_mpa": vm0_pre,
        "stress_working_mpa": max(r[1] for r in work_res),
        "stress_landing_mpa": max(r[1] for r in land32_res + land0_res),
        "stress_preload_gp_mpa": vmg_pre,
        "stress_working_gp_mpa": max(r[2] for r in work_res),
        "stress_landing_gp_mpa": max(r[2] for r in land32_res + land0_res),
        "stress_preload_p995_gp_mpa": vmg_pre_p995,
        "stress_working_p995_gp_mpa": max(r[3] for r in work_res),
        "stress_landing_p995_gp_mpa": max(r[3] for r in land32_res + land0_res),
    }


def joint_a_strut_metrics(
    wp: cq.Workplane | None = None,
    voxel_mm: float = 2.0,
    side: int = 1,
    _ctx: dict | None = None,
) -> dict[str, float]:
    """Exact-volume 3D Wilson Q6 FEA of Carrier Pitch Joint A's closed portal 693 support (NEON-R3-4, CARBON-R3-3)."""
    ctx = _carrier_fea_setup(wp, voxel_mm, side) if _ctx is None else _ctx
    out = _solve_pad_fixed_joint(ctx, "A")
    out.update({
        "vox_vol_ratio": ctx["vol_ratio"],
        "odd_ray_cols": float(ctx["odd_cols"]),
        "voxel_mm": voxel_mm,
        "elements": float(ctx["ne"]),
    })
    return out


def _centroid_matched_weights(coord: np.ndarray, target: float | np.ndarray | tuple[float, ...]) -> np.ndarray:
    """Strictly positive maximum-entropy nodal weights summing to 1.0 whose weighted centroid equals `target`
    to machine precision across 1D, 2D, or 3D coordinates, including arbitrary tilted coplanar/collinear
    point sets via rank-revealing SVD subspace projection (NEON-R8-1 / CARBON-R8-3 / OPUS-R13-1 / CARBON-R14-3)."""
    c_arr = np.asarray(coord, dtype=float)
    if c_arr.ndim == 1:
        c_2d = c_arr[:, None]
        t_1d = np.array([float(target)], dtype=float)
    else:
        c_2d = c_arr
        t_1d = np.asarray(target, dtype=float).reshape(-1)
    n, d = c_2d.shape
    if n == 0:
        raise ValueError("empty coordinate array for centroid matching")
    if len(t_1d) != d:
        raise ValueError(f"centroid target dim {len(t_1d)} != coord dim {d}")
    c_mean = c_2d.mean(axis=0)
    c_cen = c_2d - c_mean[None, :]
    t_cen = t_1d - c_mean
    mean_norm = float(np.linalg.norm(c_mean))
    _u_svd, s_vals, vt = np.linalg.svd(c_cen, full_matrices=False)
    s_max = float(s_vals[0]) if len(s_vals) > 0 else 0.0
    if s_max <= max(1e-30, 1e-14 * mean_norm):
        tol_deg = max(1e-12, 1e-12 * mean_norm)
        if float(np.linalg.norm(t_cen)) > tol_deg:
            raise ValueError(
                f"target {t_1d.tolist()} outside degenerate point centroid {c_mean.tolist()}"
            )
        return np.full(n, 1.0 / n, dtype=float)
    rank = int(np.sum(s_vals > 1e-12 * s_max))
    v_act = vt[:rank, :]
    tol_aff = 1e-10 * s_max + 1e-13 * mean_norm
    orth_res = float(np.linalg.norm(t_cen - v_act.T @ (v_act @ t_cen)))
    if orth_res > tol_aff:
        raise ValueError(
            f"target {t_1d.tolist()} outside affine hull of coordinates (orth_res={orth_res:.3e})"
        )
    r_full = c_2d - t_1d[None, :]
    r_act = r_full @ v_act.T
    scales = np.maximum(np.max(np.abs(r_act), axis=0), 1e-15 * s_max)
    r_s = r_act / scales[None, :]
    theta = np.zeros(rank, dtype=float)

    def _eval_obj(th: np.ndarray) -> tuple[float, np.ndarray, np.ndarray]:
        z = r_s @ th
        z_max = float(z.max())
        e_z = np.exp(z - z_max)
        s_ez = float(e_z.sum())
        w_cur = e_z / s_ez
        return math.log(s_ez) + z_max, w_cur, w_cur @ r_s

    phi0, w, g = _eval_obj(theta)
    for _ in range(40):
        if float(np.linalg.norm(g)) <= 1e-13:
            break
        rg = r_s - g[None, :]
        hess = (rg.T * w) @ rg
        try:
            step = np.linalg.solve(hess, g)
        except np.linalg.LinAlgError as exc:
            raise ValueError(f"singular centroid-matching Hessian targeting {t_1d.tolist()}") from exc
        slope = float(np.dot(g, step))
        if slope <= 0.0:
            break
        alpha = 1.0
        accepted = False
        while alpha > 1e-10:
            th_new = theta - alpha * step
            phi_new, w_new, g_new = _eval_obj(th_new)
            if phi_new <= phi0 - 1e-4 * alpha * slope + 1e-14:
                theta, phi0, w, g = th_new, phi_new, w_new, g_new
                accepted = True
                break
            alpha *= 0.5
        if not accepted:
            break
    err = float(np.linalg.norm(w @ r_full))
    if (not np.isfinite(w).all()) or float(w.min()) <= 0.0 or err > tol_aff:
        raise ValueError(
            f"centroid weight matching failed (err={err:.3e}, min_w={float(w.min()):.3e}) targeting {t_1d.tolist()}"
        )
    return w


def _build_small_drum_1d_beam(
    hub_ext: float,
    z0: float,
    z_brg_eff: float,
    e_petcf: float = 3500.0,
    z_eval: float | tuple[float, ...] | list[float] | None = None,
) -> dict:
    """Assemble the linear two-body 1D Euler-Bernoulli stepped beam for a sleeved small drum (5 mm hardened motor
    shaft + bonded 8x5 mm 304 SS sleeve + PET-CF hub with exact 3.2 mm clearance bore + 5x3 mm dowel bushing +
    3 mm steel dowel) for monolithic Schur-complement coupling with 3D carrier or hip FEA (NEON-R8-1 / CARBON-R8-2)."""
    from cad.build_capstan import _i_annulus, _small_drum_m3_section_props, small_drum_core_mid

    z_core_mid = small_drum_core_mid(hub_ext)
    z_total = P.small_drum_length(hub_ext)
    z_shaft_end = P.SMALL_DRUM_SHAFT_ENGAGE
    e_shaft, e_sleeve = 210000.0, 193000.0
    i_sh5 = _i_annulus(P.SMALL_DRUM_BORE_D, 0.0)
    i_dow3 = _i_annulus(P.SMALL_DRUM_DOWEL_D, 0.0)
    sl_od, sl_id = P.SMALL_DRUM_B_SLEEVE_OD, P.SMALL_DRUM_B_SLEEVE_ID
    i_sl = _i_annulus(sl_od, sl_id)
    i_sl_hole = _i_annulus(sl_od, sl_id, P.ROPE_HOLE_D)
    z_ss = P.SMALL_DRUM_SET_SCREW_Z
    r_m3 = P.SMALL_DRUM_SET_SCREW / 2.0
    r_clr = P.SMALL_DRUM_SET_SCREW_CLEAR_D / 2.0
    r_hole = P.ROPE_HOLE_D / 2.0
    z_hub_end = P.SMALL_DRUM_HUB_LEN + hub_ext
    z_core0 = z_hub_end + P.SMALL_DRUM_FLANGE_T
    z_core1 = z_core0 + P.SMALL_DRUM_WRAPS * P.ROPE_GROOVE_PITCH
    z_boss0 = z_total - P.SMALL_DRUM_BOSS_L
    z_dowel0 = z_total - P.SMALL_DRUM_DOWEL_PRESS_DEPTH
    dy_out = 2.0 * P.ROPE_GROOVE_PITCH

    raw_keys = [
        z0, 0.0, max(0.0, z_ss - r_clr), max(0.0, z_ss - r_m3), z_ss, z_ss + r_m3, z_ss + r_clr,
        P.SMALL_DRUM_HUB_LEN, min(z_hub_end, P.SMALL_DRUM_B_HUB_STEP_Z), z_hub_end,
        z_core0, z_core1, z_shaft_end,
        z_core_mid - dy_out, z_core_mid - r_hole, z_core_mid, z_core_mid + r_hole, z_core_mid + dy_out,
        z_dowel0, z_boss0, z_total, z_brg_eff,
    ]
    z_eval_list: list[float] = []
    if z_eval is not None:
        if isinstance(z_eval, (tuple, list)):
            z_eval_list = [float(v) for v in z_eval]
        else:
            z_eval_list = [float(z_eval)]
        raw_keys.extend(z_eval_list)
    keys = sorted(set(raw_keys))
    zs = []
    for a, b in zip(keys[:-1], keys[1:]):
        if b - a < 1e-9:
            continue
        n_seg = max(1, int(round((b - a) / 0.5)))
        zs.extend(np.linspace(a, b, n_seg, endpoint=False))
    zs.append(keys[-1])
    zs_arr = np.array(zs, dtype=float)
    i1_max = int(np.argmin(np.abs(zs_arr - z_shaft_end)))
    i2_min = int(np.argmin(np.abs(zs_arr - 0.0)))
    z1, z2 = zs_arr[:i1_max + 1], zs_arr[i2_min:]
    n1, n2 = len(z1), len(z2)
    ndof = 2 * n1 + 2 * n2

    def _drum_od(zm: float) -> float:
        if hub_ext > 0.0:
            if zm < P.SMALL_DRUM_B_HUB_STEP_Z:
                return P.SMALL_DRUM_HUB_D
            if zm < z_hub_end:
                return P.SMALL_DRUM_B_HUB_UPPER_D
        else:
            if zm < z_hub_end:
                return P.SMALL_DRUM_HUB_D
        if zm < z_core0 or (z_core1 <= zm < z_boss0):
            return P.SMALL_DRUM_FLANGE_D
        if zm < z_core1:
            return P.SMALL_DRUM_CORE_D
        return P.SMALL_DRUM_BOSS_D

    def _drum_ei(zm: float) -> float:
        if zm >= z_total:
            return e_shaft * i_dow3
        od = _drum_od(zm)
        in_hole = (z_core_mid - r_hole) <= zm <= (z_core_mid + r_hole)
        in_clr = (z_ss - r_clr) <= zm <= (z_ss + r_clr)
        if in_clr and abs(od - P.SMALL_DRUM_HUB_D) < 1e-6:
            return _small_drum_m3_section_props(zm, e_sleeve=e_sleeve, e_petcf=e_petcf)[0]
        hd = P.ROPE_HOLE_D if in_hole else 0.0
        ei_s = e_sleeve * (i_sl_hole if in_hole else i_sl)
        if zm >= z_dowel0:
            ei_s += e_sleeve * _i_annulus(sl_id, P.SMALL_DRUM_DOWEL_D) + e_shaft * i_dow3
        return ei_s + e_petcf * _i_annulus(od, sl_od, hd)

    def _asm(z_arr: np.ndarray, ei_fn, dof_off: int) -> np.ndarray:
        k_loc = np.zeros((ndof, ndof))
        for e in range(len(z_arr) - 1):
            l_el = z_arr[e + 1] - z_arr[e]
            ei = ei_fn(0.5 * (z_arr[e] + z_arr[e + 1]))
            ke = (ei / (l_el ** 3)) * np.array([
                [12, 6 * l_el, -12, 6 * l_el],
                [6 * l_el, 4 * l_el ** 2, -6 * l_el, 2 * l_el ** 2],
                [-12, -6 * l_el, 12, -6 * l_el],
                [6 * l_el, 2 * l_el ** 2, -6 * l_el, 4 * l_el ** 2],
            ])
            d = [dof_off + 2 * e, dof_off + 2 * e + 1, dof_off + 2 * e + 2, dof_off + 2 * e + 3]
            k_loc[np.ix_(d, d)] += ke
        return k_loc

    k_base = _asm(z1, lambda _z: e_shaft * i_sh5, 0) + _asm(z2, _drum_ei, 2 * n1)
    i_ss2 = int(np.argmin(np.abs(z2 - z_ss)))
    i_ss1 = i2_min + i_ss2
    k_pin = 1e7
    d1_ss, d2_ss = 2 * i_ss1, 2 * n1 + 2 * i_ss2
    k_base[d1_ss, d1_ss] += k_pin
    k_base[d2_ss, d2_ss] += k_pin
    k_base[d1_ss, d2_ss] -= k_pin
    k_base[d2_ss, d1_ss] -= k_pin
    overlap = [(i2_min + i2, i2) for i2, zv in enumerate(z2) if zv <= z_shaft_end + 1e-9 and i2 != i_ss2]
    i_eval_map: dict[float, int] = {}
    for zv in z_eval_list:
        iz = int(np.argmin(np.abs(z2 - zv)))
        assert abs(float(z2[iz]) - zv) < 1e-6, (zv, float(z2[iz]))
        i_eval_map[zv] = iz
    i_eval_primary = i_eval_map[z_eval_list[-1]] if z_eval_list else None
    return {
        "z1": z1, "z2": z2, "n1": n1, "n2": n2, "ndof": ndof, "k_base": k_base,
        "overlap": overlap, "i_ss1": i_ss1, "i_ss2": i_ss2,
        "i_neg": int(np.argmin(np.abs(z2 - (z_core_mid - dy_out)))),
        "i_pos": int(np.argmin(np.abs(z2 - (z_core_mid + dy_out)))),
        "i_eval": i_eval_primary,
        "i_eval_map": i_eval_map,
        "dof_L": 2 * n1 + 2 * (n2 - 1), "dof_P": 0, "dof_th": 1,
    }


def _pinned_scissor_mode(bm: dict) -> tuple[list[int], np.ndarray, np.ndarray]:
    """Unit-normalized rigid-body scissor mode phi on internal DOFs i_d (excluding dof_L, dof_P)
    of an un-contacted pinned-pinned 2-body beam (k_theta_motor == 0.0), plus its overlap gap vector dw_phi."""
    ndof = bm["ndof"]
    i_d = [i for i in range(ndof) if i not in (bm["dof_L"], bm["dof_P"])]
    z0 = float(bm["z1"][0])
    z_brg = float(bm["z2"][-1])
    z_ss = float(bm["z1"][bm["i_ss1"]])
    phi = np.zeros(len(i_d), dtype=float)
    for idx_i, dof in enumerate(i_d):
        if dof < 2 * bm["n1"]:
            if dof % 2 == 0:
                phi[idx_i] = (float(bm["z1"][dof // 2]) - z0) / (z_ss - z0)
            else:
                phi[idx_i] = 1.0 / (z_ss - z0)
        else:
            d2 = dof - 2 * bm["n1"]
            if d2 % 2 == 0:
                phi[idx_i] = (z_brg - float(bm["z2"][d2 // 2])) / (z_brg - z_ss)
            else:
                phi[idx_i] = -1.0 / (z_brg - z_ss)
    phi /= float(np.linalg.norm(phi))
    phi_full = np.zeros(ndof, dtype=float)
    for idx_i, dof in enumerate(i_d):
        phi_full[dof] = phi[idx_i]
    dw_phi = np.array(
        [phi_full[2 * bm["n1"] + 2 * i2] - phi_full[2 * i1] for i1, i2 in bm["overlap"]],
        dtype=float,
    )
    return i_d, phi, dw_phi


def _beam_rigid_modes(bm: dict, i_d: list[int]) -> tuple[np.ndarray, np.ndarray, float]:
    """Exact analytical rigid-body translation u1 and rotation u2 about z0 on internal DOFs i_d, plus span L = z_brg - z0."""
    z0 = float(bm["z1"][0])
    span = float(bm["z2"][-1] - z0)
    n1 = bm["n1"]
    u1 = np.zeros(len(i_d), dtype=float)
    u2 = np.zeros(len(i_d), dtype=float)
    for idx, dof in enumerate(i_d):
        if dof < 2 * n1:
            if dof % 2 == 0:
                u1[idx] = 1.0
                u2[idx] = float(bm["z1"][dof // 2]) - z0
            else:
                u2[idx] = 1.0
        else:
            d2 = dof - 2 * n1
            if d2 % 2 == 0:
                u1[idx] = 1.0
                u2[idx] = float(bm["z2"][d2 // 2]) - z0
            else:
                u2[idx] = 1.0
    return u1, u2, span


def _factor_beam_kii(mat: np.ndarray, prefer_cholesky: bool = False):
    """Pre-factor a diagonally equilibrated 1D beam internal stiffness or saddle matrix for reuse."""
    from scipy.linalg import cho_factor, lu_factor

    diag = np.abs(np.diag(mat))
    d = np.where(diag > 1e-30, 1.0 / np.sqrt(np.maximum(diag, 1e-30)), 1.0)
    ms = (mat * d[:, None]) * d[None, :]
    if prefer_cholesky:
        try:
            return ("cho", cho_factor(0.5 * (ms + ms.T)), d, mat)
        except np.linalg.LinAlgError:
            pass
    return ("lu", lu_factor(ms), d, mat)


def _apply_beam_kii_factor(fac, rhs: np.ndarray) -> np.ndarray:
    """Solve with a pre-factored beam operator (exact symmetric Cholesky without unscaled noise, or refined LU)."""
    from scipy.linalg import cho_solve, lu_solve

    kind, piv, d, mat = fac
    if kind == "cho":
        return cho_solve(piv, rhs * d) * d
    x = lu_solve(piv, rhs * d) * d
    for _ in range(2):
        x = x + lu_solve(piv, (rhs - mat @ x) * d) * d
    return x


def _solve_beam_kii(mat: np.ndarray, rhs: np.ndarray) -> np.ndarray:
    """Diagonally equilibrated LU solve with 2 iterative-refinement steps for stiff 1D beam systems
    so k_bi @ u_i0 matches the exact Betti reciprocal reaction k_inv.T @ f_i to < 1e-8 N."""
    return _apply_beam_kii_factor(_factor_beam_kii(mat, prefer_cholesky=False), rhs)


def _solve_uncontacted_ktheta_beam(
    s_fac,
    phi: np.ndarray,
    th_idx: int,
    k_theta_motor: float,
    f_i: np.ndarray,
) -> np.ndarray:
    """Exact rank-1 decoupled scissor solve of (k_ii_0 + k_theta * e_th e_th^T) u = f_i for an uncontacted
    2-body beam with finite k_theta_motor > 0. Eliminates O(1e11) scissor-mode ill-conditioning so the
    condensed contact compliance matrix G = C K^{-1} C^T stays symmetric and accurate to ~1e-15 (OPUS-R15-5)."""
    phi_th = float(phi[th_idx])
    p_dot_f = float(np.dot(phi, f_i))
    f_rhs = f_i.copy()
    f_rhs[th_idx] -= p_dot_f / phi_th
    u_perp = _apply_beam_kii_factor(s_fac, np.append(f_rhs, 0.0))[:len(f_i)]
    u_th = p_dot_f / (k_theta_motor * phi_th)
    return u_perp + ((u_th - float(u_perp[th_idx])) / phi_th) * phi


def _condense_pinned_saddle(bm: dict):
    """Exact zero-artificial-spring Schur condensation of a pinned (k_theta_motor == 0.0) 2-body beam
    on the orthogonal complement of its 1D rigid-scissor nullspace phi (CARBON-R10-1 / NEON-R10-4 / OPUS-R13-1)."""
    ndof = bm["ndof"]
    i_d, phi, dw_phi = _pinned_scissor_mode(bm)
    b_d = [bm["dof_L"], bm["dof_P"], ndof]
    k_aug = np.zeros((ndof + 1, ndof + 1), dtype=float)
    k_aug[:ndof, :ndof] = bm["k_base"]
    k_bi = k_aug[np.ix_(b_d, i_d)]
    k_ii = k_aug[np.ix_(i_d, i_d)]
    n_i = len(i_d)
    s_phi = math.sqrt(float(np.mean(np.diag(k_ii))))
    s_mat = np.zeros((n_i + 1, n_i + 1), dtype=float)
    s_mat[:n_i, :n_i] = k_ii
    s_mat[:n_i, n_i] = s_phi * phi
    s_mat[n_i, :n_i] = s_phi * phi
    # Exact analytical rigid-body modes projected orthogonal to phi (eliminating O(1e-6) cond(k_ii) noise):
    u1, u2, span = _beam_rigid_modes(bm, i_d)
    u1_p = u1 - float(np.dot(phi, u1)) * phi
    u2_p = u2 - float(np.dot(phi, u2)) * phi
    k_inv_perp = np.column_stack([-u2_p / span, -(u1_p - u2_p / span), np.zeros(n_i, dtype=float)])
    k_cond_perp = np.zeros((3, 3), dtype=float)
    return k_cond_perp, s_mat, k_bi, k_inv_perp, b_d, i_d, phi, dw_phi


def _condense_small_drum_1d_beam(
    bm: dict,
    k_theta_motor: float | None,
    active_dict: dict[tuple[int, int], float],
):
    """Exact Schur static condensation of a 1D 2-body small-drum beam onto the 3D interface DOFs [u_L, u_P, theta_P],
    enforcing the exact analytical 2D rigid-body nullspace {r1=[1,1,0], r2=[L,0,1]} so k_cond and Betti reactions
    -(k_inv.T @ f_i) satisfy force & moment equilibrium to machine precision (< 1e-12; OPUS-R13-1).
    Never injects artificial rotational stiffness: pinned beams (k_theta_motor == 0.0) with empty active_dict must
    use the exact saddle-point nullspace condensation `_condense_pinned_saddle` (CARBON-R10-1 / NEON-R10-4)."""
    ndof = bm["ndof"]
    k_mat = bm["k_base"].copy()
    rhs_g = np.zeros(ndof)
    k_cont = 1e6
    for (i1, i2), bound in active_dict.items():
        d1, d2 = 2 * i1, 2 * bm["n1"] + 2 * i2
        k_mat[d1, d1] += k_cont
        k_mat[d2, d2] += k_cont
        k_mat[d1, d2] -= k_cont
        k_mat[d2, d1] -= k_cont
        rhs_g[d2] += k_cont * bound
        rhs_g[d1] -= k_cont * bound
    if k_theta_motor is None:
        b_dofs = [bm["dof_L"], bm["dof_P"], bm["dof_th"]]
        i_dofs = [i for i in range(ndof) if i not in b_dofs]
        k_bb = k_mat[np.ix_(b_dofs, b_dofs)]
        k_bi = k_mat[np.ix_(b_dofs, i_dofs)]
        k_ii = k_mat[np.ix_(i_dofs, i_dofs)]
        rhs_b = rhs_g[b_dofs]
        rhs_i = rhs_g[i_dofs]
    else:
        k_aug = np.zeros((ndof + 1, ndof + 1))
        k_aug[:ndof, :ndof] = k_mat
        if k_theta_motor > 0.0:
            d_s, d_p = bm["dof_th"], ndof
            k_aug[d_s, d_s] += k_theta_motor
            k_aug[d_p, d_p] += k_theta_motor
            k_aug[d_s, d_p] -= k_theta_motor
            k_aug[d_p, d_s] -= k_theta_motor
        elif not active_dict:
            raise ValueError(
                "pinned beam (k_theta_motor == 0.0) with empty active_dict is singular; "
                "use _condense_pinned_saddle instead of injecting an artificial hinge spring"
            )
        b_dofs = [bm["dof_L"], bm["dof_P"], ndof]
        i_dofs = [i for i in range(ndof) if i not in (bm["dof_L"], bm["dof_P"])]
        k_bb = k_aug[np.ix_(b_dofs, b_dofs)]
        k_bi = k_aug[np.ix_(b_dofs, i_dofs)]
        k_ii = k_aug[np.ix_(i_dofs, i_dofs)]
        rhs_b = np.array([rhs_g[bm["dof_L"]], rhs_g[bm["dof_P"]], 0.0])
        rhs_i = rhs_g[i_dofs]
    u1, u2, span = _beam_rigid_modes(bm, i_dofs)
    if k_theta_motor == 0.0:
        u_e3 = np.zeros(len(i_dofs), dtype=float)
        k_cond = np.zeros((3, 3), dtype=float)
    elif not active_dict:
        # Un-contacted 2-body beam linked only by the single translational M3 pin at z_ss has zero
        # bending strain under theta_P = 1 (pure 2-bar hinge kinematics) -> exact k_cond == 0:
        z0 = float(bm["z1"][0])
        z_brg = float(bm["z2"][-1])
        z_ss = float(bm["z1"][bm["i_ss1"]])
        n1 = bm["n1"]
        u_e3 = np.zeros(len(i_dofs), dtype=float)
        for idx, dof in enumerate(i_dofs):
            if dof < 2 * n1:
                u_e3[idx] = (float(bm["z1"][dof // 2]) - z0) if dof % 2 == 0 else 1.0
            else:
                d2 = dof - 2 * n1
                u_e3[idx] = (
                    (z_ss - z0) * (z_brg - float(bm["z2"][d2 // 2])) / (z_brg - z_ss)
                    if d2 % 2 == 0 else -(z_ss - z0) / (z_brg - z_ss)
                )
        k_cond = np.zeros((3, 3), dtype=float)
    else:
        u_e3 = -_solve_beam_kii(k_ii, k_bi[2, :])
        k_rot = max(0.0, float(k_bb[2, 2] + k_bi[2, :] @ u_e3))
        n_rot = np.array([-1.0 / span, 1.0 / span, 1.0], dtype=float)
        k_cond = k_rot * np.outer(n_rot, n_rot)
    k_ii_inv_k_ib = np.column_stack([-(u2 - u_e3) / span, -(u1 - (u2 - u_e3) / span), -u_e3])
    return k_cond, k_ii, k_bi, k_ii_inv_k_ib, b_dofs, i_dofs, rhs_b, rhs_i


def _free_alpha_bounds(
    p_idx: int,
    d_eff: np.ndarray,
    b_idx_d: list[list[int]],
    b_mat_d: np.ndarray,
    g_lo: float,
    g_hi: float,
) -> tuple[float, int, int, float, int, int]:
    """Exact feasible rigid-scissor interval [a_lo_max, a_hi_min] and max-leverage pivot indices
    (j_lo, s_lo, j_hi, s_hi) for free pinned beam p_idx given gap vector d_eff (CARBON-R15-3 / OPUS-R15-4)."""
    hi_c: list[tuple[float, int, int]] = []
    lo_c: list[tuple[float, int, int]] = []
    for jj in b_idx_d[p_idx]:
        bp = b_mat_d[jj, p_idx]
        if abs(bp) <= 1e-12:
            continue
        if bp > 0.0:
            hi_c.append(((g_hi - d_eff[jj]) / bp, jj, +1))
            lo_c.append(((g_lo - d_eff[jj]) / bp, jj, -1))
        else:
            hi_c.append(((g_lo - d_eff[jj]) / bp, jj, -1))
            lo_c.append(((g_hi - d_eff[jj]) / bp, jj, +1))
    if not hi_c or not lo_c:
        return 0.0, -1, 0, 0.0, -1, 0
    a_hi_min = min(t[0] for t in hi_c)
    a_lo_max = max(t[0] for t in lo_c)
    _a_hi_sel, j_hi, s_hi = max(
        (t for t in hi_c if t[0] <= a_hi_min + 1e-12 * max(1.0, abs(a_hi_min))),
        key=lambda t: abs(b_mat_d[t[1], p_idx]),
    )
    _a_lo_sel, j_lo, s_lo = max(
        (t for t in lo_c if t[0] >= a_lo_max - 1e-12 * max(1.0, abs(a_lo_max))),
        key=lambda t: abs(b_mat_d[t[1], p_idx]),
    )
    return a_lo_max, j_lo, s_lo, a_hi_min, j_hi, s_hi


def _align_primal_pinned_alphas(
    alpha_d: np.ndarray,
    w_sign: np.ndarray,
    lam_d: np.ndarray,
    b_idx_d: list[list[int]],
    b_mat_d: np.ndarray,
    dw_base_d: np.ndarray,
    dw_pre: np.ndarray,
    g_lo: float,
    g_hi: float,
    k_cont: float,
) -> np.ndarray:
    """Align primal rigid-scissor multipliers alpha_d[p] against primal gap vector dw_pre on active
    nonzero-leverage contacts, and center free/zero-leverage-only pinned beams strictly at the midpoint
    of their exact feasible primal interval [a_lo_p, a_hi_p] (NEON-R13-1 / CARBON-R15-5)."""
    out = alpha_d.copy()
    for p in range(len(out)):
        act_p = [jj for jj in b_idx_d[p] if w_sign[jj] != 0 and abs(b_mat_d[jj, p]) > 1e-12]
        if act_p:
            g_p = np.where(w_sign[act_p] > 0, g_hi, g_lo)
            dw_tgt = g_p + lam_d[act_p] / k_cont
            b_p = b_mat_d[act_p, p]
            bb = float(np.dot(b_p, b_p))
            if bb > 1e-24:
                out[p] += float(np.dot(b_p, dw_tgt - dw_pre[act_p])) / bb
        else:
            a_lo_p, _j_lo, _s_lo, a_hi_p, _j_hi, _s_hi = _free_alpha_bounds(
                p, dw_base_d, b_idx_d, b_mat_d, g_lo, g_hi
            )
            out[p] = 0.5 * (a_lo_p + a_hi_p)
    return out


def _solve_dual_active_set_qp(
    a_c: np.ndarray,
    g_sym: np.ndarray,
    d0: np.ndarray,
    b_mat_d: np.ndarray,
    fn_vec_d: np.ndarray,
    b_idx_d: list[list[int]],
    pairs: list[tuple[int, int, int]],
    pin_beams: list[int],
    g_lo: float,
    g_hi: float,
    gap_mm: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, bool, float]:
    """Finitely-terminating strictly-convex Dual Active-Set QP completion (Nocedal & Wright Algorithm 16.3)
    on compliance matrix A_c with exact B^T lam = f_null equality constraints, unified 1e-12 free-pin
    contract, force-supporting contact invariant, unified two-wall zero-load pinch addition/release,
    zero-leverage guards, centered free_pins, and clean best_dual restoration (NEON-R15-1 / CARBON-R15-1/3)."""
    m_c = len(d0)
    n_pin_d = len(pin_beams)
    fn_eff = np.where(np.abs(fn_vec_d) <= 1e-12, 0.0, fn_vec_d)
    pin_beam_to_p = {pin_beams[p]: p for p in range(n_pin_d)}
    w_sign = np.zeros(m_c, dtype=int)
    lam_d = np.zeros(m_c, dtype=float)
    for p_idx in range(n_pin_d):
        fn_p = float(fn_eff[p_idx])
        _a_lo, j_lo, s_lo, _a_hi, j_hi, s_hi = _free_alpha_bounds(p_idx, d0, b_idx_d, b_mat_d, g_lo, g_hi)
        if s_hi == 0 or s_lo == 0:
            if abs(fn_p) > 1e-12:
                wv_inf = float(np.max(np.maximum(0.0, np.maximum(d0 - g_hi, g_lo - d0)))) if m_c else 0.0
                return lam_d, np.zeros(n_pin_d, dtype=float), w_sign, False, wv_inf
            continue
        if fn_p > 1e-12:
            w_sign[j_hi] = s_hi
            lam_d[j_hi] = fn_p / b_mat_d[j_hi, p_idx]
        elif fn_p < -1e-12:
            w_sign[j_lo] = s_lo
            lam_d[j_lo] = fn_p / b_mat_d[j_lo, p_idx]

    def _loaded_pins_supported(ws: np.ndarray) -> bool:
        return all(
            any(
                ws[jj] != 0
                and abs(b_mat_d[jj, p]) > 1e-12
                and ws[jj] * b_mat_d[jj, p] * float(fn_eff[p]) > 0.0
                for jj in b_idx_d[p]
            )
            for p in range(n_pin_d)
            if abs(float(fn_eff[p])) > 1e-12
        )

    alpha_d = np.zeros(n_pin_d, dtype=float)
    dual_conv = False
    worst_v = math.inf
    seen_w: set[tuple[int, ...]] = set()
    best_dual: tuple[float, np.ndarray, np.ndarray, np.ndarray] | None = None
    for _it_d in range(max(200, 10 * m_c)):
        act_idx = np.where(w_sign != 0)[0]
        # CARBON-R14-1: Only pinned beams with at least one nonzero-leverage active contact enter eq_pins.
        eq_pins = [
            p for p in range(n_pin_d)
            if any(w_sign[jj] != 0 and abs(b_mat_d[jj, p]) > 1e-12 for jj in b_idx_d[p])
        ]
        free_pins = [p for p in range(n_pin_d) if p not in eq_pins]
        n_a, n_e = len(act_idx), len(eq_pins)
        lam_star = np.zeros(m_c, dtype=float)
        alpha_star = np.zeros(n_pin_d, dtype=float)
        if n_a > 0:
            g_a = np.where(w_sign[act_idx] > 0, g_hi, g_lo)
            if n_e > 0:
                b_ae = b_mat_d[np.ix_(act_idx, eq_pins)]
                b_sc = np.linalg.norm(b_ae, axis=0)
                b_sc = np.where(b_sc > 0.0, b_sc, 1.0)
                b_n = b_ae / b_sc[None, :]
                fn_n = fn_eff[eq_pins] / b_sc
                kkt_m = np.zeros((n_a + n_e, n_a + n_e), dtype=float)
                kkt_m[:n_a, :n_a] = a_c[np.ix_(act_idx, act_idx)]
                kkt_m[:n_a, n_a:] = -b_n
                kkt_m[n_a:, :n_a] = -b_n.T
                rhs_kkt = np.concatenate([d0[act_idx] - g_a, -fn_n])
                try:
                    sol_kkt = np.linalg.solve(kkt_m, rhs_kkt)
                except np.linalg.LinAlgError:
                    sol_kkt, *_ = np.linalg.lstsq(kkt_m, rhs_kkt, rcond=None)
                lam_star[act_idx] = sol_kkt[:n_a]
                alpha_star[eq_pins] = sol_kkt[n_a:] / b_sc
            else:
                a_aa = a_c[np.ix_(act_idx, act_idx)]
                try:
                    lam_star[act_idx] = np.linalg.solve(a_aa, d0[act_idx] - g_a)
                except np.linalg.LinAlgError:
                    lam_star[act_idx], *_ = np.linalg.lstsq(a_aa, d0[act_idx] - g_a, rcond=None)

        # NEON-R15-1 / CARBON-R15-1: Guard the sole active force-supporting contact (w*b*fn > 0) on any
        # force-loaded pinned beam (|fn| > 1e-12) so Bland's 1e-15 tie-breaker never drops it before an
        # opposing pinch contact and never orphans a loaded beam into free_pins.
        lam_glob = max(
            float(np.max(np.abs(lam_star))) if m_c else 0.0,
            float(np.max(np.abs(lam_d))) if m_c else 0.0,
            1.0,
        )
        pin_sup_counts = {
            p: sum(
                1 for jj in b_idx_d[p]
                if w_sign[jj] != 0
                and abs(b_mat_d[jj, p]) > 1e-12
                and w_sign[jj] * b_mat_d[jj, p] * float(fn_eff[p]) > 0.0
            )
            for p in range(n_pin_d)
        }
        bad_act: list[int] = []
        for jj in act_idx:
            p_jj = pin_beam_to_p.get(pairs[jj][0])
            fn_jj = abs(float(fn_eff[p_jj])) if p_jj is not None else 0.0
            if (
                p_jj is not None
                and abs(b_mat_d[jj, p_jj]) > 1e-12
                and pin_sup_counts[p_jj] <= 1
                and fn_jj > 1e-12
                and (w_sign[jj] * b_mat_d[jj, p_jj] * float(fn_eff[p_jj]) > 0.0)
            ):
                continue
            loc_sc = max(abs(lam_star[jj]), 1e-6)
            if p_jj is not None and fn_jj > 1e-12:
                glob_cap = min(1e-13 * lam_glob, 1e-3 * fn_jj / max(abs(b_mat_d[jj, p_jj]), 1.0))
                drop_tol = max(1e-14 * loc_sc, glob_cap)
            else:
                drop_tol = max(1e-14 * loc_sc, 1e-13 * lam_glob)
            if w_sign[jj] * lam_star[jj] < -drop_tol:
                bad_act.append(int(jj))
        if bad_act:
            best_tau = 1.0
            drop_j = bad_act[0]
            for jj in bad_act:
                denom = lam_d[jj] - lam_star[jj]
                tau_j = 0.0 if abs(denom) <= 1e-30 else max(0.0, lam_d[jj] / denom)
                if tau_j < best_tau - 1e-15 or (abs(tau_j - best_tau) <= 1e-15 and jj < drop_j):
                    best_tau = tau_j
                    drop_j = jj
            lam_d = lam_d + best_tau * (lam_star - lam_d)
            lam_d[drop_j] = 0.0
            w_sign[drop_j] = 0
            # Release any zero-load pinned beam whose remaining active nonzero-leverage contacts all have
            # the same sign of w_sign * b_mat_d (cannot self-equilibrate B_p^T lam = 0 with lam != 0):
            p_drop = pin_beam_to_p.get(pairs[drop_j][0])
            if p_drop is not None and fn_eff[p_drop] == 0.0:
                rem_nz = [jj for jj in b_idx_d[p_drop] if w_sign[jj] != 0 and abs(b_mat_d[jj, p_drop]) > 1e-12]
                if rem_nz:
                    has_pos = any(w_sign[jj] * b_mat_d[jj, p_drop] > 0.0 for jj in rem_nz)
                    has_neg = any(w_sign[jj] * b_mat_d[jj, p_drop] < 0.0 for jj in rem_nz)
                    if not (has_pos and has_neg):
                        for jj in rem_nz:
                            w_sign[jj] = 0
                            lam_d[jj] = 0.0
            continue

        lam_d = lam_star
        alpha_d = alpha_star

        d_eff_all = d0 - g_sym @ lam_d
        free_bounds: dict[int, tuple[float, int, int, float, int, int]] = {}
        for p in free_pins:
            fb_p = _free_alpha_bounds(p, d_eff_all, b_idx_d, b_mat_d, g_lo, g_hi)
            free_bounds[p] = fb_p
            alpha_d[p] = 0.5 * (fb_p[0] + fb_p[3])

        dw_d = d_eff_all + (b_mat_d @ alpha_d if n_pin_d > 0 else 0.0)
        inact_idx = np.where(w_sign == 0)[0]
        worst_v = 0.0
        add_j = -1
        add_s = 0
        for jj in inact_idx:
            v_hi = float(dw_d[jj] - g_hi)
            v_lo = float(g_lo - dw_d[jj])
            if v_hi > worst_v:
                worst_v, add_j, add_s = v_hi, int(jj), +1
            if v_lo > worst_v:
                worst_v, add_j, add_s = v_lo, int(jj), -1
        sup_ok = _loaded_pins_supported(w_sign)
        if sup_ok and (best_dual is None or worst_v < best_dual[0]):
            best_dual = (worst_v, lam_d.copy(), alpha_d.copy(), w_sign.copy())
        tol_dw = max(1e-14, 1e-12 * max(gap_mm, float(np.max(np.abs(dw_d))) if m_c else 1.0))
        if worst_v <= tol_dw and sup_ok:
            dual_conv = True
            break
        w_next = w_sign.copy()
        w_next[add_j] = add_s
        # Unified zero-load two-wall pinch handler (NEON-R14-1 / CARBON-R14-1 / CARBON-R15-5):
        # When adding a nonzero-leverage contact on a pinched zero-load free pin (initial or mid-solve),
        # add its opposing pinch partner simultaneously so the beam enters a self-equilibrated 2-contact state.
        p_add = pin_beam_to_p.get(pairs[add_j][0])
        if p_add is not None and p_add in free_bounds and fn_eff[p_add] == 0.0 and abs(b_mat_d[add_j, p_add]) > 1e-12:
            _a_lo_p, j_lo_p, s_lo_p, _a_hi_p, j_hi_p, s_hi_p = free_bounds[p_add]
            if add_s * b_mat_d[add_j, p_add] > 0.0:
                if j_lo_p >= 0 and j_lo_p != add_j and w_next[j_lo_p] == 0:
                    w_next[j_lo_p] = s_lo_p
            else:
                if j_hi_p >= 0 and j_hi_p != add_j and w_next[j_hi_p] == 0:
                    w_next[j_hi_p] = s_hi_p
        w_key = tuple(int(x) for x in w_next.tolist())
        if w_key in seen_w:
            if best_dual is not None and best_dual[0] <= 1e-11:
                dual_conv = True
            break
        seen_w.add(w_key)
        w_sign = w_next

    if best_dual is not None and (not dual_conv or best_dual[0] < worst_v):
        worst_v, lam_d, alpha_d, w_sign = best_dual
    return lam_d, alpha_d, w_sign, dual_conv, worst_v


def _solve_monolithic_4beam_unilateral(
    k_3d: np.ndarray,
    rhs_ext: np.ndarray,
    bms: tuple[dict, dict, dict, dict],
    k_theta_motor: float | None,
    loads_4: list[tuple[float, float]],
    gap_mm: float,
    one_sided_sign: float = 0.0,
    cond_cache: dict | None = None,
    force_bounded_qp: bool = False,
) -> tuple[np.ndarray, list[tuple], bool, float]:
    """Guaranteed-convergent monolithic 3D + 4-beam unilateral bore-contact solver (OPUS-R9-3 / CARBON-R10-1 /
    NEON-R10-4 / OPUS-R10-6 / NEON-R12-1): runs fast primal-dual active set (PDAS) with consistent scale-aware
    KKT tolerances, exact asymmetric first-wall seeding, and cycle detection, falling back deterministically to a
    strictly-convex condensed-contact L-BFGS-B bounded-variable QP solver on the SPD contact compliance matrix
    A_c = C K^{-1} C^T + (1/k_cont) I (with exact zero-artificial-spring saddle-point nullspace elimination,
    augmented-Lagrangian equilibrium B^T lam = f_null for pinned k_theta_motor == 0.0 beams, cycle-guarded
    KKT polish using exact seed_contact, and finitely-terminating dual active-set QP completion on A_c if primal
    polish cycles or hits finite-precision stiffness conditioning).
    Returns (q_12, c_data, converged, max_constraint_violation_mm)."""
    if one_sided_sign > 0.0:
        g_lo, g_hi = 0.0, 2.0 * gap_mm
    elif one_sided_sign < 0.0:
        g_lo, g_hi = -2.0 * gap_mm, 0.0
    else:
        g_lo, g_hi = -gap_mm, gap_mm

    def _cond(bm: dict, act: dict[tuple[int, int], float]):
        if cond_cache is None:
            return _condense_small_drum_1d_beam(bm, k_theta_motor, act)
        ck = (id(bm), k_theta_motor, tuple(sorted(act.items())))
        val = cond_cache.get(ck)
        if val is None:
            val = _condense_small_drum_1d_beam(bm, k_theta_motor, act)
            cond_cache[ck] = val
        return val

    def _cond_saddle(bm: dict):
        if cond_cache is None:
            return _condense_pinned_saddle(bm)
        ck = (id(bm), "pinned_saddle")
        val = cond_cache.get(ck)
        if val is None:
            val = _condense_pinned_saddle(bm)
            cond_cache[ck] = val
        return val

    def _unloaded_pinned_data(bm: dict):
        # Exact analytical rigid-body chord solution for an unloaded pinned-pinned 2-body beam (k_theta == 0,
        # f_neg == f_pos == 0): w_1(z) = w_2(z) = q_P + ((z - z0) / (z_brg - z0)) * (q_L - q_P),
        # identically zero interface force (k_c = 0) and identically zero bore gap closure (dw == 0.0).
        ndof = bm["ndof"]
        b_d = [bm["dof_L"], bm["dof_P"], ndof]
        i_d = [i for i in range(ndof) if i not in (bm["dof_L"], bm["dof_P"])]
        z0 = float(bm["z1"][0])
        z_brg = float(bm["z2"][-1])
        span = z_brg - z0
        k_inv = np.zeros((len(i_d), 3), dtype=float)
        # Note convention u_i = u_i0 - k_inv @ q_b, where q_b = [q_L, q_P, theta_P]:
        for idx_i, dof in enumerate(i_d):
            if dof < 2 * bm["n1"]:
                if dof % 2 == 0:
                    t = (float(bm["z1"][dof // 2]) - z0) / span
                    k_inv[idx_i, 0] = -t
                    k_inv[idx_i, 1] = -(1.0 - t)
                else:
                    k_inv[idx_i, 0] = -1.0 / span
                    k_inv[idx_i, 1] = +1.0 / span
            else:
                d2 = dof - 2 * bm["n1"]
                if d2 % 2 == 0:
                    t = (float(bm["z2"][d2 // 2]) - z0) / span
                    k_inv[idx_i, 0] = -t
                    k_inv[idx_i, 1] = -(1.0 - t)
                else:
                    k_inv[idx_i, 0] = -1.0 / span
                    k_inv[idx_i, 1] = +1.0 / span
        return (
            bm,
            np.zeros((3, 3), dtype=float),
            k_inv,
            b_d,
            i_d,
            np.zeros(len(i_d), dtype=float),
            np.zeros((3, len(i_d)), dtype=float),
            np.zeros(3, dtype=float),
        )

    is_unloaded_pinned = [
        (k_theta_motor == 0.0 and abs(loads_4[k][0]) <= 1e-12 and abs(loads_4[k][1]) <= 1e-12)
        for k in range(4)
    ]

    # For pinned beams (k_theta_motor == 0.0), precompute exact rigid-scissor generalized load f_null_k = phi_k @ f_i:
    f_null_by_beam = [0.0, 0.0, 0.0, 0.0]
    saddle_by_beam: list[tuple | None] = [None, None, None, None]
    if k_theta_motor == 0.0:
        for k in range(4):
            if is_unloaded_pinned[k]:
                continue
            bm = bms[k]
            sd = _cond_saddle(bm)
            saddle_by_beam[k] = sd
            i_d, phi = sd[5], sd[6]
            f_null_by_beam[k] = (
                loads_4[k][0] * float(phi[i_d.index(2 * bm["n1"] + 2 * bm["i_neg"])])
                + loads_4[k][1] * float(phi[i_d.index(2 * bm["n1"] + 2 * bm["i_pos"])])
            )

    def _pinned_seed_contact(k: int) -> dict[tuple[int, int], float]:
        sd = saddle_by_beam[k]
        assert sd is not None
        dw_phi = sd[7]
        bm = bms[k]
        f_n = f_null_by_beam[k]
        if abs(f_n) <= 1e-12:
            return {}
        # NEON-R12-1: Exact analytical first-contact wall under asymmetric/symmetric (g_lo, g_hi)
        # (d0 = 0 baseline) in the forced scissor direction sign(f_n), tie-breaking by max |dw_phi|:
        cands: list[tuple[float, int, float]] = []
        for j, dwp in enumerate(dw_phi):
            if abs(dwp) <= 1e-12:
                continue
            bnd = (g_hi if dwp > 0.0 else g_lo) if f_n > 0.0 else (g_lo if dwp > 0.0 else g_hi)
            cands.append((bnd / dwp, j, bnd))
        if f_n > 0.0:
            a_lim = min(t[0] for t in cands)
            _a, j_sel, bnd_sel = max(
                (t for t in cands if t[0] <= a_lim + 1e-12 * max(1.0, abs(a_lim))),
                key=lambda t: abs(dw_phi[t[1]]),
            )
        else:
            a_lim = max(t[0] for t in cands)
            _a, j_sel, bnd_sel = max(
                (t for t in cands if t[0] >= a_lim - 1e-12 * max(1.0, abs(a_lim))),
                key=lambda t: abs(dw_phi[t[1]]),
            )
        return {bm["overlap"][j_sel]: bnd_sel}

    k_cont_nom = 1e6
    kkt_tol_by_beam: list[float] = []
    for k in range(4):
        if is_unloaded_pinned[k]:
            kkt_tol_by_beam.append(1e-11)
            continue
        if k_theta_motor == 0.0 and abs(f_null_by_beam[k]) > 1e-12:
            sd_k = saddle_by_beam[k]
            assert sd_k is not None
            max_dwp = max(1e-12, float(np.max(np.abs(sd_k[7]))))
            f_ref_k = abs(f_null_by_beam[k]) / max_dwp
        else:
            f_ref_k = max(abs(loads_4[k][0]), abs(loads_4[k][1]))
        if f_ref_k > 0.0:
            kkt_tol_by_beam.append(min(1e-11, max(1e-14, 1e-4 * f_ref_k / k_cont_nom)))
        else:
            kkt_tol_by_beam.append(1e-11)

    def _pinned_guard_ok(actives_in: list[dict[tuple[int, int], float]]) -> bool:
        if k_theta_motor != 0.0:
            return True
        return all(
            is_unloaded_pinned[k] or bool(actives_in[k]) or abs(f_null_by_beam[k]) <= 1e-12
            for k in range(4)
        )

    def _solve_step(
        actives_in: list[dict[tuple[int, int], float]],
        alpha_pin: dict[int, float] | None = None,
    ):
        k_sys = k_3d.copy()
        rhs_sys = rhs_ext.copy()
        c_data_loc = []
        for k in range(4):
            bm = bms[k]
            if is_unloaded_pinned[k]:
                c_data_loc.append(_unloaded_pinned_data(bm))
                continue
            f_neg, f_pos = loads_4[k]
            if k_theta_motor == 0.0 and not actives_in[k]:
                # Exact zero-artificial-spring saddle-point solve for empty-active pinned beams:
                sd = saddle_by_beam[k]
                assert sd is not None
                k_c, s_mat, k_bi, k_inv, b_d, i_d, phi, _dw_phi = sd
                k_sys[3 * k:3 * k + 3, 3 * k:3 * k + 3] += k_c
                f_i = np.zeros(len(i_d) + 1, dtype=float)
                f_i[i_d.index(2 * bm["n1"] + 2 * bm["i_neg"])] += f_neg
                f_i[i_d.index(2 * bm["n1"] + 2 * bm["i_pos"])] += f_pos
                u_i0 = _solve_beam_kii(s_mat, f_i)[:len(i_d)]
                if alpha_pin is not None and k in alpha_pin:
                    u_i0 = u_i0 + alpha_pin[k] * phi
                r_b = np.zeros(3, dtype=float)
                rhs_sys[3 * k:3 * k + 3] += r_b - k_inv.T @ f_i[:len(i_d)]
                c_data_loc.append((bm, k_c, k_inv, b_d, i_d, u_i0, k_bi, r_b))
                continue
            k_c, k_ii, k_bi, k_inv, b_d, i_d, r_b, r_i = _cond(bm, actives_in[k])
            k_sys[3 * k:3 * k + 3, 3 * k:3 * k + 3] += k_c
            f_i = r_i.copy()
            f_i[i_d.index(2 * bm["n1"] + 2 * bm["i_neg"])] += f_neg
            f_i[i_d.index(2 * bm["n1"] + 2 * bm["i_pos"])] += f_pos
            u_i0 = _solve_beam_kii(k_ii, f_i)
            rhs_sys[3 * k:3 * k + 3] += r_b - k_inv.T @ f_i
            c_data_loc.append((bm, k_c, k_inv, b_d, i_d, u_i0, k_bi, r_b))
        q_loc = np.linalg.solve(k_sys, rhs_sys)
        # NEON-R13-1: Center any free (empty-active, zero-scissor-load) pinned beam strictly inside its
        # open bore clearance [g_lo, g_hi] via its zero-energy rigid-scissor mode phi (k_bi @ phi == 0,
        # so q_loc and interface reactions are strictly invariant).
        if k_theta_motor == 0.0:
            for k in range(4):
                if is_unloaded_pinned[k] or actives_in[k] or abs(f_null_by_beam[k]) > 1e-12:
                    continue
                sd = saddle_by_beam[k]
                assert sd is not None
                bm_k, k_c_k, k_inv_k, b_d_k, i_d_k, u_i0_k, k_bi_k, r_b_k = c_data_loc[k]
                phi_k, dw_phi_k = sd[6], sd[7]
                q_b = q_loc[3 * k:3 * k + 3]
                u_i_k = u_i0_k - k_inv_k @ q_b
                uf = np.zeros(bm_k["ndof"] + 1)
                for idx_b, dof in enumerate(b_d_k):
                    uf[dof] = q_b[idx_b]
                for idx_i, dof in enumerate(i_d_k):
                    uf[dof] = u_i_k[idx_i]
                hi_c: list[float] = []
                lo_c: list[float] = []
                for idx_o, (i1, i2) in enumerate(bm_k["overlap"]):
                    dwp = float(dw_phi_k[idx_o])
                    if abs(dwp) <= 1e-12:
                        continue
                    dw_cur = float(uf[2 * bm_k["n1"] + 2 * i2] - uf[2 * i1])
                    if dwp > 0.0:
                        hi_c.append((g_hi - dw_cur) / dwp)
                        lo_c.append((g_lo - dw_cur) / dwp)
                    else:
                        hi_c.append((g_lo - dw_cur) / dwp)
                        lo_c.append((g_hi - dw_cur) / dwp)
                if hi_c and lo_c:
                    d_alpha = 0.5 * (max(lo_c) + min(hi_c))
                    c_data_loc[k] = (bm_k, k_c_k, k_inv_k, b_d_k, i_d_k, u_i0_k + d_alpha * phi_k, k_bi_k, r_b_k)
        return q_loc, c_data_loc

    def _check_kkt(q_loc: np.ndarray, c_data_loc: list[tuple], actives_in: list[dict[tuple[int, int], float]]):
        changed = False
        max_viol = 0.0
        scissor_eq_ok = True
        nxt_all = []
        for k in range(4):
            if is_unloaded_pinned[k]:
                nxt_all.append({})
                continue
            bm, _kc, k_inv, b_d, i_d, u_i0, _kbi, _rb = c_data_loc[k]
            q_b = q_loc[3 * k:3 * k + 3]
            u_i = u_i0 - k_inv @ q_b
            u_full = np.zeros(bm["ndof"] + 1)
            for idx_b, dof in enumerate(b_d):
                u_full[dof] = q_b[idx_b]
            for idx_i, dof in enumerate(i_d):
                u_full[dof] = u_i[idx_i]
            act = actives_in[k]
            tol_k = kkt_tol_by_beam[k]
            nxt: dict[tuple[int, int], float] = {}
            lam_phi_k = 0.0
            dw_phi_k = saddle_by_beam[k][7] if (k_theta_motor == 0.0 and saddle_by_beam[k] is not None) else None
            for idx_o, (i1, i2) in enumerate(bm["overlap"]):
                dw = float(u_full[2 * bm["n1"] + 2 * i2] - u_full[2 * i1])
                if dw_phi_k is not None:
                    lam_c = k_cont_nom * (max(0.0, dw - g_hi) - max(0.0, g_lo - dw))
                    lam_phi_k += lam_c * float(dw_phi_k[idx_o])
                if (i1, i2) in act:
                    bo = act[(i1, i2)]
                    if bo == g_hi:
                        viol = max(0.0, g_hi - dw)
                        if dw >= g_hi - tol_k:
                            nxt[(i1, i2)] = bo
                    else:
                        viol = max(0.0, dw - g_lo)
                        if dw <= g_lo + tol_k:
                            nxt[(i1, i2)] = bo
                else:
                    viol = max(0.0, dw - g_hi, g_lo - dw)
                    if dw > g_hi + tol_k:
                        nxt[(i1, i2)] = g_hi
                    elif dw < g_lo - tol_k:
                        nxt[(i1, i2)] = g_lo
                if viol > max_viol:
                    max_viol = viol
            if dw_phi_k is not None:
                fn_k = f_null_by_beam[k]
                if abs(lam_phi_k - fn_k) > max(1e-12, 1e-4 * abs(fn_k)):
                    scissor_eq_ok = False
            if nxt != act:
                changed = True
            nxt_all.append(nxt)
        return nxt_all, changed, max_viol, scissor_eq_ok

    if gap_mm == 0.0:
        actives = [{} if is_unloaded_pinned[k] else {pair: 0.0 for pair in bm["overlap"]} for k, bm in enumerate(bms)]
        q, c_data = _solve_step(actives)
        return q, c_data, True, 0.0

    # For pinned beams with non-zero scissor generalized load, seed PDAS directly on the physically forced extreme
    # overlap station so zero artificial hinge spring is ever needed or introduced:
    actives: list[dict[tuple[int, int], float]] = [
        _pinned_seed_contact(k) if (k_theta_motor == 0.0 and not is_unloaded_pinned[k]) else {}
        for k in range(4)
    ]
    q = np.zeros(12)
    c_data: list[tuple] = []
    converged = False
    max_viol = math.inf

    if not force_bounded_qp:
        seen: set = set()
        for _it in range(50):
            q, c_data = _solve_step(actives)
            nxt_all, changed, max_viol, scissor_eq_ok = _check_kkt(q, c_data, actives)
            if not changed and max_viol <= 1e-9 and scissor_eq_ok and _pinned_guard_ok(actives):
                converged = True
                break
            if k_theta_motor == 0.0 and any(
                not is_unloaded_pinned[k] and not nxt_all[k] and abs(f_null_by_beam[k]) > 1e-12
                for k in range(4)
            ):
                break
            key = tuple(tuple(sorted((p[0], p[1], round(v, 9)) for p, v in a.items())) for a in nxt_all)
            if key in seen:
                break
            seen.add(key)
            actives = nxt_all

    if not converged:
        # Deterministic condensed-contact L-BFGS-B bounded-variable strictly-convex QP fallback
        # (OPUS-R9-3 / CARBON-R10-1 / NEON-R10-4 / OPUS-R10-6):
        # minimizes 0.5 * (u - v)^T A_c (u - v) - d0^T (u - v) + g_hi * sum(u) - g_lo * sum(v)
        # subject to u >= 0, v >= 0 (and exact rigid-scissor equilibrium B^T (u - v) = f_null via
        # augmented Lagrangian for pinned k_theta_motor == 0.0 beams — ZERO artificial rotational spring)
        # on the strictly-SPD contact compliance matrix A_c = C K_free^{-1} C^T + (1 / k_cont) I,
        # then extracts the exact active set & runs KKT polish.
        from scipy.optimize import minimize

        k_cont = 1e6
        k_sys0 = k_3d.copy()
        base_cond = []
        for k in range(4):
            bm = bms[k]
            if is_unloaded_pinned[k]:
                base_cond.append(None)
                continue
            if k_theta_motor == 0.0:
                sd = saddle_by_beam[k]
                assert sd is not None
                k_c, s_mat, k_bi, k_inv, b_d, i_d, _phi, _dw_phi = sd
                k_sys0[3 * k:3 * k + 3, 3 * k:3 * k + 3] += k_c
                base_cond.append((bm, k_c, s_mat, k_bi, k_inv, b_d, i_d, np.zeros(3), np.zeros(len(i_d)), True))
            else:
                k_c, k_ii, k_bi, k_inv, b_d, i_d, r_b, r_i = _cond(bm, {})
                k_sys0[3 * k:3 * k + 3, 3 * k:3 * k + 3] += k_c
                base_cond.append((bm, k_c, k_ii, k_bi, k_inv, b_d, i_d, r_b, r_i, False))
        pairs = [
            (k, i1, i2) for k, bm in enumerate(bms)
            if not is_unloaded_pinned[k]
            for (i1, i2) in bm["overlap"]
        ]
        m_c = len(pairs)
        if m_c == 0:
            q, c_data = _solve_step([{} for _ in bms])
            return q, c_data, True, 0.0

        def _dw_from_state(q_v: np.ndarray, ui0_v: list[np.ndarray | None]) -> np.ndarray:
            out_dw = np.empty(m_c, dtype=float)
            u_fulls: list[np.ndarray | None] = []
            for k in range(4):
                if base_cond[k] is None:
                    u_fulls.append(None)
                    continue
                bm, _kc, _mat, _kbi, k_inv, b_d, i_d, _rb, _ri, _is_sd = base_cond[k]
                q_b = q_v[3 * k:3 * k + 3]
                u_i = ui0_v[k] - k_inv @ q_b
                uf = np.zeros(bm["ndof"] + 1)
                for idx_b, dof in enumerate(b_d):
                    uf[dof] = q_b[idx_b]
                for idx_i, dof in enumerate(i_d):
                    uf[dof] = u_i[idx_i]
                u_fulls.append(uf)
            for j, (k, i1, i2) in enumerate(pairs):
                bm = bms[k]
                uf = u_fulls[k]
                assert uf is not None
                out_dw[j] = float(uf[2 * bm["n1"] + 2 * i2] - uf[2 * i1])
            return out_dw

        # Pre-factor base beam operators & symmetrized k_sys0 so G = C K^{-1} C^T is symmetric and accurate to ~1e-15
        # across clamped (Cholesky), finite k_theta > 0 (decoupled scissor saddle solve), and pinned beams (OPUS-R15-5):
        k_sys0_sym = 0.5 * (k_sys0 + k_sys0.T)
        try:
            from scipy.linalg import cho_factor as _cho_f, cho_solve as _cho_s
            _k_sys0_cho = _cho_f(k_sys0_sym)
        except np.linalg.LinAlgError:
            _k_sys0_cho = None

        def _solve_ksys0(rhs_v: np.ndarray) -> np.ndarray:
            if _k_sys0_cho is not None:
                return _cho_s(_k_sys0_cho, rhs_v)
            return np.linalg.solve(k_sys0_sym, rhs_v)

        beam_base_solvers: list[tuple | None] = []
        for k in range(4):
            if base_cond[k] is None:
                beam_base_solvers.append(None)
                continue
            bm, _kc, mat_k, _kbi, _kinv, _bd, i_d, _rb, _ri, is_sd = base_cond[k]
            if is_sd:
                beam_base_solvers.append(("sd", _factor_beam_kii(mat_k, prefer_cholesky=False)))
            elif k_theta_motor is not None and k_theta_motor > 0.0:
                sd_k = _cond_saddle(bm)
                beam_base_solvers.append((
                    "kth",
                    _factor_beam_kii(sd_k[1], prefer_cholesky=False),
                    sd_k[6],
                    i_d.index(bm["dof_th"]),
                ))
            else:
                beam_base_solvers.append(("spd", _factor_beam_kii(mat_k, prefer_cholesky=True)))

        def _solve_base_beam(k_idx: int, f_i_v: np.ndarray) -> np.ndarray:
            bs = beam_base_solvers[k_idx]
            assert bs is not None
            if bs[0] == "sd":
                return _apply_beam_kii_factor(bs[1], np.append(f_i_v, 0.0))[:len(f_i_v)]
            if bs[0] == "kth":
                assert k_theta_motor is not None
                return _solve_uncontacted_ktheta_beam(bs[1], bs[2], bs[3], k_theta_motor, f_i_v)
            return _apply_beam_kii_factor(bs[1], f_i_v)

        # Unconstrained (or nullspace-orthogonal for pinned) external displacement d0:
        rhs0 = rhs_ext.copy()
        ui0_ext: list[np.ndarray | None] = []
        for k in range(4):
            if base_cond[k] is None:
                ui0_ext.append(None)
                continue
            bm, _kc, _mat_k, _kbi, k_inv, _bd, i_d, r_b, r_i, _is_sd = base_cond[k]
            f_i = r_i.copy()
            f_i[i_d.index(2 * bm["n1"] + 2 * bm["i_neg"])] += loads_4[k][0]
            f_i[i_d.index(2 * bm["n1"] + 2 * bm["i_pos"])] += loads_4[k][1]
            ui0 = _solve_base_beam(k, f_i)
            rhs0[3 * k:3 * k + 3] += r_b - k_inv.T @ f_i
            ui0_ext.append(ui0)
        q0 = _solve_ksys0(rhs0)
        d0 = _dw_from_state(q0, ui0_ext)

        # Condensed contact compliance matrix G = C K_free^{-1} C^T (or G_perp on phi^perp for pinned beams),
        # retaining exact unit contact responses (q_u_all, ui0_u_all, rb_u_all) for zero-conditioning dual completion:
        g_mat = np.zeros((m_c, m_c), dtype=float)
        q_u_all = np.zeros((12, m_c), dtype=float)
        ui0_u_all: list[np.ndarray | None] = [
            None if base_cond[k] is None else np.zeros((len(base_cond[k][6]), m_c), dtype=float)
            for k in range(4)
        ]
        rb_u_all = np.zeros((12, m_c), dtype=float)
        for j, (kj, i1j, i2j) in enumerate(pairs):
            rhs_u = np.zeros(12)
            ui0_u: list[np.ndarray | None] = [
                None if base_cond[k] is None else np.zeros(len(base_cond[k][6]))
                for k in range(4)
            ]
            bm, _kc, _mat_k, _kbi, k_inv, b_d, i_d, _rb, _ri, _is_sd = base_cond[kj]
            f_i = np.zeros(len(i_d))
            d1_dof, d2_dof = 2 * i1j, 2 * bm["n1"] + 2 * i2j
            if d1_dof in i_d:
                f_i[i_d.index(d1_dof)] += 1.0
            else:
                idx_b1 = b_d.index(d1_dof)
                rhs_u[3 * kj + idx_b1] += 1.0
                rb_u_all[3 * kj + idx_b1, j] += 1.0
            if d2_dof in i_d:
                f_i[i_d.index(d2_dof)] -= 1.0
            else:
                idx_b2 = b_d.index(d2_dof)
                rhs_u[3 * kj + idx_b2] -= 1.0
                rb_u_all[3 * kj + idx_b2, j] -= 1.0
            ui0 = _solve_base_beam(kj, f_i)
            ui0_u[kj] = ui0
            ui0_u_kj = ui0_u_all[kj]
            assert ui0_u_kj is not None
            ui0_u_kj[:, j] = ui0
            rhs_u[3 * kj:3 * kj + 3] -= k_inv.T @ f_i
            q_u = _solve_ksys0(rhs_u)
            q_u_all[:, j] = q_u
            g_mat[:, j] = -_dw_from_state(q_u, ui0_u)

        g_sym = 0.5 * (g_mat + g_mat.T)
        a_c = g_sym + (1.0 / k_cont) * np.eye(m_c)
        scale_a = float(np.max(np.diag(a_c)))
        a_s = a_c / scale_a
        d0_s = d0 / scale_a
        ghi_s, glo_s = g_hi / scale_a, g_lo / scale_a

        pin_beams = [k for k in range(4) if k_theta_motor == 0.0 and not is_unloaded_pinned[k]]
        alpha_pin_map: dict[int, float] = {}
        if not pin_beams:
            def _qp_obj(z_vec: np.ndarray) -> tuple[float, np.ndarray]:
                u_v = z_vec[:m_c]
                v_v = z_vec[m_c:]
                lam_v = u_v - v_v
                al = a_s @ lam_v
                val = 0.5 * float(lam_v @ al) - float(d0_s @ lam_v) + ghi_s * float(u_v.sum()) - glo_s * float(v_v.sum())
                w_g = al - d0_s
                grad = np.concatenate([w_g + ghi_s, -w_g - glo_s])
                return val, grad

            res_qp = minimize(
                _qp_obj, np.zeros(2 * m_c), method="L-BFGS-B", jac=True,
                bounds=[(0.0, None)] * (2 * m_c),
                options={"ftol": 0.0, "gtol": 1e-14, "maxiter": 2000},
            )
            lam = res_qp.x[:m_c] - res_qp.x[m_c:]
        else:
            # Exact augmented-Lagrangian L-BFGS-B bounded QP enforcing B^T lam = f_null (zero artificial spring):
            n_pin = len(pin_beams)
            b_mat = np.zeros((m_c, n_pin), dtype=float)
            f_null_vec = np.zeros(n_pin, dtype=float)
            beam_pair_idx: list[list[int]] = [[] for _ in range(n_pin)]
            for p_idx, pk in enumerate(pin_beams):
                sd = saddle_by_beam[pk]
                assert sd is not None
                dw_phi = sd[7]
                ov_map = {pair: idx_o for idx_o, pair in enumerate(bms[pk]["overlap"])}
                for j, (kj, i1j, i2j) in enumerate(pairs):
                    if kj == pk:
                        b_mat[j, p_idx] = dw_phi[ov_map[(i1j, i2j)]]
                        beam_pair_idx[p_idx].append(j)
                f_null_vec[p_idx] = f_null_by_beam[pk]
            b_norms = np.linalg.norm(b_mat, axis=0)
            b_s = b_mat / b_norms[None, :]
            fn_s = f_null_vec / b_norms
            # NEON-R11-2 / CARBON-R11-1: Warm-start each pinned beam's rigid-scissor multiplier alpha_s
            # and initial contact force z_cur at the exact analytical first-wall-contact threshold
            # (zero deadzone, exact initial B^T lam == f_null), so light and near-hyperplane pinned
            # loads (0 < |f_null| <= 1e-5 N) converge cleanly without floating mid-gap.
            alpha_s = np.zeros(n_pin, dtype=float)
            z_cur = np.zeros(2 * m_c, dtype=float)
            seed_contact: dict[int, tuple[int, float]] = {}
            for p_idx, pk in enumerate(pin_beams):
                hi_cand: list[tuple[float, int, float]] = []
                lo_cand: list[tuple[float, int, float]] = []
                for j in beam_pair_idx[p_idx]:
                    bs = b_s[j, p_idx]
                    if abs(bs) <= 1e-12:
                        continue
                    if bs > 0.0:
                        hi_cand.append(((ghi_s - d0_s[j]) / bs, j, g_hi))
                        lo_cand.append(((glo_s - d0_s[j]) / bs, j, g_lo))
                    else:
                        hi_cand.append(((glo_s - d0_s[j]) / bs, j, g_lo))
                        lo_cand.append(((ghi_s - d0_s[j]) / bs, j, g_hi))
                if not hi_cand or not lo_cand:
                    alpha_s[p_idx] = 0.0
                    continue
                a_hi_min = min(t[0] for t in hi_cand)
                a_lo_max = max(t[0] for t in lo_cand)
                _a_hi_sel, j_hi, bnd_hi = max(
                    (t for t in hi_cand if t[0] <= a_hi_min + 1e-8 * max(1.0, abs(a_hi_min))),
                    key=lambda t: abs(b_s[t[1], p_idx]),
                )
                _a_lo_sel, j_lo, bnd_lo = max(
                    (t for t in lo_cand if t[0] >= a_lo_max - 1e-8 * max(1.0, abs(a_lo_max))),
                    key=lambda t: abs(b_s[t[1], p_idx]),
                )
                fn_p = f_null_vec[p_idx]
                if fn_p > 1e-12:
                    alpha_s[p_idx] = a_hi_min
                    seed_contact[pk] = (j_hi, bnd_hi)
                    lam_0 = fn_p / b_mat[j_hi, p_idx]
                    if lam_0 >= 0.0:
                        z_cur[j_hi] = lam_0
                    else:
                        z_cur[m_c + j_hi] = -lam_0
                elif fn_p < -1e-12:
                    alpha_s[p_idx] = a_lo_max
                    seed_contact[pk] = (j_lo, bnd_lo)
                    lam_0 = fn_p / b_mat[j_lo, p_idx]
                    if lam_0 >= 0.0:
                        z_cur[j_lo] = lam_0
                    else:
                        z_cur[m_c + j_lo] = -lam_0
                else:
                    alpha_s[p_idx] = 0.5 * (a_lo_max + a_hi_min)
            lam_init = z_cur[:m_c] - z_cur[m_c:]
            al_init = a_s @ lam_init
            for p_idx, pk in enumerate(pin_beams):
                if pk in seed_contact:
                    j_sd, _bnd_sd = seed_contact[pk]
                    alpha_s[p_idx] += al_init[j_sd] / b_s[j_sd, p_idx]

            # Per-beam equilibrium tolerances & per-beam penalties aligned with _pinned_guard_ok:
            per_beam_tol = np.array([
                min(1e-11 * max(1.0, abs(fn_p)), 1e-2 * abs(fn_p)) if abs(fn_p) > 1e-12 else 1e-12
                for fn_p in f_null_vec
            ], dtype=float)
            rho_vec = np.full(n_pin, 10.0, dtype=float)
            prev_eq = np.full(n_pin, math.inf, dtype=float)
            lam = lam_init.copy()
            for _al in range(35):
                def _al_obj(z_vec: np.ndarray, _a_s=alpha_s, _rv=rho_vec) -> tuple[float, np.ndarray]:
                    u_v = z_vec[:m_c]
                    v_v = z_vec[m_c:]
                    lam_v = u_v - v_v
                    al = a_s @ lam_v
                    r_eq = b_s.T @ lam_v - fn_s
                    val = (
                        0.5 * float(lam_v @ al)
                        - float(d0_s @ lam_v)
                        + ghi_s * float(u_v.sum())
                        - glo_s * float(v_v.sum())
                        - float(_a_s @ r_eq)
                        + 0.5 * float(np.dot(_rv, r_eq * r_eq))
                    )
                    w_g = al - d0_s + b_s @ (_rv * r_eq - _a_s)
                    grad = np.concatenate([w_g + ghi_s, -w_g - glo_s])
                    return val, grad

                res_qp = minimize(
                    _al_obj, z_cur, method="L-BFGS-B", jac=True,
                    bounds=[(0.0, None)] * (2 * m_c),
                    options={"ftol": 0.0, "gtol": 1e-14, "maxiter": 2000},
                )
                z_cur = res_qp.x
                lam = z_cur[:m_c] - z_cur[m_c:]
                r_eq_s = b_s.T @ lam - fn_s
                alpha_s = alpha_s - rho_vec * r_eq_s
                eq_vec = np.abs(b_mat.T @ lam - f_null_vec)
                if np.all(eq_vec <= per_beam_tol):
                    break
                slow = (eq_vec > per_beam_tol) & (eq_vec > 0.25 * prev_eq)
                rho_vec = np.where(slow, np.minimum(rho_vec * 10.0, 1e12), rho_vec)
                prev_eq = eq_vec
            alpha_phys = (scale_a * alpha_s) / b_norms
            for p_idx, pk in enumerate(pin_beams):
                alpha_pin_map[pk] = float(alpha_phys[p_idx])

        actives = [{} for _ in bms]
        for j, (k, i1, i2) in enumerate(pairs):
            if k_theta_motor == 0.0 and abs(f_null_by_beam[k]) > 1e-12:
                sd_k = saddle_by_beam[k]
                assert sd_k is not None
                lam_tol = min(1e-12, 1e-3 * abs(f_null_by_beam[k]) / max(1.0, float(np.max(np.abs(sd_k[7])))))
            else:
                lam_tol = 1e-12
            if lam[j] > lam_tol:
                actives[k][(i1, i2)] = g_hi
            elif lam[j] < -lam_tol:
                actives[k][(i1, i2)] = g_lo
        if pin_beams:
            for pk in pin_beams:
                if not actives[pk] and abs(f_null_by_beam[pk]) > 1e-12:
                    if pk in seed_contact:
                        j_sd, bnd_sd = seed_contact[pk]
                        _kj, i1s, i2s = pairs[j_sd]
                        actives[pk][(i1s, i2s)] = bnd_sd
                    else:
                        actives[pk] = _pinned_seed_contact(pk)

        # Final exact coupled linear solve + cycle-guarded KKT polish using exact seed_contact (NEON-R12-1):
        seen_pol: set = set()
        best_pol: tuple[float, np.ndarray, list[tuple], bool] | None = None
        for _pol in range(15):
            q_p, c_data_p = _solve_step(actives, alpha_pin=alpha_pin_map)
            nxt_all, changed, viol_p, scissor_eq_p = _check_kkt(q_p, c_data_p, actives)
            guard_p = _pinned_guard_ok(actives) and scissor_eq_p
            if guard_p and (best_pol is None or viol_p < best_pol[0]):
                best_pol = (viol_p, q_p, c_data_p, not changed)
            if not changed and viol_p <= 1e-9 and guard_p:
                q, c_data, max_viol, converged = q_p, c_data_p, viol_p, True
                break
            if pin_beams:
                for pk in pin_beams:
                    if not nxt_all[pk] and abs(f_null_by_beam[pk]) > 1e-12:
                        if pk in seed_contact:
                            j_sd, bnd_sd = seed_contact[pk]
                            _kj, i1s, i2s = pairs[j_sd]
                            nxt_all[pk] = {(i1s, i2s): bnd_sd}
                        else:
                            nxt_all[pk] = _pinned_seed_contact(pk)
            pol_key = tuple(tuple(sorted((p[0], p[1], round(v, 9)) for p, v in a.items())) for a in nxt_all)
            if pol_key in seen_pol:
                break
            seen_pol.add(pol_key)
            actives = nxt_all

        if not converged:
            # NEON-R12-1 / NEON-R13-1 / NEON-R13-2: Guaranteed finitely-terminating strictly-convex Dual Active-Set QP
            # completion directly on the well-conditioned SPD compliance matrix A_c with exact equality constraints
            # B^T lam = f_null, centered free_pins, clean best_dual restoration on cycle exit, and exact saddle-point
            # primal reconstruction (q, c_data):
            n_pin_d = len(pin_beams)
            if n_pin_d > 0:
                b_mat_d = b_mat
                fn_vec_d = f_null_vec
                b_idx_d = beam_pair_idx
            else:
                b_mat_d = np.zeros((m_c, 0), dtype=float)
                fn_vec_d = np.zeros(0, dtype=float)
                b_idx_d = []

            lam_d, alpha_d, w_sign, dual_conv, _worst_v = _solve_dual_active_set_qp(
                a_c, g_sym, d0, b_mat_d, fn_vec_d, b_idx_d, pairs,
                pin_beams, g_lo, g_hi, gap_mm,
            )
            # Exact saddle-point primal reconstruction (q_d, c_data_d) directly from (lam_d, alpha_d),
            # with exact 1D scalar alignment of alpha_d[p] against primal dw (both active pinned beams and
            # free_pins centered strictly inside their primal open clearance; NEON-R13-1):
            q_d = q0 + q_u_all @ lam_d
            ui0_base_d: list[np.ndarray | None] = [
                None if is_unloaded_pinned[k] else (ui0_ext[k] + ui0_u_all[k] @ lam_d)  # type: ignore[operator]
                for k in range(4)
            ]
            if n_pin_d > 0:
                dw_base_d = _dw_from_state(q_d, ui0_base_d)
                ui0_tmp: list[np.ndarray | None] = [
                    None if is_unloaded_pinned[k] else (
                        ui0_base_d[k] + (alpha_d[pin_beams.index(k)] * saddle_by_beam[k][6] if k in pin_beams else 0.0)  # type: ignore[index,operator]
                    )
                    for k in range(4)
                ]
                dw_pre = _dw_from_state(q_d, ui0_tmp)
                alpha_d = _align_primal_pinned_alphas(
                    alpha_d, w_sign, lam_d, b_idx_d, b_mat_d, dw_base_d, dw_pre, g_lo, g_hi, k_cont,
                )
            alpha_d_map = {pin_beams[p]: float(alpha_d[p]) for p in range(n_pin_d)}
            c_data_d: list[tuple] = []
            for k in range(4):
                if is_unloaded_pinned[k]:
                    c_data_d.append(_unloaded_pinned_data(bms[k]))
                    continue
                bc_k = base_cond[k]
                assert bc_k is not None
                bm, k_c, _mat, k_bi, k_inv, b_d, i_d, r_b0, _ri, is_sd = bc_k
                ui0_k = ui0_base_d[k]
                assert ui0_k is not None
                if is_sd:
                    sd_k = saddle_by_beam[k]
                    assert sd_k is not None
                    ui0_k = ui0_k + alpha_d_map[k] * sd_k[6]
                rb_k = r_b0 + rb_u_all[3 * k:3 * k + 3] @ lam_d
                c_data_d.append((bm, k_c, k_inv, b_d, i_d, ui0_k, k_bi, rb_k))

            # Measure exact primal gap/complementarity violation on reconstructed (q_d, c_data_d):
            dw_primal = _dw_from_state(q_d, [None if is_unloaded_pinned[k] else c_data_d[k][5] for k in range(4)])
            viol_d = 0.0
            for jj in range(m_c):
                if w_sign[jj] > 0:
                    viol_d = max(viol_d, max(0.0, g_hi - float(dw_primal[jj])))
                elif w_sign[jj] < 0:
                    viol_d = max(viol_d, max(0.0, float(dw_primal[jj]) - g_lo))
                else:
                    viol_d = max(viol_d, max(0.0, float(dw_primal[jj]) - g_hi, g_lo - float(dw_primal[jj])))
            eq_d_ok = True
            if n_pin_d > 0:
                eq_res_d = np.abs(b_mat_d.T @ lam_d - fn_vec_d)
                for p in range(n_pin_d):
                    fn_abs = abs(float(fn_vec_d[p]))
                    canc_sc = 1e-12 * float(np.sum(np.abs(b_mat_d[:, p] * lam_d)))
                    if fn_abs > 1e-12:
                        has_sup = any(
                            w_sign[jj] != 0
                            and abs(b_mat_d[jj, p]) > 1e-12
                            and w_sign[jj] * b_mat_d[jj, p] * float(fn_vec_d[p]) > 0.0
                            for jj in b_idx_d[p]
                        )
                        eq_tol_p = max(1e-6 * fn_abs, min(0.1 * fn_abs, 1e-13), canc_sc)
                        if (not has_sup) or float(eq_res_d[p]) > eq_tol_p:
                            eq_d_ok = False
                            break
                    elif float(eq_res_d[p]) > max(1e-12, canc_sc):
                        eq_d_ok = False
                        break
            if dual_conv and viol_d <= 1e-9 and eq_d_ok:
                q, c_data, max_viol, converged = q_d, c_data_d, viol_d, True
            elif best_pol is not None and best_pol[0] < viol_d:
                max_viol, q, c_data, _ = best_pol
            else:
                q, c_data, max_viol = q_d, c_data_d, viol_d

    return q, c_data, converged, max_viol


def _solve_monolithic_carrier_slip(
    k_car: np.ndarray,
    f_t_b: np.ndarray,
    f_t_a: np.ndarray,
    bm_b: dict,
    bm_a: dict,
    k_theta_motor: float | None,
    loads_4: list[tuple[float, float]],
    t_b: float,
    t_a: float,
    gap_mm: float,
    one_sided_sign: float = 0.0,
    cond_cache: dict | None = None,
    force_bounded_qp: bool = False,
) -> tuple[float, float, bool, float]:
    """Exact monolithic 3D-carrier + 4-beam unilateral bore-contact solve for one landing state,
    returning (gap_b_mm, gap_a_mm, converged, max_constraint_violation_mm) at z_out_hi_b = 31.75 mm
    and z_out_hi_a = 13.75 mm (NEON-R8-1 / OPUS-R9-2 / OPUS-R9-3 / CARBON-R10-1 / OPUS-R10-6)."""
    q, c_data, converged, max_viol = _solve_monolithic_4beam_unilateral(
        k_car, t_b * f_t_b + t_a * f_t_a, (bm_b, bm_b, bm_a, bm_a),
        k_theta_motor, loads_4, gap_mm, one_sided_sign=one_sided_sign,
        cond_cache=cond_cache, force_bounded_qp=force_bounded_qp,
    )
    w_ev_b = []
    for k in (0, 1):
        bm, _kc, k_inv, _b_d, i_d, u_i0, _kbi, _rb = c_data[k]
        u_i = u_i0 - k_inv @ q[3 * k:3 * k + 3]
        w_ev_b.append(float(u_i[i_d.index(2 * bm["n1"] + 2 * bm["i_eval"])]))
    w_ev_a = []
    for k in (2, 3):
        bm, _kc, k_inv, _b_d, i_d, u_i0, _kbi, _rb = c_data[k]
        u_i = u_i0 - k_inv @ q[3 * k:3 * k + 3]
        w_ev_a.append(float(u_i[i_d.index(2 * bm["n1"] + 2 * bm["i_eval"])]))
    gap_b = R - math.hypot(R - w_ev_b[0], w_ev_b[1])
    gap_a = R - math.hypot(R - w_ev_a[0], w_ev_a[1])
    return gap_b, gap_a, converged, max_viol


def _solve_carrier_monolithic_og(
    node_xyz: np.ndarray,
    nn: int,
    fr_boss: np.ndarray,
    lu_boss,
    lb_n: np.ndarray,
    wb: np.ndarray,
    la_n: np.ndarray,
    wa: np.ndarray,
    pad_b: np.ndarray,
    pad_a: np.ndarray,
    c_b: tuple[float, float],
    c_a: tuple[float, float],
    e1b: np.ndarray,
    e2b: np.ndarray,
    e1a: np.ndarray,
    e2a: np.ndarray,
    st_b: dict,
    st_a: dict,
    z_brg_b_eff: float,
    z_brg_a_eff: float,
    z_out_hi_b: float,
    ab_labeled: list[tuple[str, np.ndarray]],
    include_stator_torque: bool,
    printed_e_factor: float = 0.75,
) -> dict[str, float]:
    """Exact monolithic Schur-complement 3D-carrier + 4-beam (B1, B2, A1, A2) coupled outer-groove solver
    (NEON-R8-1 / CARBON-R8-3): couples the full 12x12 printed carrier interface compliance (including the 4.0 mm
    PETG motor-plate rotational compliance) directly to the 4 two-body stepped small-drum beams, evaluates
    coupled drum displacement w_drum_B(z = 31.75 mm) directly from beam DOFs, checks exact 3D moment equilibrium
    on the ACTUAL monolithic production interface reactions for BOTH Joint B and Joint A, and sweeps symmetric
    and one-sided bore slip-fit clearance (gap = 0.025 / 0.05 mm)."""
    from cad.build_capstan import motor_bearing_series_kr_n_per_mm, small_drum_core_mid

    th = math.radians(P.CAPSTAN_TANGENT_DEG)
    s_th, c_th = math.sin(th), math.cos(th)
    r_small = P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0
    dy_out = 2.0 * P.ROPE_GROOVE_PITCH

    f_basis = np.zeros((3 * nn, 14))
    idx_map: dict[tuple[str, ...], int] = {}
    ci = 0
    for j_name, l_n, wl, p_n, c_j, e1, e2 in (
        ("B", lb_n, wb, pad_b, c_b, e1b, e2b),
        ("A", la_n, wa, pad_a, c_a, e1a, e2a),
    ):
        rx = node_xyz[p_n, 0] - c_j[0]
        rz = node_xyz[p_n, 2] - c_j[1]
        rx_c, rz_c = rx - rx.mean(), rz - rz.mean()
        wp_n = _centroid_matched_weights(node_xyz[p_n][:, [0, 2]], c_j)
        cov_p = np.array([
            [float(np.dot(rx_c, rx_c)), float(np.dot(rx_c, rz_c))],
            [float(np.dot(rx_c, rz_c)), float(np.dot(rz_c, rz_c))],
        ])
        for d_name, e in (("1", e1), ("2", e2)):
            f_basis[3 * l_n, ci] = e[0] * wl
            f_basis[3 * l_n + 2, ci] = e[1] * wl
            idx_map[(j_name, d_name, "L")] = ci
            ci += 1
            f_basis[3 * p_n, ci] = e[0] * wp_n
            f_basis[3 * p_n + 2, ci] = e[1] * wp_n
            idx_map[(j_name, d_name, "P")] = ci
            ci += 1
            # OPUS-R13-1: Exact 2x2 pad-covariance couple (zero off-axis moment leakage on anisotropic motor pads):
            c_m = np.linalg.solve(cov_p, -e)
            f_basis[3 * p_n + 1, ci] = c_m[0] * rx_c + c_m[1] * rz_c
            idx_map[(j_name, d_name, "M")] = ci
            ci += 1
        if include_stator_torque:
            r2_sum = float((rx_c ** 2 + rz_c ** 2).sum())
            my_unit = -r_small / c_th
            f_basis[3 * p_n, ci] = my_unit * rz_c / r2_sum
            f_basis[3 * p_n + 2, ci] = -my_unit * rx_c / r2_sum
        idx_map[(j_name, "T")] = ci
        ci += 1

    u_basis = np.zeros((3 * nn, 14))
    u_basis[fr_boss] = lu_boss.solve(f_basis[fr_boss])

    cols12 = [idx_map[(j, d, k)] for j in ("B", "A") for d in ("1", "2") for k in ("L", "P", "M")]
    b12 = f_basis[:, cols12]
    u12 = u_basis[:, cols12]
    c_car = (b12.T @ u12) / printed_e_factor
    c_sym_err = float(np.max(np.abs(c_car - c_car.T)))
    k_car = np.linalg.inv(c_car)
    f_t_b = k_car @ ((b12.T @ u_basis[:, idx_map[("B", "T")]]) / printed_e_factor)
    f_t_a = k_car @ ((b12.T @ u_basis[:, idx_map[("A", "T")]]) / printed_e_factor)

    y_pad_b = float(node_xyz[pad_b, 1].mean())
    y_pad_a = float(node_xyz[pad_a, 1].mean())
    z_total_a = P.small_drum_length(0.0)
    z_mid_a = small_drum_core_mid(0.0)
    z_out_hi_a = min(z_total_a - P.SMALL_DRUM_BOSS_L, z_mid_a + 0.5 * P.LARGE_DRUM_RIM_THICK)  # 13.75 mm
    bm_b = _build_small_drum_1d_beam(P.SMALL_DRUM_B_HUB_EXT, y_pad_b - st_b["y_sd0"], z_brg_b_eff, z_eval=z_out_hi_b)
    bm_a = _build_small_drum_1d_beam(0.0, y_pad_a - st_a["y_sd0"], z_brg_a_eff, z_eval=z_out_hi_a)
    tight_b = {pair: 0.0 for pair in bm_b["overlap"]}
    tight_a = {pair: 0.0 for pair in bm_a["overlap"]}

    k_r_ser = motor_bearing_series_kr_n_per_mm()
    s2_half = (P.MOTOR_BEARING_SPACING_MM ** 2) / 2.0
    kth_el20 = 20000.0 * s2_half
    kth_ser = k_r_ser * s2_half
    y_s_b = st_b["y_sd0"] + small_drum_core_mid(P.SMALL_DRUM_B_HUB_EXT) + dy_out
    y_s_a = st_a["y_sd0"] + z_mid_a + dy_out

    res: dict[str, float] = {
        "c_car_sym_err": c_sym_err,
        "motor_plate_k_theta_b1_nmm_per_rad": float(1.0 / c_car[2, 2]),
        "motor_plate_k_theta_a1_nmm_per_rad": float(1.0 / c_car[8, 8]),
    }
    max_eq_res = 0.0
    all_slip_conv = True
    max_slip_viol = 0.0
    cond_cache: dict = {}
    for bc_key, kth in (
        ("coupled_clamped", None),
        ("coupled_elast20k", kth_el20),
        ("coupled_series", kth_ser),
        ("static_pinned", 0.0),
    ):
        kb_c, kb_ii, kb_bi, kb_inv, _bbd, ib_d, _, _ = _condense_small_drum_1d_beam(bm_b, kth, tight_b)
        ka_c, ka_ii, ka_bi, ka_inv, _bad, ia_d, _, _ = _condense_small_drum_1d_beam(bm_a, kth, tight_a)
        k_sys = k_car.copy()
        for blk, k_loc in ((0, kb_c), (3, kb_c), (6, ka_c), (9, ka_c)):
            k_sys[blk:blk + 3, blk:blk + 3] += k_loc

        def _unit_f(bm, k_inv, k_ii, i_d, idx2):
            fi = np.zeros(len(i_d))
            fi[i_d.index(2 * bm["n1"] + 2 * idx2)] = 1.0
            ui0 = np.linalg.solve(k_ii, fi)
            return -(k_inv.T @ fi), ui0

        f_bn, u_bn = _unit_f(bm_b, kb_inv, kb_ii, ib_d, bm_b["i_neg"])
        f_bp, u_bp = _unit_f(bm_b, kb_inv, kb_ii, ib_d, bm_b["i_pos"])
        f_an, u_an = _unit_f(bm_a, ka_inv, ka_ii, ia_d, bm_a["i_neg"])
        f_ap, u_ap = _unit_f(bm_a, ka_inv, ka_ii, ia_d, bm_a["i_pos"])

        r_mat = np.zeros((12, 10))
        r_mat[0:3, 0], r_mat[0:3, 1] = f_bn, f_bp
        r_mat[3:6, 2], r_mat[3:6, 3] = f_bn, f_bp
        r_mat[6:9, 4], r_mat[6:9, 5] = f_an, f_ap
        r_mat[9:12, 6], r_mat[9:12, 7] = f_an, f_ap
        r_mat[:, 8], r_mat[:, 9] = f_t_b, f_t_a
        q_mat = np.linalg.solve(k_sys, r_mat)

        # Exact 3D moment equilibrium check directly on the PRODUCTION monolithic interface reaction vectors
        # for BOTH Joint B (unit B1+/B2+ loads) and Joint A (unit A1+/A2+ loads; CARBON-R8-3 / NEON-R8-1 / OPUS-R13-1):
        for j_name, d_name, f_vec3, c_j, y_pad, y_s, e_vec in (
            ("B", "1", f_bp - kb_c @ q_mat[0:3, 1], c_b, y_pad_b, y_s_b, e1b),
            ("B", "2", f_bp - kb_c @ q_mat[3:6, 3], c_b, y_pad_b, y_s_b, e2b),
            ("A", "1", f_ap - ka_c @ q_mat[6:9, 5], c_a, y_pad_a, y_s_a, e1a),
            ("A", "2", f_ap - ka_c @ q_mat[9:12, 7], c_a, y_pad_a, y_s_a, e2a),
        ):
            f_eq = (
                f_vec3[0] * f_basis[:, idx_map[(j_name, d_name, "L")]]
                + f_vec3[1] * f_basis[:, idx_map[(j_name, d_name, "P")]]
                + f_vec3[2] * f_basis[:, idx_map[(j_name, d_name, "M")]]
            )
            m_app = np.cross(node_xyz - np.array([c_j[0], y_pad, c_j[1]]), f_eq.reshape(-1, 3)).sum(axis=0)
            m_ex = np.cross(np.array([0.0, y_s - y_pad, 0.0]), np.array([e_vec[0], 0.0, e_vec[1]]))
            max_eq_res = max(max_eq_res, float(np.linalg.norm(m_app - m_ex)))

        pos_ev_b = ib_d.index(2 * bm_b["n1"] + 2 * bm_b["i_eval"])
        row_q_b = -kb_inv[pos_ev_b, :]
        w_bn, w_bp = float(u_bn[pos_ev_b]), float(u_bp[pos_ev_b])

        pos_ev_a = ia_d.index(2 * bm_a["n1"] + 2 * bm_a["i_eval"])
        row_q_a = -ka_inv[pos_ev_a, :]
        w_an, w_ap = float(u_an[pos_ev_a]), float(u_ap[pos_ev_a])

        worst_all4_b, worst_apos_b = 0.0, 0.0
        worst_all4_a, worst_apos_a = 0.0, 0.0
        max_r693_b, max_r693_a = 0.0, 0.0
        all4_states: list[tuple[float, float, tuple]] = []
        apos_states: list[tuple[float, float, tuple]] = []
        for hb in (+1, -1):
            for ha in (+1, -1):
                for _ln, w in ab_labeled:
                    b1, b2, a1, a2 = w
                    t1b, t2b = 0.5 * (b1 / s_th + b2 / c_th), 0.5 * (b1 / s_th - b2 / c_th)
                    t1a, t2a = 0.5 * (a1 / s_th + a2 / c_th), 0.5 * (a1 / s_th - a2 / c_th)
                    fb1p, fb1n = (t1b * s_th, t2b * s_th) if hb > 0 else (t2b * s_th, t1b * s_th)
                    fb2p, fb2n = (t1b * c_th, -t2b * c_th) if hb > 0 else (-t2b * c_th, t1b * c_th)
                    fa1p, fa1n = (t1a * s_th, t2a * s_th) if ha > 0 else (t2a * s_th, t1a * s_th)
                    fa2p, fa2n = (t1a * c_th, -t2a * c_th) if ha > 0 else (-t2a * c_th, t1a * c_th)
                    tb_v, ta_v = (t1b - t2b) * c_th, (t1a - t2a) * c_th
                    c10 = np.array([fb1n, fb1p, fb2n, fb2p, fa1n, fa1p, fa2n, fa2p, tb_v, ta_v])
                    q = q_mat @ c10
                    du_b = float(row_q_b @ q[0:3] + fb1n * w_bn + fb1p * w_bp)
                    dv_b = float(row_q_b @ q[3:6] + fb2n * w_bn + fb2p * w_bp)
                    gl_b = R - math.hypot(R - du_b, dv_b)
                    du_a = float(row_q_a @ q[6:9] + fa1n * w_an + fa1p * w_ap)
                    dv_a = float(row_q_a @ q[9:12] + fa2n * w_an + fa2p * w_ap)
                    gl_a = R - math.hypot(R - du_a, dv_a)
                    st_pack = ([(fb1n, fb1p), (fb2n, fb2p), (fa1n, fa1p), (fa2n, fa2p)], tb_v, ta_v)
                    if gl_b > worst_all4_b:
                        worst_all4_b = gl_b
                    if gl_a > worst_all4_a:
                        worst_all4_a = gl_a
                    all4_states.append((gl_b, gl_a, st_pack))
                    if ha == +1:
                        if gl_b > worst_apos_b:
                            worst_apos_b = gl_b
                        if gl_a > worst_apos_a:
                            worst_apos_a = gl_a
                        apos_states.append((gl_b, gl_a, st_pack))
                    r693b = math.hypot(
                        float(fb1n * f_bn[0] + fb1p * f_bp[0] - kb_c[0, :] @ q[0:3]),
                        float(fb2n * f_bn[0] + fb2p * f_bp[0] - kb_c[0, :] @ q[3:6]),
                    )
                    r693a = math.hypot(
                        float(fa1n * f_an[0] + fa1p * f_ap[0] - ka_c[0, :] @ q[6:9]),
                        float(fa2n * f_an[0] + fa2p * f_ap[0] - ka_c[0, :] @ q[9:12]),
                    )
                    max_r693_b = max(max_r693_b, r693b)
                    max_r693_a = max(max_r693_a, r693a)

        # OPUS-R9-2 / OPUS-R9-3: Sweep bore slip exhaustively over ALL 128 ha == +1 states (with beam
        # condensation caching) AND top-16 zero-gap all4 states for BOTH Drum B & Drum A, gating every
        # solve on converged == True and max_viol <= 1e-9!
        def _sweep_slip(states_in: list[tuple], gap_v: float, signs: tuple[float, ...]) -> tuple[float, float]:
            nonlocal all_slip_conv, max_slip_viol
            wb_max, wa_max = 0.0, 0.0
            for loads_s, tb_s, ta_s in states_in:
                for sg in signs:
                    gb, ga, conv, viol = _solve_monolithic_carrier_slip(
                        k_car, f_t_b, f_t_a, bm_b, bm_a, kth, loads_s, tb_s, ta_s,
                        gap_v, sg, cond_cache=cond_cache,
                    )
                    if not conv:
                        all_slip_conv = False
                    if viol > max_slip_viol:
                        max_slip_viol = viol
                    if gb > wb_max:
                        wb_max = gb
                    if ga > wa_max:
                        wa_max = ga
            return wb_max, wa_max

        top_all4_b = [s[2] for s in sorted(all4_states, key=lambda x: x[0], reverse=True)[:16]]
        all_apos_packs = [s[2] for s in apos_states]
        gl_a4_s05_b, _ = _sweep_slip(top_all4_b, 0.05, (0.0,))
        gl_ap_s025_b, gl_ap_s025_a = _sweep_slip(all_apos_packs, 0.025, (0.0,))
        gl_ap_s05_b, gl_ap_s05_a = _sweep_slip(all_apos_packs, 0.05, (0.0, +1.0, -1.0))

        res[f"{bc_key}_total_mm"] = worst_all4_b
        res[f"{bc_key}_slip05_total_mm"] = max(worst_all4_b, gl_a4_s05_b)
        res[f"a_pos_out_{bc_key}_total_mm"] = worst_apos_b
        res[f"a_pos_out_{bc_key}_slip025_total_mm"] = max(worst_apos_b, gl_ap_s025_b)
        res[f"a_pos_out_{bc_key}_slip05_total_mm"] = max(worst_apos_b, gl_ap_s05_b)
        res[f"{bc_key}_drum_a_total_mm"] = worst_all4_a
        res[f"a_pos_out_{bc_key}_drum_a_total_mm"] = worst_apos_a
        res[f"a_pos_out_{bc_key}_slip025_drum_a_total_mm"] = max(worst_apos_a, gl_ap_s025_a)
        res[f"a_pos_out_{bc_key}_slip05_drum_a_total_mm"] = max(worst_apos_a, gl_ap_s05_a)
        res[f"{bc_key}_max_r693_b_n"] = max_r693_b
        res[f"{bc_key}_max_r693_a_n"] = max_r693_a
    res["moment_eq_res_nmm"] = max_eq_res
    res["slip_converged"] = float(all_slip_conv)
    res["slip_max_viol_mm"] = max_slip_viol
    return res


CARRIER_A_POS_GAP_KEYS: tuple[str, ...] = (
    # Primary physical 693 bearing-seat basis — Small Drum B (z = 31.75 mm):
    "boss_combined_ab_outer_groove_a_pos_out_coupled_clamped_total_mm",
    "boss_combined_ab_outer_groove_a_pos_out_coupled_clamped_slip05_total_mm",
    "boss_combined_ab_outer_groove_a_pos_out_coupled_elast20k_total_mm",
    "boss_combined_ab_outer_groove_a_pos_out_coupled_elast20k_slip05_total_mm",
    "boss_combined_ab_outer_groove_a_pos_out_coupled_series_total_mm",
    "boss_combined_ab_outer_groove_a_pos_out_coupled_series_slip025_total_mm",
    "boss_combined_ab_outer_groove_a_pos_out_coupled_series_slip05_total_mm",
    "boss_combined_ab_outer_groove_a_pos_out_static_pinned_total_mm",
    "boss_combined_ab_outer_groove_a_pos_out_static_pinned_slip05_total_mm",
    # Conservative back-wall-included sensitivity — Small Drum B (z = 31.75 mm):
    "boss_combined_ab_outer_groove_backwall_a_pos_out_series_total_mm",
    "boss_combined_ab_outer_groove_backwall_a_pos_out_series_slip05_total_mm",
    "boss_combined_ab_outer_groove_backwall_a_pos_out_static_pinned_total_mm",
    "boss_combined_ab_outer_groove_backwall_a_pos_out_static_pinned_slip025_total_mm",
    "boss_combined_ab_outer_groove_backwall_a_pos_out_static_pinned_slip05_total_mm",
    # Primary bearing-seat & back-wall monolithic coupled Small Drum A (z = 13.75 mm; OPUS-R9-2):
    "boss_combined_ab_outer_groove_a_pos_out_coupled_clamped_drum_a_total_mm",
    "boss_combined_ab_outer_groove_a_pos_out_coupled_clamped_slip05_drum_a_total_mm",
    "boss_combined_ab_outer_groove_a_pos_out_coupled_elast20k_drum_a_total_mm",
    "boss_combined_ab_outer_groove_a_pos_out_coupled_elast20k_slip05_drum_a_total_mm",
    "boss_combined_ab_outer_groove_a_pos_out_coupled_series_drum_a_total_mm",
    "boss_combined_ab_outer_groove_a_pos_out_coupled_series_slip025_drum_a_total_mm",
    "boss_combined_ab_outer_groove_a_pos_out_coupled_series_slip05_drum_a_total_mm",
    "boss_combined_ab_outer_groove_a_pos_out_static_pinned_drum_a_total_mm",
    "boss_combined_ab_outer_groove_a_pos_out_static_pinned_slip05_drum_a_total_mm",
    "boss_combined_ab_outer_groove_backwall_a_pos_out_series_drum_a_total_mm",
    "boss_combined_ab_outer_groove_backwall_a_pos_out_series_slip05_drum_a_total_mm",
    "boss_combined_ab_outer_groove_backwall_a_pos_out_static_pinned_drum_a_total_mm",
    "boss_combined_ab_outer_groove_backwall_a_pos_out_static_pinned_slip05_drum_a_total_mm",
)


def carrier_fea_gate_checks(m_a: dict[str, float], m_b: dict[str, float]) -> dict[str, bool]:
    """Importable self-check gate dictionary for Carrier Pitch Joint A & B 3D Q6 FEA, enforcing EVERY
    mandatory A+ outer-groove key in CARRIER_A_POS_GAP_KEYS (Drum B + Drum A + back-wall + slip025/slip05)
    and PDAS / L-BFGS-B bounded-QP bore-slip convergence (OPUS-R8-4 / NEON-R8-1 / CARBON-R8-3 / OPUS-R9-1/2/3 / OPUS-R10-6)."""
    lim = 0.80 * P.CAPSTAN_RUNNING_GAP
    coupled_keys = tuple(k for k in CARRIER_A_POS_GAP_KEYS if "static_pinned" not in k)
    pinned_keys = tuple(k for k in CARRIER_A_POS_GAP_KEYS if "static_pinned" in k)
    return {
        "joint A 693 support passes exact-volume 3D Q6 FEA (pad-fixed, 0.75x printed)": (
            abs(m_a["vox_vol_ratio"] - 1.0) <= 0.04 and m_a["odd_ray_cols"] == 0.0
            and m_a["stiffness_n_per_mm"] >= P.JOINT_A_693_STIFFNESS_FLOOR_N_PER_MM
            and m_a["stiffness_v_n_per_mm"] >= P.JOINT_A_693_STIFFNESS_FLOOR_N_PER_MM
            and m_a["stiffness_printed_dir_min_n_per_mm"] >= P.JOINT_A_693_STIFFNESS_FLOOR_N_PER_MM
            and m_a["stress_preload_gp_mpa"] <= 15.0 and m_a["stress_working_gp_mpa"] <= 15.0
            and m_a["stress_landing_p995_gp_mpa"] <= 15.0 and m_a["stress_landing_gp_mpa"] <= 30.0
        ),
        "joint B 693 support passes exact-volume 3D Q6 FEA (pad & combined A+B boss-fixed @ 0.75x)": (
            m_b["bridge_base_supported_frac"] == 1.0 and m_b["min_brace_normal_dot_ub"] <= 0.05
            and abs(m_b["vox_vol_ratio"] - 1.0) <= 0.04 and m_b["odd_ray_cols"] == 0.0
            and m_b["stiffness_n_per_mm"] >= P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM
            and m_b["stiffness_v_n_per_mm"] >= P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM
            and m_b["stiffness_dir_min_n_per_mm"] >= P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM
            and m_b["stiffness_printed_dir_min_n_per_mm"] >= P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM
            and m_b["stress_preload_gp_mpa"] <= 15.0 and m_b["stress_working_gp_mpa"] <= 15.0
            and m_b["stress_landing_p995_gp_mpa"] <= 15.0 and m_b["stress_landing_gp_mpa"] <= 30.0
            and m_b["boss_drum_collapse_printed_preload_mm"] <= 0.45
            and m_b["moment_equilibrium_residual_nmm"] < 1e-9
            and m_b["boss_combined_ab_flange_printed_landing_mm"] <= lim
            and m_b["boss_combined_ab_flange_total_clamped_mm"] <= lim
            and m_b["boss_combined_ab_flange_total_pinned_mm"] <= lim
            and m_b["boss_combined_ab_both_flanges_total_clamped_mm"] <= lim
            and m_b["boss_combined_ab_both_flanges_total_pinned_mm"] <= lim
            and m_b["boss_joint_a_flange_printed_preload_mm"] <= 0.45
            and m_b["boss_joint_a_flange_printed_landing_mm"] <= lim
            and m_b["boss_stress_preload_gp_mpa"] <= 15.0
            and m_b["boss_stress_landing_gp_mpa"] <= 30.0
            and m_b["boss_stress_landing_p995_gp_mpa"] <= 15.0
        ),
        "outer-groove monolithic 3D+1D coupled FBD equilibrium residual < 1e-9 N*mm, C_car symmetric & slip converged": (
            m_b["outer_groove_coupled_moment_eq_res_nmm"] < 1e-9
            and m_b["outer_groove_c_car_sym_err"] < 1e-11
            and m_b["outer_groove_slip_converged"] == 1.0
            and m_b["outer_groove_slip_max_viol_mm"] <= 1e-9
        ),
        "outer-groove monolithic 3D+1D coupled totals (mandatory A+ outboard, Drum B & A, back-wall, slip025/slip05) <= 0.80 * gap": all(
            m_b[k] <= lim for k in coupled_keys
        ),
        "outer-groove monolithic static-pinned (mandatory A+ outboard, Drum B & A, back-wall, slip025/slip05) <= 0.80 * gap": all(
            m_b[k] <= lim for k in pinned_keys
        ),
    }


def _carrier_ab_load_vectors() -> tuple[list[tuple[str, np.ndarray]], list[np.ndarray]]:
    """Full 64-combination B x A Cartesian product {0, pre, work+/-, 32+/-, 0+/-}^2 (OPUS-R4-1 & OPUS-R4-2(c))
    plus the 24 non-zero extreme vertices for convex GP von Mises stress evaluation."""
    th = math.radians(P.CAPSTAN_TANGENT_DEG)
    s_th, c_th = math.sin(th), math.cos(th)
    f_pre = 200.0 * s_th
    states_1d = [
        ("0", (0.0, 0.0)),
        ("pre", (f_pre, 0.0)),
        ("work+", (f_pre, +(167.7 - 32.3) * c_th)),
        ("work-", (f_pre, -(167.7 - 32.3) * c_th)),
        ("32+", ((345.0 + 32.3) * s_th, +(345.0 - 32.3) * c_th)),
        ("32-", ((345.0 + 32.3) * s_th, -(345.0 - 32.3) * c_th)),
        ("0+", (345.0 * s_th, +345.0 * c_th)),
        ("0-", (345.0 * s_th, -345.0 * c_th)),
    ]
    ab_full = [
        (f"(B{lb}, A{la})", np.array([b1, b2, a1, a2]))
        for lb, (b1, b2) in states_1d
        for la, (a1, a2) in states_1d
    ]
    vm_states = [states_1d[0][1], states_1d[4][1], states_1d[5][1], states_1d[6][1], states_1d[7][1]]
    ab_vm = [
        np.array([b1, b2, a1, a2])
        for b1, b2 in vm_states
        for a1, a2 in vm_states
        if (b1 != 0.0 or a1 != 0.0)
    ]
    return ab_full, ab_vm


def joint_b_strut_metrics(
    wp: cq.Workplane | None = None,
    voxel_mm: float = 2.0,
    side: int = 1,
    include_stator_torque: bool = True,
    _ctx: dict | None = None,
) -> dict[str, float]:
    """Exact-volume 3D Wilson Q6 solid linear-elasticity FEA of Joint B's 693 support and combined A+B carrier arm
    directly on the built left (+1) or right (-1) carrier (Audit 2026-12-07 R1-R6; NEON-R3-2, CARBON-R3-1, NEON-R6-5):
    - Exact centre-inside voxelizer aligned to PITCH_MOTOR_FACE_Y (exact 4.0 mm plate at h = 2.0 & 4/3 mm).
    - Full Q6 incompatible-mode Gauss-point von Mises stress recovery (peak and p99.5).
    - Full vector rope loads F = (T1+T2)*sin(theta)*(-u) + (T1-T2)*cos(theta)*v across preload (100/100 N),
      D52 torque limit (167.7/32.3 N +/-), and D50 hard landings (345/32.3 N +/- and 345/0 N +/-), PLUS physical
      motor-stator reaction torque M_y = -(f_tan / cos(theta)) * r_small on pad_a & pad_b (verified against exact
      global pitch-axis moment equilibrium M_y(O) == -R_L / cos(theta)) and Small Drum B rigid-support mid-span
      beam deflection at the consistent FEA flange-to-rim overlap stations (outboard z = [30.50, 31.75] mm and
      inboard z = [22.75, 24.00] mm under governing 345/0 N, clamped & pinned; OPUS-R7-3).
    - Physical pitch-boss-anchored FBD evaluates BOTH Joint B alone AND simultaneous Joint A + Joint B loads,
      exact geometric radial gap loss R - hypot(R - du, dv) at BOTH ROPE_PLANE_B_Y (131.0 mm) AND the outboard
      flange-to-rim overlap station (135.5 mm), and explicit 0.75x printed PETG E_eff = 1575 MPa."""
    import scipy.sparse.linalg as spla

    from cad.build_capstan import (
        motor_bearing_series_kr_n_per_mm,
        small_drum_a_beam_analysis,
        small_drum_b_beam_analysis,
        small_drum_core_mid,
    )

    printed_e_factor = 0.75
    ctx = _carrier_fea_setup(wp, voxel_mm, side) if _ctx is None else _ctx
    wp_in = ctx["wp"]
    st_a, st_b = ctx["st_a"], ctx["st_b"]
    c_a, c_b = ctx["c_a"], ctx["c_b"]
    u_a, u_b, v_a, v_b = ctx["u_a"], ctx["u_b"], ctx["v_a"], ctx["v_b"]
    el_xyz, node_xyz, edofs = ctx["el_xyz"], ctx["node_xyz"], ctx["edofs"]
    nn, kmat, db_gps = ctx["nn"], ctx["kmat"], ctx["db_gps"]
    load_a, pad_a, load_b, pad_b, boss_nodes = (
        ctx["load_a"], ctx["pad_a"], ctx["load_b"], ctx["pad_b"], ctx["boss_nodes"]
    )

    base_frac = bridge_base_supported_frac(wp_in)
    braces = joint_b_brace_normals(wp_in)
    min_dot = min(dot_u for *_r, dot_u, _dot_v in braces) if braces else 1.0
    max_dot = max(dot_u for *_r, dot_u, _dot_v in braces) if braces else 1.0

    out = _solve_pad_fixed_joint(ctx, "B", printed_e_factor=printed_e_factor)

    # Physical PITCH-BOSS-ANCHORED FBD (plain PETG, static pinned splits on BOTH Joint A and Joint B):
    e1a, e2a = np.array([-u_a[0], -u_a[1]]), np.array([v_a[0], v_a[1]])
    e1b, e2b = np.array([-u_b[0], -u_b[1]]), np.array([v_b[0], v_b[1]])
    th = math.radians(P.CAPSTAN_TANGENT_DEG)
    s_th, c_th = math.sin(th), math.cos(th)

    fd_boss = np.concatenate([3 * boss_nodes, 3 * boss_nodes + 1, 3 * boss_nodes + 2])
    fr_boss = np.setdiff1d(np.arange(3 * nn), fd_boss)
    # CARBON-R11-2 / OPUS-R12-2: Anchor u_boss on the single physical motor-mounting face (pad_b/pad_a at y = 98.75 mm,
    # matching _solve_carrier_monolithic_og) and centroid-matched 693 bearing seats (lb_seat/la_seat at exact
    # y_brg_b/a), eliminating midplane z0 = -3 mm bias and giving exact Mx = Mz = 0 moment equilibrium by construction
    # with bounded My residual!
    y_mot_b = float(node_xyz[pad_b, 1].mean())
    y_mot_a = float(node_xyz[pad_a, 1].mean())
    y_brg_b = 0.5 * (st_b["brg0"] + st_b["brg1"])
    y_brg_a = 0.5 * (st_a["brg0"] + st_a["brg1"])
    dist_a = np.hypot(node_xyz[:, 0] - c_a[0], node_xyz[:, 2] - c_a[1])
    dist_b = np.hypot(node_xyz[:, 0] - c_b[0], node_xyz[:, 2] - c_b[1])
    lb_seat = np.where((dist_b <= P.OUTBOARD_HOUSING_R + 1.0) & (node_xyz[:, 1] >= st_b["brg0"] - 1.0)
                       & (node_xyz[:, 1] <= st_b["brg1"] + 1.0))[0]
    la_seat = np.where((dist_a <= P.OUTBOARD_HOUSING_R + 1.0) & (node_xyz[:, 1] >= st_a["brg0"] - 1.0)
                       & (node_xyz[:, 1] <= st_a["brg1"] + 1.0))[0]
    wb_seat = _centroid_matched_weights(node_xyz[lb_seat], (c_b[0], y_brg_b, c_b[1]))
    wa_seat = _centroid_matched_weights(node_xyz[la_seat], (c_a[0], y_brg_a, c_a[1]))
    wp_b = _centroid_matched_weights(node_xyz[pad_b][:, [0, 2]], c_b)
    wp_a = _centroid_matched_weights(node_xyz[pad_a][:, [0, 2]], c_a)
    fb_rope = (P.ROPE_PLANE_B_Y - y_mot_b) / (y_brg_b - y_mot_b)
    fa_rope = (P.ROPE_PLANE_A_Y - y_mot_a) / (y_brg_a - y_mot_a)
    y_flange_b = min(st_b["boss_end"] - P.SMALL_DRUM_BOSS_L, P.DRUM_B_Y0 + P.LARGE_DRUM_RIM_THICK)
    y_flange_a = min(st_a["boss_end"] - P.SMALL_DRUM_BOSS_L, P.PITCH_DRUM_INNER_Y + P.LARGE_DRUM_RIM_THICK)
    fb_flange = (y_flange_b - y_mot_b) / (y_brg_b - y_mot_b)
    fa_flange = (y_flange_a - y_mot_a) / (y_brg_a - y_mot_a)

    r_small = P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0
    r_large = P.CAPSTAN_LARGE_DRUM_D_EFF / 2.0
    f_boss = np.zeros((3 * nn, 4))
    m_eq_res = 0.0
    m_eq_xz_res = 0.0
    for col, (l_n, wl, p_n, wp, c_j, e, fb, y_rp, is_v) in enumerate((
        (lb_seat, wb_seat, pad_b, wp_b, c_b, e1b, fb_rope, P.ROPE_PLANE_B_Y, False),
        (lb_seat, wb_seat, pad_b, wp_b, c_b, e2b, fb_rope, P.ROPE_PLANE_B_Y, True),
        (la_seat, wa_seat, pad_a, wp_a, c_a, e1a, fa_rope, P.ROPE_PLANE_A_Y, False),
        (la_seat, wa_seat, pad_a, wp_a, c_a, e2a, fa_rope, P.ROPE_PLANE_A_Y, True),
    )):
        fm = 1.0 - fb
        f_boss[3 * l_n, col] = e[0] * fb * wl
        f_boss[3 * l_n + 2, col] = e[1] * fb * wl
        f_boss[3 * p_n, col] = e[0] * fm * wp
        f_boss[3 * p_n + 2, col] = e[1] * fm * wp
        if is_v and include_stator_torque:
            # In right-handed 3D (X, Y, Z), u_j x v_j = -e_y and (r x F)_y = rz*fx - rx*fz.
            # Unit f_2 = +1 along e2 = v_j corresponds to T_+ - T_- = +1/cos(theta), applying motor stator
            # reaction torque M_y = -r_small / cos(theta) on pad_j so M_force(O) + M_stator == -R_L / cos(theta)
            # (matches C*cos(theta) + r_small = R_L identically; NEON-R6-5).
            rx = node_xyz[p_n, 0] - c_j[0]
            rz = node_xyz[p_n, 2] - c_j[1]
            rx_c, rz_c = rx - rx.mean(), rz - rz.mean()
            r2_sum = float((rx_c ** 2 + rz_c ** 2).sum())
            my_unit = -r_small / c_th
            f_boss[3 * p_n, col] += my_unit * rz_c / r2_sum
            f_boss[3 * p_n + 2, col] += -my_unit * rx_c / r2_sum
        # Verify exact Mx = Mz = 0 moment equilibrium about rope plane y_rp and bounded My residual about O = (XH, ZA):
        all_n = np.concatenate([l_n, p_n])
        fx_a = f_boss[3 * all_n, col]
        fz_a = f_boss[3 * all_n + 2, col]
        mx_rp = float(np.sum((node_xyz[all_n, 1] - y_rp) * fz_a))
        mz_rp = float(np.sum(-(node_xyz[all_n, 1] - y_rp) * fx_a))
        m_eq_xz_res = max(m_eq_xz_res, abs(mx_rp), abs(mz_rp))
        m_y_o = float(np.sum(
            (node_xyz[all_n, 2] - ZA) * fx_a
            - (node_xyz[all_n, 0] - XH) * fz_a
        ))
        my_ex = 0.0 if not is_v else (-r_large / c_th if include_stator_torque else -P.CAPSTAN_CENTRE_DIST)
        m_eq_res = max(m_eq_res, abs(m_y_o - my_ex), abs(mx_rp), abs(mz_rp))
    lu_boss = _SAPCGSolver(ctx["kmat_csr"], ctx["uniq_ijk"], node_xyz, fd_boss, fr_boss, agg=5, rtol=1e-9)
    u_boss = np.zeros((3 * nn, 4))
    u_boss[fr_boss] = lu_boss.solve(f_boss[fr_boss])

    # Small Drum B rigid-support beam flex evaluated at the EXACT same axial stations as the FEA rim-overlap
    # term under governing 345/0 N load across BOTH inboard [22.75, 24.00] and outboard [30.50, 31.75] flange
    # overlaps (NEON-R6-5 / OPUS-R7-3; z_out_hi = 31.75 mm matches y_flange_b = 135.5 mm identically):
    z_total_b = P.small_drum_length(P.SMALL_DRUM_B_HUB_EXT)
    z_mid_b = small_drum_core_mid(P.SMALL_DRUM_B_HUB_EXT)
    core_half_b = 0.5 * P.SMALL_DRUM_WRAPS * P.ROPE_GROOVE_PITCH
    z_out_lo = z_mid_b + core_half_b
    z_out_hi = min(z_total_b - P.SMALL_DRUM_BOSS_L, z_mid_b + 0.5 * P.LARGE_DRUM_RIM_THICK)  # 31.75 mm
    z_in_lo = max(z_mid_b - core_half_b - P.SMALL_DRUM_FLANGE_T, z_mid_b - 0.5 * P.LARGE_DRUM_RIM_THICK)  # 22.75 mm
    z_in_hi = z_mid_b - core_half_b  # 24.00 mm
    t_345_0 = 345.0 * r_small
    flex_cl: dict[float, float] = {}
    flex_pn: dict[float, float] = {}
    for z_ev in (z_in_lo, z_in_hi, z_out_lo, z_out_hi):
        flex_cl[z_ev] = small_drum_b_beam_analysis(
            f_landing_n=345.0, torque_nmm=t_345_0, z0=-5.0, z0_clamp=True, k_brg=1e12, gap_mm=0.0,
            z_anchor=z_mid_b, z_eval_deflection_mm=z_ev,
        )["w_eval_mm"]
        flex_pn[z_ev] = small_drum_b_beam_analysis(
            f_landing_n=345.0, torque_nmm=t_345_0, z0=-5.0, z0_clamp=False, k_brg=1e12, gap_mm=0.05,
            z_anchor=z_mid_b, z_eval_deflection_mm=z_ev,
        )["w_eval_mm"]
    sdb_flex_cl = flex_cl[z_out_hi]
    sdb_flex_pn = flex_pn[z_out_hi]

    def _gap_loss_joint(u: np.ndarray, p_n, wp, l_n, wl, e1, e2, frac: float) -> float:
        dm1 = float(np.dot(wp, u[3 * p_n]) * e1[0] + np.dot(wp, u[3 * p_n + 2]) * e1[1])
        db1 = float(np.dot(wl, u[3 * l_n]) * e1[0] + np.dot(wl, u[3 * l_n + 2]) * e1[1])
        dm2 = float(np.dot(wp, u[3 * p_n]) * e2[0] + np.dot(wp, u[3 * p_n + 2]) * e2[1])
        db2 = float(np.dot(wl, u[3 * l_n]) * e2[0] + np.dot(wl, u[3 * l_n + 2]) * e2[1])
        du = dm1 + frac * (db1 - dm1)
        dv = dm2 + frac * (db2 - dm2)
        return R - math.hypot(R - du, dv)

    def _gap_loss_b(u: np.ndarray, frac: float) -> float:
        return _gap_loss_joint(u, pad_b, wp_b, lb_seat, wb_seat, e1b, e2b, frac)

    def _gap_loss_a(u: np.ndarray, frac: float) -> float:
        return _gap_loss_joint(u, pad_a, wp_a, la_seat, wa_seat, e1a, e2a, frac)

    u_c_pad = (node_xyz[pad_b, 0] - c_b[0]) * u_b[0] + (node_xyz[pad_b, 2] - c_b[1]) * u_b[1]

    def _pad_tilt_deg(u: np.ndarray) -> float:
        return math.degrees(math.atan(abs(float(np.polyfit(u_c_pad, u[3 * pad_b + 1], 1)[0]))))

    f_pre = 200.0 * s_th
    pre_ab_vecs = [
        np.array([f_pre, 0.0, 0.0, 0.0]),
        np.array([0.0, 0.0, f_pre, 0.0]),
        np.array([f_pre, 0.0, f_pre, 0.0]),
    ]
    w_pre_ab = pre_ab_vecs[-1]
    u_pre_ab = u_boss @ w_pre_ab
    collapse_pre = max(_gap_loss_b(u_boss @ w, fb_rope) for w in pre_ab_vecs)
    collapse_flange_pre = max(_gap_loss_b(u_boss @ w, fb_flange) for w in pre_ab_vecs)
    collapse_a_flange_pre = max(_gap_loss_a(u_boss @ w, fa_flange) for w in pre_ab_vecs)
    pad_tilt_pre = max(_pad_tilt_deg(u_boss @ w) for w in pre_ab_vecs)

    # Full 4-vector D50 landing cases on Joint B alone (including 32.3 N slack & +/-v_b coupling):
    b_land_vecs = [
        np.array([(345.0 + 32.3) * s_th, +(345.0 - 32.3) * c_th, 0.0, 0.0]),
        np.array([(345.0 + 32.3) * s_th, -(345.0 - 32.3) * c_th, 0.0, 0.0]),
        np.array([345.0 * s_th, +345.0 * c_th, 0.0, 0.0]),
        np.array([345.0 * s_th, -345.0 * c_th, 0.0, 0.0]),
    ]
    # Full 64-combination B x A Cartesian product (OPUS-R4-1 & OPUS-R4-2(c)):
    ab_labeled, ab_vm_vecs = _carrier_ab_load_vectors()
    ab_full_vecs = [w for _, w in ab_labeled]
    collapse_land = max(_gap_loss_b(u_boss @ w, fb_rope) for w in b_land_vecs)
    collapse_flange_land = max(_gap_loss_b(u_boss @ w, fb_flange) for w in b_land_vecs)
    collapse_ab_flange_land = max(_gap_loss_b(u_boss @ w, fb_flange) for w in ab_full_vecs)
    collapse_a_flange_land = max(_gap_loss_a(u_boss @ w, fa_flange) for w in ab_full_vecs)
    pad_tilt_land = max(_pad_tilt_deg(u_boss @ w) for w in ab_full_vecs)

    # Consistent FEA(z) + flex(z) superposition across BOTH flange-to-rim overlaps (OPUS-R7-3):
    tot_cl: dict[float, float] = {}
    tot_pn: dict[float, float] = {}
    for z_ev in (z_in_lo, z_in_hi, z_out_lo, z_out_hi):
        frac_ev = (st_b["y_sd0"] + z_ev - y_mot_b) / (y_brg_b - y_mot_b)
        fea_ev = max(_gap_loss_b(u_boss @ w, frac_ev) for w in ab_full_vecs) / printed_e_factor
        tot_cl[z_ev] = fea_ev + flex_cl[z_ev]
        tot_pn[z_ev] = fea_ev + flex_pn[z_ev]
    out_tot_cl = max(tot_cl[z_out_lo], tot_cl[z_out_hi])
    out_tot_pn = max(tot_pn[z_out_lo], tot_pn[z_out_hi])
    in_tot_cl = max(tot_cl[z_in_lo], tot_cl[z_in_hi])
    in_tot_pn = max(tot_pn[z_in_lo], tot_pn[z_in_hi])

    # NEON-R8-1 / CARBON-R8-3: Exact monolithic Schur-complement 3D-carrier + 4-beam (B1, B2, A1, A2) coupled
    # outer-groove solver (+/-2.0 * ROPE_GROOVE_PITCH = +/-2.6 mm across all 4 winding handednesses and 64 B x A
    # load combinations, including 4.0 mm PETG motor-plate rotational compliance and bore slip-fit clearance):
    # 1) Primary physical 693 bearing-seat basis ([brg0 - 1, brg1 + 1] 3D centroid-matched to (c_j, y_brg) with
    #    2D centroid-matched motor pads and exact 2x2 pad-covariance M columns; < 1e-9 N*mm 3D moment equilibrium).
    # 2) Conservative back-wall-included sensitivity (original full-housing load_b/load_a with z_brg = 38.0 / 20.0 mm,
    #    confirming mandatory A+ outboard clears <= 0.800 mm even under worst-case back-wall lever & 0.05 mm bore slip).
    dy_out = 2.0 * P.ROPE_GROOVE_PITCH
    og_mono = _solve_carrier_monolithic_og(
        node_xyz, nn, fr_boss, lu_boss,
        lb_seat, wb_seat, la_seat, wa_seat,
        pad_b, pad_a, c_b, c_a, e1b, e2b, e1a, e2a,
        st_b, st_a, y_brg_b - st_b["y_sd0"], y_brg_a - st_a["y_sd0"], z_out_hi,
        ab_labeled, include_stator_torque, printed_e_factor=printed_e_factor,
    )
    og_bw = _solve_carrier_monolithic_og(
        node_xyz, nn, fr_boss, lu_boss,
        load_b, np.full(len(load_b), 1.0 / len(load_b)),
        load_a, np.full(len(load_a), 1.0 / len(load_a)),
        pad_b, pad_a, c_b, c_a, e1b, e2b, e1a, e2a,
        st_b, st_a, y_brg_b - st_b["y_sd0"], y_brg_a - st_a["y_sd0"], z_out_hi,
        ab_labeled, include_stator_torque, printed_e_factor=printed_e_factor,
    )

    de_boss = np.hypot(el_xyz[:, 0] - XH, el_xyz[:, 2] - ZA)
    de_b = np.hypot(el_xyz[:, 0] - c_b[0], el_xyz[:, 2] - c_b[1])
    de_a = np.hypot(el_xyz[:, 0] - c_a[0], el_xyz[:, 2] - c_a[1])
    away_boss = (
        (de_boss > P.HIP_SHAFT_D / 2 + 4.0)
        & ((de_b > P.OUTBOARD_HOUSING_R + 3.0) | (el_xyz[:, 1] < st_b["brg0"] - 2.0))
        & ((de_a > P.OUTBOARD_HOUSING_R + 3.0) | (el_xyz[:, 1] < st_a["brg0"] - 2.0))
    )
    sgp_boss = [[u_boss[edofs, jj] @ dbg.T for dbg in db_gps] for jj in range(4)]
    vm_boss_pre = np.max([_vmises(sum(w_pre_ab[jj] * sgp_boss[jj][g] for jj in range(4))) for g in range(8)], axis=0)
    vm_boss_land_list = [
        np.max([_vmises(sum(w[jj] * sgp_boss[jj][g] for jj in range(4))) for g in range(8)], axis=0)
        for w in ab_vm_vecs
    ]
    boss_vm_land_max = max(float(arr[away_boss].max()) for arr in vm_boss_land_list)
    boss_vm_land_p995 = max(float(np.percentile(arr[away_boss], 99.5)) for arr in vm_boss_land_list)

    out.update({
        "boss_drum_collapse_preload_mm": collapse_pre,
        "boss_drum_collapse_printed_preload_mm": collapse_pre / printed_e_factor,
        "boss_flange_collapse_preload_mm": collapse_flange_pre,
        "boss_flange_collapse_printed_preload_mm": collapse_flange_pre / printed_e_factor,
        "boss_drum_collapse_landing_mm": collapse_land,
        "boss_drum_collapse_printed_landing_mm": collapse_land / printed_e_factor,
        "boss_flange_collapse_landing_mm": collapse_flange_land,
        "boss_flange_collapse_printed_landing_mm": collapse_flange_land / printed_e_factor,
        "boss_combined_ab_flange_landing_mm": collapse_ab_flange_land,
        "boss_combined_ab_flange_printed_landing_mm": collapse_ab_flange_land / printed_e_factor,
        "small_drum_b_flex_z_eval_mm": z_out_hi,
        "small_drum_b_flex_clamped_mm": sdb_flex_cl,
        "small_drum_b_flex_pinned_mm": sdb_flex_pn,
        "boss_combined_ab_flange_total_clamped_mm": out_tot_cl,
        "boss_combined_ab_flange_total_pinned_mm": out_tot_pn,
        "boss_combined_ab_inboard_flange_total_clamped_mm": in_tot_cl,
        "boss_combined_ab_inboard_flange_total_pinned_mm": in_tot_pn,
        "boss_combined_ab_both_flanges_total_clamped_mm": max(out_tot_cl, in_tot_cl),
        "boss_combined_ab_both_flanges_total_pinned_mm": max(out_tot_pn, in_tot_pn),
        "outer_groove_offset_mm": dy_out,
        "outer_groove_coupled_moment_eq_res_nmm": og_mono["moment_eq_res_nmm"],
        "outer_groove_c_car_sym_err": og_mono["c_car_sym_err"],
        "outer_groove_slip_converged": float(og_mono["slip_converged"] == 1.0 and og_bw["slip_converged"] == 1.0),
        "outer_groove_slip_max_viol_mm": max(og_mono["slip_max_viol_mm"], og_bw["slip_max_viol_mm"]),
        "outer_groove_motor_plate_k_theta_b1_nmm_per_rad": og_mono["motor_plate_k_theta_b1_nmm_per_rad"],
        "outer_groove_motor_plate_k_theta_a1_nmm_per_rad": og_mono["motor_plate_k_theta_a1_nmm_per_rad"],
        "boss_combined_ab_outer_groove_static_pinned_total_mm": og_mono["static_pinned_total_mm"],
        "boss_combined_ab_outer_groove_static_pinned_slip05_total_mm": og_mono["static_pinned_slip05_total_mm"],
        "boss_combined_ab_outer_groove_a_pos_out_static_pinned_total_mm": og_mono["a_pos_out_static_pinned_total_mm"],
        "boss_combined_ab_outer_groove_a_pos_out_static_pinned_slip05_total_mm": og_mono["a_pos_out_static_pinned_slip05_total_mm"],
        "boss_combined_ab_outer_groove_coupled_clamped_total_mm": og_mono["coupled_clamped_total_mm"],
        "boss_combined_ab_outer_groove_coupled_clamped_slip05_total_mm": og_mono["coupled_clamped_slip05_total_mm"],
        "boss_combined_ab_outer_groove_a_pos_out_coupled_clamped_total_mm": og_mono["a_pos_out_coupled_clamped_total_mm"],
        "boss_combined_ab_outer_groove_a_pos_out_coupled_clamped_slip05_total_mm": og_mono["a_pos_out_coupled_clamped_slip05_total_mm"],
        "boss_combined_ab_outer_groove_coupled_elast20k_total_mm": og_mono["coupled_elast20k_total_mm"],
        "boss_combined_ab_outer_groove_coupled_elast20k_slip05_total_mm": og_mono["coupled_elast20k_slip05_total_mm"],
        "boss_combined_ab_outer_groove_a_pos_out_coupled_elast20k_total_mm": og_mono["a_pos_out_coupled_elast20k_total_mm"],
        "boss_combined_ab_outer_groove_a_pos_out_coupled_elast20k_slip05_total_mm": og_mono["a_pos_out_coupled_elast20k_slip05_total_mm"],
        "boss_combined_ab_outer_groove_coupled_series_total_mm": og_mono["coupled_series_total_mm"],
        "boss_combined_ab_outer_groove_coupled_series_slip05_total_mm": og_mono["coupled_series_slip05_total_mm"],
        "boss_combined_ab_outer_groove_a_pos_out_coupled_series_total_mm": og_mono["a_pos_out_coupled_series_total_mm"],
        "boss_combined_ab_outer_groove_a_pos_out_coupled_series_slip025_total_mm": og_mono["a_pos_out_coupled_series_slip025_total_mm"],
        "boss_combined_ab_outer_groove_a_pos_out_coupled_series_slip05_total_mm": og_mono["a_pos_out_coupled_series_slip05_total_mm"],
        "boss_combined_ab_outer_groove_coupled_clamped_max_r693_b_n": og_mono["coupled_clamped_max_r693_b_n"],
        "boss_combined_ab_outer_groove_coupled_series_max_r693_b_n": og_mono["coupled_series_max_r693_b_n"],
        "boss_combined_ab_outer_groove_coupled_clamped_max_r693_a_n": og_mono["coupled_clamped_max_r693_a_n"],
        "boss_combined_ab_outer_groove_coupled_elast20k_max_r693_a_n": og_mono["coupled_elast20k_max_r693_a_n"],
        "boss_combined_ab_outer_groove_coupled_series_max_r693_a_n": og_mono["coupled_series_max_r693_a_n"],
        "boss_combined_ab_outer_groove_static_pinned_max_r693_a_n": og_mono["static_pinned_max_r693_a_n"],
        "boss_combined_ab_outer_groove_a_pos_out_coupled_clamped_drum_a_total_mm": og_mono["a_pos_out_coupled_clamped_drum_a_total_mm"],
        "boss_combined_ab_outer_groove_a_pos_out_coupled_clamped_slip05_drum_a_total_mm": og_mono["a_pos_out_coupled_clamped_slip05_drum_a_total_mm"],
        "boss_combined_ab_outer_groove_a_pos_out_coupled_elast20k_drum_a_total_mm": og_mono["a_pos_out_coupled_elast20k_drum_a_total_mm"],
        "boss_combined_ab_outer_groove_a_pos_out_coupled_elast20k_slip05_drum_a_total_mm": og_mono["a_pos_out_coupled_elast20k_slip05_drum_a_total_mm"],
        "boss_combined_ab_outer_groove_a_pos_out_coupled_series_drum_a_total_mm": og_mono["a_pos_out_coupled_series_drum_a_total_mm"],
        "boss_combined_ab_outer_groove_a_pos_out_coupled_series_slip025_drum_a_total_mm": og_mono["a_pos_out_coupled_series_slip025_drum_a_total_mm"],
        "boss_combined_ab_outer_groove_a_pos_out_coupled_series_slip05_drum_a_total_mm": og_mono["a_pos_out_coupled_series_slip05_drum_a_total_mm"],
        "boss_combined_ab_outer_groove_a_pos_out_static_pinned_drum_a_total_mm": og_mono["a_pos_out_static_pinned_drum_a_total_mm"],
        "boss_combined_ab_outer_groove_a_pos_out_static_pinned_slip05_drum_a_total_mm": og_mono["a_pos_out_static_pinned_slip05_drum_a_total_mm"],
        "boss_combined_ab_outer_groove_backwall_all4_series_total_mm": og_bw["coupled_series_total_mm"],
        "boss_combined_ab_outer_groove_backwall_all4_series_slip05_total_mm": og_bw["coupled_series_slip05_total_mm"],
        "boss_combined_ab_outer_groove_backwall_a_pos_out_series_total_mm": og_bw["a_pos_out_coupled_series_total_mm"],
        "boss_combined_ab_outer_groove_backwall_a_pos_out_series_slip05_total_mm": og_bw["a_pos_out_coupled_series_slip05_total_mm"],
        "boss_combined_ab_outer_groove_backwall_a_pos_out_static_pinned_total_mm": og_bw["a_pos_out_static_pinned_total_mm"],
        "boss_combined_ab_outer_groove_backwall_a_pos_out_static_pinned_slip025_total_mm": og_bw["a_pos_out_static_pinned_slip025_total_mm"],
        "boss_combined_ab_outer_groove_backwall_a_pos_out_static_pinned_slip05_total_mm": og_bw["a_pos_out_static_pinned_slip05_total_mm"],
        "boss_combined_ab_outer_groove_backwall_a_pos_out_series_drum_a_total_mm": og_bw["a_pos_out_coupled_series_drum_a_total_mm"],
        "boss_combined_ab_outer_groove_backwall_a_pos_out_series_slip05_drum_a_total_mm": og_bw["a_pos_out_coupled_series_slip05_drum_a_total_mm"],
        "boss_combined_ab_outer_groove_backwall_a_pos_out_static_pinned_drum_a_total_mm": og_bw["a_pos_out_static_pinned_drum_a_total_mm"],
        "boss_combined_ab_outer_groove_backwall_a_pos_out_static_pinned_slip05_drum_a_total_mm": og_bw["a_pos_out_static_pinned_slip05_drum_a_total_mm"],
        "stator_torque_included": float(include_stator_torque),
        "moment_equilibrium_residual_nmm": m_eq_res,
        "boss_moment_eq_xz_res_nmm": m_eq_xz_res,
        "boss_pad_y_mean_b_mm": y_mot_b,
        "boss_pad_y_mean_a_mm": y_mot_a,
        "boss_joint_a_flange_preload_mm": collapse_a_flange_pre,
        "boss_joint_a_flange_printed_preload_mm": collapse_a_flange_pre / printed_e_factor,
        "boss_joint_a_flange_landing_mm": collapse_a_flange_land,
        "boss_joint_a_flange_printed_landing_mm": collapse_a_flange_land / printed_e_factor,
        "boss_pad_tilt_preload_deg": pad_tilt_pre,
        "boss_pad_tilt_landing_deg": pad_tilt_land,
        "boss_stress_preload_gp_mpa": float(vm_boss_pre[away_boss].max()),
        "boss_stress_landing_gp_mpa": boss_vm_land_max,
        "boss_stress_landing_p995_gp_mpa": boss_vm_land_p995,
        "bridge_base_supported_frac": base_frac,
        "min_brace_normal_dot_ub": min_dot,
        "max_brace_normal_dot_ub": max_dot,
        "vox_vol_ratio": ctx["vol_ratio"],
        "odd_ray_cols": float(ctx["odd_cols"]),
        "voxel_mm": voxel_mm,
        "elements": float(ctx["ne"]),
    })
    return out


def plane_samples(clock: float, joint: str = "A"):
    c = _pol(R, clock)
    u = _pol(1.0, clock)
    v = np.array([-u[1], u[0]])
    a = np.radians(np.arange(0.0, 360.0, 5.0))
    w = P.PITCH_B_STRUT_W if joint == "B" else P.PITCH_A_STRUT_W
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
    """2D pitch-plane samples of Joint B's upper ramped cheek gussets, rear flange, and top portal bridge."""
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


def joint_b_portal_bridge_samples(end: str) -> np.ndarray:
    """2D pitch-plane samples of Joint B's top portal cross-bridge (y = brg0..back)."""
    clock = P.pitch_motor_clock_deg(end, "B")
    c = _pol(R, clock)
    u = _pol(1.0, clock)
    v = np.array([-u[1], u[0]])
    cheek_outer = P.PITCH_B_CHEEK_INNER + P.PITCH_B_CHEEK_T
    u_pb = P.PITCH_B_PORTAL_BRIDGE_U / 2.0
    return np.array([
        c + ru * u + rv * v
        for ru in np.linspace(-u_pb, u_pb, 5)
        for rv in np.linspace(-cheek_outer, cheek_outer, 15)
    ])


def joint_b_low_cheek_samples(end: str) -> np.ndarray:
    """2D pitch-plane samples of Joint B's low cheek shoulders & bypass flanges (y = py1..CARRIER_PITCH_BOSS_Y1;
    Council R2 CARBON-R2-2)."""
    clock = P.pitch_motor_clock_deg(end, "B")
    c = _pol(R, clock)
    u = _pol(1.0, clock)
    v = np.array([-u[1], u[0]])
    r_b1 = P.OUTBOARD_STRUT_R0 + P.PITCH_B_STRUT_DEPTH
    pts = []
    for sgn in (-1.0, 1.0):
        for ru in np.linspace(P.PITCH_B_CHEEK_U0_LOW, r_b1, 17):
            for rv in np.linspace(sgn * P.PITCH_B_CHEEK_INNER, sgn * P.PITCH_B_BYPASS_HALF_W, 5):
                pts.append(c + ru * u + rv * v)
    return np.array(pts)


def outboard_web_samples(end: str) -> np.ndarray:
    """2D pitch-plane samples of the outboard boss-to-motor stiffening webs (r <= PITCH_WEB_OUTBOARD_R1,
    y = py1..CARRIER_PITCH_BOSS_Y1; Council R2 CARBON-R2-2)."""
    pts = []
    for j, w in (("A", P.PITCH_WEB_A_OUTBOARD_W), ("B", 2.0 * P.PITCH_B_BYPASS_HALF_W)):
        clock = P.pitch_motor_clock_deg(end, j)
        u = _pol(1.0, clock)
        v = np.array([-u[1], u[0]])
        for r in np.linspace(10.0, P.PITCH_WEB_OUTBOARD_R1, 15):
            for rv in np.linspace(-w / 2.0, w / 2.0, 9):
                pts.append(r * u + rv * v)
    return np.array(pts)


def joint_a_gusset_samples(end: str) -> np.ndarray:
    """2D pitch-plane samples of Joint A's twin cheek gussets and rear tie flange (y > CARRIER_PITCH_BOSS_Y1)."""
    clock = P.pitch_motor_clock_deg(end, "A")
    c = _pol(R, clock)
    u = _pol(1.0, clock)
    v = np.array([-u[1], u[0]])
    r_a1 = P.OUTBOARD_STRUT_R0 + P.PITCH_A_STRUT_DEPTH
    # On rear carriers (mirrored fore-aft), Motor A sits at 360 - 125 = 235 deg, where +v points toward Crank A
    # and -v points toward Motor B, so flip the asymmetric cheek thicknesses accordingly!
    if end == "front":
        v_lo, v_hi = -(P.PITCH_A_CHEEK_INNER + P.PITCH_A_CHEEK_NEG_T), P.PITCH_A_CHEEK_INNER + P.PITCH_A_CHEEK_POS_T
    else:
        v_lo, v_hi = -(P.PITCH_A_CHEEK_INNER + P.PITCH_A_CHEEK_POS_T), P.PITCH_A_CHEEK_INNER + P.PITCH_A_CHEEK_NEG_T
    pts = []
    for lo_c, hi_c in ((v_lo, -P.PITCH_A_CHEEK_INNER), (P.PITCH_A_CHEEK_INNER, v_hi)):
        for ru in np.linspace(P.PITCH_A_CHEEK_U0_HI, r_a1, 11):
            for rv in np.linspace(lo_c, hi_c, 3):
                pts.append(c + ru * u + rv * v)
    for ru in np.linspace(r_a1 - P.PITCH_A_REAR_TIE_DEPTH, r_a1, 5):
        for rv in np.linspace(v_lo, v_hi, 13):
            pts.append(c + ru * u + rv * v)
    return np.array(pts)


def joint_a_portal_bridge_samples(end: str) -> np.ndarray:
    """2D pitch-plane samples of Joint A's top portal cross-bridge (y = st_a.brg0..back)."""
    clock = P.pitch_motor_clock_deg(end, "A")
    c = _pol(R, clock)
    u = _pol(1.0, clock)
    v = np.array([-u[1], u[0]])
    if end == "front":
        v_lo, v_hi = -(P.PITCH_A_CHEEK_INNER + P.PITCH_A_CHEEK_NEG_T), P.PITCH_A_CHEEK_INNER + P.PITCH_A_CHEEK_POS_T
    else:
        v_lo, v_hi = -(P.PITCH_A_CHEEK_INNER + P.PITCH_A_CHEEK_POS_T), P.PITCH_A_CHEEK_INNER + P.PITCH_A_CHEEK_NEG_T
    return np.array([
        c + ru * u + rv * v
        for ru in np.linspace(P.PITCH_A_PORTAL_U0, P.PITCH_A_PORTAL_U1, 5)
        for rv in np.linspace(v_lo, v_hi, 15)
    ])


def plane_clearances(end: str, links: list):
    worst_link, worst_rope = (99.0, "none"), (99.0, "none")
    strands = rope_strand_segments(end)
    st_a, st_b = pitch_stations("A"), pitch_stations("B")
    y_col0 = P.CRANK_B_Y0 + P.LINK_THICK + P.PITCH_COLLAR_CLEAR
    a_col = np.radians(np.arange(0.0, 360.0, 10.0))
    collar_pts = np.array([[P.PITCH_COLLAR_OD / 2 * math.cos(t), P.PITCH_COLLAR_OD / 2 * math.sin(t)] for t in a_col])
    components = [
        ("strut bridge A-B", P.PITCH_MOTOR_PLATE_Y1, st_a["back"], bridge_samples(end)),
        ("joint B low cheek shoulders", P.PITCH_MOTOR_PLATE_Y1, P.CARRIER_PITCH_BOSS_Y1, joint_b_low_cheek_samples(end)),
        ("outboard boss-motor webs", P.PITCH_MOTOR_PLATE_Y1, P.CARRIER_PITCH_BOSS_Y1, outboard_web_samples(end)),
        ("joint A cheek gussets", P.CARRIER_PITCH_BOSS_Y1, st_a["back"], joint_a_gusset_samples(end)),
        ("joint A portal cross-bridge", st_a["brg0"], st_a["back"], joint_a_portal_bridge_samples(end)),
        ("joint B cheek gussets", P.CARRIER_PITCH_BOSS_Y1, st_b["back"], joint_b_gusset_samples(end)),
        ("joint B portal cross-bridge", st_b["brg0"], st_b["back"], joint_b_portal_bridge_samples(end)),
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
    import argparse

    ap = argparse.ArgumentParser(description="Build and self-check dog1 carriers.")
    ap.add_argument("--voxel", type=float, default=2.0, help="Q6 FEA voxel size in mm (default 2.0; 4/3 = 1.3333 for exact 3-el plate refinement)")
    ap.add_argument("--check-refinement", action="store_true", help="also run FL at h=4/3 mm and assert every gated h=2.0 A+ key >= h=4/3 value (OPUS-R10-8)")
    cli_args = ap.parse_args()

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
    fea_gates: dict[str, bool] = {}
    fl_b_metrics: dict[str, float] | None = None
    for side in SIDES:
        stag = "FL" if side > 0 else "FR"
        ctx_s = _carrier_fea_setup(fronts[side], cli_args.voxel, side)
        m_a = joint_a_strut_metrics(fronts[side], voxel_mm=cli_args.voxel, side=side, _ctx=ctx_s)
        m_b = joint_b_strut_metrics(fronts[side], voxel_mm=cli_args.voxel, side=side, _ctx=ctx_s)
        if side == 1:
            fl_b_metrics = m_b
        print(f"{stag} joint A 693 exact-volume 3D Q6 FEA (h={m_a['voxel_mm']:.1f} mm, {int(m_a['elements'])} hex, "
              f"V_vox/V_cad={m_a['vox_vol_ratio']:.3f}): "
              f"pad k_u={m_a['stiffness_n_per_mm']:.1f} k_v={m_a['stiffness_v_n_per_mm']:.1f} "
              f"k_min={m_a['stiffness_dir_min_n_per_mm']:.1f} N/mm (0.75x printed={m_a['stiffness_printed_dir_min_n_per_mm']:.1f}), "
              f"GP VM pre={m_a['stress_preload_gp_mpa']:.1f} / work={m_a['stress_working_gp_mpa']:.1f} / "
              f"land={m_a['stress_landing_gp_mpa']:.1f} MPa (p99.5={m_a['stress_landing_p995_gp_mpa']:.1f})")
        print(f"{stag} joint B 693 exact-volume 3D Q6 FEA (h={m_b['voxel_mm']:.1f} mm, {int(m_b['elements'])} hex, "
              f"V_vox/V_cad={m_b['vox_vol_ratio']:.3f}): "
              f"pad k_u={m_b['stiffness_n_per_mm']:.1f} k_v={m_b['stiffness_v_n_per_mm']:.1f} "
              f"k_min={m_b['stiffness_dir_min_n_per_mm']:.1f} N/mm (0.75x printed={m_b['stiffness_printed_dir_min_n_per_mm']:.1f}), "
              f"GP VM pre={m_b['stress_preload_gp_mpa']:.1f} / work={m_b['stress_working_gp_mpa']:.1f} / "
              f"land={m_b['stress_landing_gp_mpa']:.1f} MPa (p99.5={m_b['stress_landing_p995_gp_mpa']:.1f}); "
              f"boss-fixed 0.75x collapse pre={m_b['boss_drum_collapse_printed_preload_mm']:.3f} / "
              f"B-land={m_b['boss_flange_collapse_printed_landing_mm']:.3f} / "
              f"A+B-flange-land={m_b['boss_combined_ab_flange_printed_landing_mm']:.3f} "
              f"(+DrumB flex={m_b['boss_combined_ab_flange_total_clamped_mm']:.3f}/{m_b['boss_combined_ab_flange_total_pinned_mm']:.3f}) / "
              f"JointA-pre={m_b['boss_joint_a_flange_printed_preload_mm']:.3f} / "
              f"JointA-land={m_b['boss_joint_a_flange_printed_landing_mm']:.3f} mm "
              f"(VM={m_b['boss_stress_landing_gp_mpa']:.1f} MPa, p99.5={m_b['boss_stress_landing_p995_gp_mpa']:.1f}, "
              f"tilt={m_b['boss_pad_tilt_preload_deg']:.2f}/{m_b['boss_pad_tilt_landing_deg']:.2f} deg); "
              f"outer-groove +/-{m_b['outer_groove_offset_mm']:.1f} mm monolithic 3D+1D (m_eq_res={m_b['outer_groove_coupled_moment_eq_res_nmm']:.2e} N*mm, "
              f"slip_conv={int(m_b['outer_groove_slip_converged'])}, viol={m_b['outer_groove_slip_max_viol_mm']:.1e} mm, "
              f"A+ Drum B: clamped={m_b['boss_combined_ab_outer_groove_a_pos_out_coupled_clamped_total_mm']:.3f}/"
              f"slip05={m_b['boss_combined_ab_outer_groove_a_pos_out_coupled_clamped_slip05_total_mm']:.3f}, "
              f"elast20k={m_b['boss_combined_ab_outer_groove_a_pos_out_coupled_elast20k_total_mm']:.3f}/"
              f"slip05={m_b['boss_combined_ab_outer_groove_a_pos_out_coupled_elast20k_slip05_total_mm']:.3f}, "
              f"series={m_b['boss_combined_ab_outer_groove_a_pos_out_coupled_series_total_mm']:.3f}/"
              f"slip025={m_b['boss_combined_ab_outer_groove_a_pos_out_coupled_series_slip025_total_mm']:.3f}/"
              f"slip05={m_b['boss_combined_ab_outer_groove_a_pos_out_coupled_series_slip05_total_mm']:.3f}, "
              f"pinned={m_b['boss_combined_ab_outer_groove_a_pos_out_static_pinned_total_mm']:.3f}/"
              f"slip05={m_b['boss_combined_ab_outer_groove_a_pos_out_static_pinned_slip05_total_mm']:.3f} mm; "
              f"backwall-sens A+ Drum B: series={m_b['boss_combined_ab_outer_groove_backwall_a_pos_out_series_total_mm']:.3f}/"
              f"slip05={m_b['boss_combined_ab_outer_groove_backwall_a_pos_out_series_slip05_total_mm']:.3f}, "
              f"pinned={m_b['boss_combined_ab_outer_groove_backwall_a_pos_out_static_pinned_total_mm']:.3f}/"
              f"slip025={m_b['boss_combined_ab_outer_groove_backwall_a_pos_out_static_pinned_slip025_total_mm']:.3f}/"
              f"slip05={m_b['boss_combined_ab_outer_groove_backwall_a_pos_out_static_pinned_slip05_total_mm']:.3f} mm; "
              f"A+ Drum A: series={m_b['boss_combined_ab_outer_groove_a_pos_out_coupled_series_drum_a_total_mm']:.3f}/"
              f"pinned={m_b['boss_combined_ab_outer_groove_a_pos_out_static_pinned_drum_a_total_mm']:.3f}/"
              f"slip05={m_b['boss_combined_ab_outer_groove_a_pos_out_static_pinned_slip05_drum_a_total_mm']:.3f}, "
              f"bw_pinned={m_b['boss_combined_ab_outer_groove_backwall_a_pos_out_static_pinned_drum_a_total_mm']:.3f}/"
              f"slip05={m_b['boss_combined_ab_outer_groove_backwall_a_pos_out_static_pinned_slip05_drum_a_total_mm']:.3f} mm, "
              f"R693_A={m_b['boss_combined_ab_outer_groove_coupled_clamped_max_r693_a_n']:.1f}/"
              f"{m_b['boss_combined_ab_outer_groove_coupled_series_max_r693_a_n']:.1f}/"
              f"{m_b['boss_combined_ab_outer_groove_static_pinned_max_r693_a_n']:.1f} N); "
              f"bridge_base={100*m_b['bridge_base_supported_frac']:.0f}%, "
              f"|u_b.n|=[{m_b['min_brace_normal_dot_ub']:.3f},{m_b['max_brace_normal_dot_ub']:.3f}]")
        for g_k, g_ok in carrier_fea_gate_checks(m_a, m_b).items():
            fea_gates[f"{stag}: {g_k}"] = g_ok
    if cli_args.check_refinement and fl_b_metrics is not None:
        from pathlib import Path

        m_b_43 = joint_b_strut_metrics(fronts[1], voxel_mm=4.0 / 3.0, side=1)
        k_th_b1_kn = m_b_43["outer_groove_motor_plate_k_theta_b1_nmm_per_rad"] / 1000.0
        k_th_a1_kn = m_b_43["outer_groove_motor_plate_k_theta_a1_nmm_per_rad"] / 1000.0
        c_cl_43 = m_b_43["boss_combined_ab_outer_groove_a_pos_out_coupled_clamped_total_mm"]
        c_sr_43 = m_b_43["boss_combined_ab_outer_groove_a_pos_out_coupled_series_total_mm"]
        bw_sr_43 = m_b_43["boss_combined_ab_outer_groove_backwall_a_pos_out_series_total_mm"]
        bw_ps5_43 = m_b_43["boss_combined_ab_outer_groove_backwall_a_pos_out_static_pinned_slip05_total_mm"]
        root_dir = Path(__file__).resolve().parent.parent
        dec_txt = (root_dir / "docs" / "decisions.md").read_text()
        rr_txt = " ".join((root_dir / "docs" / "rope_routing.md").read_text().split())
        ref_doc_ok = (
            f"k_theta_B1 = {k_th_b1_kn:.1f} / k_theta_A1 = {k_th_a1_kn:.1f} kN*mm/rad" in dec_txt
            and f"{c_cl_43:.3f}-{c_sr_43:.3f} mm" in dec_txt
            and f"{bw_sr_43:.3f} mm" in dec_txt
            and f"{bw_ps5_43:.3f} mm" in dec_txt
            and f"{c_cl_43:.3f}-{bw_ps5_43:.3f} mm" in rr_txt
        )
        ref_ok = (
            m_b_43["outer_groove_slip_converged"] == 1.0
            and m_b_43["outer_groove_slip_max_viol_mm"] <= 1e-9
            and all(fl_b_metrics[k] >= m_b_43[k] for k in CARRIER_A_POS_GAP_KEYS)
            and ref_doc_ok
        )
        print(
            f"FL h=4/3 mm refinement ({int(m_b_43['elements'])} hex, V_vox/V_cad={m_b_43['vox_vol_ratio']:.4f}): "
            f"k_theta B1={k_th_b1_kn:.1f}/A1={k_th_a1_kn:.1f} kN*mm/rad, "
            f"A+ coupled={c_cl_43:.3f}-{c_sr_43:.3f} mm, "
            f"A+ backwall series={bw_sr_43:.3f} / pinned+slip05={bw_ps5_43:.3f} mm, "
            f"all4 backwall series={m_b_43['boss_combined_ab_outer_groove_backwall_all4_series_total_mm']:.3f}/"
            f"slip05={m_b_43['boss_combined_ab_outer_groove_backwall_all4_series_slip05_total_mm']:.3f} mm, "
            f"all4 pinned={m_b_43['boss_combined_ab_outer_groove_static_pinned_total_mm']:.3f}/"
            f"slip05={m_b_43['boss_combined_ab_outer_groove_static_pinned_slip05_total_mm']:.3f} mm, "
            f"doc_parity={ref_doc_ok}"
        )
        fea_gates["FL h=2.0 mm gated A+ keys conservatively bound exact-plate h=4/3 mm refinement & match docs (OPUS-R10-8 / OPUS-R14-1)"] = ref_ok
    geom = {
        "pitch boss radius differs from the ab/ad hub radius": abs(P.CARRIER_PITCH_BOSS_R - P.CARRIER_HUB_R) >= 0.5,
        "pitch shaft wall beyond the cross hole >= 4 mm":
            P.ABAD_AXIS_Y - P.ABAD_SHAFT_CROSS_HOLE_D / 2 - P.PITCH_SHAFT_Y0 >= 4.0,
        "carrier wall aft of the pitch shaft >= 3 mm": XH - P.HIP_SHAFT_D / 2 - P.CARRIER_X0 >= 3.0,
        "6801 seats, 57 mm bearing span & DIN 6799-9 aft E-clip land fit":
            P.ABAD_BOSS_TOTAL_L >= 2 * P.BEARING_6801[2] + 50.0 and P.ABAD_BEARING_SPAN >= 55.0
            and 13.6 <= P.CARRIER_6801_STEP_D <= P.BEARING_6801_INNER_LAND_D
            and P.ABAD_AFT_WASHER_OD <= P.BEARING_6801_INNER_LAND_D
            and (P.ABAD_BOSS_X0 - P.ABAD_SHAFT_X0 - P.ABAD_AFT_WASHER_T - P.ABAD_ECLIP_GROOVE_W) >= P.ABAD_ECLIP_LAND_MIN - 1e-9,
        **fea_gates,
    }
    hip = hip_block_front().val()
    for side in SIDES:
        tag = "left " if side > 0 else "right"
        d_motor = min(abad_drum(side).distance(pitch_motor_envelope(side, j)) for j in JOINTS)
        print(f"{tag} carrier: ab/ad drum plane x {P.abad_drive(side)['drum_x0']:.1f}, ab/ad drum to pitch motors {d_motor:.2f} mm")
        geom[f"{tag} ab/ad drum clears the pitch motors by >= 1.5 mm"] = d_motor >= P.ABAD_DRUM_MOTOR_CUT - 0.5
        front, plane = fronts[side].val(), abad_drum_plane(side)
        c_ab, h_ab = P.abad_drum_sector(side)
        inside_ab = lambda x, y, z, _f=front, _p=plane: _f.isInside(_p.toWorldCoords((x, y, z)))
        ends = termination_checks(inside_ab, c_ab, h_ab)
        hx_ab = hex_socket_wall_checks(inside_ab, c_ab, h_ab)
        ends["all 6 hex-socket walls & -s collar intact on both ends"] = all(
            h["intact_count"] == 6 and h["collar_intact_count"] == 6 and h["axial_insert_clear"]
            for h in hx_ab.values()
        )
        geom.update({f"{tag} ab/ad drum {k}": ok for k, ok in ends.items()})
        jack, fixed = abad_tensioner_clearances(side)
        print(f"{tag} ab/ad screw hardware to the pitch motors: jackscrew end {jack:.2f} mm over the travel, "
              f"fixed end {fixed:.2f} mm drawn fully in")
        geom[f"{tag} ab/ad screw hardware clears the pitch motors"] = min(jack, fixed) >= P.TENSIONER_CLEAR
        d_rope3d, who_rope3d = min_pitch_rope_clearance_mm(side, fronts[side])
        print(f"{tag} carrier 3D pitch rope clearance: {d_rope3d:.2f} mm ({who_rope3d})")
        geom[f"{tag} carrier clears 3D pitch ropes by >= {P.ROPE_STRAND_MARGIN} mm"] = d_rope3d >= P.ROPE_STRAND_MARGIN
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
