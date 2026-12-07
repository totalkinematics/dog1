"""Capstan transmission parts: the small (motor) drum and the pitch large drums.

Every dimension comes from cad/parameters.py. The small drum is a smooth core
whose radius puts the rope centreline on CAPSTAN_SMALL_DRUM_D_EFF. A large
drum is a sector whose rim groove puts the rope centreline on
CAPSTAN_LARGE_DRUM_D_EFF. Both rope ends terminate on the large drum, each turned
round the rounded end of the rim and clamped on an M3 jackscrew through an end
block: one end stays fixed, the other tensions (tensioner_layout()).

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
    (extended by hub_ext on joint B with a stepped 16 mm upper hub and deep 5 mm
    shaft bore to eliminate notched inter-layer Z-bending, CARBON-R3-5), flange,
    rope core, flange, dowel boss. A blind 5 mm bore takes the motor shaft; a
    3 mm steel dowel pressed into the boss runs in a 693 bearing on a bracket (decisions D14)."""
    ft = P.SMALL_DRUM_FLANGE_T
    hub_len = P.SMALL_DRUM_HUB_LEN + hub_ext
    core_len = P.SMALL_DRUM_WRAPS * P.ROPE_GROOVE_PITCH
    total = P.small_drum_length(hub_ext)
    if hub_ext > 0.0:
        step_z = P.SMALL_DRUM_B_HUB_STEP_Z
        drum = (
            cq.Workplane("XY")
            .circle(P.SMALL_DRUM_HUB_D / 2).extrude(step_z)
            .faces(">Z").workplane().circle(P.SMALL_DRUM_B_HUB_UPPER_D / 2).extrude(hub_len - step_z)
            .faces(">Z").workplane().circle(P.SMALL_DRUM_FLANGE_D / 2).extrude(ft)
            .faces(">Z").workplane().circle(P.SMALL_DRUM_CORE_D / 2).extrude(core_len)
            .faces(">Z").workplane().circle(P.SMALL_DRUM_FLANGE_D / 2).extrude(ft)
            .faces(">Z").workplane().circle(P.SMALL_DRUM_BOSS_D / 2).extrude(P.SMALL_DRUM_BOSS_L)
        )
        bore_depth = P.SMALL_DRUM_B_BORE_DEPTH
    else:
        drum = (
            cq.Workplane("XY")
            .circle(P.SMALL_DRUM_HUB_D / 2).extrude(hub_len)
            .faces(">Z").workplane().circle(P.SMALL_DRUM_FLANGE_D / 2).extrude(ft)
            .faces(">Z").workplane().circle(P.SMALL_DRUM_CORE_D / 2).extrude(core_len)
            .faces(">Z").workplane().circle(P.SMALL_DRUM_FLANGE_D / 2).extrude(ft)
            .faces(">Z").workplane().circle(P.SMALL_DRUM_BOSS_D / 2).extrude(P.SMALL_DRUM_BOSS_L)
        )
        bore_depth = P.SMALL_DRUM_BORE_DEPTH
    bore = cq.Solid.makeCylinder(
        (P.SMALL_DRUM_BORE_D + 2 * P.PRESS_FIT) / 2, bore_depth,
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


def small_drum_b_bending_stress_mpa(f_landing_n: float = 340.5, k_t: float = 2.28) -> tuple[float, float]:
    """Nominal and Peterson-notched (K_t = 2.28) rotating inter-layer sigma_zz bending stress (MPa) at
    capstan_small_drum_b's 1.4 mm rope cross hole under D50 hard-landing resultant load, with a continuous
    5 mm hardened silver-steel shaft seated to SMALL_DRUM_B_BORE_DEPTH - 0.5 mm (D36a / CARBON-R3-5)."""
    ext_b = P.SMALL_DRUM_B_HUB_EXT
    z_anchor = small_drum_core_mid(ext_b)
    z_shaft_end = P.SMALL_DRUM_B_BORE_DEPTH - 0.5
    z_brg = P.small_drum_length(ext_b) + P.OUTBOARD_BEARING_GAP + P.BEARING_693[2] / 2
    span = z_brg - z_shaft_end
    a_arm = z_anchor - z_shaft_end
    b_arm = z_brg - z_anchor
    m_core = f_landing_n * a_arm * b_arm / span
    d_core = P.SMALL_DRUM_CORE_D
    i_net = math.pi * (d_core ** 4) / 64.0 - P.ROPE_HOLE_D * (d_core ** 3) / 12.0
    s_net = i_net / (d_core / 2.0)
    sigma_nom = m_core / s_net
    return sigma_nom, k_t * sigma_nom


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
        and P.SMALL_DRUM_B_BORE_DEPTH >= P.SMALL_DRUM_HUB_LEN + ext_b + P.SMALL_DRUM_FLANGE_T
        and P.SMALL_DRUM_SHAFT_ENGAGE == P.MOTOR_SHAFT_LEN - t - gap,
        "set screw bears on the shaft": P.SMALL_DRUM_SET_SCREW_Z + P.M3_TAP_D / 2 <= P.SMALL_DRUM_SHAFT_ENGAGE
        and P.SMALL_DRUM_SET_SCREW_Z + P.M3_TAP_D / 2 <= P.SMALL_DRUM_HUB_LEN,
        "dowel passes through the 693": P.SMALL_DRUM_DOWEL_PROTRUSION >= P.BEARING_693[2] + P.OUTBOARD_BEARING_GAP,
    }
    for side, tag in ((1, "left"), (-1, "right")):
        dv = P.abad_drive(side)
        core = dv["plate_inner_x"] - dv["facing"] * (gap + small_drum_core_mid(0.0))
        checks[f"{tag} ab/ad drum core on its rope plane"] = abs(core - dv["rope_x"]) < 1e-6
    for label, ext, bd in (("A", 0.0, P.SMALL_DRUM_BORE_DEPTH), ("B", ext_b, P.SMALL_DRUM_B_BORE_DEPTH)):
        total = P.small_drum_length(ext)
        dowel0 = total - P.SMALL_DRUM_DOWEL_PRESS_DEPTH
        anchor = small_drum_core_mid(ext)
        checks[f"drum {label}: wall between bore and dowel >= 2 mm"] = dowel0 - bd >= 2.0
        checks[f"drum {label}: anchor hole clear of bore and dowel"] = (
            anchor - P.ROPE_HOLE_D / 2 - bd >= 0.5
            and dowel0 - (anchor + P.ROPE_HOLE_D / 2) >= 0.5
        )
    _nom, notched = small_drum_b_bending_stress_mpa()
    checks["drum B D50 notched inter-layer sigma_zz <= 12 MPa (extended 5 mm shaft)"] = notched <= 12.0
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


def tensioner_layout() -> dict:
    """Jackscrew geometry in the block frame, the same at every large drum end (D13;
    review 2026-12-01, D1M-2). s runs along the screw from the block centre, + toward the
    sector centre; n is the distance from the drum axis along the block's radial line.
    Values are at full slack, clamp nut TENSIONER_TRAVEL off the block; tensioning moves
    the screw, its head and the clamp by up to +TENSIONER_TRAVEL."""
    L, w, tr = P.TENSIONER_BLOCK_L, P.TENSIONER_WASHER_T, P.TENSIONER_TRAVEL
    r_in = P.LARGE_DRUM_RIM_R - P.LARGE_DRUM_RIM_BAND
    # under the head: both rope turns may stack between the washers (TENSIONER_ROPE_LAYERS; Neon re-check
    # 2026-12-02, dog1-hardware-1 F3: the layout kept one layer after the screw length counted two)
    head = -L / 2 - tr - P.M3_NUT_THICK - 2 * w - P.TENSIONER_ROPE_LAYERS * P.ROPE_DIAMETER
    head_top = head - P.TENSIONER_HEAD_H
    nylock_end = L / 2 + w + P.TENSIONER_NYLOCK_H
    tail = head + P.tensioner_screw_length()
    below = P.M3_NUT_AF / 2 + P.TENSIONER_SPANNER_JAW     # a spanner jaw under a nut
    # On the screw at full slack: (s from, s to, radius about the axis, moves with the screw).
    hardware = [
        (head_top, head, P.M3_NUT_AF / math.sqrt(3), True),           # hex head
        (head, -L / 2 - tr, P.TENSIONER_WASHER_D / 2, True),          # washers, rope, clamp nut
        (L / 2, nylock_end, below, False),                            # washer, nylon-insert nut, a spanner
        (nylock_end, tail, P.M3_CLEAR / 2, True),                     # tail
    ]
    # Highest screw axis that keeps all of it AND a 5.5 mm open-end spanner jaw (`below`) on the hex head,
    # clamp nut and nylock nut TENSIONER_CLEAR inside the rim over the full travel (Audit 2026-12-07,
    # DOG1-CAD-BOM-DOCS-7). Also leaves >= a rope diameter above the head-side washer's rim (D55).
    r_ok = r_in - P.TENSIONER_CLEAR
    rim_radii = (
        below,
        max(P.TENSIONER_WASHER_D / 2 + P.ROPE_DIAMETER, below),
        below,
        P.M3_CLEAR / 2,
    )
    axis_r = min(math.sqrt(r_ok ** 2 - s ** 2) - r_req
                 for (s0, s1, _rad, m), r_req in zip(hardware, rim_radii) for s in (s0, s1 + tr * m))
    # Dual-flank Z-channel anti-rotation capture at the full-slack hex head (NEON-R3-5): opposing walls at
    # z in [0, 1.60] and [7.40, 9.00] (5.80 mm gap: 0.15 mm/side on 5.50 mm AF max, 0.21 mm lock on ISO 4017
    # e_min = 6.01 mm even under 4.1 deg bore tilt, 2.40 mm clear of the 1.0 mm rope plane) span from the web
    # below the pocket all the way to the rim inner face so +n rope pull cannot cam the head out.
    antirot_s0 = head_top - 0.5
    antirot_s1 = head - 0.4
    antirot_z_gap = P.M3_NUT_AF + 2.0 * P.TENSIONER_ANTIROT_CLEAR
    antirot_z0 = (P.LARGE_DRUM_RIM_THICK - antirot_z_gap) / 2.0
    antirot_z1 = (P.LARGE_DRUM_RIM_THICK + antirot_z_gap) / 2.0
    antirot_n_floor = axis_r - P.M3_NUT_AF / math.sqrt(3) - 0.12
    # The rim ends in a half-round cap above the head, so the rope comes off it toward the clamp.
    # Flush with the rim's outer face, so its groove carries on from the rim groove; 0.1 mm off
    # its inner face, where the pocket below would otherwise touch it.
    cap_r = P.LARGE_DRUM_RIM_BAND / 2 - 0.1
    cap_c = P.LARGE_DRUM_RIM_R - cap_r
    cap_deg = math.degrees(math.asin(cap_r / cap_c))
    return {
        "axis_r": axis_r, "head": head, "head_top": head_top, "tail": tail, "below": below,
        "antirot": (antirot_s0, antirot_s1, antirot_z0, antirot_z1, antirot_n_floor),
        "hardware": hardware,
        # Pockets through the web, (s from, s to, depth below the axis): the clamp and its
        # travel; the nylon-insert nut and a spanner on it; the screw's tail.
        "pockets": [(-r_in, -L / 2, below), (L / 2, nylock_end + 0.5, below),
                    (nylock_end, tail + tr + 1.0 + P.tensioner_thin_stack_shift(), P.M3_CLEAR / 2 + 1.0)],
        "cap_r": cap_r, "cap_c": cap_c, "cap_deg": cap_deg,
        "block_deg": cap_deg + math.degrees(math.asin(-head_top / cap_c)),
    }


def hardware_span(lay: dict, t0: float = 0.0, t1: float = P.TENSIONER_TRAVEL) -> list:
    """(s from, s to, radius) the screw hardware sweeps while the screw is drawn in from t0 to t1 mm."""
    return [(s0 + t0 * m, s1 + t1 * m, rad) for s0, s1, rad, m in lay["hardware"]]


def _end_frame(centre_deg: float, half: float, end: int):
    """Block frame at one sector end (end +1 or -1): (s, n) -> drum (x, y), and the screw direction."""
    a = math.radians(centre_deg + end * (half - tensioner_layout()["block_deg"]))
    u = (math.cos(a), math.sin(a))
    t = (end * math.sin(a), -end * math.cos(a))
    return (lambda s, n: (n * u[0] + s * t[0], n * u[1] + s * t[1])), t


def _frame_box(xy, s0, s1, n0, n1, z0, z1) -> cq.Workplane:
    pts = [xy(s0, n0), xy(s1, n0), xy(s1, n1), xy(s0, n1)]
    return cq.Workplane("XY").workplane(offset=z0).polyline(pts).close().extrude(z1 - z0)


def _terminate(drum: cq.Workplane, centre_deg: float, half: float) -> cq.Workplane:
    """Rope terminations at both ends of a large drum sector (pitch and ab/ad): the rim ends
    in a grooved half-round cap the rope turns round; an end block with the screw bore;
    pockets through the web for the clamp and its travel on one side of the block and the
    nylon-insert nut, a spanner and the screw's tail on the other."""
    lay = tensioner_layout()
    t_rim, z_mid = P.LARGE_DRUM_RIM_THICK, P.LARGE_DRUM_RIM_THICK / 2
    r_in = P.LARGE_DRUM_RIM_R - P.LARGE_DRUM_RIM_BAND
    r_eff = P.CAPSTAN_LARGE_DRUM_D_EFF / 2
    L, r_s, r_c = P.TENSIONER_BLOCK_L, lay["axis_r"], lay["cap_c"]
    inside_rim = cq.Workplane("XY").workplane(offset=-2.0).circle(r_in).extrude(t_rim + 4.0)
    for end in (1, -1):
        # The rim stops on the cap's centre line; the half-round cap and its groove go beyond it.
        cap = math.radians(centre_deg + end * (half - lay["cap_deg"]))
        span = lay["cap_deg"] + 2.0
        beyond = _sector(P.LARGE_DRUM_RIM_R + 1.0, span / 2, t_rim + 2.0, -1.0,
                         centre_deg + end * (half - lay["cap_deg"] + span / 2))
        x, y = r_c * math.cos(cap), r_c * math.sin(cap)
        drum = drum.cut(beyond.cut(inside_rim)).union(
            cq.Workplane("XY").center(x, y).circle(lay["cap_r"]).extrude(t_rim).intersect(beyond))
        groove = cq.Solid.makeTorus(r_eff - r_c, P.ROPE_DIAMETER / 2 + 0.1).translate(cq.Vector(x, y, z_mid))
        drum = drum.cut(beyond.val().intersect(groove))
    bores = []
    ar_s0, ar_s1, ar_z0, ar_z1, ar_n_floor = lay["antirot"]
    z0_w, z1_w = (t_rim - P.LARGE_DRUM_WEB_THICK) / 2, (t_rim + P.LARGE_DRUM_WEB_THICK) / 2
    rim_tie_mask = cq.Workplane("XY").workplane(offset=-1.0).circle(r_in + 1.0).extrude(t_rim + 2.0)
    for end in (1, -1):
        xy, t = _end_frame(centre_deg, half, end)
        drum = drum.union(_frame_box(xy, -L / 2, L / 2, r_s - lay["below"], r_in + 0.5, 0.0, t_rim))
        for s0, s1, depth in lay["pockets"]:
            drum = drum.cut(_frame_box(xy, s0, s1, r_s - depth, r_in + 1.0, -1.0, t_rim + 1.0).intersect(inside_rim))
        # Dual-flank Z-channel walls (z=[0, ar_z0] & [ar_z1, t_rim]) bridged from web (-n) to rim (+n), plus
        # -n floor post tying both walls into the web below the hex head corners (zero cam-out; NEON-R3-5).
        for z_a, z_b in ((0.0, ar_z0), (ar_z1, t_rim)):
            drum = drum.union(_frame_box(xy, ar_s0, ar_s1, r_s - lay["below"] - 2.5, r_in + 0.5, z_a, z_b).intersect(rim_tie_mask))
        drum = drum.union(_frame_box(xy, ar_s0, ar_s1, r_s - lay["below"] - 2.5, ar_n_floor, 0.0, t_rim))
        drum = drum.union(_frame_box(xy, ar_s0, -14.0, r_s - lay["below"] - 2.5, r_s - lay["below"], z0_w, z1_w))
        x, y = xy(-L / 2 - 1.0, r_s)
        bores.append(cq.Solid.makeCylinder(P.M3_CLEAR / 2, L + 2.0, cq.Vector(x, y, z_mid), cq.Vector(t[0], t[1], 0)))
    for b in bores:
        drum = drum.cut(b)
    return drum


def termination_checks(inside, centre_deg: float, half: float, z_sign: float = 1.0) -> dict[str, bool]:
    """Both rope ends of a finished large drum, asked point by point (`inside(x, y, z)`):
    the screw passes the block, the block is solid round the bore, the screw hardware and a
    spanner on the nut are clear over the whole travel, and the rope's path along the rim
    groove onto the cap is open at full slack and full travel. Off the cap into the clamp the
    rope is asked by rope_surface_open (held, D55)."""
    lay = tensioner_layout()
    L, tr, r_s, r_c = P.TENSIONER_BLOCK_L, P.TENSIONER_TRAVEL, lay["axis_r"], lay["cap_c"]
    r_eff = P.CAPSTAN_LARGE_DRUM_D_EFF / 2
    zm = z_sign * P.LARGE_DRUM_RIM_THICK / 2
    out = {"jackscrew takes the stack": P.tensioner_screw_length() >= P.tensioner_stack_mm()}
    ring = [(math.cos(2 * math.pi * k / 8), math.sin(2 * math.pi * k / 8)) for k in range(8)]
    for end in (1, -1):
        xy, _ = _end_frame(centre_deg, half, end)
        tag = "upper end" if end > 0 else "lower end"

        def clear(pts):
            return not any(inside(*xy(s, n), zm + z_sign * dz) for s, n, dz in pts)

        out[f"{tag}: screw passes the block"] = clear(
            [(s, r_s + 1.4 * c, 1.4 * q) for s in (-L / 2 - 0.5, -L / 4, 0.0, L / 4, L / 2 + 0.5)
             for c, q in ring + [(0.0, 0.0)]])
        out[f"{tag}: block solid round the bore"] = all(
            inside(*xy(s, r_s + 2.7 * c), zm + z_sign * 2.7 * q) for s in (-L / 4, L / 4) for c, q in ring)
        # Screw hardware clear over the travel: at s <= antirot_s1 the dual-flank Z-channel intentionally
        # captures the hex head's +/-z corners (keeping +/-M3_NUT_AF/2 flats in Z and +/-corner in N clear).
        ar_s1 = lay["antirot"][1]
        hw_pts = []
        for s0, s1, rad in hardware_span(lay):
            for i in range(5):
                sv = s0 + 0.05 + (s1 - s0 - 0.1) * i / 4
                for c, q in ring:
                    if sv <= ar_s1 + 0.05:
                        dn = (rad - 0.1) * c
                        dz = min(abs((rad - 0.1) * q), P.M3_NUT_AF / 2 - 0.1) * (1.0 if q >= 0 else -1.0)
                        hw_pts.append((sv, r_s + dn, dz))
                    else:
                        hw_pts.append((sv, r_s + (rad - 0.1) * c, (rad - 0.1) * q))
        out[f"{tag}: screw hardware clear over the travel"] = clear(hw_pts)
        # 5.5 mm open-end spanner clearance on the rim (+n) side at the hex head and clamp nut even at full slack.
        spanner_rim_pts = [
            (sv, r_s + lay["below"] - 0.1, 0.0)
            for sv in (lay["head_top"] + 0.1, (lay["head_top"] + lay["head"]) / 2, lay["head"] - 0.1,
                       -L / 2 - tr - P.M3_NUT_THICK + 0.1, -L / 2 - tr - 0.1, -L / 2 - 0.2)
        ]
        out[f"{tag}: 5.5 mm spanner clears rim at hex head and clamp nut"] = clear(spanner_rim_pts)
        # Rope: along the rim groove onto the cap. Off the cap, over the head-side washer's rim and into the clamp it
        # crosses the rim's inner corner (its centre line by 0.005 mm at full travel, its surface by up to 0.5 mm):
        # rope_surface_open() asks that, held for the owner (D55; Neon re-check 2026-12-02, dog1-hardware-4 R4-2: a
        # coarse sampling of the centre line stepped over the crossing here).
        a_top = math.atan2(math.sqrt(r_c ** 2 - lay["head_top"] ** 2), lay["head_top"])
        rope = [(r_eff * math.cos(a_top - 0.02 * k), r_eff * math.sin(a_top - 0.02 * k), 0.0) for k in range(1, 10)]
        out[f"{tag}: rope path open along the groove onto the cap"] = clear(rope)
    # The rope's line into the clamp passes the screw's hex head: keep it off the head's corners, for the turn
    # next to the head and the one stacked on it, at full slack and full travel (Neon re-check 2026-12-02,
    # dog1-hardware-1 F3). In the block frame, the head spans head_top..head (moved by the travel), out to its
    # corners' radius about the screw axis.
    out["rope clears the screw head's corners"] = rope_head_clearance_mm() >= 0.3
    return out


def rope_into_clamp(lay: dict, layer: int, shift: float, k: int = 100) -> list[tuple[float, float]]:
    """The rope's centre line in the block frame from the top of the cap into the clamp, the screw drawn in by shift:
    round the cap, straight over the hex head to the head-side washer, over that washer's rim's corner, then a step
    along the screw to the turn's own layer and down between the washers to the screw. Neon re-check 2026-12-02,
    dog1-hardware-3 R3-1: the line used to end 0.5 mm inside the washer's rim, through its steel; dog1-hardware-4
    R4-2: one strand comes in, so both turns cross the rim's corner and step inside the gap."""
    d, r_c, r_s = P.ROPE_DIAMETER, lay["cap_c"], lay["axis_r"]
    rho = P.CAPSTAN_LARGE_DRUM_D_EFF / 2 - r_c              # rope centre line round the cap
    cs = lay["head_top"]
    cn = math.sqrt(r_c ** 2 - cs ** 2)                       # cap centre
    ks, kn = lay["head"] + P.TENSIONER_WASHER_T + shift, r_s + P.TENSIONER_WASHER_D / 2   # the washer rim's corner
    # one strand comes off the cap whichever turn it becomes: it crosses on the rim's corner, then steps along the screw
    # inside the gap to its turn (Neon re-check 2026-12-02, dog1-hardware-4 R4-2: the stacked turn was drawn 1 mm high)
    r2 = d / 2
    th = math.atan2(kn - cn, ks - cs) + math.asin((rho + r2) / math.hypot(ks - cs, kn - cn))   # heading off the cap
    a_top, a_off = math.atan2(cn, cs), th - math.pi / 2 + 2 * math.pi
    path = [(cs + rho * math.cos(a), cn + rho * math.sin(a)) for a in (a_top + (a_off - a_top) * i / k for i in range(k + 1))]
    ps, pn = path[-1]
    qs, qn = ks + r2 * math.cos(th + math.pi / 2), kn + r2 * math.sin(th + math.pi / 2)
    path += [(ps + (qs - ps) * i / k, pn + (qn - pn) * i / k) for i in range(1, k + 1)]
    path += [(ks + r2 * math.cos(a), kn + r2 * math.sin(a)) for a in ((th + math.pi / 2) * (1 - i / k) for i in range(1, k + 1))]
    bottom = r_s + P.TENSIONER_SCREW / 2 + d / 2
    s_turn = ks + d * (layer + 0.5)
    path += [(ks + r2 + (s_turn - ks - r2) * i / k, kn + (bottom - kn) * i / k) for i in range(1, k + 1)]
    return path


def rope_surface_open(
    inside, centre_deg: float, half: float, z_sign: float = 1.0, inset: float = 0.05
) -> dict[str, bool]:
    """The rope's surface, `inset` mm in, along rope_into_clamp() at both ends, both turns, full slack and full
    travel, asked against the drum point by point. At 0.05 mm it is not open: off the cap the rope's straight run
    crosses the rim's inner corner, an owner's decision (D55; Neon re-check 2026-12-02, dog1-hardware-3 R3-1,
    dog1-hardware-4 R4-2). ROPE_CORNER_BOUND bounds how far (dog1-hardware-5 R5-2)."""
    lay = tensioner_layout()
    zm = z_sign * P.LARGE_DRUM_RIM_THICK / 2
    rr = P.ROPE_DIAMETER / 2 - inset
    ring = [(math.cos(2 * math.pi * k / 8), math.sin(2 * math.pi * k / 8)) for k in range(8)]
    out = {}
    for end in (1, -1):
        xy, _ = _end_frame(centre_deg, half, end)
        for shift in (0.0, P.TENSIONER_TRAVEL):
            for layer in range(P.TENSIONER_ROPE_LAYERS):
                path = rope_into_clamp(lay, layer, shift, 100)
                pts = [(s + rr * c, n + rr * q, 0.0) for s, n in path for c, q in ring]
                pts += [(s, n, dz) for s, n in path for dz in (-rr, rr)]
                out[f"end {end}, turn {layer + 1}, drawn in {shift:g} mm"] = not any(
                    inside(*xy(s, n), zm + z_sign * dz) for s, n, dz in pts)
    return out


def rope_corner_overlap_mm(inside, centre_deg: float, half: float, z_sign: float = 1.0) -> float:
    """How far, radially toward the drum's axis, the rope's surface along rope_into_clamp() must move to leave the
    drum, at worst over both ends, both turns, full slack and full travel: the bound on rope_surface_open's held
    crossing of the rim's inner corner (Neon re-check 2026-12-02, dog1-hardware-5 R5-2)."""
    lay = tensioner_layout()
    zm = z_sign * P.LARGE_DRUM_RIM_THICK / 2
    rr = P.ROPE_DIAMETER / 2
    ring = [(math.cos(2 * math.pi * k / 16), math.sin(2 * math.pi * k / 16)) for k in range(16)]
    worst = 0.0
    for end in (1, -1):
        xy, _ = _end_frame(centre_deg, half, end)
        for shift in (0.0, P.TENSIONER_TRAVEL):
            for layer in range(P.TENSIONER_ROPE_LAYERS):
                for s, n in rope_into_clamp(lay, layer, shift, 100):
                    for c, q in ring:
                        ps, pn, dz = s + rr * c, n + rr * q, 0.0
                        if not inside(*xy(ps, pn), zm + z_sign * dz):
                            continue
                        lo, hi = 0.0, 2.0 * rr
                        z_pt = zm + z_sign * dz
                        while inside(*xy(ps, pn - hi), z_pt) and hi < 20.0 * rr:
                            lo = hi
                            hi *= 2.0
                        for _ in range(14):
                            mid = (lo + hi) / 2
                            lo, hi = (mid, hi) if inside(*xy(ps, pn - mid), z_pt) else (lo, mid)
                        worst = max(worst, hi)
    return worst


def rope_washer_bend_deg(shift: float = 0.0) -> float:
    """How far the turn next to the head turns over the head-side washer's rim, in degrees."""
    lay = tensioner_layout()
    p = rope_into_clamp(lay, 0, shift, 200)
    (s0, n0), (s1, n1) = p[200], p[201]
    return 90.0 + math.degrees(math.atan2(n1 - n0, s1 - s0))


def rope_head_clearance_mm() -> float:
    """Least gap from the rope's surface to the jackscrew's hex head corners, along the rope's path from the cap
    into the washer gap (rope_into_clamp), over both stacked turns and the whole travel (block frame, in the rope's
    plane)."""
    lay = tensioner_layout()
    r_s = lay["axis_r"]
    corner = P.M3_NUT_AF / math.sqrt(3)
    best = math.inf
    for shift in (0.0, P.TENSIONER_TRAVEL):
        for layer in range(P.TENSIONER_ROPE_LAYERS):
            path = rope_into_clamp(lay, layer, shift)
            h0, h1 = lay["head_top"] + shift, lay["head"] + shift
            for s, n in path:
                gap = math.hypot(max(h0 - s, 0.0, s - h1), max(abs(n - r_s) - corner, 0.0)) - P.ROPE_DIAMETER / 2
                best = min(best, gap)
    return best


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

    # Crank bolt heat-set insert holes, from the +Z (crank) face, with a coaxial M3 clearance bore through the
    # remaining hub so counterbored M3x10/M3x12 crank screws engage the full insert without bottoming out.
    r_bolt = P.CRANK_BOLT_CIRCLE_D / 2
    for ang in crank_bolt_angles_deg():
        a = math.radians(ang)
        bx, by = r_bolt * math.cos(a), r_bolt * math.sin(a)
        drum = drum.cut(
            cq.Workplane("XY").workplane(offset=t_rim - P.M3_INSERT_DEPTH)
            .center(bx, by)
            .circle(P.M3_INSERT_D / 2).extrude(P.M3_INSERT_DEPTH)
        )
        drum = drum.cut(
            cq.Workplane("XY").center(bx, by).circle(P.M3_CLEAR / 2).extrude(t_rim)
        )

    # Rope terminations: a fixed end and a jackscrew end, built the same (D13, D1M-2).
    return _terminate(drum, centre_deg, half)


def pitch_drum_centre_deg(corner: str, joint: str) -> float:
    """Sector centre in the drum sketch frame. Viewed from the crank face the
    clock sense is negative, so the motor sits at the crank arm minus the offset."""
    end = "front" if corner[0] == "F" else "rear"
    return P.CRANK_DRUM_CLOCK_DEG - P.pitch_drum_sector_offset_deg(end, joint)


def pitch_drum(corner: str, joint: str) -> cq.Workplane:
    wp = large_drum(pitch_drum_centre_deg(corner, joint), P.PITCH_DRUM_SECTOR_DEG)
    return wp if corner[1] == "L" else wp.mirror("XY")


def pitch_web_missing_mm3(corner: str, joint: str, drum=None) -> float:
    """PETG missing from a LARGE_DRUM_WEB_MIN band round each pitch-drum lightening hole, through the web:
    0 when every tensioner pocket, groove and hub feature stays at least LARGE_DRUM_WEB_MIN off the holes."""
    drum = pitch_drum(corner, joint).val() if drum is None else drum
    t_rim, tw = P.LARGE_DRUM_RIM_THICK, P.LARGE_DRUM_WEB_THICK
    r_in = P.LARGE_DRUM_RIM_R - P.LARGE_DRUM_RIM_BAND
    r_hc = (P.LARGE_DRUM_HUB_D / 2 + r_in) / 2
    hole_r = 0.55 * (r_in - P.LARGE_DRUM_HUB_D / 2) / 2
    centre = pitch_drum_centre_deg(corner, joint)
    half = P.PITCH_DRUM_SECTOR_DEG / 2
    z0 = (t_rim - tw) / 2 + 0.05 if corner[1] == "L" else -(t_rim + tw) / 2 + 0.05
    missing = 0.0
    for k in (-1, 0, 1):
        a = math.radians(centre + k * half / 2)
        band = (cq.Workplane("XY").workplane(offset=z0)
                .center(r_hc * math.cos(a), r_hc * math.sin(a))
                .circle(hole_r + P.LARGE_DRUM_WEB_MIN).circle(hole_r + 0.05).extrude(tw - 0.1)).val()
        missing += band.cut(drum).Volume()
    return missing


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
    lay = tensioner_layout()
    print(f"jackscrew: M3 x {P.tensioner_screw_length()} hex head for a {P.tensioner_stack_mm():.1f} mm stack, "
          f"axis at r {lay['axis_r']:.2f} mm, block {lay['block_deg']:.1f} deg in from the sector end")
    for c in CORNERS:
        for j in JOINTS:
            name = pitch_drum_name(c, j)
            s = built[name].val()
            ends = termination_checks(lambda x, y, z: s.isInside(cq.Vector(x, y, z)), pitch_drum_centre_deg(c, j),
                                      P.PITCH_DRUM_SECTOR_DEG / 2, 1.0 if c[1] == "L" else -1.0)
            ends[f"web keeps {P.LARGE_DRUM_WEB_MIN} mm round lightening holes"] = (
                pitch_web_missing_mm3(c, j, s) < 0.01
            )
            bad = [k for k, ok in ends.items() if not ok]
            print(f"{name}: rope terminations {'ok' if not bad else 'FAIL: ' + ', '.join(bad)}")
            failures += [f"{name} {k}" for k in bad]
    for check, ok in small_drum_checks().items():
        print(f"check {check}: {ok}")
        if not ok:
            failures.append(check)
    if failures:
        print("FAILED:", ", ".join(failures))
        sys.exit(1)
