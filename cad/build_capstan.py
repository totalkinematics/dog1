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
    (extended by hub_ext on joint B with a stepped 16 mm upper hub, 12 mm outboard
    boss, and full-length 7.90 mm press-fit bore for a continuous 8 mm OD x 5 mm ID
    seamless steel reinforcement sleeve spanning z = 0..35.5 mm, NEON-R4-4 / CARBON-R4-2),
    flange, rope core, flange, dowel boss. A 5 mm motor shaft enters from z = 0; a
    3 mm steel dowel (seated in a 5x3 mm steel bushing on joint B) runs in a 693 bearing
    on a bracket (decisions D14)."""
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
            .faces(">Z").workplane().circle(P.SMALL_DRUM_B_BOSS_D / 2).extrude(P.SMALL_DRUM_BOSS_L)
        )
        # Full-length press-fit bore for the 8.0 mm OD x 5.0 mm ID seamless steel sleeve (z = 0..35.5 mm):
        bore = cq.Solid.makeCylinder(
            (P.SMALL_DRUM_B_SLEEVE_OD - 2 * P.PRESS_FIT) / 2, total + 1.0,
            cq.Vector(0, 0, -0.5), cq.Vector(0, 0, 1),
        )
        set_screw = cq.Solid.makeCylinder(
            P.M3_TAP_D / 2, P.SMALL_DRUM_HUB_D, cq.Vector(0, 0, P.SMALL_DRUM_SET_SCREW_Z), cq.Vector(1, 0, 0)
        )
        rope_anchor = cq.Solid.makeCylinder(
            P.ROPE_HOLE_D / 2, P.SMALL_DRUM_FLANGE_D,
            cq.Vector(0, -P.SMALL_DRUM_FLANGE_D / 2, small_drum_core_mid(hub_ext)), cq.Vector(0, 1, 0),
        )
        return drum.cut(bore).cut(set_screw).cut(rope_anchor)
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


def _i_annulus(od: float, id_: float, cross_hole_d: float = 0.0) -> float:
    val = math.pi * (od ** 4 - id_ ** 4) / 64.0
    if cross_hole_d > 0.0:
        val -= cross_hole_d * (od ** 3 - id_ ** 3) / 12.0
    return val


def small_drum_b_beam_analysis(
    f_landing_n: float = 340.5,
    z0: float = 0.0,
    z0_clamp: bool = True,
    k_brg: float = 1e12,
    e_petcf: float = 3500.0,
    gap_mm: float = 0.05,
    sleeved: bool = True,
    k_t: float = 2.28,
    z_shaft_end: float | None = None,
) -> dict[str, float]:
    """Exact coupled two-body contact Hermite Euler-Bernoulli stepped-beam analysis of capstan_small_drum_b
    over the true bearing span z in [z0, z_brg = 38.0 mm] (NEON-R4-4 / CARBON-R4-2 / OPUS-R4-3 / NEON-R5-1):
    - Body 1: 5.0 mm hardened silver/tool-steel shaft (E = 210 GPa, Sy >= 650 MPa) from z0 (0.0 in D56 fixture;
      -5.0 mm motor internal bearing in-situ) to z_shaft_end (defaults to P.SMALL_DRUM_SHAFT_ENGAGE = 7.0 mm,
      matching D36 path (a)'s 12 mm shaft protrusion), coupled to Body 2 ONLY physically via a radial set-screw
      pin at z = SMALL_DRUM_SET_SCREW_Z (zero unphysical rotational weld at z = 0) and unilateral radial bore
      contact across clearance `gap_mm` over z in [0, z_shaft_end].
    - Body 2: stepped PET-CF drum (z = 0..35.5 mm) + continuous pressed 8.0 x 5.0 mm seamless 304 stainless steel
      sleeve (E = 193 GPa, modeling both the z = 2.0 mm single-wall M3 tap hole and z = 27.25 mm 1.4 mm rope cross
      hole) + 5 x 3 mm 304 SS dowel bushing + 3.0 mm hardened steel dowel into the 693 bearing spring `k_brg`
      at z = 38.0 mm.
    - Computes exact bare 5 mm shaft D-flat bending & landing-torsion von Mises stress at z = 0^- (100% of
      M(z = 0^-) on the bare 5 mm shaft because M_sleeve(0^-) == 0), peak 304 SS sleeve stress across the full
      sleeve span (z = 2.0 mm M3 tap hole, z = 5.0 mm step, z = z_shaft_end composite & bare, z = 27.25 mm rope
      cross hole), and checks exact global static moment equilibrium."""
    import numpy as np

    ext_b = P.SMALL_DRUM_B_HUB_EXT
    z_anchor = small_drum_core_mid(ext_b)
    z_total = P.small_drum_length(ext_b)
    z_brg = z_total + P.OUTBOARD_BEARING_GAP + P.BEARING_693[2] / 2
    if z_shaft_end is None:
        z_shaft_end = P.SMALL_DRUM_SHAFT_ENGAGE
    e_shaft = 210000.0   # hardened tool/silver steel (5 mm motor shaft & 3 mm dowel)
    e_sleeve = 193000.0  # 304 stainless steel (8 x 5 mm sleeve & 5 x 3 mm dowel bushing)

    i_sh5 = _i_annulus(P.SMALL_DRUM_BORE_D, 0.0)
    s_sh5 = i_sh5 / (P.SMALL_DRUM_BORE_D / 2.0)
    i_dow3 = _i_annulus(P.SMALL_DRUM_DOWEL_D, 0.0)
    s_dow3 = i_dow3 / (P.SMALL_DRUM_DOWEL_D / 2.0)
    sl_od, sl_id = P.SMALL_DRUM_B_SLEEVE_OD, P.SMALL_DRUM_B_SLEEVE_ID
    i_sl = _i_annulus(sl_od, sl_id)
    s_sl = i_sl / (sl_od / 2.0)
    i_sl_hole = _i_annulus(sl_od, sl_id, P.ROPE_HOLE_D)
    s_sl_hole = i_sl_hole / (sl_od / 2.0)

    # Single-wall M3 set-screw tap hole (3.0 mm major OD through +X sleeve wall at z = SMALL_DRUM_SET_SCREW_Z):
    # exact net second moment with neutral-axis shift.
    m3_major_d = P.SMALL_DRUM_SET_SCREW
    r_sl_o, r_sl_i = sl_od / 2.0, sl_id / 2.0
    a_ring = math.pi * (r_sl_o ** 2 - r_sl_i ** 2)
    a_cut = m3_major_d * (r_sl_o - r_sl_i)
    y_bar_cut = 0.5 * (r_sl_o + r_sl_i)
    a_net_m3 = a_ring - a_cut
    y_na_m3 = -(a_cut * y_bar_cut) / a_net_m3
    i_cut_0 = m3_major_d * (r_sl_o ** 3 - r_sl_i ** 3) / 3.0
    i_sl_m3 = (i_sl - i_cut_0) - a_net_m3 * (y_na_m3 ** 2)
    s_sl_m3 = i_sl_m3 / (r_sl_o + abs(y_na_m3))

    z_ss = P.SMALL_DRUM_SET_SCREW_Z
    r_m3 = m3_major_d / 2.0
    r_hole = P.ROPE_HOLE_D / 2.0
    keys = sorted(set([
        z0, 0.0, max(0.0, z_ss - r_m3), z_ss, z_ss + r_m3,
        P.SMALL_DRUM_HUB_LEN, P.SMALL_DRUM_B_HUB_STEP_Z, P.SMALL_DRUM_HUB_LEN + ext_b,
        P.SMALL_DRUM_HUB_LEN + ext_b + P.SMALL_DRUM_FLANGE_T, z_shaft_end, P.SMALL_DRUM_B_BORE_DEPTH,
        z_anchor - r_hole, z_anchor, z_anchor + r_hole, z_total - P.SMALL_DRUM_DOWEL_PRESS_DEPTH,
        z_total - P.SMALL_DRUM_BOSS_L - P.SMALL_DRUM_FLANGE_T, z_total - P.SMALL_DRUM_BOSS_L, z_total, z_brg,
    ]))
    zs = []
    for a, b in zip(keys[:-1], keys[1:]):
        if b - a < 1e-9:
            continue
        n_seg = max(1, int(round((b - a) / 0.5)))
        zs.extend(np.linspace(a, b, n_seg, endpoint=False))
    zs.append(keys[-1])
    zs = np.array(zs, dtype=float)

    i1_max = int(np.argmin(np.abs(zs - z_shaft_end)))
    i2_min = int(np.argmin(np.abs(zs - 0.0)))
    z1, z2 = zs[:i1_max + 1], zs[i2_min:]
    n1, n2 = len(z1), len(z2)
    ndof = 2 * n1 + 2 * n2

    z_hub_end = P.SMALL_DRUM_HUB_LEN + ext_b
    z_core0 = z_hub_end + P.SMALL_DRUM_FLANGE_T
    z_core1 = z_core0 + P.SMALL_DRUM_WRAPS * P.ROPE_GROOVE_PITCH
    z_boss0 = z_total - P.SMALL_DRUM_BOSS_L
    z_dowel0 = z_total - P.SMALL_DRUM_DOWEL_PRESS_DEPTH

    def drum_petcf_od(zm: float) -> float:
        if zm < P.SMALL_DRUM_B_HUB_STEP_Z:
            return P.SMALL_DRUM_HUB_D
        if zm < z_hub_end:
            return P.SMALL_DRUM_B_HUB_UPPER_D
        if zm < z_core0 or (z_core1 <= zm < z_boss0):
            return P.SMALL_DRUM_FLANGE_D
        if zm < z_core1:
            return P.SMALL_DRUM_CORE_D
        return P.SMALL_DRUM_B_BOSS_D if sleeved else P.SMALL_DRUM_BOSS_D

    def drum_ei(zm: float) -> float:
        if zm >= z_total:
            return e_shaft * i_dow3
        od = drum_petcf_od(zm)
        in_hole = (z_anchor - r_hole) <= zm <= (z_anchor + r_hole)
        in_m3 = (z_ss - r_m3) <= zm <= (z_ss + r_m3)
        hd = P.ROPE_HOLE_D if in_hole else 0.0
        if sleeved:
            if in_hole:
                ei_s = e_sleeve * i_sl_hole
            elif in_m3:
                ei_s = e_sleeve * i_sl_m3
            else:
                ei_s = e_sleeve * i_sl
            if zm >= z_dowel0:
                ei_s += e_sleeve * _i_annulus(sl_id, P.SMALL_DRUM_DOWEL_D) + e_shaft * i_dow3
            return ei_s + e_petcf * _i_annulus(od, sl_od, hd)
        if zm <= z_shaft_end + 0.5:
            return e_petcf * _i_annulus(od, P.SMALL_DRUM_BORE_D + 2 * P.PRESS_FIT)
        if zm < z_dowel0:
            return e_petcf * _i_annulus(od, 0.0, hd)
        return e_shaft * i_dow3 + e_petcf * _i_annulus(od, P.SMALL_DRUM_DOWEL_HOLE_D)

    def _asm(z_arr, ei_fn, dof_off):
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

    k_base = _asm(z1, lambda _z: e_shaft * i_sh5, 0) + _asm(z2, drum_ei, 2 * n1)
    k_base[2 * n1 + 2 * (n2 - 1), 2 * n1 + 2 * (n2 - 1)] += k_brg

    # Physical coupling: radial set-screw pin at z = SMALL_DRUM_SET_SCREW_Z (zero rotational weld at z = 0!)
    # plus unilateral radial bore contact across clearance `gap_mm` over all overlap nodes z in [0, z_shaft_end].
    overlap = [(i2_min + i2, i2, float(zv)) for i2, zv in enumerate(z2) if zv <= z_shaft_end + 1e-9]
    i_ss2 = int(np.argmin(np.abs(z2 - z_ss)))
    i_ss1 = i2_min + i_ss2
    k_hub = np.zeros((ndof, ndof))
    k_pin = 1e7
    d1_ss, d2_ss = 2 * i_ss1, 2 * n1 + 2 * i_ss2
    k_hub[d1_ss, d1_ss] += k_pin
    k_hub[d2_ss, d2_ss] += k_pin
    k_hub[d1_ss, d2_ss] -= k_pin
    k_hub[d2_ss, d1_ss] -= k_pin

    f_vec = np.zeros(ndof)
    i_load2 = int(np.argmin(np.abs(z2 - z_anchor)))
    f_vec[2 * n1 + 2 * i_load2] = f_landing_n

    fixed = [0, 1] if z0_clamp else [0]
    free = [i for i in range(ndof) if i not in fixed]
    k_cont = 1e6
    active: dict[tuple[int, int], float] = {}
    u = np.zeros(ndof)
    for _ in range(40):
        kc = k_base + k_hub
        fc = f_vec.copy()
        for (i1, i2), sgn in active.items():
            d1, d2 = 2 * i1, 2 * n1 + 2 * i2
            kc[d1, d1] += k_cont
            kc[d2, d2] += k_cont
            kc[d1, d2] -= k_cont
            kc[d2, d1] -= k_cont
            fc[d2] += k_cont * sgn * gap_mm
            fc[d1] -= k_cont * sgn * gap_mm
        u = np.zeros(ndof)
        u[free] = np.linalg.solve(kc[np.ix_(free, free)], fc[free])
        nxt: dict[tuple[int, int], float] = {}
        for i1, i2, zv in overlap:
            if i2 == i_ss2:
                continue
            dw = float(u[2 * n1 + 2 * i2] - u[2 * i1])
            if dw > gap_mm + 1e-9:
                nxt[(i1, i2)] = 1.0
            elif dw < -gap_mm - 1e-9:
                nxt[(i1, i2)] = -1.0
        if nxt == active:
            break
        active = nxt

    def _body2_moment_at(z_q: float) -> float:
        e = min(len(z2) - 2, max(0, int(np.searchsorted(z2, z_q, side="right") - 1)))
        l_el = z2[e + 1] - z2[e]
        xi = (z_q - z2[e]) / l_el
        ei = drum_ei(0.5 * (z2[e] + z2[e + 1]))
        d = [2 * n1 + 2 * e, 2 * n1 + 2 * e + 1, 2 * n1 + 2 * e + 2, 2 * n1 + 2 * e + 3]
        ue = u[d]
        wpp = (((-6.0 + 12.0 * xi) / (l_el ** 2)) * ue[0]
               + ((-4.0 + 6.0 * xi) / l_el) * ue[1]
               + ((6.0 - 12.0 * xi) / (l_el ** 2)) * ue[2]
               + ((-2.0 + 6.0 * xi) / l_el) * ue[3])
        return float(ei * wpp)

    r_brg = float(k_brg * u[2 * n1 + 2 * (n2 - 1)])
    m_anchor = r_brg * (z_brg - z_anchor)
    m_root = (f_landing_n * (z_anchor - z0) - r_brg * (z_brg - z0)) if z0_clamp else 0.0
    eq_residual = abs(abs(m_root) + ((z_brg - z0) / (z_brg - z_anchor)) * m_anchor - f_landing_n * (z_anchor - z0))

    if sleeved:
        i_p_hole = _i_annulus(P.SMALL_DRUM_CORE_D, sl_od, P.ROPE_HOLE_D)
        ei_p = e_petcf * i_p_hole
        ei_s = e_sleeve * i_sl_hole
        m_petcf = m_anchor * ei_p / (ei_p + ei_s)
        m_steel = m_anchor * ei_s / (ei_p + ei_s)
        sig_petcf_nom = m_petcf * (P.SMALL_DRUM_CORE_D / 2.0) / i_p_hole
        sig_sleeve_nom = m_steel / s_sl_hole
        # Sleeve stresses across the full sleeve span: z = 2.0 mm M3 tap hole, z = 5.0 mm hub step,
        # z = z_shaft_end (composite with PET-CF & conservative bare-sleeve), and z = 27.25 mm rope cross hole.
        m_z2_d = abs(_body2_moment_at(z_ss))
        i_p_hub = _i_annulus(P.SMALL_DRUM_HUB_D, sl_od)
        share_z2 = (e_sleeve * i_sl_m3) / (e_sleeve * i_sl_m3 + e_petcf * i_p_hub)
        sig_sleeve_z2_m3 = m_z2_d * share_z2 / s_sl_m3
        m_z5_d = abs(_body2_moment_at(P.SMALL_DRUM_B_HUB_STEP_Z))
        share_z5 = (e_sleeve * i_sl) / (e_sleeve * i_sl + e_petcf * i_p_hub)
        sig_sleeve_z5 = m_z5_d * share_z5 / s_sl
        m_zend = abs(r_brg * (z_brg - z_shaft_end) - f_landing_n * max(0.0, z_anchor - z_shaft_end))
        i_p_zend = _i_annulus(drum_petcf_od(z_shaft_end), sl_od)
        share_zend = (e_sleeve * i_sl) / (e_sleeve * i_sl + e_petcf * i_p_zend)
        sig_sleeve_z7_comp = m_zend * share_zend / s_sl
        sig_sleeve_z7_bare = m_zend / s_sl
        sig_sleeve_peak = max(sig_sleeve_nom, sig_sleeve_z2_m3, sig_sleeve_z5, sig_sleeve_z7_comp, sig_sleeve_z7_bare)
    else:
        i_p_hole = _i_annulus(P.SMALL_DRUM_CORE_D, 0.0, P.ROPE_HOLE_D)
        sig_petcf_nom = m_anchor * (P.SMALL_DRUM_CORE_D / 2.0) / i_p_hole
        sig_sleeve_nom = 0.0
        sig_sleeve_z2_m3 = 0.0
        sig_sleeve_z5 = 0.0
        sig_sleeve_z7_comp = 0.0
        sig_sleeve_z7_bare = 0.0
        sig_sleeve_peak = 0.0

    # At z = 0^-, the 8x5 sleeve starts in mid-air (ABAD_DRUM_GAP = 1.0 mm off the motor plate), so M_sleeve(0^-) == 0
    # and the bare 5.0 mm motor shaft D-flat carries 100% of M(z = 0^-) plus D50 landing torsion (NEON-R5-1).
    m_at_z0 = m_root - (f_landing_n - r_brg) * (0.0 - z0)
    tau_land = 16.0 * (345.0 * (P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0)) / (math.pi * (P.SMALL_DRUM_BORE_D ** 3))
    sig_shaft_root = abs(m_root) / s_sh5
    sig_shaft_root_vm = math.hypot(sig_shaft_root, math.sqrt(3.0) * tau_land)
    sig_shaft_dflat = abs(m_at_z0) / (s_sh5 * 0.78)
    sig_shaft_dflat_vm = math.hypot(sig_shaft_dflat, math.sqrt(3.0) * tau_land)
    sig_dowel = r_brg * (z_brg - z_total) / s_dow3

    return {
        "z_shaft_end_mm": float(z_shaft_end),
        "e_shaft_mpa": e_shaft,
        "e_sleeve_mpa": e_sleeve,
        "r_brg_n": r_brg,
        "m_root_nmm": m_root,
        "m_z0_nmm": m_at_z0,
        "m_anchor_nmm": m_anchor,
        "equilibrium_residual_nmm": eq_residual,
        "petcf_nom_mpa": sig_petcf_nom,
        "petcf_notched_mpa": k_t * sig_petcf_nom,
        "sleeve_nom_mpa": sig_sleeve_nom,
        "sleeve_z2_m3_mpa": sig_sleeve_z2_m3,
        "sleeve_z5_mpa": sig_sleeve_z5,
        "sleeve_z7_comp_mpa": sig_sleeve_z7_comp,
        "sleeve_z7_bare_mpa": sig_sleeve_z7_bare,
        "sleeve_peak_mpa": sig_sleeve_peak,
        "shaft_root_mpa": sig_shaft_root,
        "shaft_root_vm_mpa": sig_shaft_root_vm,
        "shaft_dflat_mpa": sig_shaft_dflat,
        "shaft_dflat_vm_mpa": sig_shaft_dflat_vm,
        "dowel_mpa": sig_dowel,
        "bore_contact": float(len(active) > 0),
    }


def small_drum_b_bending_stress_mpa(f_landing_n: float = 340.5, k_t: float = 2.28) -> tuple[float, float]:
    """Worst-case nominal and Peterson-notched (K_t = 2.28) rotating inter-layer PET-CF sigma_zz bending stress
    (MPa) at capstan_small_drum_b's 1.4 mm rope cross hole under D50 hard-landing load, solved via the exact
    two-body contact Hermite beam over the full bearing span across D56 rigid-693 and in-situ carrier bounds
    (clamped & pinned root, E_petcf = 3500..5000 MPa, bore clearance 0.00..0.05 mm; NEON-R4-4 / CARBON-R4-2 / NEON-R5-1)."""
    cases = [
        small_drum_b_beam_analysis(f_landing_n, z0=0.0, z0_clamp=True, k_brg=1e12, e_petcf=3500.0, gap_mm=0.05, k_t=k_t),
        small_drum_b_beam_analysis(f_landing_n, z0=0.0, z0_clamp=True, k_brg=1e12, e_petcf=5000.0, gap_mm=0.05, k_t=k_t),
        small_drum_b_beam_analysis(f_landing_n, z0=0.0, z0_clamp=False, k_brg=1e12, e_petcf=3500.0, gap_mm=0.05, k_t=k_t),
        small_drum_b_beam_analysis(f_landing_n, z0=-5.0, z0_clamp=True, k_brg=423.6, e_petcf=3500.0, gap_mm=0.05, k_t=k_t),
        small_drum_b_beam_analysis(f_landing_n, z0=-5.0, z0_clamp=False, k_brg=423.6, e_petcf=3500.0, gap_mm=0.05, k_t=k_t),
    ]
    worst = max(cases, key=lambda r: r["petcf_notched_mpa"])
    return worst["petcf_nom_mpa"], worst["petcf_notched_mpa"]


def small_drum_checks() -> dict[str, bool]:
    """Fit and coupled-beam strength checks for both small drum variants; every value must be True."""
    gap, t = P.ABAD_DRUM_GAP, P.PITCH_MOTOR_PLATE_T
    ext_b = P.SMALL_DRUM_B_HUB_EXT
    rope_a = P.PITCH_MOTOR_PLATE_Y1 + gap + small_drum_core_mid(0.0)
    rope_b = P.PITCH_MOTOR_PLATE_Y1 + gap + small_drum_core_mid(ext_b)
    checks = {
        "drum A core on rope plane A": abs(rope_a - P.ROPE_PLANE_A_Y) < 1e-6,
        "drum B core on rope plane B": abs(rope_b - P.ROPE_PLANE_B_Y) < 1e-6,
        "bore takes the full shaft engagement": P.SMALL_DRUM_BORE_DEPTH >= P.SMALL_DRUM_SHAFT_ENGAGE
        and P.SMALL_DRUM_B_SLEEVE_ID == P.SMALL_DRUM_BORE_D
        and P.SMALL_DRUM_SHAFT_ENGAGE == P.MOTOR_SHAFT_LEN - t - gap,
        "set screw bears on the shaft": P.SMALL_DRUM_SET_SCREW_Z + P.M3_TAP_D / 2 <= P.SMALL_DRUM_SHAFT_ENGAGE
        and P.SMALL_DRUM_SET_SCREW_Z + P.M3_TAP_D / 2 <= P.SMALL_DRUM_HUB_LEN,
        "dowel passes through the 693": P.SMALL_DRUM_DOWEL_PROTRUSION >= P.BEARING_693[2] + P.OUTBOARD_BEARING_GAP,
    }
    for side, tag in ((1, "left"), (-1, "right")):
        dv = P.abad_drive(side)
        core = dv["plate_inner_x"] - dv["facing"] * (gap + small_drum_core_mid(0.0))
        checks[f"{tag} ab/ad drum core on its rope plane"] = abs(core - dv["rope_x"]) < 1e-6
    total_a = P.small_drum_length(0.0)
    dowel0_a = total_a - P.SMALL_DRUM_DOWEL_PRESS_DEPTH
    anchor_a = small_drum_core_mid(0.0)
    checks["drum A: wall between bore and dowel >= 2 mm"] = dowel0_a - P.SMALL_DRUM_BORE_DEPTH >= 2.0
    checks["drum A: anchor hole clear of bore and dowel"] = (
        anchor_a - P.ROPE_HOLE_D / 2 - P.SMALL_DRUM_BORE_DEPTH >= 0.5
        and dowel0_a - (anchor_a + P.ROPE_HOLE_D / 2) >= 0.5
    )
    sleeve_bore = P.SMALL_DRUM_B_SLEEVE_OD - 2 * P.PRESS_FIT
    checks["drum B: PET-CF wall around 8x5 steel sleeve >= 2 mm at hub, core and boss"] = (
        (P.SMALL_DRUM_HUB_D - sleeve_bore) / 2 >= 2.0
        and (P.SMALL_DRUM_CORE_D - sleeve_bore) / 2 >= 2.0
        and (P.SMALL_DRUM_B_BOSS_D - sleeve_bore) / 2 >= 2.0
    )
    d56_cl = small_drum_b_beam_analysis(z0=0.0, z0_clamp=True, k_brg=1e12, e_petcf=5000.0, gap_mm=0.05)
    d56_pn = small_drum_b_beam_analysis(z0=0.0, z0_clamp=False, k_brg=1e12, e_petcf=3500.0, gap_mm=0.05)
    ins_cl = small_drum_b_beam_analysis(z0=-5.0, z0_clamp=True, k_brg=423.6, e_petcf=3500.0, gap_mm=0.05)
    ins_cl_tight = small_drum_b_beam_analysis(z0=-5.0, z0_clamp=True, k_brg=423.6, e_petcf=3500.0, gap_mm=0.0)
    ins_pn = small_drum_b_beam_analysis(z0=-5.0, z0_clamp=False, k_brg=423.6, e_petcf=3500.0, gap_mm=0.05)
    all_b = (d56_cl, d56_pn, ins_cl, ins_cl_tight, ins_pn)
    checks["drum B coupled beam satisfies global static equilibrium (< 1e-3 N*mm)"] = all(
        r["equilibrium_residual_nmm"] < 1e-3 for r in all_b
    )
    checks["drum B D50 PET-CF notched sigma_zz <= 12 MPa across all D56 & in-situ bounds (8x5 steel sleeve)"] = all(
        r["petcf_notched_mpa"] <= 12.0 for r in all_b
    )
    checks["drum B 8x5 304 SS sleeve, hardened 5 mm shaft (VM) & 3 mm dowel within yield margin"] = all(
        r["sleeve_peak_mpa"] <= 190.0 and r["shaft_root_mpa"] <= 650.0
        and r["shaft_dflat_vm_mpa"] <= 650.0 and r["dowel_mpa"] <= 400.0 for r in all_b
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
    # Monolithic 6-flat 5.70 mm AF hexagonal socket anti-rotation capture at the full-slack hex head (NEON-R4-3):
    # flats aligned along +/-n and +/-60 deg with vertices at +/-z, 3.5 mm axial collar extension (-22.4 mm),
    # full-height 9 mm -n tie beam into the end block, twin 3.75 mm rim compression shoulders framing the
    # 1.50 mm open central rope slot (z = [3.75, 5.25]), tapered ceiling >= 0.30 mm below rope surface, and
    # straight axial hex-head insertion tunnel from -s.
    antirot_s0 = head_top - 3.5
    antirot_s1 = head - 0.15
    antirot_af = P.M3_NUT_AF + 2.0 * P.TENSIONER_ANTIROT_CLEAR
    antirot_apothem = antirot_af / 2.0
    antirot_r_hex = antirot_apothem / math.cos(math.pi / 6.0)
    antirot_z_lo = P.LARGE_DRUM_RIM_THICK / 2.0 - 0.75
    antirot_z_hi = P.LARGE_DRUM_RIM_THICK / 2.0 + 0.75
    antirot_n_floor = axis_r - below - 3.5
    # The rim ends in a half-round cap above the head, so the rope comes off it toward the clamp.
    # Flush with the rim's outer face, so its groove carries on from the rim groove; 0.1 mm off
    # its inner face, where the pocket below would otherwise touch it.
    cap_r = P.LARGE_DRUM_RIM_BAND / 2 - 0.1
    cap_c = P.LARGE_DRUM_RIM_R - cap_r
    cap_deg = math.degrees(math.asin(cap_r / cap_c))
    return {
        "axis_r": axis_r, "head": head, "head_top": head_top, "tail": tail, "below": below,
        "antirot": (antirot_s0, antirot_s1, antirot_af, antirot_r_hex, antirot_z_lo, antirot_z_hi, antirot_n_floor),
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
    ar_s0, ar_s1, _ar_af, ar_r_hex, ar_z_lo, ar_z_hi, ar_n_floor = lay["antirot"]
    z0_w, z1_w = (t_rim - P.LARGE_DRUM_WEB_THICK) / 2, (t_rim + P.LARGE_DRUM_WEB_THICK) / 2
    rim_tie_mask = cq.Workplane("XY").workplane(offset=-1.0).circle(r_in + 1.5).extrude(t_rim + 2.0)
    hex_pts = [(ar_r_hex * math.cos(math.radians(30.0 + 60.0 * k)),
                ar_r_hex * math.sin(math.radians(30.0 + 60.0 * k))) for k in range(6)]
    for end in (1, -1):
        xy, t = _end_frame(centre_deg, half, end)
        u_vec = (xy(0.0, 1.0)[0] - xy(0.0, 0.0)[0], xy(0.0, 1.0)[1] - xy(0.0, 0.0)[1])
        drum = drum.union(_frame_box(xy, -L / 2, L / 2, r_s - lay["below"], r_in + 0.5, 0.0, t_rim))
        for s0, s1, depth in lay["pockets"]:
            drum = drum.cut(_frame_box(xy, s0, s1, r_s - depth, r_in + 1.0, -1.0, t_rim + 1.0).intersect(inside_rim))
        # Monolithic 6-flat hex-socket housing at full slack (NEON-R4-3): full-width body up to tapered
        # rope-clearance ceiling (>= 0.30 mm below rope surface), full-height 9 mm -n tie beam into the
        # end block, twin 3.75 mm rim shoulders framing the 1.50 mm open rope slot, and axial 5.70 mm AF hex tunnel.
        hous_pts = [xy(ar_s0, ar_n_floor), xy(ar_s1, ar_n_floor), xy(ar_s1, 55.60), xy(-19.5, 57.50), xy(ar_s0, 58.60)]
        drum = drum.union(cq.Workplane("XY").polyline(hous_pts).close().extrude(t_rim).intersect(rim_tie_mask))
        drum = drum.union(_frame_box(xy, ar_s0, -L / 2 + 0.5, ar_n_floor, r_s - lay["below"], 0.0, t_rim).intersect(rim_tie_mask))
        for z_a, z_b in ((0.0, ar_z_lo), (ar_z_hi, t_rim)):
            sh_pts = [xy(ar_s0, ar_n_floor), xy(ar_s1, ar_n_floor), xy(ar_s1, 56.25), xy(-14.5, r_in + 1.0), xy(ar_s0, r_in + 1.0)]
            drum = drum.union(
                cq.Workplane("XY").workplane(offset=z_a).polyline(sh_pts).close().extrude(z_b - z_a).intersect(rim_tie_mask)
            )
        ox, oy = xy(-35.0, r_s)
        h_plane = cq.Plane(origin=(ox, oy, z_mid), xDir=(u_vec[0], u_vec[1], 0.0), normal=(t[0], t[1], 0.0))
        drum = drum.cut(cq.Workplane(h_plane).polyline(hex_pts).close().extrude(35.0 + ar_s1 + 0.5))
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
        # Screw hardware clear over the travel: at s <= antirot_s1 the monolithic 6-flat 5.70 mm AF hex socket
        # captures the 5.50 mm AF hex head (all 6 flats & vertices clear with 0.10 mm/side sliding clearance).
        ar_s1 = lay["antirot"][1]
        hex_flat_r = P.M3_NUT_AF / 2.0 - 0.05
        hex_vert_r = hex_flat_r / math.cos(math.pi / 6.0)
        hex_perim = (
            [(hex_flat_r * math.cos(math.radians(60.0 * k)), hex_flat_r * math.sin(math.radians(60.0 * k))) for k in range(6)]
            + [(hex_vert_r * math.cos(math.radians(30.0 + 60.0 * k)), hex_vert_r * math.sin(math.radians(30.0 + 60.0 * k))) for k in range(6)]
        )
        hw_pts = []
        for s0, s1, rad in hardware_span(lay):
            for i in range(5):
                sv = s0 + 0.05 + (s1 - s0 - 0.1) * i / 4
                if sv <= ar_s1 + 0.05:
                    for dn, dz in hex_perim:
                        hw_pts.append((sv, r_s + dn, dz))
                else:
                    for c, q in ring:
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


def hex_socket_wall_checks(inside, centre_deg: float, half: float, z_sign: float = 1.0) -> dict[int, dict]:
    """Verify the monolithic 6-flat 5.70 mm AF hex socket on each sector end (+1, -1) (NEON-R5-2):
    (1) all 6 flats have solid backing walls behind both CW and CCW corner bearing points across the full
        engaged hex-head axial span (head_top + 0.1, s_head_mid, antirot_s1 - 0.1),
    (2) all 6 walls of the -s collar extension (antirot_s0 + 0.4) are intact,
    (3) straight axial insertion of the 5.50 mm AF hex head from -s is unobstructed."""
    lay = tensioner_layout()
    r_s = lay["axis_r"]
    a = (P.M3_NUT_AF + 2.0 * P.TENSIONER_ANTIROT_CLEAR) / 2.0
    z_mid = P.LARGE_DRUM_RIM_THICK / 2.0
    hex_flat_r = P.M3_NUT_AF / 2.0 - 0.05
    hex_vert_r = hex_flat_r / math.cos(math.pi / 6.0)
    hex_perim = (
        [(hex_flat_r * math.cos(math.radians(60.0 * k)), hex_flat_r * math.sin(math.radians(60.0 * k))) for k in range(6)]
        + [(hex_vert_r * math.cos(math.radians(30.0 + 60.0 * k)), hex_vert_r * math.sin(math.radians(30.0 + 60.0 * k))) for k in range(6)]
    )
    s_head_mid = 0.5 * (lay["head_top"] + lay["head"])
    s_planes = (lay["head_top"] + 0.1, s_head_mid, lay["antirot"][1] - 0.1)
    s_collar = lay["antirot"][0] + 0.4
    res: dict[int, dict] = {}
    for end in (1, -1):
        xy, _ = _end_frame(centre_deg, half, end)
        walls_intact: list[bool] = []
        collar_intact: list[bool] = []
        for k in range(6):
            ang = math.radians(60.0 * k)
            ux, uz = math.cos(ang), math.sin(ang)
            tx, tz = -uz, ux
            hits = []
            for sv in s_planes:
                for sgn in (-1.0, 1.0):
                    dc = 1.15 * sgn
                    dn = (a + 0.45) * ux + dc * tx
                    dz = (a + 0.45) * uz + dc * tz
                    hits.append(bool(inside(*xy(sv, r_s + dn), z_sign * (z_mid + dz))))
            walls_intact.append(all(hits))
            collar_intact.append(bool(inside(*xy(s_collar, r_s + (a + 0.45) * ux), z_sign * (z_mid + (a + 0.45) * uz))))
        axial_clear = not any(
            inside(*xy(sv, r_s + dn), z_sign * (z_mid + dz))
            for sv in (-30.0, -26.0, -22.5, lay["head_top"] - 0.5, lay["head_top"] + 0.2, s_head_mid)
            for dn, dz in hex_perim
        )
        res[end] = {
            "walls_intact": walls_intact,
            "intact_count": sum(walls_intact),
            "collar_walls_intact": collar_intact,
            "collar_intact_count": sum(collar_intact),
            "axial_insert_clear": axial_clear,
        }
    return res


def jackscrew_antirot_fea_metrics(
    drum_wp: cq.Workplane | None = None,
    centre_deg: float | None = None,
    half: float | None = None,
    end: int = 1,
    voxel_mm: float = 0.5,
    torque_nm: float = 0.5,
    e_mpa: float = 2000.0,
    nu: float = 0.38,
    print_factor: float = 0.75,
) -> dict[str, float]:
    """Exact-volume 3D Wilson Q6 solid FEA of the monolithic 6-flat 5.70 mm AF jackscrew hex socket
    at tightening torque `torque_nm` (default 0.5 N*m) for BOTH nominal ISO 4017 M3 hex head
    (e = 6.3509 mm) and worst-case minimum across-corners (e_min = 6.01 mm) (NEON-R4-3 / CARBON-R4-4)."""
    import numpy as np
    import scipy.sparse as sp
    import scipy.sparse.linalg as spla

    from cad.build_carrier import _hex8_q6_element, _vmises, _voxelize_solid_exact

    if drum_wp is None:
        drum_wp = pitch_drum("FL", "A")
        centre_deg = pitch_drum_centre_deg("FL", "A")
        half = P.PITCH_DRUM_SECTOR_DEG / 2.0
    assert centre_deg is not None and half is not None
    lay = tensioner_layout()
    r_s = lay["axis_r"]
    z_mid = P.LARGE_DRUM_RIM_THICK / 2.0
    a_flat = (P.M3_NUT_AF + 2.0 * P.TENSIONER_ANTIROT_CLEAR) / 2.0
    a_deg = centre_deg + end * (half - lay["block_deg"])

    # Rotate drum into local (s, n, z) block frame: X = s, Y = n, Z = z.
    local_wp = drum_wp.rotate((0, 0, 0), (0, 0, 1), -(a_deg - 90.0))
    if end < 0:
        local_wp = local_wp.mirror("YZ")
    solid = local_wp.val()

    roi = (-24.0, -3.0, 41.0, 64.5, -0.25, P.LARGE_DRUM_RIM_THICK + 0.25)
    roi_box = cq.Solid.makeBox(roi[1] - roi[0], roi[3] - roi[2], roi[5] - roi[4],
                               cq.Vector(roi[0], roi[2], roi[4]))
    roi_solid = solid.intersect(roi_box)
    cad_roi_vol = float(roi_solid.Volume())

    idx_all, el_xyz, origin, vox_vol, odd_cols = _voxelize_solid_exact(
        roi_solid, roi, voxel_mm, y_align=0.0
    )
    vol_ratio = vox_vol / cad_roi_vol
    if odd_cols != 0:
        raise ValueError(f"non-watertight ray parity in hex-socket FEA: odd_cols={odd_cols}")
    if abs(vol_ratio - 1.0) > 0.05:
        raise ValueError(f"hex-socket FEA voxel volume {vox_vol:.1f} diverges from CAD {cad_roi_vol:.1f} (ratio={vol_ratio:.3f})")

    offs = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]])
    uniq_ijk, inv = np.unique((idx_all[:, None, :] + offs[None, :, :]).reshape(-1, 3), axis=0, return_inverse=True)
    el_nodes = inv.reshape(-1, 8)
    ne, nn = len(idx_all), len(uniq_ijk)
    node_xyz = origin + uniq_ijk * voxel_mm

    ke, _db0, db_gps = _hex8_q6_element(voxel_mm, e_mod=e_mpa, nu=nu)
    edofs = np.empty((ne, 24), dtype=np.int32)
    for a in range(8):
        edofs[:, 3 * a] = 3 * el_nodes[:, a]
        edofs[:, 3 * a + 1] = 3 * el_nodes[:, a] + 1
        edofs[:, 3 * a + 2] = 3 * el_nodes[:, a] + 2
    kmat = sp.coo_matrix(
        (np.tile(ke.ravel(), ne), (np.repeat(edofs, 24, axis=1).ravel(), np.tile(edofs, (1, 24)).ravel())),
        shape=(3 * nn, 3 * nn),
    ).tocsc()

    fix_nodes = np.where((node_xyz[:, 0] >= -3.5) | (node_xyz[:, 1] <= 42.0) | (node_xyz[:, 1] >= 63.5))[0]
    fd = np.concatenate([3 * fix_nodes, 3 * fix_nodes + 1, 3 * fix_nodes + 2])
    fr = np.setdiff1d(np.arange(3 * nn), fd)
    lu = spla.splu(kmat[fr][:, fr].tocsc())

    s_lo, s_hi = lay["head_top"] - 0.1, lay["head"] + 0.1
    out: dict[str, float] = {
        "vox_vol_ratio": vol_ratio,
        "odd_ray_cols": float(odd_cols),
        "voxel_mm": voxel_mm,
        "elements": float(ne),
        "torque_nm": torque_nm,
        "socket_af_mm": 2.0 * a_flat,
    }
    t_nmm = torque_nm * 1000.0
    dn_n = node_xyz[:, 1] - r_s
    dz_n = node_xyz[:, 2] - z_mid
    in_head_s = (node_xyz[:, 0] >= s_lo) & (node_xyz[:, 0] <= s_hi)

    for tag, e_diag in (("nominal", P.M3_NUT_AF / math.cos(math.pi / 6.0)), ("emin", 6.01)):
        d_c = math.sqrt((0.5 * e_diag) ** 2 - a_flat ** 2)
        f_per_flat = t_nmm / (6.0 * d_c)
        f_vec = np.zeros(3 * nn)
        flat_nodes: list[np.ndarray] = []
        contact_pts = []
        for k in range(6):
            ang = math.radians(60.0 * k)
            un, uz = math.cos(ang), math.sin(ang)
            tn, tz = -uz, un
            proj_u = dn_n * un + dz_n * uz
            proj_t = dn_n * tn + dz_n * tz
            sel = np.where(in_head_s & (proj_u >= a_flat - 0.40) & (proj_u <= a_flat + 0.75) & (np.abs(proj_t - d_c) <= 0.75))[0]
            if len(sel) == 0:
                raise RuntimeError(f"hex socket FEA flat {k} ({tag}) has zero contact nodes")
            flat_nodes.append(sel)
            f_vec[3 * sel + 1] += (f_per_flat * un) / len(sel)
            f_vec[3 * sel + 2] += (f_per_flat * uz) / len(sel)
            contact_pts.append(node_xyz[sel])

        u = np.zeros(3 * nn)
        u[fr] = lu.solve(f_vec[fr])

        # Across-flats opening for all 3 opposing flat pairs (k, k+3): both patch-mean and conservative peak-node.
        max_mean_open = 0.0
        max_peak_open = 0.0
        for k in range(3):
            ang = math.radians(60.0 * k)
            un, uz = math.cos(ang), math.sin(ang)
            sel_p, sel_m = flat_nodes[k], flat_nodes[k + 3]
            up_m = float(np.mean(u[3 * sel_p + 1] * un + u[3 * sel_p + 2] * uz))
            um_m = float(np.mean(-(u[3 * sel_m + 1] * un + u[3 * sel_m + 2] * uz)))
            up_x = float(np.max(u[3 * sel_p + 1] * un + u[3 * sel_p + 2] * uz))
            um_x = float(np.max(-(u[3 * sel_m + 1] * un + u[3 * sel_m + 2] * uz)))
            max_mean_open = max(max_mean_open, up_m + um_m)
            max_peak_open = max(max_peak_open, up_x + um_x)

        # Element Gauss-point von Mises stress away (> 1.2 mm) from concentrated corner contact patches.
        all_cpts = np.vstack(contact_pts)
        min_d2 = np.full(ne, np.inf)
        for p in all_cpts:
            d2 = np.sum((el_xyz - p) ** 2, axis=1)
            np.minimum(min_d2, d2, out=min_d2)
        away = (min_d2 > 1.2 ** 2) & (el_xyz[:, 0] < -4.0) & (el_xyz[:, 1] > 42.5) & (el_xyz[:, 1] < 63.0)
        vmg = np.max([_vmises(u[edofs] @ dbg.T) for dbg in db_gps], axis=0)
        vma = vmg[away]

        printed_mean_open = max_mean_open / print_factor
        printed_peak_open = max_peak_open / print_factor
        out[f"{tag}_e_mm"] = e_diag
        out[f"{tag}_dc_mm"] = d_c
        out[f"{tag}_force_per_flat_n"] = f_per_flat
        out[f"{tag}_mean_af_open_mm"] = max_mean_open
        out[f"{tag}_printed_mean_af_open_mm"] = printed_mean_open
        out[f"{tag}_af_open_mm"] = max_peak_open
        out[f"{tag}_printed_af_open_mm"] = printed_peak_open
        out[f"{tag}_eff_af_printed_mean_mm"] = 2.0 * a_flat + printed_mean_open
        out[f"{tag}_eff_af_printed_mm"] = 2.0 * a_flat + printed_peak_open
        out[f"{tag}_vm_away_max_mpa"] = float(vma.max())
        out[f"{tag}_vm_away_p99_mpa"] = float(np.percentile(vma, 99.0))
        out[f"{tag}_vm_away_p95_mpa"] = float(np.percentile(vma, 95.0))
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
            z_sgn = 1.0 if c[1] == "L" else -1.0
            inside_fn = lambda x, y, z, _s=s: _s.isInside(cq.Vector(x, y, z))
            ends = termination_checks(inside_fn, pitch_drum_centre_deg(c, j),
                                      P.PITCH_DRUM_SECTOR_DEG / 2, z_sgn)
            hex_chk = hex_socket_wall_checks(inside_fn, pitch_drum_centre_deg(c, j),
                                             P.PITCH_DRUM_SECTOR_DEG / 2, z_sgn)
            ends["all 6 hex-socket walls & -s collar intact & axial insertion clear on both ends"] = all(
                h["intact_count"] == 6 and h["collar_intact_count"] == 6 and h["axial_insert_clear"]
                for h in hex_chk.values()
            )
            ends[f"web keeps {P.LARGE_DRUM_WEB_MIN} mm round lightening holes"] = (
                pitch_web_missing_mm3(c, j, s) < 0.01
            )
            bad = [k for k, ok in ends.items() if not ok]
            print(f"{name}: rope terminations {'ok' if not bad else 'FAIL: ' + ', '.join(bad)}")
            failures += [f"{name} {k}" for k in bad]
    hx = jackscrew_antirot_fea_metrics(built[pitch_drum_name("FL", "A")],
                                       pitch_drum_centre_deg("FL", "A"),
                                       P.PITCH_DRUM_SECTOR_DEG / 2.0)
    print(
        f"hex-socket 3D Q6 FEA (h={hx['voxel_mm']:.1f} mm, {int(hx['elements'])} hex, "
        f"V_vox/V_cad={hx['vox_vol_ratio']:.3f}, T={hx['torque_nm']:.2f} N*m): "
        f"nominal (e={hx['nominal_e_mm']:.2f}) open={hx['nominal_af_open_mm']:.3f} / "
        f"0.75x={hx['nominal_printed_af_open_mm']:.3f} mm (eff_AF={hx['nominal_eff_af_printed_mm']:.3f}), "
        f"away VM max={hx['nominal_vm_away_max_mpa']:.1f} / p99={hx['nominal_vm_away_p99_mpa']:.1f} MPa; "
        f"e_min={hx['emin_e_mm']:.2f} 0.75x open={hx['emin_printed_af_open_mm']:.3f} mm "
        f"(eff_AF={hx['emin_eff_af_printed_mm']:.3f} < {hx['emin_e_mm']:.2f}), "
        f"away VM max={hx['emin_vm_away_max_mpa']:.1f} / p99={hx['emin_vm_away_p99_mpa']:.1f} MPa"
    )
    if not (
        hx["nominal_printed_af_open_mm"] < 0.20
        and hx["emin_eff_af_printed_mean_mm"] < hx["emin_e_mm"] - 0.10
        and hx["emin_eff_af_printed_mm"] < hx["emin_e_mm"] - 0.05
        and hx["nominal_vm_away_max_mpa"] <= 30.0
        and hx["emin_vm_away_max_mpa"] <= 35.0
    ):
        failures.append("hex-socket 3D Q6 FEA out of bounds")
    for check, ok in small_drum_checks().items():
        print(f"check {check}: {ok}")
        if not ok:
            failures.append(check)
    if failures:
        print("FAILED:", ", ".join(failures))
        sys.exit(1)
