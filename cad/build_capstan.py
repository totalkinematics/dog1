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
    (extended by hub_ext on joint B with a stepped 16 mm upper hub), flange,
    rope core, flange, and 12 mm outboard boss, carrying a full-length 8.00 mm
    H7-reamed bonded slip/light-transition bore for a continuous 8 mm OD x 5 mm ID
    seamless 304 SS reinforcement sleeve spanning z = 0..17.5 mm (Drum A) or
    z = 0..35.5 mm (Drum B; NEON-R4-4 / CARBON-R4-2 / OPUS-R5-4 / NEON-R6-3).
    A 5 mm motor shaft enters from z = 0; a 3 mm steel dowel (seated in a bonded
    5 x 3 mm 304 SS bushing) runs in a 693 bearing on a bracket (decisions D14)."""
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
    else:
        drum = (
            cq.Workplane("XY")
            .circle(P.SMALL_DRUM_HUB_D / 2).extrude(hub_len)
            .faces(">Z").workplane().circle(P.SMALL_DRUM_FLANGE_D / 2).extrude(ft)
            .faces(">Z").workplane().circle(P.SMALL_DRUM_CORE_D / 2).extrude(core_len)
            .faces(">Z").workplane().circle(P.SMALL_DRUM_FLANGE_D / 2).extrude(ft)
            .faces(">Z").workplane().circle(P.SMALL_DRUM_BOSS_D / 2).extrude(P.SMALL_DRUM_BOSS_L)
        )
    # Full-length 8.00 mm nominal bore (H7 reamed to slip/light-transition fit + bonded with plastic-rated
    # structural 2-part epoxy ONLY — never anaerobic retaining compound on PET-CF thermoplastic; avoids the
    # 55 MPa hoop splitting stress of a 7.90 mm press fit, OPUS-R5-4 / OPUS-R8-2):
    bore = cq.Solid.makeCylinder(
        P.SMALL_DRUM_B_SLEEVE_BORE_D / 2, total + 1.0,
        cq.Vector(0, 0, -0.5), cq.Vector(0, 0, 1),
    )
    # Cut printed PET-CF outer hub wall (r = 4.0..6.0 mm) to 3.2 mm close M3 clearance (SMALL_DRUM_SET_SCREW_CLEAR_D)
    # so both the M3 alignment screw & M3 x 4 DIN 916 set screw pass freely into the pre-tapped M3 x 0.5 304 SS sleeve (NEON-R7-1):
    set_screw = cq.Solid.makeCylinder(
        P.SMALL_DRUM_SET_SCREW_CLEAR_D / 2, P.SMALL_DRUM_HUB_D,
        cq.Vector(0, 0, P.SMALL_DRUM_SET_SCREW_Z), cq.Vector(1, 0, 0),
    )
    rope_anchor = cq.Solid.makeCylinder(
        P.ROPE_HOLE_D / 2, P.SMALL_DRUM_FLANGE_D,
        cq.Vector(0, -P.SMALL_DRUM_FLANGE_D / 2, small_drum_core_mid(hub_ext)), cq.Vector(0, 1, 0),
    )
    return drum.cut(bore).cut(set_screw).cut(rope_anchor)


def _i_annulus(od: float, id_: float, cross_hole_d: float = 0.0) -> float:
    val = math.pi * (od ** 4 - id_ ** 4) / 64.0
    if cross_hole_d > 0.0:
        val -= cross_hole_d * (od ** 3 - id_ ** 3) / 12.0
    return val


def _circ_wall_cut_props(r_in: float, r_out: float, chord_w: float) -> tuple[float, float, float]:
    """Exact closed-form 2D area A, first moment M_x = integral x dA, and second moment I_x2 = integral x^2 dA
    of a single-wall +X circular cutout |y| <= chord_w / 2 through an annulus r in [r_in, r_out] (NEON-R8-2 / CARBON-R8-1)."""
    if chord_w <= 1e-9:
        return 0.0, 0.0, 0.0
    hw = 0.5 * chord_w

    def _ci(rad: float) -> tuple[float, float, float]:
        s = math.sqrt(max(0.0, rad ** 2 - hw ** 2))
        i1 = hw * s + (rad ** 2) * math.asin(min(1.0, hw / rad))
        i2 = 2.0 * hw * (rad ** 2 - (hw ** 2) / 3.0)
        i3 = 0.5 * hw * (s ** 3) + 0.75 * (rad ** 2) * i1
        return i1, i2, i3

    ao, mo, xo = _ci(r_out)
    ai, mi, xi = _ci(r_in)
    return ao - ai, 0.5 * (mo - mi), (xo - xi) / 3.0


def _small_drum_m3_section_props(
    z: float,
    e_sleeve: float = 193000.0,
    e_petcf: float = 3500.0,
) -> tuple[float, float, float, float]:
    """Exact transformed-section composite (shared neutral axis) & unbonded bare-sleeve properties across the
    z = 2.0 mm M3 set-screw region, subtracting BOTH the 3.0 mm single-wall +X M3 tap hole in the 8x5 mm 304 SS
    sleeve (z in [0.5, 3.5] mm) AND the coaxial 3.2 mm single-wall +X PET-CF outer hub clearance bore
    (SMALL_DRUM_SET_SCREW_CLEAR_D, z in [0.4, 3.6] mm; NEON-R8-2 / CARBON-R8-1).
    Returns (ei_composite, bonded_sig_steel_per_m, unbonded_sig_steel_per_m, i_petcf_net)."""
    r_so, r_si = P.SMALL_DRUM_B_SLEEVE_OD / 2.0, P.SMALL_DRUM_B_SLEEVE_ID / 2.0
    r_po, r_pi = P.SMALL_DRUM_HUB_D / 2.0, P.SMALL_DRUM_B_SLEEVE_OD / 2.0
    a_rs = math.pi * (r_so ** 2 - r_si ** 2)
    i_rs = math.pi * (P.SMALL_DRUM_B_SLEEVE_OD ** 4 - P.SMALL_DRUM_B_SLEEVE_ID ** 4) / 64.0
    a_rp = math.pi * (r_po ** 2 - r_pi ** 2)
    i_rp = math.pi * (P.SMALL_DRUM_HUB_D ** 4 - P.SMALL_DRUM_B_SLEEVE_OD ** 4) / 64.0
    dz = abs(z - P.SMALL_DRUM_SET_SCREW_Z)
    r_m3 = P.SMALL_DRUM_SET_SCREW / 2.0
    r_clr = P.SMALL_DRUM_SET_SCREW_CLEAR_D / 2.0
    w_s = 2.0 * math.sqrt(max(0.0, r_m3 ** 2 - dz ** 2)) if dz < r_m3 else 0.0
    w_p = 2.0 * math.sqrt(max(0.0, r_clr ** 2 - dz ** 2)) if dz < r_clr else 0.0
    acs, mxs, ixs = _circ_wall_cut_props(r_si, r_so, w_s)
    acp, mxp, ixp = _circ_wall_cut_props(r_pi, r_po, w_p)
    a_s, m_s, i_s = a_rs - acs, -mxs, i_rs - ixs
    a_p, m_p, i_p = a_rp - acp, -mxp, i_rp - ixp
    ea = e_sleeve * a_s + e_petcf * a_p
    x_na = (e_sleeve * m_s + e_petcf * m_p) / ea
    ei_comp = (
        e_sleeve * (i_s - 2.0 * x_na * m_s + (x_na ** 2) * a_s)
        + e_petcf * (i_p - 2.0 * x_na * m_p + (x_na ** 2) * a_p)
    )
    sig_bonded_per_m = e_sleeve * (r_so - x_na) / ei_comp
    x_na_s = m_s / a_s
    i_s_net = i_s - a_s * (x_na_s ** 2)
    sig_unbonded_per_m = (r_so - x_na_s) / i_s_net
    x_na_p = m_p / a_p
    i_p_net = i_p - a_p * (x_na_p ** 2)
    return ei_comp, sig_bonded_per_m, sig_unbonded_per_m, i_p_net


def _dflat_section_props(d: float = P.SMALL_DRUM_BORE_D, flat_depth: float = P.MOTOR_SHAFT_FLAT_DEPTH) -> dict[str, float]:
    """Exact rotating D-flat shaft cross-section properties by Green's theorem polygon integration (Deep Formal I1 / m2).
    Returns minimum rotating bending section modulus ratio `s_min / s_round` and Prandtl D-flat torsion shear factors
    at the worst-bending opposite arc (`tau_arc_fac`) and flat midpoint (`tau_flat_fac`)."""
    import numpy as np

    r = d / 2.0
    x_cut = r - flat_depth
    ang_cut = math.acos(max(-1.0, min(1.0, x_cut / r)))
    angs = np.linspace(ang_cut, 2.0 * math.pi - ang_cut, 720)
    xs, ys = r * np.cos(angs), r * np.sin(angs)
    x1, y1 = np.roll(xs, -1), np.roll(ys, -1)
    cross = xs * y1 - x1 * ys
    area = float(0.5 * np.sum(cross))
    cx = float(np.sum((xs + x1) * cross) / (6.0 * area))
    ix = float(np.sum((ys ** 2 + ys * y1 + y1 ** 2) * cross) / 12.0)
    iy = float(np.sum((xs ** 2 + xs * x1 + x1 ** 2) * cross) / 12.0 - area * (cx ** 2))
    thetas = np.linspace(0.0, math.pi, 181)
    inv_s = np.max(np.abs((xs[:, None] - cx) * np.cos(thetas)[None, :] / iy + ys[:, None] * np.sin(thetas)[None, :] / ix), axis=0)
    s_min = float(1.0 / inv_s.max())
    s_flat_mid = float(iy / (x_cut - cx))
    s_round = math.pi * (d ** 3) / 32.0
    # Calibrated from exact Prandtl FD (d=5 mm: flat 0.50 -> 1.115/1.365, flat 0.65 -> 1.164/1.461).
    rel_flat = flat_depth / d
    tau_arc_fac = 1.0 + 1.15 * rel_flat + 0.85 * (rel_flat ** 2)
    tau_flat_fac = 1.0 + 3.55 * rel_flat
    return {
        "area_mm2": area,
        "cx_mm": cx,
        "ix_mm4": ix,
        "iy_mm4": iy,
        "s_min_mm3": s_min,
        "s_flat_mid_mm3": s_flat_mid,
        "s_round_mm3": s_round,
        "s_ratio": s_min / s_round,
        "tau_arc_fac": tau_arc_fac,
        "tau_flat_fac": tau_flat_fac,
    }


def small_drum_sleeve_fit_metrics(
    diametral_interf_mm: float = P.SMALL_DRUM_B_SLEEVE_MAX_INTERF_MM,
    e_petcf: float = 5000.0,
    nu_petcf: float = 0.35,
    k_t_hole: float = 3.0,
    hub_ext: float = P.SMALL_DRUM_B_HUB_EXT,
) -> dict[str, float]:
    """Lamé thick-wall hoop-stress and adhesive-bond shear analysis for the 8.0 mm OD x 5.0 mm ID 304 SS sleeve
    inside PET-CF small drums (17.5 mm on Drum A, 35.5 mm on Drum B; OPUS-R5-4 / NEON-R6-3). Proves an 8.00 mm
    H7-reamed bonded slip/light-transition fit (max residual interference <= 0.015 mm, 0.0 mm nominal) eliminates
    the 55 MPa / 165 MPa notched hoop splitting stress of a 7.90 mm press fit while retaining >= 6.8x (Drum A) /
    >= 14.0x (Drum B) bond torque margin at governing 345/0 N D50 slack-out landing (2.50 N*m)."""
    ri = P.SMALL_DRUM_B_SLEEVE_OD / 2.0
    dr = max(0.0, diametral_interf_mm) / 2.0

    def _lame(ro: float) -> tuple[float, float]:
        kg = (ro ** 2 + ri ** 2) / (ro ** 2 - ri ** 2)
        p = (dr / ri) * e_petcf / (kg + nu_petcf)
        return p, p * kg

    p_hub, hoop_hub = _lame(P.SMALL_DRUM_HUB_D / 2.0)
    p_core, hoop_core = _lame(P.SMALL_DRUM_CORE_D / 2.0)
    total_l = P.small_drum_length(hub_ext)
    # Subtract the 1.4 mm rope cross hole (2 sides) and 3.2 mm outer M3 clearance bore (1 side) from bond surface area.
    a_bond = (
        math.pi * P.SMALL_DRUM_B_SLEEVE_OD * total_l
        - 2.0 * (math.pi * (P.ROPE_HOLE_D / 2.0) ** 2)
        - (math.pi * (P.SMALL_DRUM_SET_SCREW_CLEAR_D / 2.0) ** 2)
    )
    # Governing D50 slack-out landing torque (345/0 N -> 2,501.25 N*mm; CARBON-R6-2).
    t_land_nmm = 345.0 * (P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0)
    tau_bond_mpa = t_land_nmm / (ri * a_bond)
    return {
        "hub_ext_mm": hub_ext,
        "sleeve_length_mm": total_l,
        "diametral_interf_mm": diametral_interf_mm,
        "hub_contact_p_mpa": p_hub,
        "hub_hoop_mpa": hoop_hub,
        "core_contact_p_mpa": p_core,
        "core_hoop_mpa": hoop_core,
        "max_hoop_mpa": max(hoop_hub, hoop_core),
        "max_hoop_notched_mpa": k_t_hole * max(hoop_hub, hoop_core),
        "bond_area_mm2": a_bond,
        "bond_shear_landing_mpa": tau_bond_mpa,
        "bond_sf_at_10mpa_adhesive": 10.0 / tau_bond_mpa,
    }


def small_drum_b_sleeve_fit_metrics(
    diametral_interf_mm: float = P.SMALL_DRUM_B_SLEEVE_MAX_INTERF_MM,
    e_petcf: float = 5000.0,
    nu_petcf: float = 0.35,
    k_t_hole: float = 3.0,
) -> dict[str, float]:
    """Lamé thick-wall hoop-stress and adhesive-bond shear analysis for capstan_small_drum_b (35.5 mm sleeve)."""
    return small_drum_sleeve_fit_metrics(
        diametral_interf_mm=diametral_interf_mm, e_petcf=e_petcf, nu_petcf=nu_petcf,
        k_t_hole=k_t_hole, hub_ext=P.SMALL_DRUM_B_HUB_EXT,
    )


def motor_bearing_series_kr_n_per_mm(
    k_r_brg: float = 20000.0,
    motor_bearing_spacing_mm: float = P.MOTOR_BEARING_SPACING_MM,
    e_shaft: float = 210000.0,
) -> float:
    """Equivalent motor-bearing radial stiffness (N/mm) combining elastic internal bearings (`k_theta_brg = k_r*s^2/2`)
    in series with internal 5.0 mm shaft bending between motor bearings (`k_theta_shaft = 3*EI/s`; NEON-R6-4)."""
    i_sh5 = _i_annulus(P.SMALL_DRUM_BORE_D, 0.0)
    k_theta_brg = k_r_brg * (motor_bearing_spacing_mm ** 2) / 2.0
    k_theta_shaft = 3.0 * e_shaft * i_sh5 / motor_bearing_spacing_mm
    k_theta_series = 1.0 / (1.0 / k_theta_brg + 1.0 / k_theta_shaft)
    return 2.0 * k_theta_series / (motor_bearing_spacing_mm ** 2)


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
    z_anchor: float | None = None,
    one_sided_sign: float = 0.0,
    torque_nmm: float | None = None,
    motor_bearing_spacing_mm: float = P.MOTOR_BEARING_SPACING_MM,
    k_r_motor_n_per_mm: float | None = None,
    hub_ext: float = P.SMALL_DRUM_B_HUB_EXT,
    z_eval_deflection_mm: float | None = None,
) -> dict[str, float]:
    """Exact coupled two-body contact Hermite Euler-Bernoulli stepped-beam analysis of capstan_small_drum_b
    (and small_drum_a when hub_ext=0, sleeved=False; I3) over the true bearing span z in [z0, z_brg]:
    - Body 1: 5.0 mm hardened linear/alloy shaft (E = 210 GPa, 52100/GCr15 58-62 HRC Sy >= 1200 MPa or 4140 HT >= 34 HRC
      [Sy >= 850 MPa] / 17-4PH H900 [Sy >= 1000 MPa] — NEVER annealed drill rod; M5) from z0 (0.0 in D56 fixture; -5.0 mm motor
      internal bearing in-situ; optional elastic two-bearing rotational spring k_r_motor_n_per_mm, I2) to
      z_shaft_end (defaults to P.SMALL_DRUM_SHAFT_ENGAGE = 7.0 mm), coupled to Body 2 ONLY physically via a
      radial set-screw pin at z = SMALL_DRUM_SET_SCREW_Z (zero rotational weld at z = 0) and unilateral radial
      bore contact (symmetric [-gap, +gap] or one-sided set-screw-seated [0, +2*gap] / [-2*gap, 0]; M1).
    - Body 2: stepped PET-CF drum + continuous bonded 8.0 x 5.0 mm seamless 304 SS sleeve (E = 193 GPa, on drum B)
      + 5 x 3 mm 304 SS dowel bushing + 3.0 mm hardened steel dowel into 693 bearing spring `k_brg`.
    - Extracts TRUE FE nodal reactions `kc @ u - fc` for non-tautological global force & moment equilibrium
      (OPUS-R5-5 / m8), reports convergence (I7), pin reaction (m11), full M3 tap-hole span & Peterson Kt (m4 / I8),
      exact rotating D-flat section modulus (I1) + scaled D-flat landing torsion (m2), root VM (m3), and 693ZZ /
      motor internal 685ZZ / 695ZZ bearing static C0 load ratios (OPUS-R5-2 / M3)."""
    import numpy as np

    z_core_mid = small_drum_core_mid(hub_ext)
    if z_anchor is None:
        z_anchor = z_core_mid
    z_total = P.small_drum_length(hub_ext)
    z_brg = z_total + P.OUTBOARD_BEARING_GAP + P.BEARING_693[2] / 2
    if z_shaft_end is None:
        z_shaft_end = P.SMALL_DRUM_SHAFT_ENGAGE
    if torque_nmm is None:
        torque_nmm = (345.0 - 32.3) * (P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0) * (f_landing_n / 340.5)

    e_shaft = 210000.0   # hardened bearing/alloy steel (5 mm motor shaft & 3 mm dowel)
    e_sleeve = 193000.0  # 304 stainless steel (8 x 5 mm sleeve & 5 x 3 mm dowel bushing)

    i_sh5 = _i_annulus(P.SMALL_DRUM_BORE_D, 0.0)
    s_sh5 = i_sh5 / (P.SMALL_DRUM_BORE_D / 2.0)
    df_props = _dflat_section_props(P.SMALL_DRUM_BORE_D, P.MOTOR_SHAFT_FLAT_DEPTH)
    i_dow3 = _i_annulus(P.SMALL_DRUM_DOWEL_D, 0.0)
    s_dow3 = i_dow3 / (P.SMALL_DRUM_DOWEL_D / 2.0)
    sl_od, sl_id = P.SMALL_DRUM_B_SLEEVE_OD, P.SMALL_DRUM_B_SLEEVE_ID
    i_sl = _i_annulus(sl_od, sl_id)
    s_sl = i_sl / (sl_od / 2.0)
    i_sl_hole = _i_annulus(sl_od, sl_id, P.ROPE_HOLE_D)
    s_sl_hole = i_sl_hole / (sl_od / 2.0)

    # Single-wall M3 set-screw tap hole (3.0 mm major OD through +X sleeve wall at z = 2.0 mm, z in [0.5, 3.5])
    # coaxial with the 3.2 mm PET-CF outer hub clearance bore (z in [0.4, 3.6]; NEON-R7-1 / NEON-R8-2 / CARBON-R8-1).
    m3_major_d = P.SMALL_DRUM_SET_SCREW
    z_ss = P.SMALL_DRUM_SET_SCREW_Z
    r_m3 = m3_major_d / 2.0
    r_clr = P.SMALL_DRUM_SET_SCREW_CLEAR_D / 2.0
    r_hole = P.ROPE_HOLE_D / 2.0
    z_hub_end = P.SMALL_DRUM_HUB_LEN + hub_ext
    z_core0 = z_hub_end + P.SMALL_DRUM_FLANGE_T
    z_core1 = z_core0 + P.SMALL_DRUM_WRAPS * P.ROPE_GROOVE_PITCH
    z_boss0 = z_total - P.SMALL_DRUM_BOSS_L
    z_dowel0 = z_total - P.SMALL_DRUM_DOWEL_PRESS_DEPTH

    raw_keys = [
        z0, 0.0, max(0.0, z_ss - r_clr), max(0.0, z_ss - r_m3), z_ss, z_ss + r_m3, z_ss + r_clr,
        P.SMALL_DRUM_HUB_LEN, min(z_hub_end, P.SMALL_DRUM_B_HUB_STEP_Z), z_hub_end,
        z_core0, z_core1, z_shaft_end,
        z_core_mid - r_hole, z_core_mid, z_core_mid + r_hole, z_anchor,
        z_dowel0, z_boss0, z_total, z_brg,
    ]
    if hub_ext > 0.0:
        raw_keys.append(P.SMALL_DRUM_B_BORE_DEPTH)
    if z_eval_deflection_mm is not None:
        raw_keys.append(float(z_eval_deflection_mm))
    keys = sorted(set(raw_keys))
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

    def drum_petcf_od(zm: float) -> float:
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
        return P.SMALL_DRUM_BOSS_D if sleeved else 8.0

    def drum_ei(zm: float) -> float:
        if zm >= z_total:
            return e_shaft * i_dow3
        od = drum_petcf_od(zm)
        in_hole = (z_core_mid - r_hole) <= zm <= (z_core_mid + r_hole)
        in_m3_clr = (z_ss - r_clr) <= zm <= (z_ss + r_clr)
        hd = P.ROPE_HOLE_D if in_hole else 0.0
        if sleeved:
            if in_m3_clr and abs(od - P.SMALL_DRUM_HUB_D) < 1e-6:
                ei_comp, _, _, _ = _small_drum_m3_section_props(zm, e_sleeve=e_sleeve, e_petcf=e_petcf)
                return ei_comp
            ei_s = e_sleeve * (i_sl_hole if in_hole else i_sl)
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
    k_theta_motor = 0.0
    if k_r_motor_n_per_mm is not None and z0_clamp:
        k_theta_motor = k_r_motor_n_per_mm * (motor_bearing_spacing_mm ** 2) / 2.0
        k_base[1, 1] += k_theta_motor

    # Physical coupling: radial set-screw pin at z = SMALL_DRUM_SET_SCREW_Z (zero rotational weld at z = 0!)
    # plus unilateral radial bore contact across symmetric [-gap, +gap] or one-sided [0, +2*gap] / [-2*gap, 0] (M1).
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

    if one_sided_sign > 0.0:
        g_lo, g_hi = 0.0, 2.0 * gap_mm
    elif one_sided_sign < 0.0:
        g_lo, g_hi = -2.0 * gap_mm, 0.0
    else:
        g_lo, g_hi = -gap_mm, gap_mm

    f_vec = np.zeros(ndof)
    i_load2 = int(np.argmin(np.abs(z2 - z_anchor)))
    f_vec[2 * n1 + 2 * i_load2] = f_landing_n

    fixed = [0, 1] if (z0_clamp and k_r_motor_n_per_mm is None) else [0]
    free = [i for i in range(ndof) if i not in fixed]
    k_cont = 1e6
    active: dict[tuple[int, int], float] = {}
    seen_states: set[tuple[tuple[int, int, float], ...]] = set()
    u = np.zeros(ndof)
    kc = k_base + k_hub
    fc = f_vec.copy()
    converged = False
    for it in range(80):
        kc = k_base + k_hub
        fc = f_vec.copy()
        # When z0_clamp=False and no bore contact is active yet, the single-pin hinge at z_ss is a zero-energy
        # folding mechanism; a temporary tiny rotational stabilizer on iteration 0 moves smoothly into physical
        # bore contact, then drops to exact 0.0 once contact engages.
        if not z0_clamp and not active:
            r_reg = 1.0
            d1_r, d2_r = 2 * i_ss1 + 1, 2 * n1 + 2 * i_ss2 + 1
            kc[d1_r, d1_r] += r_reg
            kc[d2_r, d2_r] += r_reg
            kc[d1_r, d2_r] -= r_reg
            kc[d2_r, d1_r] -= r_reg
        for (i1, i2), bound in active.items():
            d1, d2 = 2 * i1, 2 * n1 + 2 * i2
            kc[d1, d1] += k_cont
            kc[d2, d2] += k_cont
            kc[d1, d2] -= k_cont
            kc[d2, d1] -= k_cont
            fc[d2] += k_cont * bound
            fc[d1] -= k_cont * bound
        u = np.zeros(ndof)
        u[free] = np.linalg.solve(kc[np.ix_(free, free)], fc[free])
        nxt: dict[tuple[int, int], float] = {}
        violations: list[tuple[float, tuple[int, int], float | None]] = []
        for i1, i2, _zv in overlap:
            if i2 == i_ss2:
                continue
            dw = float(u[2 * n1 + 2 * i2] - u[2 * i1])
            if (i1, i2) in active:
                b_old = active[(i1, i2)]
                # Keep active contact iff compressive (no tension).
                if (b_old == g_hi and dw >= g_hi - 1e-12) or (b_old == g_lo and dw <= g_lo + 1e-12):
                    nxt[(i1, i2)] = b_old
                else:
                    violations.append((abs(dw - b_old), (i1, i2), None))
            else:
                if dw > g_hi + 1e-9:
                    nxt[(i1, i2)] = g_hi
                    violations.append((dw - g_hi, (i1, i2), g_hi))
                elif dw < g_lo - 1e-9:
                    nxt[(i1, i2)] = g_lo
                    violations.append((g_lo - dw, (i1, i2), g_lo))
        if nxt == active and (z0_clamp or bool(active)):
            converged = True
            break
        state_key = tuple(sorted((k[0], k[1], round(v, 9)) for k, v in nxt.items()))
        if state_key in seen_states and violations:
            violations.sort(reverse=True)
            _, pair, b_new = violations[0]
            nxt = dict(active)
            if b_new is None:
                nxt.pop(pair, None)
            else:
                nxt[pair] = b_new
        seen_states.add(state_key)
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

    # TRUE non-tautological FE nodal reactions (kc @ u - fc) checked against global static force & moment balance (OPUS-R5-5 / m8).
    r_fe = kc @ u - fc
    v_root_n = float(-r_fe[0])
    if k_r_motor_n_per_mm is not None and z0_clamp:
        m_root = float(k_theta_motor * u[1])
    elif z0_clamp:
        m_root = float(-r_fe[1])
    else:
        m_root = 0.0
    r_brg = float(k_brg * u[2 * n1 + 2 * (n2 - 1)])
    pin_force_n = float(k_pin * (u[d2_ss] - u[d1_ss]))
    force_eq_residual = abs(f_landing_n - v_root_n - r_brg)
    eq_residual = abs(f_landing_n * (z_anchor - z0) - r_brg * (z_brg - z0) - m_root)
    m_anchor = r_brg * (z_brg - z_core_mid) - (f_landing_n * max(0.0, z_anchor - z_core_mid))
    m_hole_abs = abs(m_anchor)

    k_t_m3 = 2.2
    j_sl = math.pi * (sl_od ** 4 - sl_id ** 4) / 32.0
    if sleeved:
        i_p_hole = _i_annulus(P.SMALL_DRUM_CORE_D, sl_od, P.ROPE_HOLE_D)
        ei_p = e_petcf * i_p_hole
        ei_s = e_sleeve * i_sl_hole
        m_petcf = m_hole_abs * ei_p / (ei_p + ei_s)
        m_steel = m_hole_abs * ei_s / (ei_p + ei_s)
        sig_petcf_nom = m_petcf * (P.SMALL_DRUM_CORE_D / 2.0) / i_p_hole
        sig_sleeve_nom = m_steel / s_sl_hole
        # Sample the FULL M3 tap hole span [z_ss - 1.5, z_ss + 1.5] using exact closed-form 2D circular-bore
        # transformed-section composite (subtracting BOTH the 3.0 mm steel tap AND 3.2 mm PET-CF clearance bore;
        # Deep Formal I8 / m4 / NEON-R8-2 / CARBON-R8-1), PLUS explicit M3 epoxy-keep-out bare-sleeve bound.
        sig_sleeve_z2_m3 = 0.0
        sig_sleeve_z2_m3_unbonded = 0.0
        for zq in np.linspace(max(0.0, z_ss - r_m3), z_ss + r_m3, 13):
            _, sig_b_per_m, sig_u_per_m, _ = _small_drum_m3_section_props(
                float(zq), e_sleeve=e_sleeve, e_petcf=e_petcf,
            )
            m_q = abs(_body2_moment_at(float(zq)))
            sig_sleeve_z2_m3 = max(sig_sleeve_z2_m3, m_q * sig_b_per_m)
            sig_sleeve_z2_m3_unbonded = max(sig_sleeve_z2_m3_unbonded, m_q * sig_u_per_m)
        sig_sleeve_z2_m3_notched = k_t_m3 * sig_sleeve_z2_m3
        m_z5_d = abs(_body2_moment_at(P.SMALL_DRUM_B_HUB_STEP_Z))
        i_p_z5 = _i_annulus(drum_petcf_od(P.SMALL_DRUM_B_HUB_STEP_Z), sl_od)
        share_z5 = (e_sleeve * i_sl) / (e_sleeve * i_sl + e_petcf * i_p_z5)
        sig_sleeve_z5 = m_z5_d * share_z5 / s_sl
        m_zend = abs(r_brg * (z_brg - z_shaft_end) - f_landing_n * max(0.0, z_anchor - z_shaft_end))
        i_p_zend = _i_annulus(drum_petcf_od(z_shaft_end), sl_od)
        share_zend = (e_sleeve * i_sl) / (e_sleeve * i_sl + e_petcf * i_p_zend)
        sig_sleeve_z7_comp = m_zend * share_zend / s_sl
        sig_sleeve_z7_bare = m_zend / s_sl
        sig_sleeve_peak = max(sig_sleeve_nom, sig_sleeve_z2_m3, sig_sleeve_z5, sig_sleeve_z7_comp, sig_sleeve_z7_bare)
        # NEON-R6-4: Include closed-tube + M3-net-section torsional shear in sleeve von Mises stress.
        tau_sleeve_nom = torque_nmm * (sl_od / 2.0) / j_sl
        m3_arc_frac = 1.0 - m3_major_d / (math.pi * 0.5 * (sl_od + sl_id))
        tau_sleeve_m3_net = tau_sleeve_nom / m3_arc_frac
        sig_sleeve_nom_vm = math.hypot(sig_sleeve_nom, math.sqrt(3.0) * tau_sleeve_nom)
        sig_sleeve_z2_m3_vm = math.hypot(sig_sleeve_z2_m3, math.sqrt(3.0) * tau_sleeve_nom)
        sig_sleeve_z2_m3_net_vm = math.hypot(sig_sleeve_z2_m3, math.sqrt(3.0) * tau_sleeve_m3_net)
        sig_sleeve_z2_m3_unbonded_net_vm = math.hypot(sig_sleeve_z2_m3_unbonded, math.sqrt(3.0) * tau_sleeve_m3_net)
        sig_sleeve_peak_vm = max(math.hypot(sig_sleeve_peak, math.sqrt(3.0) * tau_sleeve_nom), sig_sleeve_z2_m3_net_vm)
    else:
        i_p_hole = _i_annulus(P.SMALL_DRUM_CORE_D, 0.0, P.ROPE_HOLE_D)
        sig_petcf_nom = m_hole_abs * (P.SMALL_DRUM_CORE_D / 2.0) / i_p_hole
        sig_sleeve_nom = 0.0
        sig_sleeve_z2_m3 = 0.0
        sig_sleeve_z2_m3_unbonded = 0.0
        sig_sleeve_z2_m3_notched = 0.0
        sig_sleeve_z5 = 0.0
        sig_sleeve_z7_comp = 0.0
        sig_sleeve_z7_bare = 0.0
        sig_sleeve_peak = 0.0
        tau_sleeve_nom = 0.0
        sig_sleeve_nom_vm = 0.0
        sig_sleeve_z2_m3_vm = 0.0
        sig_sleeve_z2_m3_net_vm = 0.0
        sig_sleeve_z2_m3_unbonded_net_vm = 0.0
        sig_sleeve_peak_vm = 0.0

    # At z = 0^-, the sleeve starts in mid-air (ABAD_DRUM_GAP = 1.0 mm off the motor plate), so M_sleeve(0^-) == 0
    # and the bare 5.0 mm motor shaft D-flat carries 100% of M(z = 0^-) plus scaled D-flat torsion (NEON-R5-1 / m2 / I1).
    m_at_z0 = m_root - v_root_n * (0.0 - z0)
    tau_round = 16.0 * torque_nmm / (math.pi * (P.SMALL_DRUM_BORE_D ** 3))
    sig_shaft_root = abs(m_root) / s_sh5
    sig_shaft_root_vm = math.hypot(sig_shaft_root, math.sqrt(3.0) * tau_round)
    sig_shaft_dflat = abs(m_at_z0) / df_props["s_min_mm3"]
    sig_shaft_dflat_flat_mid = abs(m_at_z0) / df_props["s_flat_mid_mm3"]
    sig_shaft_dflat_vm = max(
        math.hypot(sig_shaft_dflat, math.sqrt(3.0) * df_props["tau_arc_fac"] * tau_round),
        math.hypot(sig_shaft_dflat_flat_mid, math.sqrt(3.0) * df_props["tau_flat_fac"] * tau_round),
    )
    sig_dowel = abs(r_brg) * (z_brg - z_total) / s_dow3

    motor_brg_rear_n = abs(m_root) / motor_bearing_spacing_mm
    motor_brg_front_n = abs(v_root_n) + motor_brg_rear_n

    return {
        "z_anchor_mm": float(z_anchor),
        "z_shaft_end_mm": float(z_shaft_end),
        "e_shaft_mpa": e_shaft,
        "e_sleeve_mpa": e_sleeve,
        "dflat_s_ratio": df_props["s_ratio"],
        "converged": float(converged),
        "r_brg_n": r_brg,
        "v_root_n": v_root_n,
        "m_root_nmm": m_root,
        "m_z0_nmm": m_at_z0,
        "m_anchor_nmm": m_anchor,
        "pin_force_n": pin_force_n,
        "force_eq_residual_n": force_eq_residual,
        "equilibrium_residual_nmm": eq_residual,
        "petcf_nom_mpa": sig_petcf_nom,
        "petcf_notched_mpa": k_t * sig_petcf_nom,
        "sleeve_nom_mpa": sig_sleeve_nom,
        "sleeve_tau_nom_mpa": tau_sleeve_nom,
        "sleeve_nom_vm_mpa": sig_sleeve_nom_vm,
        "sleeve_z2_m3_mpa": sig_sleeve_z2_m3,
        "sleeve_z2_m3_unbonded_mpa": sig_sleeve_z2_m3_unbonded,
        "sleeve_z2_m3_vm_mpa": sig_sleeve_z2_m3_vm,
        "sleeve_z2_m3_net_vm_mpa": sig_sleeve_z2_m3_net_vm,
        "sleeve_z2_m3_unbonded_net_vm_mpa": sig_sleeve_z2_m3_unbonded_net_vm,
        "sleeve_z2_m3_notched_mpa": sig_sleeve_z2_m3_notched,
        "sleeve_z5_mpa": sig_sleeve_z5,
        "sleeve_z7_comp_mpa": sig_sleeve_z7_comp,
        "sleeve_z7_bare_mpa": sig_sleeve_z7_bare,
        "sleeve_peak_mpa": sig_sleeve_peak,
        "sleeve_peak_vm_mpa": sig_sleeve_peak_vm,
        "shaft_root_mpa": sig_shaft_root,
        "shaft_root_vm_mpa": sig_shaft_root_vm,
        "shaft_dflat_mpa": sig_shaft_dflat,
        "shaft_dflat_vm_mpa": sig_shaft_dflat_vm,
        "dowel_mpa": sig_dowel,
        "r_brg_693_c0_ratio": abs(r_brg) / P.BEARING_693_C0_N,
        "motor_brg_rear_n": motor_brg_rear_n,
        "motor_brg_front_n": motor_brg_front_n,
        "motor_brg_685_c0_ratio": motor_brg_front_n / P.BEARING_685_C0_N,
        "motor_brg_695_c0_ratio": motor_brg_front_n / P.BEARING_695_C0_N,
        "bore_contact": float(len(active) > 0),
        "w_eval_mm": float(u[2 * n1 + 2 * int(np.argmin(np.abs(z2 - z_eval_deflection_mm)))]) if z_eval_deflection_mm is not None else 0.0,
    }


def small_drum_a_beam_analysis(
    f_landing_n: float = 340.5,
    z0: float = -5.0,
    z0_clamp: bool = True,
    k_brg: float = P.JOINT_A_693_STIFFNESS_FLOOR_N_PER_MM,
    e_petcf: float = 3500.0,
    gap_mm: float = 0.0,
    z_anchor: float | None = None,
    one_sided_sign: float = 0.0,
    torque_nmm: float | None = None,
    motor_bearing_spacing_mm: float = P.MOTOR_BEARING_SPACING_MM,
    k_r_motor_n_per_mm: float | None = None,
    sleeved: bool = True,
) -> dict[str, float]:
    """Coupled two-body contact beam analysis for short-hub capstan_small_drum_a (pitch joint A & ab/ad; I3 / NEON-R6-3).
    Defaults to live CAD (`sleeved=True`: bonded 17.5 mm 8x5 mm 304 SS sleeve + 6.5 mm 5x3 mm dowel bushing); pass
    `sleeved=False` to evaluate the historical un-sleeved PET-CF baseline."""
    return small_drum_b_beam_analysis(
        f_landing_n=f_landing_n, z0=z0, z0_clamp=z0_clamp, k_brg=k_brg, e_petcf=e_petcf,
        gap_mm=gap_mm, sleeved=sleeved, z_anchor=z_anchor, one_sided_sign=one_sided_sign,
        torque_nmm=torque_nmm, motor_bearing_spacing_mm=motor_bearing_spacing_mm,
        k_r_motor_n_per_mm=k_r_motor_n_per_mm, hub_ext=0.0,
    )


def small_drum_a_interlayer_metrics(
    k_brg_joint_a: float = P.JOINT_A_693_STIFFNESS_FLOOR_N_PER_MM,
    k_brg_abad: float = P.ABAD_693_STIFFNESS_FLOOR_N_PER_MM,
) -> dict[str, float]:
    """Explicit PET-CF notched interlayer tension audit of capstan_small_drum_a across working (164.8 N) and D50
    landing (345/32.3 N & 345/0 N slack-out) loads across Joint A (k=450.0 floor), Ab/Ad (k=450.0 floor; live
    h=1.5/2.0 hip pads 482.6-529.2 N/mm), elastic motor bearings (k_r = 20,000 & series internal-shaft compliance),
    and D56 clamped/pinned bounds (NEON-R6-3 / NEON-R11-1 / OPUS-R11-2 / NEON-R12-3 / OPUS-R13-1).
    Evaluates BOTH the un-sleeved PET-CF baseline (which fails at 13.18-23.90 MPa > 12 MPa across elast20k/D56/pinned,
    with clamped ab/ad 11.63 MPa at the 450 N/mm floor / 12.24 MPa at live h=1.5 Right 482.6 N/mm) AND the live bonded
    8x5 mm 304 SS sleeved capstan_small_drum_a (<= 4.01 MPa at E_petcf = 3500 MPa, <= 5.39 MPa at E_petcf = 5000 MPa; <= 12 MPa)."""
    z_mid = small_drum_core_mid(0.0)
    grooves = (z_mid - 2.0 * P.ROPE_GROOVE_PITCH, z_mid, z_mid + 2.0 * P.ROPE_GROOVE_PITCH)
    t_wrk = (167.7 - 32.3) * (P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0)
    d50_32 = (340.5, (345.0 - 32.3) * (P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0))
    d50_0 = (345.0, 345.0 * (P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0))
    k_r_ser = motor_bearing_series_kr_n_per_mm()

    def _max_over_grooves(
        f: float, t: float, z0: float, cl: bool, kb: float, gap: float, sleeved: bool,
        kr: float | None = None, osign: float = 0.0, e_petcf: float = 3500.0,
    ):
        runs = [
            small_drum_a_beam_analysis(
                f_landing_n=f, torque_nmm=t, z0=z0, z0_clamp=cl, k_brg=kb, e_petcf=e_petcf, gap_mm=gap,
                z_anchor=za, one_sided_sign=osign, k_r_motor_n_per_mm=kr, sleeved=sleeved,
            )
            for za in grooves
        ]
        return runs, max(r["petcf_notched_mpa"] for r in runs)

    # Un-sleeved baseline (NEON-R6-3 proof that bare PET-CF Drum A fails 12 MPa under D50 landing):
    _, u_wrk = _max_over_grooves(164.8, t_wrk, -5.0, True, k_brg_abad, 0.05, False, 20000.0)
    _, u_ja_cl = _max_over_grooves(*d50_32, -5.0, True, k_brg_joint_a, 0.05, False)
    _, u_ja_el = _max_over_grooves(*d50_32, -5.0, True, k_brg_joint_a, 0.05, False, 20000.0)
    _, u_ab_cl = _max_over_grooves(*d50_32, -5.0, True, k_brg_abad, 0.05, False)
    _, u_ab_el = _max_over_grooves(*d50_32, -5.0, True, k_brg_abad, 0.05, False, 20000.0)
    _, u_d56_cl = _max_over_grooves(*d50_32, 0.0, True, 1e12, 0.05, False)
    _, u_d56_pn = _max_over_grooves(*d50_32, 0.0, False, 1e12, 0.05, False)
    _, u_in_pn = _max_over_grooves(*d50_32, -5.0, False, k_brg_abad, 0.05, False)

    # Live sleeved Drum A across ALL working & D50 states, BCs, stiffnesses, and contact states:
    all_runs: list[dict[str, float]] = []
    wrk_runs: list[dict[str, float]] = []
    for kb in (k_brg_joint_a, k_brg_abad):
        for cl, gap, kr in ((True, 0.0, None), (True, 0.05, None), (True, 0.05, 20000.0), (True, 0.05, k_r_ser), (False, 0.05, None)):
            rs, _ = _max_over_grooves(164.8, t_wrk, -5.0, cl, kb, gap, True, kr)
            wrk_runs.extend(rs)
            all_runs.extend(rs)
    d50_runs: list[dict[str, float]] = []
    d50_runs_e5000: list[dict[str, float]] = []
    for f_l, t_l in (d50_32, d50_0):
        for z0, kb in ((0.0, 1e12), (-5.0, k_brg_joint_a), (-5.0, k_brg_abad)):
            for cl, gap, kr, osg in (
                (True, 0.0, None, 0.0),
                (True, 0.05, None, 0.0),
                (True, 0.05, None, +1.0),
                (True, 0.05, None, -1.0),
                (True, 0.05, 20000.0, 0.0),
                (True, 0.05, k_r_ser, 0.0),
                (False, 0.05, None, 0.0),
            ):
                if z0 == 0.0 and (kr is not None or osg != 0.0):
                    continue
                rs, _ = _max_over_grooves(f_l, t_l, z0, cl, kb, gap, True, kr, osg, e_petcf=3500.0)
                d50_runs.extend(rs)
                all_runs.extend(rs)
                rs5, _ = _max_over_grooves(f_l, t_l, z0, cl, kb, gap, True, kr, osg, e_petcf=5000.0)
                d50_runs_e5000.extend(rs5)
                all_runs.extend(rs5)

    conv_ok = all(
        r["converged"] == 1.0 and r["force_eq_residual_n"] < 1e-4 and r["equilibrium_residual_nmm"] < 1e-3
        for r in all_runs
    )
    return {
        "unsleeved_working_max_notched_mpa": u_wrk,
        "unsleeved_joint_a_clamped_d50_notched_mpa": u_ja_cl,
        "unsleeved_joint_a_elast20k_d50_notched_mpa": u_ja_el,
        "unsleeved_abad_clamped_d50_notched_mpa": u_ab_cl,
        "unsleeved_abad_elast20k_d50_notched_mpa": u_ab_el,
        "unsleeved_d56_clamped_d50_notched_mpa": u_d56_cl,
        "unsleeved_d56_pinned_d50_notched_mpa": u_d56_pn,
        "unsleeved_insitu_pinned_d50_notched_mpa": u_in_pn,
        "sleeved_working_max_notched_mpa": max(r["petcf_notched_mpa"] for r in wrk_runs),
        "sleeved_d50_max_notched_mpa": max(r["petcf_notched_mpa"] for r in d50_runs),
        "sleeved_d50_max_notched_mpa_e5000": max(r["petcf_notched_mpa"] for r in d50_runs_e5000),
        "sleeved_d50_max_sleeve_vm_mpa": max(r["sleeve_peak_vm_mpa"] for r in d50_runs),
        "sleeved_d50_max_sleeve_vm_mpa_e5000": max(r["sleeve_peak_vm_mpa"] for r in d50_runs_e5000),
        "sleeved_d50_max_shaft_dflat_vm_mpa": max(r["shaft_dflat_vm_mpa"] for r in d50_runs),
        "sleeved_d50_max_shaft_dflat_vm_mpa_e5000": max(r["shaft_dflat_vm_mpa"] for r in d50_runs_e5000),
        "sleeved_d50_max_dowel_mpa": max(r["dowel_mpa"] for r in d50_runs + d50_runs_e5000),
        "all_converged_and_equilibrated": float(conv_ok),
    }


def small_drum_b_fatigue_metrics(
    k_brg: float = P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM,
    gap_mm: float = 0.025,
    k_f_shaft: float = 1.5,
    k_fsm_shaft: float = 1.5,
    k_f_sleeve_m3: float = 2.2,
    k_f_sleeve_torsion: float = 2.0,
    se_304_mpa: float = 190.0,
    su_304_mpa: float = 515.0,
    su_52100_mpa: float = 2000.0,
    se_annealed_drill_rod_mpa: float = 260.0,
    su_annealed_drill_rod_mpa: float = 650.0,
) -> dict[str, float]:
    """Rotating-bending + mean-torsion fatigue & consistent elastic 693ZZ compliance analysis of Small Drum B
    at the worst outer rope groove (z = 29.85 mm) under D52 working load (164.8 N, T = 981.65 N*mm) and standing
    preload (127.6 N, T = 0) across rigid-clamp, elastic motor-bearing (k_r = 20,000 N/mm), and series
    bearing+internal-shaft-bending (k_r_series = 10,560 N/mm) bounds (Deep Formal M2 / CARBON-R6-2 / NEON-R6-4):
    - Sweeps physical one-sided set-screw slip clearance (gap_mm >= 0.005 mm, one_sided_sign = +/-1.0) on the 304 SS
      M3 tap WITH closed-tube working torsion tau_nom = 11.52 MPa (Peterson hole-in-tube torsion Kt_t = 2.0) in
      Shigley DE-Goodman (alongside bending-only and zero-clearance references).
    - Applies Shigley DE-Goodman including working mean torsion t_wrk across opposite-arc and flat-mid stations
      on the 52100 H&G shaft (rigid, k_r=20k, series k_r=10,560) and annealed drill rod.
    - Reports D50 693ZZ reactions under the EXACT SAME elastic (k_r=20k) and series (k_r=10,560) motor BCs so
      elastic 693ZZ C0 exceedance (151.4-177.6 N at 400 N/mm floor; 155.1-181.2 N at live coupled k_b = 423.6 N/mm > 150 N) is never masked by an incompatible rigid clamp."""
    z_outer = small_drum_core_mid(P.SMALL_DRUM_B_HUB_EXT) + 2.0 * P.ROPE_GROOVE_PITCH  # 29.85 mm
    t_wrk = (167.7 - 32.3) * (P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0)
    k_r_ser = motor_bearing_series_kr_n_per_mm()
    r_wrk_rigid = small_drum_b_beam_analysis(
        f_landing_n=164.8, torque_nmm=t_wrk, z0=-5.0, z0_clamp=True, k_brg=k_brg,
        e_petcf=3500.0, gap_mm=0.0, z_anchor=z_outer,
    )
    r_wrk_elast = small_drum_b_beam_analysis(
        f_landing_n=164.8, torque_nmm=t_wrk, z0=-5.0, z0_clamp=True, k_brg=k_brg,
        e_petcf=3500.0, gap_mm=0.0, z_anchor=z_outer, k_r_motor_n_per_mm=20000.0,
    )
    r_wrk_ser = small_drum_b_beam_analysis(
        f_landing_n=164.8, torque_nmm=t_wrk, z0=-5.0, z0_clamp=True, k_brg=k_brg,
        e_petcf=3500.0, gap_mm=0.0, z_anchor=z_outer, k_r_motor_n_per_mm=k_r_ser,
    )
    r_wrk_pos = small_drum_b_beam_analysis(
        f_landing_n=164.8, torque_nmm=t_wrk, z0=-5.0, z0_clamp=True, k_brg=k_brg,
        e_petcf=3500.0, gap_mm=gap_mm, one_sided_sign=+1.0, z_anchor=z_outer,
    )
    r_wrk_neg = small_drum_b_beam_analysis(
        f_landing_n=164.8, torque_nmm=t_wrk, z0=-5.0, z0_clamp=True, k_brg=k_brg,
        e_petcf=3500.0, gap_mm=gap_mm, one_sided_sign=-1.0, z_anchor=z_outer,
    )
    r_pre_rigid = small_drum_b_beam_analysis(
        f_landing_n=127.6, torque_nmm=0.0, z0=-5.0, z0_clamp=True, k_brg=k_brg,
        e_petcf=3500.0, gap_mm=0.0, z_anchor=z_outer,
    )
    df = _dflat_section_props(P.SMALL_DRUM_BORE_D, P.MOTOR_SHAFT_FLAT_DEPTH)
    tau_round = 16.0 * t_wrk / (math.pi * (P.SMALL_DRUM_BORE_D ** 3))
    tau_arc = df["tau_arc_fac"] * tau_round
    tau_flat = df["tau_flat_fac"] * tau_round

    def _de_goodman_shaft(res: dict[str, float], se: float, su: float) -> float:
        s_arc = res["shaft_dflat_mpa"]
        s_flat = abs(res["m_z0_nmm"]) / df["s_flat_mid_mm3"]
        n_arc = 1.0 / (k_f_shaft * s_arc / se + k_fsm_shaft * math.sqrt(3.0) * tau_arc / su)
        n_flat = 1.0 / (k_f_shaft * s_flat / se + k_fsm_shaft * math.sqrt(3.0) * tau_flat / su)
        return min(n_arc, n_flat)

    sig_a_rigid = r_wrk_rigid["shaft_dflat_mpa"]
    sig_a_elast = r_wrk_elast["shaft_dflat_mpa"]
    sig_a_pre = r_pre_rigid["shaft_dflat_mpa"]
    sf_52100_rigid = _de_goodman_shaft(r_wrk_rigid, P.MOTOR_SHAFT_HARDENED_SE_MPA, su_52100_mpa)
    sf_52100_elast = _de_goodman_shaft(r_wrk_elast, P.MOTOR_SHAFT_HARDENED_SE_MPA, su_52100_mpa)
    sf_52100_ser = _de_goodman_shaft(r_wrk_ser, P.MOTOR_SHAFT_HARDENED_SE_MPA, su_52100_mpa)
    sf_annealed = _de_goodman_shaft(r_wrk_rigid, se_annealed_drill_rod_mpa, su_annealed_drill_rod_mpa)

    tau_sl_wrk = r_wrk_rigid["sleeve_tau_nom_mpa"]
    sig_m3_zero = r_wrk_rigid["sleeve_z2_m3_mpa"]
    sig_m3_pos = r_wrk_pos["sleeve_z2_m3_mpa"]
    sig_m3_neg = r_wrk_neg["sleeve_z2_m3_mpa"]
    sig_m3_alt = 0.5 * (sig_m3_pos + sig_m3_neg)
    sig_m3_mean = 0.5 * abs(sig_m3_pos - sig_m3_neg)
    sf_m3_goodman_bend_only = 1.0 / (k_f_sleeve_m3 * sig_m3_alt / se_304_mpa + k_f_sleeve_m3 * sig_m3_mean / su_304_mpa)
    sig_m3_mean_vm = math.hypot(k_f_sleeve_m3 * sig_m3_mean, math.sqrt(3.0) * k_f_sleeve_torsion * tau_sl_wrk)
    sf_m3_goodman = 1.0 / (k_f_sleeve_m3 * sig_m3_alt / se_304_mpa + sig_m3_mean_vm / su_304_mpa)
    sig_m3_peak_vm = math.hypot(k_f_sleeve_m3 * max(sig_m3_pos, sig_m3_neg), math.sqrt(3.0) * k_f_sleeve_torsion * tau_sl_wrk)
    sf_m3_peak = se_304_mpa / sig_m3_peak_vm
    # CARBON-R8-1: M3 epoxy-keep-out bare-sleeve fatigue sensitivity (i_p = 0 across z <= 3.6 mm):
    sig_m3_unb_pos = r_wrk_pos["sleeve_z2_m3_unbonded_mpa"]
    sig_m3_unb_neg = r_wrk_neg["sleeve_z2_m3_unbonded_mpa"]
    sig_m3_unb_alt = 0.5 * (sig_m3_unb_pos + sig_m3_unb_neg)
    sig_m3_unb_mean = 0.5 * abs(sig_m3_unb_pos - sig_m3_unb_neg)
    sig_m3_unb_mean_vm = math.hypot(k_f_sleeve_m3 * sig_m3_unb_mean, math.sqrt(3.0) * k_f_sleeve_torsion * tau_sl_wrk)
    sf_m3_goodman_unbonded = 1.0 / (k_f_sleeve_m3 * sig_m3_unb_alt / se_304_mpa + sig_m3_unb_mean_vm / su_304_mpa)

    # Consistent elastic motor-bearing & series internal-shaft D50 693ZZ reactions (NEON-R6-4):
    t_32 = (345.0 - 32.3) * (P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0)
    t_0 = 345.0 * (P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0)
    r693_32_el20 = abs(small_drum_b_beam_analysis(340.5, torque_nmm=t_32, z0=-5.0, z0_clamp=True, k_brg=k_brg, gap_mm=0.0, z_anchor=z_outer, k_r_motor_n_per_mm=20000.0)["r_brg_n"])
    r693_32_ser = abs(small_drum_b_beam_analysis(340.5, torque_nmm=t_32, z0=-5.0, z0_clamp=True, k_brg=k_brg, gap_mm=0.0, z_anchor=z_outer, k_r_motor_n_per_mm=k_r_ser)["r_brg_n"])
    r693_0_el20_1s = max(
        abs(small_drum_b_beam_analysis(345.0, torque_nmm=t_0, z0=-5.0, z0_clamp=True, k_brg=k_brg, gap_mm=0.05, one_sided_sign=sgn, z_anchor=z_outer, k_r_motor_n_per_mm=20000.0)["r_brg_n"])
        for sgn in (+1.0, -1.0)
    )
    r693_0_ser_1s = max(
        abs(small_drum_b_beam_analysis(345.0, torque_nmm=t_0, z0=-5.0, z0_clamp=True, k_brg=k_brg, gap_mm=0.05, one_sided_sign=sgn, z_anchor=z_outer, k_r_motor_n_per_mm=k_r_ser)["r_brg_n"])
        for sgn in (+1.0, -1.0)
    )

    return {
        "z_anchor_mm": z_outer,
        "k_brg_n_per_mm": k_brg,
        "k_r_series_n_per_mm": k_r_ser,
        "gap_mm": gap_mm,
        "shaft_preload_dflat_amp_mpa": sig_a_pre,
        "shaft_working_dflat_amp_rigid_mpa": sig_a_rigid,
        "shaft_working_dflat_amp_elastic_mpa": sig_a_elast,
        "shaft_working_tau_arc_mpa": tau_arc,
        "shaft_working_tau_flat_mpa": tau_flat,
        "shaft_fatigue_sf_52100_rigid": sf_52100_rigid,
        "shaft_fatigue_sf_52100_elastic": sf_52100_elast,
        "shaft_fatigue_sf_52100_series": sf_52100_ser,
        "shaft_fatigue_sf_52100_elastic_pure_bending": P.MOTOR_SHAFT_HARDENED_SE_MPA / (k_f_shaft * sig_a_elast),
        "shaft_fatigue_sf_annealed_drill_rod": sf_annealed,
        "sleeve_working_tau_nom_mpa": tau_sl_wrk,
        "sleeve_m3_working_pos_mpa": sig_m3_pos,
        "sleeve_m3_working_neg_mpa": sig_m3_neg,
        "sleeve_m3_working_amp_mpa": sig_m3_alt,
        "sleeve_m3_working_mean_mpa": sig_m3_mean,
        "sleeve_m3_working_amp_zero_gap_mpa": sig_m3_zero,
        "sleeve_m3_fatigue_sf": sf_m3_goodman,
        "sleeve_m3_fatigue_sf_unbonded": sf_m3_goodman_unbonded,
        "sleeve_m3_working_unbonded_pos_mpa": sig_m3_unb_pos,
        "sleeve_m3_working_unbonded_neg_mpa": sig_m3_unb_neg,
        "sleeve_m3_fatigue_sf_bending_only": sf_m3_goodman_bend_only,
        "sleeve_m3_fatigue_sf_peak": sf_m3_peak,
        "sleeve_m3_fatigue_sf_zero_gap": se_304_mpa / (k_f_sleeve_m3 * sig_m3_zero),
        "r_693_d50_32_elast20k_n": r693_32_el20,
        "r_693_d50_32_series_n": r693_32_ser,
        "r_693_d50_0_elast20k_1s_n": r693_0_el20_1s,
        "r_693_d50_0_series_1s_n": r693_0_ser_1s,
    }


def small_drum_b_bending_stress_mpa(
    f_landing_n: float = 340.5,
    k_t: float = 2.28,
    k_brg: float = P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM,
) -> tuple[float, float]:
    """Worst-case nominal and Peterson-notched (K_t = 2.28) rotating inter-layer PET-CF sigma_zz bending stress
    (MPa) at capstan_small_drum_b's 1.4 mm rope cross hole under D50 hard-landing load (including 345/0 N slack-out
    and E_petcf = 5000 MPa on pinned BCs; NEON-R8-2), solved via the exact two-body contact Hermite beam over the
    full bearing span across D56 rigid-693 and in-situ carrier-floor bounds (clamped/pinned, tight & one-sided
    set-screw-seated, all rope groove positions; NEON-R4-4 / M1 / m13)."""
    z_mid = small_drum_core_mid(P.SMALL_DRUM_B_HUB_EXT)
    grooves = (z_mid - 2.0 * P.ROPE_GROOVE_PITCH, z_mid, z_mid + 2.0 * P.ROPE_GROOVE_PITCH)
    r_small = P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0
    load_pairs = [(f_landing_n, None)]
    if f_landing_n < 345.0:
        load_pairs.append((345.0, 345.0 * r_small))
    cases = []
    for f_l, t_l in load_pairs:
        for ep in (3500.0, 5000.0):
            for za in grooves:
                cases.append(small_drum_b_beam_analysis(f_l, torque_nmm=t_l, z0=0.0, z0_clamp=True, k_brg=1e12, e_petcf=ep, gap_mm=0.05, k_t=k_t, z_anchor=za))
                cases.append(small_drum_b_beam_analysis(f_l, torque_nmm=t_l, z0=0.0, z0_clamp=False, k_brg=1e12, e_petcf=ep, gap_mm=0.05, k_t=k_t, z_anchor=za))
                cases.append(small_drum_b_beam_analysis(f_l, torque_nmm=t_l, z0=-5.0, z0_clamp=True, k_brg=k_brg, e_petcf=ep, gap_mm=0.0, k_t=k_t, z_anchor=za))
                cases.append(small_drum_b_beam_analysis(f_l, torque_nmm=t_l, z0=-5.0, z0_clamp=False, k_brg=k_brg, e_petcf=ep, gap_mm=0.05, k_t=k_t, z_anchor=za))
    worst = max(cases, key=lambda r: r["petcf_notched_mpa"])
    return worst["petcf_nom_mpa"], worst["petcf_notched_mpa"]


def small_drum_checks(
    k_brg_b: float = P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM,
    k_brg_abad: float = P.ABAD_693_STIFFNESS_FLOOR_N_PER_MM,
) -> dict[str, bool]:
    """Fit, Lamé sleeve-bond, fatigue and coupled-beam strength checks for both small drum variants."""
    gap, t = P.ABAD_DRUM_GAP, P.PITCH_MOTOR_PLATE_T
    ext_b = P.SMALL_DRUM_B_HUB_EXT
    rope_a = P.PITCH_MOTOR_PLATE_Y1 + gap + small_drum_core_mid(0.0)
    rope_b = P.PITCH_MOTOR_PLATE_Y1 + gap + small_drum_core_mid(ext_b)
    engage = P.MOTOR_SHAFT_LEN - t - gap
    sleeve_bore = P.SMALL_DRUM_B_SLEEVE_BORE_D
    # OPUS-R7-4: Non-tautological B-Rep & stack-clearance check (replaces dead SMALL_DRUM_BORE_DEPTH identity):
    # checks real B-Rep length & through-bore on both variants AND verifies live MOTOR_SHAFT_LEN engagement
    # seats the M3 set screw while clearing both the rope cross-hole (>= 0.5 mm) and 5x3 dowel bushing (>= 2.0 mm).
    bore_stack_ok = (
        P.SMALL_DRUM_B_SLEEVE_ID == P.SMALL_DRUM_BORE_D
        and abs(engage - P.SMALL_DRUM_SHAFT_ENGAGE) < 1e-9
        and engage >= P.SMALL_DRUM_SET_SCREW_Z + P.SMALL_DRUM_SET_SCREW / 2
    )
    m3_clear_ok = P.SMALL_DRUM_SET_SCREW_CLEAR_D >= P.SMALL_DRUM_SET_SCREW + 0.2 - 1e-9
    pin_m3 = cq.Solid.makeCylinder(
        3.05 / 2.0, 2.45, cq.Vector(4.05, 0.0, P.SMALL_DRUM_SET_SCREW_Z), cq.Vector(1, 0, 0)
    )
    for h_ext in (0.0, ext_b):
        tot_h = P.small_drum_length(h_ext)
        dowel0_h = tot_h - P.SMALL_DRUM_DOWEL_PRESS_DEPTH
        anchor_h = small_drum_core_mid(h_ext)
        sd_val = small_drum(h_ext).val()
        bb = sd_val.BoundingBox()
        brep_len_ok = abs(bb.zmin) < 1e-6 and abs(bb.zmax - tot_h) < 1e-6
        bore_open_ok = all(
            (not sd_val.isInside(cq.Vector(-(sleeve_bore / 2 - 0.05), 0.0, zp)))
            and sd_val.isInside(cq.Vector(-(sleeve_bore / 2 + 0.5), 0.0, zp))
            for zp in (1.0, anchor_h, tot_h - 1.0)
        )
        stack_clear_ok = (
            engage + 2.0 <= dowel0_h
            and engage + 0.5 <= anchor_h - P.ROPE_HOLE_D / 2
            and anchor_h + P.ROPE_HOLE_D / 2 + 0.5 <= dowel0_h
        )
        bore_stack_ok = bore_stack_ok and brep_len_ok and bore_open_ok and stack_clear_ok
        m3_clear_ok = (
            m3_clear_ok
            and sd_val.intersect(pin_m3).Volume() < 1e-6
            and sd_val.isInside(cq.Vector(5.0, 0.0, 0.2))
            and sd_val.isInside(cq.Vector(5.0, 0.0, P.SMALL_DRUM_HUB_LEN - 0.2))
        )
    checks = {
        "drum A core on rope plane A": abs(rope_a - P.ROPE_PLANE_A_Y) < 1e-6,
        "drum B core on rope plane B": abs(rope_b - P.ROPE_PLANE_B_Y) < 1e-6,
        "full-length 8x5 sleeve bore matches drum B-Rep and shaft clears cross hole & dowel bushing": bore_stack_ok,
        "set screw bears on the shaft": P.SMALL_DRUM_SET_SCREW_Z + P.SMALL_DRUM_SET_SCREW / 2 <= engage
        and P.SMALL_DRUM_SET_SCREW_Z + P.SMALL_DRUM_SET_SCREW_CLEAR_D / 2 <= P.SMALL_DRUM_HUB_LEN,
        "PET-CF outer hub wall has 3.2 mm M3 clearance bore into tapped steel sleeve": m3_clear_ok,
        "dowel passes through the 693": P.SMALL_DRUM_DOWEL_PROTRUSION >= P.BEARING_693[2] + P.OUTBOARD_BEARING_GAP,
    }
    for side, tag in ((1, "left"), (-1, "right")):
        dv = P.abad_drive(side)
        core = dv["plate_inner_x"] - dv["facing"] * (gap + small_drum_core_mid(0.0))
        checks[f"{tag} ab/ad drum core on its rope plane"] = abs(core - dv["rope_x"]) < 1e-6
    total_a = P.small_drum_length(0.0)
    dowel0_a = total_a - P.SMALL_DRUM_DOWEL_PRESS_DEPTH
    anchor_a = small_drum_core_mid(0.0)
    checks["drum A: shaft engagement clear of dowel bushing >= 2 mm and cross hole >= 0.5 mm"] = (
        dowel0_a - engage >= 2.0
        and anchor_a - P.ROPE_HOLE_D / 2 - engage >= 0.5
        and dowel0_a - (anchor_a + P.ROPE_HOLE_D / 2) >= 0.5
    )
    checks["drum A: PET-CF wall around 8x5 steel sleeve >= 2 mm at hub, core and boss"] = (
        (P.SMALL_DRUM_HUB_D - sleeve_bore) / 2 >= 2.0 - 1e-9
        and (P.SMALL_DRUM_CORE_D - sleeve_bore) / 2 >= 2.0 - 1e-9
        and (P.SMALL_DRUM_BOSS_D - sleeve_bore) / 2 >= 2.0 - 1e-9
    )
    fit_a = small_drum_sleeve_fit_metrics(hub_ext=0.0)
    checks["drum A: bonded slip/transition 8x5 sleeve fit clears Lamé hoop & bond shear limits"] = (
        fit_a["max_hoop_mpa"] <= 10.0 and fit_a["max_hoop_notched_mpa"] <= 30.0
        and fit_a["bond_shear_landing_mpa"] <= 2.0 and fit_a["bond_sf_at_10mpa_adhesive"] >= 5.0
    )
    sf_allow_shaft = P.MOTOR_SHAFT_SY_MIN_MPA / P.SHAFT_STATIC_SF  # uniform SF >= 1.25 for Drum A & B at E=3500 & E=5000
    da_m = small_drum_a_interlayer_metrics(k_brg_abad=k_brg_abad)
    checks["drum A: sleeved D50 PET-CF notched sigma_zz <= 12 MPa (E=3500 & E=5000 <= 5.45 MPa), sleeve VM <= 190 MPa & shaft within yield (SF >= 1.25; NEON-R6-3 / NEON-R9-3 / OPUS-R10-2)"] = (
        da_m["all_converged_and_equilibrated"] == 1.0
        and da_m["sleeved_d50_max_notched_mpa"] <= 12.0
        and da_m["sleeved_d50_max_notched_mpa_e5000"] <= 5.45
        and da_m["sleeved_d50_max_sleeve_vm_mpa"] <= 190.0
        and da_m["sleeved_d50_max_sleeve_vm_mpa_e5000"] <= 190.0
        and da_m["sleeved_d50_max_shaft_dflat_vm_mpa"] <= sf_allow_shaft
        and da_m["sleeved_d50_max_shaft_dflat_vm_mpa_e5000"] <= sf_allow_shaft
        and da_m["sleeved_d50_max_dowel_mpa"] <= 400.0
    )
    checks["drum B: PET-CF wall around 8x5 steel sleeve >= 2 mm at hub, core and boss"] = (
        (P.SMALL_DRUM_HUB_D - sleeve_bore) / 2 >= 2.0 - 1e-9
        and (P.SMALL_DRUM_CORE_D - sleeve_bore) / 2 >= 2.0 - 1e-9
        and (P.SMALL_DRUM_B_BOSS_D - sleeve_bore) / 2 >= 2.0 - 1e-9
    )
    fit = small_drum_b_sleeve_fit_metrics()
    checks["drum B: bonded slip/transition 8x5 sleeve fit clears Lamé hoop & bond shear limits"] = (
        fit["max_hoop_mpa"] <= 10.0 and fit["max_hoop_notched_mpa"] <= 30.0
        and fit["bond_shear_landing_mpa"] <= 2.0 and fit["bond_sf_at_10mpa_adhesive"] >= 5.0
    )
    z_mid = small_drum_core_mid(ext_b)
    grooves = (z_mid - 2.0 * P.ROPE_GROOVE_PITCH, z_mid, z_mid + 2.0 * P.ROPE_GROOVE_PITCH)
    d50_states = (
        (340.5, (345.0 - 32.3) * (P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0)),  # 345/32.3 N
        (345.0, 345.0 * (P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0)),           # 345/0 N slack-out (CARBON-R6-2)
    )
    all_b = []
    clamped_rigid = []
    for f_lnd, t_lnd in d50_states:
        for za in grooves:
            for ep in (3500.0, 5000.0):
                r_d56_cl = small_drum_b_beam_analysis(f_landing_n=f_lnd, torque_nmm=t_lnd, z0=0.0, z0_clamp=True, k_brg=1e12, e_petcf=ep, gap_mm=0.05, z_anchor=za)
                r_d56_pn = small_drum_b_beam_analysis(f_landing_n=f_lnd, torque_nmm=t_lnd, z0=0.0, z0_clamp=False, k_brg=1e12, e_petcf=ep, gap_mm=0.05, z_anchor=za)
                r_tight = small_drum_b_beam_analysis(f_landing_n=f_lnd, torque_nmm=t_lnd, z0=-5.0, z0_clamp=True, k_brg=k_brg_b, e_petcf=ep, gap_mm=0.0, z_anchor=za)
                r_1sp = small_drum_b_beam_analysis(f_landing_n=f_lnd, torque_nmm=t_lnd, z0=-5.0, z0_clamp=True, k_brg=k_brg_b, e_petcf=ep, gap_mm=0.05, one_sided_sign=+1.0, z_anchor=za)
                r_1sm = small_drum_b_beam_analysis(f_landing_n=f_lnd, torque_nmm=t_lnd, z0=-5.0, z0_clamp=True, k_brg=k_brg_b, e_petcf=ep, gap_mm=0.05, one_sided_sign=-1.0, z_anchor=za)
                r_pn = small_drum_b_beam_analysis(f_landing_n=f_lnd, torque_nmm=t_lnd, z0=-5.0, z0_clamp=False, k_brg=k_brg_b, e_petcf=ep, gap_mm=0.05, z_anchor=za)
                all_b.extend([r_d56_cl, r_d56_pn, r_tight, r_1sp, r_1sm, r_pn])
                clamped_rigid.extend([r_tight, r_1sp, r_1sm])
    checks["drum B coupled beam converges and satisfies FE nodal force & moment equilibrium"] = all(
        r["converged"] == 1.0 and r["force_eq_residual_n"] < 1e-4 and r["equilibrium_residual_nmm"] < 1e-3 for r in all_b
    )
    checks["drum B D50 (345/32.3 & 345/0) PET-CF notched sigma_zz <= 12 MPa across all D56, groove, E=3500/5000 & in-situ floor bounds"] = all(
        r["petcf_notched_mpa"] <= 12.0 for r in all_b
    )
    # NEON-R9-3 / OPUS-R10-2: Uniform shaft allowable P.MOTOR_SHAFT_SY_MIN_MPA / P.SHAFT_STATIC_SF (680.0 MPa at
    # Sy >= 850 MPa / SF = 1.25) across BOTH Drum A and Drum B at BOTH E_petcf = 3500 MPa (worst 638.235 MPa ->
    # SF = 1.332 @ 850 MPa / 1.880 @ 1200 MPa) and E_petcf = 5000 MPa (worst 640.822 MPa -> SF = 1.326 @ 850 MPa / 1.873 @ 1200 MPa).
    checks["drum B 8x5 304 SS sleeve (VM <= 200 MPa), hardened 5 mm shaft (SF >= 1.25 @ >= 850 MPa floor / >= 1.87 @ 52100 across E=3500/5000) & 3 mm dowel within yield"] = all(
        r["sleeve_peak_mpa"] <= 190.0 and r["sleeve_peak_vm_mpa"] <= 200.0
        and r["shaft_root_vm_mpa"] <= sf_allow_shaft
        and r["shaft_dflat_vm_mpa"] <= sf_allow_shaft
        and r["dowel_mpa"] <= 400.0 for r in all_b
    )
    fat = small_drum_b_fatigue_metrics(k_brg=k_brg_b)
    checks["drum B rigid-clamp 693ZZ <= C0 (150 N) while consistent elastic/series motor BCs exceed C0 (151.4-177.6 N @ 400 N/mm floor; 155.1-181.2 N @ live k_b; held per D36/D59)"] = (
        all(abs(r["r_brg_n"]) <= P.BEARING_693_C0_N for r in clamped_rigid)
        and fat["r_693_d50_32_elast20k_n"] > P.BEARING_693_C0_N
        and fat["r_693_d50_32_series_n"] > P.BEARING_693_C0_N
    )
    checks["drum B physical slip-fit + sleeve-torsion DE-Goodman fatigue bounds (M3 >= 1.15 bonded, 52100 >= 1.45; sub-1.5 & unbonded M3 keep-out held under D36 path (a))"] = (
        fat["sleeve_m3_fatigue_sf"] >= 1.15
        and fat["sleeve_m3_fatigue_sf_unbonded"] < fat["sleeve_m3_fatigue_sf"]
        and max(r["sleeve_z2_m3_unbonded_net_vm_mpa"] for r in all_b) > 205.0
        and fat["shaft_fatigue_sf_52100_elastic"] >= 1.45
        and fat["shaft_fatigue_sf_annealed_drill_rod"] < 0.8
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
