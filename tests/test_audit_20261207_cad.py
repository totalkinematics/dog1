"""Regression tests for the 2026-12-07 full audit (dog1-cad-docs slice)."""

import math

import cadquery as cq
import pytest

from cad import parameters as P


def test_crank_counterbores_clear_drum_b_and_pitch_stack_clears_6704_seals():
    """DOG1-CAD-BOM-DOCS-1: Crank A's M3 socket head screws must recess below the outboard face so they clear
    Drum B's 56 mm hub across LINK_PLANE_GAP (1.0 mm), CRANK_BORE_D must clear the stationary 6704-2RS inner ring
    and rubber seal, and the pitch-shaft spacer stack must hold both drums and keep the stationary collar off
    rotating Crank B."""
    from cad import build_capstan as C
    from cad import build_leg as L

    crank_solid = L.crank().val()
    r = P.CRANK_BOLT_CIRCLE_D / 2
    t = P.LINK_THICK
    # ISO 4762 M3 socket head: 5.5 mm OD x 3.0 mm tall; must sit fully recessed in a counterbore on +Z.
    head_r = P.M3_HEAD_D / 2
    head_h = getattr(P, "M3_HEAD_H", 3.0)
    # Probe solid first: all 3 counterbores must be open at head radius and solid below the counterbore floor.
    for i in range(P.CRANK_BOLT_COUNT):
        a = 2 * math.pi * i / P.CRANK_BOLT_COUNT + math.pi / P.CRANK_BOLT_COUNT
        bx, by = r * math.cos(a), r * math.sin(a)
        for ang in (0.0, math.pi / 2, math.pi, 3 * math.pi / 2):
            px, py = bx + (head_r - 0.1) * math.cos(ang), by + (head_r - 0.1) * math.sin(ang)
            assert not crank_solid.isInside(cq.Vector(px, py, t - 0.5)), f"bolt {i} head clashes at outboard face"
            assert not crank_solid.isInside(cq.Vector(px, py, t - head_h)), f"bolt {i} head bottoms before {head_h} mm"

    assert P.CRANK_CBORE_D >= P.M3_HEAD_D + 0.4
    assert P.CRANK_CBORE_DEPTH >= head_h + 0.4
    # Flange left under head must be robust (>= 4.0 mm) and head top stays below outboard face (zero protrusion into Drum B).
    flange = t - P.CRANK_CBORE_DEPTH
    assert flange >= 4.0
    for i in range(P.CRANK_BOLT_COUNT):
        a = 2 * math.pi * i / P.CRANK_BOLT_COUNT + math.pi / P.CRANK_BOLT_COUNT
        bx, by = r * math.cos(a), r * math.sin(a)
        for ang in (0.0, math.pi / 2, math.pi, 3 * math.pi / 2):
            px, py = bx + (head_r - 0.1) * math.cos(ang), by + (head_r - 0.1) * math.sin(ang)
            assert crank_solid.isInside(cq.Vector(px, py, flange - 0.5)), f"bolt {i} missing flange under head"
    protrusion = head_h - P.CRANK_CBORE_DEPTH
    assert protrusion < 0.0
    assert P.DRUM_B_Y0 - (P.CRANK_A_Y0 + t + max(0.0, protrusion)) >= P.LINK_PLANE_GAP - 1e-9

    # Bore must clear 6704-2RS stationary inner ring (~22.4 mm) and rubber seal (~25.0 mm) while bearing on hub/outer ring.
    assert P.CRANK_BORE_D >= 25.0
    assert P.CRANK_BORE_D < P.BEARING_6704[1]
    assert not crank_solid.isInside(cq.Vector(P.CRANK_BORE_D / 2 - 0.2, 0.0, 0.5))

    # Pitch-shaft inner-ring spacers: OD <= 6704 inner land (22.2 mm), ID > 20 mm shaft, passes crank bore & drum shoulder.
    assert P.HIP_SHAFT_D < P.PITCH_SPACER_ID < P.PITCH_SPACER_OD <= 22.2
    assert P.PITCH_SPACER_OD < P.BEARING_6704[1] - 4.0  # clears drum's 23.0 mm internal shoulder bore
    assert P.PITCH_SPACER_OD + 2.0 < P.CRANK_BORE_D     # clears rotating crank bores
    assert P.PITCH_COLLAR_CLEAR >= 0.4                  # stationary shaft collar stands clear of rotating Crank B
    assert P.PITCH_SHAFT_Y1 >= P.CRANK_B_Y0 + t + P.PITCH_COLLAR_CLEAR + P.PITCH_COLLAR_L - 1e-9

    # Drum hub crank-bolt holes must have clearance behind the 5.7 mm insert so M3x10 / M3x12 screws never bottom out.
    drum = C.pitch_drum("FL", "A").val()
    for ang in C.crank_bolt_angles_deg():
        a = math.radians(ang)
        bx, by = r * math.cos(a), r * math.sin(a)
        # M3x10 enters (10 - flange) = 5.5 mm; M3x12 enters 7.5 mm; probe open down to 7.8 mm into the 9 mm hub.
        assert not drum.isInside(cq.Vector(bx, by, P.LARGE_DRUM_RIM_THICK - 7.8)), "drum crank hole bottoms out M3x12"


def test_pitch_shaft_collar_clears_links_and_ab_ad_sweep():
    """Council R1 OPUS-R1-1: The DIN 705 20 x 32 x 14 mm shaft collar outboard of Crank B on the 80.0 mm pitch shaft
    must clear the rear distal link and foot over all D12/D19 poses and clear torso/ab-ad parts over ab/ad +/-30 deg."""
    import numpy as np

    from cad import build_carrier as K
    from cad.build_chassis import cam_mount, core_half, tof_mount
    from cad.build_hip import _swept, abad_motor, hip_block_front, small_drum_envelope

    assert P.PITCH_COLLAR_L >= 14.0
    assert P.PITCH_COLLAR_OD >= 32.0
    y0 = P.CRANK_B_Y0 + P.LINK_THICK + P.PITCH_COLLAR_CLEAR
    y1 = y0 + P.PITCH_COLLAR_L
    assert P.PITCH_SHAFT_Y1 >= y1 - 1e-9

    # Link sweep over all allowed D12/D19 poses (rear distal link overlaps y0..y1).
    angles = np.linspace(0.0, 2.0 * math.pi, 72, endpoint=False)
    r_col = P.PITCH_COLLAR_OD / 2
    pts = np.array([[r_col * math.cos(a), r_col * math.sin(a)] for a in angles] + [[0.0, 0.0]])
    for lname, ly0, ly1, fn in K.link_bodies():
        if y0 < ly1 and y1 > ly0:
            clear = float(fn(pts).min())
            assert clear >= P.CARRIER_LINK_CLEARANCE_MIN, f"pitch collar clashes with {lname}: {clear:.2f} mm"

    # Ab/ad +/-30 deg sweep of the collar cylinder + lengthened pitch shaft against body & ab/ad hardware.
    hip = hip_block_front().val()
    statics = [hip, core_half(front=True).val(), tof_mount().val(), cam_mount().val(),
               abad_motor(1), abad_motor(-1), small_drum_envelope(1, 0.5), small_drum_envelope(-1)]
    collar = K.pitch_collar(1)
    shaft = K.pitch_shaft(1)
    for a in K.SWEEP:
        sw_c = _swept(collar, 1, float(a))
        sw_s = _swept(shaft, 1, float(a))
        for o in statics:
            assert not K._hits(sw_c, o), f"pitch collar hits static/drive at ab/ad {a:.0f} deg"
            assert not K._hits(sw_s, o), f"pitch shaft hits static/drive at ab/ad {a:.0f} deg"



def test_ebox_pi4_chirality_and_corner_post_m3x25_margin():
    """DOG1-CAD-BOM-DOCS-2 & DOG1-CAD-BOM-DOCS-12: With Pi 4 components up (+Z) and USB/Ethernet facing aft (-X),
    the board is rotated 180 deg about +Z from the standard drawing, placing the GPIO header on -Y, the USB-C power
    cutout on +Y, and the SoC/fan centre at y = +4.0 mm. Corner posts must give >= 2.0 mm bottoming clearance for
    the battery cradle's M3 x 25 screws."""
    from cad import build_battery as B
    from cad import build_ebox as E

    eb = E.ebox().val()
    wall_y = P.EBOX_WIDTH / 2 - P.EBOX_WALL / 2
    usbc_z = E.PCB_TOP_Z + P.PI4_USBC_ABOVE_PCB

    # USB-C power cutout must be in the +Y wall, and the -Y (GPIO) wall must be solid at usbc_x().
    assert not eb.isInside(cq.Vector(E.usbc_x(), +wall_y, usbc_z)), "USB-C cutout missing on +Y wall"
    assert eb.isInside(cq.Vector(E.usbc_x(), -wall_y, usbc_z)), "stray USB-C cutout on -Y (GPIO) wall"

    # SoC is PI4_SOC_FROM_SIDE (32 mm) from the GPIO (-Y) edge -> y = -28 + 32 = +4.0 mm.
    soc_x, soc_y = E.soc_position()
    assert soc_y == round(P.PI4_MOUNT_Y - P.PI4_BOARD_W / 2 + P.PI4_SOC_FROM_SIDE, 6)
    assert soc_y > 0.0
    lid_solid = E.lid().val()
    # Lid fan opening must be centred over +soc_y (clear between grille bars).
    assert not lid_solid.isInside(cq.Vector(soc_x + 3.0, soc_y, P.EBOX_LID_THICK / 2))

    # M3x25 battery cradle rail screw enters e-box corner post by 25 - (rail_grip + lid) = 5.5 mm.
    grip = (B.RAIL_Z1 - B.Z_LID_TOP) + P.EBOX_LID_THICK
    penetration = 25.0 - grip
    for px, py in E.corner_post_positions():
        # Must remain open at least 2.0 mm past screw tip so print Z tolerances cannot bottom out the screw.
        assert not eb.isInside(cq.Vector(px, py, P.EBOX_HEIGHT - penetration - 2.0)), (
            f"corner post ({px:.1f}, {py:.1f}) lacks 2 mm bottoming clearance for M3x25"
        )
    checks = E.design_checks()
    assert all(checks.values()), [k for k, ok in checks.items() if not ok]


def test_hip_block_abad_web_has_zero_overhang_and_low_neck_stress():
    """DOG1-CAD-BOM-DOCS-3: Ab/ad motor-plate webs must seat fully into the central spine (zero overhang into air)
    and carry a reinforced neck section well below PETG yield under preload and working torque."""
    from cad import build_hip as H

    front = H.hip_block_front()
    rear = H.hip_block_rear()
    s = front.val()

    # Every point at the top of each motor-plate web (just below the spine bottom z = HIP_SPINE_Z0 - 0.5) must lie
    # directly beneath solid spine material (z = HIP_SPINE_Z0 + 2.0, past the union overlap): zero overhang into air.
    for side in (1, -1):
        v = H.drive_stations(side)
        p0, p1 = sorted(v["plate"])
        xm = (p0 + p1) / 2
        for y in [i * 0.5 for i in range(-60, 61)]:
            below_spine = s.isInside(cq.Vector(xm, y, P.HIP_SPINE_Z0 - 0.5))
            if below_spine:
                assert s.isInside(cq.Vector(xm, y, P.HIP_SPINE_Z0 + 2.0)), (
                    f"side={side} web overhangs spine into air at y={y:.1f}"
                )

    # Analytical von Mises stress at the neck (z = HIP_SPINE_Z0) under 100 N preload must be <= 25 MPa (< half yield)
    # and under 9.4 Nm working torque <= 35 MPa.
    vm_preload, vm_working = H.abad_neck_stress_mpa()
    assert vm_preload <= 25.0, f"preload neck stress too high: {vm_preload:.1f} MPa"
    assert vm_working <= 35.0, f"working neck stress too high: {vm_working:.1f} MPa"

    checks = H.design_checks(front, rear)
    assert all(checks.values()), [k for k, ok in checks.items() if not ok]


def test_carrier_joint_b_strut_triangulated_and_stiff():
    """DOG1-CAD-BOM-DOCS-6 & Council R1 OPUS-R1-3: Carrier joint B's 693 support must be braced in-plane along u_b
    (|u_b . n| <= 0.5), support 100% of its A-to-B bridge base along the chord, clear all 8 pitch-motor M3 washers
    by >= 1.5 mm, and pass a real 3D solid Wilson Q6 elasticity FEA anchored at Motor B's mount pad (k >= 300 N/mm
    and von Mises stress <= 15 MPa across preload, working 1.29x, and landing 1.88x resultants)."""
    import numpy as np

    from cad import build_carrier as K

    front_l = K.carrier_front(1)
    s = front_l.val()
    assert s.isValid() and len(s.Solids()) == 1

    st_a, st_b = K.pitch_stations("A"), K.pitch_stations("B")
    c_a = K.pitch_xz(P.CAPSTAN_CENTRE_DIST, st_a["clock"])
    c_b = K.pitch_xz(P.CAPSTAN_CENTRE_DIST, st_b["clock"])
    u_a = K.outward(st_a["clock"])
    u_b = K.outward(st_b["clock"])
    v_b = (-u_b[1], u_b[0])
    rm = getattr(P, "PITCH_STRUT_BRIDGE_R", (P.OUTBOARD_STRUT_R0 + P.OUTBOARD_STRUT_R1) / 2)
    p_a = (c_a[0] + u_a[0] * rm, c_a[1] + u_a[1] * rm)
    p_b = (c_b[0] + u_b[0] * rm, c_b[1] + u_b[1] * rm)

    # 1. A-to-B triangulation bridge midpoint must be solid PETG AND 100% of its base at y = py1 - 1 must be supported.
    ym_bridge = (P.PITCH_MOTOR_PLATE_Y1 + st_a["back"]) / 2
    assert s.isInside(cq.Vector((p_a[0] + p_b[0]) / 2, ym_bridge, (p_a[1] + p_b[1]) / 2)), (
        "missing triangulation bridge between joint A and joint B 693 struts"
    )
    base_hits = [
        s.isInside(cq.Vector(p_a[0] + t * (p_b[0] - p_a[0]), P.PITCH_MOTOR_PLATE_Y1 - 1.0, p_a[1] + t * (p_b[1] - p_a[1])))
        for t in np.linspace(0.0, 1.0, 41)
    ]
    assert all(base_hits), f"bridge base unsupported along chord: only {sum(base_hits)}/{len(base_hits)} points solid at y=py1-1"

    # 2. In-plane radial bracing along u_b: probe both the deepened radial spine AND the twin cheek gussets on the solid,
    #    and project every brace wall's normal onto u_b (require at least one brace with |u_b . n| <= 0.5).
    assert s.isInside(cq.Vector(c_b[0] + u_b[0] * (P.OUTBOARD_STRUT_R0 + 20.0), st_b["brg0"] - 4.0,
                                c_b[1] + u_b[1] * (P.OUTBOARD_STRUT_R0 + 20.0))), (
        "joint B 693 strut lacks deep in-plane radial spine along +u_b"
    )
    for sgn in (-1, 1):
        cx = c_b[0] + sgn * 17.5 * v_b[0] + 15.0 * u_b[0]
        cz = c_b[1] + sgn * 17.5 * v_b[1] + 15.0 * u_b[1]
        assert s.isInside(cq.Vector(cx, ym_bridge, cz)), f"missing in-plane cheek gusset sgn={sgn} flanking Motor B"
    braces = K.joint_b_brace_normals()
    assert braces and min(abs(u_b[0] * nx + u_b[1] * nz) for _name, (nx, nz) in braces) <= 0.5, braces

    # 3. All 8 pitch-motor M3 bolt washers (7 mm OD + 1.5 mm radial clearance above motor plate) must clear the carrier.
    for j in ("A", "B"):
        st = K.pitch_stations(j)
        cx, cz = K.pitch_xz(P.CAPSTAN_CENTRE_DIST, st["clock"])
        ux, uz = K.outward(st["clock"])
        r_bc = P.MOTOR_BOLT_CIRCLE / 2
        for a_deg in (45.0, 135.0, 225.0, 315.0):
            a = math.radians(a_deg)
            bx = cx + r_bc * (math.cos(a) * ux - math.sin(a) * uz)
            bz = cz + r_bc * (math.cos(a) * uz + math.sin(a) * ux)
            cyl = cq.Solid.makeCylinder(
                P.TENSIONER_WASHER_D / 2 + 1.5, 4.0,
                cq.Vector(bx, P.PITCH_MOTOR_PLATE_Y1 + 0.1, bz), cq.Vector(0, 1, 0),
            )
            assert s.intersect(cyl).Volume() < K.TOL_MM3, f"carrier clips M3 motor washer clearance on joint {j} @ {a_deg} deg"

    # 4. Real 3D Wilson Q6 solid FEA anchored at Motor B's mount pad (includes 4 mm motor-plate compliance).
    metrics = K.joint_b_strut_metrics(front_l)
    assert metrics["bridge_base_supported_frac"] == 1.0
    assert metrics["min_brace_normal_dot_ub"] <= 0.5
    assert metrics["stiffness_n_per_mm"] >= 300.0, metrics
    assert metrics["stress_preload_mpa"] <= 15.0, metrics
    assert metrics["stress_working_mpa"] <= 15.0, metrics
    assert metrics["stress_landing_mpa"] <= 15.0, metrics

    links = K.link_bodies()
    for end in ("front", "rear"):
        (lv, lw), (rv, rw) = K.plane_clearances(end, links)
        assert lv >= P.CARRIER_LINK_CLEARANCE_MIN, (end, lv, lw)
        assert rv >= P.ROPE_STRAND_MARGIN, (end, rv, rw)


def test_wilson_q6_fea_matches_timoshenko_cantilever_benchmark():
    """Council R1 OPUS-R1-3: Verify the Wilson Q6 3D hex-element FEA kernel used by build_carrier.joint_b_strut_metrics
    matches analytical Timoshenko beam theory within 10% on a 12 x 12 x 42 mm cantilever (zero shear locking)."""
    import numpy as np
    import scipy.sparse as sp
    import scipy.sparse.linalg as spla

    from cad import build_carrier as K

    h = 3.0
    e_petg, nu = 2100.0, 0.35
    ke, _ = K._hex8_q6_ke(h, e_petg, nu)
    nx, ny, nz = 4, 14, 4  # 12 x 42 x 12 mm cantilever along Y
    idx = np.array([[i, j, k] for i in range(nx) for j in range(ny) for k in range(nz)])
    offs = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]])
    uniq, inv = np.unique((idx[:, None, :] + offs[None, :, :]).reshape(-1, 3), axis=0, return_inverse=True)
    eln = inv.reshape(-1, 8)
    ne, nn = len(idx), len(uniq)
    edofs = np.empty((ne, 24), dtype=np.int32)
    for a in range(8):
        edofs[:, 3 * a] = 3 * eln[:, a]
        edofs[:, 3 * a + 1] = 3 * eln[:, a] + 1
        edofs[:, 3 * a + 2] = 3 * eln[:, a] + 2
    kmat = sp.coo_matrix(
        (np.tile(ke.ravel(), ne), (np.repeat(edofs, 24, axis=1).ravel(), np.tile(edofs, (1, 24)).ravel())),
        shape=(3 * nn, 3 * nn),
    ).tocsc()
    fix = np.where(uniq[:, 1] == 0)[0]
    tip = np.where(uniq[:, 1] == ny)[0]
    fd = np.concatenate([3 * fix, 3 * fix + 1, 3 * fix + 2])
    fr = np.setdiff1d(np.arange(3 * nn), fd)
    fv = np.zeros(3 * nn)
    fv[3 * tip] = 100.0 / len(tip)
    u = np.zeros(3 * nn)
    u[fr] = spla.spsolve(kmat[fr][:, fr], fv[fr])
    k_fea = 100.0 / float(u[3 * tip].mean())

    g_petg = e_petg / (2.0 * (1.0 + nu))
    i_b, a_b = 12.0 * (12.0 ** 3) / 12.0, 144.0
    k_timo = 1.0 / ((42.0 ** 3) / (3.0 * e_petg * i_b) + 42.0 / ((5.0 / 6.0) * g_petg * a_b))
    assert abs(k_fea - k_timo) / k_timo <= 0.10, f"Wilson Q6 {k_fea:.1f} vs Timoshenko {k_timo:.1f} N/mm"


def test_large_drum_jackscrew_spanner_clearance_and_anti_rotation():
    """DOG1-CAD-BOM-DOCS-7: Every large drum jackscrew must leave full 5.5 mm spanner clearance (+n rim side)
    at the hex head and clamp nut even at full slack (shift=0), provide a full-slack anti-rotation stop under
    the hex head so clamping never needs a spanner across the routed rope, and keep the clamp nut clear of the rope."""
    from cad import build_capstan as C
    from cad import build_carrier as K
    from cad import build_hip as H

    lay = C.tensioner_layout()
    r_s = lay["axis_r"]
    below = lay["below"]
    zm = P.LARGE_DRUM_RIM_THICK / 2

    # Probe pitch drum FL A (both ends): rim-side 5.75 mm spanner clearance at head_top, head_mid, head at shift=0.
    drum = C.pitch_drum("FL", "A").val()
    centre = C.pitch_drum_centre_deg("FL", "A")
    half = P.PITCH_DRUM_SECTOR_DEG / 2
    for end in (1, -1):
        xy, _ = C._end_frame(centre, half, end)
        for s_pos in (lay["head_top"] + 0.1, (lay["head_top"] + lay["head"]) / 2, lay["head"] - 0.1):
            assert not drum.isInside(cq.Vector(*xy(s_pos, r_s + below - 0.05), zm)), (
                f"end {end} s={s_pos:.2f} clashes with 5.5 mm spanner jaw on rim side"
            )
        # Anti-rotation ledge on -n side at full-slack hex head: clear of hex flat (2.75), solid before corner (3.18).
        s_mid = (lay["head_top"] + lay["head"]) / 2
        assert not drum.isInside(cq.Vector(*xy(s_mid, r_s - P.M3_NUT_AF / 2), zm)), (
            f"end {end} anti-rotation ledge binds hex flat"
        )
        assert drum.isInside(cq.Vector(*xy(s_mid, r_s - P.M3_NUT_AF / 2 - 0.6), zm)), (
            f"end {end} missing anti-rotation stop under full-slack hex head"
        )
        # Washer (r=3.5) at s >= head must clear the anti-rotation stop over the whole stroke.
        assert not drum.isInside(cq.Vector(*xy(lay["head"] + 0.1, r_s - P.TENSIONER_WASHER_D / 2), zm)), (
            f"end {end} washer hits anti-rotation stop"
        )

    # Clamp nut sits completely clear of routed rope over both slack and full travel.
    for shift in (0.0, P.TENSIONER_TRAVEL):
        c0 = -P.TENSIONER_BLOCK_L / 2 - P.TENSIONER_TRAVEL - P.M3_NUT_THICK + shift
        s_rope_max = max(s for s, _n in C.rope_into_clamp(lay, 0, shift, 100))
        assert c0 - s_rope_max >= 1.0, f"rope crowds clamp nut at shift={shift}"

    # Verify ab/ad drums stay valid single solids with full web integrity and motor clearance.
    for side in (1, -1):
        ab = K.abad_drum(side)
        assert ab.isValid() and len(ab.Solids()) == 1
        assert K.abad_web_missing_mm3(side, ab) < K.TOL_MM3
        jack, fixed = K.abad_tensioner_clearances(side)
        assert min(jack, fixed) >= P.TENSIONER_CLEAR
        # Tensioning end on ab/ad drum must also have the full-slack anti-rotation stop intact.
        plane = K.abad_drum_plane(side)
        c_ab = H.side_clock(side, P.ABAD_DRIVE_CLOCK_DEG)
        h_ab = P.ABAD_DRUM_SECTOR_DEG / 2
        tens_end = 1 if side > 0 else -1
        xy, _ = C._end_frame(c_ab, h_ab, tens_end)
        s_mid = (lay["head_top"] + lay["head"]) / 2
        pt_stop = plane.toWorldCoords((*xy(s_mid, r_s - P.M3_NUT_AF / 2 - 0.6), zm))
        assert ab.isInside(pt_stop), f"ab/ad side={side} tensioning end missing anti-rotation stop"


def test_chassis_core_and_tof_mount_have_cable_passthroughs():
    """DOG1-CAD-BOM-DOCS-8: Front core end wall and ToF bracket flange must have a continuous ToF cable
    pass-through slot inside the hip block's ToF notch, and both core halves must have side-wall leg harness
    pass-through cutouts for all four legs."""
    from cad import build_chassis as CH
    from cad import build_hip as H

    cf = CH.core_half(front=True).val()
    cr = CH.core_half(front=False).val()
    tof = CH.tof_mount().val()
    hip = H.hip_block_front().val()
    assert cf.isValid() and len(cf.Solids()) == 1
    assert cr.isValid() and len(cr.Solids()) == 1
    assert tof.isValid() and len(tof.Solids()) == 1

    # Continuous ToF cable slot through front end wall (x=152..160) AND ToF bracket flange (x=160..164),
    # unobstructed by the hip block.
    z_tof_slot = P.TOF_CABLE_SLOT_Z
    for x in (CH.CAVITY_X1 + 2.0, CH.HALF_L - 2.0):
        assert not cf.isInside(cq.Vector(x, 0.0, z_tof_slot)), f"front end wall blocked at x={x}"
    assert not tof.isInside(cq.Vector(CH.HALF_L + P.TOF_BRACKET_FLANGE_T / 2, 0.0, z_tof_slot)), (
        "ToF flange blocks ToF cable pass-through"
    )
    assert not hip.isInside(cq.Vector(CH.HALF_L + P.HIP_BLOCK_PLATE_T / 2, 0.0, z_tof_slot)), (
        "hip block blocks ToF cable pass-through"
    )

    # Side-wall leg harness pass-through cutouts on all four corners (front/rear x left/right).
    wall_y = CH.HALF_W - P.CHASSIS_WALL / 2
    for tag, solid, sx in (("front", cf, 1.0), ("rear", cr, -1.0)):
        for sy in (-1, 1):
            pt = cq.Vector(sx * P.CHASSIS_HARNESS_HOLE_X, sy * wall_y, P.CHASSIS_HARNESS_HOLE_Z)
            assert not solid.isInside(pt), f"{tag} side wall sy={sy} missing leg harness pass-through"

    checks = CH.design_checks()
    assert all(checks.values()), [k for k, ok in checks.items() if not ok]


def test_tof_timing_budget_and_period_satisfy_vl53l1x_hardware_minimums():
    """DOG1-FIRMWARE-PI-SIM-APP-3 & OPUS-2: VL53L1X runs in Short distance mode (136 cm dark / 135 cm bright
    ambient vs 73 cm Long mode in strong ambient) with timing budget >= 20 ms (33 ms, also valid in Long mode)
    and inter-measurement period >= timing_budget + 4 ms (ST UM2510 / Pololu VL53L1X README)."""
    assert P.TOF_DISTANCE_MODE == "short"
    assert P.TOF_TIMING_BUDGET_US >= 33000, f"TOF_TIMING_BUDGET_US={P.TOF_TIMING_BUDGET_US} < 33000 us budget"
    assert P.TOF_PERIOD_MS * 1000 >= P.TOF_TIMING_BUDGET_US + 4000, (
        f"TOF_PERIOD_MS={P.TOF_PERIOD_MS} ms too short for {P.TOF_TIMING_BUDGET_US} us budget + 4 ms guard"
    )
    assert P.TOF_STALE_MS >= 3 * P.TOF_PERIOD_MS, "stale timeout must allow missed frames"


def test_cad_hygiene_and_coverage_invariants():
    """DOG1-CAD-BOM-DOCS-14: Stale SMALL_DRUM_LENGTH removed, LARGE_DRUM_WEB_MIN comment restored,
    rope_corner_overlap_mm handles overlaps > 1 mm and dz != 0, pitch drum lightening-hole web checked,
    rear right ab/ad motor checked against battery cradle, and battery_cradle included in manifest LOADED."""
    from pathlib import Path

    import tests.test_manifest as tm
    from cad import build_battery as B
    from cad import build_capstan as C

    # Dead stale SMALL_DRUM_LENGTH (14.5 mm vs 17.5 mm small_drum_length()) must not exist.
    assert not hasattr(P, "SMALL_DRUM_LENGTH")

    # Comment for LARGE_DRUM_WEB_MIN must sit on LARGE_DRUM_WEB_MIN, not stranded on ROPE_CORNER_BOUND's docstring.
    params_src = Path(P.__file__).read_text()
    for line in params_src.splitlines():
        if "LARGE_DRUM_WEB_MIN =" in line:
            assert "lightening hole" in line, "LARGE_DRUM_WEB_MIN lost its comment"
        if "test_the_rope_overlaps_the_rim_corner_by_a_bounded_amount" in line:
            assert "lightening hole" not in line, "stranded comment still on ROPE_CORNER_BOUND docstring"

    # battery_cradle must be in LOADED in tests/test_manifest.py.
    assert any("battery_cradle".startswith(prefix) for prefix in tm.LOADED)

    # rope_corner_overlap_mm must expand hi when overlap exceeds 2*rr (1.0 mm) instead of silently capping at 1.0.
    lay = C.tensioner_layout()
    xy, _ = C._end_frame(0.0, P.PITCH_DRUM_SECTOR_DEG / 2, 1)
    # Synthetic solid: everything with n >= axis_r + 1.0 is inside -> real radial overlap exceeds 2.0 mm!
    ov = C.rope_corner_overlap_mm(lambda x, y, z: math.hypot(x, y) >= lay["axis_r"] + 1.0,
                                  0.0, P.PITCH_DRUM_SECTOR_DEG / 2, 1.0)
    assert ov > 1.5, f"rope_corner_overlap_mm capped at {ov:.3f} instead of finding true overlap > 1.5 mm"

    # Pitch drum lightening-hole web integrity check must exist and report 0 missing on FL A.
    assert C.pitch_web_missing_mm3("FL", "A") < 0.01

    # Battery cradle design_checks must check all 4 ab/ad motors including rear right.
    cradle = B.battery_cradle()
    checks = B.design_checks(cradle)
    assert "clear of the rear right ab/ad motor" in checks
    assert checks["clear of the rear right ab/ad motor"] is True


def test_bom_covers_spacers_qwiic_imu_washers_screws_and_test_rod():
    """DOG1-CAD-BOM-DOCS-1, -8, -12: BOM must buy pitch-shaft 22 mm inner-ring spacer tube, >= 300 mm Qwiic
    cable for VL53L1X plus 8-wire jumpers for SPI BNO086, >= 128 DIN 125 M3 washers, dedicated M3x8/M3x10/M3x25-30
    screw packs, 5 mm silver-steel drill rod for D56 testing, and contain no stray 'forearm' typo."""
    import csv
    from pathlib import Path

    root = Path(__file__).resolve().parent.parent
    with open(root / "bom" / "bom.csv", newline="") as fh:
        rows = list(csv.DictReader(fh))

    parts_text = "\n".join(f"{r['part']} | {r['note']}" for r in rows)
    assert "forearm" not in parts_text.lower(), "stray 'forearm' copy-paste typo still in bom.csv"

    # Pitch-shaft 22 mm OD inner-ring spacer tube (DOG1-CAD-BOM-DOCS-1).
    spacer_rows = [r for r in rows if "22 mm OD" in r["part"] and "spacer" in r["part"].lower()]
    assert len(spacer_rows) == 1, "missing 22 mm OD pitch-shaft spacer tube in BOM"

    # VL53L1X Qwiic harness: verified active SKU PRT-17912 (150 mm JST-SH to 4x male pins, replacing retired PRT-14425
    # and mis-cited 100 mm JST-SH-to-JST-SH PRT-17259) extended with 4x 200 mm female-to-female Dupont jumpers from the
    # 40-pack for a 350 mm (>= 300 mm) Qwiic-to-female-socket lead mating directly with Teensy 4.1's 2.54 mm male headers
    # (DOG1-CAD-BOM-DOCS-8, Council R1 CARBON-1).
    assert "PRT-17259" not in parts_text and "17259" not in "\n".join(r["link"] for r in rows), (
        "mis-cited 100 mm Qwiic-to-Qwiic PRT-17259 still present in bom.csv"
    )
    qwiic_rows = [r for r in rows if "qwiic cable" in r["part"].lower()]
    assert len(qwiic_rows) == 1, qwiic_rows
    qrow = qwiic_rows[0]
    assert "PRT-17912" in qrow["part"] and "150 mm" in qrow["part"], qrow
    assert qrow["link"].rstrip("/").endswith("/17912"), qrow["link"]
    dupont_rows = [r for r in rows if "female-to-female dupont" in r["part"].lower()]
    assert len(dupont_rows) == 1 and "200 mm" in dupont_rows[0]["part"], dupont_rows
    assert int(dupont_rows[0]["qty"]) * 40 >= 8 + 3 + 2 + 4  # BNO086 SPI (8) + UART3 (3) + fan (2) + VL53L1X ext (4)
    harness_mm = 150 + 200
    assert harness_mm >= 300 and "350 mm" in qrow["note"], qrow["note"]
    assert any("bno086" in r["note"].lower() and "spi" in r["note"].lower() for r in rows), (
        "missing 8-wire SPI jumper/wire entry for BNO086 IMU"
    )
    wir_txt = (root / "docs" / "wiring.md").read_text()
    dec_txt = (root / "docs" / "decisions.md").read_text()
    assert "PRT-17259" not in wir_txt, "mis-cited PRT-17259 still in docs/wiring.md"
    assert "PRT-17259" not in dec_txt, "mis-cited PRT-17259 still in docs/decisions.md"
    assert "PRT-17912" in wir_txt and "350 mm" in wir_txt, "docs/wiring.md must document PRT-17912 + 4x 200 mm Dupont (350 mm)"

    # DIN 125 M3 flat washers: 72 jackscrews + 48 motors + 8 foot clamps = 128 needed -> qty >= 2 (200 pack).
    washer_rows = [r for r in rows if "m3 flat washers din 125" in r["part"].lower()]
    assert len(washer_rows) == 1 and int(washer_rows[0]["qty"]) * 100 >= 128, washer_rows

    # Dedicated M3 screw packs covering 48x motor screws, 24x crank screws, and 12x M3x25/30 cradle+foot screws.
    assert any("m3 x 8 socket head" in r["part"].lower() for r in rows), "missing dedicated M3x8 motor screw pack"
    assert any("m3 x 10 socket head" in r["part"].lower() for r in rows), "missing dedicated M3x10 crank screw pack"
    assert any("m3 x 25" in r["part"].lower() and "m3 x 30" in r["part"].lower() for r in rows), (
        "missing dedicated M3x25/M3x30 cradle & foot screw pack"
    )

    # Mandatory 5 mm silver-steel drill rod for D56 pre-roping set-screw proof pull.
    assert any("5 mm" in r["part"].lower() and ("silver steel" in r["part"].lower() or "drill rod" in r["part"].lower())
               for r in rows), "missing 5 mm silver-steel / drill rod for D56 set-screw test"


def test_docs_parity_calibration_wiring_safety_perception_readme_decisions():
    """DOG1-CAD-BOM-DOCS-4, -9, -10, -11, -13, -15 & DOG1-FIRMWARE-PI-SIM-APP-3, -4:
    Verify documentation matches app UI units, firmware telemetry, safety rules, VL53L1X timing, and BOM totals."""
    from pathlib import Path

    root = Path(__file__).resolve().parent.parent
    app_js = (root / "app" / "src" / "main.js").read_text()
    cal_md = " ".join((root / "docs" / "calibration.md").read_text().split())
    wir_md = " ".join((root / "docs" / "wiring.md").read_text().split())
    saf_md = " ".join((root / "docs" / "safety.md").read_text().split())
    per_md = " ".join((root / "docs" / "perception.md").read_text().split())
    asm_md = " ".join((root / "docs" / "assembly.md").read_text().split())
    dec_md = " ".join((root / "docs" / "decisions.md").read_text().split())
    readme = " ".join((root / "README.md").read_text().split())

    # DOG1-CAD-BOM-DOCS-4 / DOG1-FIRMWARE-PI-SIM-APP-4: calibration.md section 3 must match app/src/main.js degrees!
    assert "Joints (deg: ab/ad, A, B)" in app_js
    assert "Joints (deg: ab/ad, A, B)" in cal_md
    assert "9.6 / 360" in cal_md
    assert "A, B in radians" not in cal_md
    assert "12 joint values in radians" not in dec_md

    # DOG1-CAD-BOM-DOCS-9: wiring.md section 8 step 1 must not contradict section 7 step 5 by holding a live joint.
    assert "With one joint held at its current limit" not in wir_md

    # DOG1-CAD-BOM-DOCS-10 & firmware R2/R3 handoffs: calibration.md reflects 1 Hz `, fsr <FL> <FR> <BL> <BR>`,
    # `--cs-pin`, `CAN rx dropped` 10-min 12-driver bench gate (D1E-16), and mid-run BNO086 RST recovery check.
    assert ", fsr <FL> <FR> <BL> <BR>" in cal_md
    assert "does not yet print the raw 12-bit counts" not in cal_md
    assert "--cs-pin" in cal_md
    assert "CAN rx dropped 0" in cal_md and "10-minute" in cal_md
    assert "BNO086 `RST` pin" in cal_md or "BNO086 reset recovery" in cal_md
    assert "CAN rx dropped" in dec_md and "BUF7I" in dec_md
    assert "without auto-promoting a passive viewer" in dec_md

    # DOG1-CAD-BOM-DOCS-11: safety.md must not claim following-error catches a "slipping joint".
    assert "slipping joint" not in saf_md

    # DOG1-CAD-BOM-DOCS-13: stale refs fixed across README, calibration.md, assembly.md, decisions.md.
    assert "(D1-D36)" not in readme and "(D1-D59)" in readme
    assert "app's `rejected targets`" not in cal_md
    assert "Proof-pull one printed drum (`docs/rope_routing.md` section 5)" not in dec_md
    assert "Proof-pull one printed drum (`docs/rope_routing.md` section 3)" in dec_md
    assert "6 x 20 mm" in asm_md and "outboard face" in asm_md

    # DOG1-FIRMWARE-PI-SIM-APP-3 & Council R2 OPUS-2: perception.md reflects Short distance mode, 33 ms / 25 Hz.
    import re

    assert "15 ms timing budget" not in per_md
    assert "33 ms timing budget" in per_md and "25 Hz" in per_md
    m_mode = re.search(r"Settings\.\*\*\s+(\w+)\s+distance mode", per_md)
    assert m_mode and m_mode.group(1).lower() == P.TOF_DISTANCE_MODE.lower(), (m_mode, P.TOF_DISTANCE_MODE)
    assert "135 cm" in per_md and "73 cm" in per_md
    assert "Short distance mode" in dec_md and "135 cm" in dec_md

    # Council R1 OPUS-R1-2: governing decisions (D17, D24, D59) and docs/spec.md must agree on ToF timing
    # (33 ms / 40 ms Short mode, with latency/stop-distance & ambient-light justification in D59) and PITCH_SHAFT_L.

    superseded_re = re.compile(r"superseded|replaced by d59|listed 50\s*hz|had 50\s*hz", re.I)
    tof_re = re.compile(r"vl53l1x|tof_range|\*\*range\.\*\*", re.I)
    stale_tof_re = re.compile(r"50\s*hz|15\s*ms|<\s*30\s*ms", re.I)
    for md_path in sorted((root / "docs").glob("*.md")):
        for lineno, line in enumerate(md_path.read_text().splitlines(), 1):
            if tof_re.search(line) and stale_tof_re.search(line):
                assert superseded_re.search(line), (
                    f"{md_path.name}:{lineno} still states stale ToF 50 Hz / 15 ms / <30 ms without supersession: {line}"
                )

    # Every paragraph mentioning PITCH_SHAFT_L in docs/decisions.md must state the current value or mark supersession.
    expected_shaft = f"{P.PITCH_SHAFT_L:.1f} mm"
    dec_raw = (root / "docs" / "decisions.md").read_text()
    for para in dec_raw.split("\n\n"):
        if "PITCH_SHAFT_L" in para:
            assert expected_shaft in para, f"decisions.md paragraph mentions PITCH_SHAFT_L without {expected_shaft}: {para[:140]}"
            if "71.5" in para or "149.5" in para or "72.0" in para:
                assert superseded_re.search(para) or f"to **{expected_shaft}**" in para, (
                    f"decisions.md paragraph retains old shaft length without supersession marker: {para[:140]}"
                )
    assert expected_shaft in asm_md and "72.0 mm" not in asm_md

    # D59 must record the latency and stop-distance justification for moving ToF to 33 ms / 40 ms (25 Hz).
    assert "73 ms" in dec_md and "23 mm" in dec_md, "D59 missing ToF latency (~73 ms) & stop-distance (+23 mm) justification"

    # DOG1-CAD-BOM-DOCS-5 & -15: assembly.md documents the 12-motor Catch-22 and keeps held drives honestly held.
    assert "Catch-22" in asm_md or "deadlock" in asm_md.lower()


@pytest.mark.xfail(
    strict=True,
    reason="owner's decision (Audit 2026-12-07, DOG1-CAD-BOM-DOCS-5; held with D36/D47 drive redraw): "
           "monolithic 693 housings leave 6.5 mm too little axial room past the 8 mm shaft for motor-first assembly, "
           "and the 20.5 mm drum flange overlaps the M3 motor washers/heads at 5 mm clearance for drum-first assembly; "
           "requires bolted 693 caps or D36 path (b) bell-mounted drums.",
)
def test_motor_and_small_drum_assembly_clearance_no_deadlock():
    """DOG1-CAD-BOM-DOCS-5: Verify either motor-first axial insertion or drum-first fastener access clears cleanly."""
    from cad import build_carrier as K

    st_a = K.pitch_stations("A")
    avail_past_shaft = (st_a["brg0"] - P.PITCH_MOTOR_PLATE_Y1) - (P.MOTOR_SHAFT_LEN - P.PITCH_MOTOR_PLATE_T)
    motor_first_ok = avail_past_shaft >= P.small_drum_length(0.0) + 0.5

    flange_r = P.SMALL_DRUM_FLANGE_D / 2
    washer_inner_r = P.MOTOR_BOLT_CIRCLE / 2 - P.TENSIONER_WASHER_D / 2
    axial_to_flange = P.ABAD_DRUM_GAP + P.SMALL_DRUM_HUB_LEN
    drum_first_ok = flange_r + 0.5 <= washer_inner_r and axial_to_flange >= 8.0 + P.M3_HEAD_H
    assert motor_first_ok or drum_first_ok, (
        f"assembly deadlock: motor-first room {avail_past_shaft:.1f} < {P.small_drum_length():.1f} mm; "
        f"drum-first flange R={flange_r:.2f} overlaps washer R_in={washer_inner_r:.2f} at {axial_to_flange:.1f} mm gap"
    )
