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
    """DOG1-CAD-BOM-DOCS-6, Council R1 OPUS-R1-3, Council R2 NEON-R2-1/2, OPUS-R2-1/2/3, CARBON-R2-1/2:
    Carrier Joint B's 693 support and boss-to-Motor-B arm must:
    1. Support 100% of the A-to-B bridge base strictly below the bridge bottom (non-tautological check),
    2. Derive load-bearing brace normals from real B-Rep faces (in-plane radial + tangential shear webs),
    3. Eliminate the 4 mm motor-plate hinge at r_boss = 65-68 mm and 90-deg cheek step notch,
    4. Clear all 8 M3 washers (>= 1.5 mm), full axial M3 socket-head/hex-key corridors, links, and 3D pitch ropes,
    5. Pass exact-volume (|V_vox/V_cad - 1| <= 4%) 3D Wilson Q6 FEA with full Q6 Gauss-point stress and BOTH radial
       (-u_b) and D52/D50 sideways (v_b) vector rope loads under BOTH motor-pad-fixed and physical pitch-boss-anchored
       FBDs across multiple mesh resolutions (h = 2.5 and 2.0 mm)."""
    import numpy as np

    from cad import build_carrier as K
    from cad.build_hip import _ycyl, hip_block_front

    front_l = K.carrier_front(1)
    front_r = K.carrier_front(-1)
    s = front_l.val()
    assert s.isValid() and len(s.Solids()) == 1
    assert front_r.val().isValid() and len(front_r.val().Solids()) == 1

    st_a, st_b = K.pitch_stations("A"), K.pitch_stations("B")
    c_a = K.pitch_xz(P.CAPSTAN_CENTRE_DIST, st_a["clock"])
    c_b = K.pitch_xz(P.CAPSTAN_CENTRE_DIST, st_b["clock"])
    u_a = K.outward(st_a["clock"])
    u_b = K.outward(st_b["clock"])
    v_b = (-u_b[1], u_b[0])
    rm = P.PITCH_STRUT_BRIDGE_R
    p_a = (c_a[0] + u_a[0] * rm, c_a[1] + u_a[1] * rm)
    p_b = (c_b[0] + u_b[0] * rm, c_b[1] + u_b[1] * rm)

    # 1. A-to-B triangulation bridge midpoint must be solid PETG AND 100% supported strictly below the bridge bottom
    #    (OPUS-R2-2: verify the probe fails == 0.0 on the bridge wall alone, proving it cannot pass by construction!).
    ym_bridge = (P.PITCH_MOTOR_PLATE_Y1 + st_a["back"]) / 2
    assert s.isInside(cq.Vector((p_a[0] + p_b[0]) / 2, ym_bridge, (p_a[1] + p_b[1]) / 2)), (
        "missing triangulation bridge between joint A and joint B 693 struts"
    )
    bdx, bdz = p_b[0] - p_a[0], p_b[1] - p_a[1]
    bln = math.hypot(bdx, bdz)
    bridge_only = K._xz_box((p_a[0] + p_b[0]) / 2, (p_a[1] + p_b[1]) / 2,
                            bdx / bln, bdz / bln, bln, P.PITCH_STRUT_BRIDGE_T,
                            P.PITCH_MOTOR_PLATE_Y1 - 0.1, st_a["back"])
    assert K.bridge_base_supported_frac(bridge_only) == 0.0, (
        "bridge_base_supported_frac must sample strictly below the bridge bottom and fail on bridge wall alone"
    )
    assert K.bridge_base_supported_frac(front_l) == 1.0

    # 2. Real B-Rep face-derived brace normals (OPUS-R2-2: bridge-only solid must FAIL |u_b . n| <= 0.5!).
    bridge_braces = K.joint_b_brace_normals(bridge_only)
    assert bridge_braces and min(dot_u for *_r, dot_u, _dot_v in bridge_braces) > 0.5, bridge_braces
    braces = K.joint_b_brace_normals(front_l)
    assert braces
    min_dot_u = min(dot_u for *_r, dot_u, _dot_v in braces)
    radial_area = sum(area for _lbl, _n, area, dot_u, _dot_v in braces if dot_u <= 0.15)
    tang_area = sum(area for _lbl, _n, area, _dot_u, dot_v in braces if dot_v <= 0.15)
    assert min_dot_u <= 0.05, braces
    assert radial_area >= 3000.0, f"insufficient B-Rep in-plane radial web area: {radial_area:.1f} mm2"
    assert tang_area >= 1500.0, f"insufficient B-Rep tangential web area: {tang_area:.1f} mm2"

    # 3. B-Rep continuity across the boss-to-Motor-B arm (NEON-R2-2, NEON-R3-1/2: zero 4 mm motor-plate hinge;
    #    -v_b keeps full outboard shoulder + deep inboard bypass beam, while +v_b opens the 122..168 deg hex-key
    #    window at y >= 103.5 backed by a continuous wrapped 22.75 mm deep inboard arch at v_b = +33 mm past Motor B).
    for r_boss in (50.0, 60.0, 65.0, 67.0, 70.0):
        u_loc = r_boss - P.CAPSTAN_CENTRE_DIST
        for sgn in (-1.0, 1.0):
            px = c_b[0] + u_loc * u_b[0] + sgn * P.PITCH_B_CHEEK_OFFSET * v_b[0]
            pz = c_b[1] + u_loc * u_b[1] + sgn * P.PITCH_B_CHEEK_OFFSET * v_b[1]
            assert s.isInside(cq.Vector(px, P.PITCH_MOTOR_FACE_Y + 1.0, pz)), (r_boss, sgn, "plate")
            if sgn < 0 or r_boss >= 70.0:
                assert s.isInside(cq.Vector(px, P.CARRIER_PITCH_BOSS_Y1 - 0.5, pz)), (r_boss, sgn, "cheek_shoulder")
        if r_boss <= 67.0:
            # Deep continuous inboard bypass beam on -v_b (clear of Motor A's 60 mm cutout) and +v_b (inside x >= 168 mm).
            for v_probe in (-27.0, 27.0 if r_boss < 60.0 else 31.5):
                px_in = c_b[0] + u_loc * u_b[0] + v_probe * v_b[0]
                pz_in = c_b[1] + u_loc * u_b[1] + v_probe * v_b[1]
                assert s.isInside(cq.Vector(px_in, P.CARRIER_PITCH_BOSS_Y0 + 2.0, pz_in)), (r_boss, v_probe, "inboard_arch")
    # Continuous +v_b wrapped arch outboard of the bounded upper M4 relief pocket (y > CARRIER_M4_POCKET_Y1 = 89 mm)
    # and widened -v_b forward inboard bypass beam (v_b = -38 mm) clear of the hip end-plate M4 fastener:
    px_arch = c_b[0] + 33.0 * v_b[0]
    pz_arch = c_b[1] + 33.0 * v_b[1]
    assert s.isInside(cq.Vector(px_arch, P.CARRIER_M4_POCKET_Y1 + 2.0, pz_arch)), "severed +v_b inboard arch outboard of M4 pocket"
    assert s.isInside(cq.Vector(px_arch, P.PITCH_MOTOR_FACE_Y + 1.0, pz_arch)), "severed +v_b plate arch at Motor B"
    px_neg = c_b[0] - 38.0 * v_b[0]
    pz_neg = c_b[1] - 38.0 * v_b[1]
    assert s.isInside(cq.Vector(px_neg, P.CARRIER_PITCH_BOSS_Y0 + 2.0, pz_neg)), "missing widened -v_b forward inboard bypass"

    # 4. All 8 pitch-motor M3 washers (>= 1.5 mm radial) AND full axial M3 socket-head/hex-key corridors to y = 160 mm.
    for side, wp in ((1, front_l), (-1, front_r)):
        sol = wp.val()
        for j in ("A", "B"):
            st = K.pitch_stations(j)
            cx, cz = K.pitch_xz(P.CAPSTAN_CENTRE_DIST, st["clock"])
            ux, uz = K.outward(st["clock"])
            r_bc = P.MOTOR_BOLT_CIRCLE / 2
            for a_deg in (45.0, 135.0, 225.0, 315.0):
                a = math.radians(a_deg)
                bx = cx + r_bc * (math.cos(a) * ux - math.sin(a) * uz)
                bz = cz + r_bc * (math.cos(a) * uz + math.sin(a) * ux)
                cyl_w = _ycyl(side * (P.PITCH_MOTOR_PLATE_Y1 + 0.1), side * (P.PITCH_MOTOR_PLATE_Y1 + 4.1),
                              bx, bz, P.TENSIONER_WASHER_D / 2 + 1.5)
                assert sol.intersect(cyl_w).Volume() < K.TOL_MM3, f"side={side} clips M3 washer on {j} @ {a_deg}"
                cyl_k = _ycyl(side * (P.PITCH_MOTOR_PLATE_Y1 + 0.1), side * 160.0,
                              bx, bz, P.M3_HEAD_D / 2 + 0.25)
                assert sol.intersect(cyl_k).Volume() < K.TOL_MM3, f"side={side} blocks M3 head/hex-key on {j} @ {a_deg}"

    # 5. Exact-volume 3D Wilson Q6 solid FEA across BOTH h = 2.5 and h = 2.0 mm (NEON-R2-1/2, OPUS-R2-1, CARBON-R2-1).
    m25 = K.joint_b_strut_metrics(front_l, voxel_mm=2.5)
    m20 = K.joint_b_strut_metrics(front_l, voxel_mm=2.0)
    for m in (m25, m20):
        assert m["bridge_base_supported_frac"] == 1.0
        assert m["min_brace_normal_dot_ub"] <= 0.05
        assert m["odd_ray_cols"] == 0.0
        assert abs(m["vox_vol_ratio"] - 1.0) <= 0.04, m
        assert m["stiffness_n_per_mm"] >= 300.0, m
        assert m["stiffness_v_n_per_mm"] >= 300.0, m
        assert m["stiffness_dir_min_n_per_mm"] >= 300.0, m
        assert m["stiffness_printed_dir_min_n_per_mm"] >= 300.0, m
        assert m["stress_preload_gp_mpa"] <= 15.0, m
        assert m["stress_working_gp_mpa"] <= 15.0, m
        assert m["stress_landing_p995_gp_mpa"] <= 15.0, m
        assert m["stress_landing_gp_mpa"] <= 30.0, m
        # Physical pitch-boss-anchored FBD (plain PETG, no Al stator credit): Small Drum B stays well clear of 1.0 mm gap!
        assert m["boss_drum_collapse_preload_mm"] <= 0.45, m
        assert m["boss_drum_collapse_landing_mm"] <= 0.80, m
        assert m["boss_stress_preload_gp_mpa"] <= 15.0, m
        assert m["boss_stress_landing_gp_mpa"] <= 30.0, m
        assert m["boss_stress_landing_p995_gp_mpa"] <= 15.0, m
    # Coarse-to-exact-plate mesh sensitivity check (h=2.5 vs exact-plate h=2.0 mm; OPUS-R3-8 / OPUS-R4-6).
    # Two non-nested voxel levels cannot claim asymptotic mesh convergence; h=2.5 aliases the 4.0 mm motor plate
    # to 2*2.5=5.0 mm, so exact-plate h=2.0 mm is gated as the conservative mesh and both stay within a 30-35% band.
    k_lo, k_hi = sorted((m20["stiffness_n_per_mm"], m25["stiffness_n_per_mm"]))
    assert k_hi / k_lo <= 1.30, (m25["stiffness_n_per_mm"], m20["stiffness_n_per_mm"])
    c_lo, c_hi = sorted((m20["boss_drum_collapse_landing_mm"], m25["boss_drum_collapse_landing_mm"]))
    assert c_hi / c_lo <= 1.35, (m25["boss_drum_collapse_landing_mm"], m20["boss_drum_collapse_landing_mm"])
    assert abs(m20["vox_vol_ratio"] - 1.0) <= 0.03, m20

    # 6. 3D pitch-rope clearance check in design_checks() + plane_clearances() covering low cheeks & outboard webs (CARBON-R2-2).
    hip = hip_block_front().val()
    for side, wp in ((1, front_l), (-1, front_r)):
        ch = K.design_checks(side, wp, hip)
        assert ch["carrier clear of the 3D pitch rope strands (A and B)"] is True
        d_rope, who_rope = K.min_pitch_rope_clearance_mm(side, wp)
        assert d_rope >= P.ROPE_STRAND_MARGIN, (side, d_rope, who_rope)
        assert d_rope <= 3.0, f"expected true 3D clearance (~1.75 mm to Rope A), got {d_rope:.2f} mm ({who_rope})"

    links = K.link_bodies()
    for end in ("front", "rear"):
        (lv, lw), (rv, rw) = K.plane_clearances(end, links)
        assert lv >= P.CARRIER_LINK_CLEARANCE_MIN, (end, lv, lw)
        assert rv >= P.ROPE_STRAND_MARGIN, (end, rv, rw)
        assert len(K.outboard_web_samples(end)) > 0
        assert len(K.joint_b_low_cheek_samples(end)) > 0
        # OPUS-R4-2(b): plane_samples must model the built strut width (PITCH_A_STRUT_W=12, not stale OUTBOARD_STRUT_W=8).
        for j, expected_w in (("A", P.PITCH_A_STRUT_W), ("B", P.PITCH_B_STRUT_W)):
            clk = P.pitch_motor_clock_deg(end, j)
            u_j = K._pol(1.0, clk)
            v_j = np.array([-u_j[1], u_j[0]])
            _, strut_pts = K.plane_samples(clk, j)
            proj_v = strut_pts @ v_j
            span_v = float(proj_v.max() - proj_v.min())
            assert abs(span_v - expected_w) < 1e-6, (end, j, span_v, expected_w)


def test_wilson_q6_fea_matches_timoshenko_cantilever_benchmark():
    """Council R1 OPUS-R1-3 & R2 NEON-R2-1 / OPUS-R2-1 / CARBON-R2-1: Exercise the FULL tessellate -> exact-volume
    voxelizer -> Wilson Q6 solve -> Gauss-point stress pipeline used by build_carrier.joint_b_strut_metrics() on a
    CadQuery-built 12 x 42 x 12 mm cantilever, asserting volume within 3%, stiffness within 10%, and Gauss-point
    bending stress within 15% of analytical Timoshenko beam theory (catching surface-dilating voxel bloat & centroid bias)."""
    import numpy as np
    import scipy.sparse as sp
    import scipy.sparse.linalg as spla

    from cad import build_carrier as K

    lx, ly, lz = 12.0, 42.0, 12.0
    h = 2.0
    e_petg, nu = 2100.0, 0.35
    beam = cq.Workplane("XY").box(lx, ly, lz).translate((lx / 2, ly / 2, lz / 2)).val()
    roi = (-2.0, lx + 2.0, -2.0, ly + 2.0, -2.0, lz + 2.0)
    idx, el_xyz, origin, v_vox, odd = K._voxelize_solid_exact(beam, roi, h, y_align=0.0)
    v_exact = lx * ly * lz
    assert odd == 0
    assert abs(v_vox / v_exact - 1.0) <= 0.03, f"voxelizer bloated volume: {v_vox:.0f} vs {v_exact:.0f} mm3"

    ke, _db0, db_gps = K._hex8_q6_element(h, e_petg, nu)
    offs = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]])
    uniq, inv = np.unique((idx[:, None, :] + offs[None, :, :]).reshape(-1, 3), axis=0, return_inverse=True)
    eln = inv.reshape(-1, 8)
    ne, nn = len(idx), len(uniq)
    nxyz = origin + uniq * h
    edofs = np.empty((ne, 24), dtype=np.int32)
    for a in range(8):
        edofs[:, 3 * a] = 3 * eln[:, a]
        edofs[:, 3 * a + 1] = 3 * eln[:, a] + 1
        edofs[:, 3 * a + 2] = 3 * eln[:, a] + 2
    kmat = sp.coo_matrix(
        (np.tile(ke.ravel(), ne), (np.repeat(edofs, 24, axis=1).ravel(), np.tile(edofs, (1, 24)).ravel())),
        shape=(3 * nn, 3 * nn),
    ).tocsc()
    fix = np.where(nxyz[:, 1] <= 1e-6)[0]
    tip = np.where(nxyz[:, 1] >= ly - 1e-6)[0]
    fd = np.concatenate([3 * fix, 3 * fix + 1, 3 * fix + 2])
    fr = np.setdiff1d(np.arange(3 * nn), fd)
    f_load = 100.0
    fv = np.zeros(3 * nn)
    fv[3 * tip] = f_load / len(tip)
    u = np.zeros(3 * nn)
    u[fr] = spla.spsolve(kmat[fr][:, fr], fv[fr])
    k_fea = f_load / float(u[3 * tip].mean())

    g_petg = e_petg / (2.0 * (1.0 + nu))
    i_b, a_b = lz * (lx ** 3) / 12.0, lx * lz
    k_timo = 1.0 / ((ly ** 3) / (3.0 * e_petg * i_b) + ly / ((5.0 / 6.0) * g_petg * a_b))
    assert abs(k_fea - k_timo) / k_timo <= 0.10, f"Wilson Q6 {k_fea:.1f} vs Timoshenko {k_timo:.1f} N/mm"

    # Q6 Gauss-point axial bending stress at mid-span (y = 21 mm, well away from end Saint-Venant effects):
    mid_els = np.where((el_xyz[:, 1] >= 18.0) & (el_xyz[:, 1] <= 24.0))[0]
    # Exact analytical outer-fiber bending stress at the GP y-plane nearest y = 19 mm (M = F * (42 - y)):
    max_syy_gp = max(float(np.abs((u[edofs[mid_els]] @ dbg.T)[:, 1]).max()) for dbg in db_gps)
    # Closest GP to y=18..20 element's inboard face is y_gp = 18 + h*(0.5 - 0.5/sqrt(3)) = 18.423, x_gp = 0.423 (|x-6|=5.577)
    y_gp = 18.0 + h * (0.5 - 0.5 / math.sqrt(3.0))
    c_gp = (lx / 2.0) - h * (0.5 - 0.5 / math.sqrt(3.0))
    sigma_exact = f_load * (ly - y_gp) * c_gp / i_b
    assert abs(max_syy_gp - sigma_exact) / sigma_exact <= 0.15, (
        f"Q6 Gauss bending stress {max_syy_gp:.2f} vs beam theory {sigma_exact:.2f} MPa"
    )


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
        c_ab, h_ab = P.abad_drum_sector(side)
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

    # Mandatory hardened & ground 5 mm h6 linear shaft (58-62 HRC) for D56 pre-roping proof pull (NEVER annealed drill rod; M5),
    # branded SKF/NSK 6801 bearings (M4 / OPUS-R5-3), and DIN 6799-9 E-clips + 12 x 13.7 x 0.5 mm thrust shim washers (m6).
    shaft_rows = [r for r in rows if "5 mm" in r["part"].lower() and "linear shaft" in r["part"].lower()]
    assert len(shaft_rows) == 1 and "58-62 hrc" in (shaft_rows[0]["part"] + " " + shaft_rows[0]["note"]).lower(), shaft_rows
    assert not any("drill rod" in r["part"].lower() and "hardened" in r["note"].lower() for r in rows), "BOM must never label annealed drill rod as hardened"
    b6801_rows = [r for r in rows if "6801" in r["part"].lower()]
    assert len(b6801_rows) == 1 and "skf" in b6801_rows[0]["part"].lower() and int(b6801_rows[0]["qty"]) >= 8, b6801_rows
    assert any("din 6799-9" in r["part"].lower() for r in rows), "missing exact DIN 6799-9 E-clip designation in BOM"
    assert any("13.7 mm od" in r["part"].lower() and "0.5 mm" in r["part"].lower() for r in rows), "missing 12 x 13.7 x 0.5 mm aft thrust shim washers in BOM"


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
    assert "88% white" in per_md and "100 ms" in per_md and "unmeasured" in per_md
    assert "Short distance mode" in dec_md and "135 cm" in dec_md and "88% white" in dec_md
    assert "88% white" in cal_md and "asphalt" in cal_md and "60 s" in cal_md
    # OPUS-R3-7: calibration.md must not make contradictory "ends with" claims for the 1 Hz USB status line.
    assert "ends with\n   `, fsr" not in cal_md and "ends with `follow peak" not in cal_md
    assert "includes" in cal_md and ", fsr <FL> <FR> <BL> <BR>" in cal_md and "follow peak" in cal_md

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


def test_carrier_small_drums_have_coaxial_set_screw_hex_key_access():
    """Council R3 NEON-R3-1: Both Small Drum A and Small Drum B M3 set screws (y = 105.75 mm) must have
    >= 35 deg of unobstructed 0-deg coaxial 1.7 mm hex-key access (100 mm ray) on both left and right carriers."""
    from cad import build_carrier as K

    for side in (1, -1):
        wp = K.carrier_front(side)
        for j in ("A", "B"):
            open_deg = K.set_screw_coaxial_open_angles_deg(side, j, wp)
            assert len(open_deg) * 5 >= 35, (
                f"side={side} joint {j} set-screw coaxial hex-key access too narrow: {len(open_deg)*5} deg ({open_deg})"
            )


_CARRIER_B_METRICS_CACHE: dict[int, dict[str, float]] = {}


def _carrier_b_metrics(side: int) -> dict[str, float]:
    from cad import build_carrier as K

    if side not in _CARRIER_B_METRICS_CACHE:
        _CARRIER_B_METRICS_CACHE[side] = K.joint_b_strut_metrics(K.carrier_front(side), voxel_mm=2.0, side=side)
    return _CARRIER_B_METRICS_CACHE[side]


def test_carrier_joint_a_and_combined_boss_fea_with_doc_parity():
    """Council R3 NEON-R3-2, NEON-R3-4, CARBON-R3-1, CARBON-R3-3:
    1. Carrier Pitch Joint A's 693 support must pass exact-volume 3D Q6 FEA (k_printed_dir_min >= 450 N/mm; Joint B >= 400 N/mm,
       GP VM <= 15 MPa preload/working/p99.5 landing, <= 30 MPa landing peak).
    2. Boss-fixed collapse must include full vector (-u_b, +/-v_b) + 32.3 N slack + y = 135.5 mm flange station +
       0.75x printed E_eff + simultaneous Joint A + Joint B loading, staying <= 0.80 * CAPSTAN_RUNNING_GAP on both
       left and right carriers.
    3. docs/decisions.md D59 must match live exact-plate h = 2.0 mm code output with zero stale h = 1.5 mm or
       under-reported stress numbers."""
    from pathlib import Path

    from cad import build_capstan as C
    from cad import build_carrier as K

    front_l = K.carrier_front(1)
    front_r = K.carrier_front(-1)
    m_a = K.joint_a_strut_metrics(front_l, voxel_mm=2.0)
    assert m_a["odd_ray_cols"] == 0.0
    assert abs(m_a["vox_vol_ratio"] - 1.0) <= 0.04, m_a
    assert m_a["stiffness_n_per_mm"] >= P.JOINT_A_693_STIFFNESS_FLOOR_N_PER_MM, m_a
    assert m_a["stiffness_v_n_per_mm"] >= P.JOINT_A_693_STIFFNESS_FLOOR_N_PER_MM, m_a
    assert m_a["stiffness_dir_min_n_per_mm"] >= P.JOINT_A_693_STIFFNESS_FLOOR_N_PER_MM, m_a
    assert m_a["stiffness_printed_dir_min_n_per_mm"] >= P.JOINT_A_693_STIFFNESS_FLOOR_N_PER_MM, m_a
    assert m_a["stress_preload_gp_mpa"] <= 15.0, m_a
    assert m_a["stress_working_gp_mpa"] <= 15.0, m_a
    assert m_a["stress_landing_p995_gp_mpa"] <= 15.0, m_a
    assert m_a["stress_landing_gp_mpa"] <= 30.0, m_a

    # OPUS-R4-1: verify full 64-combo B x A Cartesian product is enumerated (including worst-case cross pairs).
    ab_labeled, _ab_vm = K._carrier_ab_load_vectors()
    ab_names = {lbl for lbl, _ in ab_labeled}
    assert len(ab_labeled) == 64
    assert "(B32+, A0-)" in ab_names and "(B0+, A32+)" in ab_names and "(B32+, A32-)" in ab_names

    m_bl = _carrier_b_metrics(1)
    m_br = _carrier_b_metrics(-1)
    for tag, m in (("FL", m_bl), ("FR", m_br)):
        assert m["stiffness_printed_dir_min_n_per_mm"] >= P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM, (tag, m)
        assert m["stator_torque_included"] == 1.0, (tag, m)
        assert m["moment_equilibrium_residual_nmm"] < 1e-9, (tag, m)
        assert m["boss_moment_eq_xz_res_nmm"] < 1e-9, (tag, m)
        assert m["boss_pad_y_mean_b_mm"] == pytest.approx(P.PITCH_MOTOR_FACE_Y, abs=1e-6), (tag, m)
        assert m["boss_pad_y_mean_a_mm"] == pytest.approx(P.PITCH_MOTOR_FACE_Y, abs=1e-6), (tag, m)
        assert m["boss_drum_collapse_preload_mm"] <= 0.45, (tag, m)
        assert m["boss_drum_collapse_printed_preload_mm"] <= 0.45, (tag, m)
        assert m["boss_drum_collapse_landing_mm"] <= 0.80, (tag, m)
        assert m["boss_drum_collapse_printed_landing_mm"] <= 0.80 * P.CAPSTAN_RUNNING_GAP, (tag, m)
        assert m["boss_flange_collapse_printed_landing_mm"] <= 0.80 * P.CAPSTAN_RUNNING_GAP, (tag, m)
        assert m["boss_combined_ab_flange_printed_landing_mm"] <= 0.80 * P.CAPSTAN_RUNNING_GAP, (tag, m)
        # OPUS-R7-3: Small Drum B rigid-support flex evaluated at the exact FEA rim-overlap station z = 31.75 mm
        # under governing 345/0 N load, plus max over BOTH inboard [22.75, 24.00] and outboard [30.50, 31.75] overlaps.
        assert m["small_drum_b_flex_z_eval_mm"] == pytest.approx(31.75), (tag, m)
        assert 0.004 <= m["small_drum_b_flex_clamped_mm"] <= 0.007, (tag, m)
        assert 0.014 <= m["small_drum_b_flex_pinned_mm"] <= 0.020, (tag, m)
        assert m["boss_combined_ab_flange_total_clamped_mm"] == pytest.approx(
            m["boss_combined_ab_flange_printed_landing_mm"] + m["small_drum_b_flex_clamped_mm"]
        ), (tag, m)
        assert m["boss_combined_ab_flange_total_pinned_mm"] == pytest.approx(
            m["boss_combined_ab_flange_printed_landing_mm"] + m["small_drum_b_flex_pinned_mm"]
        ), (tag, m)
        assert m["boss_combined_ab_flange_total_clamped_mm"] <= 0.80 * P.CAPSTAN_RUNNING_GAP, (tag, m)
        assert m["boss_combined_ab_flange_total_pinned_mm"] <= 0.80 * P.CAPSTAN_RUNNING_GAP, (tag, m)
        assert m["boss_combined_ab_inboard_flange_total_clamped_mm"] <= 0.80 * P.CAPSTAN_RUNNING_GAP, (tag, m)
        assert m["boss_combined_ab_inboard_flange_total_pinned_mm"] <= 0.80 * P.CAPSTAN_RUNNING_GAP, (tag, m)
        assert m["boss_combined_ab_both_flanges_total_clamped_mm"] <= 0.80 * P.CAPSTAN_RUNNING_GAP, (tag, m)
        assert m["boss_combined_ab_both_flanges_total_pinned_mm"] <= 0.80 * P.CAPSTAN_RUNNING_GAP, (tag, m)
        assert m["boss_combined_ab_both_flanges_total_pinned_mm"] >= max(
            m["boss_combined_ab_flange_total_pinned_mm"], m["boss_combined_ab_inboard_flange_total_pinned_mm"]
        ) - 1e-12, (tag, m)
        # OPUS-R4-1: full B x A Cartesian product must strictly exceed B-only landing (catches incomplete enumeration).
        assert m["boss_combined_ab_flange_printed_landing_mm"] > m["boss_flange_collapse_printed_landing_mm"] + 0.15, (tag, m)
        # OPUS-R4-2(c): Small Drum A must be gated on BOTH boss-anchored preload (<= 0.45) and landing (<= 0.80).
        assert m["boss_joint_a_flange_printed_preload_mm"] <= 0.45, (tag, m)
        assert m["boss_joint_a_flange_printed_landing_mm"] <= 0.80 * P.CAPSTAN_RUNNING_GAP, (tag, m)
        assert m["boss_stress_preload_gp_mpa"] <= 15.0, (tag, m)
        assert m["boss_stress_landing_gp_mpa"] <= 30.0, (tag, m)
        assert m["boss_stress_landing_p995_gp_mpa"] <= 15.0, (tag, m)
    # Deep Formal m13 / OPUS-R5-7(d): couple live carrier Joint-B stiffness AND gate floor directly into small-drum checks.
    k_b_coupled = min(
        m_bl["stiffness_printed_dir_min_n_per_mm"],
        m_br["stiffness_printed_dir_min_n_per_mm"],
        P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM,
    )
    assert all(C.small_drum_checks(k_brg_b=k_b_coupled).values()), k_b_coupled

    # Pin exact numeric parity in docs/decisions.md D59 carrier section against live h = 2.0 mm code output!
    dec_txt = (Path(__file__).resolve().parent.parent / "docs" / "decisions.md").read_text()
    d59 = dec_txt[dec_txt.index("## D59."):]
    carrier_sec = d59[d59.index("- **Carrier Joint A"):d59.index("- **Large-drum jackscrew")]
    assert "h = 1.50 mm" not in carrier_sec and "h = 2.5 / 2.0 / 1.5 mm" not in carrier_sec
    assert "p99.5 = 8.7 MPa" not in carrier_sec and "19.9 MPa raw peak" not in carrier_sec
    assert f"k_u = {m_bl['stiffness_n_per_mm']:.1f} N/mm" in carrier_sec
    assert f"{m_bl['boss_combined_ab_flange_printed_landing_mm']:.3f} mm" in carrier_sec
    assert f"{m_bl['boss_combined_ab_flange_total_clamped_mm']:.3f}" in carrier_sec
    assert f"{m_bl['boss_combined_ab_flange_total_pinned_mm']:.3f}" in carrier_sec
    assert "z = 31.75 mm" in carrier_sec and "z = 32.5 mm" not in carrier_sec
    assert f"{m_bl['boss_joint_a_flange_printed_preload_mm']:.3f} mm" in carrier_sec
    assert f"{m_bl['boss_joint_a_flange_printed_landing_mm']:.3f} mm" in carrier_sec
    assert f"{m_bl['boss_stress_landing_gp_mpa']:.1f} MPa" in carrier_sec
    assert f"{m_a['stiffness_printed_dir_min_n_per_mm']:.1f} N/mm" in carrier_sec


def test_hip_block_3d_q6_fea_stiffness_stress_and_gap_loss():
    """Council R3 NEON-R3-3, CARBON-R3-2, Council R4 NEON-R4-2, NEON-R4-5 & Blind Opus R4 OPUS-R4-4:
    Redesigned aft-extended hip_block (57 mm 6801 span, torsion-box arms, 12x M4 core end/floor/side bolts,
    3.5 mm drum-side stiffening ring) must pass exact-volume 3D Wilson Q6 FEA with:
    1. Strictly ungrounded ab/ad bosses (max|y|_BC <= CHASSIS_CORE_WIDTH/2 + 0.51 mm, zero boss grounding!),
    2. Self-equilibrated small-drum + 6801-bearing rope-pull force pair (net force residual < 1e-9 N),
    3. Revert-killing check proving dropping the 6801 reaction drops landing gap loss by > 0.08 mm,
    4. Pad-only fixed 693 portals (k_printed >= 450 N/mm) and relative (small - large) gap loss <= 0.45 preload /
       <= 0.80 landing across core-bonded, 12x M4 bolt-pads+bearing, AND 12x M4 bolt-pads-only BCs,
    5. M3/M4 washer + hex-key corridors, matching core_half saddle bolt holes, and exact D59 parity."""
    from pathlib import Path

    from cad import build_chassis as CH
    from cad import build_hip as H

    front = H.hip_block_front()
    rear = H.hip_block_rear()
    # NEON-R5-3 / CARBON-R5-1: Zero hermetically sealed internal voids (Shells == 1 on both hip blocks)
    # and accurate hip_block_rear orientation wording in cad/export_all.py.
    assert len(front.val().Solids()) == 1 and len(front.val().Shells()) == 1, (
        f"hip_block_front has {len(front.val().Shells())} shells (sealed internal void!)"
    )
    assert len(rear.val().Solids()) == 1 and len(rear.val().Shells()) == 1, (
        f"hip_block_rear has {len(rear.val().Shells())} shells (sealed internal void!)"
    )
    from cad.export_all import PRINT_ORIENTATION
    assert "inboard/fore" in PRINT_ORIENTATION["hip_block_rear"] and "-X up" in PRINT_ORIENTATION["hip_block_rear"]

    ch = H.design_checks(front, rear)
    assert ch["hip block clears all 8 ab/ad motor M3 washers by >= 1.5 mm"] is True
    assert ch["hip block clears all 8 ab/ad motor M3 head/hex-key axial corridors"] is True
    assert ch["hip block clears all 4 end-plate M4 washers"] is True
    assert ch["hip block clears all 4 floor saddle M4 washers/hex keys"] is True
    assert ch["hip block clears all 4 side-wall saddle M4 washers/hex keys"] is True
    assert ch["6801 bearing centre-to-centre span >= 50 mm"] is True
    assert all(ch.values()), [k for k, ok in ch.items() if not ok]

    # OPUS-R5-7(b): Verify coaxial full-bore M4 clearance cylinders pass cleanly through BOTH chassis_core AND
    # hip_block saddle/cheek holes (zero intersection inside r = M4_CLEAR/2 - 0.1) with solid walls surrounding them.
    r_bolt_probe = P.M4_CLEAR / 2.0 - 0.10
    z_sad_bot = CH.Z_BOT - P.HIP_SADDLE_T
    hw = P.HIP_BLOCK_PLATE_HALF_W
    for x_sgn, core, hip_s in ((1.0, CH.core_half(front=True).val(), front.val()),
                               (-1.0, CH.core_half(front=False).val(), rear.val())):
        for bx in P.HIP_SADDLE_BOLT_X:
            for sy in (-1, 1):
                flr_cyl = cq.Solid.makeCylinder(
                    r_bolt_probe, P.HIP_SADDLE_T + P.CHASSIS_FLOOR + 2.0,
                    cq.Vector(x_sgn * bx, sy * P.HIP_BLOCK_BOLT_Y, z_sad_bot - 1.0), cq.Vector(0, 0, 1),
                )
                assert core.intersect(flr_cyl).Volume() < H.TOL_MM3
                assert hip_s.intersect(flr_cyl).Volume() < H.TOL_MM3
                assert core.isInside(cq.Vector(x_sgn * bx + P.M4_CLEAR / 2 + 0.6, sy * P.HIP_BLOCK_BOLT_Y, CH.Z_BOT + P.CHASSIS_FLOOR / 2))
                assert hip_s.isInside(cq.Vector(x_sgn * bx + P.M4_CLEAR / 2 + 0.6, sy * P.HIP_BLOCK_BOLT_Y, z_sad_bot + P.HIP_SADDLE_T / 2))
                sid_cyl = H._ycyl(sy * (CH.INNER_Y - 1.0), sy * (hw + 1.0), x_sgn * bx, P.HIP_SADDLE_SIDE_BOLT_Z, r_bolt_probe)
                assert core.intersect(sid_cyl).Volume() < H.TOL_MM3
                assert hip_s.intersect(sid_cyl).Volume() < H.TOL_MM3
                assert core.isInside(cq.Vector(x_sgn * bx + P.M4_CLEAR / 2 + 0.6, sy * (CH.HALF_W - P.CHASSIS_WALL / 2), P.HIP_SADDLE_SIDE_BOLT_Z))
                assert hip_s.isInside(cq.Vector(x_sgn * bx + P.M4_CLEAR / 2 + 0.6, sy * (CH.HALF_W + 4.0), P.HIP_SADDLE_SIDE_BOLT_Z))

    # CARBON-R6-1 / OPUS-R6-1: Verify EXACT 2D (Y, Z) vector sum for the front 6801 load matrix (never hypot!).
    b6801 = H.abad_6801_bearing_loads()
    assert b6801["strand_to_foot_angle_deg"] == pytest.approx(57.12, abs=0.2), b6801
    assert b6801["generic_c0_exceeded_at_landing"] == 1.0 and b6801["front_d50_32_right_n"] > P.BEARING_6801_C0_GENERIC_N, b6801
    assert b6801["front_d50_0_right_n"] <= P.BEARING_6801_C0_BRANDED_N / 1.3, b6801
    assert b6801["front_working_foot75_x230_n"] == pytest.approx(406.4, abs=1.0), b6801
    assert b6801["front_working_foot75_x330_n"] == pytest.approx(503.7, abs=1.0), b6801
    assert b6801["front_working_foot160_x330_n"] == pytest.approx(781.7, abs=1.0), b6801
    assert b6801["front_d50_32_left_foot160_x230_n"] == pytest.approx(813.1, abs=1.0), b6801
    assert b6801["front_d50_0_left_foot160_x230_n"] == pytest.approx(840.1, abs=1.0), b6801
    assert b6801["front_d50_32_foot160_x230_n"] == pytest.approx(869.4, abs=1.0), b6801
    assert b6801["front_d50_0_foot160_x230_n"] == pytest.approx(897.7, abs=1.0), b6801
    assert b6801["front_d50_32_left_foot160_x330_n"] == pytest.approx(1038.5, abs=1.0), b6801
    assert b6801["front_d50_0_left_foot160_x330_n"] == pytest.approx(1074.0, abs=1.0), b6801
    assert b6801["front_d50_32_foot160_x330_n"] == pytest.approx(1090.2, abs=1.0), b6801
    assert b6801["front_d50_0_foot160_x330_n"] == pytest.approx(1127.8, abs=1.0), b6801
    assert b6801["front_d50_0_foot160_x330_n"] > P.BEARING_6801_C0_BRANDED_N, b6801
    assert b6801["front_d50_0_foot160_x330_n"] > P.BEARING_6801_C0_NSK_N, b6801
    # OPUS-R7-1: Governing load is the self-consistent roll-equilibrium 259.6 N landing (1,461.2 N @ x=330, 1,057.7 N @ x=230).
    all_front = {k: v for k, v in b6801.items() if k.startswith("front_") and k.endswith("_n")}
    assert b6801["front_governing_n"] == pytest.approx(max(all_front.values())), b6801
    assert b6801["front_self_consistent_260n_x230_n"] == pytest.approx(1057.7, abs=1.0), b6801
    assert b6801["front_self_consistent_260n_x230_n"] > P.BEARING_6801_C0_BRANDED_N, b6801
    assert b6801["front_self_consistent_260n_x230_n"] > P.BEARING_6801_C0_NSK_N, b6801
    assert b6801["front_governing_n"] == pytest.approx(1461.2, abs=1.0), b6801
    assert b6801["front_governing_n"] > P.BEARING_6801_C0_LLU_MAX_N, b6801
    assert b6801["branded_c0_s0_gait_neutral_x230"] == pytest.approx(P.BEARING_6801_C0_BRANDED_N / 1057.72, abs=0.005), b6801
    assert b6801["nsk_c0_s0_gait_neutral_x230"] == pytest.approx(P.BEARING_6801_C0_NSK_N / 1057.72, abs=0.005), b6801
    assert b6801["branded_c0_s0_worst_combined"] == pytest.approx(P.BEARING_6801_C0_BRANDED_N / 1461.21, abs=0.005), b6801
    assert b6801["nsk_c0_s0_worst_combined"] == pytest.approx(P.BEARING_6801_C0_NSK_N / 1461.21, abs=0.005), b6801
    assert b6801["llu_max_c0_s0_worst_combined"] == pytest.approx(P.BEARING_6801_C0_LLU_MAX_N / 1461.21, abs=0.005), b6801
    # NEON-R6-1: 12 mm ab/ad shaft bending stress (230.2 MPa @ 345/0+160N@330, 316.1 MPa @ self-consistent 259.6N@330)
    # requires hardened / pre-hardened high-strength steel (Sy >= 650 MPa -> SF >= 2.0), never generic mild steel!
    assert P.ABAD_SHAFT_SY_MIN_MPA >= 650.0
    assert b6801["front_self_consistent_160n_x330_n"] == pytest.approx(900.6, abs=1.0), b6801
    assert b6801["front_self_consistent_160n_x330_n"] <= P.BEARING_6801_C0_BRANDED_N, b6801
    assert b6801["front_self_consistent_260n_x330_n"] == pytest.approx(1461.2, abs=1.0), b6801
    assert b6801["shaft_m_d50_0_foot160_x330_nm"] == pytest.approx(39.06, abs=0.1), b6801
    assert b6801["shaft_sigma_b_d50_0_foot160_x330_mpa"] == pytest.approx(230.2, abs=0.5), b6801
    assert b6801["shaft_m_self_consistent_260n_x330_nm"] == pytest.approx(53.63, abs=0.1), b6801
    assert b6801["shaft_sigma_b_self_consistent_260n_x330_mpa"] == pytest.approx(316.1, abs=0.5), b6801
    assert b6801["shaft_sf_d50_0_foot160_x330"] >= 2.5, b6801
    assert b6801["shaft_sf_self_consistent_260n_x330"] >= 2.0, b6801

    # OPUS-R4-4 revert-killing check: disabling the 6801 large-drum reaction MUST drop landing gap loss materially.
    m_with = H.hip_block_fea_metrics(front, voxel_mm=3.0, include_boss_reaction=True, run_pad_checks=False, run_bolt_bcs=False)
    m_wo = H.hip_block_fea_metrics(front, voxel_mm=3.0, include_boss_reaction=False, run_pad_checks=False, run_bolt_bcs=False)
    assert m_with["pinned_landing_printed_gap_loss_mm"] > m_wo["pinned_landing_printed_gap_loss_mm"] + 0.08, (m_with, m_wo)

    m = H.hip_block_fea_metrics(front, voxel_mm=2.0)
    assert m["odd_ray_cols"] == 0.0
    assert abs(m["vox_vol_ratio"] - 1.0) <= 0.04, m
    assert m["max_constrained_abs_y_mm"] <= P.CHASSIS_CORE_WIDTH / 2 + 0.51, m
    assert m["bolt_pad_radius_mm"] == pytest.approx(P.M4_WASHER_D / 2.0), m
    assert m["force_equilibrium_residual_n"] < 1e-9, m
    assert m["moment_equilibrium_residual_nmm"] < 1e-9, m  # OPUS-R5-6 / NEON-R12-3
    assert m["bearing_6801_span_mm"] >= 55.0, m
    for tag in ("left", "right"):
        assert m[f"pad_{tag}_k_printed_dir_min_n_per_mm"] >= P.ABAD_693_STIFFNESS_FLOOR_N_PER_MM, (tag, m)
        assert m[f"pad_{tag}_stress_preload_gp_mpa"] <= 15.0, (tag, m)
        assert m[f"pad_{tag}_stress_working_gp_mpa"] <= 15.0, (tag, m)
        assert m[f"pad_{tag}_stress_landing_p995_gp_mpa"] <= 15.0, (tag, m)
        assert m[f"pad_{tag}_stress_landing_gp_mpa"] <= 30.0, (tag, m)

    # OPUS-R5-1 revert-killing identity: every total MUST equal printed FE + analytical bare 12 mm steel shaft flex.
    for pfx in ("", "bolt_x_", "bolt_only_"):
        for mode in ("pinned", "cantilever"):
            for load in ("preload", "landing"):
                assert m[f"{pfx}{mode}_{load}_total_mm"] == pytest.approx(
                    m[f"{pfx}{mode}_{load}_printed_gap_loss_mm"] + m[f"shaft_flex_bare_{load}_mm"]
                ), (pfx, mode, load, m)
    # Physical pinned design (with monolithic 693 bearings) passes <= 0.45 / <= 0.80 mm WITH bare shaft flex on ALL 3 BCs!
    for pfx in ("", "bolt_x_", "bolt_only_"):
        assert m[f"{pfx}pinned_preload_total_mm"] <= 0.45, (pfx, m)
        assert m[f"{pfx}pinned_landing_total_mm"] <= 0.80 * P.CAPSTAN_RUNNING_GAP, (pfx, m)
        assert m[f"{pfx}pinned_landing_stress_gp_mpa"] <= 30.0, (pfx, m)
        assert m[f"{pfx}pinned_landing_stress_p995_gp_mpa"] <= 15.0, (pfx, m)
    # Honest sensitivity guard: unpinned 100% cantilever (zero 693 credit) + bare shaft flex exceeds 0.80 mm (693 is mandatory).
    assert m["bolt_only_cantilever_landing_total_mm"] > 0.80 * P.CAPSTAN_RUNNING_GAP, m
    # NEON-R5-4, OPUS-R10-1 & OPUS-R11-3: 345/0 slack-out + flange-edge (rope_x +/- 4.5 mm) + physical motor-stator torque +
    # uniform material-derived PETG interlayer tension gate (element-max-GP p99.5 +sigma_xx <= PETG_INTERLAYER_TENSION_ALLOW_MPA = 10.0 MPa
    # AND total away-element volume > 10.0 MPa <= PETG_INTERLAYER_HOT_VOL_MAX_CM3 = 0.25 cm^3; raw corner peaks recorded honestly).
    import numpy as _np

    assert m["flange_edge_checked"] == 1.0 and m["stator_torque_included"] == 1.0, m
    assert hasattr(P, "PETG_INTERLAYER_TENSION_ALLOW_MPA") and P.PETG_INTERLAYER_TENSION_ALLOW_MPA == pytest.approx(10.0)
    assert hasattr(P, "PETG_INTERLAYER_HOT_VOL_MAX_CM3") and P.PETG_INTERLAYER_HOT_VOL_MAX_CM3 == pytest.approx(0.25)
    assert m["pinned_landing_sigma_xx_p995_mpa"] <= P.PETG_INTERLAYER_TENSION_ALLOW_MPA, m
    assert m["bolt_x_pinned_landing_sigma_xx_p995_mpa"] <= P.PETG_INTERLAYER_TENSION_ALLOW_MPA, m
    assert m["bolt_only_pinned_landing_sigma_xx_p995_mpa"] <= P.PETG_INTERLAYER_TENSION_ALLOW_MPA, m
    assert m["pinned_landing_sigma_xx_vol_above_allow_cm3"] <= P.PETG_INTERLAYER_HOT_VOL_MAX_CM3, m
    assert m["bolt_x_pinned_landing_sigma_xx_vol_above_allow_cm3"] <= P.PETG_INTERLAYER_HOT_VOL_MAX_CM3, m
    assert m["bolt_only_pinned_landing_sigma_xx_vol_above_allow_cm3"] <= P.PETG_INTERLAYER_HOT_VOL_MAX_CM3, m
    assert m["bolt_only_pinned_landing_sigma_xx_vol_above_allow_cm3"] == pytest.approx(0.056, abs=0.01), m
    assert m["pinned_landing_sigma_xx_max_mpa"] >= m["pinned_landing_sigma_xx_p995_mpa"], m
    assert m["bolt_only_pinned_landing_sigma_xx_max_mpa"] >= m["bolt_only_pinned_landing_sigma_xx_p995_mpa"], m
    # OPUS-R11-3 revert-killing synthetic hot-zone mutation: 1.0 cm^3 (125 elements @ h=2.0 mm, 0.22% < 0.5%) at 15 MPa
    # leaves element-max-GP p99.5 completely unchanged (<= 10 MPa), yet MUST fail hip_fea_gate_checks via volume ceiling!
    sxx_syn = _np.full(56233, 2.0, dtype=float)
    sxx_syn[:125] = 15.0
    _smx_syn, p995_syn, vol_syn = H._interlayer_sxx_metrics(sxx_syn, 2.0)
    assert p995_syn <= P.PETG_INTERLAYER_TENSION_ALLOW_MPA
    assert vol_syn == pytest.approx(1.0) and vol_syn > P.PETG_INTERLAYER_HOT_VOL_MAX_CM3
    hot_mh = dict(m)
    hot_mh["bolt_only_pinned_landing_sigma_xx_p995_mpa"] = p995_syn
    hot_mh["bolt_only_pinned_landing_sigma_xx_vol_above_allow_cm3"] = vol_syn
    assert not all(H.hip_fea_gate_checks(hot_mh).values()), "OPUS-R11-3: gate missed 1 cm^3 / 15 MPa hot zone"

    # CARBON-R8-2, OPUS-R8-1, NEON-R9-1/2/4, OPUS-R9-3/5 & NEON-R10-3: +/-2.6 mm matched-X outer-groove coupled + monolithic
    # 3D+1D FBD anchored on the single physical motor mounting face (motor_face_x, z0 ~ -5 mm), M4 bolt tension/
    # shear/friction-slip/washer-area parity, and importable hip_fea_gate_checks() with perturbation tests!
    assert m["outer_groove_offset_mm"] == pytest.approx(2.0 * P.ROPE_GROOVE_PITCH), m
    assert m["outer_groove_moment_eq_res_nmm"] < 1e-9, m
    assert m["outer_groove_monolithic_moment_eq_res_nmm"] < 1e-9, m
    assert m["bolt_only_outer_groove_monolithic_slip_converged"] == 1.0, m
    assert m["bolt_only_outer_groove_monolithic_slip_max_viol_mm"] <= 1e-9, m
    # NEON-R9-2 & NEON-R10-3: Matched-X Right-side series_slip05 is ~0.725 mm and monolithic_pinned_slip05 is ~0.746 mm at h=2.0:
    assert m["bolt_only_outer_groove_upper_inboard_monolithic_series_right_slip05_total_mm"] > 0.70, m
    assert m["bolt_only_outer_groove_upper_inboard_monolithic_series_right_slip05_total_mm"] == pytest.approx(0.725, abs=0.01), m
    assert m["bolt_only_outer_groove_upper_inboard_monolithic_pinned_slip05_total_mm"] == pytest.approx(0.746, abs=0.01), m
    for key_ui in H.HIP_UPPER_INBOARD_GAP_KEYS:
        assert m[key_ui] <= 0.80 * P.CAPSTAN_RUNNING_GAP, (key_ui, m[key_ui])
        assert m[key_ui] * 1.055 <= 0.80 * P.CAPSTAN_RUNNING_GAP, (key_ui, m[key_ui])
    # OPUS-R8-1, NEON-R9-1 & NEON-R9-4: FEA single-bolt peak landing tension, shear, mu_req, thread bearing & washer area over M4_CLEAR:
    assert 140.0 <= m["max_bolt_tension_rope_landing_n"] <= 220.0, m
    assert 180.0 <= m["max_bolt_tension_d50_sc260_landing_n"] <= 280.0, m
    assert m["max_bolt_shear_rope_only_n"] == pytest.approx(387.3, abs=1.0), m
    assert m["max_bolt_shear_d50_sc260_landing_n"] == pytest.approx(748.2, abs=2.0), m
    assert m["max_bolt_mu_req_rope_only_min_preload"] == pytest.approx(0.64, abs=0.03), m
    assert m["max_bolt_mu_req_landing_min_preload"] == pytest.approx(1.60, abs=0.05), m
    assert m["max_bolt_thread_bearing_mpa"] == pytest.approx(39.5, abs=1.0), m
    assert H.hip_bolt_friction_slip_gate_passes(m) is False
    t_pre_min = P.M4_SEAT_TORQUE_MIN_NM * 1000.0 / (P.M4_NUT_FACTOR_K * 4.0)
    t_pre_max = P.M4_SEAT_TORQUE_MAX_NM * 1000.0 / (P.M4_NUT_FACTOR_K * 4.0)
    a_wash = math.pi / 4.0 * (P.M4_WASHER_D ** 2 - max(P.M4_WASHER_ID, P.M4_CLEAR) ** 2)
    assert m["bolt_washer_area_mm2"] == pytest.approx(a_wash, abs=1e-6), m
    assert m["bolt_washer_stress_max_mpa"] == pytest.approx(18.34, abs=0.05), m
    assert m["bolt_preload_min_n"] == pytest.approx(t_pre_min), m
    assert m["bolt_preload_max_n"] == pytest.approx(t_pre_max), m
    assert t_pre_min >= 1.25 * m["max_bolt_tension_d50_sc260_landing_n"], m
    assert t_pre_max / a_wash <= P.PETG_WASHER_CREEP_LIMIT_MPA, m
    hip_gates = H.hip_fea_gate_checks(m)
    assert all(hip_gates.values()), hip_gates
    assert any("outer-groove" in k.lower() for k in hip_gates)
    assert any("m4" in k.lower() and "preload" in k.lower() for k in hip_gates)
    for bad_k, bad_v in (
        ("pinned_landing_sigma_xx_p995_mpa", P.PETG_INTERLAYER_TENSION_ALLOW_MPA + 1.0),
        ("bolt_x_pinned_landing_sigma_xx_p995_mpa", 50.0),
        ("bolt_only_pinned_landing_sigma_xx_p995_mpa", P.PETG_INTERLAYER_TENSION_ALLOW_MPA + 1.0),
        ("pinned_landing_stress_p995_gp_mpa", 29.9),
        ("bolt_x_pinned_landing_stress_p995_gp_mpa", 29.9),
        ("bolt_only_pinned_landing_stress_p995_gp_mpa", 29.9),
        ("moment_equilibrium_residual_nmm", 1e-3),
        ("pinned_landing_sigma_xx_vol_above_allow_cm3", P.PETG_INTERLAYER_HOT_VOL_MAX_CM3 + 0.05),
        ("bolt_x_pinned_landing_sigma_xx_vol_above_allow_cm3", P.PETG_INTERLAYER_HOT_VOL_MAX_CM3 + 0.05),
        ("bolt_only_pinned_landing_sigma_xx_vol_above_allow_cm3", P.PETG_INTERLAYER_HOT_VOL_MAX_CM3 + 0.05),
        ("pad_left_k_printed_dir_min_n_per_mm", P.ABAD_693_STIFFNESS_FLOOR_N_PER_MM - 20.0),
        ("bolt_only_outer_groove_upper_inboard_coupled_clamped_total_mm", 0.85),
        ("bolt_only_outer_groove_upper_inboard_monolithic_pinned_slip05_total_mm", 0.85),
        ("bolt_only_outer_groove_monolithic_slip_converged", 0.0),
        ("bolt_only_outer_groove_monolithic_slip_max_viol_mm", 1e-6),
        ("outer_groove_moment_eq_res_nmm", 1e-6),
        ("outer_groove_monolithic_moment_eq_res_nmm", 1e-6),
    ):
        bad_mh = dict(m)
        bad_mh[bad_k] = bad_v
        assert not all(H.hip_fea_gate_checks(bad_mh).values()), f"hip gate missed {bad_k}={bad_v}"
    # OPUS-R10-7 & OPUS-R11-3: Missing pad or interlayer-volume keys must FAIL hip_fea_gate_checks,
    # and run_pad_checks=False with run_bolt_bcs=True must raise!
    no_pad_mh = {k: v for k, v in m.items() if not k.startswith("pad_")}
    assert not all(H.hip_fea_gate_checks(no_pad_mh).values()), "hip gate silently passed without pad stiffness keys"
    no_vol_mh = {k: v for k, v in m.items() if "vol_above_allow_cm3" not in k}
    assert not all(H.hip_fea_gate_checks(no_vol_mh).values()), "hip gate silently passed without interlayer hot-volume keys"
    with pytest.raises(ValueError, match="run_pad_checks"):
        H.hip_block_fea_metrics(front, voxel_mm=3.0, run_pad_checks=False, run_bolt_bcs=True)

    # OPUS-R5-1, CARBON-R8-2, NEON-R9-2, OPUS-R9-5, OPUS-R10-1/7, NEON-R10-3, NEON-R11-1/4 & OPUS-R11-2/3
    # mesh discretization check at h = 1.5 mm (136k hex): run REAL h = 1.5 pad checks & route m15 through hip_fea_gate_checks()!
    m15 = H.hip_block_fea_metrics(front, voxel_mm=1.5, run_pad_checks=True)
    assert all(H.hip_fea_gate_checks(m15).values()), H.hip_fea_gate_checks(m15)
    assert m15["pad_left_k_printed_dir_min_n_per_mm"] >= P.ABAD_693_STIFFNESS_FLOOR_N_PER_MM, m15
    assert m15["pad_right_k_printed_dir_min_n_per_mm"] >= P.ABAD_693_STIFFNESS_FLOOR_N_PER_MM, m15
    assert m15["pinned_landing_sigma_xx_p995_mpa"] <= P.PETG_INTERLAYER_TENSION_ALLOW_MPA, m15
    assert m15["bolt_x_pinned_landing_sigma_xx_p995_mpa"] <= P.PETG_INTERLAYER_TENSION_ALLOW_MPA, m15
    assert m15["bolt_only_pinned_landing_sigma_xx_p995_mpa"] <= P.PETG_INTERLAYER_TENSION_ALLOW_MPA, m15
    assert m15["pinned_landing_sigma_xx_vol_above_allow_cm3"] <= P.PETG_INTERLAYER_HOT_VOL_MAX_CM3, m15
    assert m15["bolt_x_pinned_landing_sigma_xx_vol_above_allow_cm3"] <= P.PETG_INTERLAYER_HOT_VOL_MAX_CM3, m15
    assert m15["bolt_only_pinned_landing_sigma_xx_vol_above_allow_cm3"] <= P.PETG_INTERLAYER_HOT_VOL_MAX_CM3, m15
    assert m15["odd_ray_cols"] == 0.0 and abs(m15["vox_vol_ratio"] - 1.0) <= 0.04, m15
    assert m15["force_equilibrium_residual_n"] < 1e-9 and m15["moment_equilibrium_residual_nmm"] < 1e-9, m15
    assert m15["outer_groove_moment_eq_res_nmm"] < 1e-9 and m15["outer_groove_monolithic_moment_eq_res_nmm"] < 1e-9, m15
    assert m15["bolt_only_outer_groove_monolithic_slip_converged"] == 1.0, m15
    assert m15["bolt_only_outer_groove_monolithic_slip_max_viol_mm"] <= 1e-9, m15
    assert m15["bolt_only_outer_groove_upper_inboard_monolithic_series_right_slip05_total_mm"] > 0.70, m15
    assert m15["bolt_only_outer_groove_upper_inboard_monolithic_series_right_slip05_total_mm"] == pytest.approx(0.714, abs=0.01), m15
    assert m15["max_bolt_shear_rope_only_n"] == pytest.approx(362.9, abs=1.0), m15
    assert m15["max_bolt_shear_d50_sc260_landing_n"] == pytest.approx(716.8, abs=2.0), m15
    assert m15["max_bolt_mu_req_rope_only_min_preload"] == pytest.approx(0.60, abs=0.03), m15
    assert m15["max_bolt_mu_req_landing_min_preload"] == pytest.approx(1.56, abs=0.05), m15
    assert H.hip_bolt_friction_slip_gate_passes(m15) is False
    # OPUS-R9-5 / NEON-R11-4: Across the two gated Q6 levels (h = 2.0 & 1.5 mm), unconstrained all4 handedness
    # breaches 0.800 mm at h = 1.5 under clamped & elast20k, while h = 2.0 * 1.055 strictly upper-bounds EVERY
    # upper-inboard and base pinned landing key at h = 1.5!
    assert m15["bolt_only_outer_groove_all4_coupled_clamped_total_mm"] > 0.80 * P.CAPSTAN_RUNNING_GAP, m15
    assert m15["bolt_only_outer_groove_all4_coupled_elast20k_total_mm"] > 0.80 * P.CAPSTAN_RUNNING_GAP, m15
    for key_ui in H.HIP_UPPER_INBOARD_GAP_KEYS:
        assert m15[key_ui] <= 0.80 * P.CAPSTAN_RUNNING_GAP, (key_ui, m15[key_ui])
        assert m[key_ui] * 1.055 >= m15[key_ui], (key_ui, m[key_ui], m15[key_ui])
    # NEON-R11-1 / OPUS-R11-2: Couple live hip 693 pad stiffness (h=2.0 & h=1.5) & floor directly into capstan checks (matching m13):
    from cad import build_capstan as C

    k_abad_coupled = min(
        m["pad_left_k_printed_dir_min_n_per_mm"],
        m["pad_right_k_printed_dir_min_n_per_mm"],
        m15["pad_left_k_printed_dir_min_n_per_mm"],
        m15["pad_right_k_printed_dir_min_n_per_mm"],
        P.ABAD_693_STIFFNESS_FLOOR_N_PER_MM,
    )
    assert all(C.small_drum_checks(k_brg_abad=k_abad_coupled).values()), k_abad_coupled
    assert t_pre_min >= 1.25 * m15["max_bolt_tension_d50_sc260_landing_n"], m15
    for pfx in ("", "bolt_x_", "bolt_only_"):
        assert m15[f"{pfx}pinned_preload_total_mm"] <= 0.45, (pfx, m15)
        assert m15[f"{pfx}pinned_landing_total_mm"] <= 0.80 * P.CAPSTAN_RUNNING_GAP, (pfx, m15)
        assert m[f"{pfx}pinned_landing_total_mm"] * 1.055 >= m15[f"{pfx}pinned_landing_total_mm"], (pfx, m, m15)
        assert m15[f"{pfx}pinned_landing_stress_gp_mpa"] <= 30.0, (pfx, m15)
        assert m15[f"{pfx}pinned_landing_stress_p995_gp_mpa"] <= 15.0, (pfx, m15)
        rel_diff = abs(m15[f"{pfx}pinned_landing_total_mm"] - m[f"{pfx}pinned_landing_total_mm"]) / m[f"{pfx}pinned_landing_total_mm"]
        assert rel_diff <= 0.05, (pfx, m[f"{pfx}pinned_landing_total_mm"], m15[f"{pfx}pinned_landing_total_mm"], rel_diff)

    # Coupled multi-material elastic chassis_core_front (4 mm PLA+, E=3000 MPa) + hip_block_front (PETG, E=2100 MPa):
    # OPUS-R6-3, CARBON-R8-2, NEON-R11-3 & CARBON-R11-2: single-plane motor_face_x p_n (120/120 at h=2.5, 186/186 at h=2.0),
    # BOTH bonded interface (0.709-0.721 mm <= 0.800 mm even with +/-2.6 mm outer groove + 0.05 mm slip!) AND
    # converged 12x M4 DIN 125 washer-pads-only prying bound (0.871-0.891 mm mid / <= 0.96 mm outer groove) across h=2.5 & 2.0!
    me25 = H.hip_block_elastic_core_fea_metrics(front, voxel_mm=2.5, interface="both")
    me20 = H.hip_block_elastic_core_fea_metrics(front, voxel_mm=2.0, interface="both")
    for me in (me25, me20):
        assert me["odd_ray_cols"] == 0.0 and abs(me["vox_vol_ratio"] - 1.0) <= 0.05, me
        assert me["elastic_motor_face_nodes_left"] == me["elastic_motor_face_nodes_right"], me
        assert me["elastic_bolt_only_motor_face_nodes_left"] == me["elastic_bolt_only_motor_face_nodes_right"], me
        assert me["elastic_force_equilibrium_residual_n"] < 1e-9, me
        assert me["elastic_moment_equilibrium_residual_nmm"] < 1e-9, me
        assert me["elastic_outer_groove_cdx_moment_eq_res_nmm"] < 1e-9, me
        assert me["elastic_bolt_only_force_equilibrium_residual_n"] < 1e-9, me
        assert me["elastic_bolt_only_moment_equilibrium_residual_nmm"] < 1e-9, me
        assert me["elastic_bolt_only_outer_groove_cdx_moment_eq_res_nmm"] < 1e-9, me
        assert me["elastic_pinned_landing_total_with_bare_shaft_mm"] <= 0.80 * P.CAPSTAN_RUNNING_GAP, me
        assert me["elastic_pinned_outer_groove_upper_inboard_total_mm"] <= 0.80 * P.CAPSTAN_RUNNING_GAP, me
        assert me["elastic_core_landing_stress_gp_mpa"] <= 25.0, me
        assert me["elastic_bolt_only_merged_pad_nodes"] >= 100.0, me
        assert me["elastic_bolt_only_pinned_landing_total_with_bare_shaft_mm"] > 0.80 * P.CAPSTAN_RUNNING_GAP, me
        assert me["elastic_bolt_only_pinned_landing_total_with_bare_shaft_mm"] <= 0.92, me
        assert me["elastic_bolt_only_outer_groove_all4_total_mm"] <= 0.96, me
        assert me["elastic_bolt_only_core_landing_stress_gp_mpa"] <= 25.0, me
    assert me20["elastic_motor_face_nodes_left"] == 186.0 and me20["elastic_motor_face_nodes_right"] == 186.0, me20
    assert abs(me20["elastic_pinned_landing_total_with_bare_shaft_mm"] - me25["elastic_pinned_landing_total_with_bare_shaft_mm"]) / me25["elastic_pinned_landing_total_with_bare_shaft_mm"] <= 0.03
    assert abs(me20["elastic_bolt_only_pinned_landing_total_with_bare_shaft_mm"] - me25["elastic_bolt_only_pinned_landing_total_with_bare_shaft_mm"]) / me25["elastic_bolt_only_pinned_landing_total_with_bare_shaft_mm"] <= 0.04

    root = Path(__file__).resolve().parent.parent
    dec_txt = (root / "docs" / "decisions.md").read_text()
    rr_txt = (root / "docs" / "rope_routing.md").read_text()
    bom_txt = (root / "bom" / "bom.csv").read_text()
    asm_txt = (root / "docs" / "assembly.md").read_text()
    d59 = dec_txt[dec_txt.index("## D59."):]
    assert "BOTH pinned" not in d59, "D59 must never claim unpinned cantilever passes once bare shaft flex is included"
    assert f"{m['pinned_landing_total_mm']:.3f} mm" in d59
    assert f"{m['bolt_x_pinned_landing_total_mm']:.3f} mm" in d59
    assert f"{m['bolt_only_pinned_landing_total_mm']:.3f} mm" in d59
    assert f"{m15['bolt_only_pinned_landing_total_mm']:.3f} mm" in d59
    assert f"{m['bolt_only_pinned_landing_stress_gp_mpa']:.1f} MPa" in d59
    # CARBON-R8-2, OPUS-R13-2, NEON-R14-2, CARBON-R14-2/4 & OPUS-R14-1 doc parity for mandatory ab/ad
    # upper-strand-inboard winding rule, converged h=2.0 & h=1.5 outer-groove/bolt/3-axis m_eq numbers,
    # and live h=1.5 Right 693 pad stiffness coupled into Small Drum A:
    import re as _re

    hip_sec = d59[d59.index("- **Hip block"):d59.index("- **Carrier Joint A")]
    assert f"{m15['bolt_x_pinned_landing_total_mm']:.3f} mm" in hip_sec
    assert f"{m15['bolt_only_outer_groove_upper_inboard_static_pinned_total_mm']:.3f} mm" in hip_sec
    assert f"{m15['bolt_only_outer_groove_upper_inboard_coupled_clamped_total_mm']:.3f} mm" in hip_sec
    assert f"{m15['bolt_only_outer_groove_upper_inboard_coupled_elast20k_total_mm']:.3f} mm" in hip_sec
    assert f"{m15['bolt_only_outer_groove_upper_inboard_coupled_series_total_mm']:.3f} mm" in hip_sec
    assert f"{m15['bolt_only_outer_groove_upper_inboard_monolithic_series_total_mm']:.3f} mm" in hip_sec
    assert f"{m15['bolt_only_outer_groove_upper_inboard_monolithic_pinned_total_mm']:.3f} mm" in hip_sec
    assert f"{m15['bolt_only_outer_groove_upper_inboard_monolithic_pinned_slip05_total_mm']:.3f} mm" in hip_sec
    assert f"`{m15['bolt_only_outer_groove_all4_coupled_clamped_total_mm']:.3f} mm` `coupled_clamped`" in hip_sec
    assert f"`{m15['bolt_only_outer_groove_all4_coupled_elast20k_total_mm']:.3f} mm` `coupled_elast20k`" in hip_sec
    assert f"{m15['max_bolt_shear_rope_only_n']:.1f}-{m['max_bolt_shear_rope_only_n']:.1f} N" in hip_sec
    assert f"{m15['max_bolt_shear_d50_sc260_landing_n']:.1f}-{m['max_bolt_shear_d50_sc260_landing_n']:.1f} N" in hip_sec
    # OPUS-R15-2: Pin < 1e-12 N*mm full 3-axis moment equilibrium at BOTH h=2.0 and h=1.5 directly
    # (instead of comparing against non-reproducible roundoff digits at a loose 1e-11 tolerance) and
    # verify exact dual work-conjugacy on 6801 bearing seats:
    assert m["moment_equilibrium_residual_nmm"] < 1e-12, m
    assert m["outer_groove_moment_eq_res_nmm"] < 1e-12, m
    assert m["outer_groove_monolithic_moment_eq_res_nmm"] < 1e-12, m
    assert m["dual_projection_work_conjugacy_res_mm_per_n"] < 1e-12, m
    assert m["dual_projection_betti_asym_mm_per_n"] < 1e-9, m
    assert m15["moment_equilibrium_residual_nmm"] < 1e-12, m15
    assert m15["outer_groove_moment_eq_res_nmm"] < 1e-12, m15
    assert m15["outer_groove_monolithic_moment_eq_res_nmm"] < 1e-12, m15
    assert m15["dual_projection_work_conjugacy_res_mm_per_n"] < 1e-12, m15
    assert m15["dual_projection_betti_asym_mm_per_n"] < 1e-9, m15
    assert "< 1e-12 N*mm" in hip_sec
    assert "1.9e-14" not in hip_sec and "6.0e-13" not in hip_sec and "7.2e-13" not in hip_sec and "1.7e-14" not in hip_sec
    k_right_15 = m15["pad_right_k_printed_dir_min_n_per_mm"]
    da_live_15 = C.small_drum_a_interlayer_metrics(k_brg_abad=k_right_15)
    rr_flat = " ".join(rr_txt.split())
    assert f"{k_right_15:.1f} N/mm" in rr_flat and f"{k_right_15:.1f} N/mm" in d59
    assert f"{da_live_15['unsleeved_abad_clamped_d50_notched_mpa']:.2f} MPa" in rr_flat
    assert f"{da_live_15['unsleeved_abad_clamped_d50_notched_mpa']:.2f} MPa" in d59
    assert "483.2" not in rr_txt and "12.25 MPa" not in rr_txt
    assert "483.2" not in dec_txt and "12.25 MPa" not in dec_txt
    assert "216.9" in rr_txt and "226.9" in rr_txt and "222.1" in rr_txt and "232.1" in rr_txt
    assert "upper" in rr_txt.lower() and "inboard" in rr_txt.lower()
    assert "all three Q6 voxel levels" not in rr_txt and "1.25 mm" not in rr_txt
    # OPUS-R6-3 / NEON-R11-3: honest single-plane elastic-core bracket + chassis_core removed from "Safe to print now".
    assert f"{me20['elastic_pinned_landing_total_with_bare_shaft_mm']:.3f}" in d59
    assert f"{me25['elastic_pinned_landing_total_with_bare_shaft_mm']:.3f}" in d59
    assert f"{me20['elastic_bolt_only_pinned_landing_total_with_bare_shaft_mm']:.3f}" in d59
    assert f"{me25['elastic_bolt_only_pinned_landing_total_with_bare_shaft_mm']:.3f}" in d59
    assert "0.706-0.717" not in dec_txt and "0.858-0.882" not in dec_txt
    assert "0.706-0.717" not in asm_txt and "0.858-0.882" not in asm_txt
    safe_start = asm_txt.index("**Safe to print now**")
    hold_start = asm_txt.index("**Hold**", safe_start)
    safe_slice = asm_txt[safe_start:hold_start]
    assert "chassis_core_front" not in safe_slice and "chassis_core_rear" not in safe_slice
    # CARBON-R6-1 / OPUS-R6-1 / NEON-R6-1 / OPUS-R7-1: exact 2D vector 6801 governing load (1,461.2 N self-consistent
    # 259.6 N landing; 1,057.7 N at x=230 mm; LLU MAX fails at 114.9% C0) + hardened 12 mm ab/ad shaft grade.
    for label, txt in (("decisions.md", dec_txt), ("rope_routing.md", rr_txt), ("bom.csv", bom_txt)):
        assert "903-909" not in txt and "903/909" not in txt, f"stale hypot 6801 load in {label}"
        assert "<= 99.4%" not in txt and "<= 87.4%" not in txt, f"stale hypot 6801 C0 claim in {label}"
        assert "88.6%" not in txt and "<= 77%" not in txt, f"OPUS-R7-1 stale 1,128 N fix ratio in {label}"
        assert "1,461" in txt or "1461" in txt, f"OPUS-R7-1 missing governing 1,461 N 6801 load in {label}"
        assert "1,058" in txt or "1,057.7" in txt, f"OPUS-R7-1 missing self-consistent x=230 mm 1,057.7 N load in {label}"
        assert "159.7%" in txt or "160%" in txt, f"OPUS-R7-1 missing 159.7% SKF C0 disclosure in {label}"
        assert "140.5%" in txt or "141%" in txt, f"OPUS-R7-1 missing 140.5% NSK C0 disclosure in {label}"
        assert "114.9%" in txt or "115%" in txt, f"OPUS-R7-1 missing 114.9% 6801 LLU MAX failure disclosure in {label}"
        assert "soft enough to groove" not in txt.lower(), f"NEON-R6-1 unspecified soft 12 mm shaft in {label}"
        assert "4140 ht" in txt.lower() and ("52100" in txt.lower() or "cf53" in txt.lower()), f"NEON-R6-1 missing hardened 12 mm shaft grade in {label}"
        assert "230.2" in txt or "230" in txt, f"NEON-R6-1 missing 230 MPa 12 mm shaft stress in {label}"
        assert "316.1" in txt or "316" in txt, f"NEON-R6-1 missing 316 MPa 12 mm shaft stress in {label}"
    assert "1,461" in asm_txt or "1461" in asm_txt, "OPUS-R7-1 missing governing 1,461 N in assembly.md"


@pytest.mark.xfail(
    strict=True,
    reason="owner's decision (D54/D59, CARBON-R6-1 / OPUS-R6-1 / OPUS-R7-1; hip blocks, carriers & 6801 bearings HELD): "
           "under the governing D50 self-consistent roll-equilibrium landing (T = 345/0 N -> F_z = 259.6 N, "
           "the same load case that sizes the 12 mm shaft), exact 2D YZ vector addition loads the front 6801 "
           "bearing to 1,057.7 N at gait-neutral x = 230 mm (115.6% SKF / 101.7% NSK C0) and 1,461.2 N at "
           "full forward stride x = 330 mm (159.7% SKF 915 N, s0 = 0.626; 140.5% NSK 1,040 N, s0 = 0.712; "
           "114.9% Enduro 6801 LLU MAX 1,272 N, s0 = 0.871; ~100% 6901-2RS 1,460-1,470 N, s0 ~ 1.00; "
           "non-self-consistent 345/0 + 160 N @ x = 330 mm is 1,127.8 N). Drop-in 6801 LLU MAX does NOT "
           "clear 1,461.2 N; resolve via a third outboard bearing, a wider bearing span, a higher-C0 bearing "
           "(e.g., 6001-2RSH C0 = 2,360 N, twin paired front bearings, or HK1212 needle + axial thrust), "
           "or an explicit owner landing/torque cap (e.g., 160 N -> 212.6 N rope -> 900.6 N <= 915 N).",
)
def test_front_6801_within_branded_c0_under_d50_landing_full_stride_x330():
    """CARBON-R6-1 / OPUS-R6-1 / OPUS-R7-1: Strict owner-decision gate for governing front 6801 C0 (1,461.2 N)."""
    from cad import build_hip as H

    b6801 = H.abad_6801_bearing_loads()
    assert b6801["front_governing_n"] <= P.BEARING_6801_C0_BRANDED_N, b6801
    assert b6801["front_governing_n"] <= P.BEARING_6801_C0_NSK_N, b6801
    assert b6801["front_governing_n"] <= P.BEARING_6801_C0_LLU_MAX_N, b6801
    assert b6801["front_self_consistent_260n_x230_n"] <= P.BEARING_6801_C0_BRANDED_N, b6801


@pytest.mark.xfail(
    strict=True,
    reason="owner's decision (D59, OPUS-R6-3 / NEON-R11-3; chassis_core_front/rear and hip_block_front/rear HELD): "
           "coupled elastic PLA+ chassis_core + PETG hip_block FEA with 12x M4 DIN 125 washer pads only "
           "(zero face-contact credit, single-plane motor_face_x p_n, centroid-matched 693 seat l_n) reaches 0.871 mm (h = 2.0) / 0.891 mm (h = 2.5) > 0.800 mm gate "
           "(vs 0.709-0.721 mm bonded; true preloaded unilateral contact lies in between). Hold printing "
           "chassis_core halves until unilateral-contact verification or core interface stiffening clears.",
)
def test_hip_block_elastic_core_washer_pads_only_within_80pct_running_gap():
    """OPUS-R6-3: Strict owner-decision gate for elastic-core washer-pads-only prying bound vs 0.800 mm."""
    from cad import build_hip as H

    me20 = H.hip_block_elastic_core_fea_metrics(voxel_mm=2.0, interface="bolt_pads")
    assert me20["elastic_bolt_only_pinned_landing_total_with_bare_shaft_mm"] <= 0.80 * P.CAPSTAN_RUNNING_GAP, me20


@pytest.mark.xfail(
    strict=True,
    reason="owner's decision (D59, NEON-R9-1; chassis_core_front/rear and hip_block_front/rear HELD): "
           "unkeyed 4.5 mm M4 clearance holes on the 12x M4 hip-to-core joint see 363-387 N rope-only "
           "(mu_req = 0.60-0.64) and 717-748 N under 259.6 N @ x = 330 mm landing (mu_req = 1.56-1.60 @ 625 N, "
           "37.4-39.5 MPa PLA+ thread bearing >> 0.25 dry polymer friction), AND the unkeyed 6x M4 x 20 central "
           "chassis splice at x = 0 sees 663.0 N (outer-edge z = +55 mm pivot, SF = 0.94) to 708.5 N (lip-centroid "
           "z = +51 mm pivot, SF = 0.88) bottom-bolt tension under 2-leg 259.6 N @ x = 330 mm landing (> 625 N "
           "min preload, separating the lower splice face under 519.2 N unkeyed vertical shear). Resolve in the D59 "
           "redraw by adding positive mechanical shear keys / steel dowel pins on both interfaces and upgrading the "
           "lower x = 0 splice bolts so F_pre_min >= 1.25 * F_splice_2leg.",
)
def test_unkeyed_m4_hip_shear_slip_and_x0_chassis_splice_within_limits():
    """NEON-R9-1: Strict owner-decision gate enforcing unkeyed M4 hip shear-slip (mu_req <= 0.25) AND
    x = 0 2-leg central chassis-splice separation/shear (F_pre_min >= 1.25 * F_splice_2leg & mu_req <= 0.25)."""
    from cad import build_chassis as CH
    from cad import build_hip as H

    mh = H.hip_block_fea_metrics(voxel_mm=2.0)
    sm = CH.chassis_splice_bolt_metrics()
    assert H.hip_bolt_friction_slip_gate_passes(mh, mu_max=0.25), mh
    assert CH.chassis_splice_bolt_gate_passes(sm, mu_max=0.25), sm


def test_chassis_splice_bolt_metrics_and_assembly_doc_honesty():
    """NEON-R9-1, NEON-R9-4 & NEON-R10-2: Verify exact x = 0 central chassis-splice overturning tension/shear
    AND eccentric 1-leg diagonal-trot roll torsion (M_x = 47.4 N*m, V_comb = 200.4 N/bolt, mu_req = 0.74 > 0.25)
    metrics across both pivots (z = +55 mm outer edge & z = +51 mm lip centroid), 1-leg & 2-leg 160/259.6 N at
    x = 230/330 mm, washer polymer bearing over 4.5 mm M4_CLEAR, and ensure docs/assembly.md section 3 never
    cites the hip's 170-225 N tension for the x = 0 splice."""
    from pathlib import Path

    from cad import build_chassis as CH

    sm = CH.chassis_splice_bolt_metrics()
    assert sm["n_bolts"] == 6.0
    assert sm["bolt_group_jp_mm2"] == pytest.approx(16000.0)
    assert sm["foot_roll_arm_y_mm"] == pytest.approx(P.FOOT_CENTRE_Y)
    assert sm["bolt_preload_min_n"] == pytest.approx(625.0)
    assert sm["bolt_preload_max_n"] == pytest.approx(875.0)
    a_wash = math.pi / 4.0 * (P.M4_WASHER_D ** 2 - max(P.M4_WASHER_ID, P.M4_CLEAR) ** 2)
    assert sm["bolt_washer_area_mm2"] == pytest.approx(a_wash, abs=1e-6)
    assert sm["bolt_washer_stress_max_mpa"] == pytest.approx(18.34, abs=0.05)
    assert sm["bolt_washer_stress_max_mpa"] <= P.PETG_WASHER_CREEP_LIMIT_MPA
    assert sm["bot_tension_1leg_260n_x330_outer_n"] == pytest.approx(331.51, abs=0.2)
    assert sm["bot_tension_1leg_260n_x330_lip_n"] == pytest.approx(354.26, abs=0.2)
    assert sm["moment_x_1leg_260n_nmm"] == pytest.approx(259.6 * P.FOOT_CENTRE_Y, abs=1.0)
    assert sm["shear_corner_bolt_1leg_260n_n"] == pytest.approx(200.45, abs=0.2)
    assert sm["mu_req_bot_bolt_1leg_260n_x330_outer_min_preload"] == pytest.approx(0.683, abs=0.01)
    assert sm["mu_req_bot_bolt_1leg_260n_x330_lip_min_preload"] == pytest.approx(0.740, abs=0.01)
    assert sm["mu_req_bot_bolt_1leg_260n_x330_lip_max_preload"] == pytest.approx(0.385, abs=0.01)
    assert sm["shear_corner_bolt_1leg_160n_n"] == pytest.approx(123.54, abs=0.2)
    assert sm["mu_req_bot_bolt_1leg_160n_x330_lip_min_preload"] == pytest.approx(0.304, abs=0.01)
    assert sm["bot_tension_2leg_260n_x230_outer_n"] == pytest.approx(462.10, abs=0.2)
    assert sm["bot_tension_2leg_260n_x330_outer_n"] == pytest.approx(663.01, abs=0.2)
    assert sm["bot_tension_2leg_260n_x330_lip_n"] == pytest.approx(708.51, abs=0.2)
    assert sm["bot_preload_sf_min_2leg_260n_x330_outer"] < 1.0
    assert sm["bot_preload_sf_min_2leg_260n_x330_lip"] < 1.0
    assert sm["shear_total_2leg_260n_n"] == pytest.approx(519.2, abs=0.1)
    assert math.isinf(sm["mu_req_bot_bolt_2leg_260n_x330_outer_min_preload"])
    assert math.isinf(sm["mu_req_bot_bolt_2leg_260n_x330_lip_min_preload"])
    assert sm["mu_req_bot_bolt_2leg_260n_x330_outer_max_preload"] == pytest.approx(0.408, abs=0.01)
    assert sm["mu_req_bot_bolt_2leg_260n_x330_lip_max_preload"] == pytest.approx(0.520, abs=0.01)
    assert CH.chassis_splice_bolt_gate_passes(sm) is False
    # NEON-R10-2 revert-killing gate check: even if 2-leg overturning/shear were mocked to pass, 1-leg roll torsion MUST fail the gate!
    mock_only_1leg = dict(sm)
    mock_only_1leg["bot_tension_2leg_260n_x330_outer_n"] = 300.0
    mock_only_1leg["bot_tension_2leg_260n_x330_lip_n"] = 300.0
    mock_only_1leg["mu_req_global_2leg_260n_min_preload"] = 0.10
    mock_only_1leg["mu_req_bot_bolt_2leg_260n_x330_outer_min_preload"] = 0.10
    mock_only_1leg["mu_req_bot_bolt_2leg_260n_x330_lip_min_preload"] = 0.10
    assert CH.chassis_splice_bolt_gate_passes(mock_only_1leg) is False

    root = Path(__file__).resolve().parent.parent
    asm_txt = (root / "docs" / "assembly.md").read_text()
    dec_txt = (root / "docs" / "decisions.md").read_text()
    sec3 = asm_txt[asm_txt.index("## 3. Chassis core"):asm_txt.index("## 4. Hip blocks")]
    assert "170-225" not in sec3, "docs/assembly.md section 3 must not cite hip tension for x = 0 splice"
    assert "663.0" in sec3 and "708.5" in sec3 and "519.2" in sec3
    assert "47.4" in sec3 and "200.4" in sec3 and "0.68-0.74" in sec3
    assert "47.4" in dec_txt and "200.4" in dec_txt
    assert "shear key" in sec3.lower() or "dowel pin" in sec3.lower()
    assert "17.8 MPa" not in asm_txt and "18.34 MPa" in asm_txt


def test_jackscrew_dual_flank_anti_rotation_cannot_cam_out():
    """Council R3 NEON-R3-5 & Council R4 NEON-R4-3 / CARBON-R4-4: Full-slack hex-head anti-rotation uses a
    monolithic 6-flat 5.70 mm AF hexagonal socket across all 16 pitch-drum ends, both left ab/ad ends, and both
    right ab/ad tensioning ends with straight axial screw insertion, realistic 3D Q6 FEA stress/opening margin at
    T = 0.50 N*m (both nominal e=6.35 and ISO 4017 e_min=6.01), and honest docs/rope_routing.md prose for the
    right ab/ad fixed end and ~5 mm full-slack thread protrusion."""
    from pathlib import Path

    from cad import build_capstan as C
    from cad import build_carrier as K
    from cad import build_hip as H

    # 1. All 8 pitch drums (all 4 corners x A/B -> 16 ends): 6/6 walls intact + straight axial insertion clear.
    for corner in C.CORNERS:
        for joint in C.JOINTS:
            s = C.pitch_drum(corner, joint).val()
            z_sgn = 1.0 if corner[1] == "L" else -1.0
            inside_fn = lambda x, y, z, _s=s: _s.isInside(cq.Vector(x, y, z))
            hx = C.hex_socket_wall_checks(inside_fn, C.pitch_drum_centre_deg(corner, joint),
                                          P.PITCH_DRUM_SECTOR_DEG / 2.0, z_sgn)
            for end, info in hx.items():
                assert info["intact_count"] == 6, (corner, joint, end, info)
                assert info["axial_insert_clear"] is True, (corner, joint, end, info)

    # 2. Ab/ad drums on ALL 4 carriers (FL, FR, BL, BR — both left +1 and right -1): ALL 8 ends retain 6/6 intact
    #    hex-socket walls across the full engaged hex-head axial span + 6/6 intact -s collar walls + unobstructed axial
    #    insertion (NEON-R5-2: root-cause fix eliminates both left Motor B and right Motor A socket cuts).
    for side in (1, -1):
        ab = K.abad_drum(side)
        plane = K.abad_drum_plane(side)
        c_ab, h_ab = P.abad_drum_sector(side)
        inside_ab = lambda x, y, z, _d=ab, _p=plane: _d.isInside(_p.toWorldCoords(cq.Vector(x, y, z)))
        hx_ab = C.hex_socket_wall_checks(inside_ab, c_ab, h_ab, 1.0)
        for end in (1, -1):
            assert hx_ab[end]["intact_count"] == 6, (side, end, hx_ab[end])
            assert hx_ab[end]["collar_intact_count"] == 6, (side, end, hx_ab[end])
            assert hx_ab[end]["axial_insert_clear"] is True, (side, end, hx_ab[end])

    # 3. Exact-volume 3D Wilson Q6 FEA at T = 0.50 N*m (h = 0.5 mm) on BOTH pitch drum AND both left/right
    #    ab/ad fixed ends (NEON-R5-2): proves zero spin-out and safe stress (<< PETG yield) on all 4 carriers.
    fea = C.jackscrew_antirot_fea_metrics(voxel_mm=0.5, torque_nm=0.5)
    for label, fx in [("pitch_fl_a", fea)]:
        assert fx["odd_ray_cols"] == 0.0, (label, fx)
        assert abs(fx["vox_vol_ratio"] - 1.0) <= 0.04, (label, fx)
        assert fx["nominal_printed_af_open_mm"] < 0.20, (label, fx)
        assert fx["nominal_vm_away_max_mpa"] <= 30.0, (label, fx)
        assert fx["emin_eff_af_printed_mean_mm"] < fx["emin_e_mm"] - 0.10, (label, fx)
        assert fx["emin_eff_af_printed_mm"] < fx["emin_e_mm"] - 0.05, (label, fx)
        assert fx["emin_vm_away_max_mpa"] <= 35.0, (label, fx)
    for side in (1, -1):
        ab = K.abad_drum(side)
        plane = K.abad_drum_plane(side)
        c_ab, h_ab = P.abad_drum_sector(side)
        ab_local = cq.Workplane("XY").newObject([ab.transformShape(plane.fG)])
        end_fix = -side
        fx = C.jackscrew_antirot_fea_metrics(ab_local, c_ab, h_ab, end=end_fix, voxel_mm=0.5, torque_nm=0.5)
        assert fx["odd_ray_cols"] == 0.0, (side, end_fix, fx)
        assert abs(fx["vox_vol_ratio"] - 1.0) <= 0.04, (side, end_fix, fx)
        assert fx["nominal_printed_af_open_mm"] < 0.20, (side, end_fix, fx)
        assert fx["nominal_vm_away_max_mpa"] <= 30.0, (side, end_fix, fx)
        assert fx["emin_eff_af_printed_mean_mm"] < fx["emin_e_mm"] - 0.10, (side, end_fix, fx)
        assert fx["emin_eff_af_printed_mm"] < fx["emin_e_mm"] - 0.05, (side, end_fix, fx)
        assert fx["emin_vm_away_max_mpa"] <= 35.0, (side, end_fix, fx)

    # 4. Honest docs/rope_routing.md prose: all 24/24 ends retain 6/6 intact hex-socket walls + ~5 mm (5.1 mm) protrusion.
    lay = C.tensioner_layout()
    nylock_end = P.TENSIONER_BLOCK_L / 2 + P.TENSIONER_WASHER_T + P.TENSIONER_NYLOCK_H
    protrusion_mm = lay["tail"] - nylock_end
    assert 4.8 <= protrusion_mm <= 5.5, protrusion_mm
    rr_txt = " ".join((Path(__file__).resolve().parent.parent / "docs" / "rope_routing.md").read_text().split())
    assert "a thread or two" not in rr_txt
    assert "trims four of the six walls" not in rr_txt
    assert "5.1 mm" in rr_txt and "all four carriers" in rr_txt.lower()


def test_small_drum_b_extended_shaft_bore_bending_and_d56_proof_fixture():
    """Council R3-R5 + Blind Opus R5 (OPUS-R5-4/5) + Deep Formal (M1/M2/M5/m1..m4/m8/m9/m13/I1/I7/I8):
    capstan_small_drum_b carries a full-length 8 mm OD x 5 mm ID seamless 304 SS sleeve in an 8.00 mm H7-reamed
    bonded slip/light-transition bore (zero press-fit hoop splitting) plus a lapped 5 x 3 mm bonded dowel bushing.
    Exact two-body contact Euler-Bernoulli analysis must converge, satisfy non-tautological FE nodal equilibrium,
    sweep all rope groove positions & one-sided/tight set-screw contact at the carrier stiffness floor (400 N/mm),
    gate root & D-flat VM (SF >= 1.25 against >= 850 MPa floor / >= 1.87 against 52100 H&G), check fatigue, and
    keep docs & BOM strictly synced (never claiming annealed drill rod has Sy >= 650 MPa)."""
    from pathlib import Path

    from cad import build_capstan as C
    from cad import build_carrier as K

    assert P.SMALL_DRUM_B_SLEEVE_OD == 8.0 and P.SMALL_DRUM_B_SLEEVE_ID == 5.0
    assert P.SMALL_DRUM_B_SLEEVE_BORE_D == pytest.approx(8.0)  # OPUS-R5-4: 8.00 mm reamed bonded bore (never 7.90 mm press fit)
    assert P.SMALL_DRUM_B_HUB_UPPER_D >= 15.5
    assert P.SMALL_DRUM_B_BOSS_D >= 12.0
    drum_b = C.small_drum(P.SMALL_DRUM_B_HUB_EXT).val()
    assert drum_b.isValid() and len(drum_b.Solids()) == 1
    # Full-length 8.00 mm bonded slip/transition bore open to r = 3.96 mm at z = 2, 15, 24.5, 33 mm.
    for z_p in (2.0, 15.0, 24.5, 33.0):
        assert not drum_b.isInside(cq.Vector(3.96, 0.0, z_p)), f"sleeve bore narrower than 8.00 mm at z={z_p}"
    assert drum_b.isInside(cq.Vector(5.5, 0.0, 33.0)), "small_drum_b missing 12 mm outboard boss around 8 mm sleeve"
    assert drum_b.isInside(cq.Vector(7.5, 0.0, 12.0)), "small_drum_b missing stepped upper hub reinforcement"

    # OPUS-R5-4 Lamé fit check + revert-killing check that old 0.10 mm (2*PRESS_FIT) interference splits the hub!
    fit_ok = C.small_drum_b_sleeve_fit_metrics()
    assert fit_ok["max_hoop_mpa"] <= 10.0 and fit_ok["max_hoop_notched_mpa"] <= 30.0, fit_ok
    assert fit_ok["bond_shear_landing_mpa"] <= 2.0 and fit_ok["bond_sf_at_10mpa_adhesive"] >= 5.0, fit_ok
    fit_bad = C.small_drum_b_sleeve_fit_metrics(2.0 * P.PRESS_FIT)
    assert fit_bad["max_hoop_mpa"] > 50.0 and fit_bad["max_hoop_notched_mpa"] > 150.0, fit_bad

    # Coupled two-body contact beam checks across ALL D56 & in-situ BCs, carrier stiffness floor (400 N/mm) & live (423.6),
    # all three groove stations (24.65 / 27.25 / 29.85 mm), tight + one-sided set-screw-seated contact (M1 / m13),
    # AND BOTH D50 landing states: 345/32.3 N (340.5 N, 2,267 N*mm) and 345/0 N slack-out (345.0 N, 2,501.25 N*mm; CARBON-R6-2).
    expected_engage = P.MOTOR_SHAFT_LEN - P.PITCH_MOTOR_PLATE_T - P.ABAD_DRUM_GAP
    z_mid = C.small_drum_core_mid(P.SMALL_DRUM_B_HUB_EXT)
    grooves = (z_mid - 2.0 * P.ROPE_GROOVE_PITCH, z_mid, z_mid + 2.0 * P.ROPE_GROOVE_PITCH)
    sf_allow = P.MOTOR_SHAFT_SY_MIN_MPA / P.SHAFT_STATIC_SF  # uniform SF >= 1.25 (680.0 MPa @ 850 MPa floor; OPUS-R10-2)
    assert P.MOTOR_SHAFT_SY_MIN_MPA >= 805.0 and P.SHAFT_STATIC_SF == pytest.approx(1.25)
    df_props = C._dflat_section_props(P.SMALL_DRUM_BORE_D, P.MOTOR_SHAFT_FLAT_DEPTH)
    d50_states = (
        (340.5, (345.0 - 32.3) * (P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0)),
        (345.0, 345.0 * (P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0)),
    )
    for f_lnd, t_lnd in d50_states:
        for z_end in (None, 25.0):
            for za in grooves:
                for z0, k_brg in ((0.0, 1e12), (-5.0, P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM), (-5.0, 423.6)):
                    for z0_clamp in (True, False):
                        for gap, osign in ((0.0, 0.0), (0.05, +1.0), (0.05, -1.0)):
                            if not z0_clamp and osign != 0.0:
                                continue
                            r = C.small_drum_b_beam_analysis(
                                f_landing_n=f_lnd, torque_nmm=t_lnd,
                                z0=z0, z0_clamp=z0_clamp, k_brg=k_brg, e_petcf=3500.0,
                                gap_mm=gap, one_sided_sign=osign, sleeved=True, z_shaft_end=z_end, z_anchor=za,
                            )
                            if z_end is None:
                                assert r["z_shaft_end_mm"] == pytest.approx(expected_engage), r
                            assert r["converged"] == 1.0, r  # I7
                            assert r["force_eq_residual_n"] < 1e-4, r  # OPUS-R5-5 / m8
                            assert r["equilibrium_residual_nmm"] < 1e-3, r
                            assert r["e_sleeve_mpa"] == pytest.approx(193000.0), r
                            assert r["e_shaft_mpa"] == pytest.approx(210000.0), r
                            assert r["petcf_notched_mpa"] <= 12.0, (f_lnd, z_end, za, z0, k_brg, z0_clamp, gap, osign, r)
                            assert r["sleeve_nom_mpa"] <= 150.0, r
                            assert r["sleeve_peak_mpa"] <= 190.0, r
                            assert r["shaft_root_vm_mpa"] <= sf_allow, r  # m3
                            # OPUS-R10-2: Uniform SF >= 1.25 shaft allowable (P.MOTOR_SHAFT_SY_MIN_MPA / P.SHAFT_STATIC_SF) across all Drum B cases:
                            assert r["shaft_dflat_vm_mpa"] <= sf_allow, r  # M1
                            assert r["dowel_mpa"] <= 400.0, r
                            # NEON-R5-1 + I1: bare 5 mm shaft carries 100% of M(z=0^-) with exact polygon D-flat modulus.
                            m_z0 = r["m_root_nmm"] - r["v_root_n"] * (0.0 - z0)
                            assert r["shaft_dflat_mpa"] == pytest.approx(abs(m_z0) / df_props["s_min_mm3"], rel=1e-4), r

    # CARBON-R6-2, NEON-R8-2 & NEON-R9-3: Verify exact 345/0 N slack-out D-flat VM reaches ~638.2 MPa at E=3500
    # and ~640.8 MPa at E=5000 (SF = 1.326 @ 850 MPa floor / SF = 1.873 @ 1200 MPa), and physical one-sided slip-fit
    # M3 sleeve peak reaches 189.47 MPa bending / 198.62 MPa VM bonded (216.83 MPa @ E=3500 / 217.84 MPa @ E=5000
    # > 205 MPa annealed 304 yield under unbonded M3 epoxy keep-out).
    r_flr_345_0 = C.small_drum_b_beam_analysis(
        f_landing_n=345.0, torque_nmm=345.0 * (P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0),
        z0=-5.0, z0_clamp=True, k_brg=P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM, e_petcf=3500.0, gap_mm=0.0, z_anchor=grooves[-1],
    )
    r_flr_345_0_5k = C.small_drum_b_beam_analysis(
        f_landing_n=345.0, torque_nmm=345.0 * (P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0),
        z0=-5.0, z0_clamp=True, k_brg=P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM, e_petcf=5000.0, gap_mm=0.0, z_anchor=grooves[-1],
    )
    r_flr_345_0_1s = C.small_drum_b_beam_analysis(
        f_landing_n=345.0, torque_nmm=345.0 * (P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0),
        z0=-5.0, z0_clamp=True, k_brg=P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM, e_petcf=3500.0, gap_mm=0.05, one_sided_sign=1.0, z_anchor=grooves[-1],
    )
    r_flr_345_0_1s_5k = C.small_drum_b_beam_analysis(
        f_landing_n=345.0, torque_nmm=345.0 * (P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0),
        z0=-5.0, z0_clamp=True, k_brg=P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM, e_petcf=5000.0, gap_mm=0.05, one_sided_sign=1.0, z_anchor=grooves[-1],
    )
    assert r_flr_345_0["shaft_dflat_vm_mpa"] == pytest.approx(638.23, abs=0.3), r_flr_345_0
    assert r_flr_345_0_5k["shaft_dflat_vm_mpa"] == pytest.approx(640.82, abs=0.3), r_flr_345_0_5k
    assert r_flr_345_0["shaft_dflat_vm_mpa"] <= sf_allow, r_flr_345_0
    assert r_flr_345_0_5k["shaft_dflat_vm_mpa"] <= sf_allow, r_flr_345_0_5k
    assert r_flr_345_0_1s["sleeve_z2_m3_mpa"] == pytest.approx(189.47, abs=0.2), r_flr_345_0_1s
    assert r_flr_345_0_1s["sleeve_peak_vm_mpa"] == pytest.approx(198.62, abs=0.2), r_flr_345_0_1s
    assert r_flr_345_0_1s["sleeve_z2_m3_unbonded_net_vm_mpa"] == pytest.approx(216.83, abs=0.3), r_flr_345_0_1s
    assert r_flr_345_0_1s_5k["sleeve_z2_m3_unbonded_net_vm_mpa"] == pytest.approx(217.84, abs=0.3), r_flr_345_0_1s_5k
    assert r_flr_345_0_1s["sleeve_z2_m3_unbonded_net_vm_mpa"] > 205.0, r_flr_345_0_1s

    # OPUS-R5-5 / m8 revert-killing equilibrium test: corrupting r_brg by 0.5x MUST violate FE nodal moment balance!
    r_flr = C.small_drum_b_beam_analysis(z0=-5.0, z0_clamp=True, k_brg=P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM, gap_mm=0.0, z_anchor=grooves[-1])
    z_brg_b = P.small_drum_length(P.SMALL_DRUM_B_HUB_EXT) + P.OUTBOARD_BEARING_GAP + P.BEARING_693[2] / 2
    corrupt_res = abs(340.5 * (grooves[-1] + 5.0) - (0.5 * r_flr["r_brg_n"]) * (z_brg_b + 5.0) - r_flr["m_root_nmm"])
    assert corrupt_res > 1000.0, f"equilibrium check failed to detect 0.5x corrupted r_brg: {corrupt_res}"

    # m2 scaled torsion check: pure symmetric preload (torque_nmm=0) must give zero torsion contribution to root VM.
    r_pre = C.small_drum_b_beam_analysis(f_landing_n=127.6, torque_nmm=0.0, z0=-5.0, z0_clamp=True, k_brg=P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM, gap_mm=0.0)
    assert r_pre["shaft_root_vm_mpa"] == pytest.approx(r_pre["shaft_root_mpa"], rel=1e-6), r_pre

    # I8 full-span M3 check: symmetric 0.05 mm clearance case must report non-zero M3 tap bending over [z_ss-1.5, z_ss+1.5].
    r_sym = C.small_drum_b_beam_analysis(z0=-5.0, z0_clamp=True, k_brg=423.6, gap_mm=0.05)
    assert r_sym["sleeve_z2_m3_mpa"] > 1.0, r_sym

    # NEON-R6-4: Sleeve torsional shear VM at cross-hole & M3 tap included in beam solver.
    assert r_flr_345_0["sleeve_tau_nom_mpa"] == pytest.approx(29.36, abs=0.2), r_flr_345_0
    assert r_flr_345_0["sleeve_z2_m3_vm_mpa"] > r_flr_345_0["sleeve_z2_m3_mpa"], r_flr_345_0
    assert r_flr_345_0["sleeve_peak_vm_mpa"] <= 200.0, r_flr_345_0

    # CARBON-R6-2, NEON-R6-4, NEON-R8-2 & CARBON-R8-1 honest fatigue + consistent elastic 693ZZ compliance checks
    # WITH the exact 3.2 mm PET-CF outer clearance bore subtracted across z = 0.4..3.6 mm:
    # One-sided set-screw-seated slip clearance (gap >= 0.005 mm) WITH sleeve working torsion tau = 11.52 MPa (Kt_t = 2.0)
    # gives bonded M3 tap DE-Goodman SF = 1.173 (bending-only 1.204; peak 0.936; zero-gap 1.420; unbonded keep-out 1.072),
    # and Shigley DE-Goodman with working mean torsion t_wrk = 981.65 N*mm gives 52100 H&G elastic-bearing SF = 1.485
    # (rigid 1.160; series 1.772); simultaneously, elastic motor bearings (k_r = 20,000) & series internal-shaft bending
    # (k_r_series = 10,560) push clamped in-situ 693ZZ reaction to 151.4-177.6 N at the 400 N/mm floor and
    # 155.1-181.2 N at live coupled k_b = 423.6 N/mm (> 150 N C0; held under D36 path (a); NEON-R9-4 / OPUS-R9-4).
    k_r_series = C.motor_bearing_series_kr_n_per_mm()
    assert k_r_series == pytest.approx(10559.5, abs=5.0), k_r_series
    fat = C.small_drum_b_fatigue_metrics(k_brg=P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM)
    assert fat["shaft_working_dflat_amp_elastic_mpa"] == pytest.approx(220.70, abs=0.05), fat
    assert fat["sleeve_working_tau_nom_mpa"] == pytest.approx(11.52, abs=0.1), fat
    assert fat["sleeve_m3_working_pos_mpa"] == pytest.approx(90.50, abs=0.2), fat
    assert fat["sleeve_m3_working_neg_mpa"] == pytest.approx(30.97, abs=0.2), fat
    assert fat["sleeve_m3_working_amp_mpa"] == pytest.approx(60.74, abs=0.2), fat
    assert fat["sleeve_m3_working_mean_mpa"] == pytest.approx(29.77, abs=0.2), fat
    assert fat["sleeve_m3_fatigue_sf"] == pytest.approx(1.173, abs=0.01), fat
    assert fat["sleeve_m3_fatigue_sf_unbonded"] == pytest.approx(1.072, abs=0.01), fat
    assert fat["sleeve_m3_fatigue_sf_bending_only"] == pytest.approx(1.204, abs=0.01), fat
    assert fat["sleeve_m3_fatigue_sf_peak"] == pytest.approx(0.936, abs=0.01), fat
    assert fat["sleeve_m3_fatigue_sf_zero_gap"] == pytest.approx(1.420, abs=0.01), fat
    assert fat["shaft_fatigue_sf_52100_elastic"] == pytest.approx(1.485, abs=0.01), fat
    assert fat["shaft_fatigue_sf_52100_series"] == pytest.approx(1.772, abs=0.01), fat
    assert fat["shaft_fatigue_sf_52100_rigid"] == pytest.approx(1.160, abs=0.01), fat
    assert fat["shaft_fatigue_sf_52100_elastic_pure_bending"] == pytest.approx(1.630, abs=0.01), fat
    assert fat["shaft_fatigue_sf_annealed_drill_rod"] < 0.8, fat
    # OPUS-R9-4 / NEON-R9-4: Exact 693ZZ reactions at BOTH k_brg = 400.0 N/mm floor AND live coupled k_b = 423.6 N/mm:
    assert fat["r_693_d50_32_elast20k_n"] == pytest.approx(151.36, abs=0.1), fat
    assert fat["r_693_d50_0_elast20k_1s_n"] == pytest.approx(158.17, abs=0.1), fat
    assert fat["r_693_d50_32_series_n"] == pytest.approx(172.07, abs=0.1), fat
    assert fat["r_693_d50_0_series_1s_n"] == pytest.approx(177.63, abs=0.1), fat
    fat_live = C.small_drum_b_fatigue_metrics(k_brg=423.6)
    assert fat_live["r_693_d50_32_elast20k_n"] == pytest.approx(155.11, abs=0.1), fat_live
    assert fat_live["r_693_d50_0_elast20k_1s_n"] == pytest.approx(161.92, abs=0.1), fat_live
    assert fat_live["r_693_d50_32_series_n"] == pytest.approx(175.61, abs=0.1), fat_live
    assert fat_live["r_693_d50_0_series_1s_n"] == pytest.approx(181.16, abs=0.1), fat_live
    # Confirm gap sensitivity holds identically down to 0.005 mm (10 um diametral slip clearance):
    fat_5um = C.small_drum_b_fatigue_metrics(k_brg=P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM, gap_mm=0.005)
    assert fat_5um["sleeve_m3_fatigue_sf"] == pytest.approx(fat["sleeve_m3_fatigue_sf"], abs=1e-3), fat_5um

    # NEON-R6-3 / OPUS-R7-2 / NEON-R11-1 / OPUS-R11-2: All 8 capstan_small_drum_a drums now carry the bonded 17.5 mm 8x5 mm 304 SS sleeve + 6.5 mm 5x3 mm
    # bushing + 12.0 mm boss (Solids=1, Shells=1, >= 0.45 mm clear of carriers & hip blocks), cutting PET-CF notched
    # interlayer sigma_zz from 13.18-23.90 MPa (elast20k/D56/pinned unsleeved failure!) down to <= 4.5 MPa (<= 12.0 MPa gate)!
    from cad import build_hip as H

    drum_a = C.small_drum(0.0).val()
    assert drum_a.isValid() and len(drum_a.Solids()) == 1 and len(drum_a.Shells()) == 1
    for z_p in (2.0, C.small_drum_core_mid(0.0), 16.0):
        assert not drum_a.isInside(cq.Vector(3.96, 0.0, z_p)), f"small_drum_a sleeve bore narrower than 8.00 mm at z={z_p}"
    assert drum_a.isInside(cq.Vector(5.5, 0.0, 16.0)), "small_drum_a missing 12 mm outboard boss around 8 mm sleeve"
    fit_a = C.small_drum_sleeve_fit_metrics(hub_ext=0.0)
    assert fit_a["max_hoop_mpa"] <= 10.0 and fit_a["bond_shear_landing_mpa"] <= 2.0 and fit_a["bond_sf_at_10mpa_adhesive"] >= 5.0, fit_a
    # Exact 3D B-Rep clearances of full sleeved capstan_small_drum_a inside carrier_fl and hip_block_front:
    st_a = K.pitch_stations("A")
    cax, caz = K.pitch_xz(P.CAPSTAN_CENTRE_DIST, st_a["clock"])
    car_fl = K.carrier_front(1).val()
    placed_a_car = drum_a.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), -90.0).translate(cq.Vector(cax, st_a["y_sd0"], caz))
    assert placed_a_car.intersect(car_fl).Volume() < K.TOL_MM3 and placed_a_car.distance(car_fl) >= 0.45
    hip_f = H.hip_block_front().val()
    for side in H.SIDES:
        v_h = H.drive_stations(side)
        rot_a = drum_a.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), 90.0 if (-v_h["facing"] > 0) else -90.0)
        placed_a_hip = rot_a.translate(cq.Vector(v_h["motor_end"], v_h["motor_y"], v_h["motor_z"]))
        assert placed_a_hip.intersect(hip_f).Volume() < H.TOL_MM3 and placed_a_hip.distance(hip_f) >= 0.45

    assert P.ABAD_693_STIFFNESS_FLOOR_N_PER_MM == pytest.approx(450.0)
    da_m = C.small_drum_a_interlayer_metrics()
    # Revert-killing proof at sourced ABAD_693_STIFFNESS_FLOOR_N_PER_MM (450.0 N/mm) & live h=1.5 Right (482.6 N/mm):
    # un-sleeved Drum A fails > 12 MPa across elast20k (13.18 / 13.78), D56 (16.89), & pinned (23.90), while clamped is 11.63 / 12.24 MPa!
    assert da_m["unsleeved_abad_clamped_d50_notched_mpa"] == pytest.approx(11.63, abs=0.05), da_m
    assert da_m["unsleeved_abad_elast20k_d50_notched_mpa"] > 13.0, da_m
    assert da_m["unsleeved_d56_clamped_d50_notched_mpa"] > 16.5, da_m
    assert da_m["unsleeved_insitu_pinned_d50_notched_mpa"] > 23.0, da_m
    da_live = C.small_drum_a_interlayer_metrics(k_brg_abad=482.6)
    assert da_live["unsleeved_abad_clamped_d50_notched_mpa"] == pytest.approx(12.24, abs=0.05), da_live
    assert da_live["unsleeved_abad_elast20k_d50_notched_mpa"] == pytest.approx(13.78, abs=0.05), da_live
    # Live sleeved Drum A clears <= 12.0 MPa (<= 4.5 MPa at E=3500; <= 5.45 MPa at E=5000, live 5.390 MPa!) across EVERY working & D50 BC!
    assert da_m["sleeved_working_max_notched_mpa"] <= 3.0, da_m
    assert da_m["sleeved_d50_max_notched_mpa"] <= 12.0 and da_m["sleeved_d50_max_notched_mpa"] <= 4.5, da_m
    assert da_m["sleeved_d50_max_notched_mpa_e5000"] == pytest.approx(5.39, abs=0.02), da_m
    assert da_m["sleeved_d50_max_notched_mpa_e5000"] <= 5.45, da_m
    assert da_m["sleeved_d50_max_sleeve_vm_mpa"] <= 190.0, da_m
    assert da_m["sleeved_d50_max_sleeve_vm_mpa_e5000"] <= 190.0, da_m
    assert da_m["sleeved_d50_max_shaft_dflat_vm_mpa"] <= sf_allow, da_m
    assert da_m["sleeved_d50_max_shaft_dflat_vm_mpa_e5000"] <= sf_allow, da_m
    assert da_m["all_converged_and_equilibrated"] == 1.0, da_m

    # I3 Drum A beam convergence & equilibrium check.
    for cl in (True, False):
        r_a = C.small_drum_a_beam_analysis(z0_clamp=cl, gap_mm=0.0 if cl else 0.05)
        assert r_a["converged"] == 1.0 and r_a["force_eq_residual_n"] < 1e-4 and r_a["equilibrium_residual_nmm"] < 1e-3, (cl, r_a)
        assert r_a["petcf_notched_mpa"] <= 12.0, (cl, r_a)

    # NEON-R5-1 honesty guard & live doc parity (m1): bare 5 mm shaft D-flat exceeds 500 MPa VM (never < 72 MPa).
    r_live = C.small_drum_b_beam_analysis(z0=-5.0, z0_clamp=True, k_brg=423.6, e_petcf=3500.0, gap_mm=0.0, z_anchor=z_mid)
    assert r_live["shaft_dflat_mpa"] > 500.0 and r_live["shaft_dflat_vm_mpa"] > 550.0, r_live
    assert r_flr["shaft_dflat_vm_mpa"] > r_live["shaft_dflat_vm_mpa"], (r_flr, r_live)

    # Revert-killing proof: removing the 8x5 steel sleeve MUST fail <= 12 MPa (> 20 MPa), proving no fictitious z=25 pin!
    for z0_clamp in (True, False):
        r_uns = C.small_drum_b_beam_analysis(z0=0.0, z0_clamp=z0_clamp, k_brg=1e12, e_petcf=3500.0, gap_mm=0.05, sleeved=False)
        assert r_uns["converged"] == 1.0 and r_uns["z_shaft_end_mm"] == pytest.approx(expected_engage), r_uns
        assert r_uns["equilibrium_residual_nmm"] < 1e-3, r_uns
        assert r_uns["petcf_notched_mpa"] > 20.0, f"unsleeved solver too optimistic (fictitious pin?): {r_uns}"

    # NEON-R8-2: small_drum_b_bending_stress_mpa() now includes E_petcf=5000 pinned & 345/0 N (true peak 7.092 MPa <= 12 MPa):
    sig_nom, sig_notched = C.small_drum_b_bending_stress_mpa()
    assert sig_nom <= 6.0 and 7.05 <= sig_notched <= 12.0, (sig_nom, sig_notched)

    # Confirm 12 mm outboard boss clears carrier_fl cleanly.
    st_b = K.pitch_stations("B")
    cx, cz = K.pitch_xz(P.CAPSTAN_CENTRE_DIST, st_b["clock"])
    car_fl = K.carrier_front(1).val()
    boss_env = cq.Solid.makeCylinder(
        P.SMALL_DRUM_B_BOSS_D / 2.0, P.SMALL_DRUM_BOSS_L,
        cq.Vector(cx, st_b["y_sd0"] + P.small_drum_length(P.SMALL_DRUM_B_HUB_EXT) - P.SMALL_DRUM_BOSS_L, cz),
        cq.Vector(0, 1, 0),
    )
    assert boss_env.distance(car_fl) >= 0.45, f"12 mm boss crowds carrier_fl: {boss_env.distance(car_fl):.3f} mm"

    # Docs parity (M5 / m1 / m8 / m9 / OPUS-R5-2 / OPUS-R5-4 / CARBON-R5-3):
    root = Path(__file__).resolve().parent.parent
    rr_txt = " ".join((root / "docs" / "rope_routing.md").read_text().split())
    asm_txt = " ".join((root / "docs" / "assembly.md").read_text().split())
    dec_txt = (root / "docs" / "decisions.md").read_text()
    d56 = dec_txt[dec_txt.index("## D56."):dec_txt.index("## D57.")]
    d59 = dec_txt[dec_txt.index("## D59."):]
    d36 = dec_txt[dec_txt.index("## D36."):dec_txt.index("## D37.")]
    assert "from 6 mm past the set screw's hole to its end" not in rr_txt
    assert "8 mm OD x 5 mm ID" in rr_txt and "693" in rr_txt and "38.0 mm" in rr_txt
    assert "bearing span" in rr_txt and "7.0 mm" in rr_txt
    assert "whose 22 mm\nhub is held in soft vice jaws" not in d56 and "amended by D59" in d56
    assert "< 72 MPa" not in d59 and "< 1e-6 N*mm" not in d59
    # M5: NEVER claim annealed silver steel / O1 / 4140 drill rod has Sy >= 650 MPa!
    for label, txt in (("D36", d36), ("D59", d59), ("rope_routing", rr_txt), ("assembly", asm_txt)):
        low = txt.lower()
        assert "e.g. silver steel / o1 / 4140" not in low, f"M5 regression in {label}"
        assert "52100" in low and ("4140 ht" in low or "17-4ph" in low), f"M5 missing hardened shaft spec in {label}"
    # m1 & CARBON-R6-2 live solver-to-doc parity:
    assert f"{r_live['shaft_dflat_mpa']:.1f} MPa" in d59 and f"{r_live['shaft_dflat_vm_mpa']:.1f} MPa" in d59
    assert f"{r_flr['shaft_dflat_mpa']:.1f} MPa" in d59 and f"{r_flr['shaft_dflat_vm_mpa']:.1f} MPa" in d59
    assert f"{r_flr['shaft_root_vm_mpa']:.1f} MPa" in d59
    assert f"{r_flr_345_0['shaft_dflat_vm_mpa']:.1f} MPa" in d59
    assert f"{r_flr['shaft_dflat_mpa']:.1f} MPa" in rr_txt and f"{r_flr['shaft_dflat_vm_mpa']:.1f} MPa" in rr_txt
    assert "SF = 1.52" not in d59 and "SF = 1.52" not in rr_txt
    assert "SF = 1.64" not in d59 and "SF = 1.64" not in rr_txt and "1.64 elastic-bearing fatigue" not in d36
    assert "1.17" in d59 and "1.48" in d59 and "1.17" in rr_txt and "1.48" in rr_txt and "1.48" in d36
    assert "151.4-177.6 N" in d59 and "155.1-181.2 N" in d59
    assert "151.4-177.6 N" in rr_txt and "155.1-181.2 N" in rr_txt
    assert "151.7-177.7" not in rr_txt and "151.7-177.7" not in d59 and "177.5 N" not in d59 and "177.5 N" not in rr_txt
    assert "220.7 MPa" in d59 and "220.8 MPa" not in d59
    # NEON-R14-2 / CARBON-R14-4 / OPUS-R14-1: synced live h=1.5 Right 482.6 N/mm & 12.24 MPa in rope_routing.md:
    assert "482.6 N/mm" in rr_txt and "12.24 MPa" in rr_txt
    assert "483.2" not in rr_txt and "12.25 MPa" not in rr_txt
    assert "640.8 MPa" in d59 and "640.8 MPa" in rr_txt
    assert "217.8 MPa" in d59 and "217.8 MPa" in rr_txt
    # m9 scoped sleeve share & OPUS-R5-2 post-landing small-drum inspection:
    assert "0% at the hub mouth" in rr_txt and "0% at the hub mouth" in d59
    assert "turn all 12 small drums by hand" in rr_txt.lower()
    # CARBON-R5-3, OPUS-R5-4 & OPUS-R8-2 machining + bonded H7 ream sequence (plastic-rated epoxy ONLY for PET-CF):
    assert "deburr the steel edges smooth with a 2 mm drill" not in asm_txt
    assert "2.5 mm" in asm_txt and "before" in asm_txt.lower() and "5.0 mm" in asm_txt
    assert "8.0 mm h7" in asm_txt.lower() and "plastic-rated structural 2-part epoxy" in asm_txt.lower()
    assert "abrasive cord" in asm_txt.lower() or "needle file" in asm_txt.lower()
    assert "2.5 mm" in rr_txt and "ream" in rr_txt.lower()


@pytest.mark.xfail(
    strict=True,
    reason="owner's decision (D36/D59, OPUS-R5-2, Deep Formal M3/m11, CARBON-R6-2, NEON-R6-4, NEON-R8-2/3, CARBON-R8-1; held for D36 path (b) redraw): "
           "by static equilibrium (M_root + 43*R_693 = 10,981 N*mm), cantilevered D36 path (a) small drums "
           "statically overload EITHER the motor internal 685ZZ/695ZZ front bearing (547-814 N Drum B, 630-707 N "
           "Drum A > 281/430 N C0) OR elastic-motor-bearing / series-shaft / pinned / symmetric-gap 693ZZ "
           "(151.4-177.6 N at 400 N/mm floor / 155.1-181.2 N at live k_b clamped elastic/series, 194-280 N pinned/symmetric > 150 N C0) under D50 landing "
           "(including 345/0 N slack-out), load the M3 set-screw pin to 1.0-3.3 kN (> 0.6-1.0 kN holding power), "
           "push unbonded M3 keep-out annealed 304 SS VM to 216.8-217.8 MPa (> 205 MPa yield), and under physical one-sided "
           "slip-fit seating (gap >= 0.005 mm) + working mean torsion t_wrk fall below 1.5 fatigue SF "
           "(304 SS M3 tap DE-Goodman SF = 1.17 bonded / 1.07 unbonded, 52100 shaft DE-Goodman SF = 1.48). Resolved by D36 path (b).",
)
def test_small_drum_bearings_and_set_screw_pin_within_static_c0_under_d50_landing():
    """OPUS-R5-2, Deep Formal M3/m11, CARBON-R6-2 & NEON-R6-4: Verify 693ZZ (incl. consistent elastic motor bearing
    k_r = 20,000, series internal shaft bending k_r_series = 10,560, and symmetric 0.05 mm gap at 345/0 N), motor
    internal 685ZZ/695ZZ bearings, and M3 set-screw pin under D36 path (a)."""
    from cad import build_capstan as C

    z_outer_b = C.small_drum_core_mid(P.SMALL_DRUM_B_HUB_EXT) + 2.0 * P.ROPE_GROOVE_PITCH
    t_345_0 = 345.0 * (P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0)
    k_r_series = C.motor_bearing_series_kr_n_per_mm()
    b_cl = C.small_drum_b_beam_analysis(f_landing_n=345.0, torque_nmm=t_345_0, z0=-5.0, z0_clamp=True, k_brg=P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM, gap_mm=0.0, z_anchor=z_outer_b)
    b_el20 = C.small_drum_b_beam_analysis(f_landing_n=345.0, torque_nmm=t_345_0, z0=-5.0, z0_clamp=True, k_brg=P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM, gap_mm=0.0, z_anchor=z_outer_b, k_r_motor_n_per_mm=20000.0)
    b_ser = C.small_drum_b_beam_analysis(f_landing_n=345.0, torque_nmm=t_345_0, z0=-5.0, z0_clamp=True, k_brg=P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM, gap_mm=0.0, z_anchor=z_outer_b, k_r_motor_n_per_mm=k_r_series)
    b_sym = C.small_drum_b_beam_analysis(f_landing_n=345.0, torque_nmm=t_345_0, z0=-5.0, z0_clamp=True, k_brg=P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM, gap_mm=0.05, one_sided_sign=0.0, z_anchor=z_outer_b)
    b_pn = C.small_drum_b_beam_analysis(f_landing_n=345.0, torque_nmm=t_345_0, z0=-5.0, z0_clamp=False, k_brg=P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM, gap_mm=0.05, z_anchor=z_outer_b)
    a_cl = C.small_drum_a_beam_analysis(f_landing_n=345.0, torque_nmm=t_345_0, z0_clamp=True, gap_mm=0.0)
    a_pn = C.small_drum_a_beam_analysis(f_landing_n=345.0, torque_nmm=t_345_0, z0_clamp=False, gap_mm=0.05)
    for r in (b_cl, b_el20, b_ser, b_sym, b_pn, a_cl, a_pn):
        assert abs(r["r_brg_n"]) <= P.BEARING_693_C0_N, r
        assert r["motor_brg_front_n"] <= P.BEARING_695_C0_N, r
        assert abs(r["pin_force_n"]) <= 500.0, r


@pytest.mark.xfail(
    strict=True,
    reason="owner's decision (D36/D59, CARBON-R6-2, NEON-R6-4, NEON-R8-2, CARBON-R8-1; held for D36 path (b) redraw): "
           "physical one-sided set-screw slip clearance (gap >= 0.005 mm) + working sleeve torsion (tau = 11.52 MPa) "
           "across the 3.2 mm PET-CF cleared M3 tap lowers 304 SS M3 tap DE-Goodman fatigue SF to 1.173 bonded "
           "(1.072 unbonded keep-out; < 1.5), and Shigley DE-Goodman with working mean torsion t_wrk = 981.65 N*mm "
           "lowers 52100 shaft elastic-bearing SF to 1.485 (< 1.5).",
)
def test_small_drum_b_path_a_working_fatigue_sf_reaches_1_5():
    """CARBON-R6-2: Strict owner-decision gate for D36 path (a) working fatigue SF >= 1.5."""
    from cad import build_capstan as C

    fat = C.small_drum_b_fatigue_metrics(k_brg=P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM)
    assert fat["sleeve_m3_fatigue_sf"] >= 1.5, fat
    assert fat["shaft_fatigue_sf_52100_elastic"] >= 1.5, fat


def test_carrier_clears_hip_end_plate_and_m4_fasteners_all_four_legs():
    """Council R4 NEON-R4-1 & CARBON-R4-1 (CRITICAL), R5 NEON-R5-5: Across dense 1-deg ab/ad sweep [-30, +30] deg
    on ALL 4 legs (FL, FR, BL, BR), every carrier must clear its hip block by >= 0.50 mm (and >= 0.90 mm at the
    upper end plate z >= 0, eliminating coplanar 0.000 mm rubbing) AND clear all 12 M4 hip-block socket heads +
    DIN 125 washers (4x M4 x 25 end-plate + 8x M4 x 20 saddle) by >= 1.50 mm."""
    from cad import build_carrier as K
    from cad import build_hip as H

    built = K.parts()
    hip_f = H.hip_block_front().val()
    hip_r = H.hip_block_rear().val()
    m4_f = [m for _, m in K.hip_m4_fastener_envelopes()]
    m4_r = [m.mirror("YZ") for m in m4_f]
    plate_upper_f = cq.Solid.makeBox(8.0, 220.0, 60.0, cq.Vector(P.HIP_BLOCK_X0, -110.0, 0.0))
    plate_upper_r = plate_upper_f.mirror("YZ")

    # Dense 1-deg sweep on FL/FR/BL/BR around their own hip axes:
    for name, side, is_front in (("carrier_fl", 1, True), ("carrier_fr", -1, True),
                                 ("carrier_bl", 1, False), ("carrier_br", -1, False)):
        sol = built[name].val()
        hip = hip_f if is_front else hip_r
        m4s = m4_f if is_front else m4_r
        pl_up = plate_upper_f if is_front else plate_upper_r
        ya, za = H.axis_yz(side)
        p0, p1 = cq.Vector(0, ya, za), cq.Vector(1, ya, za)
        min_hip, min_up, min_m4 = math.inf, math.inf, math.inf
        for deg in range(-int(P.ABAD_RANGE_DEG), int(P.ABAD_RANGE_DEG) + 1):
            sw = sol.rotate(p0, p1, float(deg))
            min_hip = min(min_hip, sw.distance(hip))
            min_up = min(min_up, sw.distance(pl_up))
            for m in m4s:
                min_m4 = min(min_m4, sw.distance(m))
        assert min_hip >= 0.50 - 1e-4, f"{name} hip clearance {min_hip:.3f} < 0.50 mm"
        assert min_up >= 0.90 - 1e-4, f"{name} upper hip end-plate rubbing {min_up:.3f} < 0.90 mm"
        assert min_m4 >= 1.50 - 1e-4, f"{name} M4 fastener clearance {min_m4:.3f} < 1.50 mm"


def test_hip_block_straight_axial_m3_hex_key_corridors_all_8_bolts():
    """Council R4 NEON-R4-2 & R5 CARBON-R5-4: Check ALL 8 ab/ad M3 corridors on hip_block_front/rear AND full
    assembled {hip_block + chassis_core} pairs:
    - All 8 straight 6.0 mm dia corridors clear hip_block_front/rear (0.00 mm3),
    - All 4 Left (side=+1) straight corridors clear BOTH hip_block AND chassis_core (0.00 mm3),
    - Pre-core Right (side=-1) motor mounting leaves all 12 M4 hip-block bolts + insertion corridors >= 30 mm clear,
    - Inter-plate axial room is exact 30.50 mm (23.50 mm between stiffening rings), fitting a 20 mm short-arm 2.5 mm
      hex L-key into all 4 Right M3 bolts without hitting hip_block, chassis_core, or Left motor,
    - docs/assembly.md states 30.5 mm / 23.5 mm (never stale 34.5 mm)."""
    from pathlib import Path

    from cad import build_chassis as CH
    from cad import build_hip as H

    front = H.hip_block_front().val()
    rear = H.hip_block_rear().val()
    core_f = CH.core_half(front=True).val()
    core_r = CH.core_half(front=False).val()
    st = {s: H.drive_stations(s) for s in H.SIDES}
    r_bc = P.MOTOR_BOLT_CIRCLE / 2
    r_corridor = P.M3_HEAD_D / 2 + 0.25  # 3.0 mm -> 6.0 mm dia corridor

    for tag, solid, core_sol, x_sign in (("front", front, core_f, 1.0), ("rear", rear, core_r, -1.0)):
        m_left = H.abad_motor(1) if x_sign > 0 else H.abad_motor(1).mirror("YZ")
        m_right = H.abad_motor(-1) if x_sign > 0 else H.abad_motor(-1).mirror("YZ")
        for side, v in st.items():
            ym, zm, sf, df = v["motor_y"], v["motor_z"], v["facing"], v["plate_inner_x"]
            for i in range(P.MOTOR_BOLT_COUNT):
                a = 2 * math.pi * i / P.MOTOR_BOLT_COUNT + math.pi / 4
                by, bz = ym + r_bc * math.cos(a), zm + r_bc * math.sin(a)
                x_a = x_sign * (df - sf * 0.1)
                x_b = x_sign * (df - sf * 100.0)
                cyl = H._xcyl(min(x_a, x_b), max(x_a, x_b), by, bz, r_corridor)
                hit_vol = solid.intersect(cyl).Volume()
                assert hit_vol < H.TOL_MM3, (
                    f"{tag} hip block side={side} bolt {i} axial M3 corridor obstructed ({hit_vol:.2f} mm3)"
                )
                if side > 0:
                    core_hit = core_sol.intersect(cyl).Volume()
                    assert core_hit < H.TOL_MM3, (
                        f"{tag} assembled core obstructs Left M3 bolt {i} straight corridor ({core_hit:.2f} mm3)"
                    )
                else:
                    # 20 mm short-arm 2.5 mm hex L-key inside the 30.50 mm inter-plate gap clears hip, core, and Left motor.
                    x_lk = x_sign * (df - sf * 20.0)
                    lkey = H._xcyl(min(x_a, x_lk), max(x_a, x_lk), by, bz, r_corridor)
                    assert solid.intersect(lkey).Volume() < H.TOL_MM3
                    assert core_sol.intersect(lkey).Volume() < H.TOL_MM3
                    assert m_left.intersect(lkey).Volume() < H.TOL_MM3
        # Pre-core Right motor mounting leaves all 4 end-plate M4 bolt/key insertion corridors >= 30 mm clear.
        for sy in (-1, 1):
            for sz in (-1, 1):
                xa = x_sign * (P.HIP_BLOCK_X0 + P.HIP_BLOCK_PLATE_T + 0.1)
                xb = x_sign * (P.HIP_BLOCK_X0 + P.HIP_BLOCK_PLATE_T + 35.0)
                bolt_cor = H._xcyl(min(xa, xb), max(xa, xb), sy * P.HIP_BLOCK_BOLT_Y, sz * P.HIP_BLOCK_BOLT_Z, P.M4_HEAD_D / 2 + 0.25)
                assert bolt_cor.distance(m_right) >= 30.0

    # Exact inter-plate room: 30.50 mm plate-to-plate, 23.50 mm between stiffening rings.
    gap_plates = min(st[-1]["plate"]) - max(st[1]["plate"])
    gap_rings = gap_plates - 2.0 * P.ABAD_PLATE_RING_T
    assert gap_plates == pytest.approx(30.50, abs=1e-3), gap_plates
    assert gap_rings == pytest.approx(23.50, abs=1e-3), gap_rings
    asm_txt = " ".join((Path(__file__).resolve().parent.parent / "docs" / "assembly.md").read_text().split())
    assert "34.5 mm" not in asm_txt
    assert "30.5 mm" in asm_txt and "23.5 mm" in asm_txt


def test_carrier_6801_inner_ring_positive_axial_retention():
    """Council R5 CARBON-R5-2 & Deep Formal m5/m6:
    1. All 4 carriers carry a monolithic 13.7 mm OD x 0.5 mm axial inner-ring standoff boss
       (inside SKF 61801-2RS1 shaft abutment da = 13.6-13.8 mm, strictly clearing seal lip land d2 ~ 14.1 mm)
       contacting only the front 6801-2RS1 inner ring at x = +/-176.0 mm.
    2. Aft ab/ad shaft extension (ABAD_SHAFT_X0 = 110.0 mm -> 102/112 mm shafts) carries a 12 x 13.7 x 0.5 mm
       inner-ring thrust washer and DIN 6799-9 E-clip (9.0 mm groove x 1.15 mm wide, 2.35 >= 2.0 mm aft end land)
       with verified B-Rep clearance to hip blocks, chassis cores, seals, and swept carriers."""
    from pathlib import Path

    from cad import build_carrier as K
    from cad import build_chassis as CH
    from cad import build_hip as H

    assert 13.6 <= P.CARRIER_6801_STEP_D <= 13.8
    assert P.BEARING_6801_INNER_LAND_D == pytest.approx(13.8)
    assert P.CARRIER_6801_STEP_L == pytest.approx(P.CARRIER_X0 - (P.HIP_BLOCK_X0 + P.ABAD_BOSS_L))
    assert P.CARRIER_6801_STEP_L == pytest.approx(0.5)
    # m6 DIN 6799-9 aft groove land & inner-ring thrust washer bounds:
    assert P.ABAD_ECLIP_GROOVE_D == pytest.approx(9.0) and P.ABAD_ECLIP_GROOVE_W == pytest.approx(1.15)
    assert P.ABAD_AFT_WASHER_OD <= P.BEARING_6801_INNER_LAND_D
    aft_land = P.ABAD_BOSS_X0 - P.ABAD_SHAFT_X0 - P.ABAD_AFT_WASHER_T - P.ABAD_ECLIP_GROOVE_W
    assert aft_land >= P.ABAD_ECLIP_LAND_MIN - 1e-9, aft_land

    built = K.parts()
    hip_f = H.hip_block_front().val()
    hip_r = H.hip_block_rear().val()
    core_f = CH.core_half(front=True).val()
    core_r = CH.core_half(front=False).val()
    x_brg_face = P.HIP_BLOCK_X0 + P.ABAD_BOSS_L  # 176.0 mm
    x_aft_face = P.ABAD_BOSS_X0                  # 114.0 mm
    r_seal_lip = 14.1 / 2.0                      # SKF 61801-2RS1 seal lip land d2 ~ 14.1 mm
    for name, side, x_sgn in (("carrier_fl", 1, 1.0), ("carrier_fr", -1, 1.0),
                              ("carrier_bl", 1, -1.0), ("carrier_br", -1, -1.0)):
        sol = built[name].val()
        ya, za = H.axis_yz(side)
        hip = hip_f if x_sgn > 0 else hip_r
        core = core_f if x_sgn > 0 else core_r
        assert len(sol.Solids()) == 1 and len(sol.Shells()) == 1, name
        # Solid step present on the 6801 inner-ring land (r = 6.5 mm) at x = +/-176.25 mm.
        assert sol.isInside(cq.Vector(x_sgn * (x_brg_face + 0.25), ya + 6.5, za)), f"{name} missing 6801 inner-ring step"
        assert sol.isInside(cq.Vector(x_sgn * (x_brg_face + 0.25), ya, za + 6.5)), f"{name} missing 6801 inner-ring step"
        # Zero material outside r = 6.95 mm between x = 176.0 and 176.45 mm (clears da_max 13.8 and seal lip 14.1 mm).
        for r_chk in (6.95, r_seal_lip, 8.5, 10.5, 14.0):
            assert not sol.isInside(cq.Vector(x_sgn * (x_brg_face + 0.25), ya + r_chk, za)), (name, r_chk)
        # Exact B-Rep clearance to stationary 6801-2RS1 seal & outer ring (r in [7.05, 10.5], x in [171, 176]) >= 0.20 mm.
        x0_b, x1_b = sorted((x_sgn * (x_brg_face - P.BEARING_6801[2]), x_sgn * x_brg_face))
        seal_outer = H._xcyl(x0_b, x1_b, ya, za, P.BEARING_6801[1] / 2.0).cut(
            H._xcyl(x0_b - 1.0, x1_b + 1.0, ya, za, r_seal_lip)
        )
        assert sol.intersect(seal_outer).Volume() < K.TOL_MM3, name
        assert sol.distance(seal_outer) >= 0.20 - 1e-4, (name, sol.distance(seal_outer))
        assert sol.distance(hip) >= 0.50 - 1e-4, (name, sol.distance(hip))

        # m6 B-Rep clearance for aft shaft extension, 12 x 13.7 x 0.5 mm thrust washer, and DIN 6799-9 E-clip:
        w0, w1 = sorted((x_sgn * (x_aft_face - P.ABAD_AFT_WASHER_T), x_sgn * (x_aft_face - 0.01)))
        c0, c1 = sorted((x_sgn * (x_aft_face - P.ABAD_AFT_WASHER_T - P.ABAD_ECLIP_GROOVE_W),
                         x_sgn * (x_aft_face - P.ABAD_AFT_WASHER_T - 0.05)))
        sh0, sh1 = sorted((x_sgn * P.ABAD_SHAFT_X0, x_sgn * (x_aft_face - 0.01)))
        aft_washer = H._xcyl(w0, w1, ya, za, P.ABAD_AFT_WASHER_OD / 2.0)
        aft_eclip = H._xcyl(c0, c1, ya, za, P.ABAD_ECLIP_OD / 2.0)
        aft_shaft = H._xcyl(sh0, sh1, ya, za, P.ABAD_SHAFT_D / 2.0)
        x0_a, x1_a = sorted((x_sgn * x_aft_face, x_sgn * (x_aft_face + P.BEARING_6801[2])))
        aft_seal = H._xcyl(x0_a, x1_a, ya, za, P.BEARING_6801[1] / 2.0).cut(
            H._xcyl(x0_a - 1.0, x1_a + 1.0, ya, za, r_seal_lip)
        )
        assert aft_washer.distance(aft_seal) >= 0.20 - 1e-4, (name, aft_washer.distance(aft_seal))
        assert aft_eclip.distance(aft_seal) >= 0.50 - 1e-4, (name, aft_eclip.distance(aft_seal))
        assert aft_eclip.distance(hip) >= 1.0, (name, aft_eclip.distance(hip))
        assert aft_eclip.distance(core) >= 25.0 and aft_shaft.distance(core) >= 25.0, name
        assert aft_eclip.distance(sol) >= 50.0, name

    root = Path(__file__).resolve().parent.parent
    asm_txt = " ".join((root / "docs" / "assembly.md").read_text().split()).lower()
    dec_txt = " ".join((root / "docs" / "decisions.md").read_text().split()).lower()
    assert "feeler gauge" not in asm_txt and "feeler gauge" not in dec_txt
    assert "13.7 mm" in asm_txt and "13.7 mm" in dec_txt and "inner-ring" in asm_txt
    assert "14.0 mm" not in asm_txt and "d1 = 14.4" not in asm_txt and "d1 = 14.4" not in dec_txt
    assert "din 6799-9" in asm_txt and "din 6799-9" in dec_txt


def test_r5_stale_checks_constants_doc_counts_and_mjcf_hip_box():
    """Council R5 NEON-R5-5 + Blind Opus R5 OPUS-R5-7(e) + Deep Formal m7/m10:
    Eliminate stale ABAD_BOSS_L check, stale constants, stale mass text (8.88 kg / 0.770 kg / 0.51),
    stale dog1_bom.csv paths, and ANY local home-directory path leaks in committed repo files."""
    from pathlib import Path

    from sim import model as sim_model

    root = Path(__file__).resolve().parent.parent
    car_src = (root / "cad" / "build_carrier.py").read_text()
    cap_src = (root / "cad" / "build_capstan.py").read_text()
    dec_txt = (root / "docs" / "decisions.md").read_text()
    d59 = dec_txt[dec_txt.index("## D59."):]
    spec_txt = (root / "docs" / "spec.md").read_text()
    mod_src = (root / "sim" / "model.py").read_text()

    assert "P.ABAD_BOSS_L >= 2 * P.BEARING_6801[2] + 4.0" not in car_src
    assert "P.ABAD_BOSS_TOTAL_L" in car_src and "P.ABAD_BEARING_SPAN" in car_src
    assert "k_brg=420.5" not in cap_src
    assert "e_sleeve = 193000.0" in cap_src and "e_shaft = 210000.0" in cap_src
    assert "all 4 M4 x 25 hip-block socket-head" not in d59
    assert "hip_x0, hip_x1 = P.ABAD_BOSS_X0," in mod_src
    xml = sim_model.mjcf()
    assert 'name="hip_front"' in xml and 'name="hip_rear"' in xml
    # m7 stale mass prose eliminated:
    assert "8.88 kg" not in dec_txt and "0.770 kg" not in dec_txt and "MASS_HIP_BLOCK = 0.51" not in dec_txt
    # OPUS-R5-7(e) / m10 stale spec BOM path & zero local home-directory path leaks:
    assert "dog1_bom.csv" not in spec_txt and "bom/bom.csv" in spec_txt
    local_prefix = "/" + "Users/"
    for folder in ("docs", "cad", "bom"):
        for fp in (root / folder).rglob("*"):
            if fp.is_file() and fp.suffix in {".md", ".py", ".csv"}:
                assert local_prefix not in fp.read_text(errors="ignore"), f"local path leak in {fp}"
    assert local_prefix not in (root / "README.md").read_text()


def test_mass_length_bom_and_doc_live_parity():
    """Council R4 NEON-R4-6 & CARBON-R4-3: Mass constants in cad/parameters.py, sim/model.py, PETG volume in
    bom/bom.csv, BOM totals, and overall length / mass figures in README.md, docs/safety.md, and docs/decisions.md
    must stay synced to the live CAD solids and stl/manifest.csv."""
    import csv
    import re
    from pathlib import Path

    from cad import build_carrier as K
    from sim import model as sim_model

    root = Path(__file__).resolve().parent.parent
    by_mat: dict[str, float] = {}
    vols: dict[str, float] = {}
    with open(root / "stl" / "manifest.csv", newline="") as fh:
        for r in csv.DictReader(fh):
            v = float(r["volume_cm3"])
            q = int(r["qty"])
            by_mat[r["material"]] = by_mat.get(r["material"], 0.0) + v * q
            vols[r["part"]] = v

    rho_petg, rho_pla, rho_petcf, fill = 1.27, 1.24, 1.30, 0.75
    hip_petg_kg = vols["hip_block_front"] * rho_petg * fill / 1000.0
    car_petg_kg = 0.5 * (vols["carrier_fl"] + vols["carrier_fr"]) * rho_petg * fill / 1000.0
    pdrums_kg = (vols["capstan_drum_fl_a"] + vols["capstan_drum_fl_b"]) * rho_petg * fill / 1000.0
    sdrums_kg = (vols["capstan_small_drum_a"] + vols["capstan_small_drum_b"]) * rho_petcf / 1000.0
    core_printed_kg = (
        (vols["chassis_core_front"] + vols["chassis_core_rear"] + vols["cam_mount"] + vols["tof_mount"]
         + vols["ebox"] + vols["ebox_lid"]) * rho_pla * fill / 1000.0
        + vols["battery_cradle"] * rho_petg * fill / 1000.0
    )

    m = sim_model.masses()
    assert P.MASS_HIP_BLOCK >= hip_petg_kg, (P.MASS_HIP_BLOCK, hip_petg_kg)
    assert P.MASS_CARRIER_STRUCTURE >= car_petg_kg + pdrums_kg + sdrums_kg + 0.20, (P.MASS_CARRIER_STRUCTURE, car_petg_kg)
    assert m["core"] >= core_printed_kg, (m["core"], core_printed_kg)

    # BOM PETG volume basis + Small Drum B steel sleeves/bushings + live totals parity with README & D59.
    with open(root / "bom" / "bom.csv", newline="") as fh:
        rows = list(csv.DictReader(fh))
    petg_row = next(r for r in rows if r["part"].startswith("PETG filament"))
    m_cm3 = re.search(r"across\s+(\d+)\s+cm\^3", petg_row["note"])
    assert m_cm3, petg_row["note"]
    assert abs(float(m_cm3.group(1)) - by_mat["PETG"]) <= 15.0, (m_cm3.group(1), by_mat["PETG"])
    assert any("8 mm od x 5 mm id" in r["part"].lower() for r in rows), "missing Small Drum B 8x5 steel sleeve tube in BOM"
    assert any("5 mm od x 3 mm id" in r["part"].lower() for r in rows), "missing Small Drum B 5x3 dowel bushing tube in BOM"

    as_bought = sum(int(r["qty"]) * float(r["unit_price_usd"]) for r in rows)
    repl = sum(
        int(r["qty"]) * float(r["replacement_unit_price_usd"] or r["unit_price_usd"])
        for r in rows
    )
    readme = (root / "README.md").read_text()
    dec = (root / "docs" / "decisions.md").read_text()
    saf = (root / "docs" / "safety.md").read_text()
    overall_len_mm = round(2.0 * K.carrier_front(1).val().BoundingBox().xmax)

    assert f"{m['total']:.2f} kg" in readme
    assert f"{m['total']:.1f} kg" in saf
    assert f"{overall_len_mm} x 405 mm" in readme
    assert f"${as_bought:,.2f}" in readme and f"${repl:,.2f}" in readme
    assert f"${as_bought:,.2f}" in dec and f"${repl:,.2f}" in dec


def test_stale_comments_dead_params_and_washer_bend_angle_parity():
    """Council R3 NEON-R3-6: Eliminate stale doc/comment numbers and dead parameters."""
    from pathlib import Path

    from cad import build_capstan as C

    root = Path(__file__).resolve().parent.parent
    bend_lo = C.rope_washer_bend_deg(0.0)
    bend_hi = C.rope_washer_bend_deg(P.TENSIONER_TRAVEL)
    assert abs(bend_lo - 54.5) < 0.2 and abs(bend_hi - 75.9) < 0.2

    rr_txt = (root / "docs" / "rope_routing.md").read_text()
    dec_txt = (root / "docs" / "decisions.md").read_text()
    tcad_txt = (root / "tests" / "test_cad.py").read_text()
    params_txt = (root / "cad" / "parameters.py").read_text()

    assert "74 to 85 deg" not in rr_txt
    assert "54.5 to 75.9 deg" in rr_txt
    assert "54.5 to 75.9 deg" in dec_txt
    assert "0.505 mm" not in tcad_txt
    assert "0.195 mm" in tcad_txt
    assert not hasattr(P, "PITCH_WEB_INBOARD_R1")
    assert not hasattr(P, "PITCH_WEB_INBOARD_W")
    assert "clears M3 bolt heads by >= 3.3 mm" not in params_txt
    assert "x in [124, 134], roof peak at x = 141" not in params_txt
    assert "x in [125, 135], roof peak at x = 142" in params_txt

    # CARBON-R6-3 / OPUS-R6-2: Live ab/ad sector angle (159.3 deg / 404 mm) and ab/ad shaft lengths (102/112 mm, X0=110.0).
    len_l = P.abad_drive(1)["drum_x0"] - P.ABAD_SHAFT_END_GAP - P.ABAD_SHAFT_X0
    len_r = P.abad_drive(-1)["drum_x0"] - P.ABAD_SHAFT_END_GAP - P.ABAD_SHAFT_X0
    assert f"{P.ABAD_DRUM_SECTOR_DEG:.1f} deg (ab/ad)" in rr_txt
    assert "169.3 deg (ab/ad)" not in rr_txt
    assert "416 mm (ab/ad)" not in rr_txt and "404 mm (ab/ad)" in rr_txt
    assert "100/110" not in params_txt and f"{len_l:.0f}/{len_r:.0f} mm ab/ad" in params_txt
    assert "ABAD_SHAFT_X0` to `112.0 mm" not in dec_txt
    assert "**100 mm** left, **110 mm** right" not in dec_txt
    assert f"ABAD_SHAFT_X0` to `{P.ABAD_SHAFT_X0:.1f} mm" in dec_txt
    assert f"**{len_l:.0f} mm** left, **{len_r:.0f} mm** right" in dec_txt
    d13 = dec_txt[dec_txt.index("## D13."):dec_txt.index("## D14.")]
    d17 = dec_txt[dec_txt.index("## D17."):dec_txt.index("## D18.")]
    d55 = dec_txt[dec_txt.index("## D55."):dec_txt.index("## D56.")]
    assert f"{P.ABAD_DRUM_SECTOR_DEG:.1f} deg" in d13 and f"{P.ABAD_DRUM_SECTOR_DEG:.1f} deg" in d17
    # NEON-R6-5: D55 left ab/ad drum end angles synced to amended 159.3 deg sector (122.9 and 282.1 deg).
    c_ab, h_ab = P.abad_drum_sector(1)
    assert f"{c_ab - h_ab:.1f}" in d55 and f"{c_ab + h_ab:.1f}" in d55
    # NEON-R6-3: BOM buys enough 8x5 mm and 5x3 mm 304 SS seamless tube for ALL 12/12 small drums (8x A + 4x B).
    import csv as _csv
    with open(root / "bom" / "bom.csv", newline="") as _fh:
        _rows = list(_csv.DictReader(_fh))
    sl_row = next(r for r in _rows if "8 mm od x 5 mm id" in r["part"].lower())
    bu_row = next(r for r in _rows if "5 mm od x 3 mm id" in r["part"].lower())
    assert int(sl_row["qty"]) * 300.0 >= 4 * (P.small_drum_length(P.SMALL_DRUM_B_HUB_EXT) + 2.0) + 8 * (P.small_drum_length(0.0) + 2.0)
    assert int(bu_row["qty"]) * 300.0 >= 12 * (P.SMALL_DRUM_DOWEL_PRESS_DEPTH + 2.0)

    # Zero local home-directory path leaks across ALL tracked files.
    import subprocess

    tracked = subprocess.check_output(["git", "-C", str(root), "ls-files"], text=True).splitlines()
    bad_prefixes = ("/" + "Users/", "/" + "home/")
    for rel in tracked:
        fp = root / rel
        if fp.is_file() and fp.suffix.lower() not in {".stl", ".step", ".png", ".jpg", ".pdf"}:
            txt = fp.read_text(errors="ignore")
            for pfx in bad_prefixes:
                assert pfx not in txt, f"local path leak ({pfx}) in tracked file {rel}"


def test_front_6801_governing_load_and_doc_parity():
    """OPUS-R7-1: Front 6801 bearing check, s0 ratios, BOM, and docs must use the self-consistent 259.6 N landing
    (1,461.2 N @ x=330 mm; 1,057.7 N @ x=230 mm) that sizes the 12 mm shaft, proving 6801 LLU MAX fails (114.9%)."""
    from pathlib import Path

    from cad import build_hip as H

    b = H.abad_6801_bearing_loads()
    front_vals = {k: v for k, v in b.items() if k.startswith("front_") and k.endswith("_n")}
    assert "front_governing_n" in b, "OPUS-R7-1: missing front_governing_n key"
    assert b["front_governing_n"] == pytest.approx(max(front_vals.values())), front_vals
    assert b["front_governing_n"] == pytest.approx(1461.2, abs=1.0), b
    assert b["front_self_consistent_260n_x230_n"] == pytest.approx(1057.7, abs=1.0), b
    assert b["front_self_consistent_260n_x230_n"] > P.BEARING_6801_C0_BRANDED_N
    assert b["front_self_consistent_260n_x230_n"] > P.BEARING_6801_C0_NSK_N
    assert hasattr(P, "BEARING_6801_C0_LLU_MAX_N") and P.BEARING_6801_C0_LLU_MAX_N == pytest.approx(1272.0)
    assert b["front_governing_n"] > P.BEARING_6801_C0_LLU_MAX_N
    assert b["branded_c0_s0_worst_combined"] == pytest.approx(P.BEARING_6801_C0_BRANDED_N / b["front_governing_n"], abs=0.005)
    assert b["nsk_c0_s0_worst_combined"] == pytest.approx(P.BEARING_6801_C0_NSK_N / b["front_governing_n"], abs=0.005)
    assert b["llu_max_c0_s0_worst_combined"] == pytest.approx(P.BEARING_6801_C0_LLU_MAX_N / b["front_governing_n"], abs=0.005)
    assert b["branded_c0_s0_gait_neutral_x230"] == pytest.approx(
        P.BEARING_6801_C0_BRANDED_N / b["front_self_consistent_260n_x230_n"], abs=0.005
    )
    assert b["nsk_c0_s0_gait_neutral_x230"] == pytest.approx(
        P.BEARING_6801_C0_NSK_N / b["front_self_consistent_260n_x230_n"], abs=0.005
    )

    root = Path(__file__).resolve().parent.parent
    dec_txt = (root / "docs" / "decisions.md").read_text()
    rr_txt = (root / "docs" / "rope_routing.md").read_text()
    bom_txt = (root / "bom" / "bom.csv").read_text()
    asm_txt = (root / "docs" / "assembly.md").read_text()
    for label, txt in (("decisions.md", dec_txt), ("rope_routing.md", rr_txt), ("bom.csv", bom_txt)):
        assert "88.6%" not in txt and "<= 77%" not in txt, f"OPUS-R7-1 stale 1,128 N fix ratio in {label}"
        assert "1,461" in txt or "1461" in txt, f"OPUS-R7-1 missing governing 1,461 N in {label}"
        assert "1,058" in txt or "1,057.7" in txt, f"OPUS-R7-1 missing x=230 self-consistent 1,057.7 N in {label}"
        assert "159.7%" in txt or "160%" in txt, f"OPUS-R7-1 missing SKF 159.7% C0 in {label}"
        assert "140.5%" in txt or "141%" in txt, f"OPUS-R7-1 missing NSK 140.5% C0 in {label}"
        assert "114.9%" in txt or "115%" in txt, f"OPUS-R7-1 missing 6801 LLU MAX 114.9% failure in {label}"
    assert "pass D50 rope-only (684 N) and gait-neutral x = 230 mm D50+160 N landing (898 N <= 915 N)" not in bom_txt
    assert "1,461" in asm_txt or "1461" in asm_txt


def test_small_drum_interlayer_and_sleeve_doc_parity():
    """OPUS-R7-2: Pin live Drum A & Drum B interlayer/sleeve/shaft stress ranges to docs/rope_routing.md,
    docs/decisions.md, and cad/build_capstan.py so stale ceilings (24.22, 0.7 to 7.0, <= 194.4, >= 1.89) cannot drift."""
    from pathlib import Path

    from cad import build_capstan as C

    da = C.small_drum_a_interlayer_metrics()
    z_mid = C.small_drum_core_mid(P.SMALL_DRUM_B_HUB_EXT)
    grooves = (z_mid - 2.0 * P.ROPE_GROOVE_PITCH, z_mid, z_mid + 2.0 * P.ROPE_GROOVE_PITCH)
    d50_states = (
        (340.5, (345.0 - 32.3) * (P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0)),
        (345.0, 345.0 * (P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0)),
    )
    k_brg_b = P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM
    all_b, uns_b = [], []
    for f_lnd, t_lnd in d50_states:
        for za in grooves:
            for kw in (
                dict(z0=0.0, z0_clamp=True, k_brg=1e12, e_petcf=5000.0, gap_mm=0.05),
                dict(z0=0.0, z0_clamp=False, k_brg=1e12, e_petcf=3500.0, gap_mm=0.05),
                dict(z0=-5.0, z0_clamp=True, k_brg=k_brg_b, e_petcf=3500.0, gap_mm=0.0),
                dict(z0=-5.0, z0_clamp=True, k_brg=k_brg_b, e_petcf=3500.0, gap_mm=0.05, one_sided_sign=+1.0),
                dict(z0=-5.0, z0_clamp=True, k_brg=k_brg_b, e_petcf=3500.0, gap_mm=0.05, one_sided_sign=-1.0),
                dict(z0=-5.0, z0_clamp=False, k_brg=k_brg_b, e_petcf=3500.0, gap_mm=0.05),
            ):
                all_b.append(C.small_drum_b_beam_analysis(f_landing_n=f_lnd, torque_nmm=t_lnd, z_anchor=za, sleeved=True, **kw))
                uns_b.append(C.small_drum_b_beam_analysis(f_landing_n=f_lnd, torque_nmm=t_lnd, z_anchor=za, sleeved=False, **kw))

    max_da_uns = da["unsleeved_insitu_pinned_d50_notched_mpa"]
    min_b = min(r["petcf_notched_mpa"] for r in all_b)
    max_b = max(r["petcf_notched_mpa"] for r in all_b)
    max_uns_b = max(r["petcf_notched_mpa"] for r in uns_b)
    max_sl_vm = max(r["sleeve_peak_vm_mpa"] for r in all_b)
    min_sf_shaft = P.MOTOR_SHAFT_HARDENED_SY_MPA / max(r["shaft_dflat_vm_mpa"] for r in all_b)

    root = Path(__file__).resolve().parent.parent
    rr_txt = (root / "docs" / "rope_routing.md").read_text()
    dec_txt = (root / "docs" / "decisions.md").read_text()
    cap_txt = (root / "cad" / "build_capstan.py").read_text()
    stale_da = "24." + "22"

    assert f"{max_da_uns:.2f}" in rr_txt and f"{max_da_uns:.2f}" in dec_txt
    assert stale_da not in rr_txt and stale_da not in dec_txt and stale_da not in cap_txt
    assert f"{min_b:.2f} to {max_b:.2f} MPa" in rr_txt
    assert f"{min_b:.2f}-{max_b:.2f} MPa" in dec_txt
    assert "0.7 to 7.0" not in rr_txt and "7.0 MPa" not in rr_txt
    assert f"{max_uns_b:.1f} MPa" in rr_txt and f"{max_uns_b:.1f} MPa" in dec_txt
    # Upper bound on sleeve VM must round UP (198.624 -> <= 198.7 MPa bonded, 216.8 MPa unbonded keep-out; NEON-R8-2 / CARBON-R8-1),
    # and static SF floor must round DOWN (1.880 -> >= 1.88):
    assert max_sl_vm <= 198.7 and "<= 198.7 MPa" in rr_txt and "<= 198.7 MPa" in dec_txt
    assert "<= 194.5 MPa" not in rr_txt and "<= 194.5 MPa" not in dec_txt
    assert "<= 194.4 MPa" not in rr_txt and "<= 194.4 MPa" not in dec_txt
    assert "216.8 MPa" in rr_txt and "216.8 MPa" in dec_txt
    assert "217.8 MPa" in rr_txt and "217.8 MPa" in dec_txt
    assert min_sf_shaft >= 1.88 and "SF >= 1.88" in rr_txt and "SF >= 1.87" in rr_txt and "SF >= 1.89" not in rr_txt
    # CARBON-R10-2: Every <= 4.01 MPa sleeved Drum A claim must be qualified with E_petcf = 3500 MPa alongside <= 5.39 MPa at E_petcf = 5000 MPa!
    assert "<= 4.01 MPa <= 12 MPa" not in rr_txt and "<= 4.01 MPa <= 12 MPa" not in cap_txt
    assert "<= 4.01 MPa at E_petcf = 3500 MPa, <= 5.39 MPa at E_petcf = 5000 MPa" in cap_txt
    assert "`<= 4.01 MPa` at `E_petcf = 3500 MPa` (`<= 5.39 MPa` at `E_petcf = 5000 MPa`" in rr_txt
    # OPUS-R10-2 / NEON-R11-1 / OPUS-R11-1 / OPUS-R11-2 / NEON-R11-5 / CARBON-R11-3:
    # No hard-coded 645.0 MPa shaft override, stale 580.8 N/mm ab/ad stiffness, or 800-1000 MPa / 32 HRC 5 mm shaft floor remaining:
    import re as _re

    bom_txt = (root / "bom" / "bom.csv").read_text()
    test_src = Path(__file__).read_text()
    assert "645.0" not in cap_txt
    assert "580.8" not in cap_txt and "580.8" not in dec_txt and "580.8" not in rr_txt
    assert "800-1000 MPa" not in rr_txt and "800-1000 MPa" not in dec_txt and "800-1000 MPa" not in cap_txt
    assert "800-1000 MPa" not in bom_txt
    stale_32_hrc = "4140 HT >= 32" + " HRC"
    assert stale_32_hrc not in dec_txt and stale_32_hrc not in rr_txt and stale_32_hrc not in bom_txt
    assert ("against >= 800" + " MPa") not in test_src and ("@ 800" + " MPa") not in test_src
    for sub in ("docs", "bom", "cad"):
        for fp in (root / sub).rglob("*"):
            if fp.is_file() and fp.suffix in {".md", ".csv", ".py"}:
                for ln, line in enumerate(fp.read_text(errors="ignore").splitlines(), 1):
                    assert not _re.search(r"4140 HT\s*>=\s*3[0-3]\s*HRC", line), (
                        f"OPUS-R11-1 stale 5 mm shaft grade at {fp.relative_to(root)}:{ln}: {line}"
                    )
                    if "32 HRC" in line:
                        low_ln = line.lower()
                        assert ("28-32 hrc" in low_ln) and ("12 mm" in low_ln or "ab/ad" in low_ln or "abad_shaft" in low_ln or "sy >= 655" in low_ln), (
                            f"OPUS-R11-1 unexpected 32 HRC reference outside 12 mm ab/ad shaft at {fp.relative_to(root)}:{ln}: {line}"
                        )
    for bad in ("53 to 75", "103 to 185", "53.0-75.7", "103.3-185.1"):
        assert bad not in rr_txt and bad not in dec_txt, f"OPUS-R7-2 stale sleeve floor range {bad!r}"
    # NEON-R14-2 / CARBON-R14-4 / OPUS-R14-1(b): No stale 483.2 N/mm or 12.25 MPa in rope_routing.md / decisions.md / build_capstan.py:
    assert "483.2" not in rr_txt and "12.25 MPa" not in rr_txt
    assert "483.2" not in dec_txt and "12.25 MPa" not in dec_txt
    assert "483.2" not in cap_txt and "12.25 MPa" not in cap_txt
    assert "482.6 N/mm" in rr_txt and "12.24 MPa" in rr_txt


def test_small_drum_bore_engagement_check_is_non_tautological():
    """OPUS-R7-4: Delete dead SMALL_DRUM_BORE_DEPTH and verify the small-drum bore/engagement check in
    cad/build_capstan.py checks real B-Rep/stack geometry and FAILS when MOTOR_SHAFT_LEN is perturbed."""
    from cad import build_capstan as C

    assert not hasattr(P, "SMALL_DRUM_BORE_DEPTH"), "OPUS-R7-4: dead SMALL_DRUM_BORE_DEPTH still defined"
    base = C.small_drum_checks()
    assert all(base.values()), [k for k, ok in base.items() if not ok]
    key = "full-length 8x5 sleeve bore matches drum B-Rep and shaft clears cross hole & dowel bushing"
    assert key in base and base[key] is True, list(base)

    orig_len = P.MOTOR_SHAFT_LEN
    orig_eng = P.SMALL_DRUM_SHAFT_ENGAGE
    try:
        # Too-long shaft collides with Drum A cross hole (8.55 mm) & dowel bushing (11.0 mm) even if ENGAGE stays synced:
        P.MOTOR_SHAFT_LEN = 18.0
        P.SMALL_DRUM_SHAFT_ENGAGE = P.MOTOR_SHAFT_LEN - P.PITCH_MOTOR_PLATE_T - P.ABAD_DRUM_GAP
        long_checks = C.small_drum_checks()
        assert long_checks[key] is False, f"check failed to catch over-long shaft: {long_checks}"

        # Too-short shaft misses M3 set screw (z = 2.0 + 1.25 = 3.25 mm):
        P.MOTOR_SHAFT_LEN = 6.0
        P.SMALL_DRUM_SHAFT_ENGAGE = P.MOTOR_SHAFT_LEN - P.PITCH_MOTOR_PLATE_T - P.ABAD_DRUM_GAP
        short_checks = C.small_drum_checks()
        assert short_checks[key] is False, f"check failed to catch too-short shaft: {short_checks}"
    finally:
        P.MOTOR_SHAFT_LEN = orig_len
        P.SMALL_DRUM_SHAFT_ENGAGE = orig_eng


def test_contralateral_leg_clearance_gait_workspace_and_joint_mode_disclosure():
    """CARBON-R7-1 / CARBON-R15-4: Verify contralateral left/right leg clearance (including the 4.5 mm proud
    6 x 30 mm knee dowel pin and 6 x 20 mm elbow dowel pins) across the full Stand/Trot gait + CoM-shift
    workspace, quantify simultaneous inward Joint-mode sagittal midline crossing, and dynamically pin live
    numbers against README.md, docs/safety.md, and docs/decisions.md."""
    from pathlib import Path

    from cad import build_battery as B

    gap_mm, who = B.contralateral_gait_leg_gap()
    assert gap_mm >= 50.0, f"contralateral gait clearance too small: {gap_mm:.2f} mm ({who})"
    assert gap_mm == pytest.approx(64.66, abs=0.2), (gap_mm, who)
    assert "knee dowel pin" in who, (gap_mm, who)

    mid = B.contralateral_joint_mode_midline_clearance()
    assert mid["zero_pitch_abad_neg30_min_y_mm"] < -5.0, mid
    assert mid["all_allowed_abad_neg30_min_y_mm"] < -30.0, mid
    assert mid["max_safe_inward_abad_zero_pitch_deg"] == pytest.approx(-28.56, abs=0.1), mid
    assert mid["max_safe_inward_abad_all_allowed_deg"] == pytest.approx(-23.58, abs=0.1), mid

    ch = B.design_checks(B.battery_cradle())
    contra_keys = [k for k in ch if "contralateral" in k.lower()]
    assert contra_keys and all(ch[k] for k in contra_keys), ch

    root = Path(__file__).resolve().parent.parent
    readme_txt = (root / "README.md").read_text()
    safety_txt = (root / "docs" / "safety.md").read_text()
    dec_txt = (root / "docs" / "decisions.md").read_text()
    d17 = dec_txt[dec_txt.index("## D17."):dec_txt.index("## D18.")]
    d19 = dec_txt[dec_txt.index("## D19."):dec_txt.index("## D20.")]

    gap_tok = f"{gap_mm:.2f} mm"
    zero_tok = f"{mid['max_safe_inward_abad_zero_pitch_deg']:.2f} deg"
    all_tok = f"{mid['max_safe_inward_abad_all_allowed_deg']:.2f} deg"
    for label, txt in (("README.md", readme_txt), ("docs/safety.md", safety_txt), ("D17", d17), ("D19", d19)):
        assert gap_tok in txt, f"missing live bilateral gap {gap_tok} in {label}"
        assert zero_tok in txt, f"missing live zero-pitch crossing {zero_tok} in {label}"
        assert all_tok in txt, f"missing live extended-pitch crossing {all_tok} in {label}"
        assert ">= 68 mm" not in txt and "68.8 mm" not in txt and "-28.9 deg" not in txt, (
            f"stale pre-pin contralateral clearance left in {label}"
        )

    assert "per-leg" in readme_txt.lower() and "joint" in readme_txt.lower() and "contralateral" in readme_txt.lower()
    assert "per-leg" in safety_txt.lower() and "contralateral" in safety_txt.lower() and "-23" in safety_txt
    assert "contralateral" in d17.lower() and "joint" in d17.lower()
    assert "per-leg" in d19.lower() and "contralateral" in d19.lower()


def test_small_drum_set_screw_outer_petcf_clearance_bore():
    """NEON-R7-1: Printed PET-CF outer hub wall (r = 4.0..6.0 mm) on ALL 12/12 small drums must be cut to
    3.2 mm close M3 clearance (SMALL_DRUM_SET_SCREW_CLEAR_D), NOT 2.5 mm M3_TAP_D, so both the M3 alignment
    screw during bonding and the M3 x 4 DIN 916 set screw (3.0 mm OD) pass freely into the pre-tapped
    M3 x 0.5 304 SS sleeve while keeping >= 0.4 mm PET-CF rim and >= 6.8x / >= 14.0x bond torque margin."""
    from pathlib import Path

    from cad import build_capstan as C

    assert hasattr(P, "SMALL_DRUM_SET_SCREW_CLEAR_D"), "NEON-R7-1: missing SMALL_DRUM_SET_SCREW_CLEAR_D"
    assert P.SMALL_DRUM_SET_SCREW_CLEAR_D == pytest.approx(3.2)
    assert P.SMALL_DRUM_SET_SCREW_Z - P.SMALL_DRUM_SET_SCREW_CLEAR_D / 2 >= 0.35
    assert P.SMALL_DRUM_SET_SCREW_Z + P.SMALL_DRUM_SET_SCREW_CLEAR_D / 2 <= P.SMALL_DRUM_HUB_LEN - 0.35

    # Exact B-Rep check on both capstan_small_drum_a (hub_ext=0) and capstan_small_drum_b (hub_ext=18):
    # A 3.05 mm (and 3.15 mm) pin along +X at z = 2.0 mm across the full PET-CF outer hub skin (r in [4.05, 6.5])
    # must have zero intersection volume, while the PET-CF rims at z = 0.2 / 3.8 mm and -X hub wall remain solid.
    pin_305 = cq.Solid.makeCylinder(3.05 / 2.0, 2.45, cq.Vector(4.05, 0.0, P.SMALL_DRUM_SET_SCREW_Z), cq.Vector(1, 0, 0))
    pin_315 = cq.Solid.makeCylinder(3.15 / 2.0, 2.45, cq.Vector(4.05, 0.0, P.SMALL_DRUM_SET_SCREW_Z), cq.Vector(1, 0, 0))
    for label, h_ext in (("small_drum_a", 0.0), ("small_drum_b", P.SMALL_DRUM_B_HUB_EXT)):
        sd = C.small_drum(h_ext).val()
        assert sd.isValid() and len(sd.Solids()) == 1 and len(sd.Shells()) == 1, label
        assert sd.intersect(pin_305).Volume() < 1e-6, f"{label}: 3.05 mm M3 pin blocked by PET-CF outer hub wall"
        assert sd.intersect(pin_315).Volume() < 1e-6, f"{label}: 3.15 mm M3 clearance pin blocked by PET-CF hub wall"
        assert sd.isInside(cq.Vector(5.0, 0.0, 0.2)), f"{label}: missing z=0.2 mm lower PET-CF hub rim"
        assert sd.isInside(cq.Vector(5.0, 0.0, 3.8)), f"{label}: missing z=3.8 mm upper PET-CF hub rim"
        assert sd.isInside(cq.Vector(-5.0, 0.0, P.SMALL_DRUM_SET_SCREW_Z)), f"{label}: -X hub wall cut through"

    fit_a = C.small_drum_sleeve_fit_metrics(hub_ext=0.0)
    fit_b = C.small_drum_b_sleeve_fit_metrics()
    exp_ab_a = (
        math.pi * P.SMALL_DRUM_B_SLEEVE_OD * P.small_drum_length(0.0)
        - 2.0 * math.pi * (P.ROPE_HOLE_D / 2.0) ** 2
        - math.pi * (P.SMALL_DRUM_SET_SCREW_CLEAR_D / 2.0) ** 2
    )
    assert fit_a["bond_area_mm2"] == pytest.approx(exp_ab_a, abs=1e-6), fit_a
    assert fit_a["max_hoop_mpa"] <= 10.0 and fit_a["bond_sf_at_10mpa_adhesive"] >= 6.8, fit_a
    assert fit_b["max_hoop_mpa"] <= 10.0 and fit_b["bond_sf_at_10mpa_adhesive"] >= 14.0, fit_b

    checks = C.small_drum_checks()
    assert all(checks.values()), [k for k, ok in checks.items() if not ok]
    assert any("3.2 mm" in k or "clearance" in k.lower() for k in checks), list(checks)

    root = Path(__file__).resolve().parent.parent
    asm_txt = " ".join((root / "docs" / "assembly.md").read_text().split())
    dec_txt = (root / "docs" / "decisions.md").read_text()
    assert "3.2 mm" in asm_txt and "clearance bore" in asm_txt.lower()
    assert "M3 screw/2.5 mm pin" not in asm_txt
    # NEON-R8-3: zero stale D47/D56 claims that small drums thread through 2.0 mm of PET-CF:
    assert "plus 2.0 mm of PET-CF" not in dec_txt and "plus\n2.0 mm of PET-CF" not in dec_txt


def test_carrier_outer_groove_offset_and_coupled_shaft_bc_parity():
    """NEON-R7-2, NEON-R8-1, CARBON-R8-3, OPUS-R8-3 & OPUS-R8-4: Exact monolithic Schur-complement 3D-carrier +
    4-beam coupled outer-groove solver (+/-2.6 mm across all 4 handednesses & 64 B x A combos) for BOTH FL and FR:
    - Includes 4.0 mm PETG motor-plate rotational compliance (k_theta ~ 355 / 222 kN*mm/rad) and bore slip-fit
      clearance (gap = 0.025..0.05 mm) on the physical 693 bearing seat weighted to exact y_brg = 141.750 / 123.750 mm.
    - Satisfies exact 3D moment equilibrium (< 1e-9 N*mm) directly on production monolithic reactions for BOTH B and A.
    - Shows winding A- outboard exceeds 0.800 mm at the gated conservative h = 2.0 mm mesh (pinned & back-wall
      coupled_series + slip; note finer exact-plate h = 4/3 mm lowers all4 to 0.643-0.662 mm <= 0.800 mm), while
      mandatory A+ outboard (physically defined as Motor-B / 8 mm thick-cheek side on all four corners FL/FR/BL/BR)
      preserves margin and passes <= 0.800 mm across EVERY coupled & pinned BC and bore slip-fit clearance.
    - Enforced in importable cad/build_carrier.py:carrier_fea_gate_checks() (with perturbation check)."""
    from pathlib import Path

    from cad import build_carrier as K

    # OPUS-R8-3: Verify physical A+ definition (+v_a points toward Motor B on front carriers, matching ha = +1):
    ctx_chk = K._carrier_fea_setup(K.carrier_front(1), 2.0, 1)
    c_a, c_b = ctx_chk["c_a"], ctx_chk["c_b"]
    v_a = ctx_chk["v_a"]
    assert v_a[0] * (c_b[0] - c_a[0]) + v_a[1] * (c_b[1] - c_a[1]) > 40.0

    m_a = K.joint_a_strut_metrics(K.carrier_front(1), voxel_mm=2.0, side=1)
    for tag, side in (("FL", 1), ("FR", -1)):
        m = _carrier_b_metrics(side)
        assert m["outer_groove_offset_mm"] == pytest.approx(2.0 * P.ROPE_GROOVE_PITCH), (tag, m)
        assert m["outer_groove_c_car_sym_err"] < 1e-11, (tag, m)
        assert m["outer_groove_coupled_moment_eq_res_nmm"] < 1e-9, (tag, m)
        assert m["outer_groove_slip_converged"] == 1.0, (tag, m)
        assert m["outer_groove_slip_max_viol_mm"] <= 1e-9, (tag, m)
        assert 300_000.0 <= m["outer_groove_motor_plate_k_theta_b1_nmm_per_rad"] <= 400_000.0, (tag, m)
        assert 180_000.0 <= m["outer_groove_motor_plate_k_theta_a1_nmm_per_rad"] <= 260_000.0, (tag, m)
        # At the gated conservative h = 2.0 mm mesh, unconstrained all4 exceeds 0.800 mm under monolithic static_pinned
        # and back-wall coupled_series (motivating A+ outboard for conservative-mesh gate compliance & extra margin;
        # finer exact-plate h = 4/3 mm drops all4 to 0.643-0.662 mm <= 0.800 mm, OPUS-R10-8):
        assert m["boss_combined_ab_outer_groove_static_pinned_total_mm"] > 0.80 * P.CAPSTAN_RUNNING_GAP, (tag, m)
        assert m["boss_combined_ab_outer_groove_backwall_all4_series_total_mm"] > 0.80 * P.CAPSTAN_RUNNING_GAP, (tag, m)
        assert m["boss_combined_ab_outer_groove_backwall_all4_series_slip05_total_mm"] > 0.82, (tag, m)
        # OPUS-R9-1 / OPUS-R9-2: Single source-of-truth CARRIER_A_POS_GAP_KEYS covers ALL Drum B + Drum A + back-wall + slip025/slip05:
        for key_ap in K.CARRIER_A_POS_GAP_KEYS:
            assert m[key_ap] <= 0.80 * P.CAPSTAN_RUNNING_GAP, (tag, key_ap, m[key_ap])
        # OPUS-R9-2: Coupled Drum A gaps strictly exceed the rigid-boss proxy and export coupled R_693_A reactions:
        assert m["boss_combined_ab_outer_groove_a_pos_out_static_pinned_drum_a_total_mm"] > m["boss_joint_a_flange_printed_landing_mm"], (tag, m)
        assert m["boss_combined_ab_outer_groove_backwall_a_pos_out_static_pinned_slip05_drum_a_total_mm"] <= 0.75, (tag, m)
        assert 140.0 <= m["boss_combined_ab_outer_groove_coupled_clamped_max_r693_a_n"] <= 155.0, (tag, m)
        assert 155.0 <= m["boss_combined_ab_outer_groove_coupled_series_max_r693_a_n"] <= 170.0, (tag, m)
        assert 225.0 <= m["boss_combined_ab_outer_groove_static_pinned_max_r693_a_n"] <= 240.0, (tag, m)
        assert (
            m["boss_combined_ab_outer_groove_a_pos_out_coupled_clamped_total_mm"]
            < m["boss_combined_ab_outer_groove_a_pos_out_coupled_elast20k_total_mm"]
            < m["boss_combined_ab_outer_groove_a_pos_out_coupled_series_total_mm"]
            < m["boss_combined_ab_outer_groove_a_pos_out_static_pinned_total_mm"]
        ), (tag, m)

    # OPUS-R8-4, CARBON-R8-3 & OPUS-R9-1/2/3: Importable __main__ gate dict includes EVERY key in CARRIER_A_POS_GAP_KEYS
    # AND slip convergence, and catches 0.85 mm perturbation on EVERY single key!
    m_fl = _carrier_b_metrics(1)
    gates = K.carrier_fea_gate_checks(m_a, m_fl)
    assert all(gates.values()), gates
    assert any("outer-groove" in k.lower() and "equilibrium" in k.lower() for k in gates), list(gates)
    assert any("outer-groove" in k.lower() and "coupled" in k.lower() for k in gates), list(gates)
    assert any("outer-groove" in k.lower() and "static-pinned" in k.lower() for k in gates), list(gates)
    pert_cases = [
        ("moment_equilibrium_residual_nmm", 1e-6),
        ("outer_groove_coupled_moment_eq_res_nmm", 1e-6),
        ("outer_groove_slip_converged", 0.0),
        ("outer_groove_slip_max_viol_mm", 1e-6),
        *[(k, 0.85) for k in K.CARRIER_A_POS_GAP_KEYS],
    ]
    for bad_k, bad_v in pert_cases:
        pert = dict(m_fl)
        pert[bad_k] = bad_v
        assert not all(K.carrier_fea_gate_checks(m_a, pert).values()), f"gate missed {bad_k}={bad_v}"

    # OPUS-R9-3, CARBON-R10-1, NEON-R10-4 & OPUS-R10-6: Direct verification that zero-artificial-spring L-BFGS-B
    # bounded-QP fallback (force_bounded_qp=True) matches PDAS bit-for-bit across all 4 BCs AND satisfies exact
    # un-augmented bm["k_base"] nodal equilibrium (zero 1000 N*mm/rad hinge torque) on light loads and near/on the
    # T1/T2 = 1.6380 pinned-scissor hyperplane!
    import numpy as np

    from cad.build_capstan import motor_bearing_series_kr_n_per_mm, small_drum_core_mid

    st_a, st_b = K.pitch_stations("A"), K.pitch_stations("B")
    y_brg_b, y_brg_a = 0.5 * (st_b["brg0"] + st_b["brg1"]), 0.5 * (st_a["brg0"] + st_a["brg1"])
    z_out_b = min(P.small_drum_length(P.SMALL_DRUM_B_HUB_EXT) - P.SMALL_DRUM_BOSS_L, small_drum_core_mid(P.SMALL_DRUM_B_HUB_EXT) + 0.5 * P.LARGE_DRUM_RIM_THICK)
    z_out_a = min(P.small_drum_length(0.0) - P.SMALL_DRUM_BOSS_L, small_drum_core_mid(0.0) + 0.5 * P.LARGE_DRUM_RIM_THICK)
    bm_b_t = K._build_small_drum_1d_beam(P.SMALL_DRUM_B_HUB_EXT, P.PITCH_MOTOR_FACE_Y - st_b["y_sd0"], y_brg_b - st_b["y_sd0"], z_eval=z_out_b)
    bm_a_t = K._build_small_drum_1d_beam(0.0, P.PITCH_MOTOR_FACE_Y - st_a["y_sd0"], y_brg_a - st_a["y_sd0"], z_eval=z_out_a)
    with pytest.raises(ValueError, match="artificial hinge spring"):
        K._condense_small_drum_1d_beam(bm_b_t, 0.0, {})
    c_syn = np.diag([1 / 500, 1 / 2000, 1 / 350000, 1 / 500, 1 / 2000, 1 / 350000, 1 / 600, 1 / 2000, 1 / 220000, 1 / 600, 1 / 2000, 1 / 220000])
    c_syn[0, 6] = c_syn[6, 0] = 0.0005
    k_syn = np.linalg.inv(c_syn)
    th_s = math.radians(P.CAPSTAN_TANGENT_DEG)
    s_t, c_t = math.sin(th_s), math.cos(th_s)
    s2h = (P.MOTOR_BEARING_SPACING_MM ** 2) / 2.0
    for loads_t in (
        [(0.0, 0.0), (0.0, 0.0), (100.0 * s_t, 100.0 * s_t), (0.0, 0.0)],
        [(32.3 * s_t, 345.0 * s_t), (-32.3 * c_t, 345.0 * c_t), (345.0 * s_t, 0.0), (-345.0 * c_t, 0.0)],
    ):
        for kth_t in (None, 20000.0 * s2h, motor_bearing_series_kr_n_per_mm() * s2h, 0.0):
            for gap_t, sg_t in ((0.025, 0.0), (0.05, 0.0), (0.05, +1.0), (0.05, -1.0)):
                gb1, ga1, cv1, vl1 = K._solve_monolithic_carrier_slip(k_syn, np.zeros(12), np.zeros(12), bm_b_t, bm_a_t, kth_t, loads_t, 0.0, 0.0, gap_t, sg_t, force_bounded_qp=False)
                gb2, ga2, cv2, vl2 = K._solve_monolithic_carrier_slip(k_syn, np.zeros(12), np.zeros(12), bm_b_t, bm_a_t, kth_t, loads_t, 0.0, 0.0, gap_t, sg_t, force_bounded_qp=True)
                assert cv1 and vl1 <= 1e-9 and cv2 and vl2 <= 1e-9
                assert abs(gb1 - gb2) < 1e-10 and abs(ga1 - ga2) < 1e-10

    # CARBON-R10-1 & NEON-R10-4 adversarial pinned-scissor regression (light 0.5 N load + T1=345 / T2=210.22 + exact hyperplane):
    bm_b_z0 = K._build_small_drum_1d_beam(P.SMALL_DRUM_B_HUB_EXT, 0.0, 38.0, z_eval=z_out_b)
    bm_a_z0 = K._build_small_drum_1d_beam(0.0, 0.0, 20.0, z_eval=z_out_a)
    k_adv = np.diag([423.6, 5e4, 1e6, 423.6, 5e4, 1e6, 1500.0, 5e4, 1e6, 1500.0, 5e4, 1e6])
    t2_exact = 345.0 * (38.0 - 29.85) / (38.0 - 24.65)
    for adv_loads in (
        [(0.5, 0.5), (0.0, 0.0), (0.0, 0.0), (0.0, 0.0)],
        [(210.22 * s_t, 345.0 * s_t), (-210.22 * c_t, 345.0 * c_t), (127.6 * s_t, 127.6 * s_t), (-127.6 * c_t, 127.6 * c_t)],
        [(t2_exact * s_t, 345.0 * s_t), (-t2_exact * c_t, 345.0 * c_t), (127.6 * s_t, 127.6 * s_t), (-127.6 * c_t, 127.6 * c_t)],
    ):
        for fbq in (False, True):
            q_a, cd_a, cv_a, vl_a = K._solve_monolithic_4beam_unilateral(
                k_adv, np.zeros(12), (bm_b_z0, bm_b_z0, bm_a_z0, bm_a_z0), 0.0, adv_loads, 0.05, 0.0, force_bounded_qp=fbq,
            )
            assert cv_a is True and vl_a <= 1e-9, (adv_loads, fbq, cv_a, vl_a)
            for k_i in range(4):
                bm_i, _kc, k_inv, b_d, i_d, u_i0, _kbi, _rb = cd_a[k_i]
                q_b = q_a[3 * k_i:3 * k_i + 3]
                u_i = u_i0 - k_inv @ q_b
                uf = np.zeros(bm_i["ndof"])
                for ib, dof in enumerate(b_d):
                    if dof < bm_i["ndof"]:
                        uf[dof] = q_b[ib]
                for ii, dof in enumerate(i_d):
                    uf[dof] = u_i[ii]
                r_base = bm_i["k_base"] @ uf
                f_ext = np.zeros(bm_i["ndof"])
                f_ext[2 * bm_i["n1"] + 2 * bm_i["i_neg"]] += adv_loads[k_i][0]
                f_ext[2 * bm_i["n1"] + 2 * bm_i["i_pos"]] += adv_loads[k_i][1]
                for i1, i2 in bm_i["overlap"]:
                    dw = uf[2 * bm_i["n1"] + 2 * i2] - uf[2 * i1]
                    lam = 1e6 * (max(0.0, dw - 0.05) - max(0.0, -0.05 - dw))
                    f_ext[2 * bm_i["n1"] + 2 * i2] -= lam
                    f_ext[2 * i1] += lam
                assert float(np.max(np.abs((r_base - f_ext)[i_d]))) < 1e-4, (adv_loads, fbq, k_i)
    gb_light, _, cv_l, vl_l = K._solve_monolithic_carrier_slip(
        k_adv, np.zeros(12), np.zeros(12), bm_b_t, bm_a_t, 0.0, [(0.5, 0.5), (0.0, 0.0), (0.0, 0.0), (0.0, 0.0)],
        0.0, 0.0, 0.05, 0.0, force_bounded_qp=True,
    )
    assert cv_l and vl_l <= 1e-9 and gb_light > 0.010, (gb_light, cv_l, vl_l)

    # NEON-R11-2 & CARBON-R11-1 adversarial pinned-scissor AL-QP regression:
    # 1) Physical positive capstan strand tensions right up to & on the pinned-scissor hyperplane (T1/T2 = cp/cn = 0.520737)
    #    across symmetric and one-sided bore gaps (0.005, 0.025, 0.05 mm) on BOTH Drum B and Drum A!
    # 2) Micro single-beam load (f = 1e-6 N) and eps = +/-1e-5 N off exact scissor hyperplane (no mid-gap floating drum!).
    bm_b_hyp = K._build_small_drum_1d_beam(P.SMALL_DRUM_B_HUB_EXT, -5.0, 34.0)
    bm_a_hyp = K._build_small_drum_1d_beam(0.0, -5.0, 16.0)
    bms_hyp = (bm_b_hyp, bm_b_hyp, bm_a_hyp, bm_a_hyp)
    id_bh, phi_bh, _ = K._pinned_scissor_mode(bm_b_hyp)
    cn_bh = float(phi_bh[id_bh.index(2 * bm_b_hyp["n1"] + 2 * bm_b_hyp["i_neg"])])
    cp_bh = float(phi_bh[id_bh.index(2 * bm_b_hyp["n1"] + 2 * bm_b_hyp["i_pos"])])
    id_ah, phi_ah, _ = K._pinned_scissor_mode(bm_a_hyp)
    cn_ah = float(phi_ah[id_ah.index(2 * bm_a_hyp["n1"] + 2 * bm_a_hyp["i_neg"])])
    cp_ah = float(phi_ah[id_ah.index(2 * bm_a_hyp["n1"] + 2 * bm_a_hyp["i_pos"])])
    k_hyp = np.diag([450.0, 1200.0, 25000.0] * 4)
    for dt1 in (0.0, -1e-6, -1e-9, -1e-10, 1e-10, 1e-6):
        t1_b = 345.0 * (cp_bh / cn_bh) + dt1
        t1_a = 345.0 * (cp_ah / cn_ah) + dt1
        for loads_h in (
            [(t1_b * s_t, 345.0 * s_t), (t1_b * c_t, -345.0 * c_t), (345.0 * s_t, 32.3 * s_t), (345.0 * c_t, -32.3 * c_t)],
            [(345.0 * s_t, 32.3 * s_t), (345.0 * c_t, -32.3 * c_t), (t1_a * s_t, 345.0 * s_t), (t1_a * c_t, -345.0 * c_t)],
        ):
            for gap_h, os_h in ((0.005, 0.0), (0.025, 0.0), (0.05, 0.0), (0.05, +1.0), (0.05, -1.0)):
                q_p, _cd_p, cv_p, vl_p = K._solve_monolithic_4beam_unilateral(
                    k_hyp, np.zeros(12), bms_hyp, 0.0, loads_h, gap_h, os_h, force_bounded_qp=False,
                )
                q_q, _cd_q, cv_q, vl_q = K._solve_monolithic_4beam_unilateral(
                    k_hyp, np.zeros(12), bms_hyp, 0.0, loads_h, gap_h, os_h, force_bounded_qp=True,
                )
                assert cv_p is True and vl_p <= 1e-9 and cv_q is True and vl_q <= 1e-9, (dt1, gap_h, os_h, cv_p, cv_q, vl_p, vl_q)
                assert float(np.max(np.abs(q_p - q_q))) < 1e-7, (dt1, gap_h, os_h)
    f_pos_ex = -100.0 * cn_bh / cp_bh
    for loads_n in (
        [(1e-6, 0.0), (0.0, 0.0), (0.0, 0.0), (0.0, 0.0)],
        [(100.0, f_pos_ex + 1e-5), (0.0, 0.0), (0.0, 0.0), (0.0, 0.0)],
        [(100.0, f_pos_ex - 1e-5), (0.0, 0.0), (0.0, 0.0), (0.0, 0.0)],
    ):
        q_p, _cd_p, cv_p, vl_p = K._solve_monolithic_4beam_unilateral(
            k_syn, np.zeros(12), bms_hyp, 0.0, loads_n, 0.05, 0.0, force_bounded_qp=False,
        )
        q_q, _cd_q, cv_q, vl_q = K._solve_monolithic_4beam_unilateral(
            k_syn, np.zeros(12), bms_hyp, 0.0, loads_n, 0.05, 0.0, force_bounded_qp=True,
        )
        assert cv_p is True and vl_p <= 1e-9 and cv_q is True and vl_q <= 1e-9, (loads_n, cv_p, cv_q)
        assert float(np.max(np.abs(q_p - q_q))) < 1e-7, loads_n

    root = Path(__file__).resolve().parent.parent
    dec_txt = (root / "docs" / "decisions.md").read_text()
    d59 = dec_txt[dec_txt.index("## D59."):]
    carrier_sec = d59[d59.index("- **Carrier Joint A"):d59.index("- **Large-drum jackscrew")]
    rr_txt = " ".join((root / "docs" / "rope_routing.md").read_text().split())
    assert "2.6 mm" in carrier_sec and "monolithic" in carrier_sec.lower()
    assert "0.643 mm" in carrier_sec and "0.662 mm" in carrier_sec
    car_src = (root / "cad" / "build_carrier.py").read_text()
    assert "force_pgs" not in car_src
    assert "Projected Gauss-Seidel" not in car_src
    assert "PGS" not in car_src
    m_fr = _carrier_b_metrics(-1)
    assert f"{m_fl['boss_combined_ab_outer_groove_a_pos_out_coupled_clamped_total_mm']:.3f} mm" in carrier_sec
    assert f"{m_fl['boss_combined_ab_outer_groove_a_pos_out_coupled_elast20k_total_mm']:.3f} mm" in carrier_sec
    assert f"{m_fl['boss_combined_ab_outer_groove_a_pos_out_coupled_series_total_mm']:.3f} mm" in carrier_sec
    assert f"{m_fl['boss_combined_ab_outer_groove_a_pos_out_static_pinned_total_mm']:.3f} mm" in carrier_sec
    assert f"{m_fl['boss_combined_ab_outer_groove_backwall_all4_series_total_mm']:.3f} mm" in carrier_sec
    # OPUS-R14-1(a,c): Live Drum A bearing-seat & back-wall ranges across FL/FR and h=4/3 refinement doc parity:
    da_seat_keys = [k for k in K.CARRIER_A_POS_GAP_KEYS if "drum_a" in k and "backwall" not in k]
    da_bw_keys = [k for k in K.CARRIER_A_POS_GAP_KEYS if "drum_a" in k and "backwall" in k]
    da_seat_lo = min(min(m_fl[k], m_fr[k]) for k in da_seat_keys)
    da_seat_hi = max(max(m_fl[k], m_fr[k]) for k in da_seat_keys)
    da_bw_lo = min(min(m_fl[k], m_fr[k]) for k in da_bw_keys)
    da_bw_hi = max(max(m_fl[k], m_fr[k]) for k in da_bw_keys)
    assert f"{da_seat_lo:.3f}-{da_seat_hi:.3f} mm" in rr_txt, (da_seat_lo, da_seat_hi)
    assert f"{da_bw_lo:.3f}-{da_bw_hi:.3f} mm" in rr_txt, (da_bw_lo, da_bw_hi)
    assert "0.502-0.720 mm" not in rr_txt
    assert "k_theta_B1 = 412.8 / k_theta_A1 = 250.1 kN*mm/rad" in carrier_sec
    assert "0.560-0.569 mm" in carrier_sec and "0.589 mm" in carrier_sec and "0.560-0.630 mm" in rr_txt
    for stale_tok in ("250.6", "0.561", "0.570", "0.590"):
        assert stale_tok not in carrier_sec, f"stale h=4/3 token {stale_tok} in docs/decisions.md"
        assert stale_tok not in rr_txt, f"stale h=4/3 token {stale_tok} in docs/rope_routing.md"
    assert "prefer winding the `A+`" not in rr_txt
    assert "motor-b" in rr_txt.lower() and "8 mm" in rr_txt and "+115.6 mm" in rr_txt and "-115.6 mm" in rr_txt
    assert "+110.4 mm" in rr_txt and "-110.4 mm" in rr_txt and "mandatory" in rr_txt.lower()


def test_neon_r7_3_live_bounds_dowel_fit_and_inline_comments():
    """NEON-R7-3 & NEON-R8-3: Sync remaining live-solver upper bounds (Drum A motor front bearing 706.2-706.4 N -> 707 N,
    Drum B motor front bearing 810.0-813.2 N -> 814 N at E=5000 MPa, Drum B PET-CF notched sigma_zz at E=5000 MPa
    6.78 MPa D56-pinned / 7.09 MPa in-situ pinned), commercial 5x3 mm seamless tube ID ream-or-bond guidance,
    and refreshed inline comments."""
    from pathlib import Path

    from cad import build_capstan as C

    # 1. Live Drum A & Drum B motor front bearing peaks under 345/0 N outer groove (E = 3500 & 5000 MPa):
    z_out_a = C.small_drum_core_mid(0.0) + 2.0 * P.ROPE_GROOVE_PITCH
    z_out_b = C.small_drum_core_mid(P.SMALL_DRUM_B_HUB_EXT) + 2.0 * P.ROPE_GROOVE_PITCH
    t_345_0 = 345.0 * (P.CAPSTAN_SMALL_DRUM_D_EFF / 2.0)
    ra_3500 = C.small_drum_a_beam_analysis(345.0, torque_nmm=t_345_0, z0=-5.0, z0_clamp=True, k_brg=450.0, e_petcf=3500.0, gap_mm=0.0, z_anchor=z_out_a)
    ra_5000 = C.small_drum_a_beam_analysis(345.0, torque_nmm=t_345_0, z0=-5.0, z0_clamp=True, k_brg=450.0, e_petcf=5000.0, gap_mm=0.0, z_anchor=z_out_a)
    rb_3500 = C.small_drum_b_beam_analysis(345.0, torque_nmm=t_345_0, z0=-5.0, z0_clamp=True, k_brg=P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM, e_petcf=3500.0, gap_mm=0.0, z_anchor=z_out_b)
    rb_5000 = C.small_drum_b_beam_analysis(345.0, torque_nmm=t_345_0, z0=-5.0, z0_clamp=True, k_brg=P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM, e_petcf=5000.0, gap_mm=0.0, z_anchor=z_out_b)
    assert ra_3500["motor_brg_front_n"] == pytest.approx(706.16, abs=0.25), ra_3500
    assert ra_5000["motor_brg_front_n"] == pytest.approx(706.44, abs=0.25), ra_5000
    assert rb_3500["motor_brg_front_n"] == pytest.approx(810.03, abs=0.25), rb_3500
    assert rb_5000["motor_brg_front_n"] == pytest.approx(813.22, abs=0.25), rb_5000

    # 2. Live Drum B PET-CF notched sigma_zz at E = 5000 MPa on pinned BCs: 6.78 MPa (D56) / 7.09 MPa (in-situ) <= 12 MPa.
    z_mid_b = C.small_drum_core_mid(P.SMALL_DRUM_B_HUB_EXT)
    rb_d56_pn_5k = C.small_drum_b_beam_analysis(345.0, torque_nmm=t_345_0, z0=0.0, z0_clamp=False, k_brg=1e12, e_petcf=5000.0, gap_mm=0.05, z_anchor=z_mid_b)
    rb_ins_pn_5k = C.small_drum_b_beam_analysis(345.0, torque_nmm=t_345_0, z0=-5.0, z0_clamp=False, k_brg=P.JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM, e_petcf=5000.0, gap_mm=0.05, z_anchor=z_mid_b)
    assert rb_d56_pn_5k["petcf_notched_mpa"] == pytest.approx(6.78, abs=0.05), rb_d56_pn_5k
    assert rb_ins_pn_5k["petcf_notched_mpa"] == pytest.approx(7.09, abs=0.05), rb_ins_pn_5k
    assert rb_ins_pn_5k["petcf_notched_mpa"] <= 12.0

    root = Path(__file__).resolve().parent.parent
    dec_txt = (root / "docs" / "decisions.md").read_text()
    rr_txt = (root / "docs" / "rope_routing.md").read_text()
    asm_txt = " ".join((root / "docs" / "assembly.md").read_text().split())
    bom_txt = (root / "bom" / "bom.csv").read_text()
    hip_src = (root / "cad" / "build_hip.py").read_text()
    par_src = (root / "cad" / "parameters.py").read_text()
    test_src = Path(__file__).read_text()

    # Drum A (707 N) & Drum B (814 N) front bearing bounds synced (no stale 692 N or 808 N upper bounds anywhere):
    stale_692 = "630-" + "692 N"
    stale_808 = "547-" + "808 N"
    assert stale_692 not in dec_txt and stale_692 not in test_src
    assert stale_808 not in dec_txt and stale_808 not in test_src
    assert "707 N" in dec_txt and "707 N" in test_src
    assert "547-814 N" in dec_txt and "547-814 N" in test_src

    # Drum B E=5000 pinned upper bounds documented alongside nominal 0.68-6.63 MPa:
    assert "6.78" in dec_txt and "7.09 MPa" in dec_txt
    assert "6.78" in rr_txt and "7.09 MPa" in rr_txt

    # Commercial 5x3 mm tube ID ream-or-bond guidance for 3 x 12 mm dowel:
    assert "ream" in asm_txt.lower() and "slip-fit" in asm_txt.lower()
    bom_bushing_row = next(line for line in bom_txt.splitlines() if "5 mm OD x 3 mm ID" in line)
    assert "ream" in bom_bushing_row.lower() and "slip-fit" in bom_bushing_row.lower()

    # Stale inline comments refreshed:
    assert "1 N * R_cap = 80.95 N*mm" not in hip_src and "-90.36 N*mm" in hip_src
    assert "small drums/sleeves (19 g)" not in par_src and "small drums/sleeves (25 g)" in par_src


def test_no_loctite_638_on_petcf_and_m4_prevailing_torque_parity():
    """OPUS-R8-1 & OPUS-R8-2:
    1. Structural M4 DIN 985 nylock torque spec must include measured running (prevailing) torque T_p + 0.5-0.7 N*m
       (or plain DIN 934 nut + medium threadlocker), with K=0.20 seating preload and DIN 125 washer creep parity.
    2. Anaerobic Loctite 638 must NEVER be specified for stainless-to-PET-CF thermoplastic bonding (no line in
       docs/, bom/, or cad/ may contain both standalone 638 and PET-CF); steel-in-steel 638 uses must specify
       Henkel SF 7649 activator for passive stainless."""
    import re
    from pathlib import Path

    root = Path(__file__).resolve().parent.parent
    # OPUS-R8-2: Zero lines with standalone 638 and PET-CF across docs/, bom/, cad/:
    for sub in ("docs", "bom", "cad"):
        for fp in (root / sub).rglob("*"):
            if fp.is_file() and fp.suffix in {".md", ".csv", ".py"}:
                for ln, line in enumerate(fp.read_text(errors="ignore").splitlines(), 1):
                    assert not (re.search(r"\b638\b(?!\.\d)", line) and "pet-cf" in line.lower()), (
                        f"OPUS-R8-2: Loctite 638 co-occurs with PET-CF at {fp.relative_to(root)}:{ln}: {line}"
                    )

    asm_txt = " ".join((root / "docs" / "assembly.md").read_text().split())
    dec_txt = (root / "docs" / "decisions.md").read_text()
    rr_txt = " ".join((root / "docs" / "rope_routing.md").read_text().split())
    bom_txt = (root / "bom" / "bom.csv").read_text()

    # Plastic-rated structural 2-part epoxy for PET-CF & SF 7649 activator for steel-in-steel Loctite 638:
    for lbl, txt in (("assembly.md", asm_txt), ("decisions.md", dec_txt), ("rope_routing.md", rr_txt), ("bom.csv", bom_txt)):
        assert "plastic-rated structural 2-part epoxy" in txt.lower(), lbl
        assert "7649" in txt, f"OPUS-R8-2 missing SF 7649 stainless activator in {lbl}"

    # OPUS-R8-1, NEON-R9-4, OPUS-R10-4 & NEON-R10-1: Prevailing torque T_p + 0.5-0.7 N*m (or DIN 934 + threadlocker),
    # structural >=20 min epoxy (never consumer 5-minute epoxy!) WITH required 50 ml 2:1 manual applicator gun AND
    # 2:1 static mixing nozzles (>= 6 pack), and DIN 125 washer polymer bearing area using max(M4_WASHER_ID, M4_CLEAR):
    assert "370-500" not in asm_txt and "370-500" not in dec_txt
    assert "5 minute" not in bom_txt.lower() and "e-20hp" in bom_txt.lower()
    import csv as _csv

    with open(root / "bom" / "bom.csv", newline="") as _fh:
        _bom_rows = list(_csv.DictReader(_fh))
    has_cartridge = any("e-20hp" in r["part"].lower() or "50 ml" in r["part"].lower() for r in _bom_rows)
    if has_cartridge:
        guns = [r for r in _bom_rows if "2:1" in r["part"].lower() and ("applicator" in r["part"].lower() or "dispens" in r["part"].lower())]
        nozzles = [r for r in _bom_rows if "2:1" in r["part"].lower() and "mixing nozzle" in r["part"].lower()]
        assert len(guns) >= 1, "OPUS-R10-4/NEON-R10-1: missing 50 ml 2:1 manual epoxy applicator gun in bom/bom.csv"
        assert len(nozzles) >= 1, "OPUS-R10-4/NEON-R10-1: missing 2:1 static mixing nozzles in bom/bom.csv"
        m_nz = re.search(r"\((\d+)\s*pack\)", nozzles[0]["part"], re.I)
        assert m_nz and int(m_nz.group(1)) * int(nozzles[0]["qty"]) >= 6, nozzles[0]
        assert "2:1" in asm_txt and "applicator gun" in asm_txt.lower() and "static mixing nozzle" in asm_txt.lower()
    assert "prevailing" in asm_txt.lower() and "din 934" in asm_txt.lower() and "iso 2320" in asm_txt.lower()
    assert "prevailing" in dec_txt.lower() and "din 934" in dec_txt.lower()
    a_wash = math.pi / 4.0 * (P.M4_WASHER_D ** 2 - max(P.M4_WASHER_ID, P.M4_CLEAR) ** 2)
    assert a_wash == pytest.approx(47.7129, abs=1e-3)
    f_min = P.M4_SEAT_TORQUE_MIN_NM * 1000.0 / (P.M4_NUT_FACTOR_K * 4.0)
    f_max = P.M4_SEAT_TORQUE_MAX_NM * 1000.0 / (P.M4_NUT_FACTOR_K * 4.0)
    assert f_min == pytest.approx(625.0) and f_max == pytest.approx(875.0)
    assert f_max / a_wash == pytest.approx(18.339, abs=0.01)
    assert f_max / a_wash <= P.PETG_WASHER_CREEP_LIMIT_MPA


def test_safety_doc_fuse_lead_d53_parity():
    """OPUS-R10-5: Whenever CAD fuse_lead_mm() exceeds FUSE_LEAD_MAX (150 mm), docs/safety.md §4 and
    docs/wiring.md §1 must cite D53 and the live drawn lead (~173.5 mm) rather than claiming <= 150 mm is met."""
    from pathlib import Path

    from cad import build_battery as B

    lead_mm = B.fuse_lead_mm()
    root = Path(__file__).resolve().parent.parent
    saf_txt = (root / "docs" / "safety.md").read_text()
    wir_txt = (root / "docs" / "wiring.md").read_text()
    sec4 = saf_txt[saf_txt.index("## 4. Battery"):saf_txt.index("## 5. Working on the robot")]
    if lead_mm > P.FUSE_LEAD_MAX:
        assert "The 40 A blade fuse sits within 150 mm of the adapter" not in sec4
        assert "D53" in sec4 and (f"{lead_mm:.1f}" in sec4 or "174" in sec4)
        assert "150 mm" in sec4 and "not fit the pack" in sec4.lower()
        assert "D53 open" in wir_txt and f"{lead_mm:.1f}" in wir_txt


def test_pinned_unilateral_bore_contact_neon_r12_adversarial_families():
    """NEON-R12-1: Deterministic regression tests for all 3 adversarial pinned unilateral bore-contact
    failure families in cad/build_carrier.py:_solve_monolithic_4beam_unilateral:
      1. TEST C: |F| <= 345 N, symmetric gap = 0.05 mm on both k_hyp and k_coupled (near-hyperplane
         ill-conditioning where primal k_ii round-off previously dropped active contacts).
      2. Case 1: one_sided_sign = +1.0 / -1.0 / 0.0 on k_coupled (eliminating the wrong-wall
         _pinned_seed_contact period-4 limit cycle & 0.040 mm / 40 kN failure).
      3. TEST D: multiscale light-loaded scissor beams (345 N alongside 1e-3 N & 1e-6 N beams,
         eliminating the 59.8% silent scissor force omission in _check_kkt)."""
    import numpy as np

    from cad import build_carrier as K

    bm_b = K._build_small_drum_1d_beam(P.SMALL_DRUM_B_HUB_EXT, -5.0, 34.0, z_eval=31.75)
    bm_a = K._build_small_drum_1d_beam(0.0, -5.0, 16.0, z_eval=13.75)
    bms = (bm_b, bm_b, bm_a, bm_a)
    id_b, phi_b, _ = K._pinned_scissor_mode(bm_b)
    cn_b = float(phi_b[id_b.index(2 * bm_b["n1"] + 2 * bm_b["i_neg"])])
    cp_b = float(phi_b[id_b.index(2 * bm_b["n1"] + 2 * bm_b["i_pos"])])
    id_a, phi_a, _ = K._pinned_scissor_mode(bm_a)
    cn_a = float(phi_a[id_a.index(2 * bm_a["n1"] + 2 * bm_a["i_neg"])])
    cp_a = float(phi_a[id_a.index(2 * bm_a["n1"] + 2 * bm_a["i_pos"])])

    rng = np.random.default_rng(42)
    a_r = rng.normal(size=(12, 12))
    k_hyp = np.diag([450.0, 1200.0, 25000.0] * 4)
    k_coupled = k_hyp + 50.0 * (a_r @ a_r.T) / 12.0
    s_t = math.sin(math.radians(P.CAPSTAN_TANGENT_DEG))

    def _assert_equilibrium(q, cd, k_mat, loads_4, gap_mm, os_sign, check_rel_beams=()):
        g_lo, g_hi = (0.0, 2.0 * gap_mm) if os_sign > 0 else ((-2.0 * gap_mm, 0.0) if os_sign < 0 else (-gap_mm, gap_mm))
        f_b_tot = np.zeros(12)
        for k in range(4):
            bm_k, k_c, k_inv, b_d, i_d, u_i0, k_bi, r_b = cd[k]
            q_b = q[3 * k:3 * k + 3]
            f_b_tot[3 * k:3 * k + 3] = r_b - k_bi @ u_i0 - k_c @ q_b
            u_i = u_i0 - k_inv @ q_b
            uf = np.zeros(bm_k["ndof"])
            for ib, dof in enumerate(b_d):
                if dof < bm_k["ndof"]:
                    uf[dof] = q_b[ib]
            for ii, dof in enumerate(i_d):
                uf[dof] = u_i[ii]
            r_base = bm_k["k_base"] @ uf
            f_ext = np.zeros(bm_k["ndof"])
            f_ext[2 * bm_k["n1"] + 2 * bm_k["i_neg"]] += loads_4[k][0]
            f_ext[2 * bm_k["n1"] + 2 * bm_k["i_pos"]] += loads_4[k][1]
            id_k, phi_k, dw_phi_k = K._pinned_scissor_mode(bm_k)
            lam_phi = 0.0
            for idx_o, (i1, i2) in enumerate(bm_k["overlap"]):
                dw = float(uf[2 * bm_k["n1"] + 2 * i2] - uf[2 * i1])
                lam = 1e6 * (max(0.0, dw - g_hi) - max(0.0, g_lo - dw))
                f_ext[2 * bm_k["n1"] + 2 * i2] -= lam
                f_ext[2 * i1] += lam
                lam_phi += lam * float(dw_phi_k[idx_o])
            assert float(np.max(np.abs((r_base - f_ext)[i_d]))) < 1e-4, (k, loads_4, os_sign)
            if k in check_rel_beams:
                fn_k = (
                    loads_4[k][0] * float(phi_k[id_k.index(2 * bm_k["n1"] + 2 * bm_k["i_neg"])])
                    + loads_4[k][1] * float(phi_k[id_k.index(2 * bm_k["n1"] + 2 * bm_k["i_pos"])])
                )
                assert abs(lam_phi - fn_k) <= 1e-2 * abs(fn_k), (k, lam_phi, fn_k)
        assert float(np.max(np.abs(k_mat @ q - f_b_tot))) < 1e-6

    # 1) TEST C: |F| <= 345 N, symmetric gap = 0.05 mm on both k_hyp and k_coupled
    lds_c = [(345.0 * s_t, 32.3 * s_t), (345.0 * (cp_a / cn_a), -345.0 - 1e-8)] * 2
    for k_mat in (k_hyp, k_coupled):
        q_p, cd_p, cv_p, vl_p = K._solve_monolithic_4beam_unilateral(
            k_mat, np.zeros(12), bms, 0.0, lds_c, 0.05, 0.0, force_bounded_qp=False,
        )
        q_q, cd_q, cv_q, vl_q = K._solve_monolithic_4beam_unilateral(
            k_mat, np.zeros(12), bms, 0.0, lds_c, 0.05, 0.0, force_bounded_qp=True,
        )
        assert cv_p is True and cv_q is True and vl_p <= 1e-9 and vl_q <= 1e-9
        assert float(np.max(np.abs(q_p - q_q))) < 1e-8
        _assert_equilibrium(q_p, cd_p, k_mat, lds_c, 0.05, 0.0)
        _assert_equilibrium(q_q, cd_q, k_mat, lds_c, 0.05, 0.0)

    # 2) Case 1: one_sided_sign = +1.0 / -1.0 / 0.0 on k_coupled (zero period-4 cycle, zero 0.040 mm violation)
    lds_1 = [
        (345.0, -345.0 * cn_b / cp_b - 1e-7),
        (100.0, -100.0 * cn_b / cp_b + 1e-7),
        (345.0, -345.0 * cn_a / cp_a - 1e-7),
        (100.0, -100.0 * cn_a / cp_a - 1e-7),
    ]
    for os_s in (+1.0, -1.0, 0.0):
        q_p, cd_p, cv_p, vl_p = K._solve_monolithic_4beam_unilateral(
            k_coupled, np.zeros(12), bms, 0.0, lds_1, 0.05, os_s, force_bounded_qp=False,
        )
        q_q, cd_q, cv_q, vl_q = K._solve_monolithic_4beam_unilateral(
            k_coupled, np.zeros(12), bms, 0.0, lds_1, 0.05, os_s, force_bounded_qp=True,
        )
        assert cv_p is True and cv_q is True and vl_p <= 1e-9 and vl_q <= 1e-9, (os_s, cv_p, cv_q, vl_p, vl_q)
        assert float(np.max(np.abs(q_p - q_q))) < 1e-8, os_s
        _assert_equilibrium(q_p, cd_p, k_coupled, lds_1, 0.05, os_s)
        _assert_equilibrium(q_q, cd_q, k_coupled, lds_1, 0.05, os_s)

    # 3) TEST D: multiscale light-loaded scissor beams (zero 59.8% silent omission on beams 2 & 3)
    for light_f, k_mat in ((1e-3, k_hyp), (1e-3, k_coupled), (1e-5, k_coupled), (1e-6, k_hyp)):
        lds_d = [(345.0, 0.0), (0.0, 345.0), (light_f, 0.0), (0.0, light_f)]
        for os_s in (+1.0, 0.0):
            q_p, cd_p, cv_p, vl_p = K._solve_monolithic_4beam_unilateral(
                k_mat, np.zeros(12), bms, 0.0, lds_d, 0.05, os_s, force_bounded_qp=False,
            )
            q_q, cd_q, cv_q, vl_q = K._solve_monolithic_4beam_unilateral(
                k_mat, np.zeros(12), bms, 0.0, lds_d, 0.05, os_s, force_bounded_qp=True,
            )
            assert cv_p is True and cv_q is True and vl_p <= 1e-9 and vl_q <= 1e-9
            assert float(np.max(np.abs(q_p - q_q))) < 1e-8
            _assert_equilibrium(q_p, cd_p, k_mat, lds_d, 0.05, os_s, check_rel_beams=(2, 3))
            _assert_equilibrium(q_q, cd_q, k_mat, lds_d, 0.05, os_s, check_rel_beams=(2, 3))


def test_hip_fea_gate_checks_bolt_x_p995_and_moment_eq_mutations():
    """NEON-R12-2 / OPUS-R12-1 / NEON-R12-3: Mutating bolt_x_pinned_landing_sigma_xx_p995_mpa,
    bolt_x_pinned_landing_stress_p995_gp_mpa, or moment_equilibrium_residual_nmm MUST flip
    hip_fea_gate_checks() to False."""
    from cad import build_hip as H

    mh_ok = {
        "voxel_mm": 2.0,
        "odd_ray_cols": 0.0,
        "vox_vol_ratio": 1.0,
        "max_constrained_abs_y_mm": P.CHASSIS_CORE_WIDTH / 2.0,
        "force_equilibrium_residual_n": 0.0,
        "moment_equilibrium_residual_nmm": 0.0,
        "pad_left_k_printed_dir_min_n_per_mm": P.ABAD_693_STIFFNESS_FLOOR_N_PER_MM + 25.0,
        "pad_right_k_printed_dir_min_n_per_mm": P.ABAD_693_STIFFNESS_FLOOR_N_PER_MM + 25.0,
        "pinned_preload_total_mm": 0.31,
        "pinned_landing_total_mm": 0.50,
        "pinned_landing_stress_gp_mpa": 9.0,
        "pinned_landing_stress_p995_gp_mpa": 4.1,
        "pinned_landing_sigma_xx_p995_mpa": 2.1,
        "pinned_landing_sigma_xx_vol_above_allow_cm3": 0.0,
        "bolt_x_pinned_preload_total_mm": 0.32,
        "bolt_x_pinned_landing_total_mm": 0.52,
        "bolt_x_pinned_landing_stress_gp_mpa": 9.5,
        "bolt_x_pinned_landing_stress_p995_gp_mpa": 4.2,
        "bolt_x_pinned_landing_sigma_xx_p995_mpa": 2.2,
        "bolt_x_pinned_landing_sigma_xx_vol_above_allow_cm3": 0.0,
        "bolt_only_pinned_preload_total_mm": 0.39,
        "bolt_only_pinned_landing_total_mm": 0.73,
        "bolt_only_pinned_landing_stress_gp_mpa": 13.5,
        "bolt_only_pinned_landing_stress_p995_gp_mpa": 5.6,
        "bolt_only_pinned_landing_sigma_xx_p995_mpa": 3.5,
        "bolt_only_pinned_landing_sigma_xx_vol_above_allow_cm3": 0.056,
        "outer_groove_offset_mm": 2.0 * P.ROPE_GROOVE_PITCH,
        "outer_groove_moment_eq_res_nmm": 0.0,
        "outer_groove_monolithic_moment_eq_res_nmm": 0.0,
        "bolt_only_outer_groove_monolithic_slip_converged": 1.0,
        "bolt_only_outer_groove_monolithic_slip_max_viol_mm": 0.0,
        "bolt_preload_min_n": 625.0,
        "max_bolt_tension_d50_sc260_landing_n": 225.0,
        "bolt_washer_stress_max_mpa": 18.34,
    }
    for k_ui in H.HIP_UPPER_INBOARD_GAP_KEYS:
        mh_ok[k_ui] = 0.72
    assert all(H.hip_fea_gate_checks(mh_ok).values()), H.hip_fea_gate_checks(mh_ok)

    for bad_k, bad_v in (
        ("bolt_x_pinned_landing_sigma_xx_p995_mpa", 50.0),
        ("bolt_x_pinned_landing_sigma_xx_p995_mpa", 999.0),
        ("bolt_x_pinned_landing_stress_p995_gp_mpa", 29.9),
        ("bolt_x_pinned_landing_stress_p995_gp_mpa", 50.0),
        ("bolt_x_pinned_landing_stress_p995_gp_mpa", 999.0),
        ("pinned_landing_stress_p995_gp_mpa", 29.9),
        ("bolt_only_pinned_landing_stress_p995_gp_mpa", 29.9),
        ("moment_equilibrium_residual_nmm", 1e-6),
        ("moment_equilibrium_residual_nmm", 1.0),
        ("outer_groove_moment_eq_res_nmm", 1e-6),
        ("outer_groove_monolithic_moment_eq_res_nmm", 1e-6),
    ):
        mut = dict(mh_ok)
        mut[bad_k] = bad_v
        assert not all(H.hip_fea_gate_checks(mut).values()), f"hip_fea_gate_checks missed {bad_k}={bad_v}"


def test_hip_centroid_matched_l_n_moment_equilibrium_r12_3():
    """NEON-R12-3 / OPUS-R13-1 / CARBON-R14-2 / NEON-R15-2 / CARBON-R15-5: Verify bearing-seat-only 3D
    centroid-matched l_n weights, 2D centroid-matched motor-pad and 6801 bearing-seat (s_rear, s_front)
    weights, work-conjugate dual projections (C_proj == f^T u and Betti symmetry, killing M7c), exact 2x2
    pad-covariance M columns, and exact rigid-body 1D beam condensation achieve full 3-axis (Mx, My, Mz)
    unit moment residual < 1e-9 N*mm on ALL base, outer-groove, and monolithic columns across hip (with and
    without stator torque), elastic-core at off-grid h = 3.0 mm (interface="both", killing M7b), and carrier
    FEA (with and without stator torque)."""
    from cad import build_carrier as K
    from cad import build_hip as H

    front = H.hip_block_front()
    m3 = H.hip_block_fea_metrics(front, voxel_mm=3.0, run_pad_checks=True, run_bolt_bcs=True)
    assert m3["force_equilibrium_residual_n"] < 1e-9, m3
    assert m3["moment_equilibrium_residual_nmm"] < 1e-9, m3
    assert m3["outer_groove_moment_eq_res_nmm"] < 1e-9, m3
    assert m3["outer_groove_monolithic_moment_eq_res_nmm"] < 1e-9, m3
    assert m3["dual_projection_work_conjugacy_res_mm_per_n"] < 1e-12, m3
    assert m3["dual_projection_betti_asym_mm_per_n"] < 1e-9, m3

    # CARBON-R14-2: Also verify include_stator_torque=False branch checks Mx == -C to < 1e-9 N*mm at h=3.0:
    m3_not = H.hip_block_fea_metrics(
        front, voxel_mm=3.0, include_stator_torque=False, run_pad_checks=False, run_bolt_bcs=False,
    )
    assert m3_not["force_equilibrium_residual_n"] < 1e-9, m3_not
    assert m3_not["moment_equilibrium_residual_nmm"] < 1e-9, m3_not
    assert m3_not["dual_projection_work_conjugacy_res_mm_per_n"] < 1e-12, m3_not
    assert m3_not["dual_projection_betti_asym_mm_per_n"] < 1e-9, m3_not

    # NEON-R15-2 / CARBON-R15-5: Off-grid h = 3.0 mm (za / 3.0 = -11.667) with interface="both" breaks Z
    # lattice reflection symmetry so reverting 6801 (Y, Z) weights (M7b) or dual projection (M7c) fails:
    me3 = H.hip_block_elastic_core_fea_metrics(front, voxel_mm=3.0, interface="both")
    assert me3["elastic_force_equilibrium_residual_n"] < 1e-9, me3
    assert me3["elastic_moment_equilibrium_residual_nmm"] < 1e-9, me3
    assert me3["elastic_outer_groove_cdx_moment_eq_res_nmm"] < 1e-9, me3
    assert me3["elastic_dual_projection_work_conjugacy_res_mm_per_n"] < 1e-12, me3
    assert me3["elastic_dual_projection_betti_asym_mm_per_n"] < 1e-9, me3
    assert me3["elastic_bolt_only_force_equilibrium_residual_n"] < 1e-9, me3
    assert me3["elastic_bolt_only_moment_equilibrium_residual_nmm"] < 1e-9, me3
    assert me3["elastic_bolt_only_outer_groove_cdx_moment_eq_res_nmm"] < 1e-9, me3
    assert me3["elastic_bolt_only_dual_projection_work_conjugacy_res_mm_per_n"] < 1e-12, me3
    assert me3["elastic_bolt_only_dual_projection_betti_asym_mm_per_n"] < 1e-9, me3

    car_fl = K.carrier_front(1)
    mc25 = K.joint_b_strut_metrics(car_fl, voxel_mm=2.5, side=1)
    assert mc25["moment_equilibrium_residual_nmm"] < 1e-9, mc25
    assert mc25["boss_moment_eq_xz_res_nmm"] < 1e-9, mc25
    assert mc25["outer_groove_coupled_moment_eq_res_nmm"] < 1e-9, mc25
    mc25_not = K.joint_b_strut_metrics(car_fl, voxel_mm=2.5, side=1, include_stator_torque=False)
    assert mc25_not["moment_equilibrium_residual_nmm"] < 1e-9, mc25_not


def test_pinned_free_pin_centering_and_primal_alignment_r13_1():
    """NEON-R13-1: Free pinned beams (abs(f_null) <= 1e-12) must NEVER falsely clamp flush to a wall when
    0 not in [a_lo, a_hi] and MUST receive primal alpha_d alignment, guaranteeing conv=True (viol <= 1e-12)
    with zero spurious scissor contact reaction lam_phi on well-conditioned (cond=100, lo_ev=5..10) SPD
    systems across both force_bounded_qp=False and True."""
    import numpy as np

    from cad import build_carrier as K

    bm_b = K._build_small_drum_1d_beam(P.SMALL_DRUM_B_HUB_EXT, -5.0, 34.0, z_eval=31.75)
    bm_a = K._build_small_drum_1d_beam(0.0, -5.0, 16.0, z_eval=13.75)
    bms = (bm_b, bm_b, bm_a, bm_a)
    id_a, phi_a, dw_phi_a = K._pinned_scissor_mode(bm_a)
    cn_a = float(phi_a[id_a.index(2 * bm_a["n1"] + 2 * bm_a["i_neg"])])
    cp_a = float(phi_a[id_a.index(2 * bm_a["n1"] + 2 * bm_a["i_pos"])])

    rng = np.random.default_rng(1337)
    _ = rng.normal(size=(12, 12))
    u_svd, _, _ = np.linalg.svd(rng.normal(size=(12, 12)))
    lds = [(345.0, -100.0), (1e-5, 0.0), (-345.0, 345.0 * cn_a / cp_a), (0.0, -1e-7)]

    for lo_ev, cond in ((10.0, 100.0), (5.0, 100.0), (10.0, 1e5)):
        k_mat = u_svd @ np.diag(np.geomspace(lo_ev, lo_ev * cond, 12)) @ u_svd.T
        for qp in (False, True):
            q, cd, conv, viol = K._solve_monolithic_4beam_unilateral(
                k_mat, np.zeros(12), bms, 0.0, lds, 0.05, 0.0, force_bounded_qp=qp,
            )
            assert conv is True and viol <= 1e-12, (lo_ev, cond, qp, conv, viol)
            bm_k, _kc, k_inv, b_d, i_d, u_i0, _kbi, _rb = cd[2]
            u_i = u_i0 - k_inv @ q[6:9]
            uf = np.zeros(bm_k["ndof"])
            for ib, dof in enumerate(b_d):
                if dof < bm_k["ndof"]:
                    uf[dof] = q[6 + ib]
            for ii, dof in enumerate(i_d):
                uf[dof] = u_i[ii]
            dws = [float(uf[2 * bm_k["n1"] + 2 * i2] - uf[2 * i1]) for i1, i2 in bm_k["overlap"]]
            # Centered inside open clearance (-0.05, +0.05) with zero spurious contact reaction:
            assert min(dws) > -0.049 and max(dws) < 0.049, (lo_ev, cond, qp, min(dws), max(dws))
            lam_phi = sum(
                1e6 * (max(0.0, dw - 0.05) - max(0.0, -0.05 - dw)) * float(dw_phi_a[idx])
                for idx, dw in enumerate(dws)
            )
            assert abs(lam_phi) <= 1e-12, (lo_ev, cond, qp, lam_phi)

    # Direct _solve_dual_active_set_qp free_pins centering check when 0 not in [a_lo, a_hi]:
    # b = [1.0, 1.0], d0 = [3.0, 3.0], gap = 0.05 -> feasible alpha in [-3.05, -2.95], midpoint = -3.0 (NOT -2.95!).
    lam_f, alpha_f, w_f, conv_f, wv_f = K._solve_dual_active_set_qp(
        np.eye(2), np.eye(2), np.array([3.0, 3.0]), np.array([[1.0], [1.0]]), np.array([0.0]),
        [[0, 1]], [(0, 0, 0), (0, 1, 1)], [0], -0.05, 0.05, 0.05,
    )
    assert conv_f is True and wv_f == 0.0 and w_f.tolist() == [0, 0] and np.allclose(lam_f, 0.0)
    assert alpha_f[0] == pytest.approx(-3.0, abs=1e-12), alpha_f


def test_dual_active_set_cycle_exit_restores_best_dual_r13_2():
    """NEON-R13-2: When Dual Active-Set cycle detection (w_key in seen_w) sets dual_conv=True because
    best_dual[0] <= 1e-11, it MUST restore best_dual cleanly instead of returning the cycling iterate."""
    import numpy as np

    from cad import build_carrier as K

    g_lo, g_hi, gap_mm = -0.05, 0.05, 0.05
    # Step 0: w=[0,0], worst_v=2e-12 <= 1e-11 -> recorded as best_dual.
    # Step 1: w=[+1,0], worst_v=1e-2 -> w_next=[+1,+1].
    # Step 2: w=[+1,+1], lam_star[1]<0 -> drops j=1 back to w=[+1,0].
    # Step 3: w=[+1,0], worst_v=1e-2 -> w_next=[+1,+1] in seen_w! Must restore Step 0 best_dual, not Step 3.
    d0 = np.array([g_hi + 2e-12, g_hi + 1e-12], dtype=float)
    a_c = np.array([[1e-10, 2e-10], [2e-10, 1e-9]], dtype=float)
    g_sym = np.array([[1e-10, -0.5], [-0.5, 1e-9]], dtype=float)
    lam_d, alpha_d, w_sign, dual_conv, worst_v = K._solve_dual_active_set_qp(
        a_c, g_sym, d0, np.zeros((2, 0)), np.zeros(0), [],
        [(0, 0, 0), (0, 1, 1)], [], g_lo, g_hi, gap_mm,
    )
    assert dual_conv is True
    assert w_sign.tolist() == [0, 0], w_sign
    assert np.allclose(lam_d, 0.0), lam_d
    assert len(alpha_d) == 0
    assert worst_v == pytest.approx(2e-12, rel=1e-4), worst_v


def test_dual_active_set_qp_free_pin_pinch_and_zero_leverage_r15():
    """NEON-R14-1 & CARBON-R14-1:
    1. End-to-end 1-ulp balanced-strand free pin (1e-15 < |f_null| <= 1e-12) entering Dual Active-Set
       must NEVER clamp flush to a bore wall across force_bounded_qp=False and True.
    2. Zero/sub-threshold load two-wall pinch (a_lo > a_hi) must converge cleanly (dual_conv=True,
       worst_v <= 1e-12, B^T lam == 0) across deterministic cases and 300 randomized SPD QPs including
       coupling-induced mid-solve pinch and -1e-15 <= fn_p < 0.
    3. Zero-leverage active contacts (abs(b_mat_d[jj, p]) <= 1e-12) must not enter eq_pins or raise
       LinAlgError."""
    import numpy as np

    from cad import build_carrier as K

    bm_b = K._build_small_drum_1d_beam(P.SMALL_DRUM_B_HUB_EXT, -5.0, 34.0, z_eval=31.75)
    bm_a = K._build_small_drum_1d_beam(0.0, -5.0, 16.0, z_eval=13.75)
    id_b, phi_b, _ = K._pinned_scissor_mode(bm_b)
    cn_b = float(phi_b[id_b.index(2 * bm_b["n1"] + 2 * bm_b["i_neg"])])
    cp_b = float(phi_b[id_b.index(2 * bm_b["n1"] + 2 * bm_b["i_pos"])])
    id_a, phi_a, _ = K._pinned_scissor_mode(bm_a)
    cn_a = float(phi_a[id_a.index(2 * bm_a["n1"] + 2 * bm_a["i_neg"])])
    cp_a = float(phi_a[id_a.index(2 * bm_a["n1"] + 2 * bm_a["i_pos"])])

    # 1. End-to-end 1-ulp balanced-strand free pin (|f_null| = 7.11e-15 <= 1e-12):
    rng42 = np.random.default_rng(42)
    a_r = rng42.normal(size=(12, 12))
    k_coupled = np.diag([450.0, 1200.0, 25000.0] * 4) + 50.0 * (a_r @ a_r.T) / 12.0
    fa_m1 = float(np.nextafter(345.0 * cn_a / cp_a, -np.inf))
    assert 1e-15 < abs(-345.0 * cn_a + fa_m1 * cp_a) <= 1e-12
    lds_1ulp = [(345.0 * cp_b / cn_b + 1e-9, -345.0), (345.0, -32.3), (-345.0, fa_m1), (0.0, 0.0)]
    for qp in (False, True):
        q, cd, conv, viol = K._solve_monolithic_4beam_unilateral(
            k_coupled, np.zeros(12), (bm_b, bm_b, bm_a, bm_a), 0.0, lds_1ulp, 0.05, 0.0, force_bounded_qp=qp,
        )
        assert conv is True and viol <= 1e-12, (qp, conv, viol)
        bm_k, _kc, k_inv, b_d, i_d, u_i0, _kbi, _rb = cd[2]
        uf = np.zeros(bm_k["ndof"])
        for ib, dof in enumerate(b_d):
            if dof < bm_k["ndof"]:
                uf[dof] = q[6 + ib]
        for ii, dof in enumerate(i_d):
            uf[dof] = (u_i0 - k_inv @ q[6:9])[ii]
        dws2 = [float(uf[2 * bm_k["n1"] + 2 * i2] - uf[2 * i1]) for i1, i2 in bm_k["overlap"]]
        assert min(dws2) > -1e-4 and max(dws2) < 1e-4, (qp, min(dws2), max(dws2))

    # 2a. Deterministic two-wall pinch across fn in {0, +-5e-16, +-1e-13}:
    a_c2 = np.array([[2e-4, 5e-5], [5e-5, 2e-4]])
    d0_2 = np.array([-0.08, 0.08])
    b_mat_2 = np.array([[0.10], [0.80]])
    for fn_v in (0.0, -5e-16, 5e-16, -1e-13, 1e-13):
        lam, alpha, w, conv, wv = K._solve_dual_active_set_qp(
            a_c2, a_c2, d0_2, b_mat_2, np.array([fn_v]), [[0, 1]],
            [(0, 0, 0), (0, 1, 1)], [0], -0.05, 0.05, 0.05,
        )
        assert conv is True and wv <= 1e-12 and w.tolist() == [-1, 1], (fn_v, conv, wv, w)
        assert abs(float((b_mat_2.T @ lam)[0])) <= 1e-14, (fn_v, lam)
        dw_chk = d0_2 - a_c2 @ lam + b_mat_2 @ alpha
        assert np.allclose(dw_chk, [-0.05, 0.05], atol=1e-12), (fn_v, dw_chk)

    # 2b. Randomized strictly-convex SPD QP sweep up to m=24 / 4 pinned beams with tight production KKT tolerances:
    rng = np.random.default_rng(1515)
    for fn_list, gap, reg, st_per_b in (
        ([0.0, 100.0], 0.05, 0.0, 2),
        ([0.0, 0.0], 0.005, 1e-6, 3),
        ([0.0, 0.0, 100.0, -80.0], 0.05, 0.0, 4),
        ([0.0, 2e-12, 100.0, -80.0], 0.005, 1e-6, 6),
        ([-5e-16, 100.0], 0.05, 0.0, 2),
        ([-1e-13, 100.0], 0.05, 1e-6, 2),
    ):
        n_b = len(fn_list)
        m = st_per_b * n_b
        fn_vec = np.array(fn_list, dtype=float)
        fn_zero = np.where(np.abs(fn_vec) <= 1e-12, 0.0, fn_vec)
        for _ in range(40):
            g_rand = rng.normal(size=(m, m))
            g_sym = 0.5 * (g_rand @ g_rand.T + (g_rand @ g_rand.T).T) + 1e-4 * np.eye(m)
            a_c = g_sym + reg * np.eye(m)
            d0 = rng.normal(scale=10.0, size=m)
            b_mat = np.zeros((m, n_b))
            b_idx, pairs = [], []
            for p in range(n_b):
                idxs = list(range(st_per_b * p, st_per_b * (p + 1)))
                b_idx.append(idxs)
                for jj in idxs:
                    b_mat[jj, p] = float(rng.choice([-1.0, 1.0]) * rng.uniform(0.1, 2.0))
                    pairs.append((p, jj, jj))
            lam, alpha, w, conv, _wv = K._solve_dual_active_set_qp(
                a_c, g_sym, d0, b_mat, fn_vec, b_idx, pairs,
                list(range(n_b)), -gap, gap, gap,
            )
            dw = d0 - a_c @ lam + b_mat @ alpha
            assert conv is True
            assert float(np.max(np.maximum(0.0, np.maximum(dw - gap, -gap - dw)))) <= 1e-9
            eq_err = np.abs(b_mat.T @ lam - fn_zero)
            canc_tol = 1e-12 * np.sum(np.abs(b_mat * lam[:, None]), axis=0)
            assert np.all(eq_err <= np.maximum(np.maximum(2e-12, 1e-6 * np.abs(fn_zero)), canc_tol))
            assert float(np.max(np.maximum(0.0, -w * lam))) <= 1e-12

    # 3. Zero-leverage active contact (no LinAlgError, exact KKT & centered free pin even when d0[1] != 0):
    for d0_1, alpha_ex in ((0.0, 0.0), (3.0, -3.0)):
        lam_z, alpha_z, w_z, conv_z, wv_z = K._solve_dual_active_set_qp(
            np.eye(2), np.eye(2), np.array([0.08, d0_1]), np.array([[0.0], [1.0]]), np.array([0.0]),
            [[0, 1]], [(0, 0, 0), (0, 1, 1)], [0], -0.05, 0.05, 0.05,
        )
        assert conv_z is True and wv_z == 0.0 and w_z.tolist() == [1, 0], (d0_1, conv_z, wv_z, w_z)
        assert np.allclose(lam_z, [0.03, 0.0], atol=1e-12) and np.allclose(alpha_z, [alpha_ex], atol=1e-12)


def test_centroid_matched_weights_svd_tilted_subspaces_r15():
    """CARBON-R14-3 / CARBON-R15-2 / OPUS-R15-1: _centroid_matched_weights must use rank-revealing SVD
    subspace projection with scale-relative affine/centroid tolerances so tilted collinear/coplanar sets
    (including shifted coordinates that kill C1 rank=d), large-scale anisotropic interior targets, and
    micro-scale interior targets converge cleanly, while targets outside the affine hull or just outside
    the convex hull (killing C4) raise ValueError with explicit root-cause messages."""
    import numpy as np

    from cad import build_carrier as K

    # Tilted 1D line in 2D:
    t = np.linspace(-2.0, 5.0, 12)
    pts_1d2d = np.column_stack([t, 2.5 * t - 1.3])
    tgt_1d2d = np.array([1.2, 2.5 * 1.2 - 1.3])
    w1 = K._centroid_matched_weights(pts_1d2d, tgt_1d2d)
    assert w1.sum() == pytest.approx(1.0, abs=1e-13) and float(w1.min()) > 0.0
    assert float(np.linalg.norm(w1 @ pts_1d2d - tgt_1d2d)) < 1e-12

    # Tilted 1D line in 3D, including +3.0 and +10.0 translations (deterministically kills C1 rank=d):
    for off in (0.0, 3.0, 10.0):
        pts_1d3d = np.column_stack([t + off, -0.8 * t + 2.0 + off, 1.4 * t - 0.5 - off])
        tgt_1d3d = np.array([0.7 + off, -0.8 * 0.7 + 2.0 + off, 1.4 * 0.7 - 0.5 - off])
        w13 = K._centroid_matched_weights(pts_1d3d, tgt_1d3d)
        assert w13.sum() == pytest.approx(1.0, abs=1e-13) and float(w13.min()) > 0.0
        assert float(np.linalg.norm(w13 @ pts_1d3d - tgt_1d3d)) < 1e-12

    # Tilted 2D plane in 3D:
    gx, gy = np.meshgrid(np.linspace(-3.0, 4.0, 5), np.linspace(-2.0, 5.0, 5))
    pts_2d3d = np.column_stack([gx.ravel(), gy.ravel(), 0.7 * gx.ravel() - 1.2 * gy.ravel() + 5.0])
    tgt_2d3d = np.array([1.1, 0.8, 0.7 * 1.1 - 1.2 * 0.8 + 5.0])
    w2 = K._centroid_matched_weights(pts_2d3d, tgt_2d3d)
    assert w2.sum() == pytest.approx(1.0, abs=1e-13) and float(w2.min()) > 0.0
    assert float(np.linalg.norm(w2 @ pts_2d3d - tgt_2d3d)) < 1e-12

    # CARBON-R15-2: Large-scale anisotropic interior convex combination (s_max > 1e4, s_2 < 1e-12 * s_max):
    pts_large = np.array([[1e4, 4e-9], [-1e4, 4e-9], [0.0, -8e-9]])
    tgt_large = 0.4 * pts_large[0] + 0.4 * pts_large[1] + 0.2 * pts_large[2]
    w_lg = K._centroid_matched_weights(pts_large, tgt_large)
    assert w_lg.sum() == pytest.approx(1.0, abs=1e-13) and float(w_lg.min()) > 0.0
    assert float(np.linalg.norm(w_lg @ pts_large - tgt_large)) < 1e-8

    # CARBON-R15-2: Micro-scale (s_max ~ 1e-6) valid interior point converges to relative machine precision:
    pts_small = np.array([[-1e-6, 0.0], [1e-6, 0.0]])
    tgt_small_in = np.array([3e-7, 0.0])
    w_sm = K._centroid_matched_weights(pts_small, tgt_small_in)
    assert np.allclose(w_sm, [0.35, 0.65], atol=1e-12)
    assert float(np.linalg.norm(w_sm @ pts_small - tgt_small_in)) < 1e-18

    # Degenerate constant point cluster:
    pts_pt = np.tile(np.array([1.0, -2.0, 3.0]), (4, 1))
    w_pt = K._centroid_matched_weights(pts_pt, np.array([1.0, -2.0, 3.0]))
    assert np.allclose(w_pt, 0.25)

    # Targets outside affine hull MUST raise ValueError("... outside affine hull ..."):
    for pts_bad, tgt_bad in (
        (pts_1d2d, tgt_1d2d + np.array([0.0, 0.1])),
        (pts_2d3d, tgt_2d3d + np.array([0.0, 0.0, 0.1])),
        (pts_small, np.array([0.0, 5e-11])),
    ):
        with pytest.raises(ValueError, match="outside affine hull"):
            K._centroid_matched_weights(pts_bad, tgt_bad)

    # Targets outside convex hull MUST raise ValueError with explicit root-cause messages:
    # (a) 3D tetrahedron target 1e-2 outside z=0 face has min_w > 0 after Newton stops, so ONLY the
    #     err > tol_aff guard catches it (deterministically kills OPUS-R15-1 mutant C4):
    pts_tet = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    for pts_bad, tgt_bad in (
        (pts_tet, np.array([0.3, 0.3, -0.01])),
        (pts_2d3d, np.array([10.0, 0.0, 0.7 * 10.0 + 5.0])),
    ):
        with pytest.raises(ValueError, match="centroid weight matching failed"):
            K._centroid_matched_weights(pts_bad, tgt_bad)
    for pts_bad, tgt_bad in (
        (pts_1d2d, np.array([6.0, 2.5 * 6.0 - 1.3])),
        (pts_1d2d, np.array([5.001, 2.5 * 5.001 - 1.3])),
    ):
        with pytest.raises(ValueError, match="singular centroid-matching Hessian|centroid weight matching failed"):
            K._centroid_matched_weights(pts_bad, tgt_bad)

    with pytest.raises(ValueError, match="outside degenerate point centroid"):
        K._centroid_matched_weights(pts_pt, np.array([1.0, -2.0, 3.1]))


def test_pinned_free_pin_kills_solve_step_and_al_warmstart_mutants_r15():
    """OPUS-R14-2: Targeted regression pinning BOTH free-pin centring sites in _solve_monolithic_4beam_unilateral:
      - _solve_step free-pin centring (M2: deleting it clamps free pinned beams flush at +0.025 mm),
      - AL-QP warm-start midpoint alpha_s[p] = 0.5*(a_lo+a_hi) (M4: deleting it clamps beam 0 flush at +0.025 mm),
    plus exact one-sided gap centering in _solve_dual_active_set_qp."""
    import numpy as np

    from cad import build_carrier as K

    bm_b = K._build_small_drum_1d_beam(P.SMALL_DRUM_B_HUB_EXT, -5.0, 34.0, z_eval=31.75)
    bm_a = K._build_small_drum_1d_beam(0.0, -5.0, 16.0, z_eval=13.75)
    bms = (bm_b, bm_b, bm_a, bm_a)
    id_b, phi_b, _ = K._pinned_scissor_mode(bm_b)
    cn_b = float(phi_b[id_b.index(2 * bm_b["n1"] + 2 * bm_b["i_neg"])])
    cp_b = float(phi_b[id_b.index(2 * bm_b["n1"] + 2 * bm_b["i_pos"])])
    id_a, phi_a, _ = K._pinned_scissor_mode(bm_a)
    cn_a = float(phi_a[id_a.index(2 * bm_a["n1"] + 2 * bm_a["i_neg"])])
    cp_a = float(phi_a[id_a.index(2 * bm_a["n1"] + 2 * bm_a["i_pos"])])

    def _beam_dws(q_vec, cd_list, k_idx):
        bm_k, _kc, k_inv, b_d, i_d, u_i0, _kbi, _rb = cd_list[k_idx]
        uf = np.zeros(bm_k["ndof"])
        for ib, dof in enumerate(b_d):
            if dof < bm_k["ndof"]:
                uf[dof] = q_vec[3 * k_idx + ib]
        u_i = u_i0 - k_inv @ q_vec[3 * k_idx:3 * k_idx + 3]
        for ii, dof in enumerate(i_d):
            uf[dof] = u_i[ii]
        return [float(uf[2 * bm_k["n1"] + 2 * i2] - uf[2 * i1]) for i1, i2 in bm_k["overlap"]]

    # 1. Minimal coupled 4-beam case (kills M2 across both PDAS and force_bounded_qp=True):
    km_c = np.diag([40.0, 40.0, 25000.0] * 4)
    km_c[0, 3] = km_c[3, 0] = 20.0
    km_c[1, 4] = km_c[4, 1] = -20.0
    km_c[6, 9] = km_c[9, 6] = 20.0
    rhs_c = np.zeros(12)
    rhs_c[0], rhs_c[1], rhs_c[6], rhs_c[7] = 200.0, -200.0, -200.0, 200.0
    lds_c = [(-345.0, 345.0 * cn_b / cp_b), (345.0, -100.0), (-345.0, 345.0 * cn_a / cp_a), (345.0, -100.0)]
    for qp in (False, True):
        q_c, cd_c, cv_c, vl_c = K._solve_monolithic_4beam_unilateral(
            km_c, rhs_c, bms, 0.0, lds_c, 0.025, 0.0, force_bounded_qp=qp,
        )
        assert cv_c is True and vl_c <= 1e-12, (qp, cv_c, vl_c)
        d0 = _beam_dws(q_c, cd_c, 0)
        assert min(min(d0) - (-0.025), 0.025 - max(d0)) == pytest.approx(0.025, abs=1e-6), (qp, min(d0), max(d0))

    # 2. Deterministic coupled AL-QP warm-start case (kills BOTH M2 and M4 with full 0.025 mm flush clamp):
    rng = np.random.default_rng(7)
    km_74 = rhs_74 = lds_74 = None
    gap_74 = os_74 = 0.0
    for trial in range(75):
        u_s, _, _ = np.linalg.svd(rng.normal(size=(12, 12)))
        lo = float(10.0 ** rng.uniform(0.5, 2.5))
        cond = float(10.0 ** rng.uniform(1.0, 3.0))
        km_t = u_s @ np.diag(np.geomspace(lo, lo * cond, 12)) @ u_s.T
        rhs_t = rng.normal(scale=500.0, size=12)
        gap_t = float(rng.choice([0.005, 0.025, 0.05]))
        os_t = float(rng.choice([0.0, 1.0, -1.0]))
        f0, f2 = float(rng.uniform(-345.0, 345.0)), float(rng.uniform(-345.0, 345.0))
        f1a, f1b = float(rng.uniform(-345.0, 345.0)), float(rng.uniform(-345.0, 345.0))
        f3a, f3b = float(rng.uniform(-345.0, 345.0)), float(rng.uniform(-345.0, 345.0))
        if trial == 74:
            km_74, rhs_74, gap_74, os_74 = km_t, rhs_t, gap_t, os_t
            lds_74 = [(f0, -f0 * cn_b / cp_b), (f1a, f1b), (f2, -f2 * cn_a / cp_a), (f3a, f3b)]
    assert km_74 is not None and rhs_74 is not None and lds_74 is not None
    assert gap_74 == pytest.approx(0.025) and os_74 == 0.0
    for qp in (False, True):
        q_74, cd_74, cv_74, vl_74 = K._solve_monolithic_4beam_unilateral(
            km_74, rhs_74, bms, 0.0, lds_74, gap_74, os_74, force_bounded_qp=qp,
        )
        assert cv_74 is True and vl_74 <= 1e-11, (qp, cv_74, vl_74)
        for k_free in (0, 2):
            dk = _beam_dws(q_74, cd_74, k_free)
            margin_k = min(min(dk) - (-gap_74), gap_74 - max(dk))
            assert margin_k == pytest.approx(gap_74, abs=1e-6), (qp, k_free, min(dk), max(dk), margin_k)

    # 2b. Deterministic diagonal 1-free-beam AL-QP warm-start case (kills M2/M4 alpha_s=0.0 cleanly even
    # under symmetrized Cholesky k_sys0, clamping beam 0 flush to margin=0.000 vs centered 0.025 mm):
    km_m2 = np.diag([400.0, 400.0, 25000.0] * 4)
    rhs_m2 = np.zeros(12)
    rhs_m2[0], rhs_m2[1] = 400.0, -400.0
    lds_m2 = [(-345.0, 345.0 * cn_b / cp_b), (0.0, 0.0), (0.0, 0.0), (0.0, 0.0)]
    q_m2, cd_m2, cv_m2, vl_m2 = K._solve_monolithic_4beam_unilateral(
        km_m2, rhs_m2, bms, 0.0, lds_m2, 0.025, 0.0, force_bounded_qp=True,
    )
    assert cv_m2 is True and vl_m2 <= 1e-12, (cv_m2, vl_m2)
    d_m2 = _beam_dws(q_m2, cd_m2, 0)
    assert min(min(d_m2) + 0.025, 0.025 - max(d_m2)) == pytest.approx(0.025, abs=1e-6), (min(d_m2), max(d_m2))

    # 3. Direct one-sided asymmetric bore gap [0, 0.05] & [-0.05, 0] midpoint centering:
    for g_lo, g_hi in ((0.0, 0.05), (-0.05, 0.0)):
        lam_o, alpha_o, w_o, conv_o, wv_o = K._solve_dual_active_set_qp(
            np.eye(2), np.eye(2), np.array([1.5, 1.5]), np.array([[1.0], [1.0]]), np.array([0.0]),
            [[0, 1]], [(0, 0, 0), (0, 1, 1)], [0], g_lo, g_hi, 0.025,
        )
        assert conv_o is True and wv_o == 0.0 and w_o.tolist() == [0, 0] and np.allclose(lam_o, 0.0)
        dw_o = np.array([1.5, 1.5]) + alpha_o[0]
        assert min(float(dw_o.min()) - g_lo, g_hi - float(dw_o.max())) == pytest.approx(0.025, abs=1e-12)


def test_dual_active_set_qp_r16_guards_and_mutations():
    """NEON-R15-1 / CARBON-R15-1/3/5 / OPUS-R15-1/4/5: Direct regression tests pinning EVERY R15/R16
    Dual Active-Set QP guard and real-beam symmetrization fix:
      1. Force-supporting contact guard (pin_sup_counts <= 1): both pinched hard non-convergence
         (Case A / CARBON-R15-1) and unpinched silent-orphan (Case B / NEON-R15-1).
      2. Exact _free_alpha_bounds endpoints (CARBON-R15-3): direct large-|alpha| pinch check plus
         end-to-end Trial 229 on real Small Drum B/A beams across force_bounded_qp=False and True.
      3. Empty/zero-leverage pinned beam guards E1-E3 (OPUS-R15-4).
      4. Unified zero-load pinch partner addition (M4b/D6), zero-load same-sign release (M4c/D5),
         multiscale drop_tol glob_cap (D11), and primal zero-leverage act_p filter (M5b).
      5. Decoupled uncontacted k_theta > 0 beam solve keeping condensed G symmetric to < 1e-13
         so cond=1e6 forced-DAS real-beam solves are never spuriously rejected (OPUS-R15-5)."""
    import numpy as np

    from cad import build_carrier as K

    # 1a. CARBON-R15-1 / NEON-R15-1 Case A: 2-contact pinched loaded beam under Bland 1e-15 tie-break:
    a_c_a = np.array([[1.0, 0.0, -0.8], [0.0, 1.0, 0.8], [-0.8, 0.8, 1.35]])
    for fn_val, sc in ((-1e-11, 5e3), (-1e-9, 5e5), (-1e-6, 5e8)):
        d0_a = np.array([-sc, sc, 1.9 * sc])
        lam, alpha, w, conv, wv = K._solve_dual_active_set_qp(
            a_c_a, a_c_a, d0_a, np.array([[1.0], [1.0], [0.0]]), np.array([fn_val]),
            [[0, 1]], [(0, 0, 0), (0, 1, 1), (1, 0, 0)], [0], -0.05, 0.05, 0.05,
        )
        assert conv is True and wv <= 1e-11, (fn_val, conv, wv, w)
        assert w[0] != 0 or w[1] != 0, (fn_val, w)
        canc = 1e-12 * (abs(float(lam[0])) + abs(float(lam[1])))
        assert abs(float(lam[0] + lam[1]) - fn_val) <= max(1e-13, 1e-6 * abs(fn_val), canc)

    # 1b. NEON-R15-1 Case B: Pinched loaded beam (fn=2e-12) un-pinching into single supporting contact
    # (old pin_counts_nz <= 1 guard dropped the supporting contact first and silently returned w=[0,0,1]):
    a_c_b = np.array([[1.0, 0.0, 0.4], [0.0, 1.0, -0.4], [0.4, -0.4, 0.4]])
    d0_b = np.array([400.0, -400.0, 400.05])
    lam_b, _alp_b, w_b, conv_b, wv_b = K._solve_dual_active_set_qp(
        a_c_b, a_c_b, d0_b, np.array([[1.0], [1.0], [0.0]]), np.array([2e-12]),
        [[0, 1]], [(0, 0, 0), (0, 1, 1), (1, 0, 0)], [0], -0.05, 0.05, 0.05,
    )
    assert conv_b is True and wv_b <= 1e-11, (conv_b, wv_b, w_b)
    assert any(w_b[jj] != 0 and w_b[jj] * 2e-12 > 0 for jj in (0, 1)), (w_b, lam_b)
    assert abs(float(lam_b[0] + lam_b[1]) - 2e-12) <= 1e-13, lam_b

    # 2a. CARBON-R15-3 direct _free_alpha_bounds exact endpoints at |alpha| ~ 5000:
    # Contact 0 has exact tight bounds a_hi = 5000.0, a_lo = 5000.0 + 1e-10 (pinched: a_lo_max > a_hi_min);
    # Contact 1 has 10x larger |b| and sits 1e-9 wider (inside 1e-12 * 5000 = 5e-9 tie window).
    # Tie-breaker must NOT overwrite exact (a_lo_max, a_hi_min) or falsify a_lo > a_hi!
    b_fab = np.array([[1.0], [10.0], [1.0]])
    d_fab = np.array([0.05 - 5000.0, 0.05 - 10.0 * (5000.0 + 1e-9), -0.05 - (5000.0 + 1e-10)])
    a_lo_f, _jl, _sl, a_hi_f, _jh, _sh = K._free_alpha_bounds(0, d_fab, [[0, 1, 2]], b_fab, -0.05, 0.05)
    assert a_lo_f > a_hi_f, (a_lo_f, a_hi_f)
    assert a_hi_f == pytest.approx(5000.0, abs=1e-12)
    assert a_lo_f == pytest.approx(5000.0 + 1e-10, abs=1e-12)

    # 2b. CARBON-R15-3 end-to-end Trial 229 on real bm_b / bm_a Small Drum beams (qp=False and True):
    bm_b = K._build_small_drum_1d_beam(P.SMALL_DRUM_B_HUB_EXT, -5.0, 34.0, z_eval=31.75)
    bm_a = K._build_small_drum_1d_beam(0.0, -5.0, 16.0, z_eval=13.75)
    bms = (bm_b, bm_b, bm_a, bm_a)
    id_b, phi_b, _ = K._pinned_scissor_mode(bm_b)
    cn_b = float(phi_b[id_b.index(2 * bm_b["n1"] + 2 * bm_b["i_neg"])])
    cp_b = float(phi_b[id_b.index(2 * bm_b["n1"] + 2 * bm_b["i_pos"])])
    id_a, phi_a, _ = K._pinned_scissor_mode(bm_a)
    cn_a = float(phi_a[id_a.index(2 * bm_a["n1"] + 2 * bm_a["i_neg"])])
    cp_a = float(phi_a[id_a.index(2 * bm_a["n1"] + 2 * bm_a["i_pos"])])
    rng999 = np.random.default_rng(999)
    km_229 = rhs_229 = lds_229 = None
    gap_229 = os_229 = 0.0
    for t in range(230):
        u_s, _, _ = np.linalg.svd(rng999.normal(size=(12, 12)))
        lo = float(10.0 ** rng999.uniform(0.5, 2.5))
        cond = float(10.0 ** rng999.uniform(1.0, 4.0))
        km_t = u_s @ np.diag(np.geomspace(lo, lo * cond, 12)) @ u_s.T
        km_t = 0.5 * (km_t + km_t.T)
        rhs_t = rng999.normal(scale=float(10.0 ** rng999.uniform(2.0, 5.0)), size=12)
        gap_t = float(rng999.choice([0.005, 0.025, 0.05]))
        os_t = float(rng999.choice([0.0, 1.0, -1.0]))
        lds_t = []
        for cn, cp in ((cn_b, cp_b), (cn_b, cp_b), (cn_a, cp_a), (cn_a, cp_a)):
            mode = int(rng999.choice([0, 1, 2]))
            if mode == 0:
                f0 = float(rng999.uniform(-345.0, 345.0))
                df = float(rng999.choice([-1e-9, -2e-12, -1.1e-12, 1.1e-12, 2e-12, 1e-9]))
                lds_t.append((f0, (-f0 * cn + df) / cp))
            elif mode == 1:
                f0 = float(rng999.uniform(-345.0, 345.0))
                lds_t.append((f0, -f0 * cn / cp))
            else:
                lds_t.append((float(rng999.uniform(-345.0, 345.0)), float(rng999.uniform(-345.0, 345.0))))
        if t == 229:
            km_229, rhs_229, lds_229, gap_229, os_229 = km_t, rhs_t, lds_t, gap_t, os_t
    assert km_229 is not None and rhs_229 is not None and lds_229 is not None
    for qp in (False, True):
        _, _, cv_229, vl_229 = K._solve_monolithic_4beam_unilateral(
            km_229, rhs_229, bms, 0.0, lds_229, gap_229, os_229, force_bounded_qp=qp,
        )
        assert cv_229 is True and vl_229 <= 1e-11, (qp, cv_229, vl_229)

    # 3. OPUS-R15-4 E1-E3: Empty / all-zero-leverage pinned beams never raise empty-min ValueError:
    assert K._free_alpha_bounds(0, np.array([0.08, 0.0]), [[0, 1]], np.zeros((2, 1)), -0.05, 0.05) == (
        0.0, -1, 0, 0.0, -1, 0,
    )
    for b_m, b_i, fn_v, exp_conv in (
        (np.zeros((2, 1)), [[0, 1]], np.array([0.0]), True),   # E1: all-zero leverage, fn=0
        (np.zeros((2, 1)), [[]], np.array([0.0]), True),       # E2: empty b_idx, fn=0
        (np.zeros((2, 1)), [[0, 1]], np.array([1.0]), False),  # E3: all-zero leverage, fn!=0 (infeasible)
    ):
        _l, _a, _w, cv_e, _wv = K._solve_dual_active_set_qp(
            np.eye(2), np.eye(2), np.array([0.08, 0.0]), b_m, fn_v, b_i,
            [(0, 0, 0), (0, 1, 1)], [0], -0.05, 0.05, 0.05,
        )
        assert cv_e is exp_conv, (b_i, fn_v, cv_e)

    # 4a. M4b (D6) unified zero-load pinch partner addition (seed 7777 t=2, m=13, n_b=3):
    rng_m4b = np.random.default_rng(7777)
    for t in range(3):
        n_b = int(rng_m4b.choice([2, 3]))
        counts = [int(rng_m4b.integers(3, 6)) for _ in range(n_b)]
        m = sum(counts)
        u_m, _, _ = np.linalg.svd(rng_m4b.normal(size=(m, m)))
        lo_m = float(10.0 ** rng_m4b.uniform(-5, -2))
        cond_m = float(10.0 ** rng_m4b.uniform(1, 4))
        g_m = u_m @ np.diag(np.geomspace(lo_m, lo_m * cond_m, m)) @ u_m.T
        g_m = 0.5 * (g_m + g_m.T)
        ac_m = g_m + 1e-6 * np.eye(m)
        d0_m = rng_m4b.normal(scale=10.0, size=m)
        fn_m = np.array([0.0] + [float(rng_m4b.choice([0.0, 200.0, -200.0])) for _ in range(n_b - 1)])
        bm_m = np.zeros((m, n_b))
        bi_m, pr_m = [], []
        cur = 0
        for p, cnt in enumerate(counts):
            idxs = list(range(cur, cur + cnt))
            cur += cnt
            bi_m.append(idxs)
            for jj in idxs:
                bm_m[jj, p] = float(rng_m4b.choice([-1.0, 1.0]) * (10.0 ** rng_m4b.uniform(-3, 3)))
                pr_m.append((p, jj, jj))
        if t == 2:
            lam_m, _al_m, w_m, cv_m, wv_m = K._solve_dual_active_set_qp(
                ac_m, g_m, d0_m, bm_m, fn_m, bi_m, pr_m, list(range(n_b)), -0.05, 0.05, 0.05,
            )
            assert cv_m is True and wv_m <= 1e-11, (cv_m, wv_m)
            assert float(np.max(np.maximum(0.0, -w_m * lam_m))) <= 1e-12

    # 4b. M4c (D5) zero-load same-sign contact release (beam 0 pinches first, then un-pinches via j=2):
    a_m4c = np.array([[1.0, 0.0, 0.3], [0.0, 1.0, -0.3], [0.3, -0.3, 0.25]])
    d0_m4c = np.array([0.30, -0.30, 0.29])
    lam_c, alp_c, w_c, conv_c, wv_c = K._solve_dual_active_set_qp(
        a_m4c, a_m4c, d0_m4c, np.array([[1.0], [1.0], [0.0]]), np.array([0.0]),
        [[0, 1]], [(0, 0, 0), (0, 1, 1), (1, 0, 0)], [0], -0.05, 0.05, 0.05,
    )
    assert conv_c is True and wv_c == 0.0 and w_c.tolist() == [0, 0, 1], (conv_c, wv_c, w_c)
    assert alp_c[0] == pytest.approx(0.0, abs=1e-12), alp_c
    assert abs(float(lam_c[0])) == 0.0 and abs(float(lam_c[1])) == 0.0

    # 4c. D11 multiscale drop_tol glob_cap (light beam fn=1e-9 alongside heavy lam=1e7):
    a_d11 = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, -3e-15], [0.0, -3e-15, 1.0]])
    d0_d11 = np.array([0.0, -1e-8, 1e7])
    lam_11, _alp_11, w_11, conv_11, wv_11 = K._solve_dual_active_set_qp(
        a_d11, a_d11, d0_d11, np.array([[1.0], [1.0], [0.0]]), np.array([1e-9]),
        [[0, 1]], [(0, 0, 0), (0, 1, 1), (1, 0, 0)], [0], -0.05, 0.05, 0.05,
    )
    assert conv_11 is True and wv_11 == 0.0 and w_11.tolist() == [0, 1, 1], (conv_11, wv_11, w_11, lam_11)
    assert float(np.max(np.maximum(0.0, -w_11 * lam_11))) <= 1e-12, lam_11

    # 4d. M5b primal zero-leverage act_p filter in _align_primal_pinned_alphas:
    alp_m5b = K._align_primal_pinned_alphas(
        np.array([0.0]), np.array([1, 0]), np.array([0.03, 0.0]),
        [[0, 1]], np.array([[0.0], [1.0]]), np.array([0.05, 3.0]), np.array([0.05, 3.0]),
        -0.05, 0.05, 1e6,
    )
    assert alp_m5b[0] == pytest.approx(-3.0, abs=1e-12), alp_m5b

    # 5. OPUS-R15-5: Decoupled uncontacted k_theta > 0 beam solve keeps C_i^T K_ii^{-1} C_i symmetric
    # to < 1e-13, satisfies k_ii @ u == f_i, and keeps Betti reaction error < 1e-6 across k_theta in
    # (2000, 10560, 354800), eliminating spurious DAS rejection at cond=1e6:
    for bm in (bm_b, bm_a):
        sd = K._condense_pinned_saddle(bm)
        s_fac = K._factor_beam_kii(sd[1], prefer_cholesky=False)
        i_d, phi = sd[5], sd[6]
        th_idx = i_d.index(bm["dof_th"])
        ov = bm["overlap"]
        for kth in (2000.0, 10560.0, 354800.0):
            _kc, k_ii_k, k_bi_k, k_inv_k, _bd, i_d_k, _rb, _ri = K._condense_small_drum_1d_beam(bm, kth, {})
            assert i_d_k == i_d
            g_int = np.zeros((len(ov), len(ov)), dtype=float)
            max_res_k = 0.0
            max_betti_k = 0.0
            for j, (i1j, i2j) in enumerate(ov):
                f_i = np.zeros(len(i_d), dtype=float)
                d1, d2 = 2 * i1j, 2 * bm["n1"] + 2 * i2j
                if d1 in i_d:
                    f_i[i_d.index(d1)] += 1.0
                if d2 in i_d:
                    f_i[i_d.index(d2)] -= 1.0
                u_j = K._solve_uncontacted_ktheta_beam(s_fac, phi, th_idx, kth, f_i)
                max_res_k = max(max_res_k, float(np.max(np.abs(k_ii_k @ u_j - f_i))))
                max_betti_k = max(max_betti_k, float(np.max(np.abs(k_bi_k @ u_j - k_inv_k.T @ f_i))))
                for r, (i1r, i2r) in enumerate(ov):
                    dr1, dr2 = 2 * i1r, 2 * bm["n1"] + 2 * i2r
                    g_int[r, j] = -((u_j[i_d.index(dr2)] if dr2 in i_d else 0.0) - (u_j[i_d.index(dr1)] if dr1 in i_d else 0.0))
            assert float(np.max(np.abs(g_int - g_int.T))) < 1e-13, (kth, float(np.max(np.abs(g_int - g_int.T))))
            assert max_res_k < 1e-4, (kth, max_res_k)
            assert max_betti_k < 1e-6, (kth, max_betti_k)
    # Also verify cond=1e6, kth=2000, gap=0.005, one_sided=-1 end-to-end convergence:
    rng_o5 = np.random.default_rng(2026)
    u_o5, _, _ = np.linalg.svd(rng_o5.normal(size=(12, 12)))
    km_o5 = u_o5 @ np.diag(np.geomspace(1.0, 1e6, 12)) @ u_o5.T
    km_o5 = 0.5 * (km_o5 + km_o5.T)
    _, _, cv_o5, vl_o5 = K._solve_monolithic_4beam_unilateral(
        km_o5, rng_o5.normal(scale=200.0, size=12), bms, 2000.0,
        [(345.0, -32.3), (-345.0, 0.0), (200.0, -100.0), (-250.0, 50.0)],
        0.005, -1.0, force_bounded_qp=True,
    )
    assert cv_o5 is True and vl_o5 <= 1e-12, (cv_o5, vl_o5)




