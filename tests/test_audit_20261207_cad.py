"""Regression tests for the 2026-12-07 full audit (dog1-cad-docs slice)."""

import math

import cadquery as cq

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
