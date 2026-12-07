"""Top e-box and lid: Raspberry Pi 4 mount with through-airflow (decisions D2).

Every dimension comes from cad/parameters.py. E-box frame: origin at the
underside of the floor, at the box centre, +X forward, +Y left (USB-C power
side of the Pi; GPIO header lies along -Y when mounted components-up with the
USB/Ethernet ports facing aft). The lid carries a 30 mm fan over the SoC,
exhausting upward; air enters through the floor slots under the board and the
side wall slots.
"""

import sys

import cadquery as cq

from cad import parameters as P

L, W, H = P.EBOX_LENGTH, P.EBOX_WIDTH, P.EBOX_HEIGHT
INNER_X = L / 2 - P.EBOX_WALL
INNER_Y = W / 2 - P.EBOX_WALL
PCB_BOTTOM_Z = P.EBOX_FLOOR + P.PI4_STANDOFF_H
PCB_TOP_Z = PCB_BOTTOM_Z + P.PI4_BOARD_THICK


def _cyl(x: float, y: float, d: float, h: float, z0: float = 0.0) -> cq.Workplane:
    return cq.Workplane("XY").workplane(offset=z0).center(x, y).circle(d / 2).extrude(h)


def _block(x: float, y: float, z: float, sx: float, sy: float, sz: float) -> cq.Workplane:
    """Box centred on (x, y, z)."""
    return cq.Workplane("XY").box(sx, sy, sz).translate((x, y, z))


def board_fore_x() -> float:
    return P.PI4_MOUNT_X + P.PI4_BOARD_L / 2


def board_aft_x() -> float:
    return P.PI4_MOUNT_X - P.PI4_BOARD_L / 2


def pi4_hole_positions() -> list[tuple[float, float]]:
    x1 = board_fore_x() - P.PI4_HOLE_EDGE_INSET
    x2 = x1 - P.PI4_HOLE_SPACING_X
    dy = P.PI4_HOLE_SPACING_Y / 2
    return [(x, P.PI4_MOUNT_Y + s * dy) for x in (x1, x2) for s in (-1, 1)]


def soc_position() -> tuple[float, float]:
    # Pi 4 rotated 180 deg around +Z (ports aft at -X): GPIO edge is at -Y, USB-C edge at +Y.
    return (
        board_fore_x() - P.PI4_SOC_FROM_HOLE_END,
        P.PI4_MOUNT_Y - P.PI4_BOARD_W / 2 + P.PI4_SOC_FROM_SIDE,
    )


def usbc_x() -> float:
    return board_fore_x() - P.PI4_USBC_FROM_HOLE_END


def corner_post_positions() -> list[tuple[float, float]]:
    cx = INNER_X - P.EBOX_CORNER_POST / 2
    cy = INNER_Y - P.EBOX_CORNER_POST / 2
    return [(sx * cx, sy * cy) for sx in (-1, 1) for sy in (-1, 1)]


def _slot_centres(centre: float, count: int) -> list[float]:
    return [centre + (i - (count - 1) / 2) * P.VENT_SLOT_PITCH for i in range(count)]


def ebox() -> cq.Workplane:
    body = cq.Workplane("XY").box(L, W, H, centered=(True, True, False))
    body = body.cut(
        cq.Workplane("XY").workplane(offset=P.EBOX_FLOOR)
        .box(2 * INNER_X, 2 * INNER_Y, H, centered=(True, True, False))
    )

    # Corner posts with M3 heat-set inserts for the lid and a coaxial relief bore so M3x25 cradle bolts cannot bottom out.
    post_h = H - P.EBOX_FLOOR
    relief_depth = P.M3_INSERT_DEPTH + P.EBOX_POST_SCREW_RELIEF
    for x, y in corner_post_positions():
        body = body.union(
            _block(x, y, P.EBOX_FLOOR + post_h / 2, P.EBOX_CORNER_POST, P.EBOX_CORNER_POST, post_h)
        )
        body = body.cut(_cyl(x, y, P.M3_INSERT_D, P.M3_INSERT_DEPTH, z0=H - P.M3_INSERT_DEPTH))
        body = body.cut(_cyl(x, y, P.M3_CLEAR, relief_depth, z0=H - relief_depth))

    # Pi 4 standoffs with M2.5 heat-set inserts.
    for x, y in pi4_hole_positions():
        body = body.union(_cyl(x, y, P.PI4_STANDOFF_D, P.PI4_STANDOFF_H, z0=P.EBOX_FLOOR))
        body = body.cut(_cyl(x, y, P.PI4_INSERT_D, P.PI4_INSERT_DEPTH, z0=PCB_BOTTOM_Z - P.PI4_INSERT_DEPTH))

    # Floor: intake slots under the SoC, chassis mount holes, harness pass-through.
    soc_x, _soc_y = soc_position()
    for x in _slot_centres(soc_x, P.VENT_SLOT_COUNT):
        body = body.cut(
            cq.Workplane("XY").center(x, P.PI4_MOUNT_Y)
            .rect(P.VENT_SLOT_W, P.VENT_SLOT_L).extrude(P.EBOX_FLOOR)
        )
    for sx in (-1, 1):
        for sy in (-1, 1):
            body = body.cut(_cyl(sx * P.EBOX_MOUNT_X, sy * P.EBOX_MOUNT_Y, P.M3_CLEAR, P.EBOX_FLOOR))
    body = body.cut(
        cq.Workplane("XY").center(P.EBOX_HARNESS_SLOT_X, 0)
        .rect(P.EBOX_HARNESS_SLOT_L, P.EBOX_HARNESS_SLOT_W).extrude(P.EBOX_FLOOR)
    )

    # Side wall intake slots (both walls), beside the board.
    vent_zc = P.EBOX_FLOOR + P.EBOX_SIDE_VENT_Z0 + P.VENT_SLOT_L / 2
    wall_y = W / 2 - P.EBOX_WALL / 2
    for x in _slot_centres(P.PI4_MOUNT_X, P.VENT_SLOT_COUNT):
        for s in (-1, 1):
            body = body.cut(_block(x, s * wall_y, vent_zc, P.VENT_SLOT_W, 3 * P.EBOX_WALL, P.VENT_SLOT_L))

    # Aft wall: port cutout and outlet slots beside it.
    wall_x = -L / 2 + P.EBOX_WALL / 2
    port_zc = PCB_TOP_Z + P.PI4_PORT_CUTOUT_H / 2
    body = body.cut(
        _block(wall_x, P.PI4_MOUNT_Y, port_zc, 3 * P.EBOX_WALL, P.PI4_PORT_CUTOUT_W, P.PI4_PORT_CUTOUT_H)
    )
    for k in range(P.EBOX_AFT_VENTS_PER_SIDE):
        y = P.PI4_PORT_CUTOUT_W / 2 + P.VENT_SLOT_W + k * P.VENT_SLOT_PITCH
        for s in (-1, 1):
            body = body.cut(
                _block(wall_x, P.PI4_MOUNT_Y + s * y, vent_zc, 3 * P.EBOX_WALL, P.VENT_SLOT_W, P.VENT_SLOT_L)
            )

    # +Y wall: USB-C power plug passes through (Pi 4 rotated 180 deg around +Z puts USB-C on +Y, GPIO on -Y).
    body = body.cut(
        _block(usbc_x(), wall_y, PCB_TOP_Z + P.PI4_USBC_ABOVE_PCB,
               P.PI4_USBC_CUTOUT_W, 3 * P.EBOX_WALL, P.PI4_USBC_CUTOUT_H)
    )

    # Fore wall: camera ribbon slot.
    body = body.cut(
        _block(L / 2 - P.EBOX_WALL / 2, 0, P.EBOX_FLOOR + P.CSI_SLOT_Z,
               3 * P.EBOX_WALL, P.CSI_SLOT_W, P.CSI_SLOT_H)
    )
    return body


def lid() -> cq.Workplane:
    t = P.EBOX_LID_THICK
    plate = cq.Workplane("XY").box(L, W, t, centered=(True, True, False))
    for x, y in corner_post_positions():
        plate = plate.cut(_cyl(x, y, P.M3_CLEAR, t))
    plate = plate.cut(_cyl(P.BATTERY_CABLE_HOLE_X, 0.0, P.BATTERY_CABLE_HOLE_D, t))  # battery lead (D29)
    fx, fy = soc_position()
    opening = _cyl(fx, fy, P.FAN_OPENING_D, t)
    plate = plate.cut(opening)
    half = P.FAN_HOLE_SPACING / 2
    for sx in (-1, 1):
        for sy in (-1, 1):
            plate = plate.cut(_cyl(fx + sx * half, fy + sy * half, P.FAN_HOLE_D, t))
    # Finger-guard grille bars across the fan opening.
    spacing = P.FAN_OPENING_D / (P.FAN_GRILLE_BARS + 1)
    for k in range(P.FAN_GRILLE_BARS):
        off = (k - (P.FAN_GRILLE_BARS - 1) / 2) * spacing
        bar = (
            cq.Workplane("XY").center(fx + off, fy)
            .rect(P.FAN_GRILLE_BAR_W, P.FAN_OPENING_D).extrude(t)
            .intersect(opening)
        )
        plate = plate.union(bar)
    return plate


PART_QTY = {"ebox": 1, "ebox_lid": 1}


def parts() -> dict[str, cq.Workplane]:
    return {"ebox": ebox(), "ebox_lid": lid()}


def design_checks() -> dict[str, bool]:
    """Geometric checks on the Pi 4 package; every value must be True."""
    soc_x, soc_y = soc_position()
    heatsink_top = PCB_TOP_Z + P.PI4_HEATSINK_H
    fan_bottom = H - P.FAN_THICK
    tallest = PCB_TOP_Z + P.PI4_COMPONENT_H
    side_vents = _slot_centres(P.PI4_MOUNT_X, P.VENT_SLOT_COUNT)
    vent_hi = max(side_vents) + P.VENT_SLOT_W / 2
    vent_lo = min(side_vents) - P.VENT_SLOT_W / 2
    usbc_lo = usbc_x() - P.PI4_USBC_CUTOUT_W / 2
    usbc_hi = usbc_x() + P.PI4_USBC_CUTOUT_W / 2
    post_inner_y = INNER_Y - P.EBOX_CORNER_POST
    aft_vent_outer = P.PI4_PORT_CUTOUT_W / 2 + P.VENT_SLOT_W + (P.EBOX_AFT_VENTS_PER_SIDE - 1) * P.VENT_SLOT_PITCH + P.VENT_SLOT_W / 2
    cradle_bolt_penetration = 25.0 - (P.CRADLE_RAIL_H + P.CRADLE_FLOOR / 2 + P.EBOX_LID_THICK)
    post_hole_depth = P.M3_INSERT_DEPTH + P.EBOX_POST_SCREW_RELIEF
    return {
        "board inside cavity (x)": board_aft_x() >= -INNER_X and board_fore_x() <= INNER_X,
        "board inside cavity (y)": P.PI4_BOARD_W / 2 + abs(P.PI4_MOUNT_Y) <= post_inner_y,
        "heatsink to fan >= 5 mm": fan_bottom - heatsink_top >= 5.0,
        "components to lid >= 3 mm": H - tallest >= 3.0,
        "fan inside cavity": abs(soc_x) + P.FAN_SIZE / 2 <= INNER_X and abs(soc_y) + P.FAN_SIZE / 2 <= INNER_Y,
        "Pi 4 SoC on +Y side (ports aft, GPIO on -Y)": soc_y > P.PI4_MOUNT_Y,
        "side vents clear USB-C cutout": vent_hi < usbc_lo or vent_lo > usbc_hi,
        "aft vents clear corner posts": aft_vent_outer < post_inner_y,
        "port cutout covers port stack": PCB_TOP_Z + P.PI4_PORT_CUTOUT_H >= tallest,
        "corner posts clear M3x25 cradle screws by >= 2 mm": post_hole_depth - cradle_bolt_penetration >= 2.0,
    }


def fits_bed(bb) -> bool:
    dims = sorted((bb.xlen, bb.ylen, bb.zlen), reverse=True)
    bed = sorted((P.PRINT_BED_X, P.PRINT_BED_Y, P.PRINT_BED_Z), reverse=True)
    return all(d <= b for d, b in zip(dims, bed))


if __name__ == "__main__":
    failures = []
    for name, wp in parts().items():
        s = wp.val()
        bb = s.BoundingBox()
        ok = s.isValid() and s.Volume() > 0 and fits_bed(bb)
        if not ok:
            failures.append(name)
        print(
            f"{name}: valid={s.isValid()} vol={s.Volume():.0f} mm3 "
            f"bbox={bb.xlen:.1f}x{bb.ylen:.1f}x{bb.zlen:.1f} bed={fits_bed(bb)} qty={PART_QTY[name]}"
        )
    print(f"pi4 holes: {[(round(x, 1), round(y, 1)) for x, y in pi4_hole_positions()]}")
    print(f"soc/fan centre: {tuple(round(v, 1) for v in soc_position())}, usb-c x: {usbc_x():.1f}")
    for check, ok in design_checks().items():
        print(f"check {check}: {ok}")
        if not ok:
            failures.append(check)
    if failures:
        print("FAILED:", ", ".join(failures))
        sys.exit(1)
