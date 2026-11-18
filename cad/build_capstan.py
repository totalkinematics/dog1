"""Capstan transmission parts: the small (motor) drum and the large (output) drum.

Every dimension comes from cad/parameters.py. The small drum is a smooth core
whose radius puts the rope centreline on CAPSTAN_SMALL_DRUM_D_EFF; the large
drum is a 150 deg sector whose rim groove puts the rope centreline on
CAPSTAN_LARGE_DRUM_D_EFF. Both rope ends terminate on the large drum: one in a
fixed anchor block, the other in an M3 jackscrew tensioner block.
"""

import math

import cadquery as cq

from cad import parameters as P

FLANGE_T = 2.0
HUB_LEN = 4.0
HUB_D = 12.0
M3_TAP_D = 2.5
ROPE_HOLE_D = 1.4
LARGE_RIM_BAND = 8.0           # radial depth of the large drum rim


def small_drum() -> cq.Workplane:
    """Motor drum: flange, rope core, flange, set-screw hub, 5 mm bore."""
    core_len = P.SMALL_DRUM_LENGTH - 2 * FLANGE_T - HUB_LEN
    drum = (
        cq.Workplane("XY")
        .circle(P.SMALL_DRUM_FLANGE_D / 2).extrude(FLANGE_T)
        .faces(">Z").workplane().circle(P.SMALL_DRUM_CORE_D / 2).extrude(core_len)
        .faces(">Z").workplane().circle(P.SMALL_DRUM_FLANGE_D / 2).extrude(FLANGE_T)
        .faces(">Z").workplane().circle(HUB_D / 2).extrude(HUB_LEN)
        .faces(">Z").workplane().hole(P.SMALL_DRUM_BORE_D + 2 * P.PRESS_FIT)
    )
    hub_mid = P.SMALL_DRUM_LENGTH - HUB_LEN / 2
    set_screw = cq.Solid.makeCylinder(
        M3_TAP_D / 2, HUB_D, cq.Vector(0, 0, hub_mid), cq.Vector(1, 0, 0)
    )
    core_mid = FLANGE_T + core_len / 2
    rope_anchor = cq.Solid.makeCylinder(
        ROPE_HOLE_D / 2, P.SMALL_DRUM_FLANGE_D, cq.Vector(0, -P.SMALL_DRUM_FLANGE_D / 2, core_mid),
        cq.Vector(0, 1, 0),
    )
    return drum.cut(set_screw).cut(rope_anchor)


def _sector(r: float, half_deg: float, t: float, z0: float, centre_deg: float = -90.0) -> cq.Workplane:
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


def _end_block(angle_deg: float, r_c: float, z_mid: float) -> cq.Workplane:
    """Tangential block with an M3 through hole (anchor or jackscrew)."""
    blk = (
        cq.Workplane("XY")
        .box(P.TENSIONER_BLOCK_L, P.TENSIONER_BLOCK_H, P.TENSIONER_BLOCK_W)
        .faces(">X").workplane().hole(P.M3_CLEAR)
    )
    a = math.radians(angle_deg)
    return blk.rotate((0, 0, 0), (0, 0, 1), angle_deg + 90.0).translate(
        (r_c * math.cos(a), r_c * math.sin(a), z_mid)
    )


def large_drum() -> cq.Workplane:
    """Output drum sector: hub on the joint axis, web, grooved rim, end blocks."""
    r_eff = P.CAPSTAN_LARGE_DRUM_D_EFF / 2
    r_rim = r_eff - P.ROPE_DIAMETER / 2 + P.LARGE_DRUM_GROOVE_DEPTH
    r_rim_in = r_rim - LARGE_RIM_BAND
    half = P.LARGE_DRUM_SECTOR_DEG / 2
    t_rim = P.LARGE_DRUM_RIM_THICK
    t_web = P.LARGE_DRUM_WEB_THICK
    z_mid = t_rim / 2

    rim = _sector(r_rim, half, t_rim, 0.0).cut(_sector(r_rim_in, half + 1.0, t_rim, 0.0))
    web = _sector(r_rim_in + 0.5, half, t_web, (t_rim - t_web) / 2)
    hub = cq.Workplane("XY").circle(P.LARGE_DRUM_HUB_D / 2).extrude(t_rim)
    drum = rim.union(web).union(hub)

    # Lightening holes on the web's mid radius.
    r_hole_c = (P.LARGE_DRUM_HUB_D / 2 + r_rim_in) / 2
    hole_d = 0.55 * (r_rim_in - P.LARGE_DRUM_HUB_D / 2)
    for ang in (-90.0 - half / 2, -90.0, -90.0 + half / 2):
        a = math.radians(ang)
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

    # Anchor block (one rope end) and jackscrew block (other end), inside the rim.
    r_blk = r_rim_in - P.TENSIONER_BLOCK_H / 2 + 0.5
    a_end = half - 10.0
    for ang in (-90.0 - a_end, -90.0 + a_end):
        drum = drum.union(_end_block(ang, r_blk, z_mid))
        a = math.radians(ang)
        rope_pass = cq.Solid.makeCylinder(
            ROPE_HOLE_D / 2, LARGE_RIM_BAND + 2.0,
            cq.Vector(r_blk * math.cos(a), r_blk * math.sin(a), z_mid),
            cq.Vector(math.cos(a), math.sin(a), 0),
        )
        drum = drum.cut(rope_pass)
    return drum


def parts() -> dict[str, cq.Workplane]:
    return {"capstan_small_drum": small_drum(), "capstan_large_drum": large_drum()}


if __name__ == "__main__":
    for name, wp in parts().items():
        s = wp.val()
        bb = s.BoundingBox()
        print(f"{name}: valid={s.isValid()} vol={s.Volume():.0f} mm3 bbox={bb.xlen:.1f}x{bb.ylen:.1f}x{bb.zlen:.1f}")
