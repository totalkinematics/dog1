"""Spec acceptance checks 1 (CAD export) and 2 (STLs watertight, positive volume, fit the bed)."""

import csv
import time

import pytest
import trimesh

from conftest import PY, ROOT, run, tail
from cad.export_all import PRINT_UP, fits_bed

STLS = sorted((ROOT / "stl").glob("*.stl"))


def _manifest(path):
    with open(path, newline="") as fh:
        return {r["part"]: r for r in csv.DictReader(fh)}


def test_check1_cad_exports_within_180_s(tmp_path):
    t0 = time.monotonic()
    r = run([PY, "cad/export_all.py", "--out", tmp_path], timeout=900)
    elapsed = time.monotonic() - t0
    assert r.returncode == 0, tail(r)
    assert elapsed < 180.0, f"export took {elapsed:.1f} s"
    new = _manifest(tmp_path / "manifest.csv")
    assert new, "empty manifest"
    for part in new:
        assert (tmp_path / f"{part}.stl").exists(), part
        assert (tmp_path / "step" / f"{part}.step").exists(), part
    # The committed stl/ must still match the CAD.
    old = _manifest(ROOT / "stl" / "manifest.csv")
    assert new.keys() == old.keys(), set(new) ^ set(old)
    for part, row in new.items():
        assert row["qty"] == old[part]["qty"], part
        assert row["material"] == old[part]["material"], part
        assert abs(float(row["volume_cm3"]) - float(old[part]["volume_cm3"])) <= 0.05, part


def test_committed_stls_match_the_manifest():
    parts = set(_manifest(ROOT / "stl" / "manifest.csv"))
    assert {p.stem for p in STLS} == parts
    assert {p.stem for p in (ROOT / "stl" / "step").glob("*.step")} == parts


@pytest.mark.parametrize("path", STLS, ids=lambda p: p.stem)
def test_check2_stl_watertight_positive_volume_fits_bed(path):
    mesh = trimesh.load(path, force="mesh")
    assert mesh.is_watertight, "not watertight"
    assert mesh.volume > 0, f"volume {mesh.volume}"
    comps = mesh.split(only_watertight=False)
    assert len(comps) == 1, f"{path.stem}.stl has {len(comps)} shell components (trapped internal void?)"
    ok, how = fits_bed(mesh.extents, PRINT_UP.get(path.stem))
    assert ok, f"extents {mesh.extents} do not fit 220 x 220 x 250 mm ({how})"


@pytest.mark.xfail(strict=True, reason="owner's call (Neon re-check 2026-12-02, dog1-hardware-1 F2, dog1-hardware-2 R2-1; "
                   "D53): counted from the adapter, the unfused positive runs about 174 mm to the fuse, over the guides' "
                   "150 mm, and the +Y rail under the fuse pads bends it further")
def test_the_fuse_sits_within_150_mm_of_the_adapter():
    """The guides keep the 40 A fuse within 150 mm of the adapter. fuse_lead_mm() counted from the cradle's floor hole
    and left out the run inside the cradle from the adapter down to that hole."""
    from cad import build_battery as B
    from cad import parameters as P

    assert B.fuse_lead_mm() <= P.FUSE_LEAD_MAX

def test_main_switch_is_tied_to_the_cradle_wall():
    """Neon review 2026-12-02, C31 (2): nothing on the cradle held the XT90-S loop key, so a one-handed pull
    landed on the lead through the lid hole. The +X wall now carries tie pads whose tunnels are open end to
    end and closed on the outside, clear of the adapter screws, and the key and fuse tied to them stay clear
    of the legs over the workspace."""
    from cad import build_battery as B
    from cad import parameters as P

    cradle = B.battery_cradle()
    checks = B.key_pad_checks(cradle)
    assert all(checks.values()), [k for k, ok in checks.items() if not ok]
    assert len(P.KEY_TIE_PADS) >= 3   # two ties on the fixed half, one on its lead pair
    clear, who = B.leg_clearance(B.key_envelope())
    assert clear >= P.CRADLE_LEG_CLEARANCE_MIN, who
    # Neon re-check 2026-12-02, dog1-hardware-3 R3-5: the box reached into the cradle's own +Y rail, unchecked
    lo, hi = B.key_envelope()
    key_box = B._box(lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]).val()
    for sy in (1, -1):
        rail = B._box(-B.RAIL_X, B.RAIL_X, sy * B.RAIL_Y - B.RAIL_HW, sy * B.RAIL_Y + B.RAIL_HW, B.Z_LID_TOP, B.RAIL_Z1)
        assert key_box.intersect(rail.val()).Volume() < 1e-3
    assert min(h for _y, h in P.KEY_TIE_PADS) - P.KEY_TIE_PAD_H / 2 >= B.RAIL_Z1 - B.Z_BOT


def test_the_battery_cradle_prints_on_a_flat_face():
    """Neon re-check 2026-12-02, dog1-hardware-3 R3-2: with X up the cradle stood on its rails' two ends, its side wall
    36 mm off the bed. Whichever end of its print axis goes down must give a broad flat face, with the key's pull (Z)
    in the layers."""
    import cadquery as cq

    from cad import build_battery as B
    from cad.export_all import PRINT_UP

    axis = PRINT_UP["battery_cradle"]
    assert axis != "z"
    c = B.battery_cradle().val()
    bb = c.BoundingBox()
    lo, hi = {"x": (bb.xmin, bb.xmax), "y": (bb.ymin, bb.ymax)}[axis]
    eps, big = 0.3, 1000.0

    def face(v, side):
        o = [-big / 2] * 3
        size = [big] * 3
        i = "xy".index(axis)
        o[i], size[i] = (v - eps if side > 0 else v), eps
        return c.intersect(cq.Solid.makeBox(*size, cq.Vector(*o))).Volume() / eps

    assert max(face(lo, -1), face(hi, 1)) > 5000.0


def test_the_abad_drum_keeps_its_web_between_pockets_and_holes():
    """Neon re-check 2026-12-02, dog1-hardware-4 R4-1: lowering the screw axis left 1.46 mm of PETG between an ab/ad
    tensioner pocket and the outer lightening hole. The holes are sized from the pockets."""
    from cad import build_carrier as K
    from cad import parameters as P

    holes = K.abad_holes

    for side in (1, -1):
        assert K.abad_web_missing_mm3(side) < K.TOL_MM3, side

    # dog1-hardware-5 R5-1: asked of the built solid, full-size holes break the web
    full = 0.55 * (P.LARGE_DRUM_RIM_R - P.LARGE_DRUM_RIM_BAND - P.CARRIER_HUB_R) / 2
    K.abad_holes = lambda side: [(x, y, full) for x, y, _r in holes(side)]
    try:
        assert K.abad_web_missing_mm3(1) > K.TOL_MM3
    finally:
        K.abad_holes = holes


def test_rope_into_the_clamp_clears_the_jackscrew_head():
    """Neon re-check 2026-12-02, dog1-hardware-1 F3: the screw length counted both rope turns between the washers, but
    the layout still put the head one rope diameter closer, so the head the CAD checked was not the one that is fitted.
    dog1-hardware-3 R3-1: the rope's line then ended inside the washer's rim, through its steel, and the screw axis
    left half a rope between that rim and the rim's inner face. On the rope's real path over the washer's rim, both
    turns, full slack and full travel: a rope diameter and TENSIONER_CLEAR between the rope over the washer and the
    rim's inner face, the hex head's corners 0.3 mm or more off the rope, and the tail's pocket long enough for the
    turns side by side and flattened."""
    import math

    from cad import build_capstan as C
    from cad import parameters as P

    lay = C.tensioner_layout()
    L, tr = P.TENSIONER_BLOCK_L, P.TENSIONER_TRAVEL
    under = -L / 2 - tr - P.M3_NUT_THICK - 2 * P.TENSIONER_WASHER_T - lay["head"]
    assert under == pytest.approx(P.TENSIONER_ROPE_LAYERS * P.ROPE_DIAMETER)
    assert lay["tail"] - lay["head"] == P.tensioner_screw_length()
    r_in = P.LARGE_DRUM_RIM_R - P.LARGE_DRUM_RIM_BAND
    over_washer = math.hypot(lay["head"], lay["axis_r"] + P.TENSIONER_WASHER_D / 2 + P.ROPE_DIAMETER)
    assert over_washer <= r_in - P.TENSIONER_CLEAR + 1e-9
    assert C.rope_head_clearance_mm() >= 0.3
    for layer in range(P.TENSIONER_ROPE_LAYERS):     # the path ends between the washers, not in one
        s, _ = C.rope_into_clamp(lay, layer, 0.0)[-1]
        assert lay["head"] + P.TENSIONER_WASHER_T < s < -L / 2 - tr - P.M3_NUT_THICK - P.TENSIONER_WASHER_T
    assert lay["pockets"][2][1] >= lay["tail"] + tr + P.tensioner_thin_stack_shift()


def _drums():
    import cadquery as cq

    from cad import build_capstan as C
    from cad import build_carrier as K
    from cad import parameters as P
    from cad.build_hip import side_clock

    drum = C.pitch_drum("FR", "B").val()
    yield (lambda x, y, z: drum.isInside(cq.Vector(x, y, z)), C.pitch_drum_centre_deg("FR", "B"),
           P.PITCH_DRUM_SECTOR_DEG / 2, -1.0)
    for side in (1, -1):
        ab, plane = K.abad_drum(side), K.abad_drum_plane(side)
        c_ab, h_ab = P.abad_drum_sector(side)
        yield ((lambda ab, plane: lambda x, y, z: ab.isInside(plane.toWorldCoords((x, y, z))))(ab, plane),
               c_ab, h_ab, 1.0)


def test_the_rope_overlaps_the_rim_corner_by_a_bounded_amount():
    """Neon re-check 2026-12-02, dog1-hardware-5 R5-2: the held crossing (D55) had no bound, and only a pitch drum was
    asked. On the pitch drum and both ab/ad drums the rope's surface overlaps the rim's corner by no more than
    ROPE_CORNER_BOUND."""
    from cad import build_capstan as C
    from cad import parameters as P

    for args in _drums():
        assert C.rope_corner_overlap_mm(*args) <= P.ROPE_CORNER_BOUND


@pytest.mark.xfail(strict=True, reason="owner's decision (D55, Neon re-check 2026-12-02, dog1-hardware-3 R3-1; D59): off the "
                   "cap the rope's straight run crosses the rim's inner corner, its surface by up to 0.195 mm toward the "
                   "axis at full travel after D59 lowered axis_r to 52.46 mm; a relief in the rim or the steel pin in the cap changes the drums")
def test_the_rope_surface_clears_the_drum_off_the_cap():
    import cadquery as cq

    from cad import build_capstan as C
    from cad import parameters as P

    drum = C.pitch_drum("FR", "B").val()
    ends = C.rope_surface_open(lambda x, y, z: drum.isInside(cq.Vector(x, y, z)),
                               C.pitch_drum_centre_deg("FR", "B"), P.PITCH_DRUM_SECTOR_DEG / 2, -1.0)
    assert all(ends.values()), [k for k, ok in ends.items() if not ok]

def test_large_drum_rope_terminations_open():
    """Review 2026-12-01, D1M-2: on a mirrored pitch drum and both ab/ad drums, asked point by
    point, the screw passes the block, the screw hardware is clear over the whole travel, the
    rope's path along the rim groove onto the cap is open, and the stocked jackscrew takes the
    stack. Off the cap into the clamp the rope is held for the owner (rope_surface_open, D55)."""
    import cadquery as cq

    from cad import build_capstan as C
    from cad import build_carrier as K
    from cad import parameters as P
    from cad.build_hip import side_clock

    drum = C.pitch_drum("FR", "B").val()
    checks = C.termination_checks(lambda x, y, z: drum.isInside(cq.Vector(x, y, z)),
                                  C.pitch_drum_centre_deg("FR", "B"), P.PITCH_DRUM_SECTOR_DEG / 2, -1.0)
    for side in (1, -1):
        ab, plane = K.abad_drum(side), K.abad_drum_plane(side)
        c_ab, h_ab = P.abad_drum_sector(side)
        ends = C.termination_checks(lambda x, y, z: ab.isInside(plane.toWorldCoords((x, y, z))), c_ab, h_ab)
        checks.update({f"ab/ad {side}: {k}": ok for k, ok in ends.items()})
    assert all(checks.values()), [k for k, ok in checks.items() if not ok]
