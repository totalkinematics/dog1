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


def test_rope_into_the_clamp_clears_the_jackscrew_head(monkeypatch):
    """Neon re-check 2026-12-02, dog1-hardware-1 F3: the screw length counted both rope turns between the washers, but
    the layout still put the head one rope diameter closer, so the head the CAD checked was not the one that is
    fitted, and with DIN 125 washers the rope's line from the cap into the clamp crossed the hex head's corners by up to
    0.5 mm. The layout counts both turns, and the 9 mm DIN 9021 washers take the rope 0.4 mm clear."""
    from cad import build_capstan as C
    from cad import parameters as P

    lay = C.tensioner_layout()
    L = P.TENSIONER_BLOCK_L
    under = -L / 2 - P.TENSIONER_TRAVEL - P.M3_NUT_THICK - 2 * P.TENSIONER_WASHER_T - lay["head"]
    assert under == pytest.approx(P.TENSIONER_ROPE_LAYERS * P.ROPE_DIAMETER)
    assert lay["tail"] - lay["head"] == P.tensioner_screw_length()
    assert C.rope_head_clearance_mm() >= 0.3
    monkeypatch.setattr(P, "TENSIONER_WASHER_D", 7.0)   # DIN 125
    monkeypatch.setattr(P, "TENSIONER_WASHER_T", 0.5)
    assert C.rope_head_clearance_mm() < 0.0

def test_large_drum_rope_terminations_open():
    """Review 2026-12-01, D1M-2: on a mirrored pitch drum and both ab/ad drums, asked point by
    point, the screw passes the block, the screw hardware is clear over the whole travel, the
    rope's path from the rim groove round the cap into the clamp is open, and the stocked
    jackscrew takes the stack."""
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
        ends = C.termination_checks(lambda x, y, z: ab.isInside(plane.toWorldCoords((x, y, z))),
                                    side_clock(side, P.ABAD_DRIVE_CLOCK_DEG), P.ABAD_DRUM_SECTOR_DEG / 2)
        checks.update({f"ab/ad {side}: {k}": ok for k, ok in ends.items()})
    assert all(checks.values()), [k for k, ok in checks.items() if not ok]
