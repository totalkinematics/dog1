"""Spec acceptance checks 1 (CAD export) and 2 (STLs watertight, positive volume, fit the bed)."""

import csv
import time

import pytest
import trimesh

from conftest import PY, ROOT, run, tail
from cad.export_all import fits_bed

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
    ok, how = fits_bed(mesh.extents)
    assert ok, f"extents {mesh.extents} do not fit 220 x 220 x 250 mm ({how})"
