"""The STL manifest says how each loaded part goes on the bed (review 2026-12-01, D1M-11)."""

import csv

from conftest import ROOT

LOADED = ("leg_crank", "leg_distal_", "capstan_", "carrier_", "hip_block_", "chassis_core_", "battery_cradle")


def test_loaded_parts_have_a_print_orientation():
    with open(ROOT / "stl" / "manifest.csv", newline="") as fh:
        rows = list(csv.DictReader(fh))
    assert rows and all(r["fits_bed_as"] and r["print_orientation"] for r in rows)
    loaded = [r for r in rows if r["part"].startswith(LOADED)]
    assert len(loaded) == 28 - 5, [r["part"] for r in loaded]
    assert all(r["print_orientation"] != "any that fits" for r in loaded)


def test_bed_fit_is_checked_in_the_print_orientation():
    """Neon review 2026-12-02, M27: fits_bed_as recorded the first axis that fit, ignoring print_orientation, so the
    228 mm rear distal links read "x-up rot 0 deg" (standing on end) though they must print flat. Every part with a
    print orientation now fits the bed with its own up axis, and the manifest records that rotation."""
    from cad.export_all import PRINT_ORIENTATION, PRINT_UP, fits_bed

    assert set(PRINT_UP) == set(PRINT_ORIENTATION)
    with open(ROOT / "stl" / "manifest.csv", newline="") as fh:
        rows = {r["part"]: r for r in csv.DictReader(fh)}
    for part, up in PRINT_UP.items():
        extents = [float(v) for v in rows[part]["extents_mm"].split(" x ")]
        ok, how = fits_bed(extents, up)
        assert ok, (part, extents, up)
        assert rows[part]["fits_bed_as"] == how and how.startswith(f"{up}-up"), (part, rows[part]["fits_bed_as"])
