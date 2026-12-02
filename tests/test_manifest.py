"""The STL manifest says how each loaded part goes on the bed (review 2026-12-01, D1M-11)."""

import csv

from conftest import ROOT

LOADED = ("leg_crank", "leg_distal_", "capstan_", "carrier_", "hip_block_", "chassis_core_")


def test_loaded_parts_have_a_print_orientation():
    with open(ROOT / "stl" / "manifest.csv", newline="") as fh:
        rows = list(csv.DictReader(fh))
    assert rows and all(r["fits_bed_as"] and r["print_orientation"] for r in rows)
    loaded = [r for r in rows if r["part"].startswith(LOADED)]
    assert len(loaded) == 28 - 6, [r["part"] for r in loaded]
    assert all(r["print_orientation"] != "any that fits" for r in loaded)
