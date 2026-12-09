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


def test_manifest_print_status_matches_assembly_and_readme_holds():
    """OPUS-R10-3: Every part in stl/manifest.csv carries an explicit print_status (PRINTABLE vs HELD),
    matching docs/assembly.md section 1's safe-to-print list (6 parts) vs held complement (22 parts)
    and README.md's build & open-gaps warnings."""
    import re

    from cad.export_all import MATERIAL, PRINT_STATUS

    assert set(PRINT_STATUS) == set(MATERIAL)
    with open(ROOT / "stl" / "manifest.csv", newline="") as fh:
        rows = list(csv.DictReader(fh))
    assert len(rows) == 28
    printable = {r["part"] for r in rows if r["print_status"] == "PRINTABLE"}
    held = {r["part"] for r in rows if r["print_status"].startswith("HELD (")}
    assert printable | held == {r["part"] for r in rows} and not (printable & held)
    assert len(printable) == 6 and len(held) == 22

    asm_txt = (ROOT / "docs" / "assembly.md").read_text()
    safe_start = asm_txt.index("**Safe to print now**")
    hold_start = asm_txt.index("**Hold**", safe_start)
    safe_slice = asm_txt[safe_start:hold_start]
    asm_safe = {p for p in re.findall(r"`([a-z0-9_]+)`", safe_slice) if p in MATERIAL}
    assert printable == asm_safe, (printable, asm_safe)
    assert held == set(MATERIAL) - asm_safe

    readme_txt = (ROOT / "README.md").read_text()
    build_sec = readme_txt[readme_txt.index("## Build it"):readme_txt.index("## Run it without hardware")]
    gaps_sec = readme_txt[readme_txt.index("## Open gaps"):]
    assert "PRINTABLE" in build_sec and "HELD" in build_sec and "22" in build_sec
    assert "HELD" in gaps_sec and "22 of 28" in gaps_sec
