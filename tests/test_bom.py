"""Spec acceptance check 3: BOM within the $2,200 budget (decisions D34) with valid supplier URLs."""

import importlib.util
import os
from decimal import Decimal

import pytest

from conftest import PY, ROOT, run, tail

_spec = importlib.util.spec_from_file_location("dog1_bom_total", ROOT / "bom" / "total.py")
T = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(T)
ROWS = T.load(ROOT / "bom" / "bom.csv")
OVER_BUDGET = ("The design's missing parts put the BOM over $2,200 (review D1M-8, decisions D46): the owner raises the ceiling or cuts")


def test_bom_rows_valid():
    assert T.validate(ROWS) == []


@pytest.mark.xfail(strict=True, reason=OVER_BUDGET)
def test_check3_both_totals_within_budget():
    bought, replaced = T.totals(ROWS)
    assert bought <= T.BUDGET_USD, bought
    assert replaced <= T.BUDGET_USD, replaced
    assert T.BUDGET_USD == Decimal("2200.00")


def test_link_pins_and_bearings_cover_every_joint():
    """C13 (check 2026-12-02): the knee and elbow pins are longer than the link stacks they cross, and the BOM
    buys what the links need: per leg an MR106 in each face of both crank elbows and the front distal knee
    (cad/build_leg.py's pin plan), a pin pressed in each distal link's elbow and one at the knee (D46)."""
    import re

    from cad import parameters as P

    legs = 4
    knee = P.PITCH_STACK_Y1 - P.DISTAL_FRONT_Y0
    elbows = (P.DISTAL_FRONT_Y0 + P.LINK_THICK - P.CRANK_A_Y0, P.DISTAL_REAR_Y0 + P.LINK_THICK - P.CRANK_B_Y0)
    pins = {int(m.group(1)): r for r in ROWS if (m := re.match(r"Dowel pins 6 x (\d+) mm", r["part"]))}
    needed = {length: int(re.search(r"(\d+) needed", r["note"]).group(1)) for length, r in pins.items()}
    assert max(elbows) <= 20 < knee <= 30, (elbows, knee)
    assert needed == {20: 2 * legs, 30: legs}
    mr106 = next(r for r in ROWS if r["part"].startswith("MR106"))
    assert int(re.search(r"(\d+) needed", mr106["note"]).group(1)) == legs * 3 * 2
    assert int(mr106["qty"]) * 10 >= legs * 3 * 2
    assert P.BEARING_MR106 == (6.0, 10.0, 3.0) and P.LINK_PIN_D == 6.0


def test_owned_pi4_listed_at_zero():
    pi = [r for r in ROWS if r["part"].startswith("Raspberry Pi 4")]
    assert len(pi) == 1
    assert pi[0]["note"] == "owned" and Decimal(pi[0]["unit_price_usd"]) == 0
    assert Decimal(pi[0]["replacement_unit_price_usd"]) > 0
    assert not any("Zero 2" in r["part"] for r in ROWS)


@pytest.mark.xfail(strict=True, reason=OVER_BUDGET)
def test_total_script_passes():
    r = run([PY, "bom/total.py"], timeout=60)
    assert r.returncode == 0 and "OK" in r.stdout, tail(r)


@pytest.mark.skipif(os.environ.get("DOG1_CHECK_LINKS") != "1", reason="network; set DOG1_CHECK_LINKS=1")
def test_supplier_links_not_dead():
    r = run([PY, "bom/total.py", "--check-links"], timeout=300)
    assert r.returncode == 0, tail(r)


def test_jackscrew_line_takes_both_rope_turns():
    """Neon review 2026-12-02, C33: the stack counted one rope thickness between the washers, but a DIN 125 M3
    washer's ledge is narrower than two rope diameters, so the second turn may lie on the first. The stack
    counts both, and the BOM buys the screw length cad/parameters.py computes from it (D55)."""
    from cad import parameters as P

    ledge = (P.TENSIONER_WASHER_D - P.M3_CLEAR + 0.2) / 2      # DIN 125 M3: 3.2 mm bore
    layers = 1 if ledge >= 2 * P.ROPE_DIAMETER else 2
    rest = 3 * P.TENSIONER_WASHER_T + P.M3_NUT_THICK + P.TENSIONER_TRAVEL + P.TENSIONER_BLOCK_L \
        + P.TENSIONER_NYLOCK_H + P.TENSIONER_THREAD_OUT
    assert P.tensioner_stack_mm() >= rest + layers * P.ROPE_DIAMETER - 1e-9
    assert P.tensioner_screw_length() >= P.tensioner_stack_mm()
    lines = [r for r in ROWS if "hex head screws ISO 4017" in r["part"]]
    assert len(lines) == 1 and f"M3 x {P.tensioner_screw_length()} " in lines[0]["part"], lines


def test_knee_spacer_bears_only_on_the_inner_ring_and_set_screws_are_bought():
    """Neon review 2026-12-02, M27: the BOM bought DIN 125 M6 washers (12 mm across) for the knee spacer, wider than
    the MR106 (10 mm), so they pressed on its outer race and the link face; and nothing bought the small drums'
    grub screws. The spacer is now a tube no wider than the MR106's inner ring land, over the pin, no longer than
    the knee gap, and M3 set screws are listed (D58)."""
    import re

    from cad import parameters as P

    assert not any(r["part"].startswith("M6 flat washers") for r in ROWS)
    assert P.LINK_PIN_D < P.KNEE_SPACER_ID and P.KNEE_SPACER_OD <= P.MR106_INNER_LAND_D < P.BEARING_MR106[1]
    tube = [r for r in ROWS if f"{P.KNEE_SPACER_OD:g} mm OD" in r["part"] and "tube" in r["part"].lower()]
    assert len(tube) == 1, tube
    cut = float(re.search(r"cut 4x ([\d.]+) mm", tube[0]["note"]).group(1))
    total = float(re.search(r"x (\d+) mm", tube[0]["part"]).group(1)) * int(re.search(r"(\d+) pieces", tube[0]["part"]).group(1))
    assert cut <= P.KNEE_SPACER_L and 4 * (cut + 1.0) <= total * int(tube[0]["qty"])
    screws = [r for r in ROWS if "set screws" in r["part"] and r["part"].startswith("M3")]
    assert len(screws) == 1 and int(re.search(r"(\d+) needed", screws[0]["note"]).group(1)) == 12
