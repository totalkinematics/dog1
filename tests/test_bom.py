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


def test_pitch_shaft_collar_width_and_bar_stock_match_cad():
    """Council R1 OPUS-R1-1: BOM shaft collar width must equal cad/parameters.py PITCH_COLLAR_L
    (DIN 705 20 x 32 x 14 mm, M6 set screw at mid-width), and the 20 mm bar stock must yield 4x PITCH_SHAFT_L
    counting saw kerfs per discrete bar."""
    import re

    from cad import parameters as P

    collars = [r for r in ROWS if "shaft collar" in r["part"].lower() and "20 mm" in r["part"].lower()]
    assert len(collars) == 1, collars
    m_w = re.search(r"(\d+(?:\.\d+)?)\s*mm\s*wide", collars[0]["part"] + " " + collars[0]["note"])
    m_od = re.search(r"(\d+(?:\.\d+)?)\s*mm\s*OD", collars[0]["part"] + " " + collars[0]["note"])
    assert m_w and m_od, f"collar BOM line must state exact OD and width: {collars[0]}"
    bom_w, bom_od = float(m_w.group(1)), float(m_od.group(1))
    assert bom_w >= 12.0, f"unrealistic 20 mm shaft collar width {bom_w} mm"
    assert P.PITCH_COLLAR_L == pytest.approx(bom_w), (P.PITCH_COLLAR_L, bom_w)
    assert P.PITCH_COLLAR_OD == pytest.approx(bom_od), (P.PITCH_COLLAR_OD, bom_od)
    assert P.PITCH_SHAFT_Y1 >= P.CRANK_B_Y0 + P.LINK_THICK + P.PITCH_COLLAR_CLEAR + P.PITCH_COLLAR_L - 1e-9

    bars = [r for r in ROWS if "pitch shafts" in r["part"].lower()]
    assert len(bars) == 1, bars
    bar_len = float(re.search(r"x\s*(\d+(?:\.\d+)?)\s*mm", bars[0]["part"]).group(1))
    bar_qty = int(bars[0]["qty"])
    cut_m = re.search(r"cut\s+4x\s+([\d.]+)\s*mm", bars[0]["note"])
    assert cut_m, bars[0]["note"]
    cut_l = float(cut_m.group(1))
    assert cut_l == pytest.approx(P.PITCH_SHAFT_L), (cut_l, P.PITCH_SHAFT_L)
    kerf = 2.0
    pieces_per_bar = int((bar_len + kerf) // (cut_l + kerf))
    assert pieces_per_bar * bar_qty >= 4, f"{bar_qty}x {bar_len} mm bars yield only {pieces_per_bar * bar_qty}x {cut_l} mm"
    assert 4 * P.PITCH_SHAFT_L + 3 * kerf <= bar_qty * bar_len


def test_m4_structural_bolts_washers_and_nylocks_match_grips():
    """Council R3 CARBON-R3-4: BOM and docs/assembly.md must specify explicit M4 x 25 hip-block bolts
    (16.0 mm grip + 2x DIN 125 washers + DIN 985 nylock = 22.6 mm stack), M4 x 20 splice bolts
    (10.0 mm grip -> 16.6 mm stack), DIN 125 M4 washers (>= 28), and DIN 985 M4 nylocks (>= 14)."""
    import re

    from cad import parameters as P

    m4_w_t = P.M4_WASHER_T
    m4_w_d = P.M4_WASHER_D
    m4_ny_h = P.M4_NYLOCK_H

    hip_grip = P.HIP_BLOCK_PLATE_T + P.CHASSIS_END_WALL
    saddle_grip = P.HIP_SADDLE_T + P.CHASSIS_FLOOR
    splice_grip = P.CHASSIS_SPLIT_FLANGE
    hip_stack = hip_grip + 2 * m4_w_t + m4_ny_h
    saddle_stack = saddle_grip + 2 * m4_w_t + m4_ny_h
    splice_stack = splice_grip + 2 * m4_w_t + m4_ny_h
    assert hip_stack == pytest.approx(22.6)
    assert saddle_stack == pytest.approx(18.6)
    assert splice_stack == pytest.approx(16.6)

    # DIN 125 M4 flat washers (9.0 mm OD) must clear core side walls, lips, splice opening, and ToF flange.
    inner_y = P.CHASSIS_CORE_WIDTH / 2 - P.CHASSIS_WALL
    z_lip = P.BODY_HEIGHT / 2 - P.CHASSIS_LIP_THICK
    assert P.HIP_BLOCK_BOLT_Y + m4_w_d / 2 <= inner_y - 1.0
    assert P.HIP_BLOCK_BOLT_Z + m4_w_d / 2 <= z_lip - 1.0
    assert P.CHASSIS_SPLICE_BOLT_Y + m4_w_d / 2 <= inner_y - 1.0
    assert P.CHASSIS_SPLICE_BOLT_Y - m4_w_d / 2 >= P.CHASSIS_SPLICE_OPENING_W / 2 + 2.0
    assert max(P.CHASSIS_SPLICE_BOLT_Z) + m4_w_d / 2 <= z_lip - 1.0

    m4_25 = [r for r in ROWS if "m4 x 25" in r["part"].lower() and "socket head" in r["part"].lower()]
    m4_20 = [r for r in ROWS if "m4 x 20" in r["part"].lower() and "socket head" in r["part"].lower()]
    m4_w = [r for r in ROWS if "m4 flat washers din 125" in r["part"].lower()]
    m4_ny = [r for r in ROWS if "m4 nylon-insert nuts din 985" in r["part"].lower()]
    assert len(m4_25) == 1, "missing explicit M4 x 25 socket-head bolts for hip blocks"
    assert len(m4_20) == 1, "missing explicit M4 x 20 socket-head bolts for chassis splice and hip saddles"
    assert len(m4_w) == 1, "missing DIN 125 M4 flat washers"
    assert len(m4_ny) == 1, "missing DIN 985 M4 nylon-insert locknuts"

    assert 25.0 >= hip_stack + 1.5
    assert 20.0 >= saddle_stack + 1.0
    assert 20.0 >= splice_stack + 1.5
    # 8x M4x25 (end walls) + 22x M4x20 (6x splice + 16x hip saddle floor/side) = 30 bolts, 60 washers, 30 nylocks.
    for row, need in ((m4_25[0], 8), (m4_20[0], 22), (m4_w[0], 60), (m4_ny[0], 30)):
        m_pack = re.search(r"\((\d+)\s*pack\)", row["part"], re.I)
        assert m_pack and int(m_pack.group(1)) * int(row["qty"]) >= need, (row, need)
        m_need = re.search(r"(\d+)\s*needed", row["note"], re.I)
        assert m_need and int(m_need.group(1)) >= need, (row, need)

    # 12 mm steel ab/ad shaft rod stock must yield 2x left + 2x right lengths (with 2 mm kerf per cut).
    abad_bars = [r for r in ROWS if "ab/ad shafts" in r["part"].lower()]
    assert len(abad_bars) == 1, abad_bars
    bar_l = float(re.search(r"x\s*(\d+(?:\.\d+)?)\s*mm", abad_bars[0]["part"]).group(1))
    bar_q = int(abad_bars[0]["qty"])
    len_l = P.abad_drive(1)["drum_x0"] - P.ABAD_SHAFT_END_GAP - P.ABAD_SHAFT_X0
    len_r = P.abad_drive(-1)["drum_x0"] - P.ABAD_SHAFT_END_GAP - P.ABAD_SHAFT_X0
    assert f"2x {len_l:.0f} and 2x {len_r:.0f} mm" in abad_bars[0]["note"], abad_bars[0]["note"]
    assert (len_l + len_r + 2.0) <= bar_l and bar_q >= 2, (bar_l, bar_q, len_l, len_r)

    asm_txt = " ".join((ROOT / "docs" / "assembly.md").read_text().split())
    assert "M4 x 20" in asm_txt and "M4 x 25" in asm_txt
    assert "DIN 125" in asm_txt and "DIN 985" in asm_txt


