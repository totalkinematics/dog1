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
