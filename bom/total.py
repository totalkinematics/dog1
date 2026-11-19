"""Total the dog1 bill of materials and check it against the spec budget.

Usage:
    uv run python bom/total.py [--csv PATH] [--check-links]

Columns: part, qty, supplier, link, unit_price_usd, note,
replacement_unit_price_usd. A row whose note is "owned" is something the owner
already has (decisions D2): it costs 0.00 as bought and must carry a
replacement price. The check passes only if both the as-bought total and the
total with every owned part at its replacement price are within the budget
(spec acceptance check 3; $2,200 since decisions D34).

--check-links fetches every link and prints the HTTP status and page title. A
404 or 410 fails the run. Hosts that refuse scripted requests (401, 403, 405,
429, 503) and network errors are reported as unverified, not as passing.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import csv
import html
import re
import sys
import urllib.error
import urllib.parse
import urllib.request
from decimal import Decimal, InvalidOperation
from pathlib import Path

BUDGET_USD = Decimal("2200.00")   # owner raised it from the spec's 1500.00 (decisions D34)
COLUMNS = ["part", "qty", "supplier", "link", "unit_price_usd", "note", "replacement_unit_price_usd"]
OWNED = "owned"
DEFAULT_CSV = Path(__file__).resolve().parent / "bom.csv"
CENT = Decimal("0.01")
DEAD = {404, 410}


def load(path: Path) -> list[dict]:
    with open(path, newline="") as fh:
        reader = csv.DictReader(fh)
        if reader.fieldnames != COLUMNS:
            raise SystemExit(f"{path}: header {reader.fieldnames} != {COLUMNS}")
        return list(reader)


def _money(text: str) -> Decimal | None:
    try:
        v = Decimal(text.strip())
    except InvalidOperation:
        return None
    if not v.is_finite() or v != v.quantize(CENT):
        return None
    return v


def is_owned(row: dict) -> bool:
    return row["note"].strip() == OWNED


def validate(rows: list[dict]) -> list[str]:
    errors: list[str] = []
    seen: set[str] = set()
    for line, r in enumerate(rows, start=2):
        where = f"line {line} ({r['part'] or 'no part'})"
        if not r["part"].strip():
            errors.append(f"{where}: empty part")
        if r["part"] in seen:
            errors.append(f"{where}: duplicate part")
        seen.add(r["part"])
        if not r["qty"].strip().isdigit() or int(r["qty"]) < 1:
            errors.append(f"{where}: qty must be a positive integer")
        if not r["supplier"].strip():
            errors.append(f"{where}: empty supplier")
        url = urllib.parse.urlparse(r["link"].strip())
        if url.scheme != "https" or "." not in url.netloc:
            errors.append(f"{where}: link must be an https URL")
        price = _money(r["unit_price_usd"])
        if price is None or price < 0:
            errors.append(f"{where}: unit price must be a non-negative amount in whole cents")
        repl = r["replacement_unit_price_usd"].strip()
        if is_owned(r):
            if price != 0:
                errors.append(f"{where}: an owned part is listed at 0.00")
            rp = _money(repl)
            if rp is None or rp <= 0:
                errors.append(f"{where}: an owned part needs a replacement price")
        else:
            if price is not None and price <= 0:
                errors.append(f"{where}: a bought part needs a price")
            if repl:
                errors.append(f"{where}: only owned parts carry a replacement price")
    return errors


def totals(rows: list[dict]) -> tuple[Decimal, Decimal]:
    """(as-bought total, total with owned parts at their replacement price)."""
    bought = Decimal("0")
    replaced = Decimal("0")
    for r in rows:
        qty = int(r["qty"])
        unit = Decimal(r["unit_price_usd"])
        bought += qty * unit
        replaced += qty * (Decimal(r["replacement_unit_price_usd"]) if is_owned(r) else unit)
    return bought, replaced


def check_link(url: str) -> tuple[int | None, str]:
    req = urllib.request.Request(url, headers={
        "User-Agent": "Mozilla/5.0 (dog1 BOM link check)",
        "Accept": "text/html,application/xhtml+xml",
    })
    try:
        with urllib.request.urlopen(req, timeout=20) as resp:
            body = resp.read(400_000).decode("utf-8", "replace")
            m = re.search(r"<title[^>]*>(.*?)</title>", body, re.I | re.S)
            title = html.unescape(" ".join(m.group(1).split()))[:90] if m else ""
            return resp.status, title
    except urllib.error.HTTPError as e:
        return e.code, ""
    except Exception as e:  # network errors: unverified, not dead
        return None, f"{type(e).__name__}: {e}"[:90]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--csv", type=Path, default=DEFAULT_CSV)
    ap.add_argument("--check-links", action="store_true", help="fetch every link (needs network)")
    args = ap.parse_args(argv)

    rows = load(args.csv)
    errors = validate(rows)
    if errors:
        print("FAILED: invalid BOM rows")
        for e in errors:
            print("  " + e)
        return 1

    for r in rows:
        qty, unit = int(r["qty"]), Decimal(r["unit_price_usd"])
        tag = f" [owned; replacement {Decimal(r['replacement_unit_price_usd']):.2f}]" if is_owned(r) else ""
        print(f"{qty:3d} x {unit:8.2f} = {qty * unit:9.2f}  {r['part']}{tag}")
    bought, replaced = totals(rows)
    print(f"lines: {len(rows)}")
    print(f"total as bought (owned parts at 0.00):        ${bought:,.2f}")
    print(f"total with owned parts at replacement price:  ${replaced:,.2f}")
    print(f"budget:                                       ${BUDGET_USD:,.2f}")

    failed = False
    for label, value in (("as bought", bought), ("with replacements", replaced)):
        if value > BUDGET_USD:
            print(f"FAILED: {label} total ${value:,.2f} exceeds the ${BUDGET_USD:,.2f} budget")
            failed = True

    if args.check_links:
        urls = sorted({r["link"].strip() for r in rows})
        with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
            results = dict(zip(urls, pool.map(check_link, urls)))
        ok = unverified = dead = 0
        for url in urls:
            status, title = results[url]
            if status in DEAD:
                verdict, dead = "DEAD", dead + 1
            elif status is not None and 200 <= status < 400:
                verdict, ok = "ok", ok + 1
            else:
                verdict, unverified = "unverified", unverified + 1
            print(f"{verdict:10s} {status if status is not None else '---'} {url}  | {title}")
        print(f"links: {ok} ok, {unverified} unverified, {dead} dead")
        if dead:
            print("FAILED: dead links")
            failed = True

    if failed:
        return 1
    print("OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
