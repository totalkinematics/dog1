"""The humanoid's name is written tk1 in prose, as dog1 is (2026-12-01 review instructions)."""

import re
from pathlib import Path

from conftest import ROOT

ALLOW = {"TK1Face"}  # identifiers that keep the capitals (the tk1 iOS target)
SKIP = {".git", ".venv", "node_modules", ".pio", ".build", "__pycache__", "stl"}
PROSE = {".md", ".html", ".js", ".py", ".sh", ".txt", ".csv", ".service"}


SELF = Path(__file__).resolve()


def test_tk1_is_lower_case_in_prose():
    hits = []
    for f in ROOT.rglob("*"):
        if f.suffix not in PROSE or SKIP & set(f.relative_to(ROOT).parts) or f == SELF:
            continue
        for n, line in enumerate(f.read_text(errors="ignore").splitlines(), 1):
            if any(m.group(0) not in ALLOW for m in re.finditer(r"(?<![\w])TK1\w*", line)):
                hits.append(f"{f.relative_to(ROOT)}:{n}: {line.strip()[:80]}")
    assert not hits, "\n".join(hits)
