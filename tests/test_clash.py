"""Spec acceptance check 7: no clashes across each joint's range.

Each builder builds its parts and runs its own boolean and swept clash checks
(ab/ad +/-30 deg; pitch joints over the D12/D19 allowed poses), exiting
non-zero on any failure.
"""

import pytest

from conftest import PY, run, tail

BUILDERS = ["build_chassis", "build_ebox", "build_battery", "build_hip", "build_carrier", "build_leg",
            "build_capstan", "check_motor_clearance"]


@pytest.mark.parametrize("module", BUILDERS)
def test_check7_builder_clash_and_fit_checks(module):
    r = run([PY, "-m", f"cad.{module}"], timeout=900)
    assert r.returncode == 0, tail(r)
    assert "FAILED" not in r.stdout, tail(r)
    assert ": False" not in r.stdout, tail(r)
