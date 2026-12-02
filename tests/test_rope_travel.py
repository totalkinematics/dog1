"""Rope travel on the small drums (review 2026-12-01, D1M-1; decisions D47).

The rope is pinned at the middle of the small drum's core with half the wraps
each way. Each motor turn of joint travel winds one more turn onto one half and
takes one off the other, so the core must hold the wraps plus twice the travel
plus a spare turn, and the unwinding half must never run out.
"""

import pytest

from cad import parameters as P

JOINTS = {"abad": P.ABAD_RANGE_DEG, "joint_a": P.JOINT_A_RANGE_DEG, "joint_b": P.JOINT_B_RANGE_DEG}


def travel_turns(range_deg: float) -> float:
    """Motor turns from the zero pose to either end of the joint range."""
    return range_deg / 360.0 * P.CAPSTAN_RATIO


@pytest.mark.parametrize("joint", JOINTS)
def test_unwinding_half_keeps_turns_at_the_end_of_travel(joint):
    assert P.SMALL_DRUM_WRAPS / 2 - travel_turns(JOINTS[joint]) >= 0.5


@pytest.mark.xfail(strict=True, reason="The 6.5 mm core holds the 5 wraps but no travel (review D1M-1): the fix moves "
                   "the motor plates with D36, the owner's call (decisions D47)")
@pytest.mark.parametrize("joint", JOINTS)
def test_small_drum_core_holds_the_wraps_and_the_travel(joint):
    core = P.SMALL_DRUM_WRAPS * P.ROPE_GROOVE_PITCH
    needed = (P.SMALL_DRUM_WRAPS + 2 * travel_turns(JOINTS[joint]) + 1) * P.ROPE_GROOVE_PITCH
    assert core >= needed, f"core {core:.1f} mm, needs {needed:.1f} mm"
