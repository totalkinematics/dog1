"""Spec acceptance checks 6 (simulated trot) and 8 (simulated camera), the model
against the firmware kinematics, and the actuated DOF count."""

import json

from conftest import PY, ROOT, run, tail
from sim import model as M


def test_model_matches_firmware_and_stands():
    r = run([PY, "-m", "sim.model", "--check"], timeout=600)
    assert r.returncode == 0 and "OK" in r.stdout, tail(r)


def test_check6_trots_forward_without_falling(tmp_path):
    out = tmp_path / "walk.json"
    r = run([PY, "sim/dog1_sim.py", "--headless", "--json", out], timeout=900)
    assert r.returncode == 0, tail(r)
    d = json.loads(out.read_text())
    assert d["steps"] == 15000 and d["fell"] is None
    assert all(d["checks"].values()), d["checks"]
    assert d["distance_mm"] >= 5000 and d["speed_mm_s"] >= 400
    assert d["max_tilt_deg"] <= 10 and d["min_clearance_mm"] > 150


def test_check8_virtual_camera_feeds_the_video_pipeline():
    r = run([PY, "sim/virtual_camera.py", "--test"], timeout=300)
    assert r.returncode == 0 and r.stdout.rstrip().endswith("OK"), tail(r)


def test_actuated_dof_is_12():
    m = M.load()
    assert m.nu == 12
    names = {m.actuator(i).name for i in range(m.nu)}
    assert names == {f"{leg}_{j}" for leg in M.LEGS for j in M.JOINTS}
    joints_h = (ROOT / "firmware" / "include" / "joints.h").read_text()
    assert "kNodeCount = kLegCount * kJointsPerLeg" in joints_h and "kJointsPerLeg = 3" in joints_h
