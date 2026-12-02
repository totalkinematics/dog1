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


def test_healthy_trot_and_fast_slider_moves_do_not_fault():
    """C5 (check 2026-12-02): the following-error fault, now summed over a window and counted only for joints
    slower than FOLLOW_STALL_RAD_S, stays quiet on the simulated robot: a full-speed trot, whose counted
    error peaks at 0.098 rad against the 0.15 rad limit, and 0.6 rad joint-mode steps at the 15 rad/s slew
    limit, which lag well past the limit while the joint moves."""
    import math
    import sys

    import mujoco
    import numpy as np

    from cad import parameters as P
    from sim import firmware_lib as fw

    sys.path.insert(0, str(ROOT / "sim"))
    import dog1_sim as S

    model = M.load()
    data = mujoco.MjData(model)
    M.reset_stand(model, data)
    ctl = S.Controller(model, data)
    names = [f"{leg}_{j}" for leg in M.LEGS for j in M.JOINTS]
    qadr = [int(model.joint(n).qposadr[0]) for n in names]
    dadr = [int(model.joint(n).dofadr[0]) for n in names]
    s = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), int(P.DRIVER_FEEDBACK_TIMEOUT_MS))
    s.limits(math.radians(P.TILT_FAULT_DEG), int(P.TILT_FAULT_MS), P.FOLLOW_ERROR_MAX_RAD, int(P.FOLLOW_ERROR_MS),
             int(P.FOLLOW_ERROR_WINDOW_MS))
    t = 0
    peak = 0.0

    def tick(**step):
        nonlocal t, peak
        ctl.step(**step)
        t += ctl.dt_ms
        if t % 10 == 0:
            for n in range(1, 13):
                s.heartbeat(n, t)
                s.encoder(n, t)
            s.command(t, True)
        err = np.abs(np.concatenate([ctl.targets[leg] for leg in M.LEGS]) - data.qpos[qadr])
        peak = max(peak, float(err.max()))
        err = fw.follow_errors(np.concatenate([ctl.targets[leg] for leg in M.LEGS]), data.qpos[qadr],
                               data.qvel[dadr])                   # as main.cpp's checkMotion
        i = int(np.argmax(err))
        s.motion(t, 0.0, float(err[i]), i + 1)
        assert s.update(t) == 1, (t, s.fault(), s.fault_node(), step)

    for n in range(1, 13):
        s.heartbeat(n, 0)
        s.encoder(n, 0)
    s.command(0, True)
    assert s.update(0) == 1
    for _ in range(500):
        tick()
    yaw0 = S.yaw_of(data.qpos[3:7])
    for _ in range(4000):
        tick(vx=float(P.GAIT_SPEED_MAX_MM_S), vy=0.0, wz=-S.HEADING_GAIN * S.wrap(S.yaw_of(data.qpos[3:7]) - yaw0),
             trot=True)
    assert 0.1 < peak < P.FOLLOW_ERROR_MAX_RAD
    stand = M.stand_joints()
    for j, d in ((1, 0.6), (1, -0.6), (2, 0.6), (2, -0.6)):
        for _ in range(3):                                   # three there-and-backs within a second each
            for q in (d, 0.0):
                req = {leg: v.copy() for leg, v in stand.items()}
                req["FL"][j] += q
                for _ in range(150):
                    tick(joints=req)
    assert peak > P.FOLLOW_ERROR_MAX_RAD                    # the steps did lag past the limit
