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


def test_trot_holds_at_the_torque_constant_limit_with_a_held_command(monkeypatch):
    """Neon review 2026-12-02 C31 (4), M26 (simulation half), idea i1. The simulator caps joint torque at the vendor's
    9.4 Nm and updates the command every 1 ms; the driver's torque constant gives 8.66 Nm at 20.6 A, and the CAN
    command arrives every 5 ms. Under both, a 600 mm/s trot must still not fault, keep its counted following error
    under the 0.15 rad limit (measured 0.100 rad; 0.098 rad stock), and the range sensor's lower ROI edge
    (-26.75 deg), which the single centre ray does not model, must never read under the obstacle threshold on flat
    ground (measured 676 mm against 633 mm). Rope stretch, friction and a loaded stand-up are still not modelled:
    commissioning reads the margin on hardware (docs/calibration.md section 8)."""
    import math

    import mujoco
    import numpy as np

    from cad import parameters as P
    from sim import dog1_sim as S
    from sim import firmware_lib as fw

    hold_steps = 5
    torque = P.MOTOR_KT_NM_PER_A * P.DRIVER_CURRENT_LIM_A * P.CAPSTAN_RATIO * P.CAPSTAN_EFFICIENCY  # 8.66 Nm

    class Held:  # the CAN command hold: the driver keeps its last Set_Input_Pos for hold_steps ms
        def __init__(self):
            self.n, self.ctrl = 0, None

        def __getattr__(self, name):
            return getattr(mujoco, name)

        def mj_step(self, m, d):
            if self.ctrl is None or self.n % hold_steps == 0:
                self.ctrl = d.ctrl.copy()
            else:
                d.ctrl[:] = self.ctrl
            self.n += 1
            mujoco.mj_step(m, d)

    monkeypatch.setattr(S, "mujoco", Held())
    low = math.radians(P.TOF_PITCH_DEG - P.TOF_ROI_HALF_FOV_DEG)
    xml = M.mjcf()
    site = (f'<site name="tof_low" pos="{P.TOF_MOUNT_X / 1000} {P.TOF_MOUNT_Y / 1000} {P.TOF_MOUNT_Z / 1000}" '
            f'zaxis="{math.cos(low)} 0 {math.sin(low)}" size="0.005"/>\n      ')
    i = xml.index('<site name="tof"')
    xml = xml[:i] + site + xml[i:]
    xml = xml.replace('<rangefinder name="tof" site="tof"/>',
                      '<rangefinder name="tof" site="tof"/>\n    <rangefinder name="tof_low" site="tof_low"/>')
    model = mujoco.MjModel.from_xml_string(xml)
    model.actuator_forcerange[:, 0], model.actuator_forcerange[:, 1] = -torque, torque
    data = mujoco.MjData(model)
    M.reset_stand(model, data)
    ctl = S.Controller(model, data)
    names = [f"{leg}_{j}" for leg in M.LEGS for j in M.JOINTS]
    qadr = [int(model.joint(n).qposadr[0]) for n in names]
    dadr = [int(model.joint(n).dofadr[0]) for n in names]
    s = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), int(P.DRIVER_FEEDBACK_TIMEOUT_MS))
    s.limits(math.radians(P.TILT_FAULT_DEG), int(P.TILT_FAULT_MS), P.FOLLOW_ERROR_MAX_RAD, int(P.FOLLOW_ERROR_MS),
             int(P.FOLLOW_ERROR_WINDOW_MS))
    for n in range(1, 13):
        s.heartbeat(n, 0)
        s.encoder(n, 0)
    s.command(0, False)  # enable off first: a reset supervisor arms only on an edge it saw
    s.command(0, True)
    s.motion(0, 0.0)
    assert s.update(0) == 1
    t, peak, rays, x0, yaw0 = 0, 0.0, [], 0.0, 0.0
    for k in range(500 + 4000):
        if k == 500:
            yaw0, x0 = S.yaw_of(data.qpos[3:7]), float(data.qpos[0])
        if k >= 500:
            ctl.step(vx=float(P.GAIT_SPEED_MAX_MM_S), wz=-S.HEADING_GAIN * S.wrap(S.yaw_of(data.qpos[3:7]) - yaw0),
                     trot=True)
        else:
            ctl.step()
        t += ctl.dt_ms
        if t % 10 == 0:
            for n in range(1, 13):
                s.heartbeat(n, t)
                s.encoder(n, t)
            s.command(t, True)
        err = fw.follow_errors(np.concatenate([ctl.targets[leg] for leg in M.LEGS]), data.qpos[qadr],
                               data.qvel[dadr])
        j = int(np.argmax(err))
        if k >= 500:
            peak = max(peak, float(err.max()))
            if t % int(P.TOF_PERIOD_MS) == 0:
                r = float(data.sensor("tof_low").data[0])  # every ray must hit the floor: a miss blocks walking
                rays.append((r * 1000.0, fw.obstacle_threshold(ctl.pitch_up)))
        s.motion(t, max(abs(ctl.roll), abs(ctl.pitch_up)), float(err[j]), j + 1)
        assert s.update(t) == 1, (t, s.fault(), s.fault_node())
    assert peak < P.FOLLOW_ERROR_MAX_RAD, peak
    assert len(rays) >= 4000 // int(P.TOF_PERIOD_MS) and all(r >= th for r, th in rays), min(r - th for r, th in rays)
    assert float(data.qpos[0]) - x0 > 1.6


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
    s.command(0, False)  # enable off first: a reset supervisor arms only on an edge it saw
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
