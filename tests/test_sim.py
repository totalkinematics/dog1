"""Spec acceptance checks 6 (simulated trot) and 8 (simulated camera), the model
against the firmware kinematics, and the actuated DOF count."""

import json

import pytest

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
    from sim.sim_server import body_tilt_rad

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
        s.motion(t, body_tilt_rad(ctl.roll, ctl.pitch_up), float(err[j]), j + 1)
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


def test_sim_has_no_phantom_joint_hard_stops_and_matches_d44_arm_pose():
    """Council R4 (OPUS-R4-7): dog1 has no physical joint hard stops (D43). MuJoCo joint range
    and actuator ctrlrange must be unclipped (forcerange kept) so poses past a per-joint limit
    stay past it and fault Pose (3) on arming, and poses in the widened D44 band arm and settle
    at <= 1 rad/s just like hardware."""
    import math
    import socket

    import mujoco
    import numpy as np

    from cad import parameters as P
    from dog1_pi.link import FLAG_ENABLE, Command, GaitMode
    from sim import firmware_lib as fw
    from sim.sim_server import MODE_ACTIVE, MODE_FAULT, SimRobot

    model = M.load()
    for leg in M.LEGS:
        for j in M.JOINTS:
            jid = model.joint(f"{leg}_{j}").id
            aid = model.actuator(f"{leg}_{j}").id
            assert model.jnt_limited[jid] == 0, f"{leg}_{j} still has a MuJoCo joint hard stop"
            assert model.actuator_ctrllimited[aid] == 0, f"{leg}_{j} still clamps ctrlrange"
            assert model.actuator_forcelimited[aid] == 1, f"{leg}_{j} lost actuator forcerange"
            assert model.actuator_forcerange[aid, 1] == pytest.approx(P.JOINT_TORQUE_MAX, rel=1e-5)

    a, b = socket.socketpair()
    for s in (a, b):
        s.setblocking(False)
    try:
        # (A) FR at [35 deg, 0, 0]: outside armPoseAllowed (> 30 / 0.9 = 33.33 deg).
        # Hold 100 ms in Idle: must NOT be pushed back inside 30 deg, and enabling must fault Pose (3, node 4).
        robot = SimRobot(b, lambda _: None, fps=0.0)
        robot._setup()
        past = np.radians([35.0, 0.0, 0.0])
        assert not fw.arm_pose_allowed(1, past)
        M.set_leg(robot.model, robot.data, "FR", past)
        robot.ctl.targets["FR"] = past.copy()
        for j, val in zip(M.JOINTS, past):
            robot.data.ctrl[M.ctrl_index(robot.model, "FR", j)] = float(val)
        mujoco.mj_forward(robot.model, robot.data)

        a.send(Command(seq=1, flags=0, gait=GaitMode.STAND).encode())
        for k in range(100):
            if k % 40 == 0:
                a.send(Command(seq=(2 + k // 40) & 0xFF, flags=0, gait=GaitMode.STAND).encode())
            robot._tick()
        fr_abad_deg = math.degrees(float(robot.data.qpos[robot.model.joint("FR_abad").qposadr[0]]))
        assert fr_abad_deg >= 34.5, f"OPUS-R4-7: FR_abad pushed back to {fr_abad_deg:.2f} deg in Idle"

        a.send(Command(seq=10, flags=FLAG_ENABLE, gait=GaitMode.STAND).encode())
        for _ in range(5):
            robot._tick()
        assert robot.mode == MODE_FAULT and (robot.sup.fault(), robot.sup.fault_node()) == (3, 4), (
            robot.mode, robot.sup.fault(), robot.sup.fault_node(),
        )

        # (B) FR at [32 deg, 0, 0]: outside allowed (30 deg) but inside D44 widened arm band (33.33 deg).
        # Hold 100 ms in Idle: must stay >= 31.5 deg, arm cleanly, and settle at <= 1 rad/s.
        robot = SimRobot(b, lambda _: None, fps=0.0)
        robot._setup()
        band = np.radians([32.0, 0.0, 0.0])
        assert not fw.allowed(1, band) and fw.arm_pose_allowed(1, band)
        M.set_leg(robot.model, robot.data, "FR", band)
        robot.ctl.targets["FR"] = band.copy()
        for j, val in zip(M.JOINTS, band):
            robot.data.ctrl[M.ctrl_index(robot.model, "FR", j)] = float(val)
        mujoco.mj_forward(robot.model, robot.data)

        a.send(Command(seq=20, flags=0, gait=GaitMode.STAND).encode())
        for k in range(100):
            if k % 40 == 0:
                a.send(Command(seq=(21 + k // 40) & 0xFF, flags=0, gait=GaitMode.STAND).encode())
            robot._tick()
        fr_abad_deg = math.degrees(float(robot.data.qpos[robot.model.joint("FR_abad").qposadr[0]]))
        assert fr_abad_deg >= 31.5, f"OPUS-R4-7: FR_abad clamped to {fr_abad_deg:.2f} deg in Idle"

        a.send(Command(seq=30, flags=FLAG_ENABLE, gait=GaitMode.STAND).encode())
        for _ in range(15):
            robot._tick()
            if robot.mode == MODE_ACTIVE and robot.sup.closed_loop_confirmed():
                break
        assert robot.mode == MODE_ACTIVE and robot.sup.closed_loop_confirmed()
        arm_step = P.ARM_SPEED_MAX_RAD_S * robot.ctl.dt
        peak_step = 0.0
        for _ in range(30):
            prev = robot.ctl.targets["FR"].copy()
            robot._tick()
            step = float(np.abs(robot.ctl.targets["FR"] - prev).max())
            peak_step = max(peak_step, step)
            assert step <= arm_step + 1e-5, f"widened-band settle slewed at {step / robot.ctl.dt:.2f} rad/s"
        assert peak_step >= 0.5 * arm_step and robot.settling is True
    finally:
        a.close()
        b.close()


def test_sim_tof_enforces_short_mode_max_range_and_goes_stale():
    """Council R4 (OPUS-R4-9): simulated VL53L1X must enforce TOF_RANGE_MAX_MM (1350 mm in Short
    mode) so pitching 10 deg nose-up produces invalid readings and blocks forward walking after
    TOF_STALE_MS (200 ms), matching real hardware."""
    import math

    import mujoco

    from cad import parameters as P
    from sim import dog1_sim as S

    assert P.TOF_DISTANCE_MODE == "short"
    assert 0.0 < P.TOF_RANGE_MAX_MM <= P.TOF_MODE_RANGE_MAX_MM[P.TOF_DISTANCE_MODE]

    model = M.load()
    data = mujoco.MjData(model)
    M.reset_stand(model, data)
    ctl = S.Controller(model, data)

    # Level stance: ~965 mm ground return is within Short mode's 1350 mm cap -> valid & clear.
    for _ in range(100):
        ctl.hold()
    assert not ctl.obstacle_blocked()
    assert 900.0 < ctl.range_mm < 1050.0, ctl.range_mm

    # Pitch torso 10 deg nose-up (rotation about +Y by -10 deg -> pitch_up = +10 deg) for 250 ms.
    # Ground slant is ~2100 mm > 1350 mm -> treated as invalid -> goes stale (> 200 ms) -> blocked!
    half = math.radians(-10.0) / 2.0
    q_up = (math.cos(half), 0.0, math.sin(half), 0.0)
    for _ in range(250):
        data.qpos[0:3] = (0.0, 0.0, P.STANDING_HEIGHT_NOM * M.MM)
        data.qpos[3:7] = q_up
        data.qvel[:] = 0.0
        mujoco.mj_forward(model, data)
        ctl.sense()
        ctl.t_ms += ctl.dt_ms
    assert ctl.pitch_up > math.radians(9.0), math.degrees(ctl.pitch_up)
    assert float(data.sensor("tof").data[0]) > P.TOF_RANGE_MAX_MM * M.MM
    assert ctl.range_mm == 0.0, f"out-of-range reading was kept as {ctl.range_mm} mm"
    assert ctl.obstacle_blocked(), "sim ToF failed to go stale past Short-mode max range"


def test_r16_sim_parity_tick0_tilt_and_finite_checks():
    """R16 sim parity:
    (1) Controller initializes roll & pitch_up to NaN (not 0.0 level).
    (2) SimRobot calls ctl.sense() before _check_motion so a tipped robot (including diagonal
        35 deg / 35 deg = 47.85 deg > 45 deg) rejects arming on tick 0 with FaultCode::Tilt (4).
    (3) Tilt & telemetry range helpers use explicit math.isfinite (never max(0.0, nan) == 0.0
        and never crashing round(nan)/round(inf))."""
    import math
    import socket

    import mujoco

    from cad import parameters as P
    from dog1_pi.link import FLAG_ENABLE, Command, GaitMode, SlipDecoder, Telemetry
    from sim import dog1_sim as S
    from sim.sim_server import MODE_FAULT, SimRobot, body_tilt_rad

    # (1) Controller starts with NaN roll & pitch_up
    model = M.load()
    data = mujoco.MjData(model)
    M.reset_stand(model, data)
    ctl = S.Controller(model, data)
    assert math.isnan(ctl.roll) and math.isnan(ctl.pitch_up)

    # (3) Explicit math.isfinite in body_tilt_rad
    assert math.isnan(body_tilt_rad(0.0, float("nan")))
    assert math.isnan(body_tilt_rad(float("nan"), 0.0))
    assert math.isnan(body_tilt_rad(float("inf"), 0.0))
    assert math.degrees(body_tilt_rad(math.radians(35.0), math.radians(35.0))) > P.TILT_FAULT_DEG

    # (2) Tick-0 tipped arming rejected on tick 0 (both 60 deg roll and 35/35 deg diagonal!)
    for roll_deg, pitch_deg in ((60.0, 0.0), (35.0, 35.0)):
        a, b = socket.socketpair()
        for s in (a, b):
            s.setblocking(False)
        try:
            robot = SimRobot(b, lambda _: None, fps=0.0)
            robot._setup()
            # Build quaternion from roll (X) and pitch (Y)
            cr, sr = math.cos(math.radians(roll_deg) / 2), math.sin(math.radians(roll_deg) / 2)
            cp, sp = math.cos(math.radians(pitch_deg) / 2), math.sin(math.radians(pitch_deg) / 2)
            # q = q_y * q_x
            robot.data.qpos[3:7] = (cp * cr, cp * sr, sp * cr, -sp * sr)
            mujoco.mj_forward(robot.model, robot.data)
            # Send enable=False then enable=True before tick 0 so rising edge is evaluated AT tick 0!
            a.send(Command(seq=1, flags=0, gait=GaitMode.STAND).encode())
            a.send(Command(seq=2, flags=FLAG_ENABLE, gait=GaitMode.STAND).encode())
            robot._tick()
            assert robot.mode == MODE_FAULT and robot.sup.fault() == 4, (
                roll_deg, pitch_deg, robot.mode, robot.sup.fault(),
            )
            # Telemetry with non-finite range_mm must emit 0 and never crash round(nan)/round(inf).
            for bad_r in (float("nan"), float("inf"), float("-inf"), -5.0):
                robot.ctl.range_mm = bad_r
                robot._send_telemetry()
            raw = a.recv(4096)
            pkts = [Telemetry.decode(p) for p in SlipDecoder().feed(raw)]
            assert len(pkts) >= 4 and all(p is not None and p.range_mm == 0 for p in pkts[-4:])
        finally:
            a.close()
            b.close()


def test_sim_server_start_raises_timeout_and_cleans_up_when_ready_wait_times_out(monkeypatch):
    """CARBON-R16-5: SimServer.start() must check the boolean return of self.robot.ready.wait(120)
    and raise TimeoutError (cleaning up thread and socketpair) when wait() returns False even if
    self.robot.error is None, while still raising RuntimeError when self.robot.error is set."""
    import asyncio
    import os
    import threading

    from sim import sim_server as SS

    class FakeReady:
        def __init__(self, result: bool):
            self._result = result
            self.waits = []

        def wait(self, timeout=None):
            self.waits.append(timeout)
            return self._result

    created = []

    def make_fake_robot(wait_result: bool, error: str | None = None):
        class FakeRobot:
            def __init__(self, link, publish, fps=SS.DEFAULT_FPS, obstacle_mm=None):
                self.link = link
                self.link_fd = link.fileno()
                self.ready = FakeReady(wait_result)
                self.error = error
                self.stop_event = threading.Event()
                self.started = False
                self.joined = False
                created.append(self)

            def start(self):
                self.started = True

            def join(self, timeout=None):
                self.joined = True

        return FakeRobot

    async def body():
        # (1) ready.wait(120) returns False with error=None -> TimeoutError + full cleanup
        created.clear()
        monkeypatch.setattr(SS, "SimRobot", make_fake_robot(wait_result=False, error=None))
        srv = SS.SimServer(fps=0.0)
        try:
            with pytest.raises(TimeoutError):
                await srv.start()
        finally:
            await srv.stop()
        assert len(created) == 1
        bot = created[0]
        assert bot.started is True and bot.ready.waits == [120]
        assert bot.stop_event.is_set() and bot.joined is True
        assert srv.server is None and srv.bridge is None and srv.robot is None and srv._socks is None
        with pytest.raises(OSError):
            os.fstat(bot.link_fd)  # socketpair closed cleanly

        # (2) self.robot.error set -> still raises RuntimeError + full cleanup
        created.clear()
        monkeypatch.setattr(SS, "SimRobot", make_fake_robot(wait_result=True, error="RuntimeError: EGL boom"))
        srv2 = SS.SimServer(fps=0.0)
        try:
            with pytest.raises(RuntimeError, match="EGL boom"):
                await srv2.start()
        finally:
            await srv2.stop()
        assert srv2.server is None and srv2.bridge is None and srv2.robot is None and srv2._socks is None
        assert created[0].stop_event.is_set() and created[0].joined is True
        with pytest.raises(OSError):
            os.fstat(created[0].link_fd)

    asyncio.run(body())
