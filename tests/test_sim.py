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
        import socket

        # (1) ready.wait(120) returns False with error=None -> TimeoutError + start() self-cleanup
        # Assert cleanup BEFORE calling srv.stop() so removing start()'s except BaseException fails immediately (OPUS-R17-2).
        created.clear()
        monkeypatch.setattr(SS, "SimRobot", make_fake_robot(wait_result=False, error=None))
        srv = SS.SimServer(fps=0.0)
        try:
            with pytest.raises(TimeoutError):
                await srv.start()
            assert len(created) == 1
            bot = created[0]
            assert bot.started is True and bot.ready.waits == [120]
            assert bot.stop_event.is_set() and bot.joined is True
            assert srv.server is None and srv.bridge is None and srv.robot is None and srv._socks is None
            with pytest.raises(OSError):
                os.fstat(bot.link_fd)  # socketpair closed cleanly by start() itself
        finally:
            await srv.stop()

        # (2) self.robot.error set -> still raises RuntimeError + start() self-cleanup
        created.clear()
        monkeypatch.setattr(SS, "SimRobot", make_fake_robot(wait_result=True, error="RuntimeError: EGL boom"))
        srv2 = SS.SimServer(fps=0.0)
        try:
            with pytest.raises(RuntimeError, match="EGL boom"):
                await srv2.start()
            assert len(created) == 1
            assert srv2.server is None and srv2.bridge is None and srv2.robot is None and srv2._socks is None
            assert created[0].stop_event.is_set() and created[0].joined is True
            with pytest.raises(OSError):
                os.fstat(created[0].link_fd)
        finally:
            await srv2.stop()

        # (3) bind failure after ready -> start() self-cleans bridge/robot/socketpair before any external stop()
        created.clear()
        monkeypatch.setattr(SS, "SimRobot", make_fake_robot(wait_result=True, error=None))
        blocker = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            blocker.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            blocker.bind(("127.0.0.1", 0))
            blocker.listen(1)
            busy_port = blocker.getsockname()[1]
            srv3 = SS.SimServer(host="127.0.0.1", port=busy_port, fps=0.0)
            try:
                with pytest.raises(OSError):
                    await srv3.start()
                assert len(created) == 1
                assert srv3.server is None and srv3.bridge is None and srv3.robot is None and srv3._socks is None
                assert created[0].stop_event.is_set() and created[0].joined is True
                with pytest.raises(OSError):
                    os.fstat(created[0].link_fd)
            finally:
                await srv3.stop()
        finally:
            blocker.close()

        # (4) amain() wraps srv.start() inside try/finally so stop() runs as a second cleanup layer if start() fails
        import argparse

        stopped = []

        class FailingSimServer:
            def __init__(self, *args, **kwargs):
                pass

            async def start(self):
                raise RuntimeError("start boom")

            async def stop(self):
                stopped.append(True)

        monkeypatch.setattr(SS, "SimServer", FailingSimServer)
        with pytest.raises(RuntimeError, match="start boom"):
            await SS.amain(argparse.Namespace(host="127.0.0.1", port=0, fps=0.0, obstacle=None))
        assert stopped == [True]

    asyncio.run(body())


def test_dog1_sim_fall_check_uses_3d_body_tilt_rad(monkeypatch):
    """Council R18 (OPUS-R17-1): dog1_sim.py's 45 deg fall check must use the shared compiled
    C++ body_tilt_rad (acos(cos(roll)*cos(pitch))), so a 33 deg / 33 deg diagonal lean
    (45.3 deg 3D tilt > TILT_FAULT_DEG) is flagged as fallen while 32 deg / 32 deg (44.0 deg) is not."""
    import math

    import mujoco

    from cad import parameters as P
    from sim import dog1_sim as S

    # Unit check on the shared predicate
    assert S.torso_fell(math.radians(33.0), math.radians(33.0), 0.30) is True
    assert S.torso_fell(math.radians(32.0), math.radians(32.0), 0.30) is False
    assert S.torso_fell(math.radians(45.5), 0.0, 0.30) is True
    assert S.torso_fell(0.0, 0.0, 0.14) is True
    assert S.torso_fell(float("nan"), 0.0, 0.30) is True

    # End-to-end dog1_sim.run() check driving a 33/33 deg (fallen) and 32/32 deg (not fallen) quaternion
    def quat_rp(roll_deg: float, pitch_deg: float):
        cr, sr = math.cos(math.radians(roll_deg) / 2), math.sin(math.radians(roll_deg) / 2)
        cp, sp = math.cos(math.radians(pitch_deg) / 2), math.sin(math.radians(pitch_deg) / 2)
        return (cp * cr, cp * sr, sp * cr, -sp * sr)

    monkeypatch.setattr(S, "SETTLE_S", 0.0)

    for roll_deg, pitch_deg, expect_fell in ((33.0, 33.0, True), (32.0, 32.0, False)):
        q_lean = quat_rp(roll_deg, pitch_deg)

        def fake_step(self, *args, **kwargs):
            self.data.qpos[0:3] = (0.0, 0.0, 0.30)
            self.data.qpos[3:7] = q_lean
            mujoco.mj_forward(self.model, self.data)
            self.t_ms += self.dt_ms
            return True

        monkeypatch.setattr(S.Controller, "step", fake_step)
        r = S.run(steps=1, headless=True)
        assert r["max_tilt_deg"] == pytest.approx(roll_deg, abs=0.5)
        if expect_fell:
            assert r["max_tilt3d_deg"] > P.TILT_FAULT_DEG
            assert r["fell"] is not None and "tipped" in r["fell"]
            assert S.evaluate(r)["did not fall"] is False
        else:
            assert r["max_tilt3d_deg"] < P.TILT_FAULT_DEG
            assert r["fell"] is None
            assert S.evaluate(r)["did not fall"] is True


def test_sim_server_stop_does_not_hang_with_stalled_video_client():
    """Council R18 (NEON-R17-1): SimServer.stop() must complete cleanly within CLOSE_TIMEOUT_S
    even when a /video client stops reading mid-stream under live CameraRenderer 720p frames."""
    import asyncio
    import base64
    import socket
    import time

    from sim.sim_server import SimServer

    async def body():
        loop = asyncio.get_running_loop()
        srv = SimServer(host="127.0.0.1", port=0, fps=30.0)
        port = await srv.start()
        cli = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        cli.setblocking(False)
        try:
            await loop.sock_connect(cli, ("127.0.0.1", port))
            key = base64.b64encode(b"0123456789abcdef").decode()
            req = (
                f"GET /video HTTP/1.1\r\n"
                f"Host: 127.0.0.1:{port}\r\n"
                f"Upgrade: websocket\r\n"
                f"Connection: Upgrade\r\n"
                f"Sec-WebSocket-Key: {key}\r\n"
                f"Sec-WebSocket-Version: 13\r\n\r\n"
            ).encode()
            await loop.sock_sendall(cli, req)
            hdr = b""
            while b"\r\n\r\n" not in hdr:
                hdr += await asyncio.wait_for(loop.sock_recv(cli, 4096), 2.0)
            assert b"101 " in hdr
            for _ in range(50):
                if srv.server.all_connections:
                    break
                await asyncio.sleep(0.01)
            assert len(srv.server.all_connections) == 1
            ws = next(iter(srv.server.all_connections))
            # Wait until live 30 fps CameraRenderer fills SO_SNDBUF and buffers a frame in ws.transport,
            # then let >= 5 more frames publish while stalled so unguarded writes would trip > 32 KiB pause_writing().
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline and ws.transport.get_write_buffer_size() == 0:
                await asyncio.sleep(0.02)
            assert ws.transport.get_write_buffer_size() > 0, "live /video stream never backed up"
            stalled_at = srv.robot.stats["frames"]
            more_deadline = time.monotonic() + 2.0
            while time.monotonic() < more_deadline and srv.robot.stats["frames"] < stalled_at + 5:
                await asyncio.sleep(0.02)
            assert srv.robot.stats["frames"] >= stalled_at + 5
            assert ws.paused is False, "stalled /video client tripped pause_writing()"
            # Now stop SimServer while client is still open and not reading: must finish in ~CLOSE_TIMEOUT_S (2 s).
            await asyncio.wait_for(srv.stop(), 6.0)
            assert srv.server is None and srv.robot is None and srv.bridge is None
        finally:
            cli.close()
            if srv.server is not None or srv.robot is not None:
                # Abort any stalled server-side transport so teardown never hangs on test failure
                if srv.server is not None:
                    for c in list(srv.server.all_connections):
                        if getattr(c, "transport", None) is not None:
                            c.transport.abort()
                await asyncio.wait_for(srv.stop(), 6.0)

    asyncio.run(body())


def test_sim_server_hello_video_flag_and_zero_fps_closes_video_with_1011():
    """Council R23 (NEON-R22-3 / CARBON-R22-3): SimServer must include 'video': self.fps > 0 in hello
    (matching firmware/pi/dog1_pi/protocol.py) and close /video with 1011 'camera unavailable' when fps <= 0."""
    import asyncio
    import json

    from websockets.asyncio.client import connect
    from websockets.exceptions import ConnectionClosed

    from sim.sim_server import SimServer

    async def body():
        # (1) fps=0.0 -> hello["video"] is False and /video closes cleanly with 1011 camera unavailable
        srv0 = SimServer(host="127.0.0.1", port=0, fps=0.0)
        port0 = await srv0.start()
        try:
            async with connect(f"ws://127.0.0.1:{port0}/control") as ctrl:
                hello0 = json.loads(await asyncio.wait_for(ctrl.recv(), 2.0))
                assert hello0["type"] == "hello" and hello0["source"] == "sim", hello0
                assert hello0.get("video") is False, f"expected video=False in fps=0 hello: {hello0}"
            async with connect(f"ws://127.0.0.1:{port0}/video") as vid:
                with pytest.raises(ConnectionClosed) as exc_info:
                    await asyncio.wait_for(vid.recv(), 2.0)
                assert exc_info.value.rcvd is not None
                assert exc_info.value.rcvd.code == 1011, exc_info.value.rcvd
                assert "camera unavailable" in exc_info.value.rcvd.reason.lower(), exc_info.value.rcvd
        finally:
            await asyncio.wait_for(srv0.stop(), 6.0)

        # (2) fps>0 -> hello["video"] is True and /video streams a JPEG frame
        srv5 = SimServer(host="127.0.0.1", port=0, fps=5.0)
        port5 = await srv5.start()
        try:
            async with connect(f"ws://127.0.0.1:{port5}/control") as ctrl:
                hello5 = json.loads(await asyncio.wait_for(ctrl.recv(), 2.0))
                assert hello5["type"] == "hello" and hello5["source"] == "sim", hello5
                assert hello5.get("video") is True, f"expected video=True in fps=5 hello: {hello5}"
            async with connect(f"ws://127.0.0.1:{port5}/video") as vid:
                frame = await asyncio.wait_for(vid.recv(), 5.0)
                assert isinstance(frame, (bytes, bytearray)) and frame[:2] == b"\xff\xd8", len(frame)
        finally:
            await asyncio.wait_for(srv5.stop(), 6.0)

    asyncio.run(body())


def test_r26_sim_server_validates_fps_and_obstacle_inputs():
    """Council R26 (NEON-R25-3 / CARBON-R25-3): sim_server.py must reject non-finite, negative,
    boolean, or subnormal-reciprocal --fps and non-finite/boolean --obstacle across CLI parse(),
    SimServer.__init__(), SimRobot.__init__(), and model_xml() before advertising hello.video=True."""
    import socket

    from sim import sim_server as SS

    # (1) CLI parse() rejects bad --fps and --obstacle with SystemExit(2)
    for bad_argv in (
        ["--fps", "-1"],
        ["--fps", "-0.01"],
        ["--fps", "nan"],
        ["--fps", "inf"],
        ["--fps", "-inf"],
        ["--fps", "1e-320"],
        ["--fps", "1e-310"],
        ["--obstacle", "nan"],
        ["--obstacle", "inf"],
        ["--obstacle", "-inf"],
        ["--obstacle", "0"],
        ["--obstacle", "-1"],
        ["--obstacle", "-500"],
    ):
        with pytest.raises(SystemExit) as exc_info:
            SS.parse(bad_argv)
        assert exc_info.value.code == 2, (bad_argv, exc_info.value.code)

    ok_zero = SS.parse(["--fps", "0", "--obstacle", "1500"])
    assert ok_zero.fps == 0.0 and ok_zero.obstacle == 1500.0
    ok_none = SS.parse(["--fps", "15"])
    assert ok_none.fps == 15.0 and ok_none.obstacle is None

    # (2) SimServer and SimRobot reject invalid fps and obstacle_mm with ValueError
    a, b = socket.socketpair()
    try:
        for bad_fps in (-5.0, -0.001, float("nan"), float("inf"), float("-inf"), True, False, 1e-320, 1e-310, 10**400):
            with pytest.raises(ValueError):
                SS.SimServer(fps=bad_fps)
            with pytest.raises(ValueError):
                SS.SimRobot(b, lambda _: None, fps=bad_fps)

        for bad_obs in (float("nan"), float("inf"), float("-inf"), 0, 0.0, -1.0, -500.0, True, False, 10**400):
            with pytest.raises(ValueError):
                SS.model_xml(bad_obs)
            with pytest.raises(ValueError):
                SS.SimServer(fps=0.0, obstacle_mm=bad_obs)
            with pytest.raises(ValueError):
                SS.SimRobot(b, lambda _: None, fps=0.0, obstacle_mm=bad_obs)

        # Valid boundaries succeed cleanly
        assert "<geom name=\"obstacle\"" in SS.model_xml(1500.0)
        assert "<geom name=\"obstacle\"" not in SS.model_xml(None)
        bot0 = SS.SimRobot(b, lambda _: None, fps=0.0)
        assert bot0.frame_period is None
        bot10 = SS.SimRobot(b, lambda _: None, fps=10.0)
        assert bot10.frame_period == pytest.approx(0.1)
    finally:
        a.close()
        b.close()


def test_r51_sim_server_refuses_non_loopback_host():
    """Council R51 (Opus O5 / F1): SimServer runs without a token (D41) and must refuse
    non-loopback bind hosts in both CLI parse() and SimServer.__init__()."""
    from sim import sim_server as SS

    for bad_host in ("0.0.0.0", "::", "192.168.1.10", "example.com", ""):
        with pytest.raises(SystemExit) as exc_info:
            SS.parse(["--host", bad_host])
        assert exc_info.value.code == 2, (bad_host, exc_info.value.code)
        with pytest.raises(ValueError):
            SS.SimServer(host=bad_host, fps=0.0)

    for ok_host in ("127.0.0.1", "localhost", "::1"):
        parsed = SS.parse(["--host", ok_host])
        assert parsed.host == ok_host
        srv = SS.SimServer(host=ok_host, fps=0.0)
        assert srv.host == ok_host


def test_r54_firmware_lib_preserves_siblings_hashes_compiler_and_copies_step_targets(tmp_path, monkeypatch):
    """Council R54 (OPUS-R53-3 / I-25): firmware_lib.build() never deletes sibling build folders
    (eliminating the concurrent FileNotFoundError race), hashes resolved CXX + --version into
    the cache key, and step_targets() never aliases or mutates contiguous float32 inputs."""
    import os
    import stat
    import numpy as np
    from sim import firmware_lib as fw

    # Redirect BUILD into tmp_path so we don't pollute sim/.build during the test.
    build_root = tmp_path / "build"
    sibling = build_root / "deadbeefcafebabe"
    sibling.mkdir(parents=True)
    in_flight = sibling / ".libdog1fw.dylib.99999.tmp"
    in_flight.write_bytes(b"in-flight-build")

    monkeypatch.setattr(fw, "BUILD", build_root)
    fw._compiler_identity.cache_clear()
    out1 = fw.build()
    assert out1.exists()
    assert sibling.exists() and in_flight.exists(), "OPUS-R53-3: build() deleted sibling build directory"

    # A distinct CXX wrapper returning a different --version must hash to a distinct directory
    # and still keep out1 + sibling intact.
    real_cxx = os.environ.get("CXX", "c++")
    wrapper = tmp_path / "cxx_alt.sh"
    wrapper.write_text(
        f"#!/bin/sh\n"
        f"if [ \"$1\" = \"--version\" ]; then echo 'dog1-alt-cxx 99.0'; exit 0; fi\n"
        f"exec {real_cxx} \"$@\"\n"
    )
    wrapper.chmod(wrapper.stat().st_mode | stat.S_IXUSR)
    monkeypatch.setenv("CXX", str(wrapper))
    fw._compiler_identity.cache_clear()
    out2 = fw.build()
    assert out2.exists()
    assert out2.parent != out1.parent, f"OPUS-R53-3: switching CXX reused cache key {out1.parent}"
    assert out1.exists() and sibling.exists() and in_flight.exists()

    # I-25: step_targets() must not mutate a contiguous float32 targets array in place.
    orig = np.zeros((4, 3), dtype=np.float32)
    req = np.full((4, 3), 0.1, dtype=np.float32)
    nxt, reached, rej = fw.step_targets(orig, req, [True, True, True, True], 0.01, settling=False)
    assert rej == 0 and reached is True
    assert np.allclose(nxt, 0.1, atol=1e-5)
    assert np.all(orig == 0.0), f"I-25: step_targets mutated caller float32 input in place: {orig}"


def test_r54_sim_max_lag_drop_whole_ms_timestep_and_runtime_crash_surfacing(monkeypatch):
    """Council R54 (I-7 SS4, I-20, I-23):
    (1) SimRobot._loop() drops lag past MAX_LAG_S instead of spinning to catch up (kills SS4).
    (2) Controller rejects non-whole-ms timesteps (I-20).
    (3) Post-startup SimRobot crash shuts down socketpair and surfaces RuntimeError in amain() (I-23)."""
    import argparse
    import asyncio
    import socket
    import types
    import mujoco
    from sim import dog1_sim as S
    from sim import sim_server as SS

    # (1) I-20: Controller rejects fractional-ms timestep.
    model = M.load()
    model.opt.timestep = 0.0015
    data = mujoco.MjData(model)
    with pytest.raises(ValueError, match="whole millisecond"):
        S.Controller(model, data)

    # (2) I-7 (SS4): 2.0 s host clock jump drops ~(2.0 - MAX_LAG_S) s instead of running 2000 ticks.
    a, b = socket.socketpair()
    try:
        bot = SS.SimRobot(b, lambda _: None, fps=0.0)
        bot.ctl = types.SimpleNamespace(t_ms=0)
        bot.cam = None
        bot.data = types.SimpleNamespace(qpos=[0.0, 0.0, 0.0])
        ticks = [0]

        def fake_tick():
            ticks[0] += 1
            bot.ctl.t_ms += 1

        bot._tick = fake_tick
        clock_vals = iter([100.0, 102.0])

        def fake_monotonic():
            try:
                return next(clock_vals)
            except StopIteration:
                bot.stop_event.set()
                return 102.0

        def fake_sleep(_):
            bot.stop_event.set()

        monkeypatch.setattr(SS.time, "monotonic", fake_monotonic)
        monkeypatch.setattr(SS.time, "sleep", fake_sleep)
        bot._loop()
        assert bot.stats["dropped_s"] == pytest.approx(2.0 - SS.MAX_LAG_S, abs=0.02), bot.stats
        assert 200 <= ticks[0] <= 260, f"SS4: expected ~250 ticks (MAX_LAG_S), ran {ticks[0]}"
    finally:
        a.close()
        b.close()

    # (3) I-23: post-startup crash in SimRobot._loop() surfaces RuntimeError in amain().
    orig_loop = SS.SimRobot._loop

    def exploding_loop(self):
        raise RuntimeError("injected physics crash")

    monkeypatch.setattr(SS.SimRobot, "_loop", exploding_loop)
    try:
        async def run_crash():
            args = argparse.Namespace(host="127.0.0.1", port=0, fps=0.0, obstacle=None)
            with pytest.raises(RuntimeError, match="injected physics crash"):
                await asyncio.wait_for(SS.amain(args), timeout=10.0)

        asyncio.run(run_crash())
    finally:
        monkeypatch.setattr(SS.SimRobot, "_loop", orig_loop)


def test_r55_firmware_lib_multithread_cold_cache_build_and_lib(tmp_path, monkeypatch):
    """Council R55 (NEON-R54-1): firmware_lib.build() and lib() must be race-free under concurrent
    multi-thread cold-cache invocations, serialize intra-process compilation, use per-invocation
    unique sibling temp paths (race-free even without intra-process lock), and leave zero .tmp files."""
    import contextlib
    import ctypes
    import stat
    import subprocess
    import threading
    from sim import firmware_lib as fw

    orig_run = fw.subprocess.run
    orig_lib_cache = fw._LIB_CACHE
    compile_lock = threading.Lock()
    compile_outputs: list[str] = []

    def spy_run(cmd, *args, **kwargs):
        if isinstance(cmd, (list, tuple)) and "-shared" in cmd and "-o" in cmd:
            out_arg = cmd[cmd.index("-o") + 1]
            with compile_lock:
                compile_outputs.append(str(out_arg))
        return orig_run(cmd, *args, **kwargs)

    monkeypatch.setattr(fw.subprocess, "run", spy_run)

    # (1) 4 synchronized threads calling build() against a cold cache across 3 rounds:
    #     0 exceptions, identical Path per round, 1 compile per round, distinct temp names, 0 .tmp leftovers.
    all_round_tmps: list[str] = []
    for round_idx in range(3):
        build_dir = tmp_path / f"cold_build_{round_idx}"
        monkeypatch.setattr(fw, "BUILD", build_dir)
        compile_outputs.clear()
        barrier = threading.Barrier(4)
        results: list[object] = [None] * 4
        errors: list[BaseException] = []

        def worker(slot: int) -> None:
            try:
                barrier.wait(timeout=10.0)
                results[slot] = fw.build()
            except BaseException as exc:  # pragma: no cover - asserted empty below
                errors.append(exc)

        threads = [threading.Thread(target=worker, args=(i,)) for i in range(4)]
        for t in threads:
            t.start()
        for t in threads:
            t.join(timeout=60.0)
            assert not t.is_alive(), f"round {round_idx}: build() thread hung"

        assert errors == [], f"NEON-R54-1 round {round_idx} build() failures: {errors}"
        paths = set(results)
        assert len(paths) == 1, f"round {round_idx}: inconsistent build paths {paths}"
        out = next(iter(paths))
        assert out.exists()
        assert len(compile_outputs) == 1, f"NEON-R54-1: expected serialized compile (1), ran {len(compile_outputs)}"
        all_round_tmps.append(compile_outputs[0])
        assert list(out.parent.glob("*.tmp")) == [], f"leftover .tmp files: {list(out.parent.glob('*.tmp'))}"
        so = ctypes.CDLL(str(out))
        so.dog1_allowed.restype = ctypes.c_int
        so.dog1_allowed.argtypes = [ctypes.c_int, ctypes.POINTER(ctypes.c_float)]
        zero = (ctypes.c_float * 3)(0.0, 0.0, 0.0)
        assert bool(so.dog1_allowed(0, zero)) is True

    # Per-invocation unique temp names must differ across cold rounds even within one PID.
    assert len(set(all_round_tmps)) == 3, f"NEON-R54-1: non-unique temp output paths across rounds: {all_round_tmps}"

    # (2) 4 synchronized threads calling lib() against a cold cache + cleared cache:
    #     0 exceptions, identical CDLL object, 1 compile, valid ctypes call, 0 .tmp leftovers.
    try:
        build_dir = tmp_path / "cold_lib"
        monkeypatch.setattr(fw, "BUILD", build_dir)
        fw.lib.cache_clear()
        compile_outputs.clear()
        barrier = threading.Barrier(4)
        libs: list[object] = [None] * 4
        errors = []

        def lib_worker(slot: int) -> None:
            try:
                barrier.wait(timeout=10.0)
                libs[slot] = fw.lib()
            except BaseException as exc:  # pragma: no cover - asserted empty below
                errors.append(exc)

        threads = [threading.Thread(target=lib_worker, args=(i,)) for i in range(4)]
        for t in threads:
            t.start()
        for t in threads:
            t.join(timeout=60.0)
            assert not t.is_alive(), "lib() thread hung"

        assert errors == [], f"NEON-R54-1 cold lib() failures: {errors}"
        assert len({id(x) for x in libs}) == 1, "NEON-R54-1: concurrent cold lib() loaded multiple CDLL instances"
        assert len(compile_outputs) == 1, f"NEON-R54-1: cold lib() compiled {len(compile_outputs)} times"
        assert fw.allowed(0, [0.0, 0.0, 0.0]) is True
        assert list(build_dir.rglob("*.tmp")) == []
    finally:
        monkeypatch.setattr(fw, "_LIB_CACHE", orig_lib_cache)

    # (3) Unserialized 4-thread cold build() (simulating concurrent processes / bypassing _BUILD_LOCK):
    #     must succeed with 0 FileNotFoundError crashes and 0 .tmp leftovers solely via unique temp paths.
    build_dir = tmp_path / "cold_unserialized"
    monkeypatch.setattr(fw, "BUILD", build_dir)
    monkeypatch.setattr(fw, "_BUILD_LOCK", contextlib.nullcontext())
    compile_outputs.clear()
    barrier = threading.Barrier(4)
    results = [None] * 4
    errors = []

    def race_worker(slot: int) -> None:
        try:
            barrier.wait(timeout=10.0)
            results[slot] = fw.build()
        except BaseException as exc:  # pragma: no cover - asserted empty below
            errors.append(exc)

    threads = [threading.Thread(target=race_worker, args=(i,)) for i in range(4)]
    for t in threads:
        t.start()
    for t in threads:
        t.join(timeout=60.0)
        assert not t.is_alive(), "unserialized build() thread hung"

    assert errors == [], f"NEON-R54-1 unserialized build() race crashed: {errors}"
    assert len(set(results)) == 1 and results[0].exists()
    assert len(compile_outputs) == 4 and len(set(compile_outputs)) == 4, compile_outputs
    assert list(build_dir.rglob("*.tmp")) == []

    # (4) Failed compile cleans up its unique .tmp file.
    fail_dir = tmp_path / "cold_fail"
    fail_cxx = tmp_path / "fail_cxx.sh"
    fail_cxx.write_text(
        "#!/bin/sh\n"
        "if [ \"$1\" = \"--version\" ]; then echo 'dog1-fail-cxx 1.0'; exit 0; fi\n"
        "out=''\n"
        "while [ $# -gt 0 ]; do\n"
        "  if [ \"$1\" = \"-o\" ]; then out=\"$2\"; shift 2; continue; fi\n"
        "  shift\n"
        "done\n"
        "if [ -n \"$out\" ]; then printf 'partial' > \"$out\"; fi\n"
        "exit 1\n"
    )
    fail_cxx.chmod(fail_cxx.stat().st_mode | stat.S_IXUSR)
    monkeypatch.setattr(fw, "BUILD", fail_dir)
    monkeypatch.setenv("CXX", str(fail_cxx))
    fw._compiler_identity.cache_clear()
    with pytest.raises(subprocess.CalledProcessError):
        fw.build()
    assert list(fail_dir.rglob("*.tmp")) == [], "NEON-R54-1: failed build leaked .tmp file"
    fw._compiler_identity.cache_clear()
