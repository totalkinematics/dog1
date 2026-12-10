#!/usr/bin/env python3
"""dog1 simulator server: the simulated robot behind the Pi 4's WebSocket API (decisions D31).

Usage:
    uv run python sim/sim_server.py [--host 127.0.0.1] [--port 8765] [--fps 30] [--obstacle MM]

The app connects to ws://HOST:PORT/video and /control exactly as it does to the
robot. Those endpoints are the Pi's own Bridge (firmware/pi/dog1_pi/server.py).
Where the Teensy would be, the simulated robot sits on the other end of a
socket pair that carries the D23 link bytes. It runs the firmware's supervisor
(command watchdog, enable edge), gait, IK, joint guard and sensing (D26) on the
MuJoCo model (D27) in real time, and renders the front camera (D30).
--obstacle puts a 300 mm tall box that many mm ahead of the start position.
"""

from __future__ import annotations

import argparse
import asyncio
import logging
import math
import signal
import socket
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
for _p in (ROOT, ROOT / "firmware" / "pi"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from cad import parameters as P  # noqa: E402
from dog1_pi.camera import LatestFrame  # noqa: E402
from dog1_pi.link import (  # noqa: E402
    ACK_CMD_VALID, ACK_SYNC_VALID, EXT_BATTERY_KNOWN, FLAG_CLEAR_FAULT, FLAG_ENABLE, FLAG_RESUME,
    STATUS_CONTACT_FL, STATUS_OBSTACLE_STOP, STATUS_SELF_TEST_OK,
    Command, GaitMode, SlipDecoder, Sync, Telemetry, to_mrad,
)
from dog1_pi.server import LOOPBACK_HOSTS, Bridge, start_server  # noqa: E402
from sim import firmware_lib as fw  # noqa: E402
from sim import model as M  # noqa: E402
from sim.dog1_sim import Controller  # noqa: E402
from sim.virtual_camera import CameraRenderer  # noqa: E402

log = logging.getLogger("dog1_sim_server")
MODE_IDLE, MODE_ACTIVE, MODE_HOLDING, MODE_FAULT = 0, 1, 2, 3
DEFAULT_PORT = 8765
DEFAULT_FPS = 30.0
MAX_LAG_S = 0.25
OBSTACLE_SIZE_MM = (100.0, 600.0, 300.0)
NODES = range(1, 13)


def body_tilt_rad(roll: float, pitch_up: float) -> float:
    """True 3D inclination from upright, via the compiled firmware helper (D26, D45, OPUS-R16-3)."""
    return fw.body_tilt_rad(True, roll, pitch_up)


def _validate_fps(fps: float) -> float:
    if isinstance(fps, bool) or not isinstance(fps, (int, float)):
        raise ValueError(f"fps must be a finite number >= 0, got {fps!r}")
    try:
        fps_f = float(fps)
    except OverflowError as exc:
        raise ValueError(f"fps must be a finite number >= 0, got {fps!r}") from exc
    if not math.isfinite(fps_f) or fps_f < 0.0 or (fps_f > 0.0 and not math.isfinite(1.0 / fps_f)):
        raise ValueError(f"fps must be a finite number >= 0 with finite frame period, got {fps!r}")
    return fps_f


def _validate_obstacle_mm(obstacle_mm: float | None) -> float | None:
    if obstacle_mm is None:
        return None
    if isinstance(obstacle_mm, bool) or not isinstance(obstacle_mm, (int, float)):
        raise ValueError(f"obstacle_mm must be a finite number, got {obstacle_mm!r}")
    try:
        val = float(obstacle_mm)
    except OverflowError as exc:
        raise ValueError(f"obstacle_mm must be a finite number, got {obstacle_mm!r}") from exc
    if not math.isfinite(val) or val <= 0.0:
        raise ValueError(f"obstacle_mm must be a finite number > 0, got {obstacle_mm!r}")
    return val


def _validate_host(host: str) -> str:
    if not isinstance(host, str) or host not in LOOPBACK_HOSTS:
        allowed = ", ".join(sorted(LOOPBACK_HOSTS))
        raise ValueError(f"simulator serves without a token and must bind to a loopback host ({allowed}), got {host!r}")
    return host


def model_xml(obstacle_mm: float | None = None) -> str:
    """The D27 model, optionally with a box whose near face is obstacle_mm ahead of the start."""
    obstacle_mm = _validate_obstacle_mm(obstacle_mm)
    xml = M.mjcf()
    if obstacle_mm is None:
        return xml
    hx, hy, hz = (s / 2000.0 for s in OBSTACLE_SIZE_MM)
    geom = (f'    <geom name="obstacle" type="box" pos="{obstacle_mm / 1000.0 + hx:.4f} 0 {hz:.4f}" '
            f'size="{hx:.4f} {hy:.4f} {hz:.4f}" rgba="0.8 0.2 0.2 1" contype="1" conaffinity="1"/>\n')
    marker = "  </worldbody>"
    if xml.count(marker) != 1:
        raise RuntimeError("unexpected MJCF layout")
    return xml.replace(marker, geom + marker)


class SimRobot(threading.Thread):
    """The simulated Teensy and robot. Physics, firmware logic and rendering all run
    on this thread (the GL context belongs to it)."""

    def __init__(self, link: socket.socket, publish, fps: float = DEFAULT_FPS, obstacle_mm: float | None = None,
                 on_error=None):
        super().__init__(name="dog1-sim", daemon=True)
        fps_f = _validate_fps(fps)
        obstacle_mm = _validate_obstacle_mm(obstacle_mm)
        self.link = link
        self.publish = publish
        self.on_error = on_error
        self.frame_period = 1.0 / fps_f if fps_f > 0.0 else None
        self.xml = model_xml(obstacle_mm)
        self.stop_event = threading.Event()
        self.ready = threading.Event()
        self.error: str | None = None
        self.cam: CameraRenderer | None = None
        self._lock = threading.Lock()
        self._torso = (0.0, 0.0, 0.0)
        self.stats = {"sim_time_s": 0.0, "frames": 0, "telemetry": 0, "commands": 0, "dropped_s": 0.0}

    def torso_mm(self) -> tuple[float, float, float]:
        with self._lock:
            return self._torso

    def run(self) -> None:
        try:
            self._setup()
            self.ready.set()
            self._loop()
        except Exception as e:  # reported to the server and the tests
            self.error = f"{type(e).__name__}: {e}"
            log.exception("simulation stopped")
        finally:
            self.ready.set()
            if self.error is not None:
                try:
                    self.link.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                if self.on_error is not None:
                    self.on_error(self.error)
            if self.cam is not None:
                self.cam.close()

    def _setup(self) -> None:
        self.model = mujoco.MjModel.from_xml_string(self.xml)
        self.data = mujoco.MjData(self.model)
        M.reset_stand(self.model, self.data)
        self.ctl = Controller(self.model, self.data)
        self.sup = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), int(P.DRIVER_FEEDBACK_TIMEOUT_MS))
        self.sup.limits(math.radians(P.TILT_FAULT_DEG), int(P.TILT_FAULT_MS), P.FOLLOW_ERROR_MAX_RAD,
                        int(P.FOLLOW_ERROR_MS), int(P.FOLLOW_ERROR_WINDOW_MS))
        self.cam = CameraRenderer(self.model) if self.frame_period is not None else None
        self.dec = SlipDecoder()
        self.cmd = Command()
        self.mode = MODE_IDLE
        self.settling = False
        self.last_gait = GaitMode.STAND
        self.qadr = [int(self.model.joint(f"{leg}_{j}").qposadr[0]) for leg in M.LEGS for j in M.JOINTS]
        self.dadr = [int(self.model.joint(f"{leg}_{j}").dofadr[0]) for leg in M.LEGS for j in M.JOINTS]
        self.touch = [int(self.model.sensor(f"{leg}_touch").adr[0]) for leg in M.LEGS]
        self.tel_period_ms = 1000 // int(P.TELEMETRY_RATE_HZ)
        self.next_tel_ms = 0
        self.seq = 0
        self.rx_cmd_seq = 0
        self.rx_cmd_valid = False
        self.applied_cmd_seq = 0
        self.applied_cmd_valid = False
        self.rx_sync_seq = 0
        self.rx_sync_valid = False
        self.applied_sync_seq = 0
        self.applied_sync_valid = False

    def _loop(self) -> None:
        t0 = time.monotonic()
        next_frame = 0.0
        while not self.stop_event.is_set():
            wall = time.monotonic() - t0
            behind = wall - self.ctl.t_ms * 0.001
            if behind > MAX_LAG_S:  # host too slow: drop time rather than run ever further behind
                skip = behind - MAX_LAG_S
                t0 += skip
                wall -= skip
                self.stats["dropped_s"] += skip
            while self.ctl.t_ms * 0.001 < wall:
                self._tick()
            if self.cam is not None and wall >= next_frame:
                self.publish(self.cam.jpeg(self.data))
                self.stats["frames"] += 1
                next_frame = max(next_frame + self.frame_period, wall)
            with self._lock:
                self._torso = tuple(float(v) * 1000.0 for v in self.data.qpos[0:3])
            self.stats["sim_time_s"] = self.ctl.t_ms * 0.001
            time.sleep(0.0005)

    def _read_link(self, now: int) -> None:
        try:
            chunk = self.link.recv(4096)
        except (BlockingIOError, InterruptedError):
            return
        except OSError:
            return
        for packet in self.dec.feed(chunk):
            c = Command.decode(packet)
            if c is not None:
                self.cmd = c
                self.rx_cmd_seq = c.seq
                self.rx_cmd_valid = True
                self.stats["commands"] += 1
                self.sup.command(now, bool(c.flags & FLAG_ENABLE), bool(c.flags & FLAG_RESUME))
                if c.flags & FLAG_CLEAR_FAULT:
                    self.sup.clear_fault(now)
                continue
            s = Sync.decode(packet)
            if s is not None:
                # Side-effect-free causal barrier: never touches Supervisor, cmd, or actuators (OPUS-R26-1).
                self.rx_sync_seq = s.seq
                self.rx_sync_valid = True

    def _capture_targets(self) -> None:
        """As the firmware's captureTargets(): hold measured joint angles on arming."""
        q = self.data.qpos[self.qadr]
        for i, leg in enumerate(M.LEGS):
            self.ctl.targets[leg] = np.array(q[3 * i:3 * i + 3], dtype=float)

    def _check_arm_pose(self) -> None:
        """As the firmware's checkArmPose() (D44): reject arming from poses outside armPoseAllowed."""
        q = self.data.qpos[self.qadr]
        for i in range(len(M.LEGS)):
            if not fw.arm_pose_allowed(i, q[3 * i:3 * i + 3]):
                self.sup.arm_pose(False, 1 + 3 * i)
                return
        self.sup.arm_pose(True, 0)

    def _tick(self) -> None:
        now = self.ctl.t_ms
        self._read_link(now)
        if now % 10 == 0:  # simulated drivers: always healthy, in closed loop while armed
            state = fw.AXIS_CLOSED_LOOP if self.mode in (MODE_ACTIVE, MODE_HOLDING) else fw.AXIS_IDLE
            for node in NODES:
                self.sup.heartbeat(node, now, 0, state)
                self.sup.encoder(node, now)
        self._check_arm_pose()
        self.ctl.sense()
        self._check_motion(now)
        mode = self.sup.update(now)
        if mode != self.mode:
            if mode == MODE_ACTIVE:
                if self.mode == MODE_IDLE:
                    self._capture_targets()
                self.settling = True  # from Idle or Holding: settle at ARM_SPEED_MAX_RAD_S (D44)
                self.ctl.gait.reset()  # as the firmware does on every entry to Active
            self.mode = mode
        if not self.sup.arm_pending():
            if self.rx_cmd_valid:
                self.applied_cmd_seq = self.rx_cmd_seq
                self.applied_cmd_valid = True
            if self.rx_sync_valid:
                self.applied_sync_seq = self.rx_sync_seq
                self.applied_sync_valid = True
        if mode == MODE_ACTIVE and self.sup.closed_loop_confirmed():  # as controlTick: nothing moves before (dog1-code-1 F2)
            c = self.cmd
            joint_mode = c.gait == GaitMode.JOINT
            if (self.last_gait == GaitMode.JOINT) != joint_mode:
                self.settling = True
                self.ctl.gait.reset()
            self.last_gait = c.gait
            if joint_mode:
                j = np.asarray(c.joint_mrad, dtype=float) / 1000.0
                reached = self.ctl.step(
                    joints={leg: j[3 * i:3 * i + 3] for i, leg in enumerate(M.LEGS)},
                    settling=self.settling,
                )
            else:
                reached = self.ctl.step(
                    float(c.vx_mm_s), float(c.vy_mm_s), c.wz_mrad_s / 1000.0,
                    c.gait == GaitMode.TROT, settling=self.settling,
                )
            if reached:
                self.settling = False
        else:
            self.ctl.hold()
        if now >= self.next_tel_ms:
            self.next_tel_ms = now + self.tel_period_ms
            self._send_telemetry()

    def _check_motion(self, now: int) -> None:
        """As the firmware's checkMotion (D45); joints are in CAN node order."""
        ctl = self.ctl
        err = np.zeros(len(self.qadr))
        if self.mode in (MODE_ACTIVE, MODE_HOLDING):
            targets = np.concatenate([ctl.targets[leg] for leg in M.LEGS])
            err = fw.follow_errors(targets, self.data.qpos[self.qadr], self.data.qvel[self.dadr])
        nan = np.isnan(err)
        i = int(np.argmax(nan)) if nan.any() else int(np.argmax(err))
        node = i + 1 if np.isnan(err[i]) or err[i] > 0 else 0  # nan > 0 is False: an unreadable joint names its node
        self.sup.motion(now, body_tilt_rad(ctl.roll, ctl.pitch_up), float(err[i]), node)

    def _send_telemetry(self) -> None:
        ctl, d = self.ctl, self.data
        status = STATUS_SELF_TEST_OK
        if ctl.obstacle_blocked():
            status |= STATUS_OBSTACLE_STOP
        for i, adr in enumerate(self.touch):
            if d.sensordata[adr] > 0:
                status |= STATUS_CONTACT_FL << i
        range_mm = (
            int(min(65535, max(0, round(ctl.range_mm))))
            if math.isfinite(ctl.range_mm) and ctl.range_mm > 0.0
            else 0
        )
        ack_flags = (
            (ACK_CMD_VALID if self.applied_cmd_valid else 0)
            | (ACK_SYNC_VALID if self.applied_sync_valid else 0)
        )
        t = Telemetry(self.seq, self.mode, self.sup.fault(), self.sup.fault_node(), int(self.cmd.gait), status,
                      to_mrad(ctl.roll), to_mrad(ctl.pitch_up),
                      range_mm,
                      tuple(to_mrad(float(d.qpos[a])) for a in self.qadr),
                      ack_flags,
                      self.applied_cmd_seq if self.applied_cmd_valid else 0,
                      self.applied_sync_seq if self.applied_sync_valid else 0,
                      EXT_BATTERY_KNOWN)
        self.seq = (self.seq + 1) & 0xFF
        try:
            self.link.send(t.encode())
            self.stats["telemetry"] += 1
        except OSError:  # bridge not reading yet or gone: drop this frame, as a UART would
            pass


class SimServer:
    """The simulated robot behind the Pi's WebSocket server, for the CLI, the app and the tests."""

    def __init__(self, host: str = "127.0.0.1", port: int = 0, fps: float = DEFAULT_FPS,
                 obstacle_mm: float | None = None) -> None:
        self.host = _validate_host(host)
        self.port = port
        self.fps = _validate_fps(fps)
        self.obstacle_mm = _validate_obstacle_mm(obstacle_mm)
        self.server = None
        self.robot: SimRobot | None = None
        self.bridge: Bridge | None = None
        self._socks: tuple[socket.socket, socket.socket] | None = None
        self.failed: asyncio.Future[str] | None = None

    async def start(self) -> int:
        loop = asyncio.get_running_loop()
        frames = LatestFrame(loop)
        self.failed = loop.create_future()
        failed_fut = self.failed

        def _on_sim_error(err: str) -> None:
            def _mark() -> None:
                if not failed_fut.done():
                    failed_fut.set_result(err)
            try:
                loop.call_soon_threadsafe(_mark)
            except RuntimeError:
                pass

        a, b = socket.socketpair()
        for s in (a, b):
            s.setblocking(False)
        self._socks = (a, b)
        try:
            self.robot = SimRobot(b, frames.publish, self.fps, self.obstacle_mm)
            self.robot.on_error = _on_sim_error
            self.robot.start()
            ready = await loop.run_in_executor(None, self.robot.ready.wait, 120)
            if self.robot.error:
                raise RuntimeError(f"simulation failed to start: {self.robot.error}")
            if not ready:
                raise TimeoutError("simulation failed to start: timed out waiting for MuJoCo setup")
            self.bridge = Bridge(
                frames, a.fileno(),
                {"robot": "dog1", "source": "sim", "video": self.fps > 0},
                owns_fd=False,
            )
            self.server = await start_server(self.bridge, self.host, self.port)
            self.port = self.server.sockets[0].getsockname()[1]
            return self.port
        except BaseException:
            await self.stop()
            raise

    async def stop(self) -> None:
        loop = asyncio.get_running_loop()
        if self.server is not None:
            self.server.close()
            await self.server.wait_closed()
            self.server = None
        if self.bridge is not None:
            self.bridge.detach(loop)
            self.bridge = None
        if self.robot is not None:
            self.robot.stop_event.set()
            await loop.run_in_executor(None, self.robot.join, 10)
            self.robot = None
        if self._socks is not None:
            for s in self._socks:
                s.close()
            self._socks = None


async def amain(args: argparse.Namespace) -> None:
    loop = asyncio.get_running_loop()
    stop_fut: asyncio.Future[None] = loop.create_future()

    def _request_stop() -> None:
        if not stop_fut.done():
            stop_fut.set_result(None)

    installed_signals: list[signal.Signals] = []
    for sig in (signal.SIGTERM, signal.SIGINT):
        try:
            loop.add_signal_handler(sig, _request_stop)
            installed_signals.append(sig)
        except (NotImplementedError, RuntimeError):
            pass
    srv = SimServer(args.host, args.port, args.fps, args.obstacle)
    try:
        port = await srv.start()
        log.info("simulated dog1 at ws://%s:%d/video and /control (%g fps)", args.host, port, args.fps)
        wait_tasks: set[asyncio.Future] = {stop_fut}
        if srv.failed is not None:
            wait_tasks.add(srv.failed)
        done, _ = await asyncio.wait(wait_tasks, return_when=asyncio.FIRST_COMPLETED)
        if srv.failed is not None and srv.failed in done:
            raise RuntimeError(f"simulation crashed: {srv.failed.result()}")
    finally:
        for sig in installed_signals:
            try:
                loop.remove_signal_handler(sig)
            except (NotImplementedError, RuntimeError):
                pass
        await srv.stop()


def parse(argv=None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--fps", type=float, default=DEFAULT_FPS, help="camera frames per second (0: none)")
    ap.add_argument("--obstacle", type=float, help="place a box this many mm ahead of the start")
    args = ap.parse_args(argv)
    try:
        args.host = _validate_host(args.host)
    except ValueError as exc:
        ap.error(f"--host: {exc}")
    try:
        args.fps = _validate_fps(args.fps)
    except ValueError as exc:
        ap.error(f"--fps: {exc}")
    try:
        args.obstacle = _validate_obstacle_mm(args.obstacle)
    except ValueError as exc:
        ap.error(f"--obstacle: {exc}")
    return args


def main(argv=None) -> int:
    args = parse(argv)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    try:
        asyncio.run(amain(args))
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
