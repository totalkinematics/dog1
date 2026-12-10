#!/usr/bin/env python3
"""dog1 walking run: the firmware's control loop on the MuJoCo model (decisions D26-D28).

Usage:
    uv run python sim/dog1_sim.py --headless [--steps N] [--vx MM_S] [--json PATH]

Every 1 ms step: IMU -> CoM shift and range sensor -> obstacle stop (firmware
sensing code), firmware trot gait -> firmware IK -> firmware joint guard ->
position actuators. A heading hold on the yaw command stands in for the
operator steering. Exits non-zero unless the run meets spec acceptance
check 6: forward distance >= 5.0 m at >= 0.4 m/s average, pitch and roll
within +/-10 deg, torso clearance > 150 mm, no fall.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from cad import parameters as P  # noqa: E402
from sim import firmware_lib as fw  # noqa: E402
from sim import model as M  # noqa: E402

MM = 0.001
HULL = ("core", "ebox", "battery", "hip_front", "hip_rear", "hip_motor_front", "hip_motor_rear")
DEFAULT_STEPS = 15000
DEFAULT_VX = 500.0
HEADING_GAIN = 1.0
SETTLE_S = 0.5
CRITERIA = {"distance_mm": 5000.0, "speed_mm_s": 400.0, "tilt_deg": 10.0, "clearance_mm": 150.0}


def yaw_of(quat) -> float:
    w, x, y, z = (float(v) for v in quat)
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


class Controller:
    """The Teensy control loop on the simulated robot."""

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        self.model, self.data = model, data
        self.dt = float(model.opt.timestep)
        self.dt_ms = int(round(self.dt * 1000))
        if self.dt_ms <= 0 or abs(self.dt * 1000.0 - self.dt_ms) > 1e-6:
            raise ValueError(f"simulator timestep must be a positive whole millisecond, got {self.dt} s")
        self.gait = fw.Gait()
        self.balance = fw.Balance()
        self.obstacle = fw.ObstacleStop()
        self.targets = {leg: q.copy() for leg, q in M.stand_joints().items()}
        self.ctrl = {leg: [M.ctrl_index(model, leg, j) for j in M.JOINTS] for leg in M.LEGS}
        self.t_ms = 0
        self.next_tof_ms = 0
        self.range_mm = 0.0
        self.rejected = 0
        self.roll = float("nan")
        self.pitch_up = float("nan")

    def sense(self) -> None:
        self.roll, pitch = M.roll_pitch(self.data.sensor("imu_quat").data)
        self.pitch_up = -pitch  # rotation about +y lowers the nose; the firmware wants nose-up positive
        if self.t_ms >= self.next_tof_ms:
            self.next_tof_ms = self.t_ms + int(P.TOF_PERIOD_MS)
            r = float(self.data.sensor("tof").data[0])
            range_mm = r / MM
            # Cap at TOF_RANGE_MAX_MM (ST DS12385 Table 4 100 ms / 16x16 / 88% white datasheet
            # nominal ceiling; single-ray sim does not model 33 ms / 8x8 ROI signal loss on dark
            # floors or in bright ambient — update from docs/calibration.md section 6 bench check).
            valid = math.isfinite(r) and r >= 0.0 and range_mm <= P.TOF_RANGE_MAX_MM
            self.range_mm = range_mm if valid else 0.0
            self.obstacle.on_reading(self.t_ms, valid, self.range_mm, self.pitch_up)

    def obstacle_blocked(self) -> bool:
        return self.obstacle.blocked(self.t_ms)

    def step(self, vx: float = 0.0, vy: float = 0.0, wz: float = 0.0, trot: bool = False, joints=None,
             settling: bool = False) -> bool:
        """One control tick and physics step. joints: optional {leg: 3 targets} (joint mode).
        settling: slew at ARM_SPEED_MAX_RAD_S toward neutral/joints (D44). Returns True when all targets reached."""
        self.sense()
        shift = self.balance.update(self.dt, True, self.roll, self.pitch_up)
        if joints is None and settling:
            feet = np.array([fw.neutral(i) for i in range(len(M.LEGS))])
        elif joints is None:
            vx = self.obstacle.gate_forward_speed(vx, self.t_ms)
            feet = self.gait.step(self.dt, vx, vy, wz, trot, shift)
        else:
            feet = None
        cur = np.array([self.targets[leg] for leg in M.LEGS], dtype=float)
        req = np.zeros((len(M.LEGS), 3), dtype=float)
        have = []
        for i, leg in enumerate(M.LEGS):
            r = fw.ik(i, feet[i]) if joints is None else np.asarray(joints[leg], dtype=float)
            if r is None:
                have.append(False)
            else:
                req[i] = r
                have.append(True)
        nxt, reached, rej = fw.step_targets(cur, req, have, self.dt, settling=settling)
        self.rejected += rej
        for i, leg in enumerate(M.LEGS):
            self.targets[leg] = nxt[i]
            for idx, v in zip(self.ctrl[leg], self.targets[leg]):
                self.data.ctrl[idx] = v
        mujoco.mj_step(self.model, self.data)
        self.t_ms += self.dt_ms
        return reached

    def hold(self) -> None:
        """One tick holding the current targets (Idle, Holding and Fault in the simulator, D31)."""
        self.sense()
        self.balance.update(self.dt, True, self.roll, self.pitch_up)
        for leg in M.LEGS:
            for idx, v in zip(self.ctrl[leg], self.targets[leg]):
                self.data.ctrl[idx] = v
        mujoco.mj_step(self.model, self.data)
        self.t_ms += self.dt_ms


def hull_clearance_mm(model: mujoco.MjModel, data: mujoco.MjData, ids) -> float:
    """Height of the lowest point of any torso hull box above the floor (mm)."""
    low = math.inf
    for g in ids:
        rot = data.geom_xmat[g].reshape(3, 3)
        low = min(low, float(data.geom_xpos[g][2] - np.abs(rot[2]) @ model.geom_size[g]))
    return low / MM


def hull_on_floor(data: mujoco.MjData, ids, floor: int) -> bool:
    for i in range(data.ncon):
        c = data.contact[i]
        if (c.geom1 == floor and c.geom2 in ids) or (c.geom2 == floor and c.geom1 in ids):
            return True
    return False


def torso_fell(roll: float, pitch: float, torso_z_m: float) -> bool:
    """Fall predicate aligned with firmware D45: 3D inclination past TILT_FAULT_DEG (45 deg)
    via the shared C++ bodyTiltRad helper, or torso dropped below 150 mm (OPUS-R17-1)."""
    tilt3d_rad = fw.body_tilt_rad(True, roll, -pitch)
    return (not math.isfinite(tilt3d_rad)) or math.degrees(tilt3d_rad) > P.TILT_FAULT_DEG or torso_z_m < 0.15


def run(steps: int = DEFAULT_STEPS, vx: float = DEFAULT_VX, headless: bool = True) -> dict:
    model = M.load()
    data = mujoco.MjData(model)
    M.reset_stand(model, data)
    ctl = Controller(model, data)
    hull = {model.geom(n).id for n in HULL}
    floor = model.geom("floor").id
    viewer = None
    if not headless:
        # Bound under its own name: `import mujoco.viewer` here would make `mujoco`
        # a local of run() and break every earlier use. macOS needs mjpython.
        import mujoco.viewer as mj_viewer

        viewer = mj_viewer.launch_passive(model, data)
    for _ in range(int(round(SETTLE_S / ctl.dt))):
        ctl.step()
    x0 = data.qpos[0:2].copy()
    yaw0 = yaw_of(data.qpos[3:7])
    heading = np.array([math.cos(yaw0), math.sin(yaw0)])
    max_tilt, max_tilt3d, min_clear, min_core, fell, done = 0.0, 0.0, math.inf, math.inf, None, 0
    wall0 = time.monotonic()
    for k in range(steps):
        wz = -HEADING_GAIN * wrap(yaw_of(data.qpos[3:7]) - yaw0)
        ctl.step(vx, 0.0, wz, True)
        done = k + 1
        roll, pitch = M.roll_pitch(data.qpos[3:7])
        tilt_axis_deg = math.degrees(max(abs(roll), abs(pitch)))
        tilt3d_deg = math.degrees(fw.body_tilt_rad(True, roll, -pitch))
        max_tilt = max(max_tilt, tilt_axis_deg)
        if math.isfinite(tilt3d_deg):
            max_tilt3d = max(max_tilt3d, tilt3d_deg)
        if k % 10 == 0:
            min_clear = min(min_clear, hull_clearance_mm(model, data, hull))
            min_core = min(min_core, hull_clearance_mm(model, data, [model.geom("core").id]))
            if hull_on_floor(data, hull, floor):
                fell = f"torso hull touched the floor at t = {done * ctl.dt:.2f} s"
        if torso_fell(roll, pitch, float(data.qpos[2])):
            fell = f"torso tipped or dropped at t = {done * ctl.dt:.2f} s"
        if viewer is not None:
            if not viewer.is_running():
                break
            if k % 10 == 0:
                viewer.sync()
                lag = done * ctl.dt - (time.monotonic() - wall0)
                if lag > 0:
                    time.sleep(lag)
        if fell:
            break
    if viewer is not None:
        viewer.close()
    walk_s = done * ctl.dt
    disp = data.qpos[0:2] - x0
    dist = float(heading @ disp) / MM
    return {
        "steps": done,
        "timestep_s": ctl.dt,
        "walk_time_s": walk_s,
        "command_vx_mm_s": vx,
        "distance_mm": dist,
        "lateral_mm": float(np.array([-heading[1], heading[0]]) @ disp) / MM,
        "speed_mm_s": dist / walk_s if walk_s > 0 else 0.0,
        "max_tilt_deg": max_tilt,
        "max_tilt3d_deg": max_tilt3d,
        "min_clearance_mm": min_clear,
        "min_core_floor_clearance_mm": min_core,
        "final_yaw_deg": math.degrees(wrap(yaw_of(data.qpos[3:7]) - yaw0)),
        "rejected_targets": ctl.rejected,
        "fell": fell,
        "wall_time_s": time.monotonic() - wall0,
    }


def evaluate(r: dict) -> dict[str, bool]:
    return {
        f"forward distance >= {CRITERIA['distance_mm'] / 1000:.1f} m": r["distance_mm"] >= CRITERIA["distance_mm"],
        f"average speed >= {CRITERIA['speed_mm_s'] / 1000:.1f} m/s": r["speed_mm_s"] >= CRITERIA["speed_mm_s"],
        f"pitch and roll within +/-{CRITERIA['tilt_deg']:.0f} deg": r["max_tilt_deg"] <= CRITERIA["tilt_deg"],
        f"torso clearance > {CRITERIA['clearance_mm']:.0f} mm": r["min_clearance_mm"] > CRITERIA["clearance_mm"],
        "did not fall": r["fell"] is None,
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--steps", type=int, default=DEFAULT_STEPS, help="1 ms physics steps of walking")
    ap.add_argument("--vx", type=float, default=DEFAULT_VX, help="forward speed command (mm/s)")
    ap.add_argument("--headless", action="store_true", help="no viewer")
    ap.add_argument("--json", type=Path, help="write the results here")
    args = ap.parse_args(argv)
    r = run(args.steps, args.vx, args.headless)
    checks = evaluate(r)
    r["checks"] = checks
    for k, v in r.items():
        if k != "checks":
            print(f"{k}: {v:.3f}" if isinstance(v, float) else f"{k}: {v}")
    for name, ok in checks.items():
        print(f"check {name}: {'pass' if ok else 'FAIL'}")
    if args.json:
        args.json.write_text(json.dumps(r, indent=2))
    ok = all(checks.values())
    print("OK" if ok else "FAILED")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
