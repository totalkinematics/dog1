"""Generate the dog1 MuJoCo model (MJCF) from cad/parameters.py (decisions D27).

Usage:
    uv run python -m sim.model --check        # compile, kinematics, mass and standing checks
    uv run python -m sim.model --write PATH   # write the MJCF for inspection (not committed)

Each leg: an ab/ad hinge along X carrying the carrier and both pitch motors;
two coaxial crank hinges (joints A and B) on the pitch axis; a passive hinge at
each crank tip for the distal links; a connect equality that closes the knee.
Position actuators limited to JOINT_TORQUE_MAX stand in for the XDrive position
loops. Only the feet and the torso hull collide (with the floor and with
obstacles; leg-to-leg contact is disabled: links use contype=0/conaffinity=0
and feet use contype=2/conaffinity=1). Per-leg part clashes, same-side FL/BL
leg clearance, and Stand/Trot contralateral L/R clearance are checked on the CAD
(cad/build_*.py); simultaneous inward contralateral adduction in Joint slider
mode is unguarded (docs/safety.md section 3).
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

from cad import parameters as P

LEGS = ("FL", "FR", "BL", "BR")
JOINTS = ("abad", "a", "b")
MM = 0.001


def leg_end(leg: str) -> str:
    return "front" if leg[0] == "F" else "rear"


def leg_side(leg: str) -> int:
    return 1 if leg[1] == "L" else -1


# --------------------------------------------------------------------------
# Planar 5-bar (pitch plane: u forward, w up, mm; clock from straight down,
# positive forward). Same construction as firmware/src/kinematics.cpp; used
# for the zero-pose geometry and the passive knee angles. check_fk() compares
# the assembled model with the firmware's forward kinematics.
# --------------------------------------------------------------------------
def _at(r: float, th: float) -> np.ndarray:
    return np.array([r * math.sin(th), -r * math.cos(th)])


def _clock(v: np.ndarray) -> float:
    return math.atan2(v[0], -v[1])


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def planar_pose(qa: float, qb: float):
    """Crank tips, knee and foot for crank angles relative to the zero pose (rad)."""
    c, d, m = P.LEG_UPPER_LINK_C, P.LEG_LOWER_LINK_D, P.FOOT_BALL_OFFSET_M
    h = math.radians(P.zero_pose_crank_half_angle_deg())
    ea, eb = _at(c, h + qa), _at(c, -h + qb)
    span = eb - ea
    dist = float(np.linalg.norm(span))
    if not 1e-6 < dist < 2 * d:
        raise ValueError("linkage cannot close")
    hh = math.sqrt(d * d - 0.25 * dist * dist)
    mid = 0.5 * (ea + eb)
    n = np.array([-span[1], span[0]]) / dist
    k1, k2 = mid + hh * n, mid - hh * n
    k = k1 if np.linalg.norm(k1) > np.linalg.norm(k2) else k2
    el = (k - eb) / d
    en = np.array([-el[1], el[0]])
    phi = math.radians(P.FOOT_ANGLE_PHI)
    f = k + m * math.cos(phi) * el + m * math.sin(phi) * en
    return ea, eb, k, f


def passive_angles(qa: float, qb: float) -> tuple[float, float]:
    """Distal link hinge angles (front, rear) that close the knee."""
    ea0, eb0, k0, _ = planar_pose(0.0, 0.0)
    ea, eb, k, _ = planar_pose(qa, qb)
    return (_wrap(_clock(k - ea) - _clock(k0 - ea0) - qa),
            _wrap(_clock(k - eb) - _clock(k0 - eb0) - qb))


# --------------------------------------------------------------------------
# Masses
# --------------------------------------------------------------------------
def masses() -> dict[str, float]:
    corner = P.MASS_CARRIER_STRUCTURE + 2 * P.MASS_MOTOR + 4 * P.MASS_LEG_LINK + P.MASS_FOOT
    # The 8.3 kg target assumed 0.20 kg motors; the D33 motors are lighter.
    total = (P.MASS_TOTAL_TARGET + P.MASS_SBC_PACKAGE - P.MASS_PI_ZERO_PACKAGE
             - 12 * (P.MASS_MOTOR_BASELINE - P.MASS_MOTOR))
    battery = P.MASS_BATTERY + P.MASS_BATTERY_ADAPTER
    ebox = P.MASS_EBOX_ELECTRONICS + P.MASS_SBC_PACKAGE
    hip = P.MASS_HIP_BLOCK + 2 * P.MASS_MOTOR
    core = total - 4 * corner - battery - ebox - 2 * hip
    if core <= 0:
        raise ValueError(f"mass inputs exceed the total ({core:.3f} kg left for the core)")
    return {"total": total, "corner": corner, "battery": battery, "ebox": ebox, "hip": hip, "core": core}


# --------------------------------------------------------------------------
# MJCF
# --------------------------------------------------------------------------
def _v(*xs: float) -> str:
    return " ".join(f"{float(x):.6g}" for x in xs)


def _p3(uw, y: float = 0.0) -> str:
    """Pitch-plane point (mm) plus a lateral offset (mm) as an MJCF vector in metres."""
    return _v(uw[0] * MM, y * MM, uw[1] * MM)


def _leg_xml(leg: str, ea0, eb0, k0, f0) -> str:
    end, side = leg_end(leg), leg_side(leg)
    sx = 1.0 if end == "front" else -1.0
    origin = _v(sx * P.BODY_LENGTH / 2 * MM, side * P.ABAD_AXIS_Y * MM, P.ABAD_AXIS_Z * MM)
    lp = side * P.LEG_HIP_OFFSET_E
    r_link = P.LINK_WIDTH / 2 * MM
    motors = []
    y0 = side * (P.PITCH_MOTOR_FACE_Y - P.MOTOR_HEIGHT - P.ABAD_AXIS_Y) * MM
    y1 = side * (P.PITCH_MOTOR_FACE_Y - P.ABAD_AXIS_Y) * MM
    for j in ("A", "B"):
        psi = math.radians(P.pitch_motor_clock_deg(end, j))
        u, w = P.CAPSTAN_CENTRE_DIST * math.sin(psi) * MM, -P.CAPSTAN_CENTRE_DIST * math.cos(psi) * MM
        motors.append(
            f'<geom name="{leg}_pitch_motor_{j.lower()}" type="cylinder" size="{P.MOTOR_DIA / 2 * MM:.6g}" '
            f'fromto="{_v(u, y0, w, u, y1, w)}" mass="{P.MASS_MOTOR:.6g}" material="motor"/>'
        )
    foot = _p3(f0 - eb0, side * (P.FOOT_ABAD_OFFSET - P.LEG_HIP_OFFSET_E))
    r_foot = P.FOOT_BALL_DIAMETER / 2 * MM
    return f"""
    <body name="{leg}_abad" pos="{origin}">
      <joint name="{leg}_abad" axis="{_v(side, 0, 0)}" class="actuated"/>
      <geom name="{leg}_carrier" type="box" pos="{_v(sx * 0.037, -side * 0.007, 0.016)}" size="0.05 0.03 0.06"
            mass="{P.MASS_CARRIER_STRUCTURE:.6g}" material="printed"/>
      {motors[0]}
      {motors[1]}
      <body name="{leg}_crank_a" pos="{_v(0, lp * MM, 0)}">
        <joint name="{leg}_a" axis="0 -1 0" class="actuated"/>
        <geom name="{leg}_crank_a" type="capsule" fromto="0 0 0 {_p3(ea0)}" size="{r_link:.6g}"
              mass="{P.MASS_LEG_LINK:.6g}" material="link"/>
        <body name="{leg}_distal_front" pos="{_p3(ea0)}">
          <joint name="{leg}_knee_front" axis="0 -1 0" class="passive"/>
          <geom name="{leg}_distal_front" type="capsule" fromto="0 0 0 {_p3(k0 - ea0)}" size="{r_link:.6g}"
                mass="{P.MASS_LEG_LINK:.6g}" material="link"/>
          <site name="{leg}_knee_f" pos="{_p3(k0 - ea0)}" size="0.004"/>
        </body>
      </body>
      <body name="{leg}_crank_b" pos="{_v(0, lp * MM, 0)}">
        <joint name="{leg}_b" axis="0 -1 0" class="actuated"/>
        <geom name="{leg}_crank_b" type="capsule" fromto="0 0 0 {_p3(eb0)}" size="{r_link:.6g}"
              mass="{P.MASS_LEG_LINK:.6g}" material="link"/>
        <body name="{leg}_distal_rear" pos="{_p3(eb0)}">
          <joint name="{leg}_knee_rear" axis="0 -1 0" class="passive"/>
          <geom name="{leg}_distal_rear" type="capsule" fromto="0 0 0 {_p3(k0 - eb0)}" size="{r_link:.6g}"
                mass="{P.MASS_LEG_LINK:.6g}" material="link"/>
          <geom name="{leg}_foot_arm" type="capsule" fromto="{_p3(k0 - eb0)} {_p3(f0 - eb0)}" size="{r_link:.6g}"
                mass="0" material="link"/>
          <site name="{leg}_knee_r" pos="{_p3(k0 - eb0)}" size="0.004"/>
          <geom name="{leg}_foot" class="foot" type="sphere" size="{r_foot:.6g}" pos="{foot}" mass="{P.MASS_FOOT:.6g}"/>
          <site name="{leg}_foot" type="sphere" size="{r_foot + 0.002:.6g}" pos="{foot}"/>
        </body>
      </body>
    </body>"""


def mjcf() -> str:
    ms = masses()
    ea0, eb0, k0, f0 = planar_pose(0.0, 0.0)
    hz = P.BODY_HEIGHT / 2
    diag = math.hypot(P.CAM_IMAGE_W, P.CAM_IMAGE_H)
    fovy = 2 * math.degrees(math.atan(math.tan(math.radians(P.CAM_FOV_DIAG_DEG / 2)) * P.CAM_IMAGE_H / diag))
    cp = math.radians(P.CAM_PITCH_DEG)
    tp = math.radians(P.TOF_PITCH_DEG)
    batt_hx = P.BATTERY_ENVELOPE_X / 2 + P.BATTERY_FIT_CLEAR + P.CRADLE_WALL
    batt_hy = P.BATTERY_ENVELOPE_Y / 2 + P.BATTERY_FIT_CLEAR + P.CRADLE_WALL
    batt_hz = (P.CRADLE_Z_TOP - P.CRADLE_Z_BOTTOM) / 2
    left, right = P.abad_drive(1), P.abad_drive(-1)
    hip_x0, hip_x1 = P.ABAD_BOSS_X0, max(left["motor_face_x"], right["motor_face_x"])
    # Spans from the aft saddle/boss face (ABAD_BOSS_X0 = 114 mm, NEON-R5-5) to the foremost motor plate;
    # top at the spine top so the hull never blocks the front camera (D30).
    hip_z0, hip_z1 = left["motor_z"] - P.MOTOR_DIA / 2, P.HIP_SPINE_Z1
    hip_hy = P.ABAD_AXIS_Y + P.ABAD_BOSS_R
    hips_list = [
        f'    <geom name="hip_{tag}" class="hull" type="box" '
        f'pos="{_v(s * (hip_x0 + hip_x1) / 2 * MM, 0, (hip_z0 + hip_z1) / 2 * MM)}" '
        f'size="{_v((hip_x1 - hip_x0) / 2 * MM, hip_hy * MM, (hip_z1 - hip_z0) / 2 * MM)}" '
        f'mass="{ms["hip"]:.6g}" material="printed"/>'
        for tag, s in (("front", 1.0), ("rear", -1.0))
    ]
    # Include the protruding ab/ad motor body beyond motor_face_x (right motor extends 30.7 mm outward at
    # z = motor_z +/- MOTOR_DIA/2, well below the ToF lower ROI ray; Audit 2026-12-07, DOG1-FIRMWARE-PI-SIM-APP-11).
    for d in (left, right):
        end_x = d["motor_face_x"] + d["facing"] * P.MOTOR_HEIGHT
        if end_x > hip_x1:
            mx0, mx1 = hip_x1, end_x
            mr = P.MOTOR_DIA / 2
            for tag, s in (("front", 1.0), ("rear", -1.0)):
                hips_list.append(
                    f'    <geom name="hip_motor_{tag}" class="hull" type="box" '
                    f'pos="{_v(s * (mx0 + mx1) / 2 * MM, d["motor_y"] * MM, d["motor_z"] * MM)}" '
                    f'size="{_v((mx1 - mx0) / 2 * MM, mr * MM, mr * MM)}" mass="0" material="motor"/>'
                )
    hips = "\n".join(hips_list)
    legs = "".join(_leg_xml(leg, ea0, eb0, k0, f0) for leg in LEGS)
    connects = "\n".join(
        f'    <connect name="{leg}_knee" body1="{leg}_distal_front" body2="{leg}_distal_rear" '
        f'anchor="{_p3(k0 - ea0)}" solref="0.004 1"/>'
        for leg in LEGS
    )
    # No joint range or actuator ctrlrange hard stops (dog1 has no physical hard stops, D43):
    # the firmware joint guard and D44 arm-pose check are the only limits, keeping forcerange (OPUS-R4-7).
    acts = []
    for leg in LEGS:
        for j in JOINTS:
            acts.append(
                f'    <position name="{leg}_{j}" joint="{leg}_{j}" kp="{P.SIM_JOINT_KP:.6g}" kv="{P.SIM_JOINT_KV:.6g}" '
                f'forcerange="{_v(-P.JOINT_TORQUE_MAX, P.JOINT_TORQUE_MAX)}"/>'
            )
    touches = "\n".join(f'    <touch name="{leg}_touch" site="{leg}_foot"/>' for leg in LEGS)
    mu = P.SIM_FOOT_FRICTION
    return f"""<mujoco model="dog1">
  <!-- Generated by sim/model.py from cad/parameters.py. Do not edit. -->
  <compiler angle="radian" autolimits="true"/>
  <option timestep="{P.SIM_TIMESTEP:.6g}" integrator="implicitfast"/>
  <visual>
    <global offwidth="{P.CAM_IMAGE_W}" offheight="{P.CAM_IMAGE_H}"/>
    <quality shadowsize="2048"/>
  </visual>
  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.6 0.75 0.9" rgb2="0.2 0.25 0.3" width="256" height="256"/>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.55 0.55 0.5" rgb2="0.38 0.38 0.36" width="512" height="512"/>
    <material name="grid" texture="grid" texrepeat="4 4" texuniform="true"/>
    <material name="printed" rgba="0.85 0.45 0.15 1"/>
    <material name="link" rgba="0.2 0.2 0.22 1"/>
    <material name="motor" rgba="0.6 0.6 0.65 1"/>
    <material name="electronics" rgba="0.15 0.35 0.2 1"/>
  </asset>
  <default>
    <geom contype="0" conaffinity="0"/>
    <joint damping="0.01"/>
    <site group="4" rgba="1 0 0 0.5"/>
    <default class="actuated"><joint armature="{P.SIM_JOINT_ARMATURE:.6g}"/></default>
    <default class="passive"><joint damping="0.002"/></default>
    <default class="foot"><geom contype="2" conaffinity="1" friction="{mu:.6g} 0.01 0.0005" solref="0.008 1" rgba="0.95 0.85 0.1 1"/></default>
    <default class="hull"><geom contype="2" conaffinity="1"/></default>
  </default>
  <worldbody>
    <light name="sun" pos="0 0 4" dir="0.3 0.2 -1" directional="true"/>
    <geom name="floor" type="plane" size="0 0 0.05" material="grid" contype="1" conaffinity="1"/>
    <body name="torso" pos="{_v(0, 0, P.STANDING_HEIGHT_NOM * MM)}">
      <freejoint name="root"/>
      <light name="track" mode="trackcom" pos="0 0 2" dir="0 0 -1"/>
      <geom name="core" class="hull" type="box" size="{_v(P.CHASSIS_CORE_LENGTH / 2 * MM, P.CHASSIS_CORE_WIDTH / 2 * MM, hz * MM)}"
            mass="{ms['core']:.6g}" material="printed"/>
      <geom name="ebox" class="hull" type="box" pos="{_v(0, 0, (hz + P.EBOX_HEIGHT / 2) * MM)}"
            size="{_v(P.EBOX_LENGTH / 2 * MM, P.EBOX_WIDTH / 2 * MM, P.EBOX_HEIGHT / 2 * MM)}" mass="{ms['ebox']:.6g}" material="electronics"/>
      <geom name="battery" class="hull" type="box" pos="{_v(0, 0, (P.CRADLE_Z_BOTTOM + P.CRADLE_Z_TOP) / 2 * MM)}"
            size="{_v(batt_hx * MM, batt_hy * MM, batt_hz * MM)}" mass="{ms['battery']:.6g}" material="printed"/>
{hips}
      <site name="imu" pos="{_v(P.IMU_MOUNT_X * MM, P.IMU_MOUNT_Y * MM, P.IMU_MOUNT_Z * MM)}" size="0.005"/>
      <site name="tof" pos="{_v(P.TOF_MOUNT_X * MM, P.TOF_MOUNT_Y * MM, P.TOF_MOUNT_Z * MM)}" zaxis="{_v(math.cos(tp), 0, math.sin(tp))}" size="0.005"/>
      <camera name="front" pos="{_v(P.CAM_MOUNT_X * MM, P.CAM_MOUNT_Y * MM, P.CAM_MOUNT_Z * MM)}"
              xyaxes="{_v(0, -1, 0, -math.sin(cp), 0, math.cos(cp))}" fovy="{fovy:.6g}"/>{legs}
    </body>
  </worldbody>
  <equality>
{connects}
  </equality>
  <actuator>
{chr(10).join(acts)}
  </actuator>
  <sensor>
    <framequat name="imu_quat" objtype="site" objname="imu"/>
    <gyro name="imu_gyro" site="imu"/>
    <accelerometer name="imu_acc" site="imu"/>
    <rangefinder name="tof" site="tof"/>
{touches}
  </sensor>
</mujoco>
"""


def load() -> mujoco.MjModel:
    return mujoco.MjModel.from_xml_string(mjcf())


# --------------------------------------------------------------------------
# State helpers
# --------------------------------------------------------------------------
def set_leg(model: mujoco.MjModel, data: mujoco.MjData, leg: str, q) -> None:
    """Set a leg's actuated joints (abad, a, b; rad) and the passive knee hinges that close it."""
    qdf, qdr = passive_angles(float(q[1]), float(q[2]))
    for name, val in (("abad", q[0]), ("a", q[1]), ("b", q[2]), ("knee_front", qdf), ("knee_rear", qdr)):
        data.qpos[model.joint(f"{leg}_{name}").qposadr[0]] = float(val)


def ctrl_index(model: mujoco.MjModel, leg: str, joint: str) -> int:
    return int(model.actuator(f"{leg}_{joint}").id)


def stand_joints() -> dict[str, np.ndarray]:
    """Joint angles of the firmware's neutral stance (D19), from the firmware's IK."""
    from sim import firmware_lib as fw

    out = {}
    for i, leg in enumerate(LEGS):
        q = fw.ik(i, fw.neutral(i))
        if q is None or not fw.allowed(i, q):
            raise RuntimeError(f"{leg}: neutral foot not reachable inside the limits")
        out[leg] = q
    return out


def reset_stand(model: mujoco.MjModel, data: mujoco.MjData) -> None:
    """Torso level at the nominal height, legs in the neutral stance, actuators holding it."""
    mujoco.mj_resetData(model, data)
    data.qpos[0:3] = (0.0, 0.0, P.STANDING_HEIGHT_NOM * MM)
    data.qpos[3:7] = (1.0, 0.0, 0.0, 0.0)
    for leg, q in stand_joints().items():
        set_leg(model, data, leg, q)
        for j, val in zip(JOINTS, q):
            data.ctrl[ctrl_index(model, leg, j)] = val
    mujoco.mj_forward(model, data)


def roll_pitch(quat) -> tuple[float, float]:
    """Roll and pitch (rad) of a w, x, y, z quaternion."""
    w, x, y, z = (float(v) for v in quat)
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    return roll, pitch


def knee_residual(model: mujoco.MjModel, data: mujoco.MjData) -> float:
    """Largest knee gap over the four legs (m)."""
    return max(float(np.linalg.norm(data.site(f"{leg}_knee_f").xpos - data.site(f"{leg}_knee_r").xpos))
               for leg in LEGS)


# --------------------------------------------------------------------------
# Checks
# --------------------------------------------------------------------------
def check_fk(samples_per_leg: int = 300, seed: int = 0) -> tuple[float, float]:
    """Max foot error vs the firmware FK (mm) and max knee gap (mm) over random allowed poses."""
    from sim import firmware_lib as fw

    model = load()
    data = mujoco.MjData(model)
    rng = np.random.default_rng(seed)
    lo = np.radians([-P.ABAD_RANGE_DEG, -P.JOINT_A_RANGE_DEG, -P.JOINT_B_RANGE_DEG])
    worst_foot = worst_knee = 0.0
    for i, leg in enumerate(LEGS):
        done = 0
        while done < samples_per_leg:
            q = rng.uniform(lo, -lo)
            if not fw.allowed(i, q):
                continue
            data.qpos[:] = model.qpos0
            data.qpos[0:3] = 0.0
            set_leg(model, data, leg, q)
            mujoco.mj_kinematics(model, data)
            ref = fw.fk(i, q)
            worst_foot = max(worst_foot, float(np.abs(data.site(f"{leg}_foot").xpos / MM - ref).max()))
            worst_knee = max(worst_knee, knee_residual(model, data) / MM)
            done += 1
    return worst_foot, worst_knee


def check_stand(seconds: float = 2.0) -> dict[str, float]:
    model = load()
    data = mujoco.MjData(model)
    reset_stand(model, data)
    x0 = data.qpos[0:2].copy()
    worst_knee = 0.0
    for i in range(int(round(seconds / model.opt.timestep))):
        mujoco.mj_step(model, data)
        if i % 10 == 0:
            worst_knee = max(worst_knee, knee_residual(model, data))
    roll, pitch = roll_pitch(data.qpos[3:7])
    return {
        "height_mm": float(data.qpos[2]) / MM,
        "roll_deg": math.degrees(roll),
        "pitch_deg": math.degrees(pitch),
        "drift_mm": float(np.linalg.norm(data.qpos[0:2] - x0)) / MM,
        "knee_gap_mm": worst_knee / MM,
        "torque_max_nm": float(np.abs(data.actuator_force).max()),
        "feet_down": float(sum(data.sensor(f"{leg}_touch").data[0] > 0 for leg in LEGS)),
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check", action="store_true", help="run the model checks")
    ap.add_argument("--write", type=Path, help="write the MJCF to this path")
    args = ap.parse_args(argv)
    if args.write:
        args.write.write_text(mjcf())
        print(f"wrote {args.write}")
    if not args.check:
        return 0
    failures = []
    model = load()
    ms = masses()
    total = float(model.body_mass.sum())
    print(f"model: {model.nbody - 1} bodies, {model.njnt} joints, {model.nu} actuators, {model.neq} knee constraints, "
          f"mass {total:.3f} kg (target {ms['total']:.3f}; torso {ms['core'] + ms['battery'] + ms['ebox'] + 2 * ms['hip']:.3f}, "
          f"each corner {ms['corner']:.3f})")
    if model.nu != 12:
        failures.append(f"{model.nu} actuators, expected 12")
    if abs(total - ms["total"]) > 1e-6:
        failures.append("model mass differs from the target")
    foot_err, knee_gap = check_fk()
    print(f"kinematics: foot vs firmware FK max error {foot_err:.4f} mm, knee gap {knee_gap:.4f} mm (1200 allowed poses)")
    if foot_err > 0.1 or knee_gap > 0.01:
        failures.append("model kinematics differ from the firmware")
    s = check_stand()
    print("standing 2 s: " + ", ".join(f"{k} {v:.3f}" for k, v in s.items()))
    nominal = P.STANDING_HEIGHT_NOM
    if abs(s["height_mm"] - nominal) > 15.0:
        failures.append(f"torso height {s['height_mm']:.1f} mm, expected {nominal:.0f} +/- 15")
    if max(abs(s["roll_deg"]), abs(s["pitch_deg"])) > 2.0:
        failures.append("torso tilted more than 2 deg")
    if s["drift_mm"] > 10.0:
        failures.append("torso drifted more than 10 mm")
    if s["feet_down"] < 4:
        failures.append("not all four feet in contact")
    if s["torque_max_nm"] > 0.8 * P.JOINT_TORQUE_MAX:
        failures.append("standing torque above 80% of the joint limit")
    if s["knee_gap_mm"] > 1.0:
        failures.append("knee constraint opened more than 1 mm")
    if failures:
        print("FAILED:")
        for f in failures:
            print("  " + f)
        return 1
    print("OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
