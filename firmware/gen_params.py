"""Generate firmware/include/dog1_params.h from cad/parameters.py.

PlatformIO runs this as a pre-build script (platformio.ini extra_scripts), so
the firmware always uses the same geometry and limits as the CAD. It can also
run on its own:

    uv run python firmware/gen_params.py          # regenerate
    uv run python firmware/gen_params.py --check  # exit 1 if missing or stale

The header is written only when its content changes, and it is not committed.
"""

import math
import os
import secrets
import sys
import threading
from pathlib import Path

# ST UM2510 / Pololu VL53L1X hardware minimums: 20 ms in Short mode, 33 ms in Medium/Long mode,
# and inter-measurement period >= timing budget + 4 ms (Audit 2026-12-07, DOG1-FIRMWARE-PI-SIM-APP-3).
TOF_MIN_BUDGET_SHORT_US = 20000
TOF_MIN_BUDGET_LONG_US = 33000
TOF_INTERMEASUREMENT_GUARD_MS = 4
TOF_DISTANCE_MODES = {"short": 0, "medium": 1, "long": 2}


def tof_timing(budget_us: int, period_ms: int, mode: str = "short") -> tuple[int, int]:
    """Validate VL53L1X timing budget (us) and period (ms) against ST UM2510 hardware minimums.
    Never silently clamps: raises ValueError so cad/parameters.py, firmware, and sim stay aligned (OPUS-4)."""
    if not isinstance(mode, str) or mode not in TOF_DISTANCE_MODES:
        raise ValueError(f"unknown VL53L1X distance mode: {mode!r}")
    min_budget = TOF_MIN_BUDGET_SHORT_US if mode == "short" else TOF_MIN_BUDGET_LONG_US
    budget = int(budget_us)
    period = int(period_ms)
    if budget < min_budget:
        raise ValueError(
            f"TOF_TIMING_BUDGET_US={budget} < {min_budget} us minimum for VL53L1X {mode} mode (ST UM2510)"
        )
    min_period = (budget + 999) // 1000 + TOF_INTERMEASUREMENT_GUARD_MS
    if period < min_period:
        raise ValueError(
            f"TOF_PERIOD_MS={period} < {min_period} ms minimum (budget {budget} us + {TOF_INTERMEASUREMENT_GUARD_MS} ms guard)"
        )
    return budget, period


def tof_range_max_mm(value, mode_ceiling: float, mode: str) -> float:
    """Validate effective VL53L1X max valid range (mm) against the distance mode's datasheet ceiling (OPUS-R15-1)."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"TOF_RANGE_MAX_MM must be a finite number, got {value!r}")
    val = float(value)
    ceiling = float(mode_ceiling)
    if not math.isfinite(val) or val <= 0.0 or val > ceiling:
        raise ValueError(
            f"TOF_RANGE_MAX_MM={val!r} must be in (0, {ceiling}] mm for VL53L1X {mode} mode (D24)"
        )
    return val


def entries(P):
    """(name, value, comment) for every constant the firmware reads."""
    tof_mode = P.TOF_DISTANCE_MODE
    tof_budget_us, tof_period_ms = tof_timing(P.TOF_TIMING_BUDGET_US, P.TOF_PERIOD_MS, mode=tof_mode)
    tof_mode_code = TOF_DISTANCE_MODES[tof_mode]
    tof_range_max = tof_range_max_mm(P.TOF_RANGE_MAX_MM, P.TOF_MODE_RANGE_MAX_MM[tof_mode], tof_mode)
    return [
        ("LEG_UPPER_LINK_C", P.LEG_UPPER_LINK_C, "crank length c (mm)"),
        ("LEG_LOWER_LINK_D", P.LEG_LOWER_LINK_D, "distal link length d (mm)"),
        ("FOOT_BALL_OFFSET_M", P.FOOT_BALL_OFFSET_M, "knee pin to ball centre m (mm)"),
        ("FOOT_ANGLE_PHI_DEG", P.FOOT_ANGLE_PHI, "ball offset angle from the rear distal link (deg)"),
        ("FOOT_BALL_RADIUS", P.FOOT_BALL_DIAMETER / 2, "squash ball radius (mm)"),
        ("FOOT_ABAD_OFFSET", P.FOOT_ABAD_OFFSET, "ball centre outboard of the ab/ad axis (mm, D11)"),
        ("ZERO_HALF_DEG", P.zero_pose_crank_half_angle_deg(), "crank angle from straight down at the zero pose (deg)"),
        ("ABAD_RANGE_DEG", P.ABAD_RANGE_DEG, "+/- ab/ad (deg)"),
        ("JOINT_A_RANGE_DEG", P.JOINT_A_RANGE_DEG, "+/- joint A (deg)"),
        ("JOINT_B_RANGE_DEG", P.JOINT_B_RANGE_DEG, "+/- joint B (deg)"),
        ("JOINT_SPREAD_MIN_DEG", P.JOINT_SPREAD_MIN_DEG, "crank spread minimum (deg, D12)"),
        ("JOINT_SPREAD_MAX_DEG", P.JOINT_SPREAD_MAX_DEG, "crank spread maximum (deg, D12)"),
        ("LEG_DIRECTION_MAX_DEG", P.LEG_DIRECTION_MAX_DEG, "|mean crank angle| maximum (deg, D12)"),
        ("LEG_DIRECTION_TOWARD_CENTRE_MAX_DEG", P.LEG_DIRECTION_TOWARD_CENTRE_MAX_DEG,
         "toward-centre leg direction maximum (deg, D19)"),
        ("CAPSTAN_RATIO", P.CAPSTAN_RATIO, "motor turns per joint turn"),
        ("CAPSTAN_EFFICIENCY", P.CAPSTAN_EFFICIENCY, "rope drive efficiency (D33, D39)"),
        ("BODY_LENGTH", P.BODY_LENGTH, "hip-to-hip length (mm)"),
        ("ABAD_AXIS_Y", P.ABAD_AXIS_Y, "ab/ad axis |y| (mm, D9)"),
        ("ABAD_AXIS_Z", P.ABAD_AXIS_Z, "ab/ad and pitch axis z below the torso reference plane (mm)"),
        ("STANDING_HEIGHT_NOM", P.STANDING_HEIGHT_NOM, "ground to torso reference plane (mm)"),
        ("GAIT_FOOT_NEUTRAL_OFFSET_X", P.GAIT_FOOT_NEUTRAL_OFFSET_X, "foot neutral point away from the body centre (mm, D19)"),
        ("GAIT_STEP_HALF_MAX", P.GAIT_STEP_HALF_MAX, "+/- foot travel about the neutral point (mm, D19)"),
        ("TOF_MOUNT_X", P.TOF_MOUNT_X, "range sensor x (mm, D4)"),
        ("TOF_MOUNT_Z", P.TOF_MOUNT_Z, "range sensor z above the torso reference plane (mm, D4)"),
        ("TOF_PITCH_DEG", P.TOF_PITCH_DEG, "range sensor pitch (deg, D4)"),
        ("JOINT_SPEED_MAX_RAD_S", P.JOINT_SPEED_MAX_RAD_S, "joint target slew limit (rad/s, D22)"),
        ("ARM_SPEED_MAX_RAD_S", P.ARM_SPEED_MAX_RAD_S, "slew limit while settling after arming (rad/s, D44)"),
        ("ARM_POSE_SCALE", P.ARM_POSE_SCALE, "arm pose check: allowed set dilated by 1/scale (D44)"),
        ("TILT_FAULT_DEG", P.TILT_FAULT_DEG, "tilt fault threshold (deg, D45)"),
        ("TILT_FAULT_MS", P.TILT_FAULT_MS, "tilt fault hold time (ms, D45)"),
        ("FOLLOW_ERROR_MAX_RAD", P.FOLLOW_ERROR_MAX_RAD, "following-error fault threshold (rad, D45)"),
        ("FOLLOW_ERROR_MS", P.FOLLOW_ERROR_MS, "following-error fault: time past the limit in the window (ms, D45)"),
        ("FOLLOW_ERROR_WINDOW_MS", P.FOLLOW_ERROR_WINDOW_MS, "following-error fault window (ms, D45)"),
        ("FOLLOW_STALL_RAD_S", P.FOLLOW_STALL_RAD_S, "following error counts only below this joint speed (rad/s, D45)"),
        ("BATTERY_LOW_V", P.BATTERY_LOW_V, "battery-low telemetry threshold (V, D45)"),
        ("VBUS_POLL_RATE_HZ", P.VBUS_POLL_RATE_HZ, "Get_Vbus_Voltage request rate (Hz, D45)"),
        ("CONTROL_RATE_HZ", P.CONTROL_RATE_HZ, "control loop rate (Hz, D22)"),
        ("CAN_BAUD", P.CAN_BAUD, "CAN bit rate (D22)"),
        ("CAN_COMMAND_RATE_HZ", P.CAN_COMMAND_RATE_HZ, "Set_Input_Pos rate per driver (Hz, D22)"),
        ("ENCODER_FEEDBACK_RATE_HZ", P.ENCODER_FEEDBACK_RATE_HZ, "encoder estimate request rate per driver (Hz, D37)"),
        ("IQ_POLL_RATE_HZ", P.IQ_POLL_RATE_HZ, "Get_Iq request rate per driver (Hz, D22)"),
        ("COMMAND_TIMEOUT_MS", P.COMMAND_TIMEOUT_MS, "command watchdog (ms, D22)"),
        ("DRIVER_FEEDBACK_TIMEOUT_MS", P.DRIVER_FEEDBACK_TIMEOUT_MS, "driver heartbeat/encoder timeout (ms, D22)"),
        ("DRIVER_RESTART_GAP_MS", P.DRIVER_RESTART_GAP_MS, "a heartbeat gap this long loses the driver's turn (ms, D51)"),
        ("GAIT_PERIOD_S", P.GAIT_PERIOD_S, "trot period (s, D23)"),
        ("GAIT_DUTY", P.GAIT_DUTY, "stance fraction (D23)"),
        ("GAIT_STEP_HEIGHT", P.GAIT_STEP_HEIGHT, "swing foot lift (mm, D23)"),
        ("GAIT_SPEED_MAX_MM_S", P.GAIT_SPEED_MAX_MM_S, "speed command limit (mm/s, D23)"),
        ("GAIT_YAW_RATE_MAX_RAD_S", P.GAIT_YAW_RATE_MAX_RAD_S, "yaw rate command limit (rad/s, D23)"),
        ("GAIT_SPEED_FILTER_S", P.GAIT_SPEED_FILTER_S, "speed command filter time constant (s, D23)"),
        ("LINK_BAUD", P.LINK_BAUD, "Pi 4 link baud rate (D23)"),
        ("TELEMETRY_RATE_HZ", P.TELEMETRY_RATE_HZ, "telemetry rate (Hz, D23)"),
        ("MOTOR_KT_NM_PER_A", P.MOTOR_KT_NM_PER_A, "motor torque constant (Nm/A, D24)"),
        ("IMU_REPORT_INTERVAL_MS", P.IMU_REPORT_INTERVAL_MS, "BNO086 report interval (ms, D24)"),
        ("IMU_STALE_MS", P.IMU_STALE_MS, "IMU data timeout (ms, D24)"),
        ("BALANCE_SHIFT_MAX", P.BALANCE_SHIFT_MAX, "CoM shift clamp (mm, D24)"),
        ("BALANCE_FILTER_S", P.BALANCE_FILTER_S, "CoM shift filter (s, D24)"),
        ("TOF_PERIOD_MS", tof_period_ms, "range sensor period (ms, D24)"),
        ("TOF_TIMING_BUDGET_US", tof_budget_us, "range sensor timing budget (us, D24)"),
        ("TOF_DISTANCE_MODE_SHORT", TOF_DISTANCE_MODES["short"], "VL53L1X::Short mode enum code (D24)"),
        ("TOF_DISTANCE_MODE_MEDIUM", TOF_DISTANCE_MODES["medium"], "VL53L1X::Medium mode enum code (D24)"),
        ("TOF_DISTANCE_MODE_LONG", TOF_DISTANCE_MODES["long"], "VL53L1X::Long mode enum code (D24)"),
        ("TOF_DISTANCE_MODE", tof_mode_code, f"active VL53L1X distance mode: {tof_mode} (D24, OPUS-2)"),
        ("TOF_RANGE_MAX_MM", tof_range_max,
         f"VL53L1X max valid range for {tof_mode} mode (mm, D24, CARBON-R5-1)"),
        ("TOF_ROI_SPADS", P.TOF_ROI_SPADS, "range sensor ROI side (SPADs, D24)"),
        ("TOF_ROI_HALF_FOV_DEG", P.TOF_ROI_HALF_FOV_DEG, "range sensor ROI half angle (deg, D24)"),
        ("TOF_STALE_MS", P.TOF_STALE_MS, "range data timeout (ms, D24)"),
        ("OBSTACLE_GROUND_MARGIN", P.OBSTACLE_GROUND_MARGIN, "obstacle margin under the ground return (mm, D24)"),
        ("OBSTACLE_RANGE_MAX", P.OBSTACLE_RANGE_MAX, "obstacle range cap (mm, D24)"),
        ("OBSTACLE_CLEAR_MS", P.OBSTACLE_CLEAR_MS, "obstacle hold time (ms, D24)"),
        ("FSR_ADC_BITS", P.FSR_ADC_BITS, "FSR ADC resolution (D24)"),
        ("FSR_CONTACT_ON_COUNTS", P.FSR_CONTACT_ON_COUNTS, "FSR contact on threshold (D24)"),
        ("FSR_CONTACT_OFF_COUNTS", P.FSR_CONTACT_OFF_COUNTS, "FSR contact off threshold (D24)"),
        ("IQ_CONTACT_ON_NM", P.IQ_CONTACT_ON_NM, "torque contact on threshold (Nm, D24)"),
        ("IQ_CONTACT_OFF_NM", P.IQ_CONTACT_OFF_NM, "torque contact off threshold (Nm, D24)"),
    ]


def render(P) -> str:
    lines = [
        "// Generated by firmware/gen_params.py from cad/parameters.py. Do not edit.",
        "#pragma once",
        "",
        "#include <stdint.h>",
        "",
        "namespace dog1 {",
        "namespace param {",
        "",
    ]
    for name, value, comment in entries(P):
        if isinstance(value, bool):
            raise TypeError(f"{name}: booleans are not supported")
        if isinstance(value, int):
            if value < 0:
                raise ValueError(f"{name}: integer constants must be non-negative")
            lines.append(f"constexpr uint32_t {name} = {value}u;  // {comment}")
        else:
            lines.append(f"constexpr float {name} = {float(value)!r}f;  // {comment}")
    lines += ["", "}  // namespace param", "}  // namespace dog1", ""]
    return "\n".join(lines)


def _write_text_atomic(out: Path, text: str) -> None:
    """Write text to a unique sibling temp file and atomically replace out (NEON-R54-2)."""
    out.parent.mkdir(parents=True, exist_ok=True)
    tmp = out.with_name(
        f".{out.name}.{os.getpid()}.{threading.get_ident()}.{secrets.token_hex(6)}.tmp"
    )
    try:
        with open(tmp, "w", encoding="utf-8") as fh:
            fh.write(text)
            fh.flush()
        os.replace(tmp, out)
    except BaseException:
        tmp.unlink(missing_ok=True)
        raise


def generate(project_dir: Path) -> Path:
    project_dir = project_dir.resolve()
    root = project_dir.parent
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))
    from cad import parameters as P

    out = project_dir / "include" / "dog1_params.h"
    text = render(P)
    try:
        existing = out.read_text(encoding="utf-8")
    except FileNotFoundError:
        existing = None
    if existing != text:
        _write_text_atomic(out, text)
    return out


def check(project_dir: Path) -> bool:
    project_dir = project_dir.resolve()
    root = project_dir.parent
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))
    from cad import parameters as P

    out = project_dir / "include" / "dog1_params.h"
    text = render(P)
    try:
        return out.read_text(encoding="utf-8") == text
    except FileNotFoundError:
        return False


def main(argv: list[str] | None = None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    project_dir = Path(__file__).resolve().parent
    if "--check" in argv:
        ok = check(project_dir)
        print(
            "firmware/include/dog1_params.h is up to date"
            if ok
            else "firmware/include/dog1_params.h is missing or stale: run python firmware/gen_params.py"
        )
        return 0 if ok else 1
    print(generate(project_dir))
    return 0


try:
    Import("env")  # noqa: F821 - provided by SCons when PlatformIO runs this as a pre script
    _SCONS = True
except NameError:
    _SCONS = False

if _SCONS:
    generate(Path(env.subst("$PROJECT_DIR")))  # noqa: F821
elif __name__ == "__main__":
    raise SystemExit(main())
