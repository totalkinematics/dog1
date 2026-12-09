"""Print the odrivetool commands that set up one XDrive Mini for dog1 (docs/calibration.md section 1, D40).

    uv run python firmware/xdrive_config.py NODE [--commissioning] [--stage settings|watchdog|check] [--cs-pin PIN]

Paste the output into odrivetool connected over USB to that one board, one stage at a time: settings before
the calibration, the watchdog after it (it would stop a calibration that nothing feeds), then the check, whose
every line must print True. The names are ODrive 0.5.1's, the firmware the board ships with (D37), checked
against its odrive-interface.yaml; the values come from cad/parameters.py. --commissioning sets half the
current limit; --cs-pin overrides the encoder abs_spi_cs_gpio_pin (default 7).
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from cad import parameters as P  # noqa: E402


def gains() -> tuple[float, float]:
    """pos_gain and vel_gain that make the driver's position loop the simulator's joint PD.
    ODrive's P-P cascade gives motor torque = vel_gain * (pos_gain * error_turns - speed_turns_s)."""
    joint_per_motor = P.CAPSTAN_RATIO ** 2 * P.CAPSTAN_EFFICIENCY / (2 * math.pi)
    vel_gain = P.SIM_JOINT_KV / joint_per_motor
    return P.SIM_JOINT_KP / P.SIM_JOINT_KV, vel_gain


STAGES = ("settings", "watchdog", "check")
DEFAULT_CS_PIN = 7
BAUD_CALL = f"odrv0.can.set_baud_rate({P.CAN_BAUD})"  # can.config.baud_rate is read-only in 0.5.1


def settings(node: int, commissioning: bool = False, cs_pin: int = DEFAULT_CS_PIN) -> list[tuple[str, object, str]]:
    """Everything but the watchdog, set before the calibration."""
    if not 1 <= node <= 12:
        raise ValueError("node id is 1 to 12 (docs/wiring.md section 2)")
    if cs_pin < 0:
        raise ValueError("encoder CS GPIO pin must be non-negative")
    pos_gain, vel_gain = gains()
    current = P.DRIVER_CURRENT_LIM_A / (2 if commissioning else 1)
    return [
        ("odrv0.axis0.config.can_node_id", node, "docs/wiring.md section 2"),
        ("odrv0.axis0.config.can_heartbeat_rate_ms", P.DRIVER_HEARTBEAT_MS, "D22"),
        ("odrv0.axis1.config.can_node_id", 63, "0.5.1 gives axis1 id 1 on every board: a duplicate silences node 1"),
        ("odrv0.axis1.config.can_heartbeat_rate_ms", 0, "no heartbeats from axis1"),
        ("odrv0.axis0.config.startup_motor_calibration", False, "the robot never moves on its own at power-up"),
        ("odrv0.axis0.config.startup_encoder_offset_calibration", False, ""),
        ("odrv0.axis0.config.startup_encoder_index_search", False, ""),
        ("odrv0.axis0.config.startup_closed_loop_control", False, "the Teensy arms"),
        ("odrv0.axis0.config.can_node_id_extended", False, "11-bit ids; the 0.5.1 default, set in case of bench work"),
        ("odrv0.can.config.protocol", "PROTOCOL_SIMPLE", "CANSimple; the 0.5.1 default"),
        ("odrv0.axis0.motor.config.motor_type", "MOTOR_TYPE_HIGH_CURRENT", "the 0.5.1 default"),
        ("odrv0.axis0.motor.config.pole_pairs", P.MOTOR_POLE_PAIRS, "default 7"),
        ("odrv0.axis0.motor.config.torque_constant", round(P.MOTOR_KT_NM_PER_A, 4), "8.27 / KV; default 0.04"),
        ("odrv0.axis0.motor.config.current_lim", round(current, 1), "A; 8.7 to 9.4 Nm at the joint at full (D39)"),
        ("odrv0.axis0.encoder.config.mode", "ENCODER_MODE_SPI_ABS_AMS", "the on-board AS5047P"),
        ("odrv0.axis0.encoder.config.abs_spi_cs_gpio_pin", cs_pin, "board community configs; read it first"),
        ("odrv0.axis0.encoder.config.cpr", 16384, "14 bit"),
        ("odrv0.axis0.controller.config.control_mode", "CONTROL_MODE_POSITION_CONTROL",
         "the Teensy streams Set_Input_Pos; the 0.5.1 default"),
        ("odrv0.axis0.controller.config.input_mode", "INPUT_MODE_PASSTHROUGH", "no trajectory or filter; the 0.5.1 default"),
        ("odrv0.axis0.controller.config.vel_limit", P.DRIVER_VEL_LIMIT_TURN_S, "turn/s; default 2 faults the trot"),
        ("odrv0.axis0.controller.config.pos_gain", round(pos_gain, 3), "with vel_gain: the simulator's joint PD"),
        ("odrv0.axis0.controller.config.vel_gain", round(vel_gain, 5), "Nm/(turn/s)"),
        ("odrv0.axis0.controller.config.vel_integrator_gain", 0.0, "PD, as simulated"),
        ("odrv0.config.brake_resistance", 0.0, "no brake resistor is fitted"),
        ("odrv0.config.dc_max_negative_current", -P.DRIVER_REGEN_LIMIT_A, "A back into the pack"),
        ("odrv0.config.dc_bus_undervoltage_trip_level", P.DRIVER_UNDERVOLTAGE_V, "V; default 8"),
        ("odrv0.config.dc_bus_overvoltage_trip_level", P.DRIVER_OVERVOLTAGE_V, "V; default 59.9 would let regen past the bucks' input"),
    ]


def watchdog() -> list[tuple[str, object, str]]:
    """Set last, after the calibration: the watchdog idles the axis, and stops a calibration, 0.1 s after the
    last frame addressed to it, and nothing feeds it on the bench (axis.hpp 144-161)."""
    return [
        # the timeout first: 0.5.1's default is 0.0 s, so enabling first trips the axis at once (Neon review, M24)
        ("odrv0.axis0.config.watchdog_timeout", P.DRIVER_WATCHDOG_S, "s (D38)"),
        ("odrv0.axis0.config.enable_watchdog", True, "idle by itself when the Teensy goes quiet (D38)"),
    ]


def _line(name: str, value: object, why: str) -> str:
    return f"{name} = {value}" + (f"  # {why}" if why else "")


def _check(name: str, value: object) -> str:
    if isinstance(value, float):
        # float32 on the board holds a value to about 6e-8 of itself; 1e-4 of it (at least 1e-5) passes that
        # and fails a 1% gain error, which an absolute 1e-3 (1.3% of vel_gain) let through (Neon review 2026-12-02, C29)
        tol = max(1e-5, abs(value) * 1e-4)
        expr = f"abs({name} - ({value})) <= {tol:.3g}"
    else:
        expr = f"{name} == {value}"
    if name.startswith("odrv0.axis1."):  # a single-axis build has no axis1: True, not AttributeError (M24)
        expr = f"not hasattr(odrv0, 'axis1') or {expr}"
    return expr


def render(node: int, commissioning: bool = False, stage: str = "settings", cs_pin: int = DEFAULT_CS_PIN) -> str:
    head = f"# dog1 XDrive node {node}{' (commissioning current)' if commissioning else ''}; ODrive 0.5.1 names"
    if stage == "settings":
        lines = [f"{head}; stage 1 of 3, before the calibration",
                 f"{BAUD_CALL}  # 1 Mbit/s (D22); the setting itself is read-only"]
        for name, value, why in settings(node, commissioning, cs_pin):
            if name.startswith("odrv0.axis1.") and not any("no odrv0.axis1?" in ln for ln in lines):
                lines.append("# no odrv0.axis1? skip its two lines; Makerbase's build may have one axis")
            if name.endswith("abs_spi_cs_gpio_pin"):
                # odrivetool's IPython shows only the last bare expression of a pasted block: print it
                # (Neon re-check 2026-12-02, dog1-code-3 F4)
                lines.append(f"print('factory abs_spi_cs_gpio_pin:', {name})  # before the next line sets {value}: "
                             "if it printed another number N, re-run every stage with --cs-pin N (including --stage check), "
                             "or set N back, save, and pass --cs-pin N to --stage check")
            lines.append(_line(name, value, why))
        lines.append("odrv0.save_configuration()")
    elif stage == "watchdog":
        lines = [f"{head}; stage 2 of 3, after the calibration and pre_calibrated read back"]
        lines += [_line(*s) for s in watchdog()]
        lines += ["odrv0.save_configuration()", "odrv0.reboot()"]
    elif stage == "check":
        checks = [
            ("odrv0.can.config.baud_rate", P.CAN_BAUD),
            *((n, v) for n, v, _ in settings(node, commissioning, cs_pin) + watchdog()),
            ("odrv0.axis0.motor.config.pre_calibrated", True),
            ("odrv0.axis0.encoder.config.pre_calibrated", True),
        ]
        # Pure simple statements (no compound `for` needing a blank line on raw REPL paste) plus a
        # leading reset of `_checks`/`_failed` and a conditional summary before `assert`, so line-by-line
        # interactive paste never hits SyntaxError, never reuses stale state from an earlier paste on
        # board disconnect (OPUS-1), and never prints ALL PASSED when any check fails (NEON-3).
        lines = [
            f"{head}; stage 3 of 3, after the reboot: every check must print True and finish with ALL PASSED",
            "_checks = _failed = None",
            "_checks = [",
        ]
        for name, value in checks:
            lines.append(f"    ({name!r}, {_check(name, value)}),")
        lines.append("]")
        lines.append("_failed = [name for name, ok in _checks if not ok]")
        lines.append(r'print("\n".join(f"{ok} {name}" for name, ok in _checks))')
        lines.append(
            'print(f"FAILED ({len(_failed)}/{len(_checks)}): {_failed}" if _failed else f"ALL {len(_checks)} CHECKS PASSED")'
        )
        lines.append(
            'assert _checks is not None and not _failed, '
            '"CHECK ABORTED (board read failed)" if _checks is None else f"FAILED ({len(_failed)}/{len(_checks)}): {_failed}"'
        )
    else:
        raise ValueError(f"stage is one of {STAGES}")
    return "\n".join(lines)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("node", type=int)
    ap.add_argument("--commissioning", action="store_true", help="half the current limit")
    ap.add_argument("--stage", choices=STAGES, default="settings")
    ap.add_argument("--cs-pin", type=int, default=DEFAULT_CS_PIN,
                    help="encoder abs_spi_cs_gpio_pin (default: 7)")
    a = ap.parse_args(argv)
    print(render(a.node, a.commissioning, a.stage, a.cs_pin))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
