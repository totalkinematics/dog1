"""Print the odrivetool commands that set up one XDrive Mini for dog1 (docs/calibration.md section 1, D40).

    uv run python firmware/xdrive_config.py NODE [--commissioning]

Paste the output into odrivetool connected over USB to that one board. The names are ODrive 0.5.1's, the
firmware the board ships with (D37); the values come from cad/parameters.py. --commissioning sets half the
current limit.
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


def settings(node: int, commissioning: bool = False) -> list[tuple[str, object, str]]:
    if not 1 <= node <= 12:
        raise ValueError("node id is 1 to 12 (docs/wiring.md section 2)")
    pos_gain, vel_gain = gains()
    current = P.DRIVER_CURRENT_LIM_A / (2 if commissioning else 1)
    return [
        ("odrv0.can.config.baud_rate", P.CAN_BAUD, "1 Mbit/s (D22)"),
        ("odrv0.axis0.config.can_node_id", node, "docs/wiring.md section 2"),
        ("odrv0.axis0.config.can_heartbeat_rate_ms", P.DRIVER_HEARTBEAT_MS, "D22"),
        ("odrv0.axis0.config.enable_watchdog", True, "idle by itself when the Teensy goes quiet (D38)"),
        ("odrv0.axis0.config.watchdog_timeout", P.DRIVER_WATCHDOG_S, "s (D38)"),
        ("odrv0.axis0.config.startup_motor_calibration", False, "the robot never moves on its own at power-up"),
        ("odrv0.axis0.config.startup_encoder_offset_calibration", False, ""),
        ("odrv0.axis0.config.startup_encoder_index_search", False, ""),
        ("odrv0.axis0.config.startup_closed_loop_control", False, "the Teensy arms"),
        ("odrv0.axis0.motor.config.pole_pairs", P.MOTOR_POLE_PAIRS, "default 7"),
        ("odrv0.axis0.motor.config.torque_constant", round(P.MOTOR_KT_NM_PER_A, 4), "8.27 / KV; default 0.04"),
        ("odrv0.axis0.motor.config.current_lim", round(current, 1), "A; 9.4 Nm at the joint at full (D39)"),
        ("odrv0.axis0.encoder.config.mode", "ENCODER_MODE_SPI_ABS_AMS", "the on-board AS5047P"),
        ("odrv0.axis0.encoder.config.abs_spi_cs_gpio_pin", 7, "board community configs; read it first"),
        ("odrv0.axis0.encoder.config.cpr", 16384, "14 bit"),
        ("odrv0.axis0.controller.config.vel_limit", P.DRIVER_VEL_LIMIT_TURN_S, "turn/s; default 2 faults the trot"),
        ("odrv0.axis0.controller.config.pos_gain", round(pos_gain, 3), "with vel_gain: the simulator's joint PD"),
        ("odrv0.axis0.controller.config.vel_gain", round(vel_gain, 5), "Nm/(turn/s)"),
        ("odrv0.axis0.controller.config.vel_integrator_gain", 0.0, "PD, as simulated"),
        ("odrv0.config.brake_resistance", 0.0, "no brake resistor is fitted"),
        ("odrv0.config.dc_max_negative_current", -P.DRIVER_REGEN_LIMIT_A, "A back into the pack"),
        ("odrv0.config.dc_bus_undervoltage_trip_level", P.DRIVER_UNDERVOLTAGE_V, "V; default 8"),
        ("odrv0.config.dc_bus_overvoltage_trip_level", P.DRIVER_OVERVOLTAGE_V, "V; default 59.9 would let regen past the bucks' input"),
    ]


def render(node: int, commissioning: bool = False) -> str:
    lines = [f"# dog1 XDrive node {node}{' (commissioning current)' if commissioning else ''}; ODrive 0.5.1 names"]
    for name, value, why in settings(node, commissioning):
        lines.append(f"{name} = {value}" + (f"  # {why}" if why else ""))
    lines += [
        "# Only if this board has an axis1 (a duplicate node id silences both): odrv0.axis1.config.can_node_id = 63",
        "odrv0.save_configuration()",
    ]
    return "\n".join(lines)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("node", type=int)
    ap.add_argument("--commissioning", action="store_true", help="half the current limit")
    a = ap.parse_args(argv)
    print(render(a.node, a.commissioning))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
