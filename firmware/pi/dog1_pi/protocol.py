"""App <-> robot JSON protocol (decisions D25). The Pi bridge and the simulator
both speak it, so the app cannot tell them apart.

Client -> robot, on /control:
    {"type": "command", "seq": optional positive int, "enable": bool, "clear_fault": bool, "resume": bool,
     "gait": "stand" | "trot" | "joint", "vx": mm/s, "vy": mm/s, "wz": rad/s,
     "joints": [12 joint targets in rad, CAN node order FL ab A B, FR, BL, BR]}
    {"type": "sync", "seq": positive int}  (side-effect-free causal barrier, driver only)
Robot -> client: {"type": "hello", "robot": "dog1", "source": ..., "driver": bool, "has_driver": bool,
                  "driver_epoch": int, "bridge_id": str, "demoted": bool, "video": bool}
then Telemetry.to_json(ack=..., sync_ack=..., driver_epoch=..., bridge_id=...) messages. Missing fields take their defaults.
"""

from __future__ import annotations

import math

from .link import FLAG_CLEAR_FAULT, FLAG_ENABLE, FLAG_RESUME, JOINT_COUNT, Command, GaitMode, i16

GAITS = {"stand": GaitMode.STAND, "trot": GaitMode.TROT, "joint": GaitMode.JOINT}
_MAX_SAFE_SEQ = 0x1FFFFFFFFFFFFF  # JS Number.MAX_SAFE_INTEGER


def _optional_seq(msg: dict) -> int | None:
    if "seq" not in msg or msg["seq"] is None:
        return None
    value = msg["seq"]
    if isinstance(value, bool) or not isinstance(value, int) or value < 1 or value > _MAX_SAFE_SEQ:
        raise ValueError(f"seq must be a positive safe integer: {value!r}")
    return value


def command_seq_from_json(msg: object) -> int | None:
    """Return optional client command seq from a validated command dict, or None if omitted."""
    if not isinstance(msg, dict) or msg.get("type") != "command":
        raise ValueError("not a command message")
    return _optional_seq(msg)


def sync_seq_from_json(msg: object) -> int:
    """Parse a driver side-effect-free sync barrier message. Raises ValueError if malformed."""
    if not isinstance(msg, dict) or msg.get("type") != "sync":
        raise ValueError("not a sync message")
    seq = _optional_seq(msg)
    if seq is None:
        raise ValueError("sync requires a positive integer seq")
    return seq


def _number(value) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"not a finite number: {value!r}")
    try:
        num = float(value)
    except OverflowError as exc:
        raise ValueError(f"number out of range: {value!r}") from exc
    if not math.isfinite(num):
        raise ValueError(f"not a finite number: {value!r}")
    return num


def _flag(msg: dict, name: str) -> bool:
    value = msg.get(name, False)
    if not isinstance(value, bool):
        raise ValueError(f"{name} must be a bool: {value!r}")
    return value


def command_from_json(msg: object, seq: int) -> Command:
    """Convert a client message to a link Command. Raises ValueError if malformed."""
    if not isinstance(msg, dict) or msg.get("type") != "command":
        raise ValueError("not a command message")
    _optional_seq(msg)
    gait_name = msg.get("gait", "stand")
    if not isinstance(gait_name, str) or gait_name not in GAITS:
        raise ValueError(f"unknown gait {gait_name!r}")
    joints = msg.get("joints", [0.0] * JOINT_COUNT)
    if not isinstance(joints, list) or len(joints) != JOINT_COUNT:
        raise ValueError("joints must be a list of 12 numbers")
    flags = (
        (FLAG_ENABLE if _flag(msg, "enable") else 0)
        | (FLAG_CLEAR_FAULT if _flag(msg, "clear_fault") else 0)
        | (FLAG_RESUME if _flag(msg, "resume") else 0)
    )
    return Command(
        seq=seq & 0xFF,
        flags=flags,
        gait=GAITS[gait_name],
        vx_mm_s=i16(_number(msg.get("vx", 0.0))),
        vy_mm_s=i16(_number(msg.get("vy", 0.0))),
        wz_mrad_s=i16(1000.0 * _number(msg.get("wz", 0.0))),
        joint_mrad=tuple(i16(1000.0 * _number(j)) for j in joints),
    )
