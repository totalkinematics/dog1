"""Build and load the firmware's pure C++ code as a host library (decisions D26).

The simulator calls the same kinematics, joint guard, gait and sensing code
that runs on the Teensy, through firmware/host/dog1_host.cpp. The library is
built with the firmware's warning flags into sim/.build/<content hash>/ and
rebuilt only when a source, a header or cad/parameters.py changes.

Units as in the firmware: mm, rad, s, ms. Legs 0..3 = FL, FR, BL, BR.
"""

from __future__ import annotations

import ctypes
import hashlib
import importlib.util
import os
import secrets
import shutil
import subprocess
import sys
import threading
from functools import lru_cache
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
FW = ROOT / "firmware"
SOURCES = [FW / "src" / f"{n}.cpp" for n in ("kinematics", "joints", "link", "gait", "sensing", "safety", "tx_pace")] + [
    FW / "host" / "dog1_host.cpp"
]
BUILD = ROOT / "sim" / ".build"
FLAGS = ["-std=c++17", "-O2", "-fPIC", "-shared", "-Wall", "-Wextra", "-Wdouble-promotion", "-Werror"]
LEGS = ("FL", "FR", "BL", "BR")
AXIS_IDLE, AXIS_CLOSED_LOOP = 1, 8  # 0.5.1 axis states in the heartbeat

_fp = ctypes.POINTER(ctypes.c_float)
_i, _f, _u, _v = ctypes.c_int, ctypes.c_float, ctypes.c_uint, ctypes.c_void_p
_SIGNATURES = {
    "dog1_fk": (_i, [_i, _fp, _fp]),
    "dog1_ik": (_i, [_i, _fp, _fp]),
    "dog1_allowed": (_i, [_i, _fp]),
    "dog1_neutral": (_i, [_i, _fp]),
    "dog1_guard": (_i, [_i, _fp, _fp, _f, _fp]),
    "dog1_sup_closed_loop_confirmed": (_i, [_v]),
    "dog1_sup_arm_pending": (_i, [_v]),
    "dog1_tx_new": (_v, [_u, _u, _f, _u, _u, _u, _u, _i]),
    "dog1_tx_free": (None, [_v]),
    "dog1_tx_wrote": (None, [_v, _u, _i]),
    "dog1_tx_next": (_i, [_v, _u, _i, ctypes.POINTER(ctypes.c_ushort), _i]),
    "dog1_tx_targets_sent": (None, [_v, _u]),
    "dog1_tx_aborted": (None, [_v, _u]),
    "dog1_tx_queued": (_f, [_v, _u]),
    "dog1_tx_room": (_i, [_v, _u]),
    "dog1_dj_new": (_v, [_f, _f]),
    "dog1_dj_free": (None, [_v]),
    "dog1_dj_reading": (_i, [_v, _f, _f, _u]),
    "dog1_dj_rate": (_f, [_v]),
    "dog1_dj_may_clear": (_i, [_v, _u]),
    "dog1_dj_idle_clearable": (_i, [_v, _u]),
    "dog1_dj_heartbeat": (_i, [_v, _u, _u]),
    "dog1_dj_joint": (_f, [_v]),
    "dog1_dj_command": (_f, [_v, _f]),
    "dog1_dj_lost": (_i, [_v]),
    "dog1_dj_kept": (_i, [_v]),
    "dog1_dj_seen": (_i, [_v]),
    "dog1_dj_fresh": (_i, [_v, _u]),
    "dog1_arm_pose_allowed": (_i, [_i, _fp]),
    "dog1_follow_error": (_f, [_f, _f, _f]),
    "dog1_step_targets": (_i, [_fp, _fp, ctypes.POINTER(_i), _f, _i, ctypes.POINTER(_u)]),
    "dog1_gait_new": (_v, []),
    "dog1_gait_free": (None, [_v]),
    "dog1_gait_reset": (None, [_v]),
    "dog1_gait_step": (None, [_v, _f, _f, _f, _f, _i, _f, _f, _fp]),
    "dog1_gait_moving": (_i, [_v]),
    "dog1_gait_phase": (_f, [_v]),
    "dog1_gait_in_swing": (_i, [_v, _i]),
    "dog1_balance_new": (_v, []),
    "dog1_balance_free": (None, [_v]),
    "dog1_balance_update": (None, [_v, _f, _i, _f, _f, _fp]),
    "dog1_obstacle_threshold": (_f, [_f]),
    "dog1_obstacle_new": (_v, []),
    "dog1_obstacle_free": (None, [_v]),
    "dog1_obstacle_reading": (None, [_v, _u, _i, _f, _f]),
    "dog1_obstacle_blocked": (_i, [_v, _u]),
    "dog1_obstacle_gate_vx": (_f, [_v, _f, _u]),
    "dog1_telemetry_range_mm": (_u, [_v, _f, _u]),
    "dog1_bat_new": (_v, []),
    "dog1_bat_free": (None, [_v]),
    "dog1_bat_reading": (None, [_v, _f, _u]),
    "dog1_bat_known": (_i, [_v]),
    "dog1_bat_low": (_i, [_v, _u]),
    "dog1_bat_apply_telemetry": (None, [_v, _u, ctypes.POINTER(ctypes.c_ubyte), ctypes.POINTER(ctypes.c_ubyte)]),
    "dog1_body_tilt_rad": (_f, [_i, _f, _f]),
    "dog1_joint_torque_from_iq": (_f, [_f]),
    "dog1_contact_new": (_v, []),
    "dog1_contact_free": (None, [_v]),
    "dog1_contact_update": (_i, [_v, _f, _f]),
    "dog1_sup_new": (_v, [_u, _u]),
    "dog1_sup_free": (None, [_v]),
    "dog1_sup_command": (None, [_v, _u, _i, _i]),
    "dog1_sup_heartbeat": (None, [_v, _i, _u, _u, _i]),
    "dog1_sup_encoder": (None, [_v, _i, _u]),
    "dog1_sup_clear_fault": (None, [_v, _u]),
    "dog1_sup_turn_lost": (None, [_v, _i]),
    "dog1_sup_arm_pose": (None, [_v, _i, _i]),
    "dog1_sup_limits": (None, [_v, _f, _u, _f, _u, _u]),
    "dog1_sup_motion": (None, [_v, _u, _f, _f, _i]),
    "dog1_sup_update": (_i, [_v, _u]),
    "dog1_sup_fault": (_i, [_v]),
    "dog1_sup_fault_node": (_i, [_v]),
    "dog1_sup_follow_peak": (_f, [_v]),
    "dog1_sup_follow_peak_node": (_i, [_v]),
}


_BUILD_LOCK = threading.Lock()
_LIB_LOCK = threading.Lock()
_LIB_CACHE: ctypes.CDLL | None = None


def _generate_header() -> Path:
    spec = importlib.util.spec_from_file_location("dog1_gen_params", FW / "gen_params.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.generate(FW)


@lru_cache(maxsize=16)
def _compiler_identity(cxx: str, path_env: str) -> bytes:
    """Resolve the compiler path and version so switching CXX never reuses a stale library (OPUS-R53-3)."""
    found = shutil.which(cxx, path=path_env or None)
    resolved = os.path.realpath(found) if found else cxx
    try:
        proc = subprocess.run([cxx, "--version"], capture_output=True, check=False)
        ver = proc.stdout + proc.stderr
    except OSError:
        ver = b""
    return f"{cxx}\0{resolved}\0".encode() + ver


def build() -> Path:
    """Compile the host library if needed and return its path."""
    with _BUILD_LOCK:
        _generate_header()
        cxx = os.environ.get("CXX", "c++")
        h = hashlib.sha256(" ".join(FLAGS).encode())
        h.update(_compiler_identity(cxx, os.environ.get("PATH", "")))
        for p in [*sorted((FW / "include").glob("*.h")), *SOURCES]:
            h.update(p.name.encode())
            h.update(p.read_bytes())
        ext = ".dylib" if sys.platform == "darwin" else ".so"
        out = BUILD / h.hexdigest()[:16] / f"libdog1fw{ext}"
        if not out.exists():
            # Link to a per-invocation unique sibling temp path and atomically rename into place.
            # _BUILD_LOCK serializes intra-process cold builds while unique temp paths keep
            # simultaneous separate processes race-free. Never delete sibling hash directories:
            # concurrent builds or open CDLL handles for another source/compiler hash must
            # stay intact (M26, OPUS-R53-3, NEON-R54-1).
            out.parent.mkdir(parents=True, exist_ok=True)
            tmp = out.with_name(
                f".{out.name}.{os.getpid()}.{threading.get_ident()}.{secrets.token_hex(6)}.tmp"
            )
            try:
                subprocess.run([cxx, *FLAGS, f"-I{FW / 'include'}", *map(str, SOURCES), "-o", str(tmp)], check=True)
                os.replace(tmp, out)
            except BaseException:
                tmp.unlink(missing_ok=True)
                raise
        return out


def lib() -> ctypes.CDLL:
    global _LIB_CACHE
    so = _LIB_CACHE
    if so is not None:
        return so
    with _LIB_LOCK:
        if _LIB_CACHE is None:
            loaded = ctypes.CDLL(str(build()))
            for name, (res, args) in _SIGNATURES.items():
                fn = getattr(loaded, name)
                fn.restype = res
                fn.argtypes = args
            _LIB_CACHE = loaded
        return _LIB_CACHE


def _lib_cache_clear() -> None:
    global _LIB_CACHE
    with _LIB_LOCK:
        _LIB_CACHE = None


lib.cache_clear = _lib_cache_clear  # type: ignore[attr-defined]


def _arr(x, n: int = 3) -> np.ndarray:
    a = np.ascontiguousarray(x, dtype=np.float32)
    if a.shape != (n,):
        raise ValueError(f"expected {n} values, got shape {a.shape}")
    return a


def _p(a: np.ndarray):
    return a.ctypes.data_as(_fp)


def fk(leg: int, q) -> np.ndarray | None:
    """Foot (ball centre, body frame, mm) for joints (rad), or None if the linkage can't close."""
    qa, out = _arr(q), np.zeros(3, np.float32)
    return out.astype(float) if lib().dog1_fk(leg, _p(qa), _p(out)) else None


def ik(leg: int, foot) -> np.ndarray | None:
    """Joints (rad) for a foot position (mm), or None if unreachable. Limits not applied."""
    fa, out = _arr(foot), np.zeros(3, np.float32)
    return out.astype(float) if lib().dog1_ik(leg, _p(fa), _p(out)) else None


def allowed(leg: int, q) -> bool:
    return bool(lib().dog1_allowed(leg, _p(_arr(q))))


def neutral(leg: int) -> np.ndarray:
    out = np.zeros(3, np.float32)
    lib().dog1_neutral(leg, _p(out))
    return out.astype(float)


def guard(leg: int, current, requested, max_step: float) -> np.ndarray | None:
    """Next rate-limited target, or None if the requested pose is not allowed."""
    c, r, out = _arr(current), _arr(requested), np.zeros(3, np.float32)
    return out.astype(float) if lib().dog1_guard(leg, _p(c), _p(r), max_step, _p(out)) else None


def arm_pose_allowed(leg: int, q) -> bool:
    return bool(lib().dog1_arm_pose_allowed(leg, _p(_arr(q))))


def follow_error(target: float, measured: float, rate: float) -> float:
    """The following error a joint counts toward the D45 fault (firmware countedFollowError); NaN if unreadable."""
    return float(lib().dog1_follow_error(target, measured, rate))


def follow_errors(targets, measured, rates) -> np.ndarray:
    """follow_error for each joint, as main.cpp's checkMotion computes them."""
    return np.array([follow_error(float(t), float(m), float(r)) for t, m, r in zip(targets, measured, rates)])


def step_targets(targets, requests, have, dt: float, settling: bool = False) -> tuple[np.ndarray, bool, int]:
    """One control tick for the four legs: (new targets 4x3, every leg reached, requests rejected).
    The firmware itself selects ARM_SPEED_MAX_RAD_S when settling else JOINT_SPEED_MAX_RAD_S (D44)."""
    t = np.array(targets, dtype=np.float32, copy=True, order="C").reshape(12)
    r = np.ascontiguousarray(np.asarray(requests, dtype=np.float32).reshape(12))
    h = (ctypes.c_int * 4)(*[int(bool(x)) for x in have])
    n = ctypes.c_uint(0)
    reached = lib().dog1_step_targets(_p(t), _p(r), h, dt, int(bool(settling)), ctypes.byref(n))
    return t.reshape(4, 3).astype(float), bool(reached), int(n.value)


def obstacle_threshold(pitch_up: float) -> float:
    return float(lib().dog1_obstacle_threshold(pitch_up))


def body_tilt_rad(imu_fresh: bool, roll: float, pitch_up: float) -> float:
    """True 3D body inclination from upright (rad) via firmware bodyTiltRad(); NaN if stale or non-finite."""
    return float(lib().dog1_body_tilt_rad(int(bool(imu_fresh)), roll, pitch_up))


def joint_torque_from_iq(iq_a: float) -> float:
    """Joint torque magnitude (Nm) from a motor's measured Iq, as the firmware's foot contact uses it."""
    return float(lib().dog1_joint_torque_from_iq(iq_a))


class _Handle:
    _prefix = ""

    def __init__(self, *args) -> None:
        self._lib = lib()
        self._h = getattr(self._lib, f"{self._prefix}_new")(*args)
        if not self._h:
            raise MemoryError(self._prefix)

    def __del__(self) -> None:
        h = getattr(self, "_h", None)
        if h:
            getattr(self._lib, f"{self._prefix}_free")(h)
            self._h = None


class DriverJoint(_Handle):
    """One driver and its joint (D43): the firmware's only conversions between driver turns and joint radians."""

    _prefix = "dog1_dj"

    def __init__(self, zero_turns: float = 0.0, direction: float = 1.0) -> None:
        super().__init__(direction, zero_turns)

    def reading(self, driver_turns: float, now_ms: int, driver_turns_s: float = 0.0) -> bool:
        return bool(self._lib.dog1_dj_reading(self._h, driver_turns, driver_turns_s, now_ms & 0xFFFFFFFF))

    def rate(self) -> float:
        return float(self._lib.dog1_dj_rate(self._h))

    def may_clear(self, now_ms: int) -> bool:
        return bool(self._lib.dog1_dj_may_clear(self._h, now_ms & 0xFFFFFFFF))

    def idle_clearable(self, now_ms: int) -> bool:
        return bool(self._lib.dog1_dj_idle_clearable(self._h, now_ms & 0xFFFFFFFF))

    def heartbeat(self, axis_error: int, now_ms: int) -> bool:
        return bool(self._lib.dog1_dj_heartbeat(self._h, axis_error, now_ms & 0xFFFFFFFF))

    def joint(self) -> float:
        return float(self._lib.dog1_dj_joint(self._h))

    def command(self, joint_rad: float) -> float:
        return float(self._lib.dog1_dj_command(self._h, joint_rad))

    def lost(self) -> bool:
        return bool(self._lib.dog1_dj_lost(self._h))

    def kept(self) -> bool:
        return bool(self._lib.dog1_dj_kept(self._h))

    def seen(self) -> bool:
        return bool(self._lib.dog1_dj_seen(self._h))

    def fresh(self, now_ms: int) -> bool:
        return bool(self._lib.dog1_dj_fresh(self._h, now_ms & 0xFFFFFFFF))


class Gait(_Handle):
    _prefix = "dog1_gait"

    def reset(self) -> None:
        self._lib.dog1_gait_reset(self._h)

    def step(self, dt: float, vx: float, vy: float, wz: float, trot: bool, shift=(0.0, 0.0)) -> np.ndarray:
        """Advance and return the four foot targets as a (4, 3) array (mm, body frame)."""
        out = np.zeros(12, np.float32)
        self._lib.dog1_gait_step(self._h, dt, vx, vy, wz, int(bool(trot)), shift[0], shift[1], _p(out))
        return out.reshape(4, 3).astype(float)

    @property
    def moving(self) -> bool:
        return bool(self._lib.dog1_gait_moving(self._h))

    @property
    def phase(self) -> float:
        return float(self._lib.dog1_gait_phase(self._h))

    def in_swing(self, leg: int) -> bool:
        return bool(self._lib.dog1_gait_in_swing(self._h, leg))


class Balance(_Handle):
    _prefix = "dog1_balance"

    def update(self, dt: float, imu_ok: bool, roll: float, pitch_up: float) -> np.ndarray:
        out = np.zeros(2, np.float32)
        self._lib.dog1_balance_update(self._h, dt, int(bool(imu_ok)), roll, pitch_up, _p(out))
        return out.astype(float)


class ObstacleStop(_Handle):
    _prefix = "dog1_obstacle"

    def on_reading(self, now_ms: int, valid: bool, range_mm: float, pitch_up: float) -> None:
        self._lib.dog1_obstacle_reading(self._h, now_ms & 0xFFFFFFFF, int(bool(valid)), range_mm, pitch_up)

    def blocked(self, now_ms: int) -> bool:
        return bool(self._lib.dog1_obstacle_blocked(self._h, now_ms & 0xFFFFFFFF))

    def gate_forward_speed(self, vx_mm_s: float, now_ms: int) -> float:
        return float(self._lib.dog1_obstacle_gate_vx(self._h, vx_mm_s, now_ms & 0xFFFFFFFF))

    def telemetry_range_mm(self, range_mm: float, now_ms: int) -> int:
        return int(self._lib.dog1_telemetry_range_mm(self._h, range_mm, now_ms & 0xFFFFFFFF))


class BatteryMonitor(_Handle):
    """Fail-safe bus-voltage monitor (D45, OPUS-R53-2)."""

    _prefix = "dog1_bat"

    def on_reading(self, vbus_v: float, now_ms: int) -> None:
        self._lib.dog1_bat_reading(self._h, vbus_v, now_ms & 0xFFFFFFFF)

    def known(self) -> bool:
        return bool(self._lib.dog1_bat_known(self._h))

    def low(self, now_ms: int) -> bool:
        return bool(self._lib.dog1_bat_low(self._h, now_ms & 0xFFFFFFFF))

    def apply_telemetry(self, now_ms: int, status: int = 0, ext_flags: int = 0) -> tuple[int, int]:
        st = ctypes.c_ubyte(status & 0xFF)
        ex = ctypes.c_ubyte(ext_flags & 0xFF)
        self._lib.dog1_bat_apply_telemetry(self._h, now_ms & 0xFFFFFFFF, ctypes.byref(st), ctypes.byref(ex))
        return int(st.value), int(ex.value)


class FootContact(_Handle):
    """The firmware's foot contact with hysteresis (D24)."""

    _prefix = "dog1_contact"

    def update(self, fsr_counts: float, torque_nm: float) -> bool:
        return bool(self._lib.dog1_contact_update(self._h, fsr_counts, torque_nm))


class Supervisor(_Handle):
    """The firmware's safety supervisor (D22). update() returns 0 idle, 1 active, 2 holding, 3 fault."""

    _prefix = "dog1_sup"

    def __init__(self, command_timeout_ms: int, feedback_timeout_ms: int) -> None:
        super().__init__(command_timeout_ms, feedback_timeout_ms)

    def command(self, now_ms: int, enable: bool, resume: bool = False) -> None:
        self._lib.dog1_sup_command(self._h, now_ms & 0xFFFFFFFF, int(bool(enable)), int(bool(resume)))

    def heartbeat(self, node: int, now_ms: int, axis_error: int = 0, axis_state: int = AXIS_CLOSED_LOOP) -> None:
        """axis_state as the 0.5.1 heartbeat carries it; the default is a driver in closed loop."""
        self._lib.dog1_sup_heartbeat(self._h, node, now_ms & 0xFFFFFFFF, axis_error & 0xFFFFFFFF, axis_state)

    def encoder(self, node: int, now_ms: int) -> None:
        self._lib.dog1_sup_encoder(self._h, node, now_ms & 0xFFFFFFFF)

    def turn_lost(self, node: int) -> None:
        self._lib.dog1_sup_turn_lost(self._h, node)

    def clear_fault(self, now_ms: int) -> None:
        self._lib.dog1_sup_clear_fault(self._h, now_ms & 0xFFFFFFFF)

    def arm_pose(self, allowed: bool, node: int = 0) -> None:
        self._lib.dog1_sup_arm_pose(self._h, int(allowed), node)

    def limits(self, tilt_rad: float, tilt_ms: int, follow_rad: float, follow_ms: int,
               follow_window_ms: int) -> None:
        self._lib.dog1_sup_limits(self._h, tilt_rad, tilt_ms, follow_rad, follow_ms, follow_window_ms)

    def motion(self, now_ms: int, tilt_rad: float, follow_rad: float = 0.0, node: int = 0) -> None:
        self._lib.dog1_sup_motion(self._h, now_ms & 0xFFFFFFFF, tilt_rad, follow_rad, node)

    def update(self, now_ms: int) -> int:
        return int(self._lib.dog1_sup_update(self._h, now_ms & 0xFFFFFFFF))

    def fault(self) -> int:
        return int(self._lib.dog1_sup_fault(self._h))

    def fault_node(self) -> int:
        return int(self._lib.dog1_sup_fault_node(self._h))

    def follow_peak(self) -> float:
        """Largest counted following error since the last arming (rad)."""
        return float(self._lib.dog1_sup_follow_peak(self._h))

    def follow_peak_node(self) -> int:
        return int(self._lib.dog1_sup_follow_peak_node(self._h))

    def closed_loop_confirmed(self) -> bool:
        """Armed, every driver has reported closed loop since the arming; until then the firmware moves nothing."""
        return bool(self._lib.dog1_sup_closed_loop_confirmed(self._h))

    def arm_pending(self) -> bool:
        """True while an Idle arm request is deferred waiting for post-clear driver heartbeats."""
        return bool(self._lib.dog1_sup_arm_pending(self._h))


class TxPacer(_Handle):
    """The firmware's CAN transmit pacer (tx_pace.h). next() returns (kind, node) pairs: kind 0 target, 1 encoder
    request, 2 Iq request, 3 bus voltage request."""

    _prefix = "dog1_tx"

    def __init__(self, capacity: int, reserve: int, drain_per_ms: float, target_us: int, encoder_us: int, iq_us: int,
                 vbus_us: int, nodes: int) -> None:
        super().__init__(capacity, reserve, drain_per_ms, target_us, encoder_us, iq_us, vbus_us, nodes)

    def wrote(self, now_us: int, frames: int) -> None:
        self._lib.dog1_tx_wrote(self._h, now_us & 0xFFFFFFFF, frames)

    def next(self, now_us: int, targets: bool, max_frames: int = 40) -> list[tuple[int, int]]:
        out = (ctypes.c_ushort * max_frames)()
        n = self._lib.dog1_tx_next(self._h, now_us & 0xFFFFFFFF, int(bool(targets)), out, max_frames)
        return [(out[i] >> 8, out[i] & 0xFF) for i in range(n)]

    def targets_sent(self, now_us: int) -> None:
        self._lib.dog1_tx_targets_sent(self._h, now_us & 0xFFFFFFFF)

    def aborted(self, now_us: int) -> None:
        self._lib.dog1_tx_aborted(self._h, now_us & 0xFFFFFFFF)

    def queued(self, now_us: int) -> float:
        return float(self._lib.dog1_tx_queued(self._h, now_us & 0xFFFFFFFF))

    def room(self, now_us: int) -> int:
        return int(self._lib.dog1_tx_room(self._h, now_us & 0xFFFFFFFF))
