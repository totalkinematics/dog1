"""Pi 4 <-> Teensy link codec: the Python twin of firmware/include/link.h (D23).

SLIP framing (END 0xC0, ESC 0xDB, ESC_END 0xDC, ESC_ESC 0xDD) around a packet
that ends in CRC-16/CCITT-FALSE, little endian. The pytest suite checks this
module against the C++ codec byte for byte.
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass
from enum import IntEnum

END = 0xC0
ESC = 0xDB
ESC_END = 0xDC
ESC_ESC = 0xDD
TYPE_COMMAND = 0x01
TYPE_SYNC = 0x02
TYPE_TELEMETRY = 0x81
JOINT_COUNT = 12
COMMAND_LEN = 34
SYNC_LEN = 2
TELEMETRY_LEN = 41
MAX_PACKET = 64
FLAG_ENABLE = 0x01
FLAG_CLEAR_FAULT = 0x02
FLAG_RESUME = 0x04  # rising edge while enabled leaves Holding without dropping to Idle (NEON-R5-1)
ACK_CMD_VALID = 0x01
ACK_SYNC_VALID = 0x02
STATUS_OBSTACLE_STOP = 0x01
STATUS_CONTACT_FL = 0x02  # FL, FR, BL, BR in bits 1-4
STATUS_SELF_TEST_OK = 0x20
STATUS_BATTERY_LOW = 0x40  # D45
STATUS_IMU_STALE = 0x80
EXT_BATTERY_KNOWN = 0x01  # D45 / OPUS-R53-2: at least one finite Get_Vbus reply received
NO_READING_MRAD = -32768  # INT16_MIN sentinel for unheard/silent driver or non-finite angle (OPUS-R8-2, D23, D32)
MRAD_MIN = -32767
MRAD_MAX = 32767
LEGS = ("FL", "FR", "BL", "BR")

_COMMAND = struct.Struct("<4B3h12h")
_SYNC = struct.Struct("<2B")
_TELEMETRY = struct.Struct("<7B2hH12h4B")
_F32 = struct.Struct("<f")
assert _COMMAND.size == COMMAND_LEN and _SYNC.size == SYNC_LEN and _TELEMETRY.size == TELEMETRY_LEN


class GaitMode(IntEnum):
    STAND = 0
    TROT = 1
    JOINT = 2


class Mode(IntEnum):
    IDLE = 0
    ACTIVE = 1
    HOLDING = 2
    FAULT = 3


class Fault(IntEnum):
    NONE = 0
    DRIVER_SILENT = 1
    DRIVER_ERROR = 2
    POSE = 3          # a leg too far outside its limits to arm from (D44)
    TILT = 4          # the body tipped past TILT_FAULT_DEG (D45)
    FOLLOWING = 5     # a joint stayed far from its target: jammed, stalled or at a stop (D45)
    TURN_LOST = 6     # a driver may have restarted, so its joint's turn is unknown: reset the Teensy in the power-up pose (D51)
    DRIVER_IDLE = 7   # armed, a driver reported itself out of closed loop with no error: one limp joint (D38)
    IMU_STALE = 8     # no IMU data: no tilt fault could act, so no arming, and armed it faults (D45)


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def slip_frame(raw: bytes) -> bytes:
    out = bytearray([END])
    for b in raw:
        if b == END:
            out += bytes((ESC, ESC_END))
        elif b == ESC:
            out += bytes((ESC, ESC_ESC))
        else:
            out.append(b)
    out.append(END)
    return bytes(out)


def _with_crc(raw: bytes) -> bytes:
    return raw + struct.pack("<H", crc16(raw))


def _crc_ok(p: bytes) -> bool:
    return len(p) >= 3 and struct.unpack_from("<H", p, len(p) - 2)[0] == crc16(p[:-2])


def i16(value: float) -> int:
    """Round and saturate to int16. Raises ValueError for NaN or infinity."""
    if not math.isfinite(value):
        raise ValueError("non-finite value")
    return max(-32768, min(32767, int(round(value))))


def to_mrad(rad: float | None) -> int:
    """Encode radians to telemetry int16 mrad matching C++ dog1::link::toMrad(float):
    None/non-finite -> NO_READING_MRAD (-32768); finite values clamp to [-32767, 32767]
    using float32 scaling and round-half-away-from-zero (lroundf) so sim and firmware match."""
    if rad is None or not math.isfinite(rad):
        return NO_READING_MRAD
    if rad >= 32.767:
        return MRAD_MAX
    if rad <= -32.767:
        return MRAD_MIN
    r32 = _F32.unpack(_F32.pack(rad))[0]
    if r32 >= 32.767:
        return MRAD_MAX
    if r32 <= -32.767:
        return MRAD_MIN
    scaled = _F32.unpack(_F32.pack(r32 * 1000.0))[0]
    rounded = int(math.floor(scaled + 0.5)) if scaled >= 0.0 else -int(math.floor(-scaled + 0.5))
    return max(MRAD_MIN, min(MRAD_MAX, rounded))


def _name(enum, value: int) -> str:
    return enum(value).name.lower() if value in enum._value2member_map_ else "unknown"


@dataclass(frozen=True)
class Command:
    seq: int = 0
    flags: int = 0
    gait: GaitMode = GaitMode.STAND
    vx_mm_s: int = 0
    vy_mm_s: int = 0
    wz_mrad_s: int = 0
    joint_mrad: tuple[int, ...] = (0,) * JOINT_COUNT

    def encode(self) -> bytes:
        if len(self.joint_mrad) != JOINT_COUNT:
            raise ValueError("command needs 12 joint values")
        raw = _COMMAND.pack(TYPE_COMMAND, self.seq & 0xFF, self.flags & 0xFF, int(self.gait),
                            self.vx_mm_s, self.vy_mm_s, self.wz_mrad_s, *self.joint_mrad)
        return slip_frame(_with_crc(raw))

    @classmethod
    def decode(cls, p: bytes) -> Command | None:
        if len(p) != COMMAND_LEN + 2 or p[0] != TYPE_COMMAND or not _crc_ok(p):
            return None
        f = _COMMAND.unpack_from(p)
        if f[3] > GaitMode.JOINT:
            return None
        return cls(f[1], f[2], GaitMode(f[3]), f[4], f[5], f[6], tuple(f[7:]))


@dataclass(frozen=True)
class Sync:
    """Side-effect-free causal barrier packet (Pi -> Teensy, D23, OPUS-R26-1)."""
    seq: int = 0

    def encode(self) -> bytes:
        raw = _SYNC.pack(TYPE_SYNC, self.seq & 0xFF)
        return slip_frame(_with_crc(raw))

    @classmethod
    def decode(cls, p: bytes) -> Sync | None:
        if len(p) != SYNC_LEN + 2 or p[0] != TYPE_SYNC or not _crc_ok(p):
            return None
        f = _SYNC.unpack_from(p)
        return cls(f[1])


@dataclass(frozen=True)
class Telemetry:
    seq: int = 0
    mode: int = Mode.IDLE
    fault: int = Fault.NONE
    fault_node: int = 0
    gait: int = GaitMode.STAND
    status: int = 0
    roll_mrad: int = 0
    pitch_mrad: int = 0
    range_mm: int = 0
    joint_mrad: tuple[int, ...] = (0,) * JOINT_COUNT
    ack_flags: int = 0
    cmd_ack: int = 0
    sync_ack: int = 0
    ext_flags: int = 0

    def encode(self) -> bytes:
        if len(self.joint_mrad) != JOINT_COUNT:
            raise ValueError("telemetry needs 12 joint values")
        raw = _TELEMETRY.pack(TYPE_TELEMETRY, self.seq & 0xFF, self.mode, self.fault, self.fault_node,
                              self.gait, self.status, self.roll_mrad, self.pitch_mrad, self.range_mm,
                              *self.joint_mrad, self.ack_flags & 0xFF, self.cmd_ack & 0xFF, self.sync_ack & 0xFF,
                              self.ext_flags & 0xFF)
        return slip_frame(_with_crc(raw))

    @classmethod
    def decode(cls, p: bytes) -> Telemetry | None:
        if len(p) != TELEMETRY_LEN + 2 or p[0] != TYPE_TELEMETRY or not _crc_ok(p):
            return None
        f = _TELEMETRY.unpack_from(p)
        return cls(*f[1:10], tuple(f[10:22]), f[22], f[23], f[24], f[25])

    def to_json(
        self,
        *,
        ack: int | None = None,
        sync_ack: int | None = None,
        driver_epoch: int | None = None,
        bridge_id: str | None = None,
    ) -> dict:
        return {
            "type": "telemetry",
            "seq": self.seq,
            "mode": _name(Mode, self.mode),
            "fault": _name(Fault, self.fault),
            "fault_node": self.fault_node,
            "gait": _name(GaitMode, self.gait),
            "obstacle_stop": bool(self.status & STATUS_OBSTACLE_STOP),
            "contact": {leg: bool(self.status & (STATUS_CONTACT_FL << i)) for i, leg in enumerate(LEGS)},
            "self_test_ok": bool(self.status & STATUS_SELF_TEST_OK),
            "battery_low": bool(self.status & STATUS_BATTERY_LOW),
            "battery_known": bool(self.ext_flags & EXT_BATTERY_KNOWN),
            "imu_ok": not self.status & STATUS_IMU_STALE,
            "roll": None if self.roll_mrad == NO_READING_MRAD else self.roll_mrad / 1000.0,
            "pitch": None if self.pitch_mrad == NO_READING_MRAD else self.pitch_mrad / 1000.0,
            "range_mm": self.range_mm,
            "joints": [None if m == NO_READING_MRAD else m / 1000.0 for m in self.joint_mrad],
            "ack": ack,
            "sync_ack": sync_ack,
            "driver_epoch": driver_epoch,
            "bridge_id": bridge_id,
        }


class SlipDecoder:
    """Byte-stream SLIP decoder with the same rules as the C++ one."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self._esc = False
        self._bad = False

    def feed(self, data: bytes) -> list[bytes]:
        out: list[bytes] = []
        for b in data:
            if b == END:
                if self._buf and not self._bad and not self._esc:
                    out.append(bytes(self._buf))
                self._buf.clear()
                self._esc = False
                self._bad = False
                continue
            if self._esc:
                self._esc = False
                if b == ESC_END:
                    b = END
                elif b == ESC_ESC:
                    b = ESC
                else:
                    self._bad = True
                    continue
            elif b == ESC:
                self._esc = True
                continue
            if len(self._buf) < MAX_PACKET:
                self._buf.append(b)
            else:
                self._bad = True
        return out
