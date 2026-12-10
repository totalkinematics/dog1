"""Write app/src/limits.json from cad/parameters.py (decisions D32).

    uv run python app/gen_limits.py          # regenerate
    uv run python app/gen_limits.py --check  # exit 1 if the committed file is stale

The app is static files with no build step, so the generated file is committed
and the check keeps it in step with the CAD parameters.
"""

import json
import os
import secrets
import sys
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from cad import parameters as P  # noqa: E402

OUT = ROOT / "app" / "src" / "limits.json"


def data() -> dict:
    return {
        "generated_from": "cad/parameters.py by app/gen_limits.py; do not edit",
        "legs": ["FL", "FR", "BL", "BR"],
        "joints": ["abad", "a", "b"],
        "abad_range_deg": P.ABAD_RANGE_DEG,
        "joint_a_range_deg": P.JOINT_A_RANGE_DEG,
        "joint_b_range_deg": P.JOINT_B_RANGE_DEG,
        "zero_half_deg": round(P.zero_pose_crank_half_angle_deg(), 6),
        "spread_min_deg": P.JOINT_SPREAD_MIN_DEG,
        "spread_max_deg": P.JOINT_SPREAD_MAX_DEG,
        "direction_max_deg": P.LEG_DIRECTION_MAX_DEG,
        "toward_centre_max_deg": P.LEG_DIRECTION_TOWARD_CENTRE_MAX_DEG,
        "arm_pose_scale": P.ARM_POSE_SCALE,
        "speed_max_mm_s": P.GAIT_SPEED_MAX_MM_S,
        "yaw_rate_max_rad_s": P.GAIT_YAW_RATE_MAX_RAD_S,
        "command_period_ms": P.APP_COMMAND_PERIOD_MS,
        "command_timeout_ms": P.COMMAND_TIMEOUT_MS,
        "telemetry_rate_hz": P.TELEMETRY_RATE_HZ,
        "telemetry_period_ms": 1000 // int(P.TELEMETRY_RATE_HZ),
        "arm_confirm_ms": P.COMMAND_TIMEOUT_MS + P.DRIVER_FEEDBACK_TIMEOUT_MS,
        "stream_port": P.STREAM_PORT,
    }


def render() -> str:
    return json.dumps(data(), indent=2) + "\n"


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


def main(argv: list[str]) -> int:
    text = render()
    if "--check" in argv:
        try:
            ok = OUT.read_text(encoding="utf-8") == text
        except FileNotFoundError:
            ok = False
        print("app/src/limits.json is up to date" if ok else
              "app/src/limits.json is stale: run uv run python app/gen_limits.py")
        return 0 if ok else 1
    _write_text_atomic(OUT, text)
    print(f"wrote {OUT.relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
