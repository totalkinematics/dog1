"""Write app/src/limits.json from cad/parameters.py (decisions D32).

    uv run python app/gen_limits.py          # regenerate
    uv run python app/gen_limits.py --check  # exit 1 if the committed file is stale

The app is static files with no build step, so the generated file is committed
and the check keeps it in step with the CAD parameters.
"""

import json
import sys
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


def main(argv: list[str]) -> int:
    text = render()
    if "--check" in argv:
        ok = OUT.exists() and OUT.read_text() == text
        print("app/src/limits.json is up to date" if ok else
              "app/src/limits.json is stale: run uv run python app/gen_limits.py")
        return 0 if ok else 1
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(text)
    print(f"wrote {OUT.relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
