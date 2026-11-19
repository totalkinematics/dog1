#!/usr/bin/env python3
"""dog1 simulated camera: the Camera Module 3 Wide view from the MuJoCo model (decisions D27, D30).

Usage:
    uv run python sim/virtual_camera.py --test [--save PATH]

CameraRenderer renders the model's "front" camera (spec mount, 15 deg down,
120 deg diagonal FOV) at 1280 x 720 and encodes JPEG frames like the Pi 4
streamer. --test checks the frame, the camera pose and FOV, that the view is
live while the robot trots, and that the frames pass unchanged through the Pi
software's frame slot and /video WebSocket (firmware/pi/dog1_pi), the path
the app reads. Exits non-zero on any failure (spec acceptance check 8).
"""

from __future__ import annotations

import argparse
import asyncio
import io
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
for p in (ROOT, ROOT / "firmware" / "pi"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

from cad import parameters as P  # noqa: E402
from sim import model as M  # noqa: E402

CAMERA = "front"
JPEG_QUALITY = 80
PIPELINE_TIMEOUT_S = 30.0
MM = 0.001


def encode_jpeg(img: np.ndarray, quality: int = JPEG_QUALITY) -> bytes:
    buf = io.BytesIO()
    Image.fromarray(img).save(buf, "JPEG", quality=quality)
    return buf.getvalue()


class CameraRenderer:
    """Offscreen renderer for one model camera. Use it from one thread only."""

    def __init__(self, model: mujoco.MjModel, width: int = P.CAM_IMAGE_W, height: int = P.CAM_IMAGE_H,
                 camera: str = CAMERA) -> None:
        self.renderer = mujoco.Renderer(model, height=height, width=width)
        self.camera = camera

    def render(self, data: mujoco.MjData) -> np.ndarray:
        self.renderer.update_scene(data, camera=self.camera)
        return self.renderer.render().copy()

    def jpeg(self, data: mujoco.MjData, quality: int = JPEG_QUALITY) -> bytes:
        return encode_jpeg(self.render(data), quality)

    def close(self) -> None:
        self.renderer.close()


def diagonal_fov_deg(model: mujoco.MjModel, camera: str = CAMERA) -> float:
    fovy = float(model.cam_fovy[model.camera(camera).id])
    t = math.tan(math.radians(fovy) / 2) * math.hypot(P.CAM_IMAGE_W, P.CAM_IMAGE_H) / P.CAM_IMAGE_H
    return 2 * math.degrees(math.atan(t))


def camera_pose(model: mujoco.MjModel, data: mujoco.MjData, camera: str = CAMERA):
    """Lens position in the body frame (mm) and the view axis pitch and yaw (deg)."""
    cid = model.camera(camera).id
    torso = model.body("torso").id
    rt = data.xmat[torso].reshape(3, 3)
    pos = rt.T @ (data.cam_xpos[cid] - data.xpos[torso]) / MM
    fwd = rt.T @ -data.cam_xmat[cid].reshape(3, 3)[:, 2]  # a camera looks along its -z axis
    return pos, math.degrees(math.asin(fwd[2])), math.degrees(math.atan2(fwd[1], fwd[0]))


def psnr(a: np.ndarray, b: np.ndarray) -> float:
    mse = float(np.mean((a.astype(float) - b.astype(float)) ** 2))
    return math.inf if mse == 0 else 10 * math.log10(255.0 ** 2 / mse)


async def through_pipeline(frames: list[bytes]) -> list[bytes]:
    """Publish frames into the Pi software's frame slot and read them back over /video."""
    from websockets.asyncio.client import connect

    from dog1_pi.camera import LatestFrame
    from dog1_pi.server import Bridge, start_server

    latest = LatestFrame(asyncio.get_running_loop())
    bridge = Bridge(latest, None, {"robot": "dog1", "source": "sim"})
    server = await start_server(bridge, "127.0.0.1", 0)
    port = server.sockets[0].getsockname()[1]
    got: list[bytes] = []
    try:
        async with connect(f"ws://127.0.0.1:{port}/video", max_size=1 << 23) as ws:
            for jpg in frames:
                latest.publish(jpg)
                got.append(await asyncio.wait_for(ws.recv(), 5))
    finally:
        server.close()
        await server.wait_closed()
    return got


def self_test(save: Path | None = None) -> int:
    from sim.dog1_sim import Controller

    model = M.load()
    data = mujoco.MjData(model)
    M.reset_stand(model, data)
    ctl = Controller(model, data)
    cam = CameraRenderer(model)
    raw: list[np.ndarray] = []
    times = []
    try:
        for _ in range(3):
            for _ in range(300):  # 0.3 s of trot between frames
                ctl.step(400.0, 0.0, 0.0, True)
            t0 = time.perf_counter()
            raw.append(cam.render(data))
            times.append(time.perf_counter() - t0)
        pos, pitch, yaw = camera_pose(model, data)
    finally:
        cam.close()

    img = raw[-1]
    h, w = img.shape[:2]
    fov = diagonal_fov_deg(model)
    sky = img[: h // 6].reshape(-1, 3).mean(axis=0)
    floor_px = img[int(h * 0.78): int(h * 0.97), w * 3 // 8: w * 5 // 8].astype(float)
    floor = floor_px.reshape(-1, 3).mean(axis=0)
    live = float(np.abs(raw[0].astype(float) - raw[-1].astype(float)).mean())
    fy = (h / 2) / math.tan(math.radians(float(model.cam_fovy[model.camera(CAMERA).id])) / 2)
    horizon_row = h / 2 - fy * math.tan(math.radians(-P.CAM_PITCH_DEG))
    jpegs = [encode_jpeg(r) for r in raw]
    try:
        got = asyncio.run(asyncio.wait_for(through_pipeline(jpegs), PIPELINE_TIMEOUT_S))
    except TimeoutError:
        print(f"pipeline: no answer within {PIPELINE_TIMEOUT_S:.0f} s")
        got = []
    decoded = [np.asarray(Image.open(io.BytesIO(g)).convert("RGB")) for g in got]
    if save:
        save.write_bytes(jpegs[-1])

    print(f"frame {w}x{h} {img.dtype}, render {1000 * max(times):.1f} ms max, jpeg {len(jpegs[-1])} bytes")
    print(f"camera: lens at ({pos[0]:.1f}, {pos[1]:.1f}, {pos[2]:.1f}) mm body frame, pitch {pitch:+.2f} deg, "
          f"yaw {yaw:+.2f} deg, diagonal FOV {fov:.2f} deg; horizon expected at row {horizon_row:.0f}")
    print(f"sky mean RGB {np.round(sky, 1)}, floor mean RGB {np.round(floor, 1)} (std {floor_px.std():.1f}), "
          f"frame-to-frame change {live:.2f}")
    print(f"pipeline: {len(got)} frames over /video, PSNR vs render "
          f"{min((psnr(d, r) for d, r in zip(decoded, raw)), default=0.0):.1f} dB")
    trot_body_z = (P.CAM_MOUNT_X, P.CAM_MOUNT_Y, P.CAM_MOUNT_Z)
    checks = {
        f"frame is {P.CAM_IMAGE_W}x{P.CAM_IMAGE_H} RGB": img.shape == (P.CAM_IMAGE_H, P.CAM_IMAGE_W, 3)
        and img.dtype == np.uint8,
        f"diagonal FOV within 0.5 deg of {P.CAM_FOV_DIAG_DEG:.0f}": abs(fov - P.CAM_FOV_DIAG_DEG) <= 0.5,
        "lens at the spec mount (within 0.1 mm)": float(np.abs(pos - np.array(trot_body_z)).max()) <= 0.1,
        f"view axis pitched {P.CAM_PITCH_DEG:.0f} deg, straight ahead": abs(pitch - P.CAM_PITCH_DEG) <= 0.1
        and abs(yaw) <= 0.1,
        "image has content": float(img.std()) > 10.0,
        "sky at the top of the frame": sky[2] > sky[0] + 10.0,
        "floor in the lower centre": floor[2] <= floor[0] + 3.0 and floor_px.std() > 3.0,
        "view changes while the robot trots": live > 0.5,
        "frames arrive unchanged over /video": got == jpegs,
        f"decoded frames are {P.CAM_IMAGE_W}x{P.CAM_IMAGE_H}": bool(decoded)
        and all(d.shape == img.shape for d in decoded),
        "JPEG PSNR vs render >= 28 dB": bool(decoded) and all(psnr(d, r) >= 28.0 for d, r in zip(decoded, raw)),
    }
    for name, ok in checks.items():
        print(f"check {name}: {'pass' if ok else 'FAIL'}")
    ok = all(checks.values())
    print("OK" if ok else "FAILED")
    return 0 if ok else 1


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--test", action="store_true", help="run the camera and pipeline checks")
    ap.add_argument("--save", type=Path, help="write the last test frame as JPEG here")
    args = ap.parse_args(argv)
    if not args.test:
        ap.print_help()
        return 0
    return self_test(args.save)


if __name__ == "__main__":
    sys.exit(main())
