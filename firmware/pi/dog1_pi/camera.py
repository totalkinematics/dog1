"""Frame sources and the latest-frame slot (decisions D25).

A source calls publish(jpeg_bytes) from its own thread. LatestFrame keeps only
the newest frame, so a slow client skips frames instead of queueing them and
memory stays flat.
"""

from __future__ import annotations

import asyncio
import io
import threading
import time
from typing import Callable

from . import config

Publish = Callable[[bytes], None]


class LatestFrame:
    def __init__(self, loop: asyncio.AbstractEventLoop) -> None:
        self._loop = loop
        self._frame = b""
        self._seq = 0
        self._event = asyncio.Event()
        # The newest frame from the source thread, and whether a wakeup for it is pending: one slot and at most
        # one wakeup, so a stalled loop holds one JPEG, not one per frame (Neon review 2026-12-02, minor).
        self._lock = threading.Lock()
        self._pending: bytes | None = None
        self._scheduled = False

    def publish(self, jpeg: bytes) -> None:
        """Thread-safe. Dropped silently once the event loop has closed."""
        with self._lock:
            self._pending = jpeg
            if self._scheduled:
                return
            self._scheduled = True
        try:
            self._loop.call_soon_threadsafe(self._set)
        except RuntimeError:
            with self._lock:
                self._scheduled = False

    def _set(self) -> None:
        with self._lock:
            jpeg, self._pending = self._pending, None
            self._scheduled = False
        if jpeg is None:
            return
        self._frame = jpeg
        self._seq += 1
        event, self._event = self._event, asyncio.Event()
        event.set()

    async def next(self, after: int) -> tuple[int, bytes]:
        """The newest frame with a sequence number above `after`."""
        while self._seq <= after:
            await self._event.wait()
        return self._seq, self._frame


class SyntheticSource:
    """Test pattern (gradient, moving bar, frame counter) for running without a camera."""

    def __init__(self, publish: Publish, width: int = config.FRAME_WIDTH, height: int = config.FRAME_HEIGHT,
                 fps: float = config.FRAME_RATE, quality: int = config.SYNTHETIC_JPEG_QUALITY) -> None:
        self._publish = publish
        self._size = (width, height)
        self._period = 1.0 / fps
        self._quality = quality
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name="synthetic-camera", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def _run(self) -> None:
        from PIL import Image, ImageDraw

        w, h = self._size
        ramp = Image.linear_gradient("L").resize((w, h))
        base = Image.merge("RGB", (ramp, ramp.transpose(Image.Transpose.ROTATE_180), Image.new("L", (w, h), 90)))
        n = 0
        due = time.monotonic()
        while not self._stop.is_set():
            img = base.copy()
            draw = ImageDraw.Draw(img)
            x = (n * 8) % w
            draw.rectangle((x, 0, x + 40, h), fill=(255, 255, 255))
            draw.text((20, 20), f"dog1 synthetic frame {n}", fill=(0, 0, 0))
            buf = io.BytesIO()
            img.save(buf, "JPEG", quality=self._quality)
            self._publish(buf.getvalue())
            n += 1
            due += self._period
            delay = due - time.monotonic()
            if delay > 0:
                self._stop.wait(delay)
            else:
                due = time.monotonic()


class PiCameraSource:
    """Camera Module 3 Wide on the Pi 4's 15-pin CSI port. Frames are JPEG-encoded
    by the Pi 4's hardware encoder (picamera2 MJPEGEncoder over V4L2 M2M)."""

    def __init__(self, publish: Publish, width: int = config.FRAME_WIDTH, height: int = config.FRAME_HEIGHT,
                 fps: float = config.FRAME_RATE) -> None:
        self._publish = publish
        self._size = (width, height)
        self._fps = float(fps)
        self._cam = None

    def start(self) -> None:
        from picamera2 import Picamera2
        from picamera2.encoders import MJPEGEncoder, Quality
        from picamera2.outputs import Output

        publish = self._publish

        class _Out(Output):
            def outputframe(self, frame, *args, **kwargs):  # signature differs across picamera2 versions
                publish(bytes(frame))

        cam = Picamera2()
        try:
            cfg = cam.create_video_configuration(
                main={"size": self._size, "format": "YUV420"},
                sensor={"output_size": config.SENSOR_OUTPUT_SIZE},
                buffer_count=config.CAMERA_BUFFERS,
                controls={"FrameRate": self._fps},
            )
            cam.configure(cfg)
            try:
                from libcamera import controls

                cam.set_controls({"AfMode": controls.AfModeEnum.Continuous})
            except Exception:  # fixed-focus module or older libcamera: run without autofocus
                pass
            cam.start_recording(MJPEGEncoder(), _Out(), quality=Quality.MEDIUM)
        except Exception:
            cam.close()
            raise
        self._cam = cam

    def stop(self) -> None:
        if self._cam is not None:
            cam, self._cam = self._cam, None
            try:
                cam.stop_recording()
            finally:
                cam.close()
