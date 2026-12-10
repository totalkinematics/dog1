"""python -m dog1_pi [--source pi|synthetic] [--serial auto|PATH|none] [--port N] [--token-file PATH]"""

from __future__ import annotations

import argparse
import asyncio
import logging
import math
import os
import signal
from pathlib import Path

from . import config
from .camera import LatestFrame, PiCameraSource, SyntheticSource
from .serial_port import find_uart3, open_serial
from .server import Bridge, start_server

log = logging.getLogger("dog1_pi")


def parse(argv=None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(prog="dog1_pi", description="dog1 camera streamer and Teensy bridge")
    ap.add_argument("--source", choices=("pi", "synthetic"), default="pi")
    ap.add_argument("--serial", default="auto", help="auto (UART3), a tty path, or none")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=config.STREAM_PORT)
    ap.add_argument("--width", type=int, default=config.FRAME_WIDTH)
    ap.add_argument("--height", type=int, default=config.FRAME_HEIGHT)
    ap.add_argument("--fps", type=float, default=config.FRAME_RATE, help="camera frames per second (0: none)")
    ap.add_argument("--token-file", help="clients must send this file's token as ?token= (setup_pi.sh writes one)")
    args = ap.parse_args(argv)
    if isinstance(args.width, bool) or not isinstance(args.width, int) or args.width <= 0:
        ap.error(f"--width must be a positive integer, got {args.width!r}")
    if isinstance(args.height, bool) or not isinstance(args.height, int) or args.height <= 0:
        ap.error(f"--height must be a positive integer, got {args.height!r}")
    if (
        isinstance(args.fps, bool)
        or not math.isfinite(args.fps)
        or args.fps < 0
        or (args.fps > 0 and not math.isfinite(1.0 / args.fps))
    ):
        ap.error(f"--fps must be a finite number >= 0 with finite frame period, got {args.fps!r}")
    return args


LOOPBACK = ("127.0.0.1", "::1", "localhost")


def load_token(args: argparse.Namespace) -> str | None:
    """The token, or None on a loopback address. Anything that can reach the port could otherwise arm the
    robot, from any device or any web page on the network (D41)."""
    if args.token_file:
        token = Path(args.token_file).read_text().strip()
        if not token:
            raise SystemExit(f"{args.token_file} is empty")
        return token
    if args.host not in LOOPBACK:
        raise SystemExit(f"refusing to serve the robot's controls on {args.host} without --token-file")
    return None


async def amain(args: argparse.Namespace) -> None:
    token = load_token(args)
    loop = asyncio.get_running_loop()
    frames = LatestFrame(loop)
    cls = PiCameraSource if args.source == "pi" else SyntheticSource
    source = None
    fd = None
    reopen = None
    bridge = None
    server = None
    source_started = False
    stop_fut: asyncio.Future[None] = loop.create_future()

    def _request_stop() -> None:
        if not stop_fut.done():
            stop_fut.set_result(None)

    installed_signals: list[signal.Signals] = []
    for sig in (signal.SIGTERM, signal.SIGINT):
        try:
            loop.add_signal_handler(sig, _request_stop)
            installed_signals.append(sig)
        except (NotImplementedError, RuntimeError):
            pass
    try:
        if args.serial != "none":
            path = find_uart3() if args.serial == "auto" else args.serial
            fd = open_serial(path, config.LINK_BAUD)
            log.info("Teensy link on %s at %d baud", path, config.LINK_BAUD)

            def reopen() -> int:  # after the link is lost (a USB lead out, a Teensy reset)
                return open_serial(find_uart3() if args.serial == "auto" else args.serial, config.LINK_BAUD)

        # Start the camera before binding the WebSocket server so early clients receive accurate
        # hello.video status with zero startup race (I-17), while still degrading gracefully to
        # /control-only if camera initialization fails (OPUS-R21-1).
        if not isinstance(args.fps, bool) and args.fps == 0:
            pass
        else:
            try:
                source = cls(frames.publish, args.width, args.height, args.fps)
                source.start()
                source_started = True
            except Exception as exc:
                # Degrade gracefully when the camera fails to start so /control, telemetry, and Disarm stay up (OPUS-R21-1).
                log.warning("camera failed to start (%s); serving /control without video", exc)
        bridge = Bridge(frames, fd, {"robot": "dog1", "source": args.source, "video": source_started}, token, reopen=reopen)
        server = await start_server(bridge, args.host, args.port)
        if not isinstance(args.fps, bool) and args.fps == 0:
            log.info("video disabled (--fps 0); serving ws://%s:%d/control only", args.host, args.port)
        elif source_started:
            log.info("serving ws://%s:%d/video and /control (%dx%d at %g fps)",
                     args.host, args.port, args.width, args.height, args.fps)
        else:
            log.info("serving ws://%s:%d/control only (camera unavailable)", args.host, args.port)
        await stop_fut
    finally:
        for sig in installed_signals:
            try:
                loop.remove_signal_handler(sig)
            except (NotImplementedError, RuntimeError):
                pass
        if server is not None:
            server.close()
            await server.wait_closed()
        if bridge is not None:
            bridge.detach(loop)
        elif fd is not None:
            try:
                os.close(fd)
            except OSError:
                pass
        if source_started and source is not None:
            source.stop()


def main(argv=None) -> None:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    try:
        asyncio.run(amain(parse(argv)))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
