"""WebSocket server: /video streams JPEG frames, /control bridges the app to the
Teensy (decisions D25).

The first /control client is the driver; later ones only receive telemetry
until the driver disconnects. The bridge never makes commands of its own: if
the app or the Wi-Fi drops, commands stop and the Teensy holds within its
300 ms watchdog (D22).
"""

from __future__ import annotations

import asyncio
import json
import logging
import os

from websockets.asyncio.server import ServerConnection, broadcast, serve
from websockets.exceptions import ConnectionClosed

from . import config
from .camera import LatestFrame
from .link import SlipDecoder, Telemetry
from .protocol import command_from_json

log = logging.getLogger("dog1_pi")


class Bridge:
    def __init__(self, frames: LatestFrame, serial_fd: int | None, info: dict) -> None:
        self.frames = frames
        self.fd = serial_fd
        self.info = dict(info)
        self.decoder = SlipDecoder()
        self.controls: set[ServerConnection] = set()
        self.driver: ServerConnection | None = None
        self.seq = 0
        self.stats = {"commands": 0, "rejected": 0, "telemetry": 0, "write_errors": 0}

    def attach(self, loop: asyncio.AbstractEventLoop) -> None:
        if self.fd is not None:
            loop.add_reader(self.fd, self._on_serial)

    def detach(self, loop: asyncio.AbstractEventLoop) -> None:
        if self.fd is not None:
            loop.remove_reader(self.fd)

    def _on_serial(self) -> None:
        try:
            data = os.read(self.fd, 4096)
        except (BlockingIOError, InterruptedError):
            return
        except OSError as e:
            log.warning("serial read failed: %s", e)
            return
        for packet in self.decoder.feed(data):
            t = Telemetry.decode(packet)
            if t is None:
                continue
            self.stats["telemetry"] += 1
            broadcast(self.controls, json.dumps(t.to_json()))

    def _write(self, data: bytes) -> None:
        if self.fd is None:
            return
        try:
            os.write(self.fd, data)
        except OSError:
            self.stats["write_errors"] += 1

    async def handler(self, ws: ServerConnection) -> None:
        path = ws.request.path.split("?", 1)[0]
        try:
            if path == "/video":
                await self._video(ws)
            elif path == "/control":
                await self._control(ws)
            else:
                await ws.close(1008, "unknown path")
        except ConnectionClosed:
            pass

    async def _video(self, ws: ServerConnection) -> None:
        # Wait for the next frame or the client going away, whichever comes first.
        # Waiting on frames alone leaves the handler stuck forever once frames stop,
        # and that blocks server shutdown (found by the D30 camera test).
        closed = asyncio.ensure_future(ws.wait_closed())
        seq = 0
        try:
            while True:
                nxt = asyncio.ensure_future(self.frames.next(seq))
                done, _ = await asyncio.wait({nxt, closed}, return_when=asyncio.FIRST_COMPLETED)
                if nxt not in done:
                    nxt.cancel()
                    return
                seq, frame = nxt.result()
                await ws.send(frame)
        finally:
            closed.cancel()

    async def _control(self, ws: ServerConnection) -> None:
        if self.driver is None:
            self.driver = ws
        self.controls.add(ws)
        try:
            await ws.send(json.dumps({"type": "hello", **self.info, "driver": self.driver is ws}))
            async for message in ws:
                if self.driver is not ws or not isinstance(message, str):
                    continue
                try:
                    cmd = command_from_json(json.loads(message), self.seq)
                except ValueError:
                    self.stats["rejected"] += 1
                    continue
                self.seq = (self.seq + 1) & 0xFF
                self._write(cmd.encode())
                self.stats["commands"] += 1
        finally:
            self.controls.discard(ws)
            if self.driver is ws:
                self.driver = None


async def start_server(bridge: Bridge, host: str, port: int):
    """Attach the serial reader and start serving. Port 0 picks a free port."""
    bridge.attach(asyncio.get_running_loop())
    return await serve(bridge.handler, host, port, max_size=config.MAX_MESSAGE_BYTES, compression=None)
