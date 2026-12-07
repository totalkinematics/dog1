"""WebSocket server: /video streams JPEG frames, /control bridges the app to the
Teensy (decisions D25).

The first /control client is the driver; later ones only receive telemetry until
they explicitly stop/take over or reconnect after the driver disconnects (passive
viewers are never auto-promoted on disconnect, so an armed robot enters D22
Holding instead of limp Idle). With a token set, a client that does not send it
as ?token= is refused at the handshake, on both paths (D41). The bridge never makes commands of its own: if
the app or the Wi-Fi drops, commands stop and the Teensy holds within its
300 ms watchdog (D22).

The tty is non-blocking. Commands queue and drain as it takes them, whole frames
only; consecutive commands with the same flags collapse to the newest, so every
change of the enable or clear bit reaches the Teensy in order and a disarm is
never dropped. A lost link (end of file, a read error) is dropped and reopened
(Neon review 2026-12-02, C30).
"""

from __future__ import annotations

import asyncio
import hmac
import json
import logging
import os
import time
from collections import deque
from http import HTTPStatus
from urllib.parse import parse_qs, urlsplit

from websockets.asyncio.server import ServerConnection, broadcast, serve
from websockets.exceptions import ConnectionClosed

from . import config
from .camera import LatestFrame
from .link import FLAG_ENABLE, FLAG_RESUME, SlipDecoder, Telemetry
from .protocol import command_from_json

log = logging.getLogger("dog1_pi")


TX_MAX = 32          # queued commands; only alternating flags can fill it, and the newest is always kept
RECONNECT_MAX_S = 5.0
DEMOTED_GRACE_S = 0.5  # ten command periods: a demoted app stops sending once its hello arrives
WRITE_BUFFER_MAX = 256 * 1024  # a client with this much telemetry unsent is skipped until it catches up (M25)
LOOPBACK_HOSTS = {"127.0.0.1", "localhost", "::1"}


class Bridge:
    def __init__(self, frames: LatestFrame, serial_fd: int | None, info: dict, token: str | None = None,
                 reopen=None) -> None:
        self.frames = frames
        self.token = token
        self.fd = serial_fd
        self.info = dict(info)
        self.decoder = SlipDecoder()
        self.controls: set[ServerConnection] = set()
        self.driver: ServerConnection | None = None
        self.seq = 0
        self.stats = {"commands": 0, "rejected": 0, "telemetry": 0, "write_errors": 0, "collapsed": 0,
                      "link_lost": 0}
        self.reopen = reopen      # returns a new fd for the link after it is lost; None: stay down
        self.reconnect_s = 0.5
        self.loop: asyncio.AbstractEventLoop | None = None
        self.tx: deque[tuple[int, bytes]] = deque()  # (flags, frame) not yet started
        self.tx_buf = bytearray()                    # the rest of the frame being written
        self._writer = False
        self._retry: asyncio.TimerHandle | None = None
        self._demoted: tuple[ServerConnection | None, float] = (None, 0.0)

    def attach(self, loop: asyncio.AbstractEventLoop) -> None:
        self.loop = loop
        if self.fd is not None:
            loop.add_reader(self.fd, self._on_serial)

    def detach(self, loop: asyncio.AbstractEventLoop) -> None:
        if self._retry is not None:
            self._retry.cancel()
            self._retry = None
        if self.fd is not None:
            loop.remove_reader(self.fd)
            if self._writer:
                loop.remove_writer(self.fd)
                self._writer = False

    def _on_serial(self) -> None:
        try:
            data = os.read(self.fd, 4096)
        except (BlockingIOError, InterruptedError):
            return
        except OSError as e:
            self._lost(f"read failed: {e}")
            return
        if not data:  # end of file: left registered, the reader would be called without end
            self._lost("end of file")
            return
        for packet in self.decoder.feed(data):
            t = Telemetry.decode(packet)
            if t is None:
                continue
            self.stats["telemetry"] += 1
            broadcast(self._readers(), json.dumps(t.to_json()))

    def _readers(self) -> list:
        """The /control clients keeping up: telemetry is not queued without bound for one that stopped reading
        (Neon review 2026-12-02, M25)."""
        out = []
        for c in self.controls:
            t = getattr(c, "transport", None)
            if t is None or t.get_write_buffer_size() < WRITE_BUFFER_MAX:
                out.append(c)
        return out

    def _lost(self, why: str) -> None:
        """Drop the link: no reader or writer left on it, nothing stale queued; reopen it if we can."""
        log.warning("serial link lost (%s)", why)
        self.stats["link_lost"] += 1
        fd, self.fd = self.fd, None
        if fd is not None:
            if self.loop is not None:
                self.loop.remove_reader(fd)
                if self._writer:
                    self.loop.remove_writer(fd)
            try:
                os.close(fd)
            except OSError:
                pass
        self._writer = False
        self.tx.clear()
        self.tx_buf.clear()
        self.decoder = SlipDecoder()
        if self.reopen is not None and self.loop is not None and self._retry is None:
            self._retry = self.loop.call_later(self.reconnect_s, self._try_reopen, self.reconnect_s)

    def _try_reopen(self, delay: float) -> None:
        self._retry = None
        try:
            fd = self.reopen()
        except Exception as e:  # noqa: BLE001 - any failure to open (missing tty, termios) is retried
            delay = min(2 * delay, RECONNECT_MAX_S)
            log.warning("serial link still down (%s); again in %.1f s", e, delay)
            self._retry = self.loop.call_later(delay, self._try_reopen, delay)
            return
        self.fd = fd
        self.loop.add_reader(fd, self._on_serial)
        log.info("serial link back")

    def _write(self, data: bytes, flags: int) -> None:
        if self.fd is None:
            self.stats["write_errors"] += 1
            return
        if self.tx and self.tx[-1][0] == flags:
            self.tx[-1] = (flags, data)  # same bits: only the newest command matters
            self.stats["collapsed"] += 1
        else:
            self.tx.append((flags, data))
            while len(self.tx) > TX_MAX:
                self.tx.popleft()
        self._flush()

    def _flush(self) -> None:
        """Write as much as the tty takes, whole frames in order; wait for it to drain for the rest."""
        if self.fd is None:
            return
        try:
            while True:
                if not self.tx_buf:
                    if not self.tx:
                        break
                    self.tx_buf += self.tx.popleft()[1]
                n = os.write(self.fd, self.tx_buf)
                if n <= 0:
                    break
                del self.tx_buf[:n]
        except (BlockingIOError, InterruptedError):
            pass
        except OSError as e:
            self._lost(f"write failed: {e}")
            return
        pending = bool(self.tx_buf or self.tx)
        if self.loop is None:
            return
        if pending and not self._writer:
            self.loop.add_writer(self.fd, self._flush)
            self._writer = True
        elif not pending and self._writer:
            self.loop.remove_writer(self.fd)
            self._writer = False

    def check_token(self, connection: ServerConnection, request):
        if self.token is None:
            # Loopback with no token: a web page open in the operator's browser could otherwise open /control.
            # Browsers always send Origin; refuse one that is not loopback (Neon review 2026-12-02, M25).
            origin = request.headers.get("Origin")
            if origin is not None:
                try:
                    parts = urlsplit(origin)
                    host = parts.hostname
                    _ = parts.port
                except ValueError:
                    host = None
                if host not in LOOPBACK_HOSTS:
                    return connection.respond(HTTPStatus.FORBIDDEN, "origin not allowed without a token\n")
            return None
        try:
            query = urlsplit(request.path).query
        except ValueError:
            query = ""
        sent = parse_qs(query).get("token", [""])[0]
        if hmac.compare_digest(sent.encode(), self.token.encode()):
            return None
        return connection.respond(HTTPStatus.FORBIDDEN, "token required\n")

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

    def _hello(self, driver: bool, has_driver: bool) -> str:
        return json.dumps({"type": "hello", **self.info, "driver": driver, "has_driver": has_driver})

    async def _control(self, ws: ServerConnection) -> None:
        became_driver = self.driver is None
        if became_driver:
            self.driver = ws
        other_viewers = list(self.controls) if became_driver and self.controls else []
        self.controls.add(ws)
        try:
            # Queue both hellos synchronously without yielding, matching _take_over() and finally:,
            # so a concurrent viewer Disarm can never invert driver state across clients (NEON-R2-2).
            broadcast([ws], self._hello(self.driver is ws, self.driver is not None))
            if other_viewers:
                broadcast(other_viewers, self._hello(False, True))
            async for message in ws:
                if not isinstance(message, str):
                    self.stats["rejected"] += 1
                    continue
                try:
                    cmd = command_from_json(json.loads(message), self.seq)
                except (ValueError, TypeError, OverflowError, RecursionError):
                    self.stats["rejected"] += 1
                    continue
                viewer = self.driver is not ws
                if viewer and cmd.flags & (FLAG_ENABLE | FLAG_RESUME):
                    continue  # a viewer cannot drive or resume Holding
                if not viewer and cmd.flags & FLAG_ENABLE:
                    # Once the new driver arms, the old one's stop must take over again, or the new driver's next
                    # enable re-arms on the supervisor's edge (Neon re-check 2026-12-02, dog1-code-7 R1).
                    self._demoted = (None, 0.0)
                # Any client can stop. The stop reaches the tty before anything awaits, so a driver that stopped
                # reading cannot hold it up (Neon re-check 2026-12-02, dog1-code-4 F2).
                self.seq = (self.seq + 1) & 0xFF
                self._write(cmd.encode(), cmd.flags)
                self.stats["commands"] += 1
                if viewer and not self._just_demoted(ws):
                    # The stop makes it the driver, so the old driver's next enable cannot re-arm on the edge the
                    # supervisor arms on (Neon review 2026-12-02, M25).
                    self._take_over(ws)
        finally:
            self.controls.discard(ws)
            if self._demoted[0] is ws:
                self._demoted = (None, 0.0)
            if self.driver is ws:
                self.driver = None
                # Do NOT auto-promote a passive viewer: its disarmed keepalive would send enable=False within
                # 50 ms and drop an armed robot to limp Idle instead of D22 closed-loop Holding (NEON-4).
                if self.controls:
                    broadcast(list(self.controls), self._hello(False, False))

    def _just_demoted(self, ws: ServerConnection) -> bool:
        """A driver that has just lost the link to another client's stop still has its own disarmed commands in
        flight; they reach the Teensy but do not take the link back (Neon re-check 2026-12-02, dog1-code-4 F5)."""
        old, at = self._demoted
        return old is ws and time.monotonic() - at < DEMOTED_GRACE_S

    def _take_over(self, ws: ServerConnection) -> None:
        """Make ws the driver and tell all clients. broadcast queues without waiting for any to read it."""
        old, self.driver = self.driver, ws
        self._demoted = (old, time.monotonic())
        for c, driving in ((old, False), (ws, True)):
            if c is not None:
                broadcast([c], self._hello(driving, True))
        others = [c for c in self.controls if c not in (old, ws)]
        if others:
            broadcast(others, self._hello(False, True))


async def start_server(bridge: Bridge, host: str, port: int):
    """Attach the serial reader and start serving. Port 0 picks a free port."""
    bridge.attach(asyncio.get_running_loop())
    return await serve(bridge.handler, host, port, process_request=bridge.check_token,
                       max_size=config.MAX_MESSAGE_BYTES, compression=None)
