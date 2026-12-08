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
from .link import (
    ACK_CMD_VALID, ACK_SYNC_VALID, FLAG_CLEAR_FAULT, FLAG_ENABLE, FLAG_RESUME,
    SlipDecoder, Sync, Telemetry,
)
from .protocol import command_from_json, command_seq_from_json, sync_seq_from_json

log = logging.getLogger("dog1_pi")


TX_MAX = 32          # queued commands; only alternating flags can fill it, and the newest is always kept
_SYNC_TX_KEY = -1    # distinct from Command flags (0..7) so Sync never collapses with Command
_ACK_WINDOW_MAX = 253  # <= 253 so in-flight 8-bit UART seqs are unique and never collide with stale/last Teensy acks
RECONNECT_MAX_S = 5.0
DEMOTED_GRACE_S = 0.5  # ten command periods: a demoted app stops sending once its hello arrives
# Below websockets' 32 KiB write_limit so telemetry never triggers pause_writing() and keepalive pings
# still time out on a silent/vanished Wi-Fi peer instead of parking in drain() until TCP timeout (M25, PI-MAJ-1).
WRITE_BUFFER_MAX = 16 * 1024
# /video queues at most one JPEG at a time (dropping newer frames while wbuf > 0) and keeps the transport
# high-water limit at least VIDEO_WRITE_HEADROOM above that single frame so a stalled /video peer never
# trips pause_writing() -> drain() deadlock in keepalive() or server.wait_closed() (NEON-R17-1).
VIDEO_WRITE_BUFFER_MIN = 256 * 1024
VIDEO_WRITE_HEADROOM = 64 * 1024
PING_INTERVAL_S = 5.0
PING_TIMEOUT_S = 5.0
CLOSE_TIMEOUT_S = 2.0
LOOPBACK_HOSTS = {"127.0.0.1", "localhost", "::1"}


class _NonBlockingServerConnection(ServerConnection):
    """Abort any transport that trips pause_writing() so protocol-layer RFC 6455 PONG
    replies or stalled writes can never wedge keepalive() or server.wait_closed() in
    drain() or grow user-space write buffers without bound (CARBON-R18-1)."""

    def __init__(self, *args, **kwargs) -> None:
        super().__init__(*args, **kwargs)
        self._aborting = False

    def _abort_stalled(self) -> None:
        if self._aborting:
            return
        t = getattr(self, "transport", None)
        if t is None:
            return
        self._aborting = True
        if hasattr(t, "pause_reading") and not t.is_closing():
            t.pause_reading()
        self.loop.call_soon(t.abort)

    def pause_writing(self) -> None:
        super().pause_writing()
        self._abort_stalled()

    def send_data(self) -> None:
        if self.paused or self._aborting:
            # Drain protocol.bytes_to_send so unsent PONGs do not accumulate in user space.
            self.protocol.data_to_send()
            self._abort_stalled()
            return
        for data in self.protocol.data_to_send():
            if self.paused or self._aborting:
                self._abort_stalled()
                return
            if data:
                self.transport.write(data)
            else:
                if self.transport.can_write_eof():
                    if self.debug:
                        self.logger.debug("x half-closing TCP connection")
                    try:
                        self.transport.write_eof()
                    except Exception:  # pragma: no cover
                        pass
                else:  # pragma: no cover
                    if self.debug:
                        self.logger.debug("x closing TCP connection")
                    self.transport.close()


class Bridge:
    def __init__(self, frames: LatestFrame, serial_fd: int | None, info: dict, token: str | None = None,
                 reopen=None, owns_fd: bool = True) -> None:
        if token is not None and not token:
            raise ValueError("token must be None or a non-empty string")
        self.frames = frames
        self.token = token
        self.fd = serial_fd
        self.owns_fd = owns_fd
        self.info = dict(info)
        self.info.setdefault("video", True)
        self.decoder = SlipDecoder()
        self.controls: set[ServerConnection] = set()
        self.driver: ServerConnection | None = None
        self.seq = 0
        self.sync_seq = 0
        self._cmd_inflight: deque[tuple[int, int | None]] = deque()
        self._last_uart_cmd_ack: int | None = None
        self._stale_cmd_ack: int | None = None
        self._cmd_acked: int | None = None
        self._sync_inflight: deque[tuple[int, int | None]] = deque()
        self._last_uart_sync_ack: int | None = None
        self._stale_sync_ack: int | None = None
        self._sync_acked: int | None = None
        self.stats = {"commands": 0, "rejected": 0, "telemetry": 0, "write_errors": 0, "collapsed": 0,
                      "link_lost": 0}
        self.reopen = reopen      # returns a new fd for the link after it is lost; None: stay down
        self.reconnect_s = 0.5
        self.loop: asyncio.AbstractEventLoop | None = None
        self.tx: deque[tuple[int, bytes]] = deque()  # (flags, frame) not yet started
        self._tx_seqs: deque[int | None] = deque()   # parallel UART seq for each queued frame in self.tx
        self._tx_pending_seq: int | None = None
        self.tx_buf = bytearray()                    # the rest of the frame being written
        self._reader = False
        self._writer = False
        self._retry: asyncio.TimerHandle | None = None
        self._demoted: dict[ServerConnection, float] = {}

    def attach(self, loop: asyncio.AbstractEventLoop) -> None:
        self.loop = loop
        if self.fd is not None:
            loop.add_reader(self.fd, self._on_serial)
            self._reader = True

    def detach(self, loop: asyncio.AbstractEventLoop) -> None:
        if self._retry is not None:
            self._retry.cancel()
            self._retry = None
        fd, self.fd = self.fd, None
        if fd is not None:
            if self._reader:
                loop.remove_reader(fd)
                self._reader = False
            if self._writer:
                loop.remove_writer(fd)
                self._writer = False
            if self.owns_fd:
                try:
                    os.close(fd)
                except OSError:
                    pass
        self.tx.clear()
        self._tx_seqs.clear()
        self.tx_buf.clear()
        self._reset_acks()
        self.loop = None

    def _reset_acks(self) -> None:
        # Preserve the last observed raw Teensy ack byte as stale across driver changes,
        # disconnects, and serial loss/reopen so unapplied commands never wrap onto and alias it
        # (OPUS-R27-2, CARBON-R27-3, NEON-R27-3).
        if self._last_uart_cmd_ack is not None:
            self._stale_cmd_ack = self._last_uart_cmd_ack
        if self._last_uart_sync_ack is not None:
            self._stale_sync_ack = self._last_uart_sync_ack
        self._cmd_inflight.clear()
        self._last_uart_cmd_ack = None
        self._cmd_acked = None
        self._sync_inflight.clear()
        self._last_uart_sync_ack = None
        self._sync_acked = None

    @staticmethod
    def _next_uart_seq(cur: int, *avoid: int | None) -> int:
        seq = cur & 0xFF
        while seq in avoid:
            seq = (seq + 1) & 0xFF
        return seq

    @staticmethod
    def _record_inflight(queue: deque[tuple[int, int | None]], uart_seq: int, client_seq: int | None) -> None:
        while len(queue) >= _ACK_WINDOW_MAX:
            queue.popleft()
        queue.append((uart_seq & 0xFF, client_seq))

    @staticmethod
    def _evict_inflight(queue: deque[tuple[int, int | None]], uart_seq: int) -> None:
        target = uart_seq & 0xFF
        for i, (u_seq, _) in enumerate(queue):
            if u_seq == target:
                del queue[i]
                return

    @staticmethod
    def _resolve_ack(
        valid: bool,
        uart_ack: int,
        queue: deque[tuple[int, int | None]],
        last_uart: int | None,
        acked: int | None,
        stale_uart: int | None,
    ) -> tuple[int | None, int | None, int | None]:
        if not valid:
            return None, None, None
        if last_uart is not None and uart_ack == last_uart:
            return last_uart, acked, stale_uart
        if stale_uart is not None and uart_ack == stale_uart:
            return uart_ack, acked, stale_uart
        match_idx: int | None = None
        for i, (u_seq, _) in enumerate(queue):
            if u_seq == uart_ack:
                match_idx = i
                break
        if match_idx is None:
            # Unmatched valid Teensy ack (e.g. pre-restart / pre-takeover frame): latch it as the
            # stale baseline so new commands/syncs skip it and never alias it (CARBON-R27-3, OPUS-R27-2).
            return uart_ack, acked, uart_ack
        new_acked = acked
        for _ in range(match_idx + 1):
            _, c_seq = queue.popleft()
            if c_seq is not None:
                new_acked = c_seq
        return uart_ack, new_acked, None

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
            self._last_uart_cmd_ack, self._cmd_acked, self._stale_cmd_ack = self._resolve_ack(
                bool(t.ack_flags & ACK_CMD_VALID), t.cmd_ack,
                self._cmd_inflight, self._last_uart_cmd_ack, self._cmd_acked, self._stale_cmd_ack,
            )
            self._last_uart_sync_ack, self._sync_acked, self._stale_sync_ack = self._resolve_ack(
                bool(t.ack_flags & ACK_SYNC_VALID), t.sync_ack,
                self._sync_inflight, self._last_uart_sync_ack, self._sync_acked, self._stale_sync_ack,
            )
            broadcast(self._readers(), json.dumps(t.to_json(ack=self._cmd_acked, sync_ack=self._sync_acked)))

    def _readers(self) -> list:
        """The /control clients keeping up: telemetry is not queued without bound for one that stopped reading
        (Neon review 2026-12-02, M25)."""
        out = []
        for c in self.controls:
            if getattr(c, "paused", False) or getattr(c, "_aborting", False):
                continue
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
                if self._reader:
                    self.loop.remove_reader(fd)
                if self._writer:
                    self.loop.remove_writer(fd)
            if self.owns_fd:
                try:
                    os.close(fd)
                except OSError:
                    pass
        self._reader = False
        self._writer = False
        self.tx.clear()
        self._tx_seqs.clear()
        self.tx_buf.clear()
        self._reset_acks()
        self.decoder = SlipDecoder()
        if self.reopen is not None and self.loop is not None and self._retry is None:
            self._retry = self.loop.call_later(self.reconnect_s, self._try_reopen, self.reconnect_s)

    def _try_reopen(self, delay: float) -> None:
        self._retry = None
        if self.loop is None:
            return
        try:
            fd = self.reopen()
        except Exception as e:  # noqa: BLE001 - any failure to open (missing tty, termios) is retried
            delay = min(2 * delay, RECONNECT_MAX_S)
            log.warning("serial link still down (%s); again in %.1f s", e, delay)
            self._retry = self.loop.call_later(delay, self._try_reopen, delay)
            return
        self._reset_acks()
        self.fd = fd
        self.owns_fd = True
        self.loop.add_reader(fd, self._on_serial)
        self._reader = True
        log.info("serial link back")

    def _write(self, data: bytes, flags: int) -> None:
        uart_seq = self._tx_pending_seq
        self._tx_pending_seq = None
        if self.fd is None:
            self.stats["write_errors"] += 1
            return
        if self.tx and self.tx[-1][0] == flags:
            old_flags = self.tx[-1][0]
            old_seq = self._tx_seqs[-1] if self._tx_seqs else None
            if old_seq is not None:
                self._evict_inflight(
                    self._sync_inflight if old_flags == _SYNC_TX_KEY else self._cmd_inflight,
                    old_seq,
                )
            self.tx[-1] = (flags, data)  # same bits: only the newest command matters
            if self._tx_seqs:
                self._tx_seqs[-1] = uart_seq
            self.stats["collapsed"] += 1
        else:
            self.tx.append((flags, data))
            self._tx_seqs.append(uart_seq)
            while len(self.tx) > TX_MAX:
                dropped_flags, _ = self.tx.popleft()
                dropped_seq = self._tx_seqs.popleft() if self._tx_seqs else None
                if dropped_seq is not None:
                    self._evict_inflight(
                        self._sync_inflight if dropped_flags == _SYNC_TX_KEY else self._cmd_inflight,
                        dropped_seq,
                    )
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
                    if self._tx_seqs:
                        self._tx_seqs.popleft()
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
            # Use get_all() / catch LookupError so duplicate Origin headers return 403 instead of 500 (OPUS-R15-9).
            try:
                if hasattr(request.headers, "get_all"):
                    origins = request.headers.get_all("Origin")
                else:
                    raw_origin = request.headers.get("Origin")
                    origins = [] if raw_origin is None else [raw_origin]
            except LookupError:
                return connection.respond(HTTPStatus.FORBIDDEN, "multiple origin headers not allowed\n")
            if len(origins) > 1:
                return connection.respond(HTTPStatus.FORBIDDEN, "multiple origin headers not allowed\n")
            if origins:
                try:
                    parts = urlsplit(origins[0])
                    host = parts.hostname
                    _ = parts.port
                except ValueError:
                    parts = None
                    host = None
                if (
                    parts is None
                    or parts.scheme not in ("http", "https")
                    or host not in LOOPBACK_HOSTS
                    or any((parts.username, parts.password, parts.path, parts.query, parts.fragment))
                ):
                    return connection.respond(HTTPStatus.FORBIDDEN, "origin not allowed without a token\n")
            return None
        try:
            query = urlsplit(request.path).query
        except ValueError:
            query = ""
        sent = parse_qs(query).get("token", [""])[0]
        if sent and hmac.compare_digest(sent.encode(), self.token.encode()):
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

    async def _close_and_drain(self, ws: ServerConnection, code: int, reason: str) -> None:
        t = getattr(ws, "transport", None)
        if t is not None and getattr(ws, "paused", False):
            t.abort()
            return
        closer = asyncio.ensure_future(ws.close(code, reason))
        try:
            try:
                async for _ in ws:
                    pass
            except ConnectionClosed:
                pass
            await closer
        finally:
            if not closer.done():
                closer.cancel()
                try:
                    await closer
                except BaseException:
                    pass
            elif not closer.cancelled():
                closer.exception()

    async def _video(self, ws: ServerConnection) -> None:
        if self.info.get("video") is False:
            await self._close_and_drain(ws, 1011, "camera unavailable")
            return
        # Wait for the next frame or an incoming message / disconnect, whichever comes first.
        # Keep draining ws.recv() — including while closing on a read-only violation — so a burst of
        # >= max_queue client frames cannot leave transport.pause_reading() blocking the CLOSE reply
        # or hanging server.wait_closed() (D30, MAJOR-5).
        # Never block in ws.send() or trip transport.pause_writing(): drop frames whenever any bytes
        # remain buffered in the transport, and keep the transport's high-water mark at least
        # VIDEO_WRITE_HEADROOM above a single JPEG so keepalive() and close() never park in drain()
        # on a stalled /video peer (NEON-R17-1).
        t = getattr(ws, "transport", None)
        if t is not None and hasattr(t, "get_write_buffer_limits") and hasattr(t, "set_write_buffer_limits"):
            _, cur_high = t.get_write_buffer_limits()
            if cur_high < VIDEO_WRITE_BUFFER_MIN:
                t.set_write_buffer_limits(high=VIDEO_WRITE_BUFFER_MIN)
        rx = asyncio.ensure_future(ws.recv())
        nxt: asyncio.Future | None = None
        seq = 0
        try:
            while True:
                nxt = asyncio.ensure_future(self.frames.next(seq))
                done, _ = await asyncio.wait({nxt, rx}, return_when=asyncio.FIRST_COMPLETED)
                if rx in done:
                    if not nxt.done():
                        nxt.cancel()
                    if not rx.cancelled() and rx.exception() is None:
                        await self._close_and_drain(ws, 1008, "video is read-only")
                    return
                seq, frame = nxt.result()
                nxt = None
                t = getattr(ws, "transport", None)
                if t is not None:
                    if getattr(ws, "paused", False):
                        t.abort()
                        return
                    if t.get_write_buffer_size() > 0:
                        continue
                    if hasattr(t, "get_write_buffer_limits") and hasattr(t, "set_write_buffer_limits"):
                        need_high = max(VIDEO_WRITE_BUFFER_MIN, len(frame) + VIDEO_WRITE_HEADROOM)
                        _, cur_high = t.get_write_buffer_limits()
                        if cur_high < need_high:
                            t.set_write_buffer_limits(high=need_high)
                broadcast([ws], frame)
        finally:
            tasks = [task for task in (nxt, rx) if task is not None]
            for task in tasks:
                if not task.done():
                    task.cancel()
            pending = [task for task in tasks if not task.done()]
            if pending:
                await asyncio.gather(*pending, return_exceptions=True)
            for task in tasks:
                if task.done() and not task.cancelled():
                    task.exception()

    def _hello(self, driver: bool, has_driver: bool) -> str:
        return json.dumps({"type": "hello", **self.info, "driver": driver, "has_driver": has_driver})

    async def _control(self, ws: ServerConnection) -> None:
        became_driver = self.driver is None
        if became_driver:
            self.driver = ws
            self._reset_acks()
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
                    obj = json.loads(message)
                except (ValueError, TypeError, OverflowError, RecursionError):
                    self.stats["rejected"] += 1
                    continue
                if isinstance(obj, dict) and obj.get("type") == "sync":
                    try:
                        client_sync_seq = sync_seq_from_json(obj)
                    except (ValueError, TypeError, OverflowError, RecursionError):
                        self.stats["rejected"] += 1
                        continue
                    if self.driver is not ws:
                        continue  # viewers cannot send sync probes or take over via sync
                    if self.fd is None:
                        self.stats["write_errors"] += 1
                        continue
                    uart_sync_seq = self._next_uart_seq(self.sync_seq, self._stale_sync_ack, self._last_uart_sync_ack)
                    self.sync_seq = (uart_sync_seq + 1) & 0xFF
                    self._record_inflight(self._sync_inflight, uart_sync_seq, client_sync_seq)
                    self._tx_pending_seq = uart_sync_seq
                    self._write(Sync(uart_sync_seq).encode(), _SYNC_TX_KEY)
                    self._tx_pending_seq = None
                    continue
                uart_seq = self._next_uart_seq(self.seq, self._stale_cmd_ack, self._last_uart_cmd_ack)
                try:
                    cmd = command_from_json(obj, uart_seq)
                    client_cmd_seq = command_seq_from_json(obj)
                except (ValueError, TypeError, OverflowError, RecursionError):
                    self.stats["rejected"] += 1
                    continue
                viewer = self.driver is not ws
                if viewer and cmd.flags & (FLAG_ENABLE | FLAG_RESUME | FLAG_CLEAR_FAULT):
                    continue  # a viewer may only send a plain stop (enable/resume/clear_fault all off; CARBON-R15-2)
                if not viewer and cmd.flags & FLAG_ENABLE:
                    # Once the new driver arms, any demoted client's stop must take over again, or the new
                    # driver's next enable re-arms on the supervisor's edge (Neon re-check 2026-12-02, dog1-code-7 R1).
                    self._demoted.clear()
                taking_over = viewer and not self._just_demoted(ws)
                # Any client can stop. The stop reaches the tty before anything awaits, so a driver that stopped
                # reading cannot hold it up (Neon re-check 2026-12-02, dog1-code-4 F2).
                if taking_over:
                    self._reset_acks()
                if self.fd is not None:
                    self.seq = (uart_seq + 1) & 0xFF
                    if taking_over or not viewer:
                        self._record_inflight(self._cmd_inflight, cmd.seq, client_cmd_seq)
                    else:
                        # Demoted old driver's in-flight stop reaches Teensy but must not advance current driver's ack.
                        self._record_inflight(self._cmd_inflight, cmd.seq, None)
                    self._tx_pending_seq = cmd.seq
                else:
                    self._tx_pending_seq = None
                self._write(cmd.encode(), cmd.flags)
                self._tx_pending_seq = None
                self.stats["commands"] += 1
                if taking_over:
                    # The stop makes it the driver, so the old driver's next enable cannot re-arm on the edge the
                    # supervisor arms on (Neon review 2026-12-02, M25).
                    self._take_over(ws)
        finally:
            self.controls.discard(ws)
            self._demoted.pop(ws, None)
            if self.driver is ws:
                self.driver = None
                self._reset_acks()
                self._demoted.clear()  # allow a demoted client to reclaim cleanly once no driver remains (OPUS-R15-10)
                # Do NOT auto-promote a passive viewer: its disarmed keepalive would send enable=False within
                # 50 ms and drop an armed robot to limp Idle instead of D22 closed-loop Holding (NEON-4).
                if self.controls:
                    broadcast(list(self.controls), self._hello(False, False))

    def _just_demoted(self, ws: ServerConnection) -> bool:
        """A driver that has just lost the link to another client's stop still has its own disarmed commands in
        flight; they reach the Teensy but do not take the link back (Neon re-check 2026-12-02, dog1-code-4 F5)."""
        at = self._demoted.get(ws)
        if at is None:
            return False
        if time.monotonic() - at < DEMOTED_GRACE_S:
            return True
        self._demoted.pop(ws, None)
        return False

    def _take_over(self, ws: ServerConnection) -> None:
        """Make ws the driver and tell all clients. broadcast queues without waiting for any to read it."""
        now = time.monotonic()
        old, self.driver = self.driver, ws
        # Keep per-client grace timestamps across overlapping takeovers without clobbering on empty seat (PI-MIN-4).
        self._demoted = {c: t for c, t in self._demoted.items() if now - t < DEMOTED_GRACE_S and c is not ws}
        if old is not None:
            self._demoted[old] = now
        for c, driving in ((old, False), (ws, True)):
            if c is not None:
                broadcast([c], self._hello(driving, True))
        others = [c for c in self.controls if c not in (old, ws)]
        if others:
            broadcast(others, self._hello(False, True))


async def start_server(
    bridge: Bridge,
    host: str,
    port: int,
    *,
    ping_interval: float | None = PING_INTERVAL_S,
    ping_timeout: float | None = PING_TIMEOUT_S,
    close_timeout: float = CLOSE_TIMEOUT_S,
):
    """Bind the WebSocket server first, then attach the serial reader (OPUS-R15-11). Port 0 picks a free port.
    Keepalive (5 s interval, 5 s timeout, 2 s close) frees a vanished peer in <= 12 s because /control
    caps queued telemetry at WRITE_BUFFER_MAX (16 KiB < 32 KiB write_limit, PI-MAJ-1), /video buffers
    at most one JPEG with VIDEO_WRITE_HEADROOM below its high-water mark (NEON-R17-1), and
    _NonBlockingServerConnection aborts any transport that trips pause_writing() so protocol-layer
    PING/PONG floods cannot deadlock drain() or grow write buffers without bound (CARBON-R18-1)."""
    server = await serve(
        bridge.handler,
        host,
        port,
        process_request=bridge.check_token,
        max_size=config.MAX_MESSAGE_BYTES,
        compression=None,
        ping_interval=ping_interval,
        ping_timeout=ping_timeout,
        close_timeout=close_timeout,
        create_connection=_NonBlockingServerConnection,
    )
    try:
        bridge.attach(asyncio.get_running_loop())
    except BaseException:
        server.close()
        await server.wait_closed()
        raise
    return server
