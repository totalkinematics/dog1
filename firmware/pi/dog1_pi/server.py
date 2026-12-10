"""WebSocket server: /video streams JPEG frames, /control bridges the app to the
Teensy (decisions D25).

The first /control client is the driver; later ones only receive telemetry until
they explicitly stop/take over or reconnect after the driver disconnects (passive
viewers are never auto-promoted on disconnect, so an armed robot enters D22
Holding instead of limp Idle). With a token set, a client that does not send it
as ?token= is refused at the handshake, on both paths (D41). The bridge never makes commands of its own: if
the app or the Wi-Fi drops, commands stop and the Teensy holds within its
300 ms watchdog (D22).

The tty is non-blocking. Commands queue (bounded to TX_MAX) and drain as it takes
them, whole frames only; consecutive commands with the same flags collapse to the
newest, so up to TX_MAX flag transitions reach the Teensy in order and under a
stalled tty the newest state (including any disarm) is always kept while older
entries past TX_MAX are evicted. A lost link (end of file, a read error) is
dropped and reopened (Neon review 2026-12-02, C30).
"""

from __future__ import annotations

import asyncio
import hmac
import json
import logging
import os
import secrets
import time
from collections import deque
from dataclasses import dataclass, replace
from http import HTTPStatus
from urllib.parse import parse_qs, urlsplit

from websockets.asyncio.server import ServerConnection, broadcast, serve
from websockets.exceptions import ConnectionClosed

from . import config
from .camera import LatestFrame
from .link import (
    ACK_CMD_VALID, ACK_SYNC_VALID, END, ESC, FLAG_CLEAR_FAULT, FLAG_ENABLE, FLAG_RESUME,
    Command, SlipDecoder, Sync, Telemetry,
)
from .protocol import command_from_json, command_seq_from_json, sync_seq_from_json

log = logging.getLogger("dog1_pi")


TX_MAX = 32          # queued commands; only alternating flags can fill it, and the newest is always kept
_SYNC_TX_KEY = -1    # distinct from Command flags (0..7) so Sync never collapses with Command
_ACK_WINDOW_MAX = 254  # <= 254 non-zero 8-bit UART seqs (leaving >= 1 byte for overflow sentinel and 0 unused)
STALE_ACK_TTL_S = 2.0  # >> ~120 ms max 460.8 kbaud UART + Teensy drain time; auto-expires quarantined bytes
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


def _is_loopback_origin(origin: str) -> bool:
    """Return True iff origin matches canonical RFC 6454 `scheme "://" host [ ":" port ]` for loopback."""
    try:
        parts = urlsplit(origin)
        host = parts.hostname
        port = parts.port
    except ValueError:
        return False
    if parts.scheme not in ("http", "https") or host not in LOOPBACK_HOSTS:
        return False
    if port is not None and port < 1:
        return False
    host_netloc = f"[{host}]" if ":" in host else host
    port_part = f":{port}" if port is not None else ""
    return origin == f"{parts.scheme}://{host_netloc}{port_part}"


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


@dataclass(frozen=True)
class _QueuedCommand:
    cmd: Command
    client_seq: int | None
    demoted: bool = False


@dataclass(frozen=True)
class _QueuedSync:
    client_seq: int | None


class Bridge:
    def __init__(self, frames: LatestFrame, serial_fd: int | None, info: dict, token: str | None = None,
                 reopen=None, owns_fd: bool = True, clock=time.monotonic) -> None:
        if token is not None and not token:
            raise ValueError("token must be None or a non-empty string")
        self.frames = frames
        self.token = token
        self.fd = serial_fd
        self.owns_fd = owns_fd
        self._clock = clock
        self.info = dict(info)
        self.info.setdefault("video", True)
        self.decoder = SlipDecoder()
        self.controls: set[ServerConnection] = set()
        self.driver: ServerConnection | None = None
        self._bridge_id = secrets.token_hex(8)
        self._driver_epoch = 0
        self.seq = 1
        self.sync_seq = 1
        self._ack_synced = False
        self._last_tel_at: float | None = None
        self._cmd_inflight: deque[tuple[int, int | None]] = deque()
        self._cmd_sent_at: dict[int, float] = {}
        self._last_uart_cmd_ack: int | None = None
        self._stale_cmd_acks: dict[int, float] = {}
        self._cmd_overflow_seq: int | None = None
        self._cmd_overflow_at: float = 0.0
        self._presync_cmd_seq: int | None = None
        self._cmd_acked: int | None = None
        self._sync_inflight: deque[tuple[int, int | None]] = deque()
        self._sync_sent_at: dict[int, float] = {}
        self._last_uart_sync_ack: int | None = None
        self._stale_sync_acks: dict[int, float] = {}
        self._sync_overflow_seq: int | None = None
        self._sync_overflow_at: float = 0.0
        self._presync_sync_seq: int | None = None
        self._sync_acked: int | None = None
        self.stats = {"commands": 0, "rejected": 0, "telemetry": 0, "write_errors": 0, "collapsed": 0,
                      "link_lost": 0}
        self.reopen = reopen      # returns a new fd for the link after it is lost; None: stay down
        self.reconnect_s = 0.5
        self.loop: asyncio.AbstractEventLoop | None = None
        self.tx: deque[tuple[int, _QueuedCommand | _QueuedSync]] = deque()  # (flags, item) not yet started
        self.tx_buf = bytearray()                    # the rest of the frame being written
        self._tx_buf_kind: int | None = None         # Command.flags (0..7) or _SYNC_TX_KEY (-1) for active tx_buf
        self._tx_buf_started = False                 # True once >= 1 byte of tx_buf has entered self.fd
        self._tx_buf_seq: int | None = None          # wire UART seq allocated for active tx_buf frame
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
        self._clear_tx_buf()
        self._reset_acks(link_reset=True)
        self.loop = None

    def _clear_tx_buf(self) -> None:
        self.tx_buf.clear()
        self._tx_buf_kind = None
        self._tx_buf_started = False
        self._tx_buf_seq = None

    def _finish_tx_buf(self) -> None:
        """Clear tx_buf metadata once the frame finishes writing and refresh its wire-emission
        timestamp so STALE_ACK_TTL_S measures from actual kernel write completion (NEON-R31-1)."""
        kind, u = self._tx_buf_kind, self._tx_buf_seq
        self._tx_buf_kind = None
        self._tx_buf_started = False
        self._tx_buf_seq = None
        if u is None or kind is None:
            return
        now = self._clock()
        if kind == _SYNC_TX_KEY:
            if u in self._sync_sent_at:
                self._sync_sent_at[u] = now
            if u in self._stale_sync_acks:
                self._stale_sync_acks[u] = now
            if self._sync_overflow_seq == u:
                self._sync_overflow_at = now
        else:
            if u in self._cmd_sent_at:
                self._cmd_sent_at[u] = now
            if u in self._stale_cmd_acks:
                self._stale_cmd_acks[u] = now
            if self._cmd_overflow_seq == u:
                self._cmd_overflow_at = now

    def _pinned_seq(self, *, is_sync: bool) -> int | None:
        if not self.tx_buf or self._tx_buf_seq is None or self._tx_buf_kind is None:
            return None
        if is_sync:
            return self._tx_buf_seq if self._tx_buf_kind == _SYNC_TX_KEY else None
        return self._tx_buf_seq if self._tx_buf_kind != _SYNC_TX_KEY else None

    @staticmethod
    def _bound_stale(
        stale: dict[int, float],
        last_uart: int | None,
        overflow_seq: int | None,
        pinned_seq: int | None = None,
    ) -> None:
        """Keep at least one non-zero byte free whenever overflow_seq is None by evicting the
        oldest quarantined byte != {last_uart, pinned_seq} in FIFO order (never touching 0)."""
        if overflow_seq is not None:
            return
        extra = len({b for b in (last_uart, pinned_seq) if b is not None and b != 0 and b not in stale})
        max_stale = 254 - extra
        while len(stale) > max_stale:
            victim = next((u for u in stale if u != last_uart and u != pinned_seq), None)
            if victim is None:
                break
            del stale[victim]

    @staticmethod
    def _prune_stale(
        stale: dict[int, float],
        last_uart: int | None,
        queue: deque[tuple[int, int | None]],
        overflow_seq: int | None,
        overflow_at: float,
        last_tel_at: float | None,
        pinned_seq: int | None = None,
    ) -> tuple[int | None, float]:
        if last_tel_at is not None:
            cutoff = last_tel_at - STALE_ACK_TTL_S
            if stale:
                expired = [u for u, ts in stale.items() if ts <= cutoff and u != pinned_seq]
                for u in expired:
                    del stale[u]
            if overflow_seq is not None and len(queue) == 1 and queue[0] == (overflow_seq, None):
                # Retire an empty post-reset overflow barrier once observation-gated TTL pruning
                # frees >= 1 non-zero byte outside {0, last_uart, stale, overflow_seq, pinned_seq},
                # keeping overflow_seq itself quarantined until telemetry proves it cannot still be
                # echoed (NEON-R30-2, OPUS-R30-1, OPUS-R31-3).
                occupied = {0, overflow_seq}
                occupied.update(stale)
                if last_uart is not None:
                    occupied.add(last_uart)
                if pinned_seq is not None:
                    occupied.add(pinned_seq)
                if len(occupied) < 256:
                    queue.clear()
                    if overflow_seq != 0 and (overflow_at > cutoff or overflow_seq == pinned_seq):
                        stale[overflow_seq] = overflow_at
                    overflow_seq = None
                    overflow_at = 0.0
        return overflow_seq, overflow_at

    def _reset_channel_acks(
        self,
        queue: deque[tuple[int, int | None]],
        sent_at: dict[int, float],
        stale: dict[int, float],
        last_uart: int | None,
        overflow_seq: int | None,
        overflow_at: float,
        link_reset: bool,
        now: float,
        pinned_seq: int | None = None,
    ) -> tuple[int | None, int | None, float]:
        if last_uart is not None and last_uart != 0 and last_uart != overflow_seq:
            stale[last_uart] = now
        if link_reset:
            last_uart = None
        for u_seq, _ in queue:
            if u_seq != 0 and u_seq != overflow_seq:
                stale[u_seq] = sent_at.pop(u_seq, now)
        sent_at.clear()
        queue.clear()
        if overflow_seq is not None:
            # Keep overflow_seq alive as an untracked FIFO drain barrier (scrubbing any old
            # client_seq) so healing clears stale immediately without permanent deadlock
            # (NEON-R29-1, CARBON-R29-1, OPUS-R29-1).
            queue.append((overflow_seq, None))
            overflow_seq, overflow_at = self._prune_stale(
                stale, last_uart, queue, overflow_seq, overflow_at, self._last_tel_at, pinned_seq,
            )
        else:
            overflow_seq, overflow_at = self._prune_stale(
                stale, last_uart, queue, None, 0.0, self._last_tel_at, pinned_seq,
            )
            self._bound_stale(stale, last_uart, None, pinned_seq)
        return last_uart, overflow_seq, overflow_at

    def _reset_acks(self, *, link_reset: bool = False) -> None:
        # Advance driver_epoch strictly on driver-seat transitions (claim, takeover, disconnect),
        # never on serial link loss/reopen while the same driver stays seated, so hello and
        # telemetry epochs stay aligned within a driver session and viewers/reconnecting tabs
        # never mistake a prior-session ack/sync_ack for post-reset confirmation
        # (NEON-R33-1, OPUS-R33-1, NEON-R34-1, CARBON-R34-1, OPUS-R34-1).
        if not link_reset:
            self._driver_epoch += 1
        # Preserve Teensy's last observed ack byte and all still-in-flight / overflow wire seq
        # bytes across driver changes, disconnects, and serial loss/reopen so unapplied frames
        # never alias new commands, while keeping any overflow drain barrier alive and bounded
        # by STALE_ACK_TTL_S so permanent deadlock is impossible (OPUS-R27-2, CARBON-R27-3,
        # NEON-R27-3, NEON-R28-1, CARBON-R28-1, NEON-R29-1, CARBON-R29-1, OPUS-R29-1).
        if self.tx_buf and self._tx_buf_kind is not None and (
            self._tx_buf_kind == _SYNC_TX_KEY
            or bool(self._tx_buf_kind & (FLAG_ENABLE | FLAG_RESUME | FLAG_CLEAR_FAULT))
        ):
            # Scrub backpressured Sync or energizing/clear-fault frames already popped into tx_buf
            # (NEON-R31-1, CARBON-R31-1): drop unstarted frames outright; abort partially-written
            # SLIP frames with ESC 0x00 END so Teensy's SlipDecoder discards them at every split.
            if self._tx_buf_started:
                self.tx_buf[:] = bytes((ESC, 0x00, END))
                self._tx_buf_kind = None
                self._tx_buf_seq = None
            else:
                self._clear_tx_buf()
        now = self._clock()
        cmd_pinned = self._pinned_seq(is_sync=False)
        sync_pinned = self._pinned_seq(is_sync=True)
        self._last_uart_cmd_ack, self._cmd_overflow_seq, self._cmd_overflow_at = self._reset_channel_acks(
            self._cmd_inflight, self._cmd_sent_at, self._stale_cmd_acks,
            self._last_uart_cmd_ack, self._cmd_overflow_seq, self._cmd_overflow_at,
            link_reset, now, cmd_pinned,
        )
        self._cmd_acked = None
        self._last_uart_sync_ack, self._sync_overflow_seq, self._sync_overflow_at = self._reset_channel_acks(
            self._sync_inflight, self._sync_sent_at, self._stale_sync_acks,
            self._last_uart_sync_ack, self._sync_overflow_seq, self._sync_overflow_at,
            link_reset, now, sync_pinned,
        )
        self._sync_acked = None
        if link_reset:
            self._ack_synced = False
            self._last_tel_at = None
        if self.tx:
            # Drop old-driver syncs and any unsent energizing/clear-fault intents (NEON-R30-4, OPUS-R32-1),
            # keeping only plain stop frames (flags == 0) scrubbed of client_seq so they can
            # never arm the robot or resolve as the new driver's ack when flushed later.
            scrubbed: deque[tuple[int, _QueuedCommand | _QueuedSync]] = deque()
            for flags, item in self.tx:
                if isinstance(item, _QueuedSync):
                    continue
                if isinstance(item, _QueuedCommand):
                    if (flags | item.cmd.flags) & (FLAG_ENABLE | FLAG_RESUME | FLAG_CLEAR_FAULT):
                        continue
                    scrubbed.append((0, _QueuedCommand(item.cmd, None, demoted=True)))
                else:
                    raise TypeError(f"unsupported tx item: {type(item).__name__}")
            self.tx = scrubbed
        if not self.tx_buf and not self.tx and self._writer and self.loop is not None and self.fd is not None:
            self.loop.remove_writer(self.fd)
            self._writer = False

    @staticmethod
    def _next_uart_seq(cur: int, avoid: set[int]) -> int | None:
        seq = cur & 0xFF
        for _ in range(256):
            if seq != 0 and seq not in avoid:
                return seq
            seq = (seq + 1) & 0xFF
        return None

    def _alloc_seq(
        self,
        cur: int,
        queue: deque[tuple[int, int | None]],
        sent_at: dict[int, float],
        stale: dict[int, float],
        last_uart: int | None,
        overflow_seq: int | None,
        overflow_at: float,
        presync_seq: int | None,
        client_seq: int | None,
        pinned_seq: int | None = None,
    ) -> tuple[int, int, int | None, float, int | None]:
        """Allocate a wire-time 8-bit non-zero UART seq byte strictly avoiding 0, stale/last
        Teensy acks, and all still-in-flight seqs. Never transmits 0 and never permanently
        deadlocks. Returns (uart_seq, next_cur, new_overflow_seq, new_overflow_at, new_presync_seq)."""
        now = self._clock()
        overflow_seq, overflow_at = self._prune_stale(
            stale, last_uart, queue, overflow_seq, overflow_at, self._last_tel_at, pinned_seq,
        )
        self._bound_stale(stale, last_uart, overflow_seq, pinned_seq)

        avoid: set[int] = {0}
        avoid.update(stale)
        if last_uart is not None:
            avoid.add(last_uart)
        if pinned_seq is not None:
            avoid.add(pinned_seq)
        if overflow_seq is not None:
            avoid.add(overflow_seq)
        for u_seq, _ in queue:
            avoid.add(u_seq)

        if not self._ack_synced:
            # Before the first valid Telemetry frame on self.fd, Teensy's pre-existing ack byte
            # is unknown (CARBON-R28-1 PROBE 1B): never transmit seq == 0, never bind client_seq,
            # reuse a single non-zero pre-sync byte so arbitrary pre-sync traffic consumes at most
            # 1 byte in stale (NEON-R29-1, OPUS-R29-1), and advance cur past it so the first
            # post-sync allocation never deterministically re-picks it (NEON-R30-2, OPUS-R30-1).
            if overflow_seq is not None:
                return overflow_seq, cur, overflow_seq, now, None
            if presync_seq is not None:
                stale[presync_seq] = now
                return presync_seq, cur, None, 0.0, presync_seq
            free_count = 256 - len(avoid)
            u = self._next_uart_seq(cur, avoid)
            assert u is not None
            next_cur = ((u + 1) & 0xFF) or 1
            if free_count == 1:
                queue.append((u, None))
                return u, next_cur, u, now, None
            stale[u] = now
            return u, next_cur, None, 0.0, u

        if overflow_seq is not None:
            # Already saturated or draining a post-reset barrier: reuse the dedicated non-zero
            # overflow sentinel byte without evicting or duplicating any tracked in-flight u_seq
            # (NEON-R28-1, CARBON-R28-1 PROBE 1C, NEON-R29-1).
            return overflow_seq, cur, overflow_seq, now, None

        free_count = 256 - len(avoid)
        if free_count >= 2 and len(queue) < _ACK_WINDOW_MAX:
            u = self._next_uart_seq(cur, avoid)
            assert u is not None
            queue.append((u, client_seq))
            sent_at[u] = now
            next_cur = (u + 1) & 0xFF
            return u, (next_cur or 1), None, 0.0, None

        # Entering saturation (free_count < 2 or window full): claim a non-colliding free byte as
        # the overflow sentinel recorded once at the tail of queue. When queue is empty and exactly
        # 1 byte is free (stale_len == 254, CARBON-R29-1), track this first command's client_seq on
        # that fresh unused byte so Attempt 1 resolves cleanly when echoed.
        u = self._next_uart_seq(cur, avoid)
        if u is not None:
            tracked_seq = client_seq if not queue else None
            queue.append((u, tracked_seq))
            sent_at[u] = now
            next_cur = (u + 1) & 0xFF
            return u, (next_cur or 1), u, now, None

        # Zero free bytes left (external unmatched acks filled remaining slots while queue is
        # non-empty): NEVER steal a quarantined byte from stale (which sits ahead of queue in UART
        # FIFO and would invert causality, CARBON-R31-2). Reuse queue[-1][0] directly as the
        # overflow sentinel at the contiguous tail of the wire FIFO.
        assert queue
        tail_u = queue[-1][0]
        sent_at[tail_u] = now
        return tail_u, cur, tail_u, now, None

    def _seed_first_telemetry(
        self,
        valid: bool,
        uart_ack: int,
        queue: deque[tuple[int, int | None]],
        sent_at: dict[int, float],
        stale: dict[int, float],
        overflow_seq: int | None,
        overflow_at: float,
        now: float,
        pinned_seq: int | None = None,
    ) -> tuple[int | None, int | None, int | None, float]:
        overflow_seq, overflow_at = self._prune_stale(
            stale, None, queue, overflow_seq, overflow_at, self._last_tel_at, pinned_seq,
        )
        if not valid:
            self._bound_stale(stale, None, overflow_seq, pinned_seq)
            return None, None, overflow_seq, overflow_at
        if overflow_seq is not None and uart_ack == overflow_seq:
            queue.clear()
            sent_at.clear()
            stale.clear()
            if uart_ack != 0:
                stale[uart_ack] = now
            return uart_ack, None, None, 0.0
        if uart_ack != 0 and uart_ack != overflow_seq:
            stale[uart_ack] = now
        self._bound_stale(stale, uart_ack, overflow_seq, pinned_seq)
        return uart_ack, None, overflow_seq, overflow_at

    def _resolve_ack(
        self,
        valid: bool,
        uart_ack: int,
        queue: deque[tuple[int, int | None]],
        sent_at: dict[int, float],
        last_uart: int | None,
        acked: int | None,
        stale: dict[int, float],
        overflow_seq: int | None,
        overflow_at: float,
        pinned_seq: int | None = None,
    ) -> tuple[int | None, int | None, int | None, float]:
        now = self._clock()
        if not valid:
            # Only a genuine valid -> invalid transition (last_uart is not None) proves Teensy
            # rebooted and must quarantine prior in-flight wire frames into stale (NEON-R29-2).
            # When last_uart is already None (freshly booted Teensy or post-reboot before the first
            # valid echo on this channel), valid=False telemetry is routine in-flight RTT traffic
            # and MUST NOT wipe newly transmitted Sync/Command frames into stale (NEON-R36-1).
            if last_uart is not None:
                if last_uart != 0 and last_uart != overflow_seq:
                    stale[last_uart] = now
                for u_seq, _ in queue:
                    if u_seq != 0 and u_seq != overflow_seq:
                        stale[u_seq] = sent_at.pop(u_seq, now)
                sent_at.clear()
                queue.clear()
                if overflow_seq is not None:
                    queue.append((overflow_seq, None))
            overflow_seq, overflow_at = self._prune_stale(
                stale, None, queue, overflow_seq, overflow_at, self._last_tel_at, pinned_seq,
            )
            self._bound_stale(stale, None, overflow_seq, pinned_seq)
            return None, None, overflow_seq, overflow_at

        overflow_seq, overflow_at = self._prune_stale(
            stale, last_uart, queue, overflow_seq, overflow_at, self._last_tel_at, pinned_seq,
        )
        if last_uart is not None and uart_ack == last_uart:
            return last_uart, acked, overflow_seq, overflow_at
        if uart_ack in stale:
            return uart_ack, acked, overflow_seq, overflow_at
        match_idx: int | None = None
        for i, (u_seq, _) in enumerate(queue):
            if u_seq == uart_ack:
                match_idx = i
                break
        if match_idx is None:
            # Unmatched valid Teensy ack (e.g. pre-restart / pre-takeover frame): latch as last_uart
            # (and in stale if non-zero and not overflow_seq) so new seqs skip it, NEVER adding 0.
            if uart_ack != 0 and uart_ack != overflow_seq:
                stale[uart_ack] = now
            self._bound_stale(stale, uart_ack, overflow_seq, pinned_seq)
            return uart_ack, acked, overflow_seq, overflow_at
        new_acked = acked
        for _ in range(match_idx + 1):
            u_popped, c_seq = queue.popleft()
            sent_at.pop(u_popped, None)
            if c_seq is not None:
                new_acked = c_seq
        stale.clear()
        if overflow_seq is not None and uart_ack == overflow_seq:
            if overflow_seq != 0:
                stale[overflow_seq] = overflow_at or now
            overflow_seq = None
            overflow_at = 0.0
        return uart_ack, new_acked, overflow_seq, overflow_at

    def _process_telemetry_acks(
        self,
        valid_cmd: bool,
        cmd_ack: int,
        valid_sync: bool,
        sync_ack: int,
    ) -> None:
        now = self._clock()
        cmd_pinned = self._pinned_seq(is_sync=False)
        sync_pinned = self._pinned_seq(is_sync=True)
        if not self._ack_synced:
            self._ack_synced = True
            self._presync_cmd_seq = None
            self._presync_sync_seq = None
            (
                self._last_uart_cmd_ack,
                self._cmd_acked,
                self._cmd_overflow_seq,
                self._cmd_overflow_at,
            ) = self._seed_first_telemetry(
                valid_cmd, cmd_ack,
                self._cmd_inflight, self._cmd_sent_at, self._stale_cmd_acks,
                self._cmd_overflow_seq, self._cmd_overflow_at, now, cmd_pinned,
            )
            (
                self._last_uart_sync_ack,
                self._sync_acked,
                self._sync_overflow_seq,
                self._sync_overflow_at,
            ) = self._seed_first_telemetry(
                valid_sync, sync_ack,
                self._sync_inflight, self._sync_sent_at, self._stale_sync_acks,
                self._sync_overflow_seq, self._sync_overflow_at, now, sync_pinned,
            )
        else:
            (
                self._last_uart_cmd_ack,
                self._cmd_acked,
                self._cmd_overflow_seq,
                self._cmd_overflow_at,
            ) = self._resolve_ack(
                valid_cmd, cmd_ack,
                self._cmd_inflight, self._cmd_sent_at, self._last_uart_cmd_ack, self._cmd_acked,
                self._stale_cmd_acks, self._cmd_overflow_seq, self._cmd_overflow_at, cmd_pinned,
            )
            (
                self._last_uart_sync_ack,
                self._sync_acked,
                self._sync_overflow_seq,
                self._sync_overflow_at,
            ) = self._resolve_ack(
                valid_sync, sync_ack,
                self._sync_inflight, self._sync_sent_at, self._last_uart_sync_ack, self._sync_acked,
                self._stale_sync_acks, self._sync_overflow_seq, self._sync_overflow_at, sync_pinned,
            )
        self._last_tel_at = now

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
            self._process_telemetry_acks(
                bool(t.ack_flags & ACK_CMD_VALID), t.cmd_ack,
                bool(t.ack_flags & ACK_SYNC_VALID), t.sync_ack,
            )
            broadcast(
                self._readers(),
                json.dumps(
                    t.to_json(
                        ack=self._cmd_acked,
                        sync_ack=self._sync_acked,
                        driver_epoch=self._driver_epoch,
                        bridge_id=self._bridge_id,
                    )
                ),
            )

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
        self._clear_tx_buf()
        self._reset_acks(link_reset=True)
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
        self._reset_acks(link_reset=True)
        self.fd = fd
        self.owns_fd = True
        self.loop.add_reader(fd, self._on_serial)
        self._reader = True
        log.info("serial link back")

    def _write(self, data: _QueuedCommand | _QueuedSync, flags: int) -> None:
        if isinstance(data, _QueuedCommand):
            if flags != data.cmd.flags:
                raise ValueError(f"tx flags {flags} do not match Command.flags {data.cmd.flags}")
        elif isinstance(data, _QueuedSync):
            if flags != _SYNC_TX_KEY:
                raise ValueError(f"tx flags {flags} must be _SYNC_TX_KEY for _QueuedSync")
        else:
            raise TypeError(f"unsupported tx item: {type(data).__name__}")
        if self.fd is None:
            self.stats["write_errors"] += 1
            return
        if self.tx and self.tx[-1][0] == flags:
            old_data = self.tx[-1][1]
            # NEON-R28-4: a demoted client's in-flight plain stop must never overwrite or evict the
            # active driver's queued stop or its tracked client_seq.
            if (
                isinstance(data, _QueuedCommand)
                and data.demoted
                and isinstance(old_data, _QueuedCommand)
                and not old_data.demoted
            ):
                self.stats["collapsed"] += 1
                self._flush()
                return
            if (
                isinstance(data, _QueuedCommand)
                and not data.demoted
                and data.client_seq is None
                and isinstance(old_data, _QueuedCommand)
                and not old_data.demoted
                and old_data.client_seq is not None
            ):
                data = _QueuedCommand(data.cmd, old_data.client_seq, demoted=False)
            self.tx[-1] = (flags, data)  # same bits: only the newest command matters
            self.stats["collapsed"] += 1
        else:
            self.tx.append((flags, data))
            while len(self.tx) > TX_MAX:
                self.tx.popleft()
        self._flush()

    def _flush(self) -> None:
        """Write as much as the tty takes, whole frames in order; allocate UART seqs strictly at
        wire-pop time so self.tx collapse and TX_MAX eviction never orphan or alias in-flight seqs."""
        if self.fd is None:
            return
        try:
            while True:
                if not self.tx_buf:
                    if not self.tx:
                        break
                    _, item = self.tx.popleft()
                    if isinstance(item, _QueuedCommand):
                        (
                            u_seq,
                            self.seq,
                            self._cmd_overflow_seq,
                            self._cmd_overflow_at,
                            self._presync_cmd_seq,
                        ) = self._alloc_seq(
                            self.seq,
                            self._cmd_inflight,
                            self._cmd_sent_at,
                            self._stale_cmd_acks,
                            self._last_uart_cmd_ack,
                            self._cmd_overflow_seq,
                            self._cmd_overflow_at,
                            self._presync_cmd_seq,
                            item.client_seq,
                        )
                        frame = replace(item.cmd, seq=u_seq).encode()
                        self._tx_buf_kind = item.cmd.flags
                        self._tx_buf_seq = u_seq
                    elif isinstance(item, _QueuedSync):
                        (
                            u_seq,
                            self.sync_seq,
                            self._sync_overflow_seq,
                            self._sync_overflow_at,
                            self._presync_sync_seq,
                        ) = self._alloc_seq(
                            self.sync_seq,
                            self._sync_inflight,
                            self._sync_sent_at,
                            self._stale_sync_acks,
                            self._last_uart_sync_ack,
                            self._sync_overflow_seq,
                            self._sync_overflow_at,
                            self._presync_sync_seq,
                            item.client_seq,
                        )
                        frame = Sync(u_seq).encode()
                        self._tx_buf_kind = _SYNC_TX_KEY
                        self._tx_buf_seq = u_seq
                    else:
                        raise TypeError(f"unsupported tx item: {type(item).__name__}")
                    self._tx_buf_started = False
                    self.tx_buf += frame
                n = os.write(self.fd, self.tx_buf)
                if n <= 0:
                    break
                del self.tx_buf[:n]
                if self.tx_buf:
                    self._tx_buf_started = True
                else:
                    self._finish_tx_buf()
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
            # Browsers always send Origin; refuse one that is not a canonical RFC 6454 loopback origin
            # (Neon review 2026-12-02 M25, NEON-R51-3).
            # Use get_all() so duplicate Origin headers return 403 instead of 500 (OPUS-R15-9).
            if hasattr(request.headers, "get_all"):
                origins = request.headers.get_all("Origin")
            else:
                raw_origin = request.headers.get("Origin")
                origins = [] if raw_origin is None else [raw_origin]
            if len(origins) > 1:
                return connection.respond(HTTPStatus.FORBIDDEN, "multiple origin headers not allowed\n")
            if origins and not _is_loopback_origin(origins[0]):
                return connection.respond(HTTPStatus.FORBIDDEN, "origin not allowed without a token\n")
        else:
            try:
                query = urlsplit(request.path).query
            except ValueError:
                query = ""
            sent = parse_qs(query).get("token", [""])[0]
            if not (
                sent
                and hmac.compare_digest(
                    sent.encode("utf-8", "surrogatepass"),
                    self.token.encode("utf-8", "surrogatepass"),
                )
            ):
                return connection.respond(HTTPStatus.FORBIDDEN, "token required\n")
        path = request.path.split("?", 1)[0]
        if path not in ("/video", "/control"):
            return connection.respond(HTTPStatus.NOT_FOUND, "unknown path\n")
        return None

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

    def _hello(self, driver: bool, has_driver: bool, *, demoted: bool = False) -> str:
        return json.dumps({
            "type": "hello",
            **self.info,
            "driver": driver,
            "has_driver": has_driver,
            "driver_epoch": self._driver_epoch,
            "bridge_id": self._bridge_id,
            "demoted": demoted,
        })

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
                    self._write(_QueuedSync(client_sync_seq), _SYNC_TX_KEY)
                    continue
                try:
                    cmd = command_from_json(obj, 0)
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
                is_demoted = viewer and not taking_over
                # Demoted old driver's in-flight stop reaches Teensy (if not collapsed behind an
                # active driver's stop) but must not advance current driver's ack (NEON-R28-4).
                self._write(
                    _QueuedCommand(cmd, None if is_demoted else client_cmd_seq, demoted=is_demoted),
                    cmd.flags,
                )
                self.stats["commands"] += 1
                if taking_over:
                    # The stop makes it the driver, so the old driver's next enable cannot re-arm on the edge the
                    # supervisor arms on (Neon review 2026-12-02, M25).
                    self._take_over(ws)
                elif is_demoted:
                    # Re-confirm viewer role with demoted=True so a demoted client that pressed Disarm
                    # inside DEMOTED_GRACE_S deterministically clears any speculative localDisarmPending
                    # latch without confusing passive bystander hellos (CARBON-R29-2, NEON-R29-4, CARBON-R33-2).
                    broadcast([ws], self._hello(False, self.driver is not None, demoted=True))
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
        if self._clock() - at < DEMOTED_GRACE_S:
            return True
        self._demoted.pop(ws, None)
        return False

    def _take_over(self, ws: ServerConnection) -> None:
        """Make ws the driver and tell all clients. broadcast queues without waiting for any to read it."""
        now = self._clock()
        old, self.driver = self.driver, ws
        # Keep per-client grace timestamps across overlapping takeovers without clobbering on empty seat (PI-MIN-4).
        self._demoted = {c: t for c, t in self._demoted.items() if now - t < DEMOTED_GRACE_S and c is not ws}
        if old is not None:
            self._demoted[old] = now
        if old is not None:
            broadcast([old], self._hello(False, True, demoted=True))
        broadcast([ws], self._hello(True, True))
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
