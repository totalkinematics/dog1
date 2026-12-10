"""The Pi 4 camera streamer and Teensy bridge (D25), on the Mac: a synthetic camera
and a pseudo-terminal stand in for the Camera Module 3 and UART3."""

import asyncio
import io
import json
import os
import subprocess
import time
import tty

import pytest
from PIL import Image

from conftest import PY, ROOT, free_port, stop, wait_port
from cad import parameters as P
from dog1_pi import config
from dog1_pi.camera import LatestFrame, SyntheticSource
from dog1_pi.link import Command, GaitMode, SlipDecoder, Telemetry
from dog1_pi.serial_port import open_serial
from dog1_pi.server import Bridge, _QueuedCommand, start_server


def test_pi_config_matches_parameters():
    assert (config.FRAME_WIDTH, config.FRAME_HEIGHT) == (P.CAM_IMAGE_W, P.CAM_IMAGE_H)
    assert config.LINK_BAUD == P.LINK_BAUD
    assert config.COMMAND_TIMEOUT_MS == P.COMMAND_TIMEOUT_MS
    assert config.STREAM_PORT == P.STREAM_PORT
    assert f"MemoryMax={P.PI4_STREAMER_RSS_LIMIT_MB}M" in (ROOT / "firmware" / "pi" / "dog1-pi.service").read_text()


def test_bridge_over_pty():
    from websockets.asyncio.client import connect

    async def body():
        loop = asyncio.get_running_loop()
        master, slave = os.openpty()
        tty.setraw(slave)
        os.set_blocking(master, False)
        fd = open_serial(os.ttyname(slave), P.LINK_BAUD)
        frames = LatestFrame(loop)
        src = SyntheticSource(frames.publish, P.CAM_IMAGE_W, P.CAM_IMAGE_H, 30)
        src.start()
        bridge = Bridge(frames, fd, {"robot": "dog1", "source": "synthetic"})
        server = await start_server(bridge, "127.0.0.1", 0)
        port = server.sockets[0].getsockname()[1]
        try:
            async with connect(f"ws://127.0.0.1:{port}/video", max_size=1 << 22) as v:
                jpg = await asyncio.wait_for(v.recv(), 10)
            assert Image.open(io.BytesIO(jpg)).size == (P.CAM_IMAGE_W, P.CAM_IMAGE_H)
            async with connect(f"ws://127.0.0.1:{port}/control") as c1, connect(f"ws://127.0.0.1:{port}/control") as c2:
                h1, h2 = json.loads(await c1.recv()), json.loads(await c2.recv())
                assert h1["driver"] is True and h2["driver"] is False
                await c1.send(json.dumps({"type": "command", "enable": True, "gait": "trot", "vx": 250.4,
                                          "vy": -30, "wz": 0.5, "joints": [0.1 * i for i in range(12)]}))
                await c2.send(json.dumps({"type": "command", "enable": True, "gait": "trot", "vx": 999}))
                await c1.send('{"type": "command", "vx": NaN}')
                await asyncio.sleep(0.3)
                try:
                    data = os.read(master, 4096)
                except BlockingIOError:
                    data = b""
                got = [Command.decode(p) for p in SlipDecoder().feed(data)]
                assert len(got) == 1 and got[0] is not None
                g = got[0]
                assert g.flags == 1 and g.gait == GaitMode.TROT and (g.vx_mm_s, g.vy_mm_s, g.wz_mrad_s) == (250, -30, 500)
                assert bridge.stats["rejected"] == 1
                os.write(master, Telemetry(9, 2, 0, 0, 1, 0x2B, -123, 456, 700, tuple(10 * i for i in range(12))).encode())
                for c in (c1, c2):
                    m = json.loads(await asyncio.wait_for(c.recv(), 2))
                    assert m["type"] == "telemetry" and m["mode"] == "holding" and m["range_mm"] == 700
        finally:
            server.close()
            await server.wait_closed()
            bridge.detach(loop)
            src.stop()
            for f in (master, slave):
                os.close(f)

    asyncio.run(body())


def test_bridge_never_drops_a_disarm_and_survives_a_lost_link(monkeypatch):
    """Neon review 2026-12-02 C30 (2, 3). The tty is non-blocking: a write the UART could not take was dropped
    (BlockingIOError swallowed) or cut short (the count ignored), so under a burst a disarm could be lost and SLIP
    framing broken. And at end of file (the USB lead out, the Teensy reset) the reader stayed registered and was
    called without end, starving /control. Now frames queue and drain as the tty takes them, consecutive commands
    with the same flags collapse to the newest, and a lost link is dropped and reopened."""
    from websockets.asyncio.client import connect

    calls = [0]
    real = Bridge._on_serial

    def counting(self):
        calls[0] += 1
        return real(self)

    monkeypatch.setattr(Bridge, "_on_serial", counting)

    def pty():
        m, s = os.openpty()
        tty.setraw(s)
        os.set_blocking(m, False)
        return m, s, open_serial(os.ttyname(s), P.LINK_BAUD)

    def drain(m):
        out = b""
        while True:
            try:
                chunk = os.read(m, 65536)
            except OSError:
                return out
            if not chunk:
                return out
            out += chunk

    async def body():
        loop = asyncio.get_running_loop()
        m, s, fd = pty()
        spare = []

        def reopen():
            p = pty()
            spare.append(p)
            return p[2]

        bridge = Bridge(LatestFrame(loop), fd, {"robot": "dog1"})
        bridge.reopen = reopen
        bridge.reconnect_s = 0.05
        server = await start_server(bridge, "127.0.0.1", 0)
        port = server.sockets[0].getsockname()[1]
        try:
            async with connect(f"ws://127.0.0.1:{port}/control") as c:
                await c.recv()
                on = json.dumps({"type": "command", "enable": True, "gait": "trot", "vx": 100})
                for _ in range(3000):
                    await c.send(on)
                await c.send(json.dumps({"type": "command", "enable": False}))
                await asyncio.sleep(0.5)  # the Teensy reads nothing meanwhile: the tty fills
                data, got, end = b"", [], time.monotonic() + 5
                while time.monotonic() < end:
                    data += drain(m)
                    got = [Command.decode(p) for p in SlipDecoder().feed(data)]
                    if got and got[-1] is not None and not got[-1].flags & 1:
                        break
                    await asyncio.sleep(0.02)
                assert got and all(g is not None for g in got), "a frame was cut short"
                assert got[-1].flags & 1 == 0, "the disarm was dropped"

                os.close(m)
                os.close(s)
                await asyncio.sleep(0.01)
                calls[0] = 0
                await asyncio.sleep(0.03)
                assert calls[0] <= 2, f"reader called {calls[0]} times in 30 ms after the link went"
                await asyncio.sleep(0.3)
                assert spare and bridge.fd == spare[0][2], "the link was not reopened"
                await c.send(json.dumps({"type": "command", "enable": False, "gait": "stand"}))
                await asyncio.sleep(0.2)
                back = [Command.decode(p) for p in SlipDecoder().feed(drain(spare[0][0]))]
                assert back and back[-1] is not None and back[-1].gait == GaitMode.STAND
        finally:
            server.close()
            await server.wait_closed()
            bridge.detach(loop)
            for p in spare:
                with pytest.raises(OSError):
                    os.fstat(p[2])  # reopened serial fd closed by bridge.detach()
                for f in p[:2]:
                    os.close(f)

    asyncio.run(body())


def test_any_client_can_stop_and_a_web_page_cannot_drive_the_loopback_bridge():
    """Neon review 2026-12-02 M25. (1) Only the first /control client's commands reached the Teensy, so a second
    operator's Disarm was dropped while the first held the link. A stop (enable off) from any client now reaches
    the Teensy and makes that client the driver, so the old driver's enable commands cannot re-arm on the edge the
    supervisor arms on; both are told. A viewer's enable command still does nothing. (2) On loopback with no token,
    any web page open in the operator's browser could open /control: a page whose Origin is not loopback is now
    refused. (3) A client that stops reading no longer has telemetry queued for it without bound."""
    import types

    from websockets.asyncio.client import connect
    from websockets.exceptions import InvalidStatus

    async def body():
        loop = asyncio.get_running_loop()
        master, slave = os.openpty()
        tty.setraw(slave)
        os.set_blocking(master, False)
        fd = open_serial(os.ttyname(slave), P.LINK_BAUD)
        bridge = Bridge(LatestFrame(loop), fd, {"robot": "dog1"})
        server = await start_server(bridge, "127.0.0.1", 0)
        url = f"ws://127.0.0.1:{server.sockets[0].getsockname()[1]}/control"

        def sent():
            try:
                data = os.read(master, 65536)
            except BlockingIOError:
                data = b""
            return [Command.decode(p) for p in SlipDecoder().feed(data)]

        try:
            async with connect(url) as c1, connect(url) as c2:
                assert json.loads(await c1.recv())["driver"] is True
                assert json.loads(await c2.recv())["driver"] is False
                on = json.dumps({"type": "command", "enable": True, "gait": "trot"})
                await c1.send(on)
                await asyncio.sleep(0.1)
                sent()
                await c2.send(json.dumps({"type": "command", "enable": True}))   # a viewer cannot drive
                await asyncio.sleep(0.1)
                assert sent() == []
                await c2.send(json.dumps({"type": "command", "enable": False}))  # but it can stop
                m1 = json.loads(await asyncio.wait_for(c1.recv(), 2))
                m2 = json.loads(await asyncio.wait_for(c2.recv(), 2))
                assert (m1["type"], m1["driver"]) == ("hello", False) and (m2["type"], m2["driver"]) == ("hello", True)
                await c1.send(on)                                                  # the old driver's next enable
                await asyncio.sleep(0.1)
                got = sent()
                assert len(got) == 1 and got[0] is not None and got[0].flags & 1 == 0, got
            for origin, ok in (
                (None, True),
                ("http://127.0.0.1", True),
                ("https://127.0.0.1:8443", True),
                ("http://127.0.0.1:8080", True),
                ("http://localhost", True),
                ("http://localhost:8080", True),
                ("http://[::1]", True),
                ("http://[::1]:8080", True),
                ("https://evil.example", False),
                ("http://127.0.0.1.evil.example", False),
                ("ws://127.0.0.1:8080", False),
                ("http://user@127.0.0.1:8080", False),
                ("http://user:pass@127.0.0.1:8080", False),
                ("http://:pass@127.0.0.1:8080", False),
                ("http://@127.0.0.1:8080", False),
                ("http://:@127.0.0.1:8080", False),
                ("http://127.0.0.1:8080/", False),
                ("http://127.0.0.1:8080/x", False),
                ("http://127.0.0.1:8080?", False),
                ("http://127.0.0.1:8080?q", False),
                ("http://127.0.0.1:8080#", False),
                ("http://127.0.0.1:8080#f", False),
                ("http://127.0.0.1:", False),
                ("http://127.0.0.1:0080", False),
                ("http://127.0.0.1:99999", False),
            ):
                if ok:
                    async with connect(url, origin=origin) as c:
                        await c.recv()
                else:
                    with pytest.raises(InvalidStatus):
                        async with connect(url, origin=origin):
                            pass
        finally:
            server.close()
            await server.wait_closed()
            bridge.detach(loop)
            for f in (master, slave):
                os.close(f)

    asyncio.run(body())

    class Client:  # hashable, as a ServerConnection is
        def __init__(self, buffered):
            self.transport = types.SimpleNamespace(get_write_buffer_size=lambda: buffered)

    def client(buffered):
        return Client(buffered)

    b = Bridge(None, None, {})
    fast, slow = client(0), client(10 ** 6)
    b.controls = {fast, slow}
    assert b._readers() == [fast]


def test_a_stop_reaches_the_teensy_before_a_stalled_driver_hears_of_it(monkeypatch):
    """Neon re-check 2026-12-02, dog1-code-4 F2 and F5. A second operator's stop waited on telling the old driver
    it had lost the link, and that send waits for a client that stopped reading: the stop could hang before it
    reached the Teensy. Now the stop is written first and both clients are told without waiting. The demoted
    driver's own disarmed commands still in flight reach the Teensy but do not take the link straight back."""
    from dog1_pi import server as srv

    told = []
    monkeypatch.setattr(srv, "broadcast", lambda cs, m: told.append((cs[0], json.loads(m)["driver"])))
    stop = json.dumps({"type": "command", "enable": False})

    class Client:
        def __init__(self, stalled=False):
            self.q, self.stalled = asyncio.Queue(), stalled

        async def send(self, m):
            if self.stalled:
                await asyncio.Event().wait()

        def __aiter__(self):
            return self

        async def __anext__(self):
            m = await self.q.get()
            if m is None:
                raise StopAsyncIteration
            return m

    async def body():
        b = Bridge(None, None, {})
        written = []
        b._write = lambda data, flags: written.append(flags)
        c1, c2 = Client(stalled=True), Client()
        b.driver = c1
        t2 = asyncio.create_task(b._control(c2))
        c2.q.put_nowait(stop)
        await asyncio.sleep(0.05)
        assert len(written) == 1 and not written[0] & 1
        # Initial viewer hello for c2 plus takeover notifications are all queued synchronously via broadcast (NEON-R2-2).
        assert b.driver is c2 and told == [(c2, False), (c1, False), (c2, True)]
        c1.stalled = False
        t1 = asyncio.create_task(b._control(c1))
        c1.q.put_nowait(stop)                 # the demoted driver's keepalive, already in flight
        await asyncio.sleep(0.05)
        assert len(written) == 2 and b.driver is c2
        b._demoted[c1] -= 1.0
        c1.q.put_nowait(stop)                 # a deliberate stop after the grace takes over as before
        await asyncio.sleep(0.05)
        assert len(written) == 3 and b.driver is c1
        for c in (c1, c2):
            c.q.put_nowait(None)
        await asyncio.wait_for(asyncio.gather(t1, t2), 2)

    asyncio.run(body())


def test_a_stop_after_the_new_driver_arms_takes_the_link_back(monkeypatch):
    """Neon re-check 2026-12-02, dog1-code-7 R1. Inside the grace after a takeover, the old driver's stop reached the
    Teensy but left the new driver in charge; if that driver had armed meanwhile, its next enable met the supervisor's
    edge and re-armed the legs. The grace now ends when the new driver enables, so a stop from then on takes over."""
    from dog1_pi import server as srv

    monkeypatch.setattr(srv, "broadcast", lambda cs, m: None)
    stop = json.dumps({"type": "command", "enable": False})
    arm = json.dumps({"type": "command", "enable": True})

    class Client:
        def __init__(self):
            self.q = asyncio.Queue()

        async def send(self, m):
            pass

        def __aiter__(self):
            return self

        async def __anext__(self):
            m = await self.q.get()
            if m is None:
                raise StopAsyncIteration
            return m

    async def body():
        b = Bridge(None, None, {})
        written = []
        b._write = lambda data, flags: written.append(flags)
        c1, c2 = Client(), Client()
        t1 = asyncio.create_task(b._control(c1))
        await asyncio.sleep(0.02)
        assert b.driver is c1
        t2 = asyncio.create_task(b._control(c2))
        c2.q.put_nowait(stop)                 # c2 stops the dog and takes the link
        await asyncio.sleep(0.02)
        assert b.driver is c2
        c1.q.put_nowait(stop)                 # c1's keepalive in flight: reaches the Teensy, no takeover
        await asyncio.sleep(0.02)
        assert b.driver is c2 and written == [0, 0]
        c2.q.put_nowait(arm)                  # c2 arms well inside the grace
        await asyncio.sleep(0.02)
        assert written[-1] & 1
        c1.q.put_nowait(stop)                 # operator 1 presses Disarm, still inside the grace
        await asyncio.sleep(0.02)
        assert not written[-1] & 1 and b.driver is c1
        n = len(written)
        c2.q.put_nowait(arm)                  # c2's next enable is dropped, so nothing re-arms
        await asyncio.sleep(0.02)
        assert len(written) == n
        for c in (c1, c2):
            c.q.put_nowait(None)
        await asyncio.wait_for(asyncio.gather(t1, t2), 2)

    asyncio.run(body())

def test_frames_wait_in_one_slot_not_a_queue():
    """Neon review 2026-12-02 dog1 minor (camera.py:28-33). Every camera frame scheduled its own wakeup on the event
    loop, so a stalled loop held one JPEG per frame toward the 512 MB limit. Now the newest frame waits in one slot
    and at most one wakeup is pending."""
    class Loop:
        def __init__(self):
            self.calls = []

        def call_soon_threadsafe(self, fn, *args):
            self.calls.append((fn, args))

    loop = Loop()
    lf = LatestFrame(loop)
    for i in range(100):
        lf.publish(bytes([i]))
    assert len(loop.calls) == 1
    fn, args = loop.calls.pop()
    fn(*args)
    assert lf._frame == bytes([99]) and lf._seq == 1
    lf.publish(b"x")
    assert len(loop.calls) == 1


def test_bridge_refuses_clients_without_the_token():
    """Anyone who can reach the port could otherwise arm the robot, from any device or web page on the
    network (D41)."""
    from websockets.asyncio.client import connect
    from websockets.exceptions import InvalidStatus

    async def body():
        loop = asyncio.get_running_loop()
        bridge = Bridge(LatestFrame(loop), None, {"robot": "dog1"}, token="s3cret")
        server = await start_server(bridge, "127.0.0.1", 0)
        port = server.sockets[0].getsockname()[1]
        try:
            for path in ("/control", "/video", "/control?token=wrong", "/video?token="):
                with pytest.raises(InvalidStatus):
                    async with connect(f"ws://127.0.0.1:{port}{path}"):
                        pass
            async with connect(f"ws://127.0.0.1:{port}/control?token=s3cret") as c:
                assert json.loads(await c.recv())["driver"] is True
        finally:
            server.close()
            await server.wait_closed()
            bridge.detach(loop)

    asyncio.run(body())


def test_streamer_needs_a_token_off_loopback():
    r = subprocess.run([PY, "-m", "dog1_pi", "--source", "synthetic", "--serial", "none", "--host", "0.0.0.0",
                        "--port", "0"], cwd=ROOT / "firmware" / "pi", capture_output=True, text=True, timeout=60)
    assert r.returncode != 0 and "without --token-file" in r.stderr
    assert "--token-file /opt/dog1/token" in (ROOT / "firmware" / "pi" / "dog1-pi.service").read_text()


def test_streamer_memory_within_budget():
    """Peak RSS of the streamer process while streaming 720p30 (synthetic source).
    Measured on the Mac; the Pi's picamera2 path is not exercised here."""
    from websockets.sync.client import connect

    port = free_port()
    proc = subprocess.Popen([PY, "-m", "dog1_pi", "--source", "synthetic", "--serial", "none",
                             "--host", "127.0.0.1", "--port", str(port)],
                            cwd=ROOT / "firmware" / "pi", stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        wait_port(port, proc, 30)
        peak_kb, frames = 0, 0
        with connect(f"ws://127.0.0.1:{port}/video", max_size=1 << 23) as ws:
            end = time.monotonic() + 4.0
            while time.monotonic() < end:
                ws.recv(timeout=5)
                frames += 1
                if frames % 5 == 0:
                    out = subprocess.run(["ps", "-o", "rss=", "-p", str(proc.pid)], capture_output=True, text=True)
                    peak_kb = max(peak_kb, int(out.stdout.strip() or 0))
        assert frames >= 60, f"only {frames} frames in 4 s"
        assert 0 < peak_kb / 1024 < P.PI4_STREAMER_RSS_LIMIT_MB, f"peak RSS {peak_kb / 1024:.0f} MB"
    finally:
        stop(proc)


def test_malformed_control_messages_are_dropped_and_counted_without_closing_socket():
    """Council R4 (OPUS-R4-5): unhashable gait (TypeError), huge ints (OverflowError), deeply
    nested JSON (RecursionError), and non-dict payloads must raise ValueError in protocol.py
    and be dropped/counted by Bridge._control without disconnecting the driver (D25)."""
    from dog1_pi.protocol import command_from_json
    from websockets.asyncio.client import connect

    for bad_obj in (
        {"type": "command", "gait": []},
        {"type": "command", "gait": {}},
        # OPUS-R51-2 (R3 / R5): unknown gait string and wrong-length joints must raise ValueError, not KeyError/1011.
        {"type": "command", "gait": "gallop"},
        {"type": "command", "gait": "joint", "joints": [0.0] * 11},
        {"type": "command", "gait": "joint", "joints": [0.0] * 13},
        {"type": "command", "gait": "joint", "joints": "not-a-list"},
        {"type": "command", "vx": 10 ** 400},
        {"type": "command", "wz": 1e308},
        {"type": "command", "joints": [10 ** 400] + [0.0] * 11},
        # OPUS-R50-2 (MB13): Python bool is an int subclass; JSON true/false must be rejected in numeric fields.
        {"type": "command", "vx": True},
        {"type": "command", "vy": False},
        {"type": "command", "wz": True},
        {"type": "command", "gait": "joint", "joints": [True] + [0.0] * 11},
        [1, 2, 3],
    ):
        with pytest.raises(ValueError):
            command_from_json(bad_obj, 0)

    async def body():
        loop = asyncio.get_running_loop()
        master, slave = os.openpty()
        tty.setraw(slave)
        os.set_blocking(master, False)
        fd = open_serial(os.ttyname(slave), P.LINK_BAUD)
        bridge = Bridge(LatestFrame(loop), fd, {"robot": "dog1"})
        server = await start_server(bridge, "127.0.0.1", 0)
        port = server.sockets[0].getsockname()[1]
        try:
            async with connect(f"ws://127.0.0.1:{port}/control") as ws:
                hello = json.loads(await asyncio.wait_for(ws.recv(), 2))
                assert hello["driver"] is True
                malformed = [
                    '{"type": "command", "gait": []}',
                    '{"type": "command", "gait": {}}',
                    '{"type": "command", "gait": "gallop"}',
                    json.dumps({"type": "command", "gait": "joint", "joints": [0.0] * 11}),
                    json.dumps({"type": "command", "gait": "joint", "joints": [0.0] * 13}),
                    '{"type": "command", "vx": ' + str(10 ** 400) + '}',
                    "[" * 1001 + "]" * 1001,
                    '{"type": "command", "vx": NaN}',
                    '{"type": "command", "wz": true}',
                    "[1, 2, 3]",
                ]
                for payload in malformed:
                    await ws.send(payload)
                # CARBON-R5-5: unexpected binary WebSocket frames on /control must also be
                # dropped and counted in stats["rejected"] without disconnecting the driver (D25).
                binary_payloads = [b"\x00\x01\x02\xff", b'{"type": "command", "enable": true}']
                for payload in binary_payloads:
                    await ws.send(payload)
                await ws.send(json.dumps({"type": "command", "enable": True, "gait": "trot", "vx": 120}))
                await asyncio.sleep(0.2)
                assert bridge.driver is not None, "driver disconnected on malformed payload"
                assert bridge.stats["rejected"] == len(malformed) + len(binary_payloads), bridge.stats
                data = os.read(master, 4096)
                got = [Command.decode(p) for p in SlipDecoder().feed(data)]
                assert len(got) == 1 and got[0] is not None
                assert got[0].flags == 1 and got[0].gait == GaitMode.TROT and got[0].vx_mm_s == 120
        finally:
            server.close()
            await server.wait_closed()
            bridge.detach(loop)
            for f in (master, slave):
                os.close(f)

    asyncio.run(body())


def test_r16_protocol_strict_bool_flags_and_server_hardening():
    """Council R15 / R16 (OPUS-R15-8, OPUS-R15-9, OPUS-R15-10, OPUS-R15-11, CARBON-R15-2):
    (1) Non-bool enable/resume/clear_fault values raise ValueError instead of turning into disarm/takeover.
    (2) Non-driver viewer clear_fault=True is dropped without writing or taking over driver.
    (3) Bridge(..., token='') raises ValueError rather than disabling auth & Origin checks.
    (4) Bridge._video() drains/rejects client frames without wedging max_queue or hanging wait_closed().
    (5) Disconnecting the promoted driver clears _demoted so the original driver re-acquires immediately.
    (6) Bridge(owns_fd=False) never closes a borrowed fd on _lost(), and start_server() binds before
        attaching the serial reader so a failed bind leaves no reader registered."""
    import socket
    from dog1_pi.protocol import command_from_json
    from websockets.asyncio.client import connect
    from websockets.exceptions import ConnectionClosed

    # (1) OPUS-R15-8: strict bool check on enable, resume, clear_fault
    for bad in (
        {"type": "command", "enable": 1},
        {"type": "command", "enable": 0},
        {"type": "command", "enable": "true"},
        {"type": "command", "enable": None},
        {"type": "command", "resume": 1},
        {"type": "command", "resume": "true"},
        {"type": "command", "clear_fault": "yes"},
        {"type": "command", "clear_fault": 1},
    ):
        with pytest.raises(ValueError):
            command_from_json(bad, 0)

    # (3) MAJOR-7: empty token rejected
    with pytest.raises(ValueError):
        Bridge(None, None, {}, token="")

    async def body():
        loop = asyncio.get_running_loop()

        # (1b) & (2): Server-level viewer {"enable": 1} and {"clear_fault": True}
        written = []
        br = Bridge(LatestFrame(loop), None, {"robot": "dog1"})
        br._write = lambda data, flags: written.append(flags)
        server = await start_server(br, "127.0.0.1", 0)
        port = server.sockets[0].getsockname()[1]
        try:
            async with connect(f"ws://127.0.0.1:{port}/control") as c1, connect(f"ws://127.0.0.1:{port}/control") as c2:
                assert json.loads(await c1.recv())["driver"] is True
                assert json.loads(await c2.recv())["driver"] is False
                orig_driver = br.driver
                await c2.send(json.dumps({"type": "command", "enable": 1}))
                await c2.send(json.dumps({"type": "command", "enable": False, "clear_fault": True}))
                await asyncio.sleep(0.08)
                assert written == [], f"invalid/viewer command forwarded: {written}"
                assert br.driver is orig_driver, "viewer hijacked driver"
                assert br.stats["rejected"] == 1, br.stats

            # (4) MAJOR-5: /video drains/rejects client frames and shuts down cleanly without hanging
            async with connect(f"ws://127.0.0.1:{port}/video") as v:
                try:
                    for _ in range(25):
                        await v.send(b"x" * 1024)
                    await asyncio.wait_for(v.recv(), 2.0)
                except ConnectionClosed as exc:
                    assert exc.rcvd is None or exc.rcvd.code == 1008
        finally:
            server.close()
            await asyncio.wait_for(server.wait_closed(), 2.0)
            br.detach(loop)

        # (5) OPUS-R15-10: c1 drives -> c2 stops & takes over -> c2 disconnects inside DEMOTED_GRACE_S -> c1 stops -> c1 is driver
        written2 = []
        br2 = Bridge(LatestFrame(loop), None, {"robot": "dog1"})
        br2._write = lambda data, flags: written2.append(flags)
        server2 = await start_server(br2, "127.0.0.1", 0)
        port2 = server2.sockets[0].getsockname()[1]
        try:
            async with connect(f"ws://127.0.0.1:{port2}/control") as c1:
                assert json.loads(await c1.recv())["driver"] is True
                async with connect(f"ws://127.0.0.1:{port2}/control") as c2:
                    assert json.loads(await c2.recv())["driver"] is False
                    await c2.send(json.dumps({"type": "command", "enable": False}))
                    m1 = json.loads(await asyncio.wait_for(c1.recv(), 2))
                    m2 = json.loads(await asyncio.wait_for(c2.recv(), 2))
                    assert m1["driver"] is False and m2["driver"] is True
                # c2 disconnected inside DEMOTED_GRACE_S; c1 hears has_driver: False
                m_gone = json.loads(await asyncio.wait_for(c1.recv(), 2))
                assert m_gone["driver"] is False and m_gone["has_driver"] is False
                await c1.send(json.dumps({"type": "command", "enable": False}))
                m_back = json.loads(await asyncio.wait_for(c1.recv(), 2))
                assert m_back["driver"] is True and m_back["has_driver"] is True
        finally:
            server2.close()
            await asyncio.wait_for(server2.wait_closed(), 2.0)
            br2.detach(loop)

        # (6a) OPUS-R15-11: borrowed fd (owns_fd=False) is NOT closed by Bridge._lost()
        a, b = socket.socketpair()
        try:
            a_fd = a.fileno()
            br3 = Bridge(LatestFrame(loop), a_fd, {"robot": "dog1"}, owns_fd=False)
            br3.attach(loop)
            br3._lost("simulated eof")
            assert br3.fd is None
            # The borrowed fd must still be open and owned by `a` (os.fstat succeeds, no double-close).
            os.fstat(a_fd)
            br3.detach(loop)
        finally:
            a.close()
            b.close()

        # (6b) OPUS-R15-11: failed start_server() bind leaves NO serial reader registered on loop
        a2, b2 = socket.socketpair()
        blocker = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            blocker.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            blocker.bind(("127.0.0.1", 0))
            blocker.listen(1)
            busy_port = blocker.getsockname()[1]
            br4 = Bridge(LatestFrame(loop), a2.fileno(), {"robot": "dog1"}, owns_fd=False)
            with pytest.raises(OSError):
                await start_server(br4, "127.0.0.1", busy_port)
            # No reader was registered (remove_reader returns False).
            assert loop.remove_reader(a2.fileno()) is False
        finally:
            blocker.close()
            a2.close()
            b2.close()

    asyncio.run(body())


def test_r17_pi_bridge_startup_cleanup_keepalive_demoted_and_serial_hardening(monkeypatch, caplog):
    """Council R17 + R22 (NEON-R16-5, PI-MAJ-1, PI-MIN-3, PI-MIN-4, OPUS-R21-1):
    (1) __main__.amain() cleans up serial fd on bind failure, degrades gracefully on camera startup
        failure (keeping /control serving telemetry & disarm with video=False), and cleans up server
        & serial fd on shutdown without calling stop() on an unstarted source.
    (2) WRITE_BUFFER_MAX == 16 KiB (< websockets' 32 KiB write_limit) and default keepalive
        (ping_interval=5, ping_timeout=5, close_timeout=2) reap a vanished non-reading driver
        even under continuous telemetry flood.
    (3) Bridge._demoted is a per-client dict so overlapping takeovers inside DEMOTED_GRACE_S
        neither evict nor clobber earlier clients' grace periods.
    (4) open_serial() clears PARMRK|INLCR|IGNCR|IXOFF|CRTSCTS|CSTOPB, applies TIOCEXCL, and
        runs tcflush(TCIOFLUSH)."""
    import base64
    import fcntl
    import inspect
    import socket
    import termios

    from dog1_pi import __main__ as pi_main
    from dog1_pi import server as srv

    # (2a) Verify keepalive defaults and 16 KiB cap
    assert srv.WRITE_BUFFER_MAX == 16 * 1024
    sig = inspect.signature(srv.start_server)
    assert sig.parameters["ping_interval"].default == 5.0
    assert sig.parameters["ping_timeout"].default == 5.0
    assert sig.parameters["close_timeout"].default == 2.0

    # (4) PI-MIN-3: termios dirty flags cleared, TIOCEXCL applied, stale bytes flushed
    m_pty, s_pty = os.openpty()
    try:
        tty.setraw(s_pty)
        dirty = termios.tcgetattr(s_pty)
        dirty[0] |= (
            termios.PARMRK | termios.INLCR | termios.IGNCR | termios.IXOFF
            | termios.IGNBRK | termios.IGNPAR | termios.IXANY
        )
        dirty[2] |= getattr(termios, "CRTSCTS", 0) | termios.CSTOPB
        termios.tcsetattr(s_pty, termios.TCSANOW, dirty)
        os.write(m_pty, b"stale_rx_bytes")

        ioctl_calls = []
        real_ioctl = fcntl.ioctl

        def spy_ioctl(fd, req, *args, **kwargs):
            ioctl_calls.append((fd, req))
            return real_ioctl(fd, req, *args, **kwargs)

        monkeypatch.setattr(fcntl, "ioctl", spy_ioctl)
        ser_fd = open_serial(os.ttyname(s_pty), P.LINK_BAUD)
        try:
            if hasattr(termios, "TIOCEXCL"):
                assert (ser_fd, termios.TIOCEXCL) in ioctl_calls, ioctl_calls
            clean = termios.tcgetattr(ser_fd)
            bad_in = (
                termios.PARMRK | termios.INLCR | termios.IGNCR | termios.IXOFF
                | termios.IGNBRK | termios.IGNPAR | termios.IXANY
            )
            assert (clean[0] & bad_in) == 0, f"dirty iflag remained: {clean[0]:#x}"
            bad_c = getattr(termios, "CRTSCTS", 0) | termios.CSTOPB
            assert (clean[2] & bad_c) == 0, f"dirty cflag remained: {clean[2]:#x}"
            assert (clean[2] & (termios.CLOCAL | termios.CREAD)) == (termios.CLOCAL | termios.CREAD)
            with pytest.raises(BlockingIOError):
                os.read(ser_fd, 64)
        finally:
            os.close(ser_fd)
    finally:
        os.close(m_pty)
        os.close(s_pty)

    async def body():
        loop = asyncio.get_running_loop()

        # (1a) NEON-R16-5: amain() bind failure closes opened serial fd and does not leave camera running
        blocker = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        m1, s1 = os.openpty()
        tty.setraw(s1)
        events = []
        opened_fds = []

        class SpySource:
            def __init__(self, *args):
                pass

            def start(self):
                events.append("start")

            def stop(self):
                events.append("stop")

        real_open_serial = pi_main.open_serial

        def track_open(path, baud):
            fd = real_open_serial(path, baud)
            opened_fds.append(fd)
            return fd

        monkeypatch.setattr(pi_main, "SyntheticSource", SpySource)
        monkeypatch.setattr(pi_main, "open_serial", track_open)
        try:
            blocker.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            blocker.bind(("127.0.0.1", 0))
            blocker.listen(1)
            busy_port = blocker.getsockname()[1]
            args = pi_main.parse([
                "--source", "synthetic", "--serial", os.ttyname(s1),
                "--host", "127.0.0.1", "--port", str(busy_port),
            ])
            with pytest.raises(OSError):
                await pi_main.amain(args)
            assert len(opened_fds) == 1
            with pytest.raises(OSError):
                os.fstat(opened_fds[0])  # serial fd was closed on bind failure
            assert events == [] or events == ["start", "stop"], events
        finally:
            blocker.close()
            os.close(m1)
            os.close(s1)

        # (1b) OPUS-R21-1 (replaces NEON-R16-5 fail-exit): source.start() failure degrades gracefully —
        # logs a warning, keeps /control serving telemetry & commands (including Disarm) with video=False
        # in hello, closes /video cleanly with camera-unavailable status, and still cleans up server &
        # serial fd on shutdown without calling stop() on the unstarted source.
        from websockets.asyncio.client import connect
        from websockets.exceptions import ConnectionClosed

        m2, s2 = os.openpty()
        tty.setraw(s2)
        os.set_blocking(m2, False)
        opened_fds.clear()
        started_servers = []
        real_start_server = pi_main.start_server

        async def spy_start_server(*a, **kw):
            srv_obj = await real_start_server(*a, **kw)
            started_servers.append(srv_obj)
            return srv_obj

        class FailingSource:
            def __init__(self, *args):
                pass

            def start(self):
                raise RuntimeError("camera missing")

            def stop(self):
                events.append("unexpected_stop")

        monkeypatch.setattr(pi_main, "SyntheticSource", FailingSource)
        monkeypatch.setattr(pi_main, "start_server", spy_start_server)
        task2 = None
        try:
            args2 = pi_main.parse([
                "--source", "synthetic", "--serial", os.ttyname(s2),
                "--host", "127.0.0.1", "--port", "0",
            ])
            task2 = asyncio.create_task(pi_main.amain(args2))
            deadline = time.monotonic() + 2.0
            while not started_servers and not task2.done() and time.monotonic() < deadline:
                await asyncio.sleep(0.01)
            assert not task2.done(), f"OPUS-R21-1: amain() exited on camera failure: {task2.exception()!r}"
            assert started_servers, "server never bound"
            port2 = started_servers[0].sockets[0].getsockname()[1]
            # Give amain() a turn past source.start() to confirm it stays alive serving /control.
            await asyncio.sleep(0.05)
            assert not task2.done(), f"OPUS-R21-1: amain() exited after source.start() failure: {task2.exception()!r}"
            assert any(
                "camera failed to start" in rec.getMessage() and "camera missing" in rec.getMessage()
                for rec in caplog.records
            ), [rec.getMessage() for rec in caplog.records]

            # /control must stay fully operational: hello reports driver=True & video=False,
            # commands (including Disarm) reach the serial pty, and telemetry returns to clients.
            async with connect(f"ws://127.0.0.1:{port2}/control") as ctrl_ws:
                hello = json.loads(await asyncio.wait_for(ctrl_ws.recv(), 2.0))
                assert hello["type"] == "hello" and hello["driver"] is True, hello
                assert hello.get("video") is False, f"expected video=False in hello: {hello}"
                await ctrl_ws.send(json.dumps({"type": "command", "enable": False, "gait": "stand"}))
                await asyncio.sleep(0.05)
                raw_cmd = os.read(m2, 4096)
                cmds = [Command.decode(p) for p in SlipDecoder().feed(raw_cmd)]
                assert len(cmds) == 1 and cmds[0] is not None and (cmds[0].flags & 1) == 0, cmds
                os.write(m2, Telemetry(7, 1, 0, 0, 1, 0x01, 0, 0, 650, tuple(0 for _ in range(12))).encode())
                tel = json.loads(await asyncio.wait_for(ctrl_ws.recv(), 2.0))
                assert tel["type"] == "telemetry" and tel["mode"] == "active" and tel["range_mm"] == 650

            # /video closes cleanly with camera-unavailable status instead of crashing or hanging.
            async with connect(f"ws://127.0.0.1:{port2}/video") as vid_ws:
                with pytest.raises(ConnectionClosed) as exc_info:
                    await asyncio.wait_for(vid_ws.recv(), 2.0)
                assert exc_info.value.rcvd is not None
                assert exc_info.value.rcvd.code == 1011
                assert "camera" in exc_info.value.rcvd.reason.lower()

            # Clean shutdown still closes the server & serial fd and never calls stop() on unstarted source.
            task2.cancel()
            with pytest.raises(asyncio.CancelledError):
                await task2
            assert len(opened_fds) == 1
            with pytest.raises(OSError):
                os.fstat(opened_fds[0])  # serial fd closed on shutdown
            assert "unexpected_stop" not in events
        finally:
            if task2 is not None and not task2.done():
                task2.cancel()
                try:
                    await task2
                except BaseException:
                    pass
            os.close(m2)
            os.close(s2)

        # (3) PI-MIN-4: _demoted is a per-client dict; 3-client overlapping takeover + empty-seat non-clobber
        stop_msg = json.dumps({"type": "command", "enable": False})

        class FakeClient:
            def __init__(self):
                self.q = asyncio.Queue()

            def __aiter__(self):
                return self

            async def __anext__(self):
                m = await self.q.get()
                if m is None:
                    raise StopAsyncIteration
                return m

        with monkeypatch.context() as mp:
            mp.setattr(srv, "broadcast", lambda cs, m: None)
            b_dem = Bridge(None, None, {})
            assert isinstance(b_dem._demoted, dict)
            written_dem = []
            b_dem._write = lambda data, flags: written_dem.append(flags)
            c1, c2, c3 = FakeClient(), FakeClient(), FakeClient()
            t1 = asyncio.create_task(b_dem._control(c1))
            await asyncio.sleep(0.01)
            assert b_dem.driver is c1
            t2 = asyncio.create_task(b_dem._control(c2))
            t3 = asyncio.create_task(b_dem._control(c3))
            await asyncio.sleep(0.01)
            c2.q.put_nowait(stop_msg)  # c2 takes over -> c1 demoted
            await asyncio.sleep(0.02)
            assert b_dem.driver is c2 and c1 in b_dem._demoted
            c3.q.put_nowait(stop_msg)  # c3 takes over inside grace -> c1 AND c2 both demoted
            await asyncio.sleep(0.02)
            assert b_dem.driver is c3 and c1 in b_dem._demoted and c2 in b_dem._demoted
            c1.q.put_nowait(stop_msg)  # c1's in-flight stop must NOT evict c3
            c2.q.put_nowait(stop_msg)  # c2's in-flight stop must NOT evict c3
            await asyncio.sleep(0.02)
            assert b_dem.driver is c3 and len(written_dem) == 4
            # Empty-seat takeover must not store None or clobber another client's grace entry
            b_dem.driver = None
            b_dem._take_over(c3)
            assert None not in b_dem._demoted and c1 in b_dem._demoted
            for c in (c1, c2, c3):
                c.q.put_nowait(None)
            await asyncio.wait_for(asyncio.gather(t1, t2, t3), 2)

        # (2b) PI-MAJ-1: vanished non-reading driver loses seat quickly even under continuous telemetry flood
        sa, sb = socket.socketpair()
        sa.setblocking(False)
        sb.setblocking(False)
        br = Bridge(LatestFrame(loop), sa.fileno(), {"robot": "dog1"}, owns_fd=False)
        server = await start_server(
            br, "127.0.0.1", 0, ping_interval=0.2, ping_timeout=0.2, close_timeout=0.2,
        )
        port = server.sockets[0].getsockname()[1]
        raw_cli = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        raw_cli.setblocking(False)
        try:
            raw_cli.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4096)
            await loop.sock_connect(raw_cli, ("127.0.0.1", port))
            key = base64.b64encode(b"0123456789abcdef").decode()
            req = (
                f"GET /control HTTP/1.1\r\n"
                f"Host: 127.0.0.1:{port}\r\n"
                f"Upgrade: websocket\r\n"
                f"Connection: Upgrade\r\n"
                f"Sec-WebSocket-Key: {key}\r\n"
                f"Sec-WebSocket-Version: 13\r\n\r\n"
            ).encode()
            await loop.sock_sendall(raw_cli, req)
            # Read only the HTTP 101 response header, then NEVER read again (simulating vanished Wi-Fi peer)
            hdr = b""
            while b"\r\n\r\n" not in hdr:
                hdr += await asyncio.wait_for(loop.sock_recv(raw_cli, 4096), 2.0)
            assert b"101 " in hdr
            for _ in range(50):
                if br.driver is not None:
                    break
                await asyncio.sleep(0.01)
            assert br.driver is not None
            srv_sock = br.driver.transport.get_extra_info("socket")
            if srv_sock is not None:
                srv_sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4096)
            # Flood telemetry continuously; WRITE_BUFFER_MAX (16 KiB) must keep transport unpaused so ping times out
            pkt = Telemetry(1, 1, 0, 0, 1, 0x01, 10, -10, 500, tuple(range(12))).encode()
            burst = pkt * 50
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline and br.driver is not None:
                try:
                    sb.send(burst)
                except BlockingIOError:
                    pass
                await asyncio.sleep(0.01)
            assert br.stats["telemetry"] > 0
            assert br.driver is None, "vanished driver kept seat under telemetry flood (PI-MAJ-1)"
        finally:
            raw_cli.close()
            server.close()
            await asyncio.wait_for(server.wait_closed(), 3.0)
            br.detach(loop)
            sa.close()
            sb.close()

    import logging

    with caplog.at_level(logging.WARNING, logger="dog1_pi"):
        asyncio.run(body())


def test_bridge_detach_closes_owned_and_reopened_fds_without_closing_borrowed_fds():
    """CARBON-R16-2: Bridge.detach(loop) must always close self.fd when owns_fd=True (both initial
    owned fds — attached or unattached — and fds opened by _try_reopen()), clear tx queues and
    self.fd, stay idempotent on repeat detach, and leave borrowed (owns_fd=False) fds open."""
    import socket

    async def body():
        loop = asyncio.get_running_loop()

        # (a) Attached owned fd (owns_fd=True default): closed on detach, tx cleared, idempotent.
        r1, w1 = os.pipe()
        os.set_blocking(r1, False)
        try:
            br1 = Bridge(LatestFrame(loop), r1, {"robot": "dog1"})
            br1.attach(loop)
            br1.tx.append((0, _QueuedCommand(Command(0, 0), 1)))
            br1.tx_buf.extend(b"partial")
            br1.detach(loop)
            assert br1.fd is None and br1.loop is None
            assert not br1.tx and not br1.tx_buf
            with pytest.raises(OSError):
                os.fstat(r1)  # owned fd must be closed by detach()
            br1.detach(loop)  # idempotent
        finally:
            os.close(w1)
            try:
                os.close(r1)
            except OSError:
                pass

        # (b) Unattached owned fd (e.g. start_server() failed before attach()): still closed on detach.
        r2, w2 = os.pipe()
        try:
            br2 = Bridge(LatestFrame(loop), r2, {"robot": "dog1"})
            br2.detach(loop)
            assert br2.fd is None
            with pytest.raises(OSError):
                os.fstat(r2)
        finally:
            os.close(w2)
            try:
                os.close(r2)
            except OSError:
                pass

        # (c) Reopened fd via _try_reopen() (even starting from owns_fd=False): reopened fd is closed on detach.
        sa, sb = socket.socketpair()
        r3, w3 = os.pipe()
        os.set_blocking(r3, False)
        try:
            br3 = Bridge(LatestFrame(loop), sa.fileno(), {"robot": "dog1"}, reopen=lambda: r3, owns_fd=False)
            br3.attach(loop)
            br3._lost("simulated disconnect")
            # Borrowed initial fd must stay open; cancel scheduled timer and invoke _try_reopen directly.
            os.fstat(sa.fileno())
            if br3._retry is not None:
                br3._retry.cancel()
                br3._retry = None
            br3._try_reopen(0.5)
            assert br3.fd == r3 and br3.owns_fd is True
            br3.detach(loop)
            assert br3.fd is None
            with pytest.raises(OSError):
                os.fstat(r3)  # reopened fd must be closed by detach()
            os.fstat(sa.fileno())  # borrowed original socket still open
        finally:
            sa.close()
            sb.close()
            os.close(w3)
            try:
                os.close(r3)
            except OSError:
                pass

        # (d) Borrowed fd (owns_fd=False, never reopened — e.g. SimServer socketpair): stays open on detach.
        sc, sd = socket.socketpair()
        try:
            sc_fd = sc.fileno()
            br4 = Bridge(LatestFrame(loop), sc_fd, {"robot": "dog1"}, owns_fd=False)
            br4.attach(loop)
            br4.detach(loop)
            assert br4.fd is None
            assert loop.remove_reader(sc_fd) is False
            os.fstat(sc_fd)  # borrowed fd must NOT be closed
        finally:
            sc.close()
            sd.close()

    asyncio.run(body())


def test_r18_stalled_video_client_keepalive_and_shutdown_do_not_hang():
    """Council R18 (NEON-R17-1): a non-reading /video client receiving realistic >= 64 KiB frames
    must never trip websockets' 32 KiB pause_writing() -> drain() deadlock. Both (a) keepalive
    reaping under continuous streaming and (b) server.close(); server.wait_closed() while stalled
    mid-stream must complete cleanly within their configured timeouts."""
    import base64
    import socket

    async def open_raw_video(loop: asyncio.AbstractEventLoop, port: int) -> socket.socket:
        cli = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        cli.setblocking(False)
        await loop.sock_connect(cli, ("127.0.0.1", port))
        key = base64.b64encode(b"0123456789abcdef").decode()
        req = (
            f"GET /video HTTP/1.1\r\n"
            f"Host: 127.0.0.1:{port}\r\n"
            f"Upgrade: websocket\r\n"
            f"Connection: Upgrade\r\n"
            f"Sec-WebSocket-Key: {key}\r\n"
            f"Sec-WebSocket-Version: 13\r\n\r\n"
        ).encode()
        await loop.sock_sendall(cli, req)
        hdr = b""
        while b"\r\n\r\n" not in hdr:
            hdr += await asyncio.wait_for(loop.sock_recv(cli, 4096), 2.0)
        assert b"101 " in hdr
        return cli

    frame_64k = b"\xff\xd8" + bytes(range(256)) * 256 + b"\xff\xd9"  # 65,540 B (> 32 KiB write_limit)

    async def body():
        loop = asyncio.get_running_loop()

        # (a) Keepalive reaps a vanished non-reading /video client under continuous 64 KiB streaming.
        frames_a = LatestFrame(loop)
        br_a = Bridge(frames_a, None, {"robot": "dog1"})
        srv_a = await start_server(
            br_a, "127.0.0.1", 0, ping_interval=0.25, ping_timeout=0.25, close_timeout=0.25,
        )
        port_a = srv_a.sockets[0].getsockname()[1]
        cli_a = None
        try:
            cli_a = await open_raw_video(loop, port_a)
            for _ in range(50):
                if srv_a.all_connections:
                    break
                await asyncio.sleep(0.01)
            assert len(srv_a.all_connections) == 1
            ws_a = next(iter(srv_a.all_connections))
            saw_buffered = False
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline and (srv_a.all_connections or srv_a.handler_tasks):
                frames_a.publish(frame_64k)
                t = getattr(ws_a, "transport", None)
                if t is not None and t.get_write_buffer_size() > 0:
                    saw_buffered = True
                    assert ws_a.paused is False, "stalled /video client tripped pause_writing()"
                await asyncio.sleep(0.005)
            assert saw_buffered, "test did not fill SO_SNDBUF enough to buffer a /video frame"
            assert len(srv_a.all_connections) == 0, f"leaked /video conn: {srv_a.all_connections}"
            assert len(srv_a.handler_tasks) == 0, f"leaked /video handler: {srv_a.handler_tasks}"
        finally:
            if cli_a is not None:
                cli_a.close()
            for c in list(srv_a.all_connections):
                if getattr(c, "transport", None) is not None:
                    c.transport.abort()
            srv_a.close()
            await asyncio.wait_for(srv_a.wait_closed(), 2.0)
            br_a.detach(loop)

        # (b) server.close(); server.wait_closed() completes within close_timeout while stalled mid-stream.
        frames_b = LatestFrame(loop)
        br_b = Bridge(frames_b, None, {"robot": "dog1"})
        srv_b = await start_server(
            br_b, "127.0.0.1", 0, ping_interval=5.0, ping_timeout=5.0, close_timeout=0.25,
        )
        port_b = srv_b.sockets[0].getsockname()[1]
        cli_b = None
        try:
            cli_b = await open_raw_video(loop, port_b)
            for _ in range(50):
                if srv_b.all_connections:
                    break
                await asyncio.sleep(0.01)
            assert len(srv_b.all_connections) == 1
            ws_b = next(iter(srv_b.all_connections))
            # Fill SO_SNDBUF until asyncio buffers a frame in ws_b.transport, then publish 5 more frames
            # so any unguarded write would push past websockets' 32 KiB write_limit and trip pause_writing().
            fill_end = time.monotonic() + 2.0
            while time.monotonic() < fill_end and ws_b.transport.get_write_buffer_size() == 0:
                frames_b.publish(frame_64k)
                await asyncio.sleep(0.005)
            assert ws_b.transport.get_write_buffer_size() > 0
            for _ in range(5):
                frames_b.publish(frame_64k)
                await asyncio.sleep(0.005)
            assert ws_b.paused is False, "stalled /video client tripped pause_writing() before close()"
            # Keep streaming while closing the server: wait_closed() must honor close_timeout=0.25 s.
            stop_pub = False

            async def streamer():
                while not stop_pub:
                    frames_b.publish(frame_64k)
                    await asyncio.sleep(0.005)

            pub_task = asyncio.create_task(streamer())
            try:
                srv_b.close()
                await asyncio.wait_for(srv_b.wait_closed(), 2.0)
            finally:
                stop_pub = True
                await pub_task
            assert len(srv_b.all_connections) == 0
            assert len(srv_b.handler_tasks) == 0
        finally:
            if cli_b is not None:
                cli_b.close()
            for c in list(srv_b.all_connections):
                if getattr(c, "transport", None) is not None:
                    c.transport.abort()
            srv_b.close()
            await asyncio.wait_for(srv_b.wait_closed(), 2.0)
            br_b.detach(loop)

    asyncio.run(body())


def test_r19_ping_flood_from_non_reading_client_aborts_cleanly_on_control_and_video(caplog):
    """Council R19 (CARBON-R18-1): a non-reading client flooding RFC 6455 PING control frames
    to /control or idle /video must never wedge bridge.driver past the D25/D41 <= 12 s contract,
    grow user-space PONG write buffers without bound, emit asyncio conn-lost write warnings, or
    deadlock server.close(); server.wait_closed(). Meanwhile a healthy /video client must still
    receive a 400 KiB JPEG frame cleanly."""
    import base64
    import logging
    import socket

    from dog1_pi import server as srv_mod
    from websockets.asyncio.client import connect

    def make_masked_ping(payload: bytes = b"x" * 125) -> bytes:
        mask = b"\x01\x02\x03\x04"
        masked = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
        return bytes([0x89, 0x80 | len(payload)]) + mask + masked

    async def open_raw_ws(loop: asyncio.AbstractEventLoop, port: int, path: str) -> socket.socket:
        cli = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        cli.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4096)
        cli.setblocking(False)
        await loop.sock_connect(cli, ("127.0.0.1", port))
        key = base64.b64encode(b"0123456789abcdef").decode()
        req = (
            f"GET {path} HTTP/1.1\r\n"
            f"Host: 127.0.0.1:{port}\r\n"
            f"Upgrade: websocket\r\n"
            f"Connection: Upgrade\r\n"
            f"Sec-WebSocket-Key: {key}\r\n"
            f"Sec-WebSocket-Version: 13\r\n\r\n"
        ).encode()
        await loop.sock_sendall(cli, req)
        hdr = b""
        while b"\r\n\r\n" not in hdr:
            hdr += await asyncio.wait_for(loop.sock_recv(cli, 4096), 2.0)
        assert b"101 " in hdr
        return cli

    async def send_ping_burst(sock: socket.socket, burst: bytes, ws_ref) -> int:
        sent = 0
        max_wbuf = 0
        for _ in range(40):
            t = getattr(ws_ref, "transport", None)
            if t is not None:
                max_wbuf = max(max_wbuf, t.get_write_buffer_size())
            if sent >= len(burst):
                break
            try:
                sent += sock.send(burst[sent:])
            except BlockingIOError:
                pass
            except OSError:
                break
            await asyncio.sleep(0.005)
        t = getattr(ws_ref, "transport", None)
        if t is not None:
            max_wbuf = max(max_wbuf, t.get_write_buffer_size())
        return max_wbuf

    ping_burst = make_masked_ping() * 4000  # ~524 KB of RFC 6455 PING frames

    async def body():
        loop = asyncio.get_running_loop()

        # (a) /control: non-reading driver sending PING floods loses bridge.driver, stays bounded,
        #     and allows server.close(); server.wait_closed() without TimeoutError.
        sa, sb = socket.socketpair()
        sa.setblocking(False)
        sb.setblocking(False)
        br_c = Bridge(LatestFrame(loop), sa.fileno(), {"robot": "dog1"}, owns_fd=False)
        srv_c = await start_server(
            br_c, "127.0.0.1", 0, ping_interval=0.15, ping_timeout=0.15, close_timeout=0.15,
        )
        port_c = srv_c.sockets[0].getsockname()[1]
        cli_c = None
        try:
            cli_c = await open_raw_ws(loop, port_c, "/control")
            for _ in range(50):
                if br_c.driver is not None:
                    break
                await asyncio.sleep(0.01)
            assert br_c.driver is not None
            ws_c = br_c.driver
            srv_sock = ws_c.transport.get_extra_info("socket")
            if srv_sock is not None:
                srv_sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4096)

            max_wbuf_c = 0
            for _ in range(2):
                max_wbuf_c = max(max_wbuf_c, await send_ping_burst(cli_c, ping_burst, ws_c))
                await asyncio.sleep(0.02)

            deadline = time.monotonic() + 1.0
            while time.monotonic() < deadline and (br_c.driver is not None or srv_c.all_connections or srv_c.handler_tasks):
                await asyncio.sleep(0.01)

            assert max_wbuf_c <= 64 * 1024, f"/control PONG buffer grew unbounded: {max_wbuf_c} B"
            assert br_c.driver is None, "bridge.driver remained wedged after /control PING flood"
            assert len(br_c.controls) == 0, f"leaked /control client: {br_c.controls}"
            assert len(srv_c.all_connections) == 0, f"leaked /control connection: {srv_c.all_connections}"
            assert len(srv_c.handler_tasks) == 0, f"leaked /control handler: {srv_c.handler_tasks}"

            srv_c.close()
            await asyncio.wait_for(srv_c.wait_closed(), 0.5)
        finally:
            if cli_c is not None:
                cli_c.close()
            for c in list(srv_c.all_connections):
                if getattr(c, "transport", None) is not None:
                    c.transport.abort()
            srv_c.close()
            await asyncio.wait_for(srv_c.wait_closed(), 1.0)
            br_c.detach(loop)
            sa.close()
            sb.close()

        # (b) Idle /video (no frames published, e.g. SimServer fps=0 or stalled camera):
        #     non-reading client sending PING floods is evicted with bounded buffer and clean wait_closed().
        br_v = Bridge(LatestFrame(loop), None, {"robot": "dog1"})
        srv_v = await start_server(
            br_v, "127.0.0.1", 0, ping_interval=0.15, ping_timeout=0.15, close_timeout=0.15,
        )
        port_v = srv_v.sockets[0].getsockname()[1]
        cli_v = None
        try:
            cli_v = await open_raw_ws(loop, port_v, "/video")
            for _ in range(50):
                if srv_v.all_connections:
                    break
                await asyncio.sleep(0.01)
            assert len(srv_v.all_connections) == 1
            ws_v = next(iter(srv_v.all_connections))
            srv_sock_v = ws_v.transport.get_extra_info("socket")
            if srv_sock_v is not None:
                srv_sock_v.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4096)

            max_wbuf_v = 0
            for _ in range(2):
                max_wbuf_v = max(max_wbuf_v, await send_ping_burst(cli_v, ping_burst, ws_v))
                await asyncio.sleep(0.02)

            deadline = time.monotonic() + 1.0
            while time.monotonic() < deadline and (srv_v.all_connections or srv_v.handler_tasks):
                await asyncio.sleep(0.01)

            assert max_wbuf_v <= srv_mod.VIDEO_WRITE_BUFFER_MIN + 64 * 1024, (
                f"/video PONG buffer grew unbounded: {max_wbuf_v} B"
            )
            assert len(srv_v.all_connections) == 0, f"leaked /video connection: {srv_v.all_connections}"
            assert len(srv_v.handler_tasks) == 0, f"leaked /video handler: {srv_v.handler_tasks}"

            srv_v.close()
            await asyncio.wait_for(srv_v.wait_closed(), 0.5)
        finally:
            if cli_v is not None:
                cli_v.close()
            for c in list(srv_v.all_connections):
                if getattr(c, "transport", None) is not None:
                    c.transport.abort()
            srv_v.close()
            await asyncio.wait_for(srv_v.wait_closed(), 1.0)
            br_v.detach(loop)

        # (c) Healthy /video client still receives a 400 KiB JPEG frame cleanly without false abort.
        frames_ok = LatestFrame(loop)
        br_ok = Bridge(frames_ok, None, {"robot": "dog1"})
        srv_ok = await start_server(
            br_ok, "127.0.0.1", 0, ping_interval=5.0, ping_timeout=5.0, close_timeout=0.5,
        )
        port_ok = srv_ok.sockets[0].getsockname()[1]
        frame_400k = b"\xff\xd8" + (bytes(range(256)) * 1600) + b"\xff\xd9"
        try:
            async with connect(f"ws://127.0.0.1:{port_ok}/video", max_size=1 << 22) as ws_ok:
                await asyncio.sleep(0.02)
                frames_ok.publish(frame_400k)
                got = await asyncio.wait_for(ws_ok.recv(), 2.0)
                assert got == frame_400k
        finally:
            srv_ok.close()
            await asyncio.wait_for(srv_ok.wait_closed(), 1.0)
            br_ok.detach(loop)

    with caplog.at_level(logging.WARNING, logger="asyncio"):
        asyncio.run(body())
    assert not any("socket.send() raised exception" in r.getMessage() for r in caplog.records), caplog.records


def test_r25_video_direct_task_cancellation_leaks_zero_tasks():
    """NEON-R24-3: directly cancelling Bridge._video() while parked at asyncio.wait({nxt, rx})
    or while draining ws inside _close_and_drain() (video=False 1011 or read-only 1008) must
    cancel and await all child tasks (LatestFrame.next(), ws.recv(), ws.close()) with zero leaks."""

    class ParkedVideoWS:
        def __init__(self, first_recv=None):
            self.transport = None
            self.paused = False
            self.first_recv = first_recv
            self.recv_gate = asyncio.Event()
            self.close_gate = asyncio.Event()
            self.recv_entered = asyncio.Event()
            self.close_entered = asyncio.Event()
            self.close_cancelled = False
            self.recv_cancelled = False
            self._returned_first = False

        async def recv(self):
            if self.first_recv is not None and not self._returned_first:
                self._returned_first = True
                return self.first_recv
            try:
                self.recv_entered.set()
                await self.recv_gate.wait()
            except asyncio.CancelledError:
                self.recv_cancelled = True
                raise
            return b""

        async def close(self, code: int = 1000, reason: str = ""):
            try:
                self.close_entered.set()
                await self.close_gate.wait()
            except asyncio.CancelledError:
                self.close_cancelled = True
                raise

        def __aiter__(self):
            return self

        async def __anext__(self):
            await self.recv_gate.wait()
            raise StopAsyncIteration

    async def body():
        loop = asyncio.get_running_loop()
        current = asyncio.current_task()

        def leaked_tasks():
            return [t for t in asyncio.all_tasks(loop) if t is not current and not t.done()]

        # (1) Direct cancel while parked at await asyncio.wait({nxt, rx})
        frames = LatestFrame(loop)
        br = Bridge(frames, None, {"robot": "dog1", "video": True})
        ws1 = ParkedVideoWS()
        t1 = asyncio.create_task(br._video(ws1))
        await asyncio.wait_for(ws1.recv_entered.wait(), 1.0)
        pending_while_parked = leaked_tasks()
        assert any("LatestFrame.next" in repr(t.get_coro()) for t in pending_while_parked), pending_while_parked
        t1.cancel()
        with pytest.raises(asyncio.CancelledError):
            await asyncio.wait_for(t1, 1.0)
        assert ws1.recv_cancelled is True
        assert leaked_tasks() == [], f"NEON-R24-3: leaked tasks after parked _video cancel: {leaked_tasks()}"

        # (2) Direct cancel while parked inside _close_and_drain() on video=False (1011 path)
        br_off = Bridge(frames, None, {"robot": "dog1", "video": False})
        ws2 = ParkedVideoWS()
        t2 = asyncio.create_task(br_off._video(ws2))
        await asyncio.wait_for(ws2.close_entered.wait(), 1.0)
        t2.cancel()
        with pytest.raises(asyncio.CancelledError):
            await asyncio.wait_for(t2, 1.0)
        assert ws2.close_cancelled is True
        assert leaked_tasks() == [], f"NEON-R24-3: leaked closer task on video=False cancel: {leaked_tasks()}"

        # (3) Direct cancel while parked inside _close_and_drain() on read-only violation (1008 path)
        ws3 = ParkedVideoWS(first_recv=b"client_msg")
        t3 = asyncio.create_task(br._video(ws3))
        await asyncio.wait_for(ws3.close_entered.wait(), 1.0)
        t3.cancel()
        with pytest.raises(asyncio.CancelledError):
            await asyncio.wait_for(t3, 1.0)
        assert ws3.close_cancelled is True
        assert leaked_tasks() == [], f"NEON-R24-3: leaked tasks on 1008 drain cancel: {leaked_tasks()}"

    asyncio.run(body())


def test_r25_camera_validation_and_fps_zero_mode(monkeypatch):
    """CARBON-R23-3:
    (1) parse() rejects width<=0, height<=0, fps<0, fps=nan/inf with SystemExit(2) and accepts --fps 0.
    (2) SyntheticSource and PiCameraSource validate width>0, height>0 (rejecting bool), and finite fps>0.
    (3) SyntheticSource.start() builds the initial base image synchronously so PIL errors surface in
        start() (and degrade amain() to video=False) instead of dying in a daemon thread after video=True.
    (4) amain() with --fps 0 skips camera startup cleanly with hello.video==False and /video closing 1011."""
    from PIL import Image as PILImage
    from websockets.asyncio.client import connect
    from websockets.exceptions import ConnectionClosed

    from dog1_pi import __main__ as pi_main
    from dog1_pi.camera import PiCameraSource

    # (1) CLI validation in parse()
    for bad_argv in (
        ["--width", "0"],
        ["--width", "-320"],
        ["--height", "0"],
        ["--height", "-240"],
        ["--fps", "-1"],
        ["--fps", "-0.1"],
        ["--fps", "nan"],
        ["--fps", "inf"],
        ["--fps", "-inf"],
        ["--fps", "1e-320"],
        ["--fps", "1e-310"],
    ):
        with pytest.raises(SystemExit) as exc_info:
            pi_main.parse(bad_argv)
        assert exc_info.value.code == 2, (bad_argv, exc_info.value.code)

    ok_zero = pi_main.parse(["--source", "synthetic", "--serial", "none", "--host", "127.0.0.1", "--port", "0", "--fps", "0"])
    assert ok_zero.fps == 0.0

    # (2) Source constructor validation
    for cls in (SyntheticSource, PiCameraSource):
        for w, h, fps in (
            (0, 240, 15),
            (-1, 240, 15),
            (True, 240, 15),
            (320, 0, 15),
            (320, -240, 15),
            (320, False, 15),
            (320, 240, 0),
            (320, 240, -5),
            (320, 240, float("nan")),
            (320, 240, float("inf")),
            (320, 240, float("-inf")),
            (320, 240, True),
            (320, 240, 1e-320),
            (320, 240, 1e-310),
            (320, 240, 10**400),
        ):
            with pytest.raises(ValueError):
                cls(lambda _: None, width=w, height=h, fps=fps)

    # (3) Synchronous PIL failure in SyntheticSource.start()
    def boom(*_a, **_kw):
        raise RuntimeError("pil base init failed")

    with monkeypatch.context() as mp:
        mp.setattr(PILImage, "linear_gradient", boom)
        src = SyntheticSource(lambda _: None, width=64, height=48, fps=10)
        with pytest.raises(RuntimeError, match="pil base init failed"):
            src.start()
        assert src._thread is None

    # (4) amain() with --fps 0: never starts camera, hello.video is False, /video closes 1011
    async def body():
        started_servers = []
        created_sources = []
        real_start_server = pi_main.start_server

        async def spy_start_server(*a, **kw):
            srv_obj = await real_start_server(*a, **kw)
            started_servers.append(srv_obj)
            return srv_obj

        class MustNotConstruct:
            def __init__(self, *a, **kw):
                created_sources.append((a, kw))
                raise AssertionError("camera source must not be constructed when --fps 0")

        with monkeypatch.context() as mp:
            mp.setattr(pi_main, "start_server", spy_start_server)
            mp.setattr(pi_main, "SyntheticSource", MustNotConstruct)
            args = pi_main.parse([
                "--source", "synthetic", "--serial", "none",
                "--host", "127.0.0.1", "--port", "0", "--fps", "0",
            ])
            task = asyncio.create_task(pi_main.amain(args))
            try:
                deadline = time.monotonic() + 2.0
                while not started_servers and not task.done() and time.monotonic() < deadline:
                    await asyncio.sleep(0.01)
                assert not task.done() and started_servers
                port = started_servers[0].sockets[0].getsockname()[1]
                assert created_sources == []

                async with connect(f"ws://127.0.0.1:{port}/control") as ctrl_ws:
                    hello = json.loads(await asyncio.wait_for(ctrl_ws.recv(), 2.0))
                    assert hello["type"] == "hello" and hello["driver"] is True
                    assert hello["video"] is False, hello

                async with connect(f"ws://127.0.0.1:{port}/video") as vid_ws:
                    with pytest.raises(ConnectionClosed) as exc_info:
                        await asyncio.wait_for(vid_ws.recv(), 2.0)
                    assert exc_info.value.rcvd is not None
                    assert exc_info.value.rcvd.code == 1011
                    assert "camera" in exc_info.value.rcvd.reason.lower()
            finally:
                task.cancel()
                try:
                    await task
                except asyncio.CancelledError:
                    pass

    asyncio.run(body())


def test_r26_camera_subnormal_and_ultra_low_fps_handling():
    """Council R26 (NEON-R25-3 / OPUS-R25 P5): _validate_stream() rejects subnormal fps whose
    reciprocal 1/fps overflows to inf, and SyntheticSource handles ultra-low finite fps (1e-10)
    whose delay exceeds threading.TIMEOUT_MAX without crashing with OverflowError."""
    import threading

    from dog1_pi.camera import _validate_stream

    for bad_fps in (1e-320, 1e-310, 1e-309):
        assert 1.0 / bad_fps == float("inf")
        with pytest.raises(ValueError):
            _validate_stream(64, 48, bad_fps)

    published: list[bytes] = []
    got_frame = threading.Event()

    def _pub(jpeg: bytes) -> None:
        published.append(jpeg)
        got_frame.set()

    src = SyntheticSource(_pub, width=64, height=48, fps=1e-10)
    src.start()
    try:
        assert got_frame.wait(timeout=2.0), "ultra-low fps SyntheticSource did not emit first frame"
        time.sleep(0.05)
        assert src._thread is not None and src._thread.is_alive(), "ultra-low fps thread crashed (OverflowError)"
    finally:
        t0 = time.monotonic()
        src.stop()
        assert time.monotonic() - t0 < 1.0
        assert src._thread is None or not src._thread.is_alive()
    assert len(published) >= 1 and published[0][:2] == b"\xff\xd8"



def test_r27_pi_bridge_cmd_ack_sync_ack_roundtrip_and_isolation():
    """Council R27 (OPUS-R26-1): Pi Bridge maps client command seq -> D23 Command.seq -> cmd_ack
    and client sync seq -> D23 Sync.seq -> sync_ack cleanly, resets across Teensy reboot / driver
    takeover / disconnect, ignores viewer sync probes, rejects malformed seq/sync without
    disconnecting, and handles 8-bit UART seq wraparound (> 260 commands) without collision."""
    from dog1_pi.link import ACK_CMD_VALID, ACK_SYNC_VALID, Sync
    from websockets.asyncio.client import connect

    def drain(fd):
        out = b""
        while True:
            try:
                chunk = os.read(fd, 65536)
            except (BlockingIOError, OSError):
                return out
            if not chunk:
                return out
            out += chunk

    async def body():
        loop = asyncio.get_running_loop()
        master, slave = os.openpty()
        tty.setraw(slave)
        os.set_blocking(master, False)
        fd = open_serial(os.ttyname(slave), P.LINK_BAUD)
        bridge = Bridge(LatestFrame(loop), fd, {"robot": "dog1", "source": "pty"})
        server = await start_server(bridge, "127.0.0.1", 0)
        port = server.sockets[0].getsockname()[1]
        url = f"ws://127.0.0.1:{port}/control"
        try:
            async with connect(url) as c1, connect(url) as c2:
                assert json.loads(await c1.recv())["driver"] is True
                assert json.loads(await c2.recv())["driver"] is False

                # (1) Boot telemetry (ack_flags == 0) emits ack: None, sync_ack: None.
                os.write(master, Telemetry(1, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12, 0, 0, 0).encode())
                m1 = json.loads(await asyncio.wait_for(c1.recv(), 2.0))
                m2 = json.loads(await asyncio.wait_for(c2.recv(), 2.0))
                assert m1["ack"] is None and m1["sync_ack"] is None
                assert m2["ack"] is None and m2["sync_ack"] is None

                # (2) Foreign/pre-session ack_flags=ACK_CMD_VALID with unissued uart_seq emits ack: None.
                os.write(master, Telemetry(2, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12, ACK_CMD_VALID, 200, 0).encode())
                m1 = json.loads(await asyncio.wait_for(c1.recv(), 2.0))
                await asyncio.wait_for(c2.recv(), 2.0)
                assert m1["ack"] is None and m1["sync_ack"] is None

                # (3) Driver command with client seq=1 -> non-zero D23 Command.seq -> cmd_ack translates to ack=1.
                await c1.send(json.dumps({"type": "command", "seq": 1, "enable": False, "gait": "stand"}))
                await asyncio.sleep(0.05)
                pkts = SlipDecoder().feed(drain(master))
                assert len(pkts) == 1
                cmd0 = Command.decode(pkts[0])
                assert cmd0 is not None and cmd0.seq != 0
                os.write(master, Telemetry(3, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12, ACK_CMD_VALID, cmd0.seq, 0).encode())
                m1 = json.loads(await asyncio.wait_for(c1.recv(), 2.0))
                await asyncio.wait_for(c2.recv(), 2.0)
                assert m1["ack"] == 1 and m1["sync_ack"] is None

                # (4) Driver sync probe -> non-zero D23 Sync.seq without incrementing stats["commands"].
                cmds_before = bridge.stats["commands"]
                await c1.send(json.dumps({"type": "sync", "seq": 1}))
                await asyncio.sleep(0.05)
                pkts = SlipDecoder().feed(drain(master))
                assert len(pkts) == 1
                syn0 = Sync.decode(pkts[0])
                assert syn0 is not None and syn0.seq != 0
                assert bridge.stats["commands"] == cmds_before
                os.write(master, Telemetry(4, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12,
                                           ACK_CMD_VALID | ACK_SYNC_VALID, cmd0.seq, syn0.seq).encode())
                m1 = json.loads(await asyncio.wait_for(c1.recv(), 2.0))
                await asyncio.wait_for(c2.recv(), 2.0)
                assert m1["ack"] == 1 and m1["sync_ack"] == 1

                # (5) Teensy reboot clears ack_flags to 0 -> ack and sync_ack both drop to None immediately.
                os.write(master, Telemetry(0, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12, 0, 0, 0).encode())
                m1 = json.loads(await asyncio.wait_for(c1.recv(), 2.0))
                await asyncio.wait_for(c2.recv(), 2.0)
                assert m1["ack"] is None and m1["sync_ack"] is None

                # (6) Viewer sync is ignored (no PTY write, no takeover); malformed seq/sync rejected safely.
                rej_before = bridge.stats["rejected"]
                await c2.send(json.dumps({"type": "sync", "seq": 5}))
                for bad in (
                    {"type": "sync"},
                    {"type": "sync", "seq": 0},
                    {"type": "sync", "seq": True},
                    {"type": "command", "seq": 0, "enable": False},
                    {"type": "command", "seq": -1, "enable": False},
                    {"type": "command", "seq": True, "enable": False},
                    {"type": "command", "seq": 10**400, "enable": False},
                ):
                    await c1.send(json.dumps(bad))
                await asyncio.sleep(0.05)
                assert drain(master) == b""
                assert bridge.stats["rejected"] == rej_before + 7
                assert bridge.driver is not None

                # (7) 8-bit UART wraparound across > 260 commands: repeated old uart_ack never jumps
                #     prematurely to wrapped client_seq, and wrapped uart_ack resolves accurately!
                dec = SlipDecoder()
                last_uart = 0
                for cseq in range(2, 265):
                    await c1.send(json.dumps({"type": "command", "seq": cseq, "enable": (cseq % 2 == 0)}))
                    if cseq % 20 == 0 or cseq == 264:
                        await asyncio.sleep(0.02)
                        for p in dec.feed(drain(master)):
                            dc = Command.decode(p)
                            if dc is not None:
                                last_uart = dc.seq
                        os.write(master, Telemetry(cseq & 0xFF, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12,
                                                   ACK_CMD_VALID, last_uart, 0).encode())
                        m1 = json.loads(await asyncio.wait_for(c1.recv(), 2.0))
                        await asyncio.wait_for(c2.recv(), 2.0)
                        assert m1["ack"] == cseq, (cseq, last_uart, m1["ack"])

                # (8) Viewer takeover resets ack map so old driver's uart_ack never bleeds into new driver.
                await c2.send(json.dumps({"type": "command", "seq": 10, "enable": False}))
                h1 = json.loads(await asyncio.wait_for(c1.recv(), 2.0))
                h2 = json.loads(await asyncio.wait_for(c2.recv(), 2.0))
                assert h1["driver"] is False and h2["driver"] is True
                await asyncio.sleep(0.05)
                take_pkts = [Command.decode(p) for p in SlipDecoder().feed(drain(master))]
                assert len(take_pkts) == 1 and take_pkts[0] is not None
                # Old driver's last_uart echo must yield ack: None (not 264 or 10)!
                os.write(master, Telemetry(99, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12,
                                           ACK_CMD_VALID, last_uart, 0).encode())
                m2 = json.loads(await asyncio.wait_for(c2.recv(), 2.0))
                await asyncio.wait_for(c1.recv(), 2.0)
                assert m2["ack"] is None
                # New driver's takeover command uart_seq resolves to 10!
                os.write(master, Telemetry(100, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12,
                                           ACK_CMD_VALID, take_pkts[0].seq, 0).encode())
                m2 = json.loads(await asyncio.wait_for(c2.recv(), 2.0))
                await asyncio.wait_for(c1.recv(), 2.0)
                assert m2["ack"] == 10
        finally:
            server.close()
            await server.wait_closed()
            bridge.detach(loop)
            for f in (master, slave):
                os.close(f)

    asyncio.run(body())


def test_r28_pi_bridge_honest_ack_tracking_across_fd_loss_reopen_tx_evict_restart_and_wrap():
    """Council R28 (NEON-R27-3 + CARBON-R27-3 + OPUS-R27-2):
    (1) NEON-R27-3: Commands and sync probes sent while serial fd is None increment write_errors
        without advancing seq/sync_seq or polluting _cmd_inflight/_sync_inflight, and _try_reopen()
        resets acks so first post-reopen telemetry from a non-rebooted Teensy never fabricates acks.
    (2) CARBON-R27-3 (TX_MAX & collapse eviction): Dropped/collapsed queued frames are evicted from
        _cmd_inflight so never-transmitted uart_seqs can never falsely match telemetry acks.
    (3) CARBON-R27-3 (dog1-pi restart): Pre-existing Teensy cmd_ack/sync_ack bytes received while
        inflight queues are empty latch as stale baselines and are skipped by the UART seq allocator
        so lagging pre-arm telemetry never fabricates causal ack/sync_ack.
    (4) OPUS-R27-2 (post-driver-change 8-bit wrap): Sending 300 unapplied commands and 300 unapplied
        sync probes after a driver change while Teensy keeps reporting its pre-reset ack bytes MUST
        keep client ack/sync_ack strictly None until a genuinely new command/sync is applied."""
    import socket

    from dog1_pi.link import ACK_CMD_VALID, ACK_SYNC_VALID, FLAG_ENABLE
    from dog1_pi.server import TX_MAX
    from websockets.asyncio.client import connect

    def drain(fd):
        out = b""
        while True:
            try:
                chunk = os.read(fd, 65536)
            except (BlockingIOError, OSError):
                return out
            if not chunk:
                return out
            out += chunk

    async def body():
        loop = asyncio.get_running_loop()

        # --- (1) NEON-R27-3: fd is None during serial outage -> _try_reopen() -> ZERO false acks ---
        a1, b1 = socket.socketpair()
        a2, b2 = socket.socketpair()
        for s in (a1, b1, a2, b2):
            s.setblocking(False)
        reopen_fd = os.dup(a2.fileno())
        a2.close()
        br1 = Bridge(LatestFrame(loop), os.dup(a1.fileno()), {"robot": "dog1", "source": "sock"},
                     reopen=lambda: reopen_fd)
        a1.close()
        br1.reconnect_s = 60.0  # invoke _try_reopen deterministically
        srv1 = await start_server(br1, "127.0.0.1", 0)
        port1 = srv1.sockets[0].getsockname()[1]
        try:
            async with connect(f"ws://127.0.0.1:{port1}/control") as ws:
                assert json.loads(await ws.recv())["driver"] is True
                # Sync ack baseline on initial boot telemetry, apply cmd 1, then drop serial link.
                b1.send(Telemetry(0, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12, 0, 0, 0).encode())
                m_boot = json.loads(await asyncio.wait_for(ws.recv(), 2.0))
                assert m_boot["ack"] is None and m_boot["sync_ack"] is None
                await ws.send(json.dumps({"type": "command", "seq": 1, "enable": False}))
                await asyncio.sleep(0.03)
                pkts1 = SlipDecoder().feed(drain(b1.fileno()))
                assert len(pkts1) == 1
                cmd1 = Command.decode(pkts1[0])
                assert cmd1 is not None and cmd1.seq != 0
                b1.send(Telemetry(1, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12,
                                  ACK_CMD_VALID | ACK_SYNC_VALID, cmd1.seq, 0).encode())
                m0 = json.loads(await asyncio.wait_for(ws.recv(), 2.0))
                assert m0["ack"] == 1
                b1.close()  # EOF -> triggers _lost() -> fd = None
                await asyncio.sleep(0.05)
                assert br1.fd is None
                seq_at_loss, sync_at_loss = br1.seq, br1.sync_seq
                we_before = br1.stats["write_errors"]

                # Send 260 commands + 10 sync probes while fd is None!
                for k in range(2, 262):
                    await ws.send(json.dumps({"type": "command", "seq": k, "enable": False}))
                for s in range(1, 11):
                    await ws.send(json.dumps({"type": "sync", "seq": s}))
                await asyncio.sleep(0.08)
                assert br1.stats["write_errors"] == we_before + 270
                assert br1.seq == seq_at_loss and br1.sync_seq == sync_at_loss
                assert len(br1._cmd_inflight) == 0 and len(br1._sync_inflight) == 0

                # Reopen link: non-rebooted Teensy immediately echoes pre-outage cmd_ack, sync_ack.
                if br1._retry is not None:
                    br1._retry.cancel()
                    br1._retry = None
                br1._try_reopen(0.5)
                assert br1.fd is not None
                assert drain(b2.fileno()) == b""  # zero commands were written across reopen
                b2.send(Telemetry(2, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12,
                                  ACK_CMD_VALID | ACK_SYNC_VALID, cmd1.seq, 0).encode())
                m_re = json.loads(await asyncio.wait_for(ws.recv(), 2.0))
                assert m_re["ack"] is None and m_re["sync_ack"] is None, (
                    f"NEON-R27-3: fabricated ack on serial reopen: {m_re}"
                )
        finally:
            srv1.close()
            await srv1.wait_closed()
            br1.detach(loop)
            for s in (b1, b2):
                try:
                    s.close()
                except OSError:
                    pass

        # --- (2) CARBON-R27-3 / NEON-R28-1 / CARBON-R28-1: wire-time seq allocation makes TX_MAX
        #     overflow & same-flag collapse completely seq-free (0 orphaned inflight entries!) ---
        from dog1_pi.server import _QueuedCommand
        br2 = Bridge(LatestFrame(loop), 999, {"robot": "dog1"}, owns_fd=False)
        br2._ack_synced = True
        br2._flush = lambda: None  # keep every frame queued in br2.tx without touching fd
        seq_init = br2.seq
        for k in range(1, TX_MAX + 6):
            flags = FLAG_ENABLE if (k % 2) else 0
            br2._write(_QueuedCommand(Command(seq=0, flags=flags), client_seq=k), flags)
        assert len(br2.tx) == TX_MAX
        assert br2.seq == seq_init, "UART seq must not advance while frames sit queued in self.tx"
        assert len(br2._cmd_inflight) == 0, "queued self.tx frames must not enter _cmd_inflight before wire pop"
        # Collapse onto tail (same flags as last queued frame) updates intent without touching _cmd_inflight!
        tail_flags = br2.tx[-1][0]
        br2._write(_QueuedCommand(Command(seq=0, flags=tail_flags), client_seq=999), tail_flags)
        assert len(br2.tx) == TX_MAX and br2.tx[-1][1].client_seq == 999
        assert br2.seq == seq_init and len(br2._cmd_inflight) == 0

        # --- (3) CARBON-R27-3 (dog1-pi restart) & (4) OPUS-R27-2 (300 unapplied cmds/syncs wrap) ---
        master, slave = os.openpty()
        tty.setraw(slave)
        os.set_blocking(master, False)
        fd3 = open_serial(os.ttyname(slave), P.LINK_BAUD)
        br3 = Bridge(LatestFrame(loop), fd3, {"robot": "dog1", "source": "pty"})
        srv3 = await start_server(br3, "127.0.0.1", 0)
        port3 = srv3.sockets[0].getsockname()[1]
        url3 = f"ws://127.0.0.1:{port3}/control"
        try:
            async with connect(url3) as c1:
                assert json.loads(await c1.recv())["driver"] is True
                # Teensy stayed powered across dog1-pi restart with pre-existing cmd_ack=2, sync_ack=0.
                os.write(master, Telemetry(1, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12,
                                           ACK_CMD_VALID | ACK_SYNC_VALID, 2, 0).encode())
                m = json.loads(await asyncio.wait_for(c1.recv(), 2.0))
                assert m["ack"] is None and m["sync_ack"] is None

                # Driver sends Arm prelude + enable (client seq=1,2,3) and sync(seq=1).
                # Allocator MUST skip pre-existing cmd_ack=2 and sync_ack=0!
                for cseq, en in ((1, False), (2, False), (3, True)):
                    await c1.send(json.dumps({"type": "command", "seq": cseq, "enable": en}))
                await c1.send(json.dumps({"type": "sync", "seq": 1}))
                await asyncio.sleep(0.05)
                pkts = SlipDecoder().feed(drain(master))
                cmd_seqs = [Command.decode(p).seq for p in pkts if Command.decode(p) is not None]
                from dog1_pi.link import Sync
                sync_seqs = [Sync.decode(p).seq for p in pkts if Sync.decode(p) is not None]
                assert 2 not in cmd_seqs, f"CARBON-R27-3: allocated colliding pre-existing cmd_ack=2: {cmd_seqs}"
                assert 0 not in sync_seqs, f"CARBON-R27-3: allocated colliding pre-existing sync_ack=0: {sync_seqs}"

                # Lagging pre-arm Idle telemetry carrying old cmd_ack=2, sync_ack=0 MUST still yield None!
                os.write(master, Telemetry(2, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12,
                                           ACK_CMD_VALID | ACK_SYNC_VALID, 2, 0).encode())
                m_lag = json.loads(await asyncio.wait_for(c1.recv(), 2.0))
                assert m_lag["ack"] is None and m_lag["sync_ack"] is None, (
                    f"CARBON-R27-3: pre-arm stale telemetry fabricated acks: {m_lag}"
                )

                # Apply cmd 3 and sync 1 cleanly -> establish known Teensy acks before driver change.
                applied_cmd_u = cmd_seqs[-1]
                applied_sync_u = sync_seqs[-1]
                os.write(master, Telemetry(3, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12,
                                           ACK_CMD_VALID | ACK_SYNC_VALID, applied_cmd_u, applied_sync_u).encode())
                m_ok = json.loads(await asyncio.wait_for(c1.recv(), 2.0))
                assert m_ok["ack"] == 3 and m_ok["sync_ack"] == 1

            # Driver 1 disconnected -> _reset_acks() preserves stale applied_cmd_u & applied_sync_u!
            await asyncio.sleep(0.03)
            # Driver 2 connects and sends 300 unapplied commands + 300 unapplied syncs while telemetry
            # is HELD BACK until k == 300 (OPUS-R28-3: proves deleting _reset_acks() stale-ack
            # preservation FAILS this test by reallocating applied_cmd_u / applied_sync_u and
            # fabricating ack/sync_ack around k=255 instead of masking via server.py unmatched latch!).
            async with connect(url3) as c2:
                assert json.loads(await c2.recv())["driver"] is True
                last_sent_cmd_u = None
                last_sent_sync_u = None
                dec = SlipDecoder()
                for k in range(1, 301):
                    await c2.send(json.dumps({"type": "command", "seq": k, "enable": (k % 2 == 0)}))
                    await c2.send(json.dumps({"type": "sync", "seq": k}))
                    if k % 10 == 0 or k == 300:
                        await asyncio.sleep(0.015)
                        for _ in range(20):
                            for p in dec.feed(drain(master)):
                                dc = Command.decode(p)
                                if dc is not None:
                                    assert dc.seq != 0, "allocated forbidden uart_seq=0"
                                    assert dc.seq != applied_cmd_u, f"OPUS-R27-2 / OPUS-R28-3: reallocated stale cmd_ack {applied_cmd_u}"
                                    last_sent_cmd_u = dc.seq
                                ds = Sync.decode(p)
                                if ds is not None:
                                    assert ds.seq != 0, "allocated forbidden uart_sync_seq=0"
                                    assert ds.seq != applied_sync_u, f"OPUS-R27-2 / OPUS-R28-3: reallocated stale sync_ack {applied_sync_u}"
                                    last_sent_sync_u = ds.seq
                            if not br3.tx and not br3.tx_buf and br3.stats["commands"] >= k:
                                break
                            await asyncio.sleep(0.005)
                # Stuck pre-reset telemetry arriving ONLY after all 300 unapplied frames MUST yield None!
                os.write(master, Telemetry(249, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12,
                                           ACK_CMD_VALID | ACK_SYNC_VALID, applied_cmd_u, applied_sync_u).encode())
                m2 = json.loads(await asyncio.wait_for(c2.recv(), 2.0))
                assert m2["ack"] is None and m2["sync_ack"] is None, (
                    f"OPUS-R27-2 / OPUS-R28-3: stale pre-reset ack aliased after 300 unapplied cmds: {m2}"
                )
                # Acking the overflow sentinel confirms all 253 uniquely-tracked commands (NEVER fabricating 300!),
                # and the very next fresh command 301 + sync 301 recovers cleanly to 301 / 301!
                assert last_sent_cmd_u is not None and last_sent_sync_u is not None
                os.write(master, Telemetry(250, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12,
                                           ACK_CMD_VALID | ACK_SYNC_VALID, last_sent_cmd_u, last_sent_sync_u).encode())
                m_sat = json.loads(await asyncio.wait_for(c2.recv(), 2.0))
                assert m_sat["ack"] == 253 and m_sat["sync_ack"] == 253, m_sat

                await c2.send(json.dumps({"type": "command", "seq": 301, "enable": False}))
                await c2.send(json.dumps({"type": "sync", "seq": 301}))
                await asyncio.sleep(0.04)
                pkts_301 = dec.feed(drain(master))
                c301 = next(Command.decode(p) for p in pkts_301 if Command.decode(p) is not None)
                s301 = next(Sync.decode(p) for p in pkts_301 if Sync.decode(p) is not None)
                os.write(master, Telemetry(251, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12,
                                           ACK_CMD_VALID | ACK_SYNC_VALID, c301.seq, s301.seq).encode())
                m_final = json.loads(await asyncio.wait_for(c2.recv(), 2.0))
                assert m_final["ack"] == 301 and m_final["sync_ack"] == 301, m_final
        finally:
            srv3.close()
            await srv3.wait_closed()
            br3.detach(loop)
            for f in (master, slave):
                os.close(f)

    asyncio.run(body())


def test_r29_pi_bridge_wire_time_seq_no_alias_backpressure_wrap_presync_and_demoted_stop():
    """Council R29 (NEON-R28-1 + CARBON-R28-1 + NEON-R28-4):
    (1) E2E-P1 / PROBE 1A (serial backpressure collapse): 255+ collapsing Disarm retries behind a
        blocked tx_buf NEVER advance UART seq, NEVER wrap onto live in-flight wire frames, and NEVER
        fabricate a Disarm ack from a pre-Arm wire frame.
    (2) E2E-P1b (unique in-flight uart_seqs): adjacent live frames NEVER carry duplicate uart_seq
        bytes, so Disarm acks are never stranded.
    (3) P1c / PROBE 1C (>253 uncollapsed frames without telemetry): delayed Teensy ack for Frame #1
        resolves honestly to ack=1 / sync_ack=1 (NEVER fabricating 256+!), and recovers cleanly after
        overflow sentinel drains.
    (4) PROBE 1B / P3 (pre-first-telemetry startup race): commands/syncs sent before first Telemetry
        on fd NEVER transmit seq==0 and NEVER alias Teensy's pre-existing cmd_ack/sync_ack (0 or non-zero).
    (5) PROBE P2 (NEON-R28-4): a demoted client's in-flight plain stop collapsing onto the active
        driver's queued stop NEVER overwrites or evicts the active driver's client_seq."""
    import socket

    from dog1_pi.link import ACK_CMD_VALID, ACK_SYNC_VALID, FLAG_ENABLE, Sync
    from websockets.asyncio.client import connect

    def drain(fd):
        out = b""
        while True:
            try:
                chunk = os.read(fd, 65536)
            except (BlockingIOError, OSError):
                return out
            if not chunk:
                return out
            out += chunk

    async def body():
        loop = asyncio.get_running_loop()

        # --- (1) & (2) E2E-P1 / PROBE 1A / E2E-P1b: serial backpressure collapse behind blocked tx_buf ---
        a1, b1 = socket.socketpair()
        for s in (a1, b1):
            s.setblocking(False)
        br1 = Bridge(LatestFrame(loop), os.dup(a1.fileno()), {"robot": "dog1", "source": "sock"})
        a1.close()
        srv1 = await start_server(br1, "127.0.0.1", 0)
        port1 = srv1.sockets[0].getsockname()[1]
        try:
            async with connect(f"ws://127.0.0.1:{port1}/control") as ws:
                assert json.loads(await ws.recv())["driver"] is True
                b1.send(Telemetry(0, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12, 0, 0, 0).encode())
                assert json.loads(await asyncio.wait_for(ws.recv(), 2.0))["ack"] is None

                # Send cmd 2 (enable=False) and cmd 3 (enable=True) onto wire, then stall tx_buf to simulate backpressure!
                await ws.send(json.dumps({"type": "command", "seq": 2, "enable": False}))
                await ws.send(json.dumps({"type": "command", "seq": 3, "enable": True}))
                await asyncio.sleep(0.03)
                wire_12 = [Command.decode(p) for p in SlipDecoder().feed(drain(b1.fileno()))]
                assert len(wire_12) == 2 and wire_12[0].seq != wire_12[1].seq
                u_idle, u_arm = wire_12[0].seq, wire_12[1].seq

                # Simulate blocked serial TX: hold a partial byte in tx_buf and block _flush temporarily.
                real_flush = br1._flush
                br1.tx_buf.extend(b"\xc0")
                br1._flush = lambda: None
                for k in range(4, 260):
                    await ws.send(json.dumps({"type": "command", "seq": k, "enable": False}))
                await asyncio.sleep(0.05)

                # _cmd_inflight must STILL contain ONLY the two real wire frames [(u_idle, 2), (u_arm, 3)]!
                assert list(br1._cmd_inflight) == [(u_idle, 2), (u_arm, 3)], list(br1._cmd_inflight)
                assert len(br1.tx) == 1 and br1.tx[-1][1].client_seq == 259

                # Delayed Teensy telemetry acking ONLY pre-Arm wire frame u_idle MUST report ack=2 (NOT 257/259!)
                b1.send(Telemetry(1, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12, ACK_CMD_VALID, u_idle, 0).encode())
                m_pre = json.loads(await asyncio.wait_for(ws.recv(), 2.0))
                assert m_pre["ack"] == 2, f"NEON-R28-1 / CARBON-R28-1: fabricated Disarm ack: {m_pre}"

                # Unblock TX -> collapsed Disarm (client_seq=259) gets a strictly unique u_disarm != u_arm!
                br1.tx_buf.clear()
                br1._flush = real_flush
                br1._flush()
                await asyncio.sleep(0.03)
                wire_3 = [Command.decode(p) for p in SlipDecoder().feed(drain(b1.fileno()))]
                assert len(wire_3) == 1 and wire_3[0].flags == 0
                u_disarm = wire_3[0].seq
                assert u_disarm not in (0, u_idle, u_arm)

                # Teensy applies Arm (u_arm) then Disarm (u_disarm) -> both resolve accurately without stranding!
                b1.send(Telemetry(2, 1, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12, ACK_CMD_VALID, u_arm, 0).encode())
                assert json.loads(await asyncio.wait_for(ws.recv(), 2.0))["ack"] == 3
                b1.send(Telemetry(3, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12, ACK_CMD_VALID, u_disarm, 0).encode())
                assert json.loads(await asyncio.wait_for(ws.recv(), 2.0))["ack"] == 259
        finally:
            srv1.close()
            await srv1.wait_closed()
            br1.detach(loop)
            b1.close()

        # --- (3) P1c / PROBE 1C: 260 uncollapsed commands + 260 syncs with zero telemetry drained ---
        master, slave = os.openpty()
        tty.setraw(slave)
        os.set_blocking(master, False)
        fd2 = open_serial(os.ttyname(slave), P.LINK_BAUD)
        br2 = Bridge(LatestFrame(loop), fd2, {"robot": "dog1", "source": "pty"})
        srv2 = await start_server(br2, "127.0.0.1", 0)
        port2 = srv2.sockets[0].getsockname()[1]
        try:
            async with connect(f"ws://127.0.0.1:{port2}/control") as ws:
                assert json.loads(await ws.recv())["driver"] is True
                os.write(master, Telemetry(0, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12, 0, 0, 0).encode())
                assert json.loads(await asyncio.wait_for(ws.recv(), 2.0))["ack"] is None

                dec = SlipDecoder()
                cmd_wire: list[int] = []
                sync_wire: list[int] = []
                for k in range(1, 261):
                    await ws.send(json.dumps({"type": "command", "seq": k, "enable": (k % 2 == 0)}))
                    await ws.send(json.dumps({"type": "sync", "seq": k}))
                    if k % 10 == 0:
                        await asyncio.sleep(0.015)
                        for p in dec.feed(drain(master)):
                            dc = Command.decode(p)
                            if dc is not None:
                                cmd_wire.append(dc.seq)
                            ds = Sync.decode(p)
                            if ds is not None:
                                sync_wire.append(ds.seq)
                await asyncio.sleep(0.04)
                for p in dec.feed(drain(master)):
                    dc = Command.decode(p)
                    if dc is not None:
                        cmd_wire.append(dc.seq)
                    ds = Sync.decode(p)
                    if ds is not None:
                        sync_wire.append(ds.seq)
                assert len(cmd_wire) == 260 and len(sync_wire) == 260
                assert 0 not in cmd_wire and 0 not in sync_wire
                # First 254 unique tracked bytes NEVER collide with overflow bytes 255..260!
                assert len(set(cmd_wire[:254])) == 254
                assert len(set(sync_wire[:254])) == 254
                assert cmd_wire[0] not in cmd_wire[1:]
                assert sync_wire[0] not in sync_wire[1:]

                # Delayed Teensy ack for Frame #1 MUST report ack=1, sync_ack=1 (NEVER 256/260!)
                os.write(master, Telemetry(1, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12,
                                           ACK_CMD_VALID | ACK_SYNC_VALID, cmd_wire[0], sync_wire[0]).encode())
                m1 = json.loads(await asyncio.wait_for(ws.recv(), 2.0))
                assert m1["ack"] == 1 and m1["sync_ack"] == 1, f"P1c / PROBE 1C fabricated ack: {m1}"
        finally:
            srv2.close()
            await srv2.wait_closed()
            br2.detach(loop)
            for f in (master, slave):
                os.close(f)

        # --- (4) PROBE 1B / P3: pre-first-telemetry startup race with non-rebooted Teensy ---
        for pre_ack in (0, 1):
            a3, b3 = socket.socketpair()
            for s in (a3, b3):
                s.setblocking(False)
            br3 = Bridge(LatestFrame(loop), os.dup(a3.fileno()), {"robot": "dog1", "source": "sock"})
            a3.close()
            srv3 = await start_server(br3, "127.0.0.1", 0)
            port3 = srv3.sockets[0].getsockname()[1]
            try:
                async with connect(f"ws://127.0.0.1:{port3}/control") as ws:
                    assert json.loads(await ws.recv())["driver"] is True
                    # Send command + sync BEFORE any Telemetry arrives on fd!
                    await ws.send(json.dumps({"type": "command", "seq": 1, "enable": False}))
                    await ws.send(json.dumps({"type": "sync", "seq": 1}))
                    await asyncio.sleep(0.03)
                    pkts = SlipDecoder().feed(drain(b3.fileno()))
                    pre_cmds = [Command.decode(p) for p in pkts if Command.decode(p) is not None]
                    pre_syncs = [Sync.decode(p) for p in pkts if Sync.decode(p) is not None]
                    assert len(pre_cmds) == 1 and pre_cmds[0].seq != 0
                    assert len(pre_syncs) == 1 and pre_syncs[0].seq != 0

                    # Pre-existing Teensy telemetry arrives carrying pre_ack (0 or 1) -> MUST emit None/None!
                    b3.send(Telemetry(1, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12,
                                      ACK_CMD_VALID | ACK_SYNC_VALID, pre_ack, pre_ack).encode())
                    m_pre = json.loads(await asyncio.wait_for(ws.recv(), 2.0))
                    assert m_pre["ack"] is None and m_pre["sync_ack"] is None, (
                        f"CARBON-R28-1 PROBE 1B (pre_ack={pre_ack}): fabricated pre-sync ack: {m_pre}"
                    )

                    # Post-sync command seq=2 + sync seq=2 skip pre_ack and pre-sync seq and resolve cleanly!
                    await ws.send(json.dumps({"type": "command", "seq": 2, "enable": False}))
                    await ws.send(json.dumps({"type": "sync", "seq": 2}))
                    await asyncio.sleep(0.03)
                    pkts2 = SlipDecoder().feed(drain(b3.fileno()))
                    c2 = next(Command.decode(p) for p in pkts2 if Command.decode(p) is not None)
                    s2 = next(Sync.decode(p) for p in pkts2 if Sync.decode(p) is not None)
                    assert c2.seq not in (0, pre_ack, pre_cmds[0].seq)
                    assert s2.seq not in (0, pre_ack, pre_syncs[0].seq)
                    b3.send(Telemetry(2, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12,
                                      ACK_CMD_VALID | ACK_SYNC_VALID, c2.seq, s2.seq).encode())
                    m_ok = json.loads(await asyncio.wait_for(ws.recv(), 2.0))
                    assert m_ok["ack"] == 2 and m_ok["sync_ack"] == 2
            finally:
                srv3.close()
                await srv3.wait_closed()
                br3.detach(loop)
                b3.close()

        # --- (5) PROBE P2 (NEON-R28-4): demoted client stop MUST NOT overwrite active driver's stop seq ---
        a4, b4 = socket.socketpair()
        for s in (a4, b4):
            s.setblocking(False)
        br4 = Bridge(LatestFrame(loop), os.dup(a4.fileno()), {"robot": "dog1", "source": "sock"})
        a4.close()
        srv4 = await start_server(br4, "127.0.0.1", 0)
        port4 = srv4.sockets[0].getsockname()[1]
        url4 = f"ws://127.0.0.1:{port4}/control"
        try:
            async with connect(url4) as c1, connect(url4) as c2:
                assert json.loads(await c1.recv())["driver"] is True
                assert json.loads(await c2.recv())["driver"] is False
                b4.send(Telemetry(0, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12, 0, 0, 0).encode())
                await asyncio.wait_for(c1.recv(), 2.0)
                await asyncio.wait_for(c2.recv(), 2.0)

                # Block TX briefly while c2 takes over with stop(seq=1) and demoted c1 sends in-flight stop!
                real_flush4 = br4._flush
                br4.tx_buf.extend(b"\xc0")
                br4._flush = lambda: None
                await c2.send(json.dumps({"type": "command", "seq": 1, "enable": False}))
                assert json.loads(await asyncio.wait_for(c1.recv(), 2.0))["driver"] is False
                assert json.loads(await asyncio.wait_for(c2.recv(), 2.0))["driver"] is True
                await c1.send(json.dumps({"type": "command", "seq": 99, "enable": False}))
                await asyncio.sleep(0.03)

                # c2's queued stop(client_seq=1) MUST NOT be overwritten by demoted c1's stop!
                assert len(br4.tx) == 1 and br4.tx[-1][1].client_seq == 1 and br4.tx[-1][1].demoted is False

                br4.tx_buf.clear()
                br4._flush = real_flush4
                br4._flush()
                await asyncio.sleep(0.03)
                pkts4 = [Command.decode(p) for p in SlipDecoder().feed(drain(b4.fileno()))]
                assert len(pkts4) == 1 and pkts4[0].flags == 0
                b4.send(Telemetry(1, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12, ACK_CMD_VALID, pkts4[0].seq, 0).encode())
                m_c2 = json.loads(await asyncio.wait_for(c2.recv(), 2.0))
                # Demoted c1 also receives hello(driver:false) re-confirmation ahead of telemetry (CARBON-R29-2).
                c1_msgs = [json.loads(await asyncio.wait_for(c1.recv(), 2.0))]
                if c1_msgs[0]["type"] == "hello":
                    c1_msgs.append(json.loads(await asyncio.wait_for(c1.recv(), 2.0)))
                assert any(m["type"] == "hello" and m["driver"] is False for m in c1_msgs), c1_msgs
                assert m_c2["ack"] == 1, f"NEON-R28-4: demoted client stop evicted active driver's seq=1: {m_c2}"
        finally:
            srv4.close()
            await srv4.wait_closed()
            br4.detach(loop)
            b4.close()

    asyncio.run(body())


def test_r30_pi_bridge_deadlock_free_seq_reboot_safety_mutant_kills_and_demoted_hello():
    """Council R30 (NEON-R29-1, CARBON-R29-1, OPUS-R29-1, NEON-R29-2, OPUS-R29-2, CARBON-R29-2):
    (1) Pre-sync deadlock closure (PROBE 1A / p1d): 300 pre-sync cmds + 300 pre-sync syncs consume
        at most 1 stale byte, NEVER transmit 0, and post-sync commands/syncs resolve immediately.
    (2) Saturation + _reset_acks() deadlock closure (PROBE 1B / OPUS Part A+B / CARBON 254 boundary):
        (a) Fast burst (< STALE_ACK_TTL_S) + disconnect storm recovers via live overflow_seq drain barrier;
        (b) Real-time > STALE_ACK_TTL_S (12.75 s fault) prunes aged stale bytes while keeping last_uart
            protected indefinitely and resolves on Attempt 1;
        (c) CARBON-R29-1 stale_len == 254 boundary tracks Attempt 1 cleanly without dropping its ack;
        (d) Link reopen (link_reset=True) while saturated resolves immediately if Telemetry #1 echoes overflow_seq.
    (3) NEON-R29-2 (PROBE 2): Teensy reboot (valid=False) during saturated overflow NEVER fabricates
        post-reboot causal ack/sync_ack from buffered pre-reboot wire frames.
    (4) OPUS-R29-2 mutant killers: S1 (kills Mi), S2 (kills Mg), 2-frame pre-existing drain (kills Mj & Me),
        and seq-less collapse client_seq inheritance (kills Mh).
    (5) CARBON-R29-2: demoted viewer stop inside DEMOTED_GRACE_S receives deterministic hello(driver:false)."""
    import socket

    from dog1_pi.link import ACK_CMD_VALID, ACK_SYNC_VALID, Sync
    from dog1_pi.server import STALE_ACK_TTL_S, _QueuedCommand
    from websockets.asyncio.client import connect

    def drain(fd):
        out = b""
        while True:
            try:
                chunk = os.read(fd, 65536)
            except (BlockingIOError, OSError):
                return out
            if not chunk:
                return out
            out += chunk

    def alloc_cmd(br: Bridge, client_seq: int | None) -> int:
        (
            u_seq,
            br.seq,
            br._cmd_overflow_seq,
            br._cmd_overflow_at,
            br._presync_cmd_seq,
        ) = br._alloc_seq(
            br.seq,
            br._cmd_inflight,
            br._cmd_sent_at,
            br._stale_cmd_acks,
            br._last_uart_cmd_ack,
            br._cmd_overflow_seq,
            br._cmd_overflow_at,
            br._presync_cmd_seq,
            client_seq,
        )
        return u_seq

    def alloc_sync(br: Bridge, client_seq: int | None) -> int:
        (
            u_seq,
            br.sync_seq,
            br._sync_overflow_seq,
            br._sync_overflow_at,
            br._presync_sync_seq,
        ) = br._alloc_seq(
            br.sync_seq,
            br._sync_inflight,
            br._sync_sent_at,
            br._stale_sync_acks,
            br._last_uart_sync_ack,
            br._sync_overflow_seq,
            br._sync_overflow_at,
            br._presync_sync_seq,
            client_seq,
        )
        return u_seq

    def feed_tel(br: Bridge, valid_cmd: bool, cmd_ack: int, valid_sync: bool = False, sync_ack: int = 0) -> None:
        br._process_telemetry_acks(valid_cmd, cmd_ack, valid_sync, sync_ack)

    # --- (1) PROBE 1A / p1d_presync_deadlock: 300 pre-sync cmds + 300 syncs consume <= 1 stale byte ---
    now_box = [100.0]
    br1 = Bridge(None, None, {}, clock=lambda: now_box[0])
    pre_cmd_seqs = [alloc_cmd(br1, k) for k in range(1, 301)]
    pre_sync_seqs = [alloc_sync(br1, k) for k in range(1, 301)]
    assert 0 not in pre_cmd_seqs and 0 not in pre_sync_seqs
    assert len(set(pre_cmd_seqs)) == 1 and len(set(pre_sync_seqs)) == 1
    assert len(br1._stale_cmd_acks) == 1 and len(br1._stale_sync_acks) == 1
    assert len(br1._cmd_inflight) == 0 and len(br1._sync_inflight) == 0

    # Telemetry #1 carries pre-existing cmd_ack=5, sync_ack=5; Telemetry #2 carries pre_cmd_seqs[0] (kills Mj!)
    feed_tel(br1, True, 5, True, 5)
    assert br1._ack_synced is True and br1._cmd_acked is None and br1._sync_acked is None
    feed_tel(br1, True, pre_cmd_seqs[0], True, pre_sync_seqs[0])
    assert br1._cmd_acked is None and br1._sync_acked is None, "OPUS-R29-2 (Mj): pre-sync drain fabricated ack"

    # First post-sync command & sync skip pre-sync seq and resolve immediately (also kills Me!)
    u_c = alloc_cmd(br1, 301)
    u_s = alloc_sync(br1, 301)
    assert u_c not in (0, 5, pre_cmd_seqs[0]) and u_s not in (0, 5, pre_sync_seqs[0])
    feed_tel(br1, True, u_c, True, u_s)
    assert br1._cmd_acked == 301 and br1._sync_acked == 301

    # --- (2a) PROBE 1B / OPUS Part A: fast burst saturation + disconnect storm recovers immediately ---
    now_box = [200.0]
    br2 = Bridge(None, None, {}, clock=lambda: now_box[0])
    feed_tel(br2, True, 1, True, 1)
    for k in range(1, 261):
        uc = alloc_cmd(br2, k)
        us = alloc_sync(br2, k)
        assert uc != 0 and us != 0
    assert br2._cmd_overflow_seq is not None and br2._sync_overflow_seq is not None
    # Simulate 5 consecutive driver disconnect/reconnect storms while stalled!
    for _ in range(5):
        br2._reset_acks()
        uc_storm = alloc_cmd(br2, 999)
        us_storm = alloc_sync(br2, 999)
        assert uc_storm == br2._cmd_overflow_seq and uc_storm != 0
        assert us_storm == br2._sync_overflow_seq and us_storm != 0
    br2._reset_acks()
    # Wire heals: Attempt 1 drains overflow barrier (ack=None, NEVER fabricates 999!), Attempts 2..5 ack cleanly!
    u1c, u1s = alloc_cmd(br2, 1), alloc_sync(br2, 1)
    assert u1c != 0 and u1s != 0
    feed_tel(br2, True, u1c, True, u1s)
    assert br2._cmd_acked is None and br2._sync_acked is None
    assert br2._cmd_overflow_seq is None and br2._sync_overflow_seq is None
    assert 0 not in br2._stale_cmd_acks and 0 not in br2._stale_sync_acks
    for k in range(2, 6):
        uk_c, uk_s = alloc_cmd(br2, k), alloc_sync(br2, k)
        assert uk_c != 0 and uk_s != 0
        feed_tel(br2, True, uk_c, True, uk_s)
        assert br2._cmd_acked == k and br2._sync_acked == k

    # --- (2b) Real-time 12.75 s one-way TX fault (20 Hz cmds while live Teensy telemetry keeps echoing 1)
    #          -> saturation -> _reset_acks(): observation-gated TTL prunes old stale while retaining
    #          last_uart indefinitely -> Attempt 1 resolves IMMEDIATELY! ---
    now_box = [300.0]
    br_ttl = Bridge(None, None, {}, clock=lambda: now_box[0])
    feed_tel(br_ttl, True, 1, True, 1)
    for k in range(1, 261):
        now_box[0] += 0.05  # 20 Hz -> 13.0 s total
        assert alloc_cmd(br_ttl, k) != 0
        feed_tel(br_ttl, True, 1, True, 1)
    assert br_ttl._cmd_overflow_seq is not None
    now_box[0] += 0.05
    br_ttl._reset_acks()
    # Bytes older than STALE_ACK_TTL_S before observed telemetry were pruned, empty barrier retired,
    # and last_uart=1 is STILL protected!
    assert br_ttl._cmd_overflow_seq is None
    assert br_ttl._last_uart_cmd_ack == 1
    assert len(br_ttl._stale_cmd_acks) < 50
    # Even 100 s later with Teensy still echoing 1, 1 is NEVER reallocated or fabricated!
    now_box[0] += 100.0
    u_after_long = alloc_cmd(br_ttl, 1)
    assert u_after_long not in (0, 1)
    feed_tel(br_ttl, True, 1)
    assert br_ttl._cmd_acked is None
    feed_tel(br_ttl, True, u_after_long)
    assert br_ttl._cmd_acked == 1

    # --- (2c) CARBON-R29-1 boundary: stale_len == 254 (253 unacked cmds + last_uart=1 -> _reset_acks)
    #          tracks Attempt 1 cleanly without dropping its ack! ---
    now_box = [400.0]
    br_254 = Bridge(None, None, {}, clock=lambda: now_box[0])
    feed_tel(br_254, True, 1)
    for k in range(1, 254):
        assert alloc_cmd(br_254, k) != 0
    assert br_254._cmd_overflow_seq is None and len(br_254._cmd_inflight) == 253
    br_254._reset_acks()
    assert len(br_254._stale_cmd_acks) == 254 and br_254._cmd_overflow_seq is None
    u_first = alloc_cmd(br_254, 1)
    assert u_first != 0 and u_first not in br_254._stale_cmd_acks
    feed_tel(br_254, True, u_first)
    assert br_254._cmd_acked == 1, f"CARBON-R29-1: dropped first post-reconnect ack at stale_len==254: {br_254._cmd_acked}"
    assert br_254._cmd_overflow_seq is None
    u_second = alloc_cmd(br_254, 2)
    assert u_second not in (0, u_first)
    feed_tel(br_254, True, u_second)
    assert br_254._cmd_acked == 2

    # --- (2d) Link reopen while saturated: Telemetry #1 echoing overflow_seq clears barrier cleanly ---
    now_box = [450.0]
    br_re = Bridge(None, None, {}, clock=lambda: now_box[0])
    feed_tel(br_re, True, 1)
    for k in range(1, 260):
        alloc_cmd(br_re, k)
    ovf = br_re._cmd_overflow_seq
    assert ovf is not None
    br_re._reset_acks(link_reset=True)
    assert br_re._ack_synced is False and br_re._cmd_overflow_seq == ovf
    # Pre-sync command reuses overflow_seq (never 0, never adds to stale)
    assert alloc_cmd(br_re, 1) == ovf
    # Telemetry #1 arrives carrying ovf -> clears barrier immediately!
    feed_tel(br_re, True, ovf)
    assert br_re._ack_synced is True and br_re._cmd_overflow_seq is None and br_re._cmd_acked is None
    u_ok = alloc_cmd(br_re, 2)
    assert u_ok not in (0, ovf)
    feed_tel(br_re, True, u_ok)
    assert br_re._cmd_acked == 2

    # --- (3) NEON-R29-2 PROBE 2: Teensy reboot (valid: True -> False) during saturated overflow NEVER fabricates ack ---
    now_box = [500.0]
    br_reb = Bridge(None, None, {}, clock=lambda: now_box[0])
    feed_tel(br_reb, True, 255, True, 255)
    wire_cmds = [alloc_cmd(br_reb, k) for k in range(1, 255)]
    wire_syncs = [alloc_sync(br_reb, k) for k in range(1, 255)]
    assert wire_cmds[0] == 1 and br_reb._cmd_overflow_seq == 254 and br_reb.seq == 255
    assert wire_syncs[0] == 1 and br_reb._sync_overflow_seq == 254 and br_reb.sync_seq == 255
    # Rebooted Teensy emits boot Telemetry(ack_flags=0) BEFORE draining buffered pre-reboot wire frames!
    feed_tel(br_reb, False, 0, False, 0)
    assert br_reb._cmd_acked is None and br_reb._sync_acked is None
    # Post-reboot Arm(999) + Sync(999) MUST NOT collide with buffered pre-reboot u_seq=1!
    u_arm = alloc_cmd(br_reb, 999)
    u_syn = alloc_sync(br_reb, 999)
    assert u_arm != 1 and u_arm != 0 and u_syn != 1 and u_syn != 0
    # Rebooted Teensy drains OLD pre-reboot u_seq=1 -> MUST stay None (NEVER fabricate 999!)
    feed_tel(br_reb, True, 1, True, 1)
    assert br_reb._cmd_acked is None, f"NEON-R29-2: fabricated post-reboot cmd ack={br_reb._cmd_acked}"
    assert br_reb._sync_acked is None, f"NEON-R29-2: fabricated post-reboot sync ack={br_reb._sync_acked}"
    # Once barrier drains (u=254), post-reboot commands/syncs recover cleanly!
    feed_tel(br_reb, True, 254, True, 254)
    assert br_reb._cmd_overflow_seq is None and br_reb._sync_overflow_seq is None
    u_post_c, u_post_s = alloc_cmd(br_reb, 1000), alloc_sync(br_reb, 1000)
    feed_tel(br_reb, True, u_post_c, True, u_post_s)
    assert br_reb._cmd_acked == 1000 and br_reb._sync_acked == 1000

    # --- (4a) OPUS-R29-2 S2 (kills Mutant Mg): 250 in-flight frames at driver change NEVER alias late ack ---
    now_box = [600.0]
    br_s2 = Bridge(None, None, {}, clock=lambda: now_box[0])
    feed_tel(br_s2, False, 0, False, 0)
    a_seqs = [alloc_cmd(br_s2, k) for k in range(1, 251)]
    assert a_seqs[0] == 1 and len(br_s2._cmd_inflight) == 250
    br_s2._reset_acks()
    b_seqs = [alloc_cmd(br_s2, k) for k in range(1, 11)]
    assert 1 not in b_seqs and 0 not in b_seqs
    feed_tel(br_s2, True, 1)
    assert br_s2._cmd_acked is None, f"OPUS-R29-2 S2 (Mg): late Driver A frame aliased Driver B ack={br_s2._cmd_acked}"

    # --- (4b) OPUS-R29-2 S1 (kills Mutant Mi) + Mh (seq-less collapse inheritance) + OPUS Part B E2E + CARBON-R29-2 ---
    async def body():
        loop = asyncio.get_running_loop()

        # S1 (Mi) + Mh (collapse inheritance) + CARBON-R29-2 demoted hello + OPUS Part B E2E
        a_sock, b_sock = socket.socketpair()
        for s in (a_sock, b_sock):
            s.setblocking(False)
        br_e2e = Bridge(LatestFrame(loop), os.dup(a_sock.fileno()), {"robot": "dog1", "source": "sock"})
        a_sock.close()
        srv = await start_server(br_e2e, "127.0.0.1", 0)
        port = srv.sockets[0].getsockname()[1]
        url = f"ws://127.0.0.1:{port}/control"
        try:
            async with connect(url) as c1, connect(url) as c2:
                assert json.loads(await c1.recv())["driver"] is True
                assert json.loads(await c2.recv())["driver"] is False
                b_sock.send(Telemetry(0, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12, 0, 0, 0).encode())
                await asyncio.wait_for(c1.recv(), 2.0)
                await asyncio.wait_for(c2.recv(), 2.0)

                # Mh: seq-less active-driver command collapsing onto same-flags command inherits client_seq!
                real_flush = br_e2e._flush
                br_e2e.tx_buf.extend(b"\xc0")
                br_e2e._flush = lambda: None
                await c1.send(json.dumps({"type": "command", "seq": 42, "enable": False}))
                await c1.send(json.dumps({"type": "command", "enable": False}))  # seq-less collapse!
                await asyncio.sleep(0.03)
                assert len(br_e2e.tx) == 1 and br_e2e.tx[-1][1].client_seq == 42, "OPUS-R29-2 (Mh): lost client_seq on collapse"
                br_e2e.tx_buf.clear()
                br_e2e._flush = real_flush
                br_e2e._flush()
                await asyncio.sleep(0.03)
                pkts_mh = [Command.decode(p) for p in SlipDecoder().feed(drain(b_sock.fileno()))]
                assert len(pkts_mh) == 1 and pkts_mh[0].seq != 0
                b_sock.send(Telemetry(1, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12, ACK_CMD_VALID, pkts_mh[0].seq, 0).encode())
                assert json.loads(await asyncio.wait_for(c1.recv(), 2.0))["ack"] == 42
                await asyncio.wait_for(c2.recv(), 2.0)

                # S1 (Mi) + NEON-R30-4: backed-up tty holds old Driver A's enable:True (seq=5001) AND
                # plain stop (seq=5000) across takeover by Driver B -> enable:True is DROPPED (NEON-R30-4)
                # while retained plain stop is scrubbed of client_seq (kills Mutant Mi)!
                br_e2e.tx_buf.extend(b"\xc0")
                br_e2e._flush = lambda: None
                await c1.send(json.dumps({"type": "command", "seq": 5000, "enable": False}))
                await c1.send(json.dumps({"type": "command", "seq": 5001, "enable": True}))
                await asyncio.sleep(0.03)
                assert len(br_e2e.tx) == 2 and br_e2e.tx[0][1].client_seq == 5000 and br_e2e.tx[1][1].client_seq == 5001
                # c2 takes over with stop (flags=0): _reset_acks() drops c1's enable:True and scrubs c1's stop,
                # then c2's stop collapses cleanly onto flags=0 with client_seq=1.
                await c2.send(json.dumps({"type": "command", "seq": 1, "enable": False}))
                assert json.loads(await asyncio.wait_for(c1.recv(), 2.0))["driver"] is False
                assert json.loads(await asyncio.wait_for(c2.recv(), 2.0))["driver"] is True
                c2_server_ws = br_e2e.driver
                assert c2_server_ws is not None
                assert len(br_e2e.tx) == 1 and br_e2e.tx[0][0] == 0 and br_e2e.tx[0][1].client_seq == 1

                # CARBON-R29-2: demoted c1 presses Disarm inside DEMOTED_GRACE_S -> receives hello(driver:false)!
                await c1.send(json.dumps({"type": "command", "enable": False}))
                h_dem = json.loads(await asyncio.wait_for(c1.recv(), 2.0))
                assert h_dem["type"] == "hello" and h_dem["driver"] is False and h_dem["has_driver"] is True
                assert br_e2e.driver is c2_server_ws

                # Drain tty -> ONLY c2's plain stop reaches wire (NEVER c1's dropped enable:True!)
                br_e2e.tx_buf.clear()
                br_e2e._flush = real_flush
                br_e2e._flush()
                await asyncio.sleep(0.03)
                pkts_s1 = [Command.decode(p) for p in SlipDecoder().feed(drain(b_sock.fileno()))]
                assert len(pkts_s1) == 1 and pkts_s1[0].flags == 0
                b_sock.send(Telemetry(2, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12, ACK_CMD_VALID, pkts_s1[0].seq, 0).encode())
                m_c2_ok = json.loads(await asyncio.wait_for(c2.recv(), 2.0))
                await asyncio.wait_for(c1.recv(), 2.0)
                assert m_c2_ok["ack"] == 1

                # Explicit Mutant-Mi kill: retained plain stop (flags=0, seq=5004) in self.tx across
                # _reset_acks() followed by a distinct-flags command (flags=1, seq=2) keeps c1's stop
                # ahead of c2's command with client_seq scrubbed to None so it NEVER fabricates 5004!
                br_e2e.tx_buf.extend(b"\xc0")
                br_e2e._flush = lambda: None
                await c2.send(json.dumps({"type": "command", "seq": 5004, "enable": False}))
                await asyncio.sleep(0.02)
                br_e2e._reset_acks()
                assert len(br_e2e.tx) == 1 and br_e2e.tx[0][1].client_seq is None, (
                    "OPUS-R29-2 S1 (Mi): failed to scrub old driver client_seq on retained plain stop"
                )
                await c2.send(json.dumps({"type": "command", "seq": 2, "enable": True}))
                await asyncio.sleep(0.02)
                br_e2e.tx_buf.clear()
                br_e2e._flush = real_flush
                br_e2e._flush()
                await asyncio.sleep(0.03)
                pkts_mi = [Command.decode(p) for p in SlipDecoder().feed(drain(b_sock.fileno()))]
                assert len(pkts_mi) == 2 and pkts_mi[0].flags == 0 and pkts_mi[1].flags == 1
                b_sock.send(Telemetry(3, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12, ACK_CMD_VALID, pkts_mi[0].seq, 0).encode())
                m_mi = json.loads(await asyncio.wait_for(c2.recv(), 2.0))
                await asyncio.wait_for(c1.recv(), 2.0)
                assert m_mi["ack"] is None, f"OPUS-R29-2 S1 (Mi): scrubbed stop fabricated ack={m_mi['ack']}"
                b_sock.send(Telemetry(4, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12, ACK_CMD_VALID, pkts_mi[1].seq, 0).encode())
                m_mi2 = json.loads(await asyncio.wait_for(c2.recv(), 2.0))
                await asyncio.wait_for(c1.recv(), 2.0)
                assert m_mi2["ack"] == 2

                # OPUS-R29-1 Part B E2E: saturate window on c2 -> disconnect c2 -> new c3 recovers with 0 wire seq==0!
                dec_e2e = SlipDecoder()
                for k in range(2, 265):
                    await c2.send(json.dumps({"type": "command", "seq": k, "enable": (k % 2 == 0)}))
                    if k % 20 == 0:
                        await asyncio.sleep(0.01)
                        dec_e2e.feed(drain(b_sock.fileno()))
                await asyncio.sleep(0.04)
                dec_e2e.feed(drain(b_sock.fileno()))
                assert br_e2e._cmd_overflow_seq is not None

            # Both c1 & c2 closed -> c3 connects as new driver after saturation!
            await asyncio.sleep(0.03)
            async with connect(url) as c3:
                assert json.loads(await c3.recv())["driver"] is True
                wire_seen: list[int] = []
                acks_seen: list[int | None] = []
                dec3 = SlipDecoder()
                for k in range(1, 6):
                    await c3.send(json.dumps({"type": "command", "seq": k, "enable": False}))
                    await asyncio.sleep(0.025)
                    for p in dec3.feed(drain(b_sock.fileno())):
                        dc = Command.decode(p)
                        if dc is not None:
                            wire_seen.append(dc.seq)
                            b_sock.send(Telemetry(10 + k, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12,
                                                  ACK_CMD_VALID, dc.seq, 0).encode())
                            acks_seen.append(json.loads(await asyncio.wait_for(c3.recv(), 2.0))["ack"])
                assert wire_seen and 0 not in wire_seen, f"OPUS-R29-1 Part B: emitted seq 0: {wire_seen}"
                assert 2 in acks_seen and 5 in acks_seen, f"OPUS-R29-1 Part B: failed to recover acks: {acks_seen}"
        finally:
            srv.close()
            await srv.wait_closed()
            br_e2e.detach(loop)
            b_sock.close()

    asyncio.run(body())


def test_r31_pi_bridge_unobserved_sticky_ack_tx_scrub_and_causal_fuzz():
    """Council R31 (NEON-R30-2, OPUS-R30-1, NEON-R30-4):
    (1) OPUS-R30-1 Cases A, B (control), C (reopen mid-session), D (cmd channel) & NEON-R30-2 Repro A:
        pre-sync allocation advances cur AND unobserved sticky bytes NEVER expire purely from
        wall-clock STALE_ACK_TTL_S without subsequent telemetry observation — even across >2 s
        telemetry stalls and full 260-frame post-stall bursts.
    (2) NEON-R30-2 Repro B (match-path resolution): active post-reset overflow_seq barrier resolves
        cleanly via match path across a >2 s telemetry stall with 0 fabricated acks and clean recovery.
    (3) NEON-R30-4: Bridge._reset_acks() drops all unsent FLAG_ENABLE / FLAG_RESUME / FLAG_CLEAR_FAULT
        commands queued in self.tx while retaining only plain stop frames (flags == 0, client_seq=None).
    (4) Deterministic-seed randomized causal-ack fuzzer covering both default and saturated profiles
        plus >2 s telemetry stalls, reopens, and reboots: 0 seq==0, 0 fabricated acks, 0 deadlocks."""
    import random

    from dog1_pi.link import FLAG_CLEAR_FAULT, FLAG_ENABLE, FLAG_RESUME
    from dog1_pi.server import STALE_ACK_TTL_S, _QueuedCommand, _QueuedSync

    def alloc_cmd(br: Bridge, client_seq: int | None) -> int:
        (
            u_seq,
            br.seq,
            br._cmd_overflow_seq,
            br._cmd_overflow_at,
            br._presync_cmd_seq,
        ) = br._alloc_seq(
            br.seq,
            br._cmd_inflight,
            br._cmd_sent_at,
            br._stale_cmd_acks,
            br._last_uart_cmd_ack,
            br._cmd_overflow_seq,
            br._cmd_overflow_at,
            br._presync_cmd_seq,
            client_seq,
        )
        return u_seq

    def alloc_sync(br: Bridge, client_seq: int | None) -> int:
        (
            u_seq,
            br.sync_seq,
            br._sync_overflow_seq,
            br._sync_overflow_at,
            br._presync_sync_seq,
        ) = br._alloc_seq(
            br.sync_seq,
            br._sync_inflight,
            br._sync_sent_at,
            br._stale_sync_acks,
            br._last_uart_sync_ack,
            br._sync_overflow_seq,
            br._sync_overflow_at,
            br._presync_sync_seq,
            client_seq,
        )
        return u_seq

    # --- (1) OPUS-R30-1 Cases A, B, C, D & NEON-R30-2 Repro A ---
    # Case A (sync, fresh start) + Case D (cmd, fresh start) + 260-frame burst during >2 s stall:
    now_box = [100.0]
    br_ad = Bridge(None, None, {}, clock=lambda: now_box[0])
    u_pre_c = alloc_cmd(br_ad, 7)
    u_pre_s = alloc_sync(br_ad, 7)
    assert u_pre_c == 1 and br_ad.seq == 2
    assert u_pre_s == 1 and br_ad.sync_seq == 2
    # Telemetry #1 predates Teensy applying pre-sync frames (ack_flags=0).
    br_ad._process_telemetry_acks(False, 0, False, 0)
    assert br_ad._ack_synced is True and br_ad._last_uart_cmd_ack is None and br_ad._last_uart_sync_ack is None
    # Telemetry stalls > STALE_ACK_TTL_S (even 10 s!).
    now_box[0] += STALE_ACK_TTL_S + 0.1
    u_new_c = alloc_cmd(br_ad, 8)
    u_new_s = alloc_sync(br_ad, 8)
    assert u_new_c not in (0, u_pre_c), f"OPUS-R30-1 Case D / NEON-R30-2 Repro A: reused pre-sync cmd byte {u_new_c}"
    assert u_new_s not in (0, u_pre_s), f"OPUS-R30-1 Case A / NEON-R30-2 Repro A: reused pre-sync sync byte {u_new_s}"
    # Even a full 260-frame burst during the unobserved gap MUST NOT reallocate u_pre_c / u_pre_s!
    burst_c = [alloc_cmd(br_ad, 9 + i) for i in range(260)]
    burst_s = [alloc_sync(br_ad, 9 + i) for i in range(260)]
    assert u_pre_c not in burst_c and 0 not in burst_c
    assert u_pre_s not in burst_s and 0 not in burst_s
    # Resuming telemetry carrying old sticky pre-sync byte 1 MUST NOT fabricate any causal ack!
    br_ad._process_telemetry_acks(True, u_pre_c, True, u_pre_s)
    assert br_ad._cmd_acked is None, f"OPUS-R30-1 Case D: fabricated cmd ack {br_ad._cmd_acked}"
    assert br_ad._sync_acked is None, f"OPUS-R30-1 Case A: fabricated sync ack {br_ad._sync_acked}"
    assert br_ad._last_uart_cmd_ack == u_pre_c and br_ad._last_uart_sync_ack == u_pre_s

    # Case B (control): sticky pre-sync byte observed before gap -> still safe and resolves cleanly.
    now_box = [200.0]
    br_b = Bridge(None, None, {}, clock=lambda: now_box[0])
    u_pre_sb = alloc_sync(br_b, 7)
    br_b._process_telemetry_acks(False, 0, True, u_pre_sb)
    now_box[0] += STALE_ACK_TTL_S + 0.5
    u_sb2 = alloc_sync(br_b, 8)
    assert u_sb2 not in (0, u_pre_sb)
    br_b._process_telemetry_acks(False, 0, True, u_pre_sb)
    assert br_b._sync_acked is None
    br_b._process_telemetry_acks(False, 0, True, u_sb2)
    assert br_b._sync_acked == 8

    # Case C (sync & cmd, serial loss + reopen mid-session, mirrors Opus fuzz seed 391):
    now_box = [300.0]
    br_c = Bridge(None, None, {}, clock=lambda: now_box[0])
    br_c._process_telemetry_acks(False, 0, False, 0)
    u_s1 = alloc_sync(br_c, 1)
    br_c._process_telemetry_acks(False, 0, True, u_s1)
    assert br_c._sync_acked == 1 and br_c._last_uart_sync_ack == u_s1
    br_c._reset_acks(link_reset=True)
    assert br_c._ack_synced is False and br_c._last_tel_at is None
    u_pre_re = alloc_sync(br_c, 2)
    assert u_pre_re not in (0, u_s1)
    br_c._process_telemetry_acks(False, 0, True, u_s1)  # pre-apply telemetry on reopened fd
    now_box[0] += STALE_ACK_TTL_S + 4.5  # 6.5 s downlink gap (seed 391)
    u_post_re = alloc_sync(br_c, 3)
    assert u_post_re not in (0, u_s1, u_pre_re), f"OPUS-R30-1 Case C: reused pre-sync byte {u_post_re}"
    br_c._process_telemetry_acks(False, 0, True, u_pre_re)  # old sticky pre-sync echo
    assert br_c._sync_acked is None, f"OPUS-R30-1 Case C: fabricated sync_ack {br_c._sync_acked}"
    br_c._process_telemetry_acks(False, 0, True, u_post_re)
    assert br_c._sync_acked == 3

    # --- (2) NEON-R30-2 Repro B: retired post-reset overflow_seq across >2 s telemetry stall ---
    now_box = [400.0]
    br_ov = Bridge(None, None, {}, clock=lambda: now_box[0])
    br_ov._process_telemetry_acks(False, 0, False, 0)
    for k in range(1, 256):
        assert alloc_cmd(br_ov, k) != 0
    old_ov = br_ov._cmd_overflow_seq
    assert old_ov is not None
    br_ov._reset_acks()
    # Post-reset cmd 1 sent on overflow barrier old_ov (Teensy applies old_ov and echoes it sticky).
    assert alloc_cmd(br_ov, 1) == old_ov
    # Downlink stalls > STALE_ACK_TTL_S (no telemetry received during stall!).
    now_box[0] += STALE_ACK_TTL_S + 0.5
    # Driver sends burst cmds 2..256 during the telemetry stall.
    burst_ov = [alloc_cmd(br_ov, k) for k in range(2, 257)]
    assert 0 not in burst_ov
    # Stale Teensy echo carrying old_ov (from cmd 1 ONLY!) MUST NOT fabricate ack 254!
    br_ov._process_telemetry_acks(True, old_ov, False, 0)
    assert br_ov._cmd_acked is None, f"NEON-R30-2 Repro B: fabricated ack={br_ov._cmd_acked} from stale overflow_seq"
    assert br_ov._cmd_overflow_seq is None and br_ov._last_uart_cmd_ack == old_ov
    # Liveness: next command resolves immediately!
    u_rec = alloc_cmd(br_ov, 257)
    assert u_rec not in (0, old_ov)
    br_ov._process_telemetry_acks(True, u_rec, False, 0)
    assert br_ov._cmd_acked == 257

    # --- (3) NEON-R30-4: _reset_acks() drops unsent FLAG_ENABLE / FLAG_RESUME / FLAG_CLEAR_FAULT ---
    for link_reset in (False, True):
        br_tx = Bridge(None, None, {})
        br_tx.tx.append((0, _QueuedCommand(Command(0, 0), 10)))
        br_tx.tx.append((FLAG_ENABLE, _QueuedCommand(Command(0, FLAG_ENABLE), 11)))
        br_tx.tx.append((FLAG_ENABLE | FLAG_RESUME, _QueuedCommand(Command(0, FLAG_ENABLE | FLAG_RESUME), 12)))
        br_tx.tx.append((FLAG_CLEAR_FAULT, _QueuedCommand(Command(0, FLAG_CLEAR_FAULT), 13)))
        br_tx.tx.append((-1, _QueuedSync(14)))
        br_tx._reset_acks(link_reset=link_reset)
        assert len(br_tx.tx) == 1, f"NEON-R30-4 (link_reset={link_reset}): retained dangerous tx items: {list(br_tx.tx)}"
        flags_kept, item_kept = br_tx.tx[0]
        assert flags_kept == 0 and isinstance(item_kept, _QueuedCommand)
        assert item_kept.cmd.flags == 0 and item_kept.client_seq is None and item_kept.demoted is True

    # --- (4) Randomized causal-ack fuzzer (default + saturate + >2 s telemetry stalls + reopens + reboots) ---
    L_MAX = 0.12
    HOLD_MAX = 0.25
    for profile, seed0, runs in (("default", 0, 80), ("saturate", 10000, 80)):
        for run_idx in range(runs):
            rng = random.Random(seed0 + run_idx)
            now_box = [100.0]
            br = Bridge(None, None, {}, clock=lambda: now_box[0])
            epoch = 0
            next_cseq = {"cmd": 1, "sync": 1}
            wire_id = {"cmd": 0, "sync": 0}
            up_q: list[tuple[float, str, int, int, int, int | None]] = []
            teensy_rx = {"cmd": None, "sync": None}
            teensy_applied = {"cmd": (False, 0, 0), "sync": (False, 0, 0)}
            hold_until = 0.0
            cseq_wid: dict[str, dict[int, int]] = {"cmd": {}, "sync": {}}
            down_q: list[tuple[float, tuple[bool, int, int], tuple[bool, int, int]]] = []
            down_outage_until = 0.0
            last_up_deliv = 0.0
            last_down_deliv = 0.0

            def _apply_up(t_now: float) -> None:
                nonlocal hold_until
                keep = []
                for item in up_q:
                    if item[0] <= t_now:
                        _, ch, u, wid, _ep, _cs = item
                        teensy_rx[ch] = (u, wid)
                        if ch == "cmd" and rng.random() < 0.08:
                            hold_until = max(hold_until, t_now + rng.uniform(0.01, HOLD_MAX))
                    else:
                        keep.append(item)
                up_q[:] = keep
                if t_now >= hold_until:
                    for ch in ("cmd", "sync"):
                        if teensy_rx[ch] is not None:
                            u, wid = teensy_rx[ch]
                            teensy_applied[ch] = (True, u, wid)
                            teensy_rx[ch] = None

            def _deliver_down(t_now: float) -> None:
                keep = []
                for item in down_q:
                    if item[0] <= t_now:
                        _, cs_st, ss_st = item
                        br._process_telemetry_acks(cs_st[0], cs_st[1], ss_st[0], ss_st[1])
                        for ch, pub, st in (("cmd", br._cmd_acked, cs_st), ("sync", br._sync_acked, ss_st)):
                            if pub is not None:
                                assert pub in cseq_wid[ch], (
                                    f"{profile} seed={seed0+run_idx}: S1 cross-epoch {ch} ack {pub}"
                                )
                                req_wid = cseq_wid[ch][pub]
                                assert st[0] and st[2] >= req_wid, (
                                    f"{profile} seed={seed0+run_idx}: S1 fabricated {ch} ack {pub} "
                                    f"(wid {req_wid} > applied {st})"
                                )
                    else:
                        keep.append(item)
                down_q[:] = keep

            for _ in range(220):
                dt = rng.choice([0.005, 0.02, 0.05, 0.25, 2.3, 6.5]) if rng.random() < 0.12 else rng.uniform(0.005, 0.04)
                now_box[0] += dt
                t_now = now_box[0]
                _apply_up(t_now)
                _deliver_down(t_now)

                action = rng.random()
                if action < (0.65 if profile == "saturate" else 0.45):
                    burst = rng.randint(1, 30) if profile == "saturate" else rng.randint(1, 3)
                    for _ in range(burst):
                        ch = "cmd" if rng.random() < 0.6 else "sync"
                        cseq = next_cseq[ch]
                        next_cseq[ch] += 1
                        wire_id[ch] += 1
                        wid = wire_id[ch]
                        u = alloc_cmd(br, cseq) if ch == "cmd" else alloc_sync(br, cseq)
                        assert 1 <= u <= 255, f"S0: invalid wire seq {u}"
                        cseq_wid[ch][cseq] = wid
                        if rng.random() > 0.08:
                            last_up_deliv = max(last_up_deliv, t_now + rng.uniform(0.001, L_MAX))
                            up_q.append((last_up_deliv, ch, u, wid, epoch, cseq))
                elif action < 0.78:
                    if t_now >= down_outage_until:
                        last_down_deliv = max(last_down_deliv, t_now + rng.uniform(0.001, L_MAX))
                        down_q.append((
                            last_down_deliv,
                            teensy_applied["cmd"],
                            teensy_applied["sync"],
                        ))
                elif action < 0.85:
                    down_outage_until = t_now + rng.uniform(0.5, 7.0)
                    down_q.clear()
                elif action < 0.91:
                    epoch += 1
                    cseq_wid = {"cmd": {}, "sync": {}}
                    next_cseq = {"cmd": 1, "sync": 1}
                    br._reset_acks(link_reset=False)
                elif action < 0.96:
                    epoch += 1
                    cseq_wid = {"cmd": {}, "sync": {}}
                    next_cseq = {"cmd": 1, "sync": 1}
                    down_q.clear()
                    br._reset_acks(link_reset=True)
                else:
                    teensy_rx = {"cmd": None, "sync": None}
                    teensy_applied = {"cmd": (False, 0, 0), "sync": (False, 0, 0)}
                    hold_until = 0.0
                    down_q.clear()
                    down_q.append((t_now + 0.01, (False, 0, 0), (False, 0, 0)))

            now_box[0] += L_MAX + HOLD_MAX + 0.05
            _apply_up(now_box[0])
            _deliver_down(now_box[0])
            br._process_telemetry_acks(
                teensy_applied["cmd"][0], teensy_applied["cmd"][1],
                teensy_applied["sync"][0], teensy_applied["sync"][1],
            )
            resolved = {"cmd": False, "sync": False}
            for _ in range(3):
                now_box[0] += 0.02
                for ch in ("cmd", "sync"):
                    if resolved[ch]:
                        continue
                    cseq = next_cseq[ch]
                    next_cseq[ch] += 1
                    wire_id[ch] += 1
                    u = alloc_cmd(br, cseq) if ch == "cmd" else alloc_sync(br, cseq)
                    assert 1 <= u <= 255
                    cseq_wid[ch][cseq] = wire_id[ch]
                    teensy_applied[ch] = (True, u, wire_id[ch])
                br._process_telemetry_acks(
                    teensy_applied["cmd"][0], teensy_applied["cmd"][1],
                    teensy_applied["sync"][0], teensy_applied["sync"][1],
                )
                if br._cmd_acked == next_cseq["cmd"] - 1:
                    resolved["cmd"] = True
                if br._sync_acked == next_cseq["sync"] - 1:
                    resolved["sync"] = True
                if resolved["cmd"] and resolved["sync"]:
                    break
            assert resolved["cmd"] and resolved["sync"], (
                f"{profile} seed={seed0+run_idx}: L1 liveness failure: {resolved}"
            )


def test_r32_pi_bridge_tx_buf_scrub_saturation_fifo_and_barrier_retirement():
    """Council R32 (NEON-R31-1, CARBON-R31-1, CARBON-R31-2, OPUS-R31-3):
    (1) Real OS socketpair backpressure (zero os.write mocks!) across driver disconnect and viewer
        Disarm takeover: unstarted FLAG_ENABLE / FLAG_RESUME / FLAG_CLEAR_FAULT / Sync frames in
        self.tx_buf are dropped outright (never flushing to Teensy after disconnect or ahead of stop).
    (2) Partial-write SLIP abort (1..len-1 bytes written before BlockingIOError): _reset_acks()
        replaces self.tx_buf with ESC 0x00 END, cleanly discarding the partial frame at EVERY split
        offset (including len-1 where only trailing END remained) so subsequent stops decode intact.
    (3) Preserved plain stop (flags == 0) in self.tx_buf stays pinned against TTL expiry while
        unsent and refreshes its stale timestamp upon actual wire-write completion.
    (4) CARBON-R31-2 exact 54-command Driver-A -> Driver-B takeover repro (cmd & sync): zero-free-byte
        saturation reuses queue[-1][0] at the FIFO tail without stealing quarantined bytes from
        _stale_*_acks -> 0 fabricated acks, 100% liveness.
    (5) OPUS-R31-3 direct revert-killer for server.py:242 (retired barrier re-quarantine across >2 s
        telemetry stall on both cmd & sync) + STALE_ACK_TTL_S floor check + unmatched-ack fuzz."""
    import random
    import socket

    from dog1_pi.link import (
        ACK_CMD_VALID, ACK_SYNC_VALID, END, ESC, FLAG_CLEAR_FAULT, FLAG_ENABLE, FLAG_RESUME, Sync,
    )
    from dog1_pi.server import STALE_ACK_TTL_S, _QueuedCommand
    from websockets.asyncio.client import connect

    def drain_fd(fd: int) -> bytes:
        out = b""
        while True:
            try:
                chunk = os.read(fd, 65536)
            except (BlockingIOError, OSError):
                return out
            if not chunk:
                return out
            out += chunk

    def fill_socket_with_end(sock: socket.socket) -> None:
        """Fill the OS kernel socketpair send/recv buffers with SLIP END (0xC0) bytes until
        real non-blocking os.write() raises BlockingIOError (zero mocks!)."""
        filler = bytes([END]) * 4096
        fd = sock.fileno()
        for _ in range(1024):
            try:
                os.write(fd, filler)
            except BlockingIOError:
                return
        # Drain down to smaller chunks so the remaining <4096 B room is completely filled too.
        small = bytes([END]) * 64
        for _ in range(1024):
            try:
                os.write(fd, small)
            except BlockingIOError:
                return
        raise AssertionError("failed to saturate real OS socketpair buffer")

    def alloc_cmd(br: Bridge, client_seq: int | None) -> int:
        (
            u_seq, br.seq, br._cmd_overflow_seq, br._cmd_overflow_at, br._presync_cmd_seq,
        ) = br._alloc_seq(
            br.seq, br._cmd_inflight, br._cmd_sent_at, br._stale_cmd_acks,
            br._last_uart_cmd_ack, br._cmd_overflow_seq, br._cmd_overflow_at,
            br._presync_cmd_seq, client_seq, br._pinned_seq(is_sync=False),
        )
        return u_seq

    def alloc_sync(br: Bridge, client_seq: int | None) -> int:
        (
            u_seq, br.sync_seq, br._sync_overflow_seq, br._sync_overflow_at, br._presync_sync_seq,
        ) = br._alloc_seq(
            br.sync_seq, br._sync_inflight, br._sync_sent_at, br._stale_sync_acks,
            br._last_uart_sync_ack, br._sync_overflow_seq, br._sync_overflow_at,
            br._presync_sync_seq, client_seq, br._pinned_seq(is_sync=True),
        )
        return u_seq

    # --- (1) Real OS socketpair backpressure (ZERO mocks!) on disconnect & viewer Disarm takeover ---
    dangerous_payloads = [
        ("enable", {"type": "command", "seq": 2, "enable": True, "vx": 500}),
        ("resume", {"type": "command", "seq": 2, "enable": True, "resume": True}),
        ("clear_fault", {"type": "command", "seq": 2, "enable": False, "clear_fault": True}),
        ("sync", {"type": "sync", "seq": 2}),
    ]

    async def run_real_os_backpressure() -> None:
        loop = asyncio.get_running_loop()
        for scenario in ("disconnect", "takeover"):
            for label, payload in dangerous_payloads:
                a_sock, b_sock = socket.socketpair()
                for s in (a_sock, b_sock):
                    s.setblocking(False)
                    for opt in (socket.SO_SNDBUF, socket.SO_RCVBUF):
                        try:
                            s.setsockopt(socket.SOL_SOCKET, opt, 4096)
                        except OSError:
                            pass
                br = Bridge(LatestFrame(loop), os.dup(a_sock.fileno()), {"robot": "dog1", "source": "sock"})
                srv = await start_server(br, "127.0.0.1", 0)
                port = srv.sockets[0].getsockname()[1]
                url = f"ws://127.0.0.1:{port}/control"
                try:
                    # Fill kernel buffers with SLIP END bytes so real os.write() hits BlockingIOError.
                    fill_socket_with_end(a_sock)
                    if scenario == "disconnect":
                        async with connect(url) as c1:
                            assert json.loads(await c1.recv())["driver"] is True
                            await c1.send(json.dumps(payload))
                            await asyncio.sleep(0.03)
                            assert len(br.tx) == 0 and len(br.tx_buf) > 0 and br._tx_buf_started is False, (
                                f"NEON-R31-1 ({scenario}/{label}): expected unstarted tx_buf under OS backpressure"
                            )
                        await asyncio.sleep(0.04)
                        assert br.driver is None
                        assert len(br.tx_buf) == 0 and len(br.tx) == 0 and br._writer is False, (
                            f"NEON-R31-1 ({scenario}/{label}): dangerous frame survived disconnect in tx_buf"
                        )
                        raw = drain_fd(b_sock.fileno())
                        await asyncio.sleep(0.03)
                        raw += drain_fd(b_sock.fileno())
                        pkts = SlipDecoder().feed(raw)
                        assert pkts == [], f"NEON-R31-1 ({scenario}/{label}): leaked post-disconnect frames: {pkts}"
                    else:
                        async with connect(url) as c1, connect(url) as c2:
                            assert json.loads(await c1.recv())["driver"] is True
                            assert json.loads(await c2.recv())["driver"] is False
                            await c1.send(json.dumps(payload))
                            await asyncio.sleep(0.03)
                            assert len(br.tx) == 0 and len(br.tx_buf) > 0 and br._tx_buf_started is False
                            # Viewer c2 clicks Disarm while c1's dangerous frame sits unstarted in tx_buf!
                            await c2.send(json.dumps({"type": "command", "seq": 1, "enable": False}))
                            assert json.loads(await asyncio.wait_for(c1.recv(), 2.0))["driver"] is False
                            assert json.loads(await asyncio.wait_for(c2.recv(), 2.0))["driver"] is True
                            # Drain the OS socketpair so c2's Disarm flushes onto the wire!
                            dec = SlipDecoder()
                            pkts = dec.feed(drain_fd(b_sock.fileno()))
                            for _ in range(10):
                                await asyncio.sleep(0.02)
                                pkts.extend(dec.feed(drain_fd(b_sock.fileno())))
                                if pkts:
                                    break
                            cmds = [Command.decode(p) for p in pkts if Command.decode(p) is not None]
                            syncs = [Sync.decode(p) for p in pkts if Sync.decode(p) is not None]
                            assert syncs == [], f"NEON-R31-1 ({scenario}/{label}): leaked Sync ahead of stop: {syncs}"
                            assert len(cmds) == 1 and cmds[0].flags == 0, (
                                f"NEON-R31-1 ({scenario}/{label}): expected only viewer stop, got {cmds}"
                            )
                finally:
                    srv.close()
                    await srv.wait_closed()
                    br.detach(loop)
                    a_sock.close()
                    b_sock.close()

    asyncio.run(run_real_os_backpressure())

    # --- (2) Partial-write SLIP abort at EVERY split offset (1..len-1) ---
    for frame in (
        Command(1, FLAG_ENABLE, vx_mm_s=500).encode(),
        Command(1, FLAG_ENABLE | FLAG_RESUME).encode(),
        Command(1, FLAG_CLEAR_FAULT).encode(),
        Sync(1).encode(),
    ):
        stop_frame = Command(2, 0).encode()
        for split in range(1, len(frame)):
            dec = SlipDecoder()
            stream = frame[:split] + bytes((ESC, 0x00, END)) + stop_frame
            pkts = dec.feed(stream)
            assert len(pkts) == 1, f"split={split}: expected only trailing stop, got {len(pkts)} packets"
            cmd = Command.decode(pkts[0])
            assert cmd is not None and cmd.seq == 2 and cmd.flags == 0

    # End-to-end Bridge partial-write abort across _flush() -> _reset_acks() -> viewer stop:
    for flags in (FLAG_ENABLE, FLAG_ENABLE | FLAG_RESUME, FLAG_CLEAR_FAULT):
        full_frame = Command(1, flags).encode()
        for split in (1, 10, len(full_frame) - 2, len(full_frame) - 1):
            a_sock, b_sock = socket.socketpair()
            for s in (a_sock, b_sock):
                s.setblocking(False)
            br_pw = Bridge(None, os.dup(a_sock.fileno()), {})
            real_write = os.write
            state_pw = {"limit": split}

            def partial_write(fd, data, _br=br_pw, _real=real_write, _st=state_pw):
                if fd == _br.fd and _st["limit"] is not None:
                    lim = _st["limit"]
                    if lim == 0:
                        raise BlockingIOError(35, "EAGAIN")
                    _st["limit"] = 0
                    return _real(fd, bytes(data[:lim]))
                return _real(fd, data)

            try:
                os.write = partial_write
                br_pw._write(_QueuedCommand(Command(0, flags), 10), flags)
                assert br_pw._tx_buf_started is True and len(br_pw.tx_buf) == len(full_frame) - split
                br_pw._reset_acks()
                assert br_pw.tx_buf == bytearray((ESC, 0x00, END))
                assert br_pw._tx_buf_kind is None and br_pw._tx_buf_seq is None
                state_pw["limit"] = None
                br_pw._write(_QueuedCommand(Command(0, 0), 1), 0)
                pkts = SlipDecoder().feed(drain_fd(b_sock.fileno()))
                cmds = [Command.decode(p) for p in pkts if Command.decode(p) is not None]
                assert len(cmds) == 1 and cmds[0].flags == 0, f"flags={flags} split={split}: leaked {cmds}"
            finally:
                os.write = real_write
                if br_pw.fd is not None:
                    os.close(br_pw.fd)
                    br_pw.fd = None
                a_sock.close()
                b_sock.close()

    # --- (3) Preserved plain stop in self.tx_buf stays pinned against TTL expiry until emitted ---
    a_sock, b_sock = socket.socketpair()
    for s in (a_sock, b_sock):
        s.setblocking(False)
    now_box = [500.0]
    br_pin = Bridge(None, os.dup(a_sock.fileno()), {}, clock=lambda: now_box[0])
    real_write = os.write
    block_flag = [True]

    def blocked_write(fd, data):
        if fd == br_pin.fd and block_flag[0]:
            raise BlockingIOError(35, "EAGAIN")
        return real_write(fd, data)

    try:
        os.write = blocked_write
        br_pin._process_telemetry_acks(False, 0, False, 0)
        br_pin._write(_QueuedCommand(Command(0, 0), 1), 0)
        stop_u = br_pin._tx_buf_seq
        assert stop_u is not None and len(br_pin.tx_buf) > 0
        br_pin._reset_acks()
        assert len(br_pin.tx_buf) > 0 and stop_u in br_pin._stale_cmd_acks
        # Advance > STALE_ACK_TTL_S while RX telemetry flows (2 frames so _last_tel_at - TTL >= 500.0)
        # and plain stop is STILL unsent in tx_buf!
        now_box[0] += STALE_ACK_TTL_S + 1.0
        br_pin._process_telemetry_acks(True, 99, False, 0)
        now_box[0] += 0.02
        br_pin._process_telemetry_acks(True, 99, False, 0)
        assert stop_u in br_pin._stale_cmd_acks, "NEON-R31-1: unsent plain stop seq expired while still in tx_buf"
        # Once tty unblocks and writes the stop, its stale timestamp refreshes to actual wire-emission time!
        block_flag[0] = False
        emit_at = now_box[0] + 0.5
        now_box[0] = emit_at
        br_pin._flush()
        assert len(br_pin.tx_buf) == 0 and br_pin._tx_buf_seq is None
        assert br_pin._stale_cmd_acks[stop_u] == emit_at
    finally:
        os.write = real_write
        if br_pin.fd is not None:
            os.close(br_pin.fd)
            br_pin.fd = None
        a_sock.close()
        b_sock.close()

    # --- (4) CARBON-R31-2: exact 54-command Driver-A -> Driver-B takeover repro (cmd AND sync) ---
    for ch in ("cmd", "sync"):
        br_c2 = Bridge(None, None, {}, clock=lambda: 100.0)
        br_c2._process_telemetry_acks(False, 0, False, 0)
        alloc = alloc_cmd if ch == "cmd" else alloc_sync
        for k in range(1, 201):
            assert alloc(br_c2, k) != 0
        br_c2._reset_acks()
        for k in range(1, 55):
            assert alloc(br_c2, k) != 0
        if ch == "cmd":
            br_c2._process_telemetry_acks(True, 255, False, 0)
        else:
            br_c2._process_telemetry_acks(False, 0, True, 255)
        u55 = alloc(br_c2, 55)
        assert u55 == 254, f"CARBON-R31-2 ({ch}): expected FIFO tail reuse 254, got {u55}"
        stale = br_c2._stale_cmd_acks if ch == "cmd" else br_c2._stale_sync_acks
        assert 1 in stale, f"CARBON-R31-2 ({ch}): deleted live quarantined byte 1 from stale"
        # Teensy echoes Driver A's pre-takeover frame u=1 -> MUST NOT fabricate ack 54!
        if ch == "cmd":
            br_c2._process_telemetry_acks(True, 1, False, 0)
            assert br_c2._cmd_acked is None, f"CARBON-R31-2 (cmd): fabricated ack={br_c2._cmd_acked}"
            br_c2._process_telemetry_acks(True, 254, False, 0)
            assert br_c2._cmd_acked == 54 and br_c2._cmd_overflow_seq is None
            u56 = alloc_cmd(br_c2, 56)
            assert u56 not in (0, 254)
            br_c2._process_telemetry_acks(True, u56, False, 0)
            assert br_c2._cmd_acked == 56
        else:
            br_c2._process_telemetry_acks(False, 0, True, 1)
            assert br_c2._sync_acked is None, f"CARBON-R31-2 (sync): fabricated sync_ack={br_c2._sync_acked}"
            br_c2._process_telemetry_acks(False, 0, True, 254)
            assert br_c2._sync_acked == 54 and br_c2._sync_overflow_seq is None
            u56 = alloc_sync(br_c2, 56)
            assert u56 not in (0, 254)
            br_c2._process_telemetry_acks(False, 0, True, u56)
            assert br_c2._sync_acked == 56

    # --- (5) OPUS-R31-3: direct revert-killer for server.py:242 (retired barrier re-quarantine
    #         across >2 s telemetry stall on cmd & sync) + STALE_ACK_TTL_S floor check ---
    for ch in ("cmd", "sync"):
        now_box = [400.0]
        br_s2 = Bridge(None, None, {}, clock=lambda: now_box[0])
        alloc = alloc_cmd if ch == "cmd" else alloc_sync
        br_s2._process_telemetry_acks(False, 0, False, 0)
        assert alloc(br_s2, 1) == 1
        now_box[0] = 402.0
        for k in range(2, 256):
            assert alloc(br_s2, k) != 0
        old_ov = br_s2._cmd_overflow_seq if ch == "cmd" else br_s2._sync_overflow_seq
        assert old_ov == 255
        br_s2._reset_acks()
        assert alloc(br_s2, 1000) == old_ov
        now_box[0] = 402.05
        if ch == "cmd":
            br_s2._process_telemetry_acks(True, 2, False, 0)
        else:
            br_s2._process_telemetry_acks(False, 0, True, 2)
        # > 2.0 s downlink stall (no telemetry since 402.05; now - overflow_at = 2.06 >= STALE_ACK_TTL_S
        # while overflow_at = 402.0 > cutoff = 400.05!): retiring barrier MUST stay quarantined!
        now_box[0] = 404.06
        u1001 = alloc(br_s2, 1001)
        assert u1001 == 1
        stale = br_s2._stale_cmd_acks if ch == "cmd" else br_s2._stale_sync_acks
        assert old_ov in stale, f"OPUS-R31-3 ({ch}): retired barrier {old_ov} left quarantine during >2 s stall"
        now_box[0] = 404.07
        u1002 = alloc(br_s2, 1002)
        assert u1002 != old_ov, f"OPUS-R31-3 ({ch}): reused retired barrier byte {old_ov}"
        if ch == "cmd":
            br_s2._process_telemetry_acks(True, old_ov, False, 0)
            assert br_s2._cmd_acked is None, f"OPUS-R31-3 (cmd): fabricated ack={br_s2._cmd_acked} (Opus S2)"
        else:
            br_s2._process_telemetry_acks(False, 0, True, old_ov)
            assert br_s2._sync_acked is None, f"OPUS-R31-3 (sync): fabricated sync_ack={br_s2._sync_acked} (Opus S2)"

    # TTL floor check: a quarantined byte < 1.0 s old MUST NOT expire while telemetry flows.
    now_box = [600.0]
    br_ttl = Bridge(None, None, {}, clock=lambda: now_box[0])
    br_ttl._process_telemetry_acks(False, 0, False, 0)
    u_q = alloc_cmd(br_ttl, 1)
    br_ttl._reset_acks()
    now_box[0] += 1.0
    br_ttl._process_telemetry_acks(True, 99, False, 0)
    assert u_q in br_ttl._stale_cmd_acks, "STALE_ACK_TTL_S floor violated (< 1.0 s expired early)"

    # Saturation + unmatched external pre-existing ack randomized fuzz (triggers CARBON-R31-2 paths):
    L_MAX = 0.12
    for seed in range(60):
        rng = random.Random(32000 + seed)
        now_box = [100.0]
        br = Bridge(None, None, {}, clock=lambda: now_box[0])
        br._process_telemetry_acks(False, 0, False, 0)
        cseq = 1
        cseq_wid: dict[int, int] = {}
        wid = 0
        up_q: list[tuple[float, int, int]] = []
        last_up_at = 100.0
        applied: tuple[bool, int, int] = (False, 0, 0)
        # Pre-existing sticky Teensy bytes from before Bridge started (never in current inflight queue).
        pre_existing = rng.sample(range(1, 256), 5)

        def _drain_up(t_now: float) -> None:
            nonlocal applied
            keep = []
            for deliv_at, u_f, w_f in up_q:
                if deliv_at <= t_now:
                    applied = (True, u_f, w_f)
                else:
                    keep.append((deliv_at, u_f, w_f))
            up_q[:] = keep

        for _ in range(300):
            dt = rng.choice([0.001, 0.005, 0.02, 2.3]) if rng.random() < 0.15 else rng.uniform(0.001, 0.02)
            now_box[0] += dt
            t_now = now_box[0]
            _drain_up(t_now)
            r = rng.random()
            if r < 0.65:
                for _ in range(rng.randint(1, 35)):
                    wid += 1
                    u = alloc_cmd(br, cseq)
                    assert 1 <= u <= 255
                    cseq_wid[cseq] = wid
                    if rng.random() > 0.1:
                        last_up_at = max(last_up_at, t_now + rng.uniform(0.001, L_MAX))
                        if last_up_at - t_now <= 0.5:
                            up_q.append((last_up_at, u, wid))
                    cseq += 1
            elif r < 0.78:
                br._process_telemetry_acks(applied[0], applied[1], False, 0)
            elif r < 0.86 and not applied[0]:
                # Inject an unmatched pre-existing Teensy ack byte before any new frame applied (CARBON-R31-2!).
                ext = rng.choice(pre_existing)
                if ext not in {u for u, _ in br._cmd_inflight}:
                    br._process_telemetry_acks(True, ext, False, 0)
            else:
                br._reset_acks()
                cseq = 1
                cseq_wid.clear()
            if br._cmd_acked is not None:
                assert br._cmd_acked in cseq_wid, f"seed={seed}: cross-epoch ack {br._cmd_acked}"
                assert applied[0] and applied[2] >= cseq_wid[br._cmd_acked], (
                    f"seed={seed}: fabricated ack {br._cmd_acked} > applied {applied}"
                )
        # Calm phase: verify 100% liveness!
        now_box[0] += 1.0
        _drain_up(now_box[0])
        br._process_telemetry_acks(applied[0], applied[1], False, 0)
        ok = False
        for _ in range(3):
            now_box[0] += 0.02
            wid += 1
            u = alloc_cmd(br, cseq)
            assert 1 <= u <= 255
            cseq_wid[cseq] = wid
            applied = (True, u, wid)
            br._process_telemetry_acks(True, u, False, 0)
            if br._cmd_acked == cseq:
                ok = True
                break
            cseq += 1
        assert ok, f"seed={seed}: liveness failure after saturation + unmatched external acks"


def test_r33_pi_bridge_rejects_raw_bytes_and_scrubs_all_queued_items():
    """OPUS-R32-1: Bridge.tx / _write / _reset_acks / _flush only accept typed _QueuedCommand or
    _QueuedSync items with matching flags so no raw-bytes frame can ever bypass either driver-change
    safety scrub."""
    from dog1_pi.link import FLAG_CLEAR_FAULT, FLAG_ENABLE, FLAG_RESUME
    from dog1_pi.server import _SYNC_TX_KEY, _QueuedSync

    b = Bridge(None, 999, {"robot": "dog1"})
    b._flush = lambda: None

    # Raw bytes must be rejected outright by _write (both energizing and plain-stop flags).
    with pytest.raises(TypeError):
        b._write(b"raw-enable", FLAG_ENABLE)  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        b._write(b"raw-stop", 0)  # type: ignore[arg-type]
    assert len(b.tx) == 0

    # Mismatched flags must be rejected by _write so an energizing Command cannot masquerade as flags==0.
    with pytest.raises(ValueError):
        b._write(_QueuedCommand(Command(0, FLAG_ENABLE), 1), 0)
    with pytest.raises(ValueError):
        b._write(_QueuedSync(1), 0)
    assert len(b.tx) == 0

    # Even direct injection into b.tx cannot bypass _reset_acks() or _flush().
    b.tx.append((FLAG_ENABLE, b"raw-enable"))  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        b._reset_acks()
    b.tx.clear()

    r_fd, w_fd = os.pipe()
    os.set_blocking(r_fd, False)
    os.set_blocking(w_fd, False)
    try:
        bf = Bridge(None, w_fd, {"robot": "dog1"}, owns_fd=False)
        bf.tx.append((FLAG_ENABLE, b"raw-enable"))  # type: ignore[arg-type]
        with pytest.raises(TypeError):
            bf._flush()
        assert len(bf.tx_buf) == 0 and bf._tx_buf_kind is None
    finally:
        os.close(r_fd)
        os.close(w_fd)

    # Real typed production items pass through _write and are scrubbed strictly on _reset_acks().
    b._write(_QueuedCommand(Command(0, 0), 1), 0)
    b._write(_QueuedCommand(Command(0, FLAG_ENABLE), 2), FLAG_ENABLE)
    b._write(_QueuedCommand(Command(0, FLAG_ENABLE | FLAG_RESUME), 3), FLAG_ENABLE | FLAG_RESUME)
    b._write(_QueuedCommand(Command(0, FLAG_CLEAR_FAULT), 4), FLAG_CLEAR_FAULT)
    b._write(_QueuedSync(5), _SYNC_TX_KEY)
    assert len(b.tx) == 5
    b._reset_acks()
    assert len(b.tx) == 1
    flags_kept, item_kept = b.tx[0]
    assert flags_kept == 0 and isinstance(item_kept, _QueuedCommand)
    assert item_kept.cmd.flags == 0 and item_kept.client_seq is None and item_kept.demoted is True


def test_r34_bridge_driver_epoch_and_demoted_hello_semantics():
    """NEON-R33-1 / OPUS-R33-1 / CARBON-R33-2 / NEON-R34-1 / CARBON-R34-1 / OPUS-R34-1:
    (1) Bridge stamps a monotonic driver_epoch on every hello and telemetry frame, advancing strictly
        on driver-seat transitions (initial driver claim, takeover, driver disconnect), while staying
        unchanged when a viewer connects alongside an existing driver AND across serial link loss /
        reopen (_lost / _try_reopen) while the same driver remains seated.
    (2) Bridge sets demoted=True in hello ONLY when demoting the prior driver in _take_over() or
        answering a demoted client's stop inside DEMOTED_GRACE_S, and demoted=False on all passive
        bystander hellos (initial connect, empty-seat claim, driver disconnect, third-client takeover)."""
    import socket

    from websockets.asyncio.client import connect

    from dog1_pi.link import ACK_CMD_VALID, Mode, Telemetry

    async def body():
        loop = asyncio.get_running_loop()
        a, b = socket.socketpair()
        for s in (a, b):
            s.setblocking(False)
        reopen_peers: list[socket.socket] = []

        def reopen() -> int:
            a2, b2 = socket.socketpair()
            for s in (a2, b2):
                s.setblocking(False)
            reopen_peers.append(b2)
            return a2.detach()

        br = Bridge(
            LatestFrame(loop), a.fileno(), {"robot": "dog1", "source": "sim"},
            owns_fd=False, reopen=reopen,
        )
        br.reconnect_s = 0.01
        assert br._driver_epoch == 0
        srv = await start_server(br, "127.0.0.1", 0)
        port = srv.sockets[0].getsockname()[1]
        url = f"ws://127.0.0.1:{port}/control"
        try:
            async def recv_until_type(ws, want_type: str) -> dict:
                deadline = time.monotonic() + 2.0
                while time.monotonic() < deadline:
                    msg = json.loads(await asyncio.wait_for(ws.recv(), 2.0))
                    if msg.get("type") == want_type:
                        return msg
                raise AssertionError(f"timed out waiting for {want_type}")

            stop_msg = json.dumps({"type": "command", "enable": False})

            # (1) c1 connects as initial driver -> driver_epoch == 1, demoted == False.
            c1 = await connect(url)
            try:
                h1 = json.loads(await asyncio.wait_for(c1.recv(), 2.0))
                assert h1["type"] == "hello" and h1["driver"] is True and h1["has_driver"] is True
                assert h1["driver_epoch"] == 1 and h1["demoted"] is False

                # Seed ack tracking and confirm c1's seq=2 reaches ack=2 at driver_epoch=1.
                b.send(Telemetry(seq=1, mode=Mode.IDLE).encode())
                t0 = await recv_until_type(c1, "telemetry")
                assert t0["driver_epoch"] == 1 and t0["ack"] is None

                await c1.send(json.dumps({"type": "command", "seq": 2, "enable": False}))
                dec = SlipDecoder()
                cmd = None
                for _ in range(50):
                    try:
                        chunk = b.recv(4096)
                    except BlockingIOError:
                        await asyncio.sleep(0.005)
                        continue
                    for pkt in dec.feed(chunk):
                        c = Command.decode(pkt)
                        if c is not None:
                            cmd = c
                    if cmd is not None:
                        break
                assert cmd is not None
                b.send(Telemetry(seq=2, mode=Mode.IDLE, ack_flags=ACK_CMD_VALID, cmd_ack=cmd.seq).encode())
                t1 = await recv_until_type(c1, "telemetry")
                assert t1["driver_epoch"] == 1 and t1["ack"] == 2

                # (2) Viewer c2 joins while c1 is still driver -> driver_epoch MUST stay 1, demoted == False;
                #     telemetry carrying c1's pre-Arm ack=2 also carries driver_epoch=1!
                c2 = await connect(url)
                c3 = await connect(url)
                try:
                    h2 = json.loads(await asyncio.wait_for(c2.recv(), 2.0))
                    h3 = json.loads(await asyncio.wait_for(c3.recv(), 2.0))
                    assert h2["driver"] is False and h2["has_driver"] is True
                    assert h2["driver_epoch"] == 1 and h2["demoted"] is False
                    assert h3["driver"] is False and h3["has_driver"] is True
                    assert h3["driver_epoch"] == 1 and h3["demoted"] is False

                    b.send(Telemetry(seq=3, mode=Mode.IDLE, ack_flags=ACK_CMD_VALID, cmd_ack=cmd.seq).encode())
                    t2 = await recv_until_type(c2, "telemetry")
                    assert t2["driver_epoch"] == 1 and t2["ack"] == 2

                    # (3) c2 takes over from c1 while c3 watches -> epoch advances 1 -> 2;
                    #     c1 gets demoted=True, c2 gets driver=True/demoted=False, bystander c3 gets demoted=False!
                    await c2.send(stop_msg)
                    h1_dem = await recv_until_type(c1, "hello")
                    h2_win = await recv_until_type(c2, "hello")
                    h3_bys = await recv_until_type(c3, "hello")
                    assert h1_dem["driver"] is False and h1_dem["driver_epoch"] == 2 and h1_dem["demoted"] is True
                    assert h2_win["driver"] is True and h2_win["driver_epoch"] == 2 and h2_win["demoted"] is False
                    assert h3_bys["driver"] is False and h3_bys["driver_epoch"] == 2 and h3_bys["demoted"] is False

                    # (4) Demoted c1 sends stop inside DEMOTED_GRACE_S -> rejected with demoted=True, epoch stays 2.
                    await c1.send(stop_msg)
                    h1_rej = await recv_until_type(c1, "hello")
                    assert h1_rej["driver"] is False and h1_rej["has_driver"] is True
                    assert h1_rej["driver_epoch"] == 2 and h1_rej["demoted"] is True

                    # (5) Driver c2 disconnects -> epoch advances 2 -> 3, bystander c3 gets has_driver=False, demoted=False;
                    #     c3's stop then promotes c3 at epoch 4 with demoted=False!
                    await c2.close()
                    h3_drop = await recv_until_type(c3, "hello")
                    assert h3_drop["driver"] is False and h3_drop["has_driver"] is False
                    assert h3_drop["driver_epoch"] == 3 and h3_drop["demoted"] is False

                    await c3.send(stop_msg)
                    h3_drv = await recv_until_type(c3, "hello")
                    assert h3_drv["driver"] is True and h3_drv["has_driver"] is True
                    assert h3_drv["driver_epoch"] == 4 and h3_drv["demoted"] is False

                    # (6) Serial link loss (_lost) + reopen (_try_reopen) while c3 stays seated as driver
                    #     resets ack state without bumping driver_epoch (NEON-R34-1, CARBON-R34-1, OPUS-R34-1).
                    b.close()
                    deadline = time.monotonic() + 2.0
                    while (not reopen_peers or br.fd is None) and time.monotonic() < deadline:
                        await asyncio.sleep(0.01)
                    assert reopen_peers and br.fd is not None, "serial link did not reopen"
                    b2 = reopen_peers[0]
                    assert br.stats["link_lost"] == 1
                    assert br._driver_epoch == 4
                    assert br._cmd_acked is None and br._sync_acked is None and br._ack_synced is False

                    b2.send(Telemetry(seq=4, mode=Mode.IDLE).encode())
                    t_post = await recv_until_type(c3, "telemetry")
                    assert t_post["driver_epoch"] == 4 and t_post["ack"] is None

                    await c3.send(json.dumps({"type": "command", "seq": 1, "enable": False}))
                    dec2 = SlipDecoder()
                    cmd2 = None
                    for _ in range(50):
                        try:
                            chunk = b2.recv(4096)
                        except BlockingIOError:
                            await asyncio.sleep(0.005)
                            continue
                        for pkt in dec2.feed(chunk):
                            c = Command.decode(pkt)
                            if c is not None:
                                cmd2 = c
                        if cmd2 is not None:
                            break
                    assert cmd2 is not None
                    b2.send(Telemetry(seq=5, mode=Mode.IDLE, ack_flags=ACK_CMD_VALID, cmd_ack=cmd2.seq).encode())
                    t_acked = await recv_until_type(c3, "telemetry")
                    assert t_acked["driver_epoch"] == 4 and t_acked["ack"] == 1

                    # Viewer c4 joining after serial reopen while c3 stays driver MUST see the same
                    # driver_epoch == 4 in hello and telemetry; c3 disconnect then advances 4 -> 5.
                    c4 = await connect(url)
                    try:
                        h4 = json.loads(await asyncio.wait_for(c4.recv(), 2.0))
                        assert h4["driver"] is False and h4["has_driver"] is True
                        assert h4["driver_epoch"] == 4 and h4["demoted"] is False
                        b2.send(Telemetry(seq=6, mode=Mode.IDLE, ack_flags=ACK_CMD_VALID, cmd_ack=cmd2.seq).encode())
                        t4 = await recv_until_type(c4, "telemetry")
                        assert t4["driver_epoch"] == 4 and t4["ack"] == 1
                        await c3.close()
                        h4_drop = await recv_until_type(c4, "hello")
                        assert h4_drop["driver"] is False and h4_drop["has_driver"] is False
                        assert h4_drop["driver_epoch"] == 5 and h4_drop["demoted"] is False
                        assert br._driver_epoch == 5
                    finally:
                        await c4.close()
                finally:
                    await c2.close()
                    await c3.close()
            finally:
                await c1.close()
        finally:
            srv.close()
            await srv.wait_closed()
            br.detach(loop)
            a.close()
            b.close()
            for peer in reopen_peers:
                peer.close()

    asyncio.run(body())


def test_r37_bridge_resolve_ack_preserves_inflight_when_last_uart_none_and_sim_server_first_sync():
    """NEON-R36-1: Bridge._resolve_ack(valid=False) must only quarantine prior in-flight seqs on a
    genuine valid -> invalid reboot edge (last_uart is not None), NEVER wiping freshly sent Sync or
    post-reboot Command frames when last_uart is already None and an in-flight ack_flags==0 telemetry
    frame arrives during the RTT."""
    from websockets.asyncio.client import connect

    from dog1_pi.link import Mode
    from sim.sim_server import SimServer

    def alloc_cmd(br: Bridge, client_seq: int | None) -> int:
        (
            u_seq, br.seq, br._cmd_overflow_seq, br._cmd_overflow_at, br._presync_cmd_seq,
        ) = br._alloc_seq(
            br.seq, br._cmd_inflight, br._cmd_sent_at, br._stale_cmd_acks,
            br._last_uart_cmd_ack, br._cmd_overflow_seq, br._cmd_overflow_at,
            br._presync_cmd_seq, client_seq,
        )
        return u_seq

    def alloc_sync(br: Bridge, client_seq: int | None) -> int:
        (
            u_seq, br.sync_seq, br._sync_overflow_seq, br._sync_overflow_at, br._presync_sync_seq,
        ) = br._alloc_seq(
            br.sync_seq, br._sync_inflight, br._sync_sent_at, br._stale_sync_acks,
            br._last_uart_sync_ack, br._sync_overflow_seq, br._sync_overflow_at,
            br._presync_sync_seq, client_seq,
        )
        return u_seq

    # (1) Unit Case B: fresh boot (valid_sync=False, last_uart_sync=None) -> Sync(seq=1) sent ->
    #     in-flight 50 Hz telemetry with valid_sync=False arrives during RTT -> Teensy echoes u_sync=1.
    now_box = [100.0]
    br_boot = Bridge(None, None, {}, clock=lambda: now_box[0])
    br_boot._process_telemetry_acks(False, 0, False, 0)
    assert br_boot._ack_synced is True and br_boot._last_uart_sync_ack is None
    u_cmd0 = alloc_cmd(br_boot, 1)
    br_boot._process_telemetry_acks(True, u_cmd0, False, 0)
    assert br_boot._cmd_acked == 1 and br_boot._last_uart_sync_ack is None
    u_sync1 = alloc_sync(br_boot, 1)
    assert u_sync1 == 1
    # In-flight telemetry before Teensy echoes Sync(1) carries valid_sync=False: MUST NOT wipe u_sync1!
    now_box[0] += 0.02
    br_boot._process_telemetry_acks(True, u_cmd0, False, 0)
    assert list(br_boot._sync_inflight) == [(u_sync1, 1)]
    assert u_sync1 not in br_boot._stale_sync_acks
    # Teensy echoes Sync(1) -> resolves immediately!
    now_box[0] += 0.02
    br_boot._process_telemetry_acks(True, u_cmd0, True, u_sync1)
    assert br_boot._sync_acked == 1, f"NEON-R36-1 Case B: dropped first Sync ack: {br_boot._sync_acked}"
    assert br_boot._last_uart_sync_ack == u_sync1

    # (2) Unit Case A: genuine Teensy reboot (valid_cmd: True -> False) quarantines pre-reboot
    #     in-flight commands, AND the first post-reboot Command(seq=1) survives a trailing
    #     valid_cmd=False boot telemetry frame and resolves ack=1 on Teensy's first echo.
    now_box = [200.0]
    br_reb = Bridge(None, None, {}, clock=lambda: now_box[0])
    br_reb._process_telemetry_acks(True, 5, False, 0)
    assert br_reb._last_uart_cmd_ack == 5
    u_pre = alloc_cmd(br_reb, 50)
    assert u_pre not in (0, 5)
    # Genuine reboot edge (last_uart=5 -> valid=False): MUST quarantine both 5 and u_pre!
    now_box[0] += 0.02
    br_reb._process_telemetry_acks(False, 0, False, 0)
    assert br_reb._last_uart_cmd_ack is None and br_reb._cmd_acked is None
    assert 5 in br_reb._stale_cmd_acks and u_pre in br_reb._stale_cmd_acks
    assert list(br_reb._cmd_inflight) == []
    # Post-reboot Command(seq=1) sent while last_uart is None: trailing valid=False MUST NOT wipe it!
    u_post = alloc_cmd(br_reb, 1)
    assert u_post not in (0, 5, u_pre)
    now_box[0] += 0.02
    br_reb._process_telemetry_acks(False, 0, False, 0)
    assert list(br_reb._cmd_inflight) == [(u_post, 1)]
    assert u_post not in br_reb._stale_cmd_acks
    # Pre-reboot frame echo stays quarantined, then post-reboot u_post resolves ack=1!
    now_box[0] += 0.02
    br_reb._process_telemetry_acks(True, u_pre, False, 0)
    assert br_reb._cmd_acked is None
    now_box[0] += 0.02
    br_reb._process_telemetry_acks(True, u_post, False, 0)
    assert br_reb._cmd_acked == 1, f"NEON-R36-1 Case A: dropped post-reboot Command ack: {br_reb._cmd_acked}"

    # (3) Live SimServer WebSocket probe reproducing Neon's exact in-flight 50 Hz telemetry race:
    #     first {"type": "sync", "seq": 1} with a buffered ack_flags==0 telemetry frame arriving
    #     during the RTT MUST resolve sync_ack == 1 on SimRobot's first echo (never quarantined!).
    async def run_live_sim_sync() -> None:
        srv = SimServer(host="127.0.0.1", port=0, fps=0)
        port = await srv.start()
        try:
            assert srv.bridge is not None and srv._socks is not None
            _, sim_sock = srv._socks
            url = f"ws://127.0.0.1:{port}/control"
            async with connect(url) as ws:
                hello = json.loads(await asyncio.wait_for(ws.recv(), 2.0))
                assert hello["type"] == "hello" and hello["driver"] is True

                # Wait for initial boot telemetry to seed Bridge._ack_synced with valid_sync=False.
                t0 = json.loads(await asyncio.wait_for(ws.recv(), 2.0))
                assert t0["type"] == "telemetry" and t0["sync_ack"] is None
                assert srv.bridge._ack_synced is True and srv.bridge._last_uart_sync_ack is None

                # Send Sync(seq=1) and inject an in-flight ack_flags==0 telemetry frame right after
                # Bridge._flush() queues Sync(seq=1) into _sync_inflight (reproducing the exact UART
                # RTT race where a 50 Hz ack_flags==0 frame arrives before SimRobot echoes Sync(1)).
                injected = False
                orig_flush = srv.bridge._flush

                def flush_then_inject_inflight_tel() -> None:
                    nonlocal injected
                    orig_flush()
                    if not injected and srv.bridge._sync_inflight:
                        injected = True
                        sim_sock.send(
                            Telemetry(seq=250, mode=Mode.IDLE, ack_flags=0, cmd_ack=0, sync_ack=0).encode()
                        )

                srv.bridge._flush = flush_then_inject_inflight_tel
                try:
                    await ws.send(json.dumps({"type": "sync", "seq": 1}))
                    deadline = time.monotonic() + 2.0
                    seen_sync_acks: list[int | None] = []
                    while time.monotonic() < deadline:
                        msg = json.loads(await asyncio.wait_for(ws.recv(), 2.0))
                        if msg.get("type") != "telemetry":
                            continue
                        seen_sync_acks.append(msg["sync_ack"])
                        if msg["sync_ack"] == 1:
                            break
                finally:
                    srv.bridge._flush = orig_flush
                assert injected, "NEON-R36-1 live SimServer: Sync(seq=1) never entered _sync_inflight"
                assert 1 in seen_sync_acks, (
                    f"NEON-R36-1 live SimServer: first Sync(seq=1) dropped! "
                    f"stale={list(srv.bridge._stale_sync_acks)} last_uart={srv.bridge._last_uart_sync_ack} "
                    f"seen={seen_sync_acks}"
                )
                assert 1 not in srv.bridge._stale_sync_acks
        finally:
            await srv.stop()

    asyncio.run(run_live_sim_sync())


def test_r38_bridge_id_unique_per_instance_and_stamped_on_hello_and_telemetry():
    """OPUS-R37-1: every Bridge instance (Pi bridge and SimServer) generates a distinct non-empty
    bridge_id and stamps it consistently on both hello and telemetry messages so clients can
    distinguish post-restart driver_epoch=1 frames from stale pre-restart epochs."""
    import socket
    from websockets.asyncio.client import connect

    from dog1_pi.link import Mode
    from sim.sim_server import SimServer

    br1 = Bridge(None, None, {})
    br2 = Bridge(None, None, {})
    assert isinstance(br1._bridge_id, str) and len(br1._bridge_id) == 16
    assert isinstance(br2._bridge_id, str) and len(br2._bridge_id) == 16
    assert br1._bridge_id != br2._bridge_id
    h1 = json.loads(br1._hello(True, True))
    h2 = json.loads(br2._hello(True, True))
    assert h1["bridge_id"] == br1._bridge_id
    assert h2["bridge_id"] == br2._bridge_id
    assert h1["bridge_id"] != h2["bridge_id"]

    # Live Pi Bridge over socketpair: hello and telemetry share exact bridge_id across seat changes,
    # and a restarted Bridge emits a different bridge_id at driver_epoch=1.
    async def run_restart() -> None:
        ids: list[str] = []
        for _ in range(2):
            a, b = socket.socketpair()
            for s in (a, b):
                s.setblocking(False)
            loop = asyncio.get_running_loop()
            br = Bridge(LatestFrame(loop), a.fileno(), {"robot": "dog1", "source": "pi"}, owns_fd=False)
            srv = await start_server(br, "127.0.0.1", 0)
            port = srv.sockets[0].getsockname()[1]
            try:
                async with connect(f"ws://127.0.0.1:{port}/control") as ws:
                    hello = json.loads(await asyncio.wait_for(ws.recv(), 2.0))
                    assert hello["type"] == "hello"
                    assert hello["driver_epoch"] == 1
                    assert hello["bridge_id"] == br._bridge_id
                    b.send(Telemetry(seq=1, mode=Mode.IDLE, ack_flags=0, cmd_ack=0, sync_ack=0).encode())
                    tel = json.loads(await asyncio.wait_for(ws.recv(), 2.0))
                    assert tel["type"] == "telemetry"
                    assert tel["driver_epoch"] == 1
                    assert tel["bridge_id"] == br._bridge_id
                    ids.append(hello["bridge_id"])
            finally:
                srv.close()
                await srv.wait_closed()
                br.detach(loop)
                a.close()
                b.close()
        assert len(ids) == 2 and ids[0] != ids[1]

        # SimServer uses the same Bridge schema and stamps matching bridge_id on hello + telemetry.
        sim = SimServer(host="127.0.0.1", port=0, fps=0)
        port = await sim.start()
        try:
            async with connect(f"ws://127.0.0.1:{port}/control") as ws:
                hello = json.loads(await asyncio.wait_for(ws.recv(), 2.0))
                tel = json.loads(await asyncio.wait_for(ws.recv(), 2.0))
                assert hello["type"] == "hello" and tel["type"] == "telemetry"
                assert isinstance(hello["bridge_id"], str) and len(hello["bridge_id"]) == 16
                assert tel["bridge_id"] == hello["bridge_id"]
                assert hello["bridge_id"] not in ids
        finally:
            await sim.stop()

    asyncio.run(run_restart())


def test_r40_demoted_stop_with_idle_tx_never_advances_new_driver_ack():
    """OPUS-R39-2(a) / NEON-R28-4: with TX idle (never blocking _flush so _write's collapse
    branch is bypassed and server.py:1061 is reached), a demoted old driver's grace-period stop
    (seq=99) reaches Teensy and is acked on UART, yet MUST NOT advance the new driver's ack at
    driver_epoch=2 (neither after c2's seq=1 was acked nor before c2's first ack)."""
    import socket
    from websockets.asyncio.client import connect

    from dog1_pi.link import ACK_CMD_VALID

    def drain(fd: int) -> bytes:
        chunks: list[bytes] = []
        while True:
            try:
                data = os.read(fd, 4096)
            except BlockingIOError:
                break
            if not data:
                break
            chunks.append(data)
        return b"".join(chunks)

    async def body() -> None:
        loop = asyncio.get_running_loop()

        # (1) Post-ack case: c2 takes over with stop(seq=1) -> Teensy acks c2 (ack=1, driver_epoch=2) ->
        #     TX is completely idle -> demoted c1 sends grace stop(seq=99) -> Teensy acks c1's frame ->
        #     c2 telemetry MUST still report ack=1, driver_epoch=2 (NEVER ack=99).
        a, b = socket.socketpair()
        for s in (a, b):
            s.setblocking(False)
        br = Bridge(LatestFrame(loop), os.dup(a.fileno()), {"robot": "dog1", "source": "sock"})
        a.close()
        srv = await start_server(br, "127.0.0.1", 0)
        port = srv.sockets[0].getsockname()[1]
        url = f"ws://127.0.0.1:{port}/control"
        try:
            async with connect(url) as c1, connect(url) as c2:
                h1 = json.loads(await asyncio.wait_for(c1.recv(), 2.0))
                h2 = json.loads(await asyncio.wait_for(c2.recv(), 2.0))
                assert h1["driver"] is True and h1["driver_epoch"] == 1
                assert h2["driver"] is False and h2["driver_epoch"] == 1

                # Initial telemetry sync.
                b.send(Telemetry(0, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12, 0, 0, 0).encode())
                await asyncio.wait_for(c1.recv(), 2.0)
                await asyncio.wait_for(c2.recv(), 2.0)

                # c2 takes over with stop(seq=1) while _flush is LIVE (TX idle).
                await c2.send(json.dumps({"type": "command", "seq": 1, "enable": False}))
                h1_dem = json.loads(await asyncio.wait_for(c1.recv(), 2.0))
                h2_drv = json.loads(await asyncio.wait_for(c2.recv(), 2.0))
                assert h1_dem["type"] == "hello" and h1_dem["driver"] is False and h1_dem["driver_epoch"] == 2
                assert h2_drv["type"] == "hello" and h2_drv["driver"] is True and h2_drv["driver_epoch"] == 2
                await asyncio.sleep(0.03)
                pkts_c2 = [Command.decode(p) for p in SlipDecoder().feed(drain(b.fileno()))]
                pkts_c2 = [p for p in pkts_c2 if p is not None]
                assert len(pkts_c2) == 1 and pkts_c2[0].flags == 0
                assert len(br.tx) == 0 and len(br.tx_buf) == 0, "expected TX completely idle before demoted stop"

                # Teensy acks c2's stop(seq=1).
                b.send(Telemetry(1, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12, ACK_CMD_VALID, pkts_c2[0].seq, 0).encode())
                t_c2_1 = json.loads(await asyncio.wait_for(c2.recv(), 2.0))
                t_c1_1 = json.loads(await asyncio.wait_for(c1.recv(), 2.0))
                assert t_c2_1["ack"] == 1 and t_c2_1["driver_epoch"] == 2
                assert t_c1_1["ack"] == 1 and t_c1_1["driver_epoch"] == 2

                # Now demoted c1 sends in-flight grace stop(seq=99) with TX idle -> reaches server.py:1061 directly!
                await c1.send(json.dumps({"type": "command", "seq": 99, "enable": False}))
                h1_grace = json.loads(await asyncio.wait_for(c1.recv(), 2.0))
                assert h1_grace["type"] == "hello" and h1_grace["driver"] is False and h1_grace["demoted"] is True
                await asyncio.sleep(0.03)
                pkts_c1 = [Command.decode(p) for p in SlipDecoder().feed(drain(b.fileno()))]
                pkts_c1 = [p for p in pkts_c1 if p is not None]
                assert len(pkts_c1) == 1 and pkts_c1[0].flags == 0
                assert pkts_c1[0].seq != pkts_c2[0].seq

                # Teensy acks c1's demoted UART stop frame: c2 MUST NOT receive ack=99!
                b.send(Telemetry(2, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12, ACK_CMD_VALID, pkts_c1[0].seq, 0).encode())
                t_c2_2 = json.loads(await asyncio.wait_for(c2.recv(), 2.0))
                t_c1_2 = json.loads(await asyncio.wait_for(c1.recv(), 2.0))
                assert t_c2_2["driver_epoch"] == 2
                assert t_c2_2["ack"] == 1, (
                    f"OPUS-R39-2(a) / NEON-R28-4: demoted c1 stop(seq=99) leaked into c2 telemetry: {t_c2_2}"
                )
                assert t_c1_2["ack"] == 1 and t_c1_2["driver_epoch"] == 2
        finally:
            srv.close()
            await srv.wait_closed()
            br.detach(loop)
            b.close()

        # (2) Pre-ack viewer-takeover case (exact real-app viewer Disarm): c2 takes over with an
        #     unsequenced stop (no seq field), TX is idle, demoted c1 sends grace stop(seq=99),
        #     Teensy acks c1's frame -> c2 telemetry MUST keep ack=None at driver_epoch=2 (NEVER ack=99)!
        a2, b2 = socket.socketpair()
        for s in (a2, b2):
            s.setblocking(False)
        br2 = Bridge(LatestFrame(loop), os.dup(a2.fileno()), {"robot": "dog1", "source": "sock"})
        a2.close()
        srv2 = await start_server(br2, "127.0.0.1", 0)
        port2 = srv2.sockets[0].getsockname()[1]
        url2 = f"ws://127.0.0.1:{port2}/control"
        try:
            async with connect(url2) as c1, connect(url2) as c2:
                assert json.loads(await asyncio.wait_for(c1.recv(), 2.0))["driver"] is True
                assert json.loads(await asyncio.wait_for(c2.recv(), 2.0))["driver"] is False

                b2.send(Telemetry(0, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12, 0, 0, 0).encode())
                await asyncio.wait_for(c1.recv(), 2.0)
                await asyncio.wait_for(c2.recv(), 2.0)

                await c2.send(json.dumps({"type": "command", "enable": False}))
                assert json.loads(await asyncio.wait_for(c1.recv(), 2.0))["driver"] is False
                assert json.loads(await asyncio.wait_for(c2.recv(), 2.0))["driver"] is True
                await asyncio.sleep(0.03)
                pkts_c2 = [p for p in (Command.decode(p) for p in SlipDecoder().feed(drain(b2.fileno()))) if p is not None]
                assert len(pkts_c2) == 1
                assert len(br2.tx) == 0 and len(br2.tx_buf) == 0

                await c1.send(json.dumps({"type": "command", "seq": 99, "enable": False}))
                assert json.loads(await asyncio.wait_for(c1.recv(), 2.0))["demoted"] is True
                await asyncio.sleep(0.03)
                pkts_c1 = [p for p in (Command.decode(p) for p in SlipDecoder().feed(drain(b2.fileno()))) if p is not None]
                assert len(pkts_c1) == 1 and pkts_c1[0].seq != pkts_c2[0].seq

                b2.send(Telemetry(1, 0, 0, 0, 0, 0x20, 0, 0, 800, (0,) * 12, ACK_CMD_VALID, pkts_c1[0].seq, 0).encode())
                t_c2 = json.loads(await asyncio.wait_for(c2.recv(), 2.0))
                assert t_c2["driver_epoch"] == 2
                assert t_c2["ack"] is None, f"OPUS-R39-2(a): demoted seq=99 fabricated pre-ack telemetry: {t_c2}"
        finally:
            srv2.close()
            await srv2.wait_closed()
            br2.detach(loop)
            b2.close()

    asyncio.run(body())


def test_r52_origin_strict_rfc6454_slip_dangling_esc_and_single_chunk_pause_writing():
    """Council R52 (NEON-R51-2 / NEON-R51-3 / NEON-R51-4a / OPUS-R51-1):
    (1) Bridge.check_token() strictly enforces canonical RFC 6454 `scheme "://" host [ ":" port ]`
        for loopback origins: rejects password-only userinfo, empty userinfo/query/fragment/port,
        leading/trailing whitespace, non-canonical case, and malformed ports/IPv6 while allowing
        valid http/https loopback origins with or without a port.
    (2) Python SlipDecoder rejects frames ending with a dangling ESC immediately before END
        ([END, <valid payload+CRC>, ESC, END]) and frames exceeding MAX_PACKET, then recovers
        cleanly on the next valid frame.
    (3) _NonBlockingServerConnection.pause_writing() immediately schedules transport abort even
        when high-water is crossed on the final (single) chunk of send_data()."""
    from http import HTTPStatus
    import types
    from websockets.datastructures import Headers
    from websockets.server import ServerProtocol

    from dog1_pi.link import END, ESC, FLAG_ENABLE, MAX_PACKET
    from dog1_pi.server import _NonBlockingServerConnection

    # --- (1) Strict RFC 6454 Origin validation in Bridge.check_token ---
    bridge = Bridge(None, None, {})
    conn = types.SimpleNamespace(respond=lambda status, body: (status, body))
    origin_cases = [
        ("http://127.0.0.1", True),
        ("https://127.0.0.1", True),
        ("http://127.0.0.1:8080", True),
        ("https://127.0.0.1:8443", True),
        ("http://localhost", True),
        ("https://localhost:8443", True),
        ("http://[::1]", True),
        ("https://[::1]", True),
        ("http://[::1]:8080", True),
        ("http://:pass@127.0.0.1:8080", False),
        ("http://@127.0.0.1:8080", False),
        ("http://:@127.0.0.1:8080", False),
        ("http://user@127.0.0.1:8080", False),
        ("http://user:pass@127.0.0.1:8080", False),
        ("http://127.0.0.1:8080?", False),
        ("http://127.0.0.1:8080?q=1", False),
        ("http://127.0.0.1:8080#", False),
        ("http://127.0.0.1:8080#frag", False),
        ("http://127.0.0.1:8080/", False),
        ("http://127.0.0.1:8080/path", False),
        ("http://127.0.0.1:", False),
        ("http://127.0.0.1:0080", False),
        ("http://127.0.0.1:99999", False),
        (" http://127.0.0.1:8080", False),
        ("http://127.0.0.1:8080 ", False),
        ("\thttp://127.0.0.1:8080", False),
        ("http://127.0.0.1:8080\n", False),
        ("HTTP://127.0.0.1:8080", False),
        ("http://LOCALHOST:8080", False),
        ("ws://127.0.0.1:8080", False),
        ("http://[::1", False),
        ("http://[::1]:badport", False),
        ("", False),
        ("null", False),
    ]
    for origin, allowed in origin_cases:
        headers = {"Origin": origin} if "\n" in origin else Headers([("Origin", origin)])
        req = types.SimpleNamespace(headers=headers, path="/control")
        resp = bridge.check_token(conn, req)
        if allowed:
            assert resp is None, f"valid RFC 6454 loopback origin rejected: {origin!r} -> {resp}"
        else:
            assert resp is not None and resp[0] == HTTPStatus.FORBIDDEN, (
                f"non-RFC-6454 / non-loopback origin allowed: {origin!r} -> {resp}"
            )

    # --- (2) Python SlipDecoder dangling-ESC before END + MAX_PACKET cap ---
    cmd_en = Command(7, FLAG_ENABLE, GaitMode.TROT, 120, -40, 200)
    cmd_stop = Command(8, 0)
    encoded_en = cmd_en.encode()
    assert encoded_en[0] == END and encoded_en[-1] == END
    dangling = encoded_en[:-1] + bytes((ESC, END))
    assert SlipDecoder().feed(dangling) == [], "NEON-R51-2: SlipDecoder accepted frame with dangling ESC before END"
    assert SlipDecoder().feed(bytes((END, 0x01, ESC, END))) == []

    # Clean recovery immediately after a dangling-ESC frame.
    dec = SlipDecoder()
    recovered = dec.feed(dangling + cmd_stop.encode())
    assert len(recovered) == 1
    assert Command.decode(recovered[0]) == cmd_stop

    # Exact MAX_PACKET accepted; MAX_PACKET + 1 rejected with clean recovery.
    max_frame = bytes((END,)) + b"\x07" * MAX_PACKET + bytes((END,))
    over_frame = bytes((END,)) + b"\x07" * (MAX_PACKET + 1) + bytes((END,))
    assert SlipDecoder().feed(max_frame) == [b"\x07" * MAX_PACKET]
    dec_over = SlipDecoder()
    assert dec_over.feed(over_frame) == []
    rec_over = dec_over.feed(cmd_stop.encode())
    assert len(rec_over) == 1 and Command.decode(rec_over[0]) == cmd_stop

    # --- (3) Single-chunk pause_writing() immediate abort (NEON-R51-4a / S-PI-1) ---
    async def check_single_chunk_pause():
        events: list[str] = []
        ws_conn = _NonBlockingServerConnection(ServerProtocol(), types.SimpleNamespace())

        class FakeTransport:
            def is_closing(self) -> bool:
                return False

            def write(self, data: bytes) -> None:
                events.append(f"write:{len(data)}")
                ws_conn.pause_writing()

            def pause_reading(self) -> None:
                events.append("pause_reading")

            def abort(self) -> None:
                events.append("abort")

        ws_conn.transport = FakeTransport()
        ws_conn.protocol.data_to_send = lambda: [b"final-chunk"]
        ws_conn.send_data()
        assert ws_conn.paused is True
        assert ws_conn._aborting is True, "NEON-R51-4a: single-chunk pause_writing() failed to trigger _abort_stalled()"
        assert events == ["write:11", "pause_reading"], events
        await asyncio.sleep(0)
        assert events == ["write:11", "pause_reading", "abort"], events

    asyncio.run(check_single_chunk_pause())


def test_r53_origin_port_zero_command_gait_bounds_and_video_backpressure():
    """Council R53 (NEON-R52-3, NEON-R52-4, NEON-R52-I1):
    (1) _is_loopback_origin() / Bridge.check_token() rejects port 0 (valid ports 1..65535).
    (2) Command.decode() returns None (never ValueError) on valid-CRC packets with out-of-range
        gait bytes (3, 4, 255) while decoding valid gait modes 0..2 (PI-LNK-3).
    (3) Bridge._video() drops frames while transport.get_write_buffer_size() > 0 without tripping
        pause_writing(), resumes once drained (PI-SRV-10), and dynamically raises the write-buffer
        high-water mark to len(frame) + VIDEO_WRITE_HEADROOM for JPEGs > 192 KiB / > 256 KiB
        (PI-SRV-21)."""
    from http import HTTPStatus
    import struct
    import types
    from websockets.datastructures import Headers
    from websockets.exceptions import ConnectionClosedOK
    from websockets.protocol import State
    from websockets.server import ServerProtocol

    from dog1_pi.link import TYPE_COMMAND, crc16
    from dog1_pi.server import (
        VIDEO_WRITE_BUFFER_MIN,
        VIDEO_WRITE_HEADROOM,
        _NonBlockingServerConnection,
    )

    # --- (1) Loopback Origin port bounds: reject port 0, accept 1..65535 ---
    bridge = Bridge(None, None, {})
    conn = types.SimpleNamespace(respond=lambda status, body: (status, body))
    for origin, allowed in (
        ("http://127.0.0.1:0", False),
        ("https://127.0.0.1:0", False),
        ("http://[::1]:0", False),
        ("https://[::1]:0", False),
        ("http://localhost:0", False),
        ("http://127.0.0.1:65536", False),
        ("http://127.0.0.1:1", True),
        ("http://[::1]:1", True),
        ("http://127.0.0.1:65535", True),
        ("http://[::1]:65535", True),
    ):
        req = types.SimpleNamespace(headers=Headers([("Origin", origin)]), path="/control")
        resp = bridge.check_token(conn, req)
        if allowed:
            assert resp is None, f"valid loopback port rejected: {origin!r} -> {resp}"
        else:
            assert resp is not None and resp[0] == HTTPStatus.FORBIDDEN, (
                f"invalid port origin allowed: {origin!r} -> {resp}"
            )

    # --- (2) Command.decode() gait bounds with valid CRC (PI-LNK-3) ---
    for valid_gait in (GaitMode.STAND, GaitMode.TROT, GaitMode.JOINT):
        raw = struct.pack("<4B3h12h", TYPE_COMMAND, 1, 0, int(valid_gait), 0, 0, 0, *([0] * 12))
        pkt = raw + struct.pack("<H", crc16(raw))
        decoded = Command.decode(pkt)
        assert decoded is not None and decoded.gait is valid_gait
    for bad_gait in (3, 4, 255):
        raw = struct.pack("<4B3h12h", TYPE_COMMAND, 1, 0, bad_gait, 0, 0, 0, *([0] * 12))
        pkt = raw + struct.pack("<H", crc16(raw))
        assert Command.decode(pkt) is None, f"PI-LNK-3: invalid gait {bad_gait} was not rejected as None"

    # --- (3) /video backpressure single-frame drop (PI-SRV-10) & large-JPEG headroom (PI-SRV-21) ---
    async def check_video_backpressure():
        loop = asyncio.get_running_loop()
        frames = LatestFrame(loop)
        br = Bridge(frames, None, {"robot": "dog1"})
        ws = _NonBlockingServerConnection(ServerProtocol(), types.SimpleNamespace())
        ws.protocol.state = State.OPEN
        recv_fut: asyncio.Future[bytes] = loop.create_future()
        ws.recv = lambda: recv_fut  # type: ignore[method-assign]

        class FakeVideoTransport:
            def __init__(self) -> None:
                self.low = 16 * 1024
                self.high = 32 * 1024
                self.buf = bytearray()
                self.write_calls = 0
                self.aborted = False

            def is_closing(self) -> bool:
                return self.aborted

            def can_write_eof(self) -> bool:
                return False

            def get_write_buffer_size(self) -> int:
                return len(self.buf)

            def get_write_buffer_limits(self) -> tuple[int, int]:
                return (self.low, self.high)

            def set_write_buffer_limits(self, high: int | None = None, low: int | None = None) -> None:
                if high is not None:
                    self.high = high
                if low is not None:
                    self.low = low

            def write(self, data: bytes) -> None:
                self.write_calls += 1
                self.buf.extend(data)
                if len(self.buf) > self.high:
                    ws.pause_writing()

            def pause_reading(self) -> None:
                pass

            def abort(self) -> None:
                self.aborted = True

        transport = FakeVideoTransport()
        ws.transport = transport

        async def pump() -> None:
            for _ in range(8):
                await asyncio.sleep(0)

        task = asyncio.create_task(br._video(ws))
        await pump()
        assert transport.get_write_buffer_limits()[1] == VIDEO_WRITE_BUFFER_MIN

        # (a) PI-SRV-10: drop intermediate frames while transport write buffer is non-empty,
        #     then resume cleanly once drained.
        frame_40k = b"\xff\xd8" + b"\x11" * (40 * 1024 - 4) + b"\xff\xd9"
        frames.publish(frame_40k)
        await pump()
        assert transport.write_calls == 1
        buf_after_first = transport.get_write_buffer_size()
        assert buf_after_first >= len(frame_40k)
        assert ws.paused is False and transport.aborted is False and not task.done()

        for i in range(5):
            frames.publish(b"\xff\xd8" + bytes([0x20 + i]) * (40 * 1024 - 4) + b"\xff\xd9")
            await pump()
        assert transport.write_calls == 1, "PI-SRV-10: _video wrote while write buffer was non-empty"
        assert transport.get_write_buffer_size() == buf_after_first
        assert ws.paused is False and transport.aborted is False and not task.done()

        # Drain and verify streaming resumes cleanly on the next published frame.
        transport.buf.clear()
        frame_resume = b"\xff\xd8" + b"\x33" * (10 * 1024 - 4) + b"\xff\xd9"
        frames.publish(frame_resume)
        await pump()
        assert transport.write_calls == 2
        assert transport.get_write_buffer_size() >= len(frame_resume)
        assert ws.paused is False and transport.aborted is False

        # (b) PI-SRV-21: JPEGs > 192 KiB (220 KiB) and > 256 KiB (300 KiB) raise high-water mark
        #     to len(frame) + VIDEO_WRITE_HEADROOM without tripping pause_writing().
        for idx, size_kib in ((3, 220), (4, 300)):
            transport.buf.clear()
            big_frame = b"\xff\xd8" + bytes([0x40 + idx]) * (size_kib * 1024 - 4) + b"\xff\xd9"
            frames.publish(big_frame)
            await pump()
            expected_high = len(big_frame) + VIDEO_WRITE_HEADROOM
            assert transport.get_write_buffer_limits()[1] >= expected_high, (
                f"PI-SRV-21: high-water limit {transport.get_write_buffer_limits()[1]} < {expected_high} "
                f"for {size_kib} KiB JPEG"
            )
            assert transport.write_calls == idx
            assert transport.get_write_buffer_size() >= len(big_frame)
            assert ws.paused is False and transport.aborted is False and not task.done()

        recv_fut.set_exception(ConnectionClosedOK(None, None))
        await asyncio.wait_for(task, 2.0)

    asyncio.run(check_video_backpressure())


def test_r54_pi_seq_validation_max_size_unknown_path_token_encoding_and_to_mrad():
    """Council R54 (OPUS-R53-7 P2b/SV10, I-1 SV12, I-2 SV13, I-3 P3b, I-6 LP5, I-13):
    Pin protocol seq integer & _MAX_SAFE_SEQ bounds, WebSocket 64 KiB max_size (1009),
    unknown path rejection (pre-upgrade HTTP 404 + handler 1008 fallback), malformed path &
    lone-surrogate token handling (403 without 500/UnicodeEncodeError), and to_mrad overflow clamp."""
    import types
    from http import HTTPStatus
    from websockets.asyncio.client import connect
    from websockets.exceptions import ConnectionClosedError, InvalidStatus
    from dog1_pi.link import MRAD_MAX, MRAD_MIN, NO_READING_MRAD, to_mrad
    from dog1_pi.protocol import _MAX_SAFE_SEQ, command_from_json, command_seq_from_json, sync_seq_from_json

    # (1) I-6 (LP5): to_mrad positive/negative early clamp avoids OverflowError on 1e306.
    assert to_mrad(1e306) == MRAD_MAX
    assert to_mrad(-1e306) == MRAD_MIN
    assert to_mrad(32.767) == MRAD_MAX
    assert to_mrad(-32.767) == MRAD_MIN
    assert to_mrad(None) == NO_READING_MRAD
    assert to_mrad(float("nan")) == NO_READING_MRAD
    assert to_mrad(float("inf")) == NO_READING_MRAD
    assert to_mrad(float("-inf")) == NO_READING_MRAD

    # (2) P2b & I-3 (P3b): seq integer validation and exact _MAX_SAFE_SEQ boundary.
    assert command_seq_from_json({"type": "command", "seq": 1}) == 1
    assert command_seq_from_json({"type": "command", "seq": _MAX_SAFE_SEQ}) == _MAX_SAFE_SEQ
    assert sync_seq_from_json({"type": "sync", "seq": _MAX_SAFE_SEQ}) == _MAX_SAFE_SEQ
    assert command_from_json({"type": "command", "seq": _MAX_SAFE_SEQ}, 1).seq == 1
    for bad_seq in (1.5, float("nan"), float("inf"), "1", True, False, 0, -1, _MAX_SAFE_SEQ + 1):
        with pytest.raises(ValueError):
            command_seq_from_json({"type": "command", "seq": bad_seq})
        with pytest.raises(ValueError):
            command_from_json({"type": "command", "seq": bad_seq}, 1)
        with pytest.raises(ValueError):
            sync_seq_from_json({"type": "sync", "seq": bad_seq})

    # (3) I-2 (SV13) & I-13: check_token() handles malformed urlsplit path ("//[") and
    # lone-surrogate token strings cleanly with HTTP 403 (never ValueError/UnicodeEncodeError).
    class FakeConn:
        def respond(self, status, body):
            return (status, body)

    br_tok = Bridge(LatestFrame(None), None, {"robot": "dog1"}, token="s3cret")
    for bad_path in ("//[", "/control?token=\ud800", "/control?token=wrong", "/unknown?token=wrong"):
        resp = br_tok.check_token(FakeConn(), types.SimpleNamespace(path=bad_path, headers={}))
        assert resp is not None and resp[0] == HTTPStatus.FORBIDDEN, (bad_path, resp)
    assert br_tok.check_token(FakeConn(), types.SimpleNamespace(path="/control?token=s3cret", headers={})) is None
    resp_404 = br_tok.check_token(FakeConn(), types.SimpleNamespace(path="/unknown?token=s3cret", headers={}))
    assert resp_404 is not None and resp_404[0] == HTTPStatus.NOT_FOUND

    # (4) Live WebSocket server checks for P2b, SV10 (64 KiB -> 1009), I-1 (pre-upgrade 404 + SV12 1008).
    async def body():
        loop = asyncio.get_running_loop()
        master, slave = os.openpty()
        tty.setraw(slave)
        os.set_blocking(master, False)
        fd = open_serial(os.ttyname(slave), P.LINK_BAUD)
        bridge = Bridge(LatestFrame(loop), fd, {"robot": "dog1", "source": "synthetic", "video": False})
        server = await start_server(bridge, "127.0.0.1", 0)
        port = server.sockets[0].getsockname()[1]

        def drain_master():
            try:
                return os.read(master, 65536)
            except BlockingIOError:
                return b""

        try:
            # I-1: unknown path rejected with HTTP 404 BEFORE WebSocket upgrade.
            with pytest.raises(InvalidStatus) as exc_404:
                async with connect(f"ws://127.0.0.1:{port}/unknown"):
                    pass
            assert exc_404.value.response.status_code == 404

            # I-1 (SV12): direct handler() fallback closes unknown path with 1008.
            closed_args = []

            class FakeWS:
                request = types.SimpleNamespace(path="/unknown?x=1")

                async def close(self, code=1000, reason=""):
                    closed_args.append((code, reason))

            await bridge.handler(FakeWS())
            assert closed_args == [(1008, "unknown path")]

            # P2b live: bad seq types (float, NaN, string) rejected with 0 serial bytes written.
            async with connect(f"ws://127.0.0.1:{port}/control") as ws:
                await ws.recv()  # hello
                for payload in (
                    '{"type":"command","seq":1.5,"enable":false}',
                    '{"type":"command","seq":NaN,"enable":false}',
                    '{"type":"command","seq":"1","enable":false}',
                    '{"type":"sync","seq":1.5}',
                    '{"type":"sync","seq":NaN}',
                    '{"type":"sync","seq":"1"}',
                ):
                    await ws.send(payload)
                await asyncio.sleep(0.1)
                assert drain_master() == b"", "P2b: malformed seq wrote bytes to serial"
                assert bridge.stats["rejected"] == 6

                # Boundary valid message at exactly MAX_MESSAGE_BYTES stays connected.
                prefix = '{"type":"command","seq":1,"enable":false,"gait":"stand"'
                pad = " " * (config.MAX_MESSAGE_BYTES - len(prefix) - 1)
                exact_msg = prefix + pad + "}"
                assert len(exact_msg.encode()) == config.MAX_MESSAGE_BYTES
                await ws.send(exact_msg)
                await asyncio.sleep(0.05)
                assert len(drain_master()) > 0

            # SV10: message of MAX_MESSAGE_BYTES + 1 closes with WS 1009 (Message Too Big) and writes 0 serial bytes.
            async with connect(f"ws://127.0.0.1:{port}/control", max_size=None) as ws_big:
                await ws_big.recv()  # hello
                oversize = '{"type":"command","enable":false}' + (" " * (config.MAX_MESSAGE_BYTES + 1 - 33))
                assert len(oversize.encode()) == config.MAX_MESSAGE_BYTES + 1
                await ws_big.send(oversize)
                with pytest.raises(ConnectionClosedError) as exc_1009:
                    await asyncio.wait_for(ws_big.recv(), 2.0)
                assert exc_1009.value.rcvd is not None and exc_1009.value.rcvd.code == 1009
            assert drain_master() == b""
        finally:
            server.close()
            await server.wait_closed()
            bridge.detach(loop)
            os.close(master)
            os.close(slave)

    asyncio.run(body())


def test_r54_pi_bridge_startup_hello_video_ready_and_sigterm_graceful_exit():
    """Council R54 (I-16 & I-17): dog1_pi starts its camera before binding the WebSocket server
    (so the very first hello already advertises video=True) and exits cleanly (rc=0) on SIGTERM."""
    import signal
    from websockets.asyncio.client import connect

    port = free_port()
    env = {**os.environ, "PYTHONPATH": str(ROOT / "firmware" / "pi")}
    proc = subprocess.Popen(
        [PY, "-m", "dog1_pi", "--source", "synthetic", "--serial", "none",
         "--host", "127.0.0.1", "--port", str(port), "--fps", "10"],
        cwd=ROOT,
        env=env,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
        text=True,
    )
    try:
        wait_port(port, timeout=15)

        async def check_hello():
            async with connect(f"ws://127.0.0.1:{port}/control") as ws:
                hello = json.loads(await asyncio.wait_for(ws.recv(), 5.0))
                assert hello["type"] == "hello" and hello["video"] is True, hello

        asyncio.run(check_hello())
        proc.send_signal(signal.SIGTERM)
        rc = proc.wait(timeout=5)
        assert rc == 0, f"I-16: SIGTERM exit code {rc}, stderr={proc.stderr.read()!r}"
    finally:
        stop(proc)
