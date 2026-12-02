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
from dog1_pi.server import Bridge, start_server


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
            for f in (fd, master, slave):
                os.close(f)

    asyncio.run(body())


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
