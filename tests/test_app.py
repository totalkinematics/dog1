"""Spec acceptance check 5: the app connects to the simulated dog, dispatches
joint commands, receives telemetry and displays a simulated camera frame.

Two layers: the app's own connection code under Node, and the real app page in
headless Chrome driven over the DevTools protocol.
"""

import asyncio
import glob
import json
from contextlib import contextmanager
import os
import shutil
import socket
import subprocess
import threading
import time
from urllib.parse import urlparse
import urllib.request
from pathlib import Path

import pytest

from cad import parameters as P
from conftest import PY, ROOT, free_port, run, stop, tail, wait_port

NODE = shutil.which("node")


def _chrome() -> str | None:
    cands = [os.environ.get("DOG1_CHROME", ""),
             "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
             "/Applications/Chromium.app/Contents/MacOS/Chromium"]
    cands += [shutil.which(n) or "" for n in ("google-chrome", "chromium", "chromium-browser")]
    cands += sorted(glob.glob(os.path.expanduser("~/Library/Caches/ms-playwright/chromium-*/chrome-mac*/*.app/Contents/MacOS/*")))
    return next((c for c in cands if c and os.access(c, os.X_OK)), None)


CHROME = _chrome()


@pytest.fixture(scope="module")
def sim_url(tmp_path_factory):
    port = free_port()
    log = tmp_path_factory.mktemp("sim") / "sim.log"
    with open(log, "w") as fh:
        proc = subprocess.Popen([PY, "sim/sim_server.py", "--port", str(port), "--fps", "15"],
                                cwd=ROOT, stdout=fh, stderr=subprocess.STDOUT)
    try:
        wait_port(port, proc, 180)
        yield f"ws://127.0.0.1:{port}"
    finally:
        stop(proc)


@pytest.fixture(scope="module")
def app_url():
    if NODE is None:
        pytest.skip("Node 22+ not installed")
    port = free_port()
    proc = subprocess.Popen([NODE, "app/serve.mjs", "--port", str(port)], cwd=ROOT,
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        wait_port(port, proc, 20)
        yield f"http://127.0.0.1:{port}"
    finally:
        stop(proc)


def test_app_limits_current():
    r = run([PY, "app/gen_limits.py", "--check"], timeout=60)
    assert r.returncode == 0, tail(r)
    limits = json.loads((ROOT / "app" / "src" / "limits.json").read_text())
    assert limits["arm_confirm_ms"] == P.COMMAND_TIMEOUT_MS + P.DRIVER_FEEDBACK_TIMEOUT_MS
    assert limits["telemetry_rate_hz"] == P.TELEMETRY_RATE_HZ
    assert limits["telemetry_period_ms"] == 1000 // int(P.TELEMETRY_RATE_HZ)


@pytest.mark.skipif(NODE is None, reason="Node 22+ not installed")
def test_check5_app_code_drives_the_sim(sim_url):
    env = dict(os.environ, DOG1_ROBOT_URL=sim_url)
    r = run([NODE, "--test", "--test-reporter=tap", *sorted((ROOT / "app" / "test").glob("*.test.mjs"))],
            timeout=360, env=env)
    assert r.returncode == 0, tail(r)
    assert "# fail 0" in r.stdout and "# skipped 0" in r.stdout, tail(r)
    assert "# pass 128" in r.stdout, tail(r)


class CDP:
    def __init__(self, ws_url: str):
        from websockets.sync.client import connect

        self._cm = connect(ws_url, max_size=None)
        self.ws = self._cm.__enter__()
        self.n = 0

    def call(self, method: str, **params):
        self.n += 1
        self.ws.send(json.dumps({"id": self.n, "method": method, "params": params}))
        while True:
            m = json.loads(self.ws.recv(timeout=30))
            if m.get("id") == self.n:
                if "error" in m:
                    raise RuntimeError(m["error"])
                return m["result"]

    def eval(self, expr: str):
        r = self.call("Runtime.evaluate", expression=expr, returnByValue=True, awaitPromise=True)
        if "exceptionDetails" in r:
            raise RuntimeError(r["exceptionDetails"])
        return r["result"].get("value")

    def until(self, expr: str, timeout: float, what: str):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            v = self.eval(expr)
            if v:
                return v
            time.sleep(0.1)
        raise AssertionError(f"timed out waiting for {what}: {expr}")

    def close(self):
        self._cm.__exit__(None, None, None)


CANVAS_STD = """(() => {
  const c = document.getElementById('video');
  const d = c.getContext('2d').getImageData(0, 0, c.width, c.height).data;
  let s = 0, s2 = 0, n = 0;
  for (let i = 0; i < d.length; i += 4 * 997) { const v = d[i] + d[i + 1] + d[i + 2]; s += v; s2 += v * v; n++; }
  const m = s / n; return Math.sqrt(Math.max(0, s2 / n - m * m));
})()"""

MOVE_SLIDER = """(() => {
  const g = document.getElementById('gait');
  g.value = 'joint'; g.dispatchEvent(new Event('change'));
  const s = document.getElementById('j1');
  const base = Number(s.value);
  s.value = String(base + 6); s.dispatchEvent(new Event('input'));
  return {base, now: Number(s.value), disabled: document.getElementById('leg-FL').disabled};
})()"""


@contextmanager
def _chrome_page(tmp_path):
    """Headless Chrome on about:blank, driven over the DevTools protocol."""
    profile = tmp_path / "chrome"
    proc = subprocess.Popen([CHROME, "--headless=new", "--remote-debugging-port=0", f"--user-data-dir={profile}",
                             "--remote-allow-origins=*", "--no-first-run", "--no-default-browser-check",
                             "--disable-extensions", "about:blank"],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    cdp = None
    try:
        port_file = Path(profile) / "DevToolsActivePort"
        end = time.monotonic() + 30
        while not (port_file.exists() and port_file.read_text().strip()):
            assert time.monotonic() < end and proc.poll() is None, "Chrome did not start"
            time.sleep(0.1)
        port = int(port_file.read_text().split()[0])
        targets = json.loads(urllib.request.urlopen(f"http://127.0.0.1:{port}/json/list", timeout=10).read())
        page = next(t for t in targets if t["type"] == "page")
        cdp = CDP(page["webSocketDebuggerUrl"])
        yield cdp
    finally:
        if cdp is not None:
            cdp.close()
        stop(proc)


@pytest.mark.skipif(CHROME is None, reason="no Chrome or Chromium found (set DOG1_CHROME)")
def test_check5_app_page_in_headless_chrome(sim_url, app_url, tmp_path):
    with _chrome_page(tmp_path) as cdp:
        cdp.call("Page.navigate", url=f"{app_url}/?robot={sim_url}")
        cdp.until("!!(window.dog1 && window.dog1.state.limits)", 20, "app start")
        cdp.until("window.dog1.state.frames >= 3", 30, "3 camera frames drawn")
        assert cdp.eval("window.dog1.state.frameSize") == [1280, 720]
        assert cdp.eval("window.dog1.state.frameErrors") == 0
        assert cdp.eval(CANVAS_STD) > 10.0, "canvas looks blank"
        assert cdp.eval("window.dog1.state.hello.driver") is True
        cdp.until("window.dog1.state.telemetryCount > 5", 10, "telemetry")
        assert cdp.eval("document.getElementById('leg-FL').disabled") is True

        cdp.eval("window.dog1.arm.arm()")
        cdp.until("window.dog1.state.telemetry.mode === 'active'", 10, "active after arming")
        assert cdp.eval("window.dog1.state.lastCommand.enable") is True
        time.sleep(1.0)  # let the stand pose settle
        start = cdp.eval("window.dog1.state.telemetry.joints[1]")
        moved = cdp.eval(MOVE_SLIDER)
        assert moved["disabled"] is False and abs(moved["now"] - moved["base"] - 6) < 0.6, moved
        assert cdp.eval("window.dog1.state.blocked[0]") is False
        cdp.until("window.dog1.state.lastCommand.gait === 'joint'", 2, "joint command sent")
        sent = cdp.eval("window.dog1.state.lastCommand.joints[1]")
        assert abs(sent - moved["now"] * 3.141592653589793 / 180) < 1e-6
        cdp.until(f"window.dog1.state.telemetry.joints[1] - ({start}) > 0.07", 5, "FL joint A to follow the slider")
        assert cdp.eval("window.dog1.state.telemetry.mode") == "active"
        cdp.eval("document.getElementById('disarm').click()")
        cdp.until("window.dog1.state.telemetry.mode === 'idle'", 5, "idle after disarm")


def _key(cdp, key: str, vk: int, text: str = "") -> None:
    """A real key press, delivered to the focused element as a user's would be."""
    ev = {"key": key, "code": key, "windowsVirtualKeyCode": vk, "nativeVirtualKeyCode": vk}
    cdp.call("Input.dispatchKeyEvent", type="keyDown", **ev, **({"text": text} if text else {}))
    cdp.call("Input.dispatchKeyEvent", type="keyUp", **ev)


def _key_event(cdp, kind: str, key: str, code: str, vk: int, text: str = "") -> None:
    ev = {"key": key, "code": code, "windowsVirtualKeyCode": vk, "nativeVirtualKeyCode": vk}
    cdp.call("Input.dispatchKeyEvent", type=kind, **ev, **({"text": text} if text else {}))


FAKE_PAD = """(() => {
  const pad = {connected: true, axes: [0, -1, 0, 0], buttons: Array.from({length: 4}, () => ({pressed: false}))};
  Object.defineProperty(navigator, 'getGamepads', {configurable: true, value: () => [pad]});
})()"""

TELEMETRY = """(() => {
  window.dog1.state.telemetry = {type: 'telemetry', mode: 'idle', fault: 'none', fault_node: 0, battery_low: false,
    battery_known: true, obstacle_stop: false, contact: {}, imu_ok: true, roll: 0, pitch: 0, range_mm: 700,
    self_test_ok: true, joints: [0.1, 'x']};
  window.dog1.state.telemetryAt = performance.now();
})()"""


@pytest.mark.skipif(CHROME is None, reason="no Chrome or Chromium found (set DOG1_CHROME)")
def test_app_drive_input_telemetry_and_arming_guards(sim_url, app_url, tmp_path):
    """Neon review 2026-12-02 M25. The gamepad was read only on animation frames, which stop in a hidden tab while
    commands keep going, so the last stick position was sent on; it is now read at each send and drive is zero
    while the page is hidden. Arming went ahead with a drive key held. The joint table threw on fewer than 12
    readings (stopping every telemetry update), showed radians beside degree sliders, and never said when telemetry
    stopped. Joint mode could start from no or old readings."""
    with _chrome_page(tmp_path) as cdp:
        cdp.call("Page.navigate", url=f"{app_url}/?robot={sim_url}")
        cdp.until("!!(window.dog1 && window.dog1.state.limits)", 20, "app start")
        cdp.until("window.dog1.state.link && window.dog1.state.link.connected && window.dog1.state.link.driver && !!window.dog1.state.telemetry",
                  15, "connected as driver with fresh telemetry")
        cdp.call("Page.bringToFront")
        cdp.call("Emulation.setFocusEmulationEnabled", enabled=True)
        cdp.eval(FAKE_PAD)
        assert cdp.eval("window.dog1.drive().vx") > 0, "the stick is read when a command is built"
        cdp.eval("Object.defineProperty(document, 'hidden', {configurable: true, get: () => true});"
                 "document.dispatchEvent(new Event('visibilitychange'))")
        assert cdp.eval("window.dog1.drive().vx") == 0, "a hidden page still drove"
        cdp.eval("Object.defineProperty(document, 'hidden', {configurable: true, get: () => false});"
                 "Object.defineProperty(navigator, 'getGamepads', {configurable: true, value: () => []})")

        cdp.eval("window.dog1.arm.disarm(); document.activeElement.blur()")
        _key_event(cdp, "keyDown", "w", "KeyW", 87, "w")
        _key_event(cdp, "keyDown", "Enter", "Enter", 13, "\r")
        _key_event(cdp, "keyUp", "Enter", "Enter", 13)
        assert cdp.eval("window.dog1.arm.state") == "off", "armed with W held"
        _key_event(cdp, "keyUp", "w", "KeyW", 87)
        _key_event(cdp, "keyDown", "Enter", "Enter", 13, "\r")
        _key_event(cdp, "keyUp", "Enter", "Enter", 13)
        assert cdp.eval("window.dog1.arm.state") != "off", "did not arm with nothing held"
        cdp.eval("document.getElementById('disarm').click(); window.dog1.state.link.close()")

        cdp.eval(TELEMETRY)
        time.sleep(0.3)
        text = cdp.eval("document.getElementById('telemetry').textContent")
        assert "5.7" in text and "—" in text and "STALE" not in text, text
        time.sleep(0.6)
        assert "STALE" in cdp.eval("document.getElementById('telemetry').textContent")
        cdp.eval("const g = document.getElementById('gait'); g.value = 'joint'; g.dispatchEvent(new Event('change'))")
        assert cdp.eval("window.dog1.state.gait") == "stand", "joint mode started from stale readings"


@pytest.mark.skipif(CHROME is None, reason="no Chrome or Chromium found (set DOG1_CHROME)")
def test_escape_disarms_from_any_focus_and_enter_on_disarm_does_not_arm(sim_url, app_url, tmp_path):
    """Neon review 2026-12-02 C30 (1). Escape is the keyboard stop: it was dropped while the gait picker or a
    text box had focus, which is where focus stays after picking a gait. Enter was the arm key everywhere
    outside a text box, so Enter on a focused Disarm button armed the robot and cancelled the button's click.
    Now Escape disarms from any focus, and Enter on a button presses that button."""
    with _chrome_page(tmp_path) as cdp:
        cdp.call("Page.navigate", url=f"{app_url}/?robot={sim_url}")
        cdp.until("!!(window.dog1 && window.dog1.state.limits)", 20, "app start")
        cdp.until("window.dog1.state.link && window.dog1.state.link.connected && window.dog1.state.link.driver && !!window.dog1.state.telemetry",
                  15, "connected as driver with fresh telemetry")
        cdp.call("Page.bringToFront")
        cdp.call("Emulation.setFocusEmulationEnabled", enabled=True)
        state = "window.dog1.arm.state"

        def focus(el_id):
            got = cdp.eval(f"(document.getElementById('{el_id}').focus(), document.activeElement.id)")
            assert got == el_id, got

        for el in ("gait", "robot-url", "disarm", "speed"):
            cdp.eval("window.dog1.arm.arm()")
            focus(el)
            _key(cdp, "Escape", 27)
            assert cdp.eval(state) == "off", f"Escape ignored with focus on #{el}"
        cdp.eval("window.dog1.arm.disarm()")
        focus("disarm")
        _key(cdp, "Enter", 13, "\r")
        assert cdp.eval(state) == "off", "Enter on Disarm armed the robot"
        cdp.eval("window.dog1.arm.arm()")
        focus("disarm")
        _key(cdp, "Enter", 13, "\r")
        assert cdp.eval(state) == "off", "Enter on Disarm did not disarm"
        cdp.eval("window.dog1.arm.arm()")
        focus("disarm")
        _key_event(cdp, "keyDown", " ", "Space", 32, " ")
        _key_event(cdp, "keyUp", " ", "Space", 32)  # Space presses a focused button too (Neon re-check 2026-12-02, dog1-code-4 F4)
        assert cdp.eval(state) == "off", "Space on Disarm did not disarm"
        cdp.until("!document.getElementById('arm').disabled", 3, "causal post-disarm Idle unlocked Arm")
        focus("arm")
        _key(cdp, "Enter", 13, "\r")
        assert cdp.eval(state) != "off", "Enter on Arm did not arm"
        cdp.eval("window.dog1.arm.disarm(); document.activeElement.blur()")
        _key(cdp, "Enter", 13, "\r")
        assert cdp.eval(state) != "off", "Enter on the page no longer arms"
        cdp.eval("document.getElementById('disarm').click()")


@pytest.mark.skipif(CHROME is None, reason="no Chrome or Chromium found (set DOG1_CHROME)")
def test_r23_real_browser_tab_return_gamepad_latch_and_gait_mouse_focus(sim_url, app_url, tmp_path):
    """Council R23 (NEON-R22-1 / OPUS-R22-1 / CARBON-R22-1 / OPUS-R22-3):
    (1) Hiding the real browser tab via Target.createTarget + Target.activateTarget suspends rAF;
        holding gamepad A while hidden and switching back to the tab must latch and NOT arm.
    (2) Real mouse no-op click on #gait keeps #gait focused without swallowing W/S or Space-to-stand,
        while keyboard change on #gait keeps focus on #gait."""
    with _chrome_page(tmp_path) as cdp:
        cdp.call("Page.navigate", url=f"{app_url}/?robot={sim_url}")
        cdp.until("!!(window.dog1 && window.dog1.state.limits)", 20, "app start")
        cdp.until(
            "window.dog1.state.link && window.dog1.state.link.connected && window.dog1.state.link.driver"
            " && !!window.dog1.state.telemetry && window.dog1.state.telemetry.mode === 'idle'",
            15,
            "connected as driver with idle telemetry",
        )
        cdp.call("Page.bringToFront")

        # (1) Real tab-switch hiding (suspends rAF in Chrome): held A on return must NOT arm.
        cdp.eval("""(() => {
          window.__rafCount = 0;
          const bump = () => { window.__rafCount += 1; requestAnimationFrame(bump); };
          requestAnimationFrame(bump);
          window.__pad = {index: 0, id: 'pad-a', connected: true, axes: [0, 0, 0, 0],
            buttons: Array.from({length: 4}, () => ({pressed: false}))};
          Object.defineProperty(navigator, 'getGamepads', {configurable: true, value: () => [window.__pad]});
        })()""")
        cdp.until("window.dog1.state.padKey === '0:pad-a' && window.__rafCount >= 3", 5, "pad latched while visible")
        orig_target = cdp.call("Target.getTargetInfo")["targetInfo"]["targetId"]
        other = cdp.call("Target.createTarget", url="about:blank")["targetId"]
        try:
            cdp.call("Target.activateTarget", targetId=other)
            cdp.until("document.hidden === true", 5, "tab hidden by second target")
            assert cdp.eval("window.dog1.state.padKey") is None, "visibilitychange(hidden) did not clear padKey"
            raf_before = cdp.eval("window.__rafCount")
            cdp.eval("window.__pad.buttons[0].pressed = true")
            time.sleep(0.35)
            raf_after = cdp.eval("window.__rafCount")
            assert raf_after == raf_before, f"expected Chrome to pause rAF while hidden ({raf_before} -> {raf_after})"
            cdp.call("Target.activateTarget", targetId=orig_target)
            cdp.until("document.hidden === false", 5, "tab returned")
            cdp.until("window.dog1.state.padKey === '0:pad-a' && window.__rafCount > " + str(raf_after), 5,
                      "pad re-latched on return")
            time.sleep(0.2)
            assert cdp.eval("window.dog1.arm.state") == "off", "held A across real tab return armed the robot"
            assert cdp.eval("window.dog1.state.telemetry.mode") == "idle"
            # Releasing A then pressing A arms cleanly.
            cdp.eval("window.__pad.buttons[0].pressed = false")
            time.sleep(0.08)
            cdp.eval("window.__pad.buttons[0].pressed = true")
            cdp.until("window.dog1.arm.state !== 'off'", 5, "fresh A press after release arms")
        finally:
            cdp.call("Target.closeTarget", targetId=other)
            cdp.eval("Object.defineProperty(navigator, 'getGamepads', {configurable: true, value: () => []})")
            cdp.eval("document.getElementById('disarm').click()")

        # (2) Real mouse no-op click on #gait leaves #gait focused; W/S still drive and Space still stands.
        cdp.call("Page.bringToFront")
        cdp.call("Emulation.setFocusEmulationEnabled", enabled=True)
        cdp.eval("(() => { const g = document.getElementById('gait'); g.value = 'trot'; g.dispatchEvent(new Event('change')); })()")
        assert cdp.eval("window.dog1.state.gait") == "trot"
        rect = cdp.eval("(() => { const g = document.getElementById('gait'); g.scrollIntoView();"
                        " const r = g.getBoundingClientRect();"
                        " return {x: r.left + r.width / 2, y: r.top + r.height / 2}; })()")
        cdp.call("Input.dispatchMouseEvent", type="mousePressed", x=rect["x"], y=rect["y"], button="left", clickCount=1)
        cdp.call("Input.dispatchMouseEvent", type="mouseReleased", x=rect["x"], y=rect["y"], button="left", clickCount=1)
        assert cdp.eval("document.activeElement.id") == "gait"
        _key_event(cdp, "keyDown", "w", "KeyW", 87, "w")
        assert cdp.eval("window.dog1.drive().vx") > 0, "W swallowed after no-op mouse click on #gait"
        _key_event(cdp, "keyUp", "w", "KeyW", 87)
        _key_event(cdp, "keyDown", " ", "Space", 32, " ")
        _key_event(cdp, "keyUp", " ", "Space", 32)
        assert cdp.eval("window.dog1.state.gait") == "stand", "Space swallowed after no-op mouse click on #gait"
        # Keyboard change on #gait keeps focus on #gait.
        cdp.eval("(() => { const g = document.getElementById('gait'); g.focus();"
                 " g.dispatchEvent(new KeyboardEvent('keydown', {key: 'ArrowDown', bubbles: true}));"
                 " g.value = 'trot'; g.dispatchEvent(new Event('change')); })()")
        assert cdp.eval("window.dog1.state.gait") == "trot"
        assert cdp.eval("document.activeElement.id") == "gait", "keyboard change on #gait lost focus"


class _TcpLatencyProxy:
    """Order-preserving bidirectional TCP latency proxy (one_way_s each way => 2 * one_way_s RTT),
    with an optional downlink-only hold window for testing post-stall TCP burst drains."""

    def __init__(self, target_host: str, target_port: int, one_way_s: float):
        self.target_host = target_host
        self.target_port = target_port
        self.one_way_s = one_way_s
        self.port = 0
        self._loop: asyncio.AbstractEventLoop | None = None
        self._thread: threading.Thread | None = None
        self._ready = threading.Event()
        self._stop_evt: asyncio.Event | None = None
        self._downlink_release_at = 0.0
        self._uplink_release_at = 0.0
        self._armed_hold_s = 0.0
        self._armed_after_at = 0.0
        self._saw_post_release_active = False
        self._armed_hold_triggered = threading.Event()

    def hold_downlink(self, duration_s: float) -> None:
        """Hold upstream -> client bytes in order until duration_s from now."""
        self._downlink_release_at = time.monotonic() + duration_s

    def hold_uplink(self, duration_s: float) -> None:
        """Hold client -> upstream bytes in order until duration_s from now."""
        self._uplink_release_at = time.monotonic() + duration_s

    def arm_downlink_hold_on_next_enable_after_release(self, duration_s: float) -> None:
        """After the current downlink hold expires and delivers an 'active' telemetry frame on
        /control, immediately start a new downlink hold for duration_s upon reading the next
        client->upstream WebSocket command with enable:true BEFORE forwarding it upstream."""
        self._armed_hold_s = 0.0
        self._armed_hold_triggered.clear()
        self._saw_post_release_active = False
        self._armed_after_at = self._downlink_release_at
        self._armed_hold_s = duration_s

    def wait_armed_hold_triggered(self, timeout: float) -> bool:
        return self._armed_hold_triggered.wait(timeout=timeout)

    @staticmethod
    def _pop_ws_client_texts(buf: bytearray) -> list[bytes]:
        out: list[bytes] = []
        while len(buf) >= 2:
            b0, b1 = buf[0], buf[1]
            opcode = b0 & 0x0F
            masked = bool(b1 & 0x80)
            length = b1 & 0x7F
            pos = 2
            if length == 126:
                if len(buf) < 4:
                    break
                length = int.from_bytes(buf[2:4], "big")
                pos = 4
            elif length == 127:
                if len(buf) < 10:
                    break
                length = int.from_bytes(buf[2:10], "big")
                pos = 10
            mask_len = 4 if masked else 0
            if len(buf) < pos + mask_len + length:
                break
            if masked:
                mask = buf[pos:pos + 4]
                pos += 4
                payload = bytes(buf[pos + i] ^ mask[i & 3] for i in range(length))
            else:
                payload = bytes(buf[pos:pos + length])
            del buf[:pos + length]
            if opcode == 0x1:
                out.append(payload)
        return out

    async def _pipe(
        self,
        reader: asyncio.StreamReader,
        writer: asyncio.StreamWriter,
        hold_downlink: bool,
        conn: dict[str, bool],
    ) -> None:
        q: asyncio.Queue[tuple[float, bytes | None]] = asyncio.Queue()
        loop = asyncio.get_running_loop()

        async def _reader():
            http_buf = bytearray()
            ws_buf = bytearray()
            ws_started = False
            try:
                while True:
                    data = await reader.read(65536)
                    if not data:
                        break
                    if not hold_downlink:
                        if not ws_started:
                            http_buf.extend(data)
                            sep = http_buf.find(b"\r\n\r\n")
                            if sep != -1:
                                first_line = bytes(http_buf[:sep]).split(b"\r\n", 1)[0]
                                conn["is_control"] = b" /control" in first_line
                                ws_started = True
                                if conn["is_control"] and sep + 4 < len(http_buf):
                                    ws_buf.extend(http_buf[sep + 4:])
                                http_buf.clear()
                        elif conn["is_control"]:
                            ws_buf.extend(data)
                        if conn["is_control"] and ws_started and ws_buf:
                            texts = self._pop_ws_client_texts(ws_buf)
                            if self._armed_hold_s > 0.0 and self._saw_post_release_active:
                                for raw in texts:
                                    try:
                                        msg = json.loads(raw)
                                    except Exception:
                                        continue
                                    if isinstance(msg, dict) and msg.get("type") == "command" and msg.get("enable") is True:
                                        self._downlink_release_at = time.monotonic() + self._armed_hold_s
                                        self._armed_hold_s = 0.0
                                        self._saw_post_release_active = False
                                        self._armed_hold_triggered.set()
                                        break
                    await q.put((loop.time() + self.one_way_s, data))
            except Exception:
                pass
            finally:
                await q.put((loop.time() + self.one_way_s, None))

        async def _writer():
            tail = b""
            try:
                while True:
                    due, data = await q.get()
                    while True:
                        rem = due - loop.time()
                        hold_at = self._downlink_release_at if hold_downlink else self._uplink_release_at
                        hold_rem = hold_at - time.monotonic()
                        if hold_rem > rem:
                            rem = hold_rem
                        if rem <= 0:
                            break
                        await asyncio.sleep(rem)
                    if data is None:
                        break
                    if (
                        hold_downlink
                        and conn["is_control"]
                        and self._armed_hold_s > 0.0
                        and not self._saw_post_release_active
                        and time.monotonic() >= self._armed_after_at
                    ):
                        window = tail + data
                        if b'"mode": "active"' in window or b'"mode":"active"' in window:
                            self._saw_post_release_active = True
                        tail = window[-32:]
                    writer.write(data)
                    await writer.drain()
            except Exception:
                pass
            finally:
                try:
                    writer.close()
                except Exception:
                    pass

        await asyncio.gather(_reader(), _writer(), return_exceptions=True)

    async def _handle(self, c_reader: asyncio.StreamReader, c_writer: asyncio.StreamWriter) -> None:
        try:
            u_reader, u_writer = await asyncio.open_connection(self.target_host, self.target_port)
        except Exception:
            c_writer.close()
            return
        for w in (c_writer, u_writer):
            sock = w.get_extra_info("socket")
            if sock is not None:
                try:
                    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                except OSError:
                    pass
        conn = {"is_control": False}
        try:
            await asyncio.gather(
                self._pipe(c_reader, u_writer, hold_downlink=False, conn=conn),
                self._pipe(u_reader, c_writer, hold_downlink=True, conn=conn),
                return_exceptions=True,
            )
        finally:
            for w in (c_writer, u_writer):
                try:
                    w.close()
                except Exception:
                    pass

    async def _serve(self) -> None:
        self._stop_evt = asyncio.Event()
        server = await asyncio.start_server(self._handle, "127.0.0.1", 0)
        self.port = server.sockets[0].getsockname()[1]
        self._ready.set()
        async with server:
            await self._stop_evt.wait()

    def __enter__(self):
        def _run():
            self._loop = asyncio.new_event_loop()
            asyncio.set_event_loop(self._loop)
            try:
                self._loop.run_until_complete(self._serve())
            finally:
                pending = asyncio.all_tasks(self._loop)
                for t in pending:
                    t.cancel()
                if pending:
                    self._loop.run_until_complete(asyncio.gather(*pending, return_exceptions=True))
                self._loop.close()

        self._thread = threading.Thread(target=_run, daemon=True)
        self._thread.start()
        assert self._ready.wait(timeout=5.0), "TCP latency proxy did not start"
        return self

    def __exit__(self, *_exc):
        if self._loop is not None and self._stop_evt is not None:
            self._loop.call_soon_threadsafe(self._stop_evt.set)
        if self._thread is not None:
            self._thread.join(timeout=5.0)


@pytest.mark.skipif(CHROME is None, reason="no Chrome or Chromium found (set DOG1_CHROME)")
def test_r24_arm_over_100ms_rtt_latency_proxy(sim_url, app_url, tmp_path):
    """Council R24 (NEON-R23-1 / OPUS-R23-1): through an order-preserving 100 ms RTT
    (50 ms one-way) TCP/WebSocket latency proxy, multiple Arm clicks must all succeed and
    STAY active/on without falsely tripping armConfirm and collapsing back to limp Idle."""
    parsed = urlparse(sim_url)
    with _TcpLatencyProxy(parsed.hostname or "127.0.0.1", parsed.port, one_way_s=0.05) as proxy:
        proxy_url = f"ws://127.0.0.1:{proxy.port}"
        with _chrome_page(tmp_path) as cdp:
            cdp.call("Page.navigate", url=f"{app_url}/?robot={proxy_url}")
            cdp.until("!!(window.dog1 && window.dog1.state.limits)", 20, "app start")
            cdp.until(
                "window.dog1.state.link && window.dog1.state.link.connected && window.dog1.state.link.driver"
                " && window.dog1.state.telemetryCount >= 3 && window.dog1.state.telemetry.mode === 'idle'",
                20,
                "connected as driver through 100 ms RTT proxy",
            )
            assert cdp.eval("window.dog1.state.limits.arm_confirm_ms") == 500
            cdp.eval("""(() => {
              window.__armWatch = { tracking: false, sawAbort: false, sawActive: false };
              window.dog1.state.link.addEventListener('telemetry', (e) => {
                if (!window.__armWatch.tracking) return;
                if (e.detail.mode === 'active') window.__armWatch.sawActive = true;
                if (window.dog1.arm.state === 'off' || window.dog1.state.armNotice) {
                  window.__armWatch.sawAbort = true;
                }
              });
            })()""")
            try:
                for trial in range(3):
                    cdp.until("document.getElementById('arm').disabled === false", 5, f"trial {trial}: arm enabled")
                    cdp.eval("window.__armWatch = { tracking: true, sawAbort: false, sawActive: false };"
                             " document.getElementById('arm').click();")
                    cdp.until("window.dog1.state.telemetry.mode === 'active'", 5, f"trial {trial}: active over 100ms RTT")
                    time.sleep(0.45)  # verify robot stays active across many 50 Hz telemetry & 20 Hz command ticks
                    snap = cdp.eval("""({
                      arm: window.dog1.arm.state,
                      mode: window.dog1.state.telemetry.mode,
                      enable: window.dog1.state.lastCommand && window.dog1.state.lastCommand.enable,
                      notice: window.dog1.state.armNotice,
                      watch: window.__armWatch,
                    })""")
                    assert snap["arm"] == "on", f"trial {trial}: arm dropped to {snap}"
                    assert snap["mode"] == "active", f"trial {trial}: mode collapsed to {snap}"
                    assert snap["enable"] is True, f"trial {trial}: lastCommand.enable dropped: {snap}"
                    assert snap["notice"] == "", f"trial {trial}: unexpected armNotice: {snap}"
                    assert snap["watch"]["sawAbort"] is False, f"trial {trial}: false armConfirm abort: {snap}"
                    assert snap["watch"]["sawActive"] is True, f"trial {trial}: never saw active: {snap}"

                    cdp.eval("window.__armWatch.tracking = false; document.getElementById('disarm').click();")
                    cdp.until("window.dog1.state.telemetry.mode === 'idle'", 5, f"trial {trial}: idle after disarm")
            finally:
                cdp.eval("window.__armWatch && (window.__armWatch.tracking = false);"
                         " document.getElementById('disarm').click();")


@pytest.mark.skipif(CHROME is None, reason="no Chrome or Chromium found (set DOG1_CHROME)")
def test_r24_blurred_window_gates_gamepad_drive_and_arm(sim_url, app_url, tmp_path):
    """Council R24 (NEON-R23-2): when a visible window loses focus (blur), a frozen pre-blur
    gamepad stick must stay zeroed across >= 150 ms of 50 ms command ticks and 60 Hz rAF ticks,
    pressing A while blurred must not arm, and returning focus with A held must require release
    before a fresh press arms."""
    with _chrome_page(tmp_path) as cdp:
        cdp.call("Page.navigate", url=f"{app_url}/?robot={sim_url}")
        cdp.until("!!(window.dog1 && window.dog1.state.limits)", 20, "app start")
        cdp.until(
            "window.dog1.state.link && window.dog1.state.link.connected && window.dog1.state.link.driver"
            " && !!window.dog1.state.telemetry && window.dog1.state.telemetry.mode === 'idle'",
            15,
            "connected as driver with idle telemetry",
        )
        cdp.call("Page.bringToFront")
        cdp.call("Emulation.setFocusEmulationEnabled", enabled=True)
        cdp.eval("""(() => {
          window.__rafCount = 0;
          const bump = () => { window.__rafCount += 1; requestAnimationFrame(bump); };
          requestAnimationFrame(bump);
          window.__pad = {index: 0, id: 'pad-blur', connected: true, axes: [0, 0, 0, 0],
            buttons: Array.from({length: 4}, () => ({pressed: false}))};
          Object.defineProperty(navigator, 'getGamepads', {configurable: true, value: () => [window.__pad]});
        })()""")
        try:
            cdp.until("window.dog1.state.padKey === '0:pad-blur' && window.__rafCount >= 3", 5, "pad latched")
            cdp.eval("document.getElementById('arm').click()")
            cdp.until("window.dog1.state.telemetry.mode === 'active'", 5, "active")
            cdp.eval("(() => { const g = document.getElementById('gait'); g.value = 'trot'; g.dispatchEvent(new Event('change')); })()")
            cdp.eval("window.__pad.axes = [0, -1, 0, 0]")
            cdp.until("window.dog1.state.lastCommand && window.dog1.state.lastCommand.vx > 0 && window.dog1.state.pad.vx > 0",
                      5, "driving forward with gamepad")

            # Blur window while visible and stick remains frozen forward.
            cdp.eval("window.dispatchEvent(new Event('blur'))")
            raf_before = cdp.eval("window.__rafCount")
            time.sleep(0.25)  # >= 150 ms: multiple 50 ms command ticks and 60 Hz rAF ticks
            snap = cdp.eval("""({
              hidden: document.hidden,
              blurred: window.dog1.state.windowBlurred,
              raf: window.__rafCount,
              padVx: window.dog1.state.pad.vx,
              driveVx: window.dog1.drive().vx,
              cmdVx: window.dog1.state.lastCommand && window.dog1.state.lastCommand.vx,
              padKey: window.dog1.state.padKey,
            })""")
            assert snap["hidden"] is False, snap
            assert snap["blurred"] is True, snap
            assert snap["raf"] > raf_before, f"expected visible blurred rAF to run: {raf_before} -> {snap['raf']}"
            assert snap["padVx"] == 0, f"blurred pad.vx resumed: {snap}"
            assert snap["driveVx"] == 0, f"blurred drive().vx resumed: {snap}"
            assert snap["cmdVx"] == 0, f"blurred lastCommand.vx resumed: {snap}"
            assert snap["padKey"] is None, f"blurred padKey re-latched: {snap}"

            # Disarm, neutralize stick, and press A while still blurred: must NOT arm.
            cdp.eval("document.getElementById('disarm').click(); window.__pad.axes = [0, 0, 0, 0];")
            cdp.until("window.dog1.state.telemetry.mode === 'idle'", 5, "idle after disarm")
            raf_blur = cdp.eval("window.__rafCount")
            cdp.eval("window.__pad.buttons[0].pressed = true")
            time.sleep(0.2)
            assert cdp.eval("window.__rafCount") > raf_blur, "expected rAF ticks while blurred"
            assert cdp.eval("window.dog1.state.windowBlurred") is True
            assert cdp.eval("window.dog1.state.padKey") is None, "blurred A press latched padKey"
            assert cdp.eval("window.dog1.arm.state") == "off", "pressing A while blurred armed the robot"
            assert cdp.eval("window.dog1.state.telemetry.mode") == "idle"

            # Return focus with A STILL held: must latch and NOT arm until released and pressed again.
            cdp.eval("window.dispatchEvent(new Event('focus'))")
            cdp.until("window.dog1.state.padKey === '0:pad-blur'", 5, "pad re-latched on focus")
            time.sleep(0.15)
            assert cdp.eval("window.dog1.state.windowBlurred") is False
            assert cdp.eval("window.dog1.arm.state") == "off", "held A on focus return armed the robot"
            assert cdp.eval("window.dog1.state.telemetry.mode") == "idle"

            # Release A, then press A cleanly -> arms!
            cdp.eval("window.__pad.buttons[0].pressed = false")
            cdp.until("window.dog1.state.padPrev[0] === false", 5, "A release observed")
            cdp.eval("window.__pad.buttons[0].pressed = true")
            cdp.until("window.dog1.arm.state !== 'off' && window.dog1.state.telemetry.mode === 'active'",
                      5, "fresh A press after focus release arms")
        finally:
            cdp.eval("Object.defineProperty(navigator, 'getGamepads', {configurable: true, value: () => []})")
            cdp.eval("window.dispatchEvent(new Event('focus'))")
            cdp.eval("document.getElementById('disarm').click()")


@pytest.mark.skipif(CHROME is None, reason="no Chrome or Chromium found (set DOG1_CHROME)")
def test_r25_downlink_stall_during_arm_never_drops_robot_limp(sim_url, app_url, tmp_path):
    """Council R25 (OPUS-R24-1 / CARBON-R24-1): a 750 ms downlink hold during Arm queues pre-arm
    Idle frames ahead of Active frames in the TCP stream while SimServer arms on uplink. The app
    must NEVER send an uncommanded enable:false to drop the energized robot limp to Idle, must keep
    a persistent explanatory notice on #drive-readout, and must let Arm resume cleanly without
    dropping through Idle."""
    from websockets.sync.client import connect as ws_connect

    parsed = urlparse(sim_url)
    stop_watch = threading.Event()
    mode_transitions: list[str] = []
    watch_ready = threading.Event()
    watch_err: list[BaseException] = []

    def _watch_sim():
        try:
            with ws_connect(f"{sim_url}/control", max_size=None) as ws:
                hello = json.loads(ws.recv(timeout=5))
                assert hello["type"] == "hello" and hello["driver"] is False, hello
                watch_ready.set()
                while not stop_watch.is_set():
                    try:
                        msg = json.loads(ws.recv(timeout=0.1))
                    except TimeoutError:
                        continue
                    if msg.get("type") == "telemetry":
                        m = msg["mode"]
                        if not mode_transitions or mode_transitions[-1] != m:
                            mode_transitions.append(m)
        except BaseException as exc:
            watch_err.append(exc)
            watch_ready.set()

    with _TcpLatencyProxy(parsed.hostname or "127.0.0.1", parsed.port, one_way_s=0.005) as proxy:
        proxy_url = f"ws://127.0.0.1:{proxy.port}"
        with _chrome_page(tmp_path) as cdp:
            cdp.call("Page.navigate", url=f"{app_url}/?robot={proxy_url}")
            cdp.until("!!(window.dog1 && window.dog1.state.limits)", 20, "app start")
            cdp.until(
                "window.dog1.state.link && window.dog1.state.link.connected && window.dog1.state.link.driver"
                " && window.dog1.state.telemetryCount >= 3 && window.dog1.state.telemetry.mode === 'idle'",
                20,
                "connected as driver through proxy",
            )
            watcher = threading.Thread(target=_watch_sim, daemon=True)
            watcher.start()
            assert watch_ready.wait(timeout=5.0), "ground-truth viewer did not connect"
            assert not watch_err, watch_err
            try:
                # Start a 750 ms downlink-only stall right as the operator clicks Arm.
                proxy.hold_downlink(0.75)
                cdp.eval("document.getElementById('arm').click()")
                # Wait for downlink release + > COMMAND_TIMEOUT_MS so SimServer settles and browser ticks run.
                time.sleep(1.35)
                snap = cdp.eval("""({
                  arm: window.dog1.arm.state,
                  mode: window.dog1.state.telemetry && window.dog1.state.telemetry.mode,
                  allowDisarmSend: window.dog1.state.allowDisarmSend,
                  armUnconfirmed: window.dog1.state.armUnconfirmed,
                  notice: window.dog1.state.armNotice,
                  readout: document.getElementById('drive-readout').textContent,
                  armDisabled: document.getElementById('arm').disabled,
                })""")
                assert not watch_err, watch_err
                assert "active" in mode_transitions, f"robot never energized during uplink: {mode_transitions}"
                first_active = mode_transitions.index("active")
                post_active = mode_transitions[first_active:]
                assert "idle" not in post_active, (
                    f"ENERGISED-THEN-IDLE collapse during downlink stall: modes={mode_transitions}, snap={snap}"
                )
                assert snap["mode"] in ("holding", "active"), f"unexpected final mode: {snap}"
                if snap["arm"] == "off":
                    assert snap["allowDisarmSend"] is False, snap
                    assert "Arm confirmed late (link stall)" in snap["notice"], snap
                    assert "Arm confirmed late (link stall)" in snap["readout"], snap
                    assert snap["armDisabled"] is False, snap
                    # Resume cleanly with Arm without dropping through limp Idle.
                    cdp.eval("document.getElementById('arm').click()")
                    cdp.until("window.dog1.state.telemetry.mode === 'active' && window.dog1.arm.state === 'on'",
                              5, "resumed to active after late-stall Holding")
                    assert "idle" not in mode_transitions[first_active:], (
                        f"resume dropped through limp Idle: {mode_transitions}"
                    )
                    assert cdp.eval("window.dog1.state.armNotice") == ""
                else:
                    assert snap["arm"] == "on" and snap["mode"] == "active", snap
                    assert snap["notice"] == "", snap
            finally:
                stop_watch.set()
                watcher.join(timeout=5.0)
                cdp.eval("document.getElementById('disarm').click()")
                cdp.until("window.dog1.state.telemetry.mode === 'idle'", 5, "idle after explicit disarm")


@pytest.mark.skipif(CHROME is None, reason="no Chrome or Chromium found (set DOG1_CHROME)")
def test_r25_unfocused_initial_load_gates_gamepad_drive_and_arm(sim_url, app_url, tmp_path):
    """Council R25 (OPUS-R24-2 / CARBON-R24-2): when the app loads in a visible unfocused window
    (another browser window activated first so document.hidden === false && document.hasFocus() === false),
    gamepad sticks must produce vx === 0 and gamepad A must not arm until the window gains focus
    and A is released before a fresh press."""
    with _chrome_page(tmp_path) as cdp:
        other = cdp.call("Target.createTarget", url="about:blank", newWindow=True)["targetId"]
        try:
            cdp.call("Target.activateTarget", targetId=other)
            cdp.call("Page.navigate", url=f"{app_url}/?robot={sim_url}")
            cdp.until("!!(window.dog1 && window.dog1.state.limits)", 20, "app start")
            cdp.until(
                "window.dog1.state.link && window.dog1.state.link.connected && window.dog1.state.link.driver"
                " && !!window.dog1.state.telemetry && window.dog1.state.telemetry.mode === 'idle'",
                15,
                "connected as driver with idle telemetry",
            )
            init_snap = cdp.eval("""({
              hidden: document.hidden,
              hasFocus: document.hasFocus(),
              blurred: window.dog1.state.windowBlurred,
            })""")
            assert init_snap["hidden"] is False, init_snap
            assert init_snap["hasFocus"] is False, init_snap
            assert init_snap["blurred"] is True, init_snap

            cdp.eval("""(() => {
              window.__rafCount = 0;
              const bump = () => { window.__rafCount += 1; requestAnimationFrame(bump); };
              requestAnimationFrame(bump);
              window.__pad = {index: 0, id: 'pad-init-unfocused', connected: true, axes: [0, -1, 0, 0],
                buttons: [{pressed: true}, {pressed: false}, {pressed: false}, {pressed: false}]};
              Object.defineProperty(navigator, 'getGamepads', {configurable: true, value: () => [window.__pad]});
            })()""")
            raf_before = cdp.eval("window.__rafCount")
            time.sleep(0.25)
            unfocused_snap = cdp.eval("""({
              raf: window.__rafCount,
              hasFocus: document.hasFocus(),
              blurred: window.dog1.state.windowBlurred,
              padKey: window.dog1.state.padKey,
              driveVx: window.dog1.drive().vx,
              padVx: window.dog1.state.pad.vx,
              arm: window.dog1.arm.state,
              mode: window.dog1.state.telemetry.mode,
            })""")
            assert unfocused_snap["raf"] > raf_before, unfocused_snap
            assert unfocused_snap["hasFocus"] is False, unfocused_snap
            assert unfocused_snap["blurred"] is True, unfocused_snap
            assert unfocused_snap["padKey"] is None, unfocused_snap
            assert unfocused_snap["driveVx"] == 0, unfocused_snap
            assert unfocused_snap["padVx"] == 0, unfocused_snap
            assert unfocused_snap["arm"] == "off", unfocused_snap
            assert unfocused_snap["mode"] == "idle", unfocused_snap

            # Neutralize stick, keep A held, and focus the app window -> must latch held A without arming.
            cdp.eval("window.__pad.axes = [0, 0, 0, 0]")
            cdp.call("Page.bringToFront")
            cdp.until("document.hasFocus() === true && window.dog1.state.windowBlurred === false", 5, "window focused")
            cdp.until("window.dog1.state.padKey === '0:pad-init-unfocused'", 5, "pad latched on focus")
            time.sleep(0.15)
            assert cdp.eval("window.dog1.arm.state") == "off", "held A armed on initial focus gain"
            assert cdp.eval("window.dog1.state.telemetry.mode") == "idle"

            # Release A, then press A -> arms cleanly!
            cdp.eval("window.__pad.buttons[0].pressed = false")
            cdp.until("window.dog1.state.padPrev[0] === false", 5, "A release observed")
            cdp.eval("window.__pad.buttons[0].pressed = true")
            cdp.until("window.dog1.arm.state !== 'off' && window.dog1.state.telemetry.mode === 'active'",
                      5, "fresh A press after focus + release arms")
        finally:
            cdp.eval("Object.defineProperty(navigator, 'getGamepads', {configurable: true, value: () => []})")
            cdp.eval("document.getElementById('disarm').click()")
            cdp.call("Target.closeTarget", targetId=other)


@pytest.mark.skipif(CHROME is None, reason="no Chrome or Chromium found (set DOG1_CHROME)")
def test_r26_cdp_batched_idle_telemetry_expires_arm_confirm(app_url, tmp_path):
    """Council R26 (NEON-R25-1 / CARBON-R25-1 / OPUS-R25-1): in real Chromium, Wi-Fi-batched
    Idle telemetry (2 frames spaced 1 ms apart every 60 ms while the robot remains Idle) must
    NEVER livelock armConfirm: it must expire cleanly, re-enable #arm, show the unconfirmed-arm
    notice, stop streaming enable:true, and emit zero enable:false after the first enable:true."""
    from websockets.asyncio.server import serve as ws_serve

    received_cmds: list[dict] = []
    ready = threading.Event()
    port_box: list[int] = []
    stop_loop: list[tuple[asyncio.AbstractEventLoop, asyncio.Event]] = []

    def _idle_msg(ack, sync_ack):
        return json.dumps({
            "type": "telemetry", "mode": "idle", "fault": "none", "fault_node": 0,
            "battery_low": False, "battery_known": True, "obstacle_stop": False,
            "contact": {"FL": True, "FR": True, "BL": True, "BR": True},
            "imu_ok": True, "roll": 0.0, "pitch": 0.0, "range_mm": 800,
            "self_test_ok": True, "joints": [0.0] * 12,
            "ack": ack, "sync_ack": sync_ack,
        })

    async def handler(ws):
        path = ws.request.path.split("?", 1)[0]
        if path == "/video":
            await ws.close(1011, "camera unavailable")
            return
        await ws.send(json.dumps({
            "type": "hello", "robot": "dog1", "source": "sim",
            "video": False, "driver": True, "has_driver": True,
        }))
        ack_state = {"ack": None, "sync_ack": None}

        async def _tx():
            try:
                while True:
                    # Wi-Fi DTIM / A-MPDU style 2-frame burst every 60 ms echoing causal ack/sync_ack
                    msg = _idle_msg(ack_state["ack"], ack_state["sync_ack"])
                    await ws.send(msg)
                    await asyncio.sleep(0.001)
                    await ws.send(msg)
                    await asyncio.sleep(0.059)
            except Exception:
                pass

        tx_task = asyncio.create_task(_tx())
        try:
            async for raw in ws:
                msg = json.loads(raw)
                if msg.get("type") == "command":
                    received_cmds.append(msg)
                    if isinstance(msg.get("seq"), int):
                        ack_state["ack"] = msg["seq"]
                elif msg.get("type") == "sync" and isinstance(msg.get("seq"), int):
                    ack_state["sync_ack"] = msg["seq"]
        except Exception:
            pass
        finally:
            tx_task.cancel()
            await asyncio.gather(tx_task, return_exceptions=True)

    def _run_mock():
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        stop_evt = asyncio.Event()
        stop_loop.append((loop, stop_evt))

        async def _serve():
            async with ws_serve(handler, "127.0.0.1", 0) as srv:
                port_box.append(srv.sockets[0].getsockname()[1])
                ready.set()
                await stop_evt.wait()

        try:
            loop.run_until_complete(_serve())
        finally:
            loop.close()

    th = threading.Thread(target=_run_mock, daemon=True)
    th.start()
    assert ready.wait(timeout=5.0), "mock batched server did not start"
    try:
        mock_url = f"ws://127.0.0.1:{port_box[0]}"
        with _chrome_page(tmp_path) as cdp:
            cdp.call("Page.navigate", url=f"{app_url}/?robot={mock_url}")
            cdp.until("!!(window.dog1 && window.dog1.state.limits)", 20, "app start")
            cdp.until(
                "window.dog1.state.link && window.dog1.state.link.connected && window.dog1.state.telemetryCount >= 4",
                10,
                "batched idle telemetry",
            )
            received_cmds.clear()
            t0 = time.monotonic()
            cdp.eval("document.getElementById('arm').click()")
            cdp.until(
                "window.dog1.arm.state === 'off' && window.dog1.state.armNotice.includes('robot still Idle')",
                2.5,
                "causal armConfirm expiry under 60 ms batched Idle telemetry",
            )
            elapsed = time.monotonic() - t0
            assert elapsed < 1.5, f"batched Idle expiry took too long: {elapsed:.3f} s"
            snap = cdp.eval("""({
              arm: window.dog1.arm.state,
              allowDisarmSend: window.dog1.state.allowDisarmSend,
              armUnconfirmed: window.dog1.state.armUnconfirmed,
              awaitingSync: window.dog1.state.awaitingSync,
              armDisabled: document.getElementById('arm').disabled,
              readout: document.getElementById('drive-readout').textContent,
            })""")
            assert snap["arm"] == "off", snap
            assert snap["armUnconfirmed"] is False, snap
            assert snap["awaitingSync"] is None, snap
            assert snap["armDisabled"] is False, snap
            assert "Arm not confirmed: robot still Idle" in snap["readout"], snap
            first_true = next((i for i, c in enumerate(received_cmds) if c.get("enable") is True), None)
            assert first_true is not None, f"Arm never sent enable:true: {received_cmds}"
            assert isinstance(received_cmds[first_true].get("seq"), int) and received_cmds[first_true]["seq"] > 0
            # Verify enable:true streaming stopped immediately upon causal expiry.
            after_true = [c for c in received_cmds[first_true:] if c.get("enable") is True]
            assert len(after_true) <= 4, f"kept streaming enable:true after causal expiry: {after_true}"
    finally:
        if stop_loop:
            lp, ev = stop_loop[0]
            lp.call_soon_threadsafe(ev.set)
        th.join(timeout=5.0)


@pytest.mark.skipif(CHROME is None, reason="no Chrome or Chromium found (set DOG1_CHROME)")
def test_r26_cdp_stale_holding_resume_and_arming_prelude_race_on_real_sim(sim_url, app_url, tmp_path):
    """Council R26 (NEON-R25-2 & CARBON-R25-2) against real SimServer + real Chromium:
    (1) Stale-telemetry abort during Holding resume (allowDisarmSend === true) pauses locally
        (arm.state === 'off', allowDisarmSend === false, zero commands emitted) instead of streaming
        blind enable:true + drive velocity into dead telemetry, letting SimServer stay in Holding.
    (2) Delayed Active/Holding telemetry arriving right after clicking Arm #2 while arm.state === 'arming'
        aborts the enable:false prelude immediately without dropping the standing SimServer to limp Idle."""
    from websockets.sync.client import connect as ws_connect

    parsed = urlparse(sim_url)
    stop_watch = threading.Event()
    mode_transitions: list[str] = []
    watch_ready = threading.Event()
    watch_err: list[BaseException] = []

    def _watch_sim():
        try:
            with ws_connect(f"{sim_url}/control", max_size=None) as ws:
                hello = json.loads(ws.recv(timeout=5))
                assert hello["type"] == "hello" and hello["driver"] is False, hello
                watch_ready.set()
                while not stop_watch.is_set():
                    try:
                        msg = json.loads(ws.recv(timeout=0.1))
                    except TimeoutError:
                        continue
                    if msg.get("type") == "telemetry":
                        m = msg["mode"]
                        if not mode_transitions or mode_transitions[-1] != m:
                            mode_transitions.append(m)
        except BaseException as exc:
            watch_err.append(exc)
            watch_ready.set()

    with _TcpLatencyProxy(parsed.hostname or "127.0.0.1", parsed.port, one_way_s=0.005) as proxy:
        proxy_url = f"ws://127.0.0.1:{proxy.port}"
        with _chrome_page(tmp_path) as cdp:
            cdp.call("Page.navigate", url=f"{app_url}/?robot={proxy_url}")
            cdp.until("!!(window.dog1 && window.dog1.state.limits)", 20, "app start")
            cdp.until(
                "window.dog1.state.link && window.dog1.state.link.connected && window.dog1.state.link.driver"
                " && window.dog1.state.telemetryCount >= 3 && window.dog1.state.telemetry.mode === 'idle'",
                20,
                "connected as driver through proxy",
            )
            cdp.call("Page.bringToFront")
            cdp.call("Emulation.setFocusEmulationEnabled", enabled=True)
            watcher = threading.Thread(target=_watch_sim, daemon=True)
            watcher.start()
            assert watch_ready.wait(timeout=5.0), "ground-truth viewer did not connect"
            assert not watch_err, watch_err
            try:
                # --- Part 1 (NEON-R25-2): Stale-telemetry abort during Holding resume ---
                cdp.eval("document.getElementById('arm').click()")
                cdp.until("window.dog1.state.telemetry.mode === 'active' && window.dog1.arm.state === 'on'",
                          5, "initial active")
                assert cdp.eval("window.dog1.state.allowDisarmSend") is True
                cdp.eval("(() => { const g = document.getElementById('gait'); g.value = 'trot'; g.dispatchEvent(new Event('change')); })()")
                # Hold uplink > COMMAND_TIMEOUT_MS + SimRobot MAX_LAG_S (0.30 + 0.25 = 0.55 s) so real SimServer enters Holding cleanly even under CPU load.
                proxy.hold_uplink(0.75)
                cdp.until("window.dog1.state.telemetry.mode === 'holding'", 5, "real SimServer entered Holding")
                assert cdp.eval("window.dog1.state.allowDisarmSend") is True
                first_active_1 = mode_transitions.index("active")

                # Hold downlink so telemetry ages past 500 ms right after we start Holding resume.
                proxy.hold_downlink(0.95)
                time.sleep(0.38)
                cdp.eval("document.getElementById('arm').click()")
                assert cdp.eval("window.dog1.arm.state") == "resuming"
                _key_event(cdp, "keyDown", "w", "KeyW", 87, "w")
                cdp.until(
                    "window.dog1.arm.state === 'off' && window.dog1.state.armUnconfirmed === true",
                    2.0,
                    "stale Holding resume aborted cleanly",
                )
                snap1 = cdp.eval("""({
                  arm: window.dog1.arm.state,
                  allowDisarmSend: window.dog1.state.allowDisarmSend,
                  armUnconfirmed: window.dog1.state.armUnconfirmed,
                  sent: window.dog1.state.link.sent,
                  readout: document.getElementById('drive-readout').textContent,
                })""")
                assert snap1["arm"] == "off", snap1
                assert snap1["allowDisarmSend"] is False, snap1
                assert snap1["armUnconfirmed"] is True, snap1
                assert "Arm not confirmed: telemetry lost" in snap1["readout"], snap1
                time.sleep(0.25)
                assert cdp.eval("window.dog1.state.link.sent") == snap1["sent"], (
                    "NEON-R25-2: Chrome kept streaming commands after stale Holding resume abort"
                )
                _key_event(cdp, "keyUp", "w", "KeyW", 87)
                # Wait for downlink to release and SimServer to settle in Holding (never Idle, never blind Active).
                cdp.until(
                    "performance.now() - window.dog1.state.telemetryAt < 200 && window.dog1.state.telemetry.mode === 'holding'",
                    4.0,
                    "SimServer settled cleanly in Holding",
                )
                assert "idle" not in mode_transitions[first_active_1:], (
                    f"NEON-R25-2: stale Holding resume dropped SimServer to Idle: {mode_transitions}"
                )
                # Explicit Disarm back to Idle before Part 2.
                cdp.eval("document.getElementById('disarm').click()")
                cdp.until("window.dog1.state.telemetry.mode === 'idle'", 5, "idle before part 2")

                # --- Part 2 (OPUS-R26-1 / CARBON-R25-2): Lagging pre-arm Idle during 750 ms downlink hold ---
                # Attempt to click Arm #2 the instant any pre-arm Idle frame arrives after armConfirm
                # pauses into awaitingSync: #arm MUST remain disabled (making the enable:false prelude
                # race impossible!) and real SimServer must NEVER drop to limp Idle.
                mode_transitions.clear()
                cdp.eval("""(() => {
                  window.__r26Race = { preArmIdleSeen: 0, armWasDisabled: true, enteredArming: false, liveState: null };
                  window.dog1.state.link.addEventListener('telemetry', (e) => {
                    const r = window.__r26Race;
                    if (e.detail.mode === 'idle' && window.dog1.state.armUnconfirmed && window.dog1.arm.state === 'off') {
                      r.preArmIdleSeen += 1;
                      if (!document.getElementById('arm').disabled) r.armWasDisabled = false;
                      document.getElementById('arm').click();
                      if (window.dog1.arm.state === 'arming') r.enteredArming = true;
                    } else if (r.liveState === null && (e.detail.mode === 'active' || e.detail.mode === 'holding')) {
                      r.liveState = { mode: e.detail.mode, arm: window.dog1.arm.state, notice: window.dog1.state.armNotice };
                    }
                  });
                })()""")
                proxy.hold_downlink(0.75)
                cdp.eval("document.getElementById('arm').click()")
                cdp.until("window.__r26Race.liveState !== null", 4.0, "delayed Active/Holding arrived after downlink hold")
                time.sleep(0.35)
                race = cdp.eval("window.__r26Race")
                assert race["armWasDisabled"] is True, race
                assert race["enteredArming"] is False, race
                assert "active" in mode_transitions, mode_transitions
                first_active_2 = mode_transitions.index("active")
                assert "idle" not in mode_transitions[first_active_2:], (
                    f"OPUS-R26-1: lagging pre-arm Idle re-press dropped SimServer limp to Idle: {mode_transitions}"
                )
            finally:
                stop_watch.set()
                watcher.join(timeout=5.0)
                cdp.eval("document.getElementById('disarm').click()")
                cdp.until("window.dog1.state.telemetry.mode === 'idle'", 5, "idle after cleanup")


@pytest.mark.skipif(CHROME is None, reason="no Chrome or Chromium found (set DOG1_CHROME)")
def test_r27_cdp_normal_age_holding_resume_outage_and_high_rtt_arm_never_drop_or_walk_blind(sim_url, app_url, tmp_path):
    """Council R27 (CARBON-R26-1 & OPUS-R26-1) end-to-end on real Chromium + real SimServer:
    (1) CARBON-R26-1: Holding -> Active resume clicked at normal 0-20 ms fresh telemetry age (no
        pre-aging sleep!) right as downlink stalls with KeyW held MUST pause locally via
        armConfirm(pendingMode='holding'), stop streaming enable:true+vx, and let SimServer
        settle cleanly in Holding (ZERO blind walking past outage, ZERO Idle collapse).
    (2) OPUS-R26-1: Through a real 700 ms RTT (350 ms one-way) TCP latency proxy where continuous
        50 Hz lagging pre-arm Idle frames stream past arm_confirm_ms (500 ms), the app pauses
        behind awaitingSync with #arm DISABLED, ignores repeated Arm re-presses, emits ZERO
        enable:false prelude frames, and never drops the standing SimServer limp to Idle."""
    from websockets.sync.client import connect as ws_connect

    parsed = urlparse(sim_url)
    stop_watch = threading.Event()
    mode_transitions: list[str] = []
    watch_ready = threading.Event()
    watch_err: list[BaseException] = []

    def _watch_sim():
        try:
            with ws_connect(f"{sim_url}/control", max_size=None) as ws:
                hello = json.loads(ws.recv(timeout=5))
                assert hello["type"] == "hello" and hello["driver"] is False, hello
                watch_ready.set()
                while not stop_watch.is_set():
                    try:
                        msg = json.loads(ws.recv(timeout=0.1))
                    except TimeoutError:
                        continue
                    if msg.get("type") == "telemetry":
                        m = msg["mode"]
                        if not mode_transitions or mode_transitions[-1] != m:
                            mode_transitions.append(m)
        except BaseException as exc:
            watch_err.append(exc)
            watch_ready.set()

    # --- Part 1 (CARBON-R26-1): Normal 0-20 ms telemetry-age Holding resume + downlink outage ---
    watcher = None
    try:
        with _TcpLatencyProxy(parsed.hostname or "127.0.0.1", parsed.port, one_way_s=0.005) as proxy:
            proxy_url = f"ws://127.0.0.1:{proxy.port}"
            with _chrome_page(tmp_path / "p1") as cdp:
                cdp.call("Page.navigate", url=f"{app_url}/?robot={proxy_url}")
                cdp.until("!!(window.dog1 && window.dog1.state.limits)", 20, "app start p1")
                cdp.until(
                    "window.dog1.state.link && window.dog1.state.link.connected && window.dog1.state.link.driver"
                    " && window.dog1.state.telemetryCount >= 3 && window.dog1.state.telemetry.mode === 'idle'",
                    20,
                    "connected as driver p1",
                )
                cdp.call("Page.bringToFront")
                cdp.call("Emulation.setFocusEmulationEnabled", enabled=True)
                watcher = threading.Thread(target=_watch_sim, daemon=True)
                watcher.start()
                assert watch_ready.wait(timeout=5.0), "ground-truth viewer did not connect"
                assert not watch_err, watch_err
                try:
                    cdp.eval("document.getElementById('arm').click()")
                    cdp.until("window.dog1.state.telemetry.mode === 'active' && window.dog1.arm.state === 'on'",
                              5, "initial active p1")
                    cdp.eval("(() => { const g = document.getElementById('gait'); g.value = 'trot'; g.dispatchEvent(new Event('change')); })()")
                    proxy.hold_uplink(0.75)
                    cdp.until("window.dog1.state.telemetry.mode === 'holding'", 5, "SimServer entered Holding p1")
                    first_active_1 = mode_transitions.index("active")

                    # Normal fresh 0-20 ms telemetry age: NO pre-aging sleep!
                    age_ms = cdp.eval("performance.now() - window.dog1.state.telemetryAt")
                    assert age_ms < 100, f"expected fresh normal-age telemetry, got {age_ms} ms"
                    cdp.eval("document.getElementById('arm').click()")
                    proxy.hold_downlink(1.25)
                    _key_event(cdp, "keyDown", "w", "KeyW", 87, "w")

                    # Wait for armConfirm(pendingMode='holding') to pause cleanly on stale/unacked Holding!
                    cdp.until(
                        "window.dog1.arm.state === 'off' && window.dog1.state.awaitingSync !== null",
                        2.5,
                        "CARBON-R26-1: normal-age Holding resume paused cleanly on downlink stall",
                    )
                    snap = cdp.eval("""({
                      arm: window.dog1.arm.state,
                      allowDisarmSend: window.dog1.state.allowDisarmSend,
                      sent: window.dog1.state.link.sent,
                      syncSent: window.dog1.state.link.syncSent,
                      armDisabled: document.getElementById('arm').disabled,
                      readout: document.getElementById('drive-readout').textContent,
                    })""")
                    assert snap["arm"] == "off", snap
                    assert snap["allowDisarmSend"] is False, snap
                    assert snap["armDisabled"] is True, snap
                    assert snap["syncSent"] >= 1, snap
                    time.sleep(0.35)
                    assert cdp.eval("window.dog1.state.link.sent") == snap["sent"], (
                        "CARBON-R26-1: Chrome kept streaming enable:true + vx blindly past Holding resume outage!"
                    )
                    _key_event(cdp, "keyUp", "w", "KeyW", 87)
                    # Downlink recovers: SimServer MUST have settled in Holding (never blind Active, never Idle).
                    cdp.until(
                        "performance.now() - window.dog1.state.telemetryAt < 200 && window.dog1.state.telemetry.mode === 'holding'",
                        4.0,
                        "SimServer settled cleanly in Holding after normal-age resume stall",
                    )
                    assert "idle" not in mode_transitions[first_active_1:], (
                        f"CARBON-R26-1: dropped SimServer to Idle: {mode_transitions}"
                    )
                finally:
                    cdp.eval("document.getElementById('disarm').click()")
                    cdp.until("window.dog1.state.telemetry.mode === 'idle'", 5, "idle cleanup p1")

        # --- Part 2 (OPUS-R26-1): Real 700 ms RTT (350 ms one-way) proxy + repeated Arm re-presses ---
        mode_transitions.clear()
        with _TcpLatencyProxy(parsed.hostname or "127.0.0.1", parsed.port, one_way_s=0.35) as slow_proxy:
            slow_url = f"ws://127.0.0.1:{slow_proxy.port}"
            with _chrome_page(tmp_path / "p2") as cdp:
                cdp.call("Page.navigate", url=f"{app_url}/?robot={slow_url}")
                cdp.until("!!(window.dog1 && window.dog1.state.limits)", 20, "app start p2")
                cdp.until(
                    "window.dog1.state.link && window.dog1.state.link.connected && window.dog1.state.link.driver"
                    " && window.dog1.state.telemetryCount >= 3 && window.dog1.state.telemetry.mode === 'idle'",
                    20,
                    "connected as driver over 700 ms RTT proxy",
                )
                try:
                    cdp.eval("""(() => {
                      window.__opusR26 = { sawWaiting: false, repressAttempts: 0, armEnabledWhileWaiting: false };
                      window.dog1.state.link.addEventListener('telemetry', (e) => {
                        const s = window.__opusR26;
                        if (e.detail.mode === 'idle' && window.dog1.state.awaitingSync !== null) {
                          s.sawWaiting = true;
                          s.repressAttempts += 1;
                          if (!document.getElementById('arm').disabled) s.armEnabledWhileWaiting = true;
                          document.getElementById('arm').click();
                        }
                      });
                    })()""")
                    cdp.eval("document.getElementById('arm').click()")
                    # Wait for delayed Active/Holding over 700 ms RTT + watchdog settle.
                    cdp.until(
                        "window.dog1.state.telemetry && (window.dog1.state.telemetry.mode === 'active' || window.dog1.state.telemetry.mode === 'holding')",
                        5.0,
                        "OPUS-R26-1: delayed Active/Holding over 700 ms RTT",
                    )
                    time.sleep(0.9)
                    res = cdp.eval("window.__opusR26")
                    assert not watch_err, watch_err
                    assert res["sawWaiting"] is True and res["repressAttempts"] >= 1, res
                    assert res["armEnabledWhileWaiting"] is False, res
                    assert "active" in mode_transitions, f"SimServer never armed over 700 ms RTT: {mode_transitions}"
                    first_active_2 = mode_transitions.index("active")
                    assert "idle" not in mode_transitions[first_active_2:], (
                        f"OPUS-R26-1 REGRESSION over real 700 ms RTT proxy: limp drop to Idle! {mode_transitions}, {res}"
                    )
                finally:
                    cdp.eval("document.getElementById('disarm').click()")
                    cdp.until("window.dog1.state.telemetry.mode === 'idle'", 8, "idle cleanup p2")
    finally:
        stop_watch.set()
        if watcher is not None:
            watcher.join(timeout=5.0)


@pytest.mark.skipif(CHROME is None, reason="no Chrome or Chromium found (set DOG1_CHROME)")
def test_r28_cdp_active_resume_outage_and_disarm_rearm_over_700ms_rtt_on_real_sim(sim_url, app_url, tmp_path):
    """Council R28 (NEON-R27-1 + CARBON-R27-2 + OPUS-R27-1 + CARBON-R27-1 + NEON-R27-2) on real
    Chromium + real SimServer:
    (1) NEON-R27-1 / CARBON-R27-2: Resuming via arm.arm('active') from paused Active telemetry
        (reconnecting/late-stall banner while mode === 'active', arm.state === 'off') arms
        state.armConfirm(pendingMode='holding') and pauses cleanly on downlink outage with KeyW
        held (ZERO blind enable:true + vx streaming past outage!).
    (2) OPUS-R27-1 / CARBON-R27-1 / NEON-R27-2: Over a real 700 ms RTT (350 ms one-way) proxy,
        clicking Disarm while lagging Idle telemetry is still on screen (during armConfirm/awaitingSync)
        latches localDisarmPending + localDisarmSeq, keeps #arm disabled across lagging pre-Disarm
        Idle/Active frames, keeps #drive-readout 'disarmed', unlocks #arm only on causal post-Disarm
        Idle, and cleanly re-arms with ZERO uncommanded limp drops!"""
    from websockets.sync.client import connect as ws_connect

    parsed = urlparse(sim_url)
    stop_watch = threading.Event()
    mode_transitions: list[str] = []
    watch_ready = threading.Event()
    watch_err: list[BaseException] = []

    def _watch_sim():
        try:
            with ws_connect(f"{sim_url}/control", max_size=None) as ws:
                hello = json.loads(ws.recv(timeout=5))
                assert hello["type"] == "hello" and hello["driver"] is False, hello
                watch_ready.set()
                while not stop_watch.is_set():
                    try:
                        msg = json.loads(ws.recv(timeout=0.1))
                    except TimeoutError:
                        continue
                    if msg.get("type") == "telemetry":
                        m = msg["mode"]
                        if not mode_transitions or mode_transitions[-1] != m:
                            mode_transitions.append(m)
        except BaseException as exc:
            watch_err.append(exc)
            watch_ready.set()

    watcher = None
    try:
        # --- Part 1 (NEON-R27-1 / CARBON-R27-2): arm.arm('active') + KeyW + downlink stall -> 0 blind drive ---
        with _TcpLatencyProxy(parsed.hostname or "127.0.0.1", parsed.port, one_way_s=0.005) as proxy:
            proxy_url = f"ws://127.0.0.1:{proxy.port}"
            with _chrome_page(tmp_path / "r28_p1") as cdp:
                cdp.call("Page.navigate", url=f"{app_url}/?robot={proxy_url}")
                cdp.until("!!(window.dog1 && window.dog1.state.limits)", 20, "app start r28 p1")
                cdp.until(
                    "window.dog1.state.link && window.dog1.state.link.connected && window.dog1.state.link.driver"
                    " && window.dog1.state.telemetryCount >= 3 && window.dog1.state.telemetry.mode === 'idle'",
                    20,
                    "connected as driver r28 p1",
                )
                cdp.call("Page.bringToFront")
                cdp.call("Emulation.setFocusEmulationEnabled", enabled=True)
                watcher = threading.Thread(target=_watch_sim, daemon=True)
                watcher.start()
                assert watch_ready.wait(timeout=5.0), "ground-truth viewer did not connect"
                assert not watch_err, watch_err
                try:
                    # Trigger a brief downlink hold on Arm (620 ms: > 500 ms stale pause, < 500+300 ms Holding watchdog)
                    # and click Arm synchronously on the first delayed Active frame (arm.arm("active")) while holding W!
                    cdp.eval("""(() => {
                      window.__r28ActiveResume = { triggered: false, modeAtClick: null, armStateAfterClick: null };
                      window.dog1.state.link.addEventListener('telemetry', (e) => {
                        const r = window.__r28ActiveResume;
                        if (!r.triggered && e.detail.mode === 'active' && window.dog1.arm.state === 'off' && !document.getElementById('arm').disabled) {
                          r.triggered = true;
                          r.modeAtClick = e.detail.mode;
                          const g = document.getElementById('gait');
                          g.value = 'trot';
                          g.dispatchEvent(new Event('change'));
                          document.getElementById('arm').click();
                          r.armStateAfterClick = window.dog1.arm.state;
                        }
                      });
                    })()""")
                    proxy.hold_downlink(0.62)
                    # Arm the 1.35 s downlink stall deterministically inside the proxy BEFORE
                    # releasing Arm #1: as soon as the 620 ms hold delivers the delayed 'active'
                    # frame and Chrome sends Tick 1 (enable:true) of arm.arm('active'), the proxy
                    # engages the 1.35 s downlink hold BEFORE forwarding Tick 1 to SimServer, so
                    # causal Active(ack >= armStartSeq) can never race ahead of the stall!
                    proxy.arm_downlink_hold_on_next_enable_after_release(1.35)
                    cdp.eval("document.getElementById('arm').click()")
                    assert proxy.wait_armed_hold_triggered(timeout=4.0), (
                        "late-stall paused Active did not trigger arm.arm('active') enable:true command"
                    )
                    _key_event(cdp, "keyDown", "w", "KeyW", 87, "w")
                    cdp.until("window.__r28ActiveResume.triggered === true", 2.0,
                              "late-stall paused Active triggered arm.arm('active')")
                    ar = cdp.eval("window.__r28ActiveResume")
                    assert ar["modeAtClick"] == "active" and ar["armStateAfterClick"] == "resuming", ar
                    first_active_1 = mode_transitions.index("active")

                    cdp.until(
                        "window.dog1.arm.state === 'off' && window.dog1.state.awaitingSync !== null",
                        2.5,
                        "NEON-R27-1: arm.arm('active') paused cleanly on downlink stall",
                    )
                    snap = cdp.eval("""({
                      arm: window.dog1.arm.state,
                      allowDisarmSend: window.dog1.state.allowDisarmSend,
                      sent: window.dog1.state.link.sent,
                      syncSent: window.dog1.state.link.syncSent,
                      armDisabled: document.getElementById('arm').disabled,
                    })""")
                    assert snap["arm"] == "off" and snap["allowDisarmSend"] is False, snap
                    assert snap["armDisabled"] is True and snap["syncSent"] >= 1, snap
                    time.sleep(0.35)
                    assert cdp.eval("window.dog1.state.link.sent") == snap["sent"], (
                        "NEON-R27-1 / CARBON-R27-2: Chrome kept streaming blind enable:true+vx after arm.arm('active') stall!"
                    )
                    _key_event(cdp, "keyUp", "w", "KeyW", 87)
                    cdp.until(
                        "performance.now() - window.dog1.state.telemetryAt < 200 && window.dog1.state.telemetry.mode === 'holding'",
                        4.0,
                        "SimServer settled cleanly in Holding",
                    )
                    assert "idle" not in mode_transitions[first_active_1:], (
                        f"NEON-R27-1: active-resume stall dropped SimServer limp to Idle: {mode_transitions}"
                    )
                finally:
                    cdp.eval("document.getElementById('disarm').click()")
                    cdp.until("window.dog1.state.telemetry.mode === 'idle' && !window.dog1.state.localDisarmPending",
                              5, "idle cleanup r28 p1")

        # --- Part 2 (OPUS-R27-1 / CARBON-R27-1 / NEON-R27-2): Disarm during lagging Idle -> re-Arm over 700 ms RTT ---
        mode_transitions.clear()
        with _TcpLatencyProxy(parsed.hostname or "127.0.0.1", parsed.port, one_way_s=0.35) as slow_proxy:
            slow_url = f"ws://127.0.0.1:{slow_proxy.port}"
            with _chrome_page(tmp_path / "r28_p2") as cdp:
                cdp.call("Page.navigate", url=f"{app_url}/?robot={slow_url}")
                cdp.until("!!(window.dog1 && window.dog1.state.limits)", 20, "app start r28 p2")
                cdp.until(
                    "window.dog1.state.link && window.dog1.state.link.connected && window.dog1.state.link.driver"
                    " && window.dog1.state.telemetryCount >= 3 && window.dog1.state.telemetry.mode === 'idle'",
                    20,
                    "connected over 700 ms RTT r28 p2",
                )
                try:
                    cdp.eval("""(() => {
                      window.__r28 = { sawActiveWhileDisarmPending: false, armEnabledEarly: false, readoutWrong: false };
                      window.dog1.state.link.addEventListener('telemetry', (e) => {
                        const s = window.__r28;
                        if (window.dog1.state.localDisarmPending) {
                          if (!document.getElementById('arm').disabled) s.armEnabledEarly = true;
                          if (e.detail.mode === 'active' || e.detail.mode === 'holding') {
                            s.sawActiveWhileDisarmPending = true;
                            if (!document.getElementById('drive-readout').textContent.startsWith('disarmed')) {
                              s.readoutWrong = true;
                            }
                          }
                        }
                      });
                    })()""")
                    # Arm #1, wait 450 ms (robot has armed or is arming, browser STILL sees lagging Idle!), click Disarm!
                    cdp.eval("document.getElementById('arm').click()")
                    time.sleep(0.55)
                    disarm_snap = cdp.eval("""(() => {
                      const beforeMode = window.dog1.state.telemetry.mode;
                      document.getElementById('disarm').click();
                      return {
                        beforeMode,
                        localDisarmPending: window.dog1.state.localDisarmPending,
                        localDisarmSeq: window.dog1.state.localDisarmSeq,
                        armDisabled: document.getElementById('arm').disabled,
                      };
                    })()""")
                    assert disarm_snap["beforeMode"] == "idle", disarm_snap
                    assert disarm_snap["localDisarmPending"] is True, disarm_snap
                    assert isinstance(disarm_snap["localDisarmSeq"], int) and disarm_snap["localDisarmSeq"] > 0, disarm_snap
                    assert disarm_snap["armDisabled"] is True, disarm_snap

                    # Wait until causal post-disarm Idle unlocks #arm cleanly.
                    cdp.until(
                        "!window.dog1.state.localDisarmPending && !document.getElementById('arm').disabled",
                        6.0,
                        "causal post-disarm Idle unlocked #arm over 700 ms RTT",
                    )
                    # Clear mode_transitions and re-Arm #2 immediately -> ZERO uncommanded limp drops!
                    mode_transitions.clear()
                    cdp.eval("document.getElementById('arm').click()")
                    cdp.until(
                        "window.dog1.state.telemetry && (window.dog1.state.telemetry.mode === 'active' || window.dog1.state.telemetry.mode === 'holding')",
                        6.0,
                        "re-Arm #2 confirmed over 700 ms RTT",
                    )
                    time.sleep(0.9)
                    res = cdp.eval("window.__r28")
                    assert not watch_err, watch_err
                    assert res["armEnabledEarly"] is False, res
                    assert res["readoutWrong"] is False, res
                    assert "active" in mode_transitions, f"re-Arm #2 never reached Active: {mode_transitions}"
                    first_active_2 = mode_transitions.index("active")
                    assert "idle" not in mode_transitions[first_active_2:], (
                        f"OPUS-R27-1 REGRESSION over real 700 ms RTT: re-Arm #2 dropped limp to Idle! {mode_transitions}"
                    )
                finally:
                    cdp.eval("document.getElementById('disarm').click()")
                    cdp.until("window.dog1.state.telemetry.mode === 'idle' && !window.dog1.state.localDisarmPending",
                              8, "idle cleanup r28 p2")
    finally:
        stop_watch.set()
        if watcher is not None:
            watcher.join(timeout=5.0)


@pytest.mark.skipif(CHROME is None, reason="no Chrome or Chromium found (set DOG1_CHROME)")
def test_r29_cdp_unstarted_prelude_active_resume_outage_holding_and_honest_readout(sim_url, app_url, tmp_path):
    """Council R29 (NEON-R28-2 + CARBON-R28-2 + OPUS-R28-2) end-to-end on real Chromium + real SimServer:
    (1) When Active telemetry arrives during an unstarted 'arming' prelude (arm.state === 'arming'
        && arm.count === arm.low), the app transitions to 'resuming' (never 'on' with armConfirm=null),
        emits a rising resume edge (resuming Holding -> Active if SimServer timed out on the wire),
        and pauses cleanly with 0 blind drive commands if downlink dies while KeyW is held.
    (2) During an unconfirmed Disarm while hardware telemetry is still Active/Holding, #drive-readout
        honestly appends 'Disarm not confirmed: robot still Active/Holding' until causal Idle."""
    from websockets.sync.client import connect as ws_connect

    parsed = urlparse(sim_url)
    stop_watch = threading.Event()
    mode_transitions: list[str] = []
    watch_ready = threading.Event()
    watch_err: list[BaseException] = []

    def _watch_sim():
        try:
            with ws_connect(f"{sim_url}/control", max_size=None) as ws:
                hello = json.loads(ws.recv(timeout=5))
                assert hello["type"] == "hello" and hello["driver"] is False, hello
                watch_ready.set()
                while not stop_watch.is_set():
                    try:
                        msg = json.loads(ws.recv(timeout=0.1))
                    except TimeoutError:
                        continue
                    if msg.get("type") == "telemetry":
                        m = msg["mode"]
                        if not mode_transitions or mode_transitions[-1] != m:
                            mode_transitions.append(m)
        except BaseException as exc:
            watch_err.append(exc)
            watch_ready.set()

    watcher = None
    try:
        # Part 1: Unstarted "arming" prelude + Active telemetry -> "resuming" + causal armConfirm
        # pauses cleanly under dead downlink (0 blind drive commands!) and resumes Holding on live link!
        with _TcpLatencyProxy(parsed.hostname or "127.0.0.1", parsed.port, one_way_s=0.005) as proxy:
            proxy_url = f"ws://127.0.0.1:{proxy.port}"
            with _chrome_page(tmp_path / "r29_p1") as cdp:
                cdp.call("Page.navigate", url=f"{app_url}/?robot={proxy_url}")
                cdp.until("!!(window.dog1 && window.dog1.state.limits)", 20, "app start r29 p1")
                cdp.until(
                    "window.dog1.state.link && window.dog1.state.link.connected && window.dog1.state.link.driver"
                    " && window.dog1.state.telemetryCount >= 3 && window.dog1.state.telemetry.mode === 'idle'",
                    20,
                    "connected as driver r29 p1",
                )
                cdp.call("Page.bringToFront")
                cdp.call("Emulation.setFocusEmulationEnabled", enabled=True)
                watcher = threading.Thread(target=_watch_sim, daemon=True)
                watcher.start()
                assert watch_ready.wait(timeout=5.0), "ground-truth viewer did not connect"
                assert not watch_err, watch_err
                try:
                    # (a) Put SimServer into Active, then inject an unstarted 'arming' prelude
                    #     (arm.state === 'arming', count === low) synchronously right before an Active
                    #     telemetry event fires -> adoptHolding() MUST route through 'resuming' +
                    #     causal armConfirm, and killing downlink while KeyW is held MUST pause with
                    #     0 blind drive commands!
                    cdp.eval("document.getElementById('arm').click()")
                    cdp.until("window.dog1.state.telemetry.mode === 'active' && window.dog1.arm.state === 'on'",
                              5, "initial active r29")
                    first_active = mode_transitions.index("active")
                    prelude_snap = cdp.eval("""(() => {
                      const g = document.getElementById('gait');
                      g.value = 'trot';
                      g.dispatchEvent(new Event('change'));
                      window.dog1.arm.disarm();
                      window.dog1.state.armConfirm = null;
                      window.dog1.state.armStartSeq = null;
                      window.dog1.state.armConfirmedAck = false;
                      window.dog1.arm.arm('idle');
                      const beforeState = window.dog1.arm.state;
                      const beforeCount = window.dog1.arm.count;
                      const activeFrame = { ...window.dog1.state.telemetry, mode: 'active' };
                      window.dog1.state.link.dispatchEvent(new CustomEvent('telemetry', { detail: activeFrame }));
                      return {
                        beforeState,
                        beforeCount,
                        afterState: window.dog1.arm.state,
                        allowDisarmSend: window.dog1.state.allowDisarmSend,
                      };
                    })()""")
                    assert prelude_snap["beforeState"] == "arming" and prelude_snap["beforeCount"] == 2, prelude_snap
                    assert prelude_snap["afterState"] == "resuming", prelude_snap
                    assert prelude_snap["allowDisarmSend"] is False, prelude_snap

                    # Kill downlink while KeyW is held -> MUST pause via armConfirm with 0 blind drive!
                    proxy.hold_downlink(1.35)
                    _key_event(cdp, "keyDown", "w", "KeyW", 87, "w")
                    cdp.until(
                        "window.dog1.arm.state === 'off' && window.dog1.state.awaitingSync !== null",
                        2.5,
                        "NEON-R28-2: unstarted prelude Active paused cleanly on downlink stall",
                    )
                    snap = cdp.eval("({ sent: window.dog1.state.link.sent, syncSent: window.dog1.state.link.syncSent })")
                    assert snap["syncSent"] >= 1, snap
                    time.sleep(0.35)
                    assert cdp.eval("window.dog1.state.link.sent") == snap["sent"], (
                        "NEON-R28-2 / CARBON-R28-2: Chrome streamed blind commands after unstarted-prelude Active stall!"
                    )
                    _key_event(cdp, "keyUp", "w", "KeyW", 87)
                    cdp.until(
                        "performance.now() - window.dog1.state.telemetryAt < 200 && window.dog1.state.telemetry.mode === 'holding'",
                        4.0,
                        "SimServer settled cleanly in Holding",
                    )
                    assert "idle" not in mode_transitions[first_active:], (
                        f"NEON-R28-2: dropped SimServer limp to Idle: {mode_transitions}"
                    )

                    # (b) Holding race: while SimServer is genuinely Holding, inject an unstarted 'arming'
                    #     prelude and deliver an Active frame (simulating Active -> Holding timeout on wire).
                    #     adoptHolding()'s rising resume edge MUST resume real SimServer from Holding -> Active!
                    cdp.eval("""(() => {
                      window.dog1.arm.disarm();
                      window.dog1.state.armConfirm = null;
                      window.dog1.state.awaitingSync = null;
                      window.dog1.state.armUnconfirmed = false;
                      window.dog1.arm.arm('idle');
                      const fakeActive = { ...window.dog1.state.telemetry, mode: 'active' };
                      window.dog1.state.link.dispatchEvent(new CustomEvent('telemetry', { detail: fakeActive }));
                    })()""")
                    assert cdp.eval("window.dog1.arm.state") == "resuming"
                    cdp.until(
                        "window.dog1.state.telemetry.mode === 'active' && window.dog1.arm.state === 'on' && window.dog1.state.armConfirm === null",
                        3.0,
                        "NEON-R28-2 / CARBON-R28-2: adoptHolding rising resume edge resumed real SimServer Holding -> Active",
                    )

                    # (c) OPUS-R28-2: Disarm during uplink stall while SimServer stays Active -> honest #drive-readout!
                    proxy.hold_uplink(0.65)
                    cdp.eval("document.getElementById('disarm').click()")
                    readout_active = cdp.eval("document.getElementById('drive-readout').textContent")
                    assert readout_active.startswith("disarmed") and "Disarm not confirmed: robot still Active" in readout_active, (
                        f"OPUS-R28-2: readout did not warn robot still Active: {readout_active!r}"
                    )
                    cdp.until(
                        "window.dog1.state.telemetry.mode === 'holding'",
                        2.0,
                        "SimServer entered Holding while uplink held",
                    )
                    readout_holding = cdp.eval("document.getElementById('drive-readout').textContent")
                    assert readout_holding.startswith("disarmed") and "Disarm not confirmed: robot still Holding" in readout_holding, (
                        f"OPUS-R28-2: readout did not warn robot still Holding: {readout_holding!r}"
                    )
                finally:
                    cdp.eval("document.getElementById('disarm').click()")
                    cdp.until("window.dog1.state.telemetry.mode === 'idle' && !window.dog1.state.localDisarmPending",
                              5, "idle cleanup r29 p1")
    finally:
        stop_watch.set()
        if watcher is not None:
            watcher.join(timeout=5.0)
