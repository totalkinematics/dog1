import test from "node:test";
import assert from "node:assert/strict";
import { execFileSync, spawn } from "node:child_process";
import { readFileSync } from "node:fs";
import { request as httpRequest } from "node:http";

import {
  ArmSequencer, applyDriveKeyDown, applyDriveKeyUp, armPoseBand, buildCommand, buildSync, driveFromGamepad,
  driveFromKeys, gamepadActive, jointPoseAllowed, mradPoseAllowedF32, parseMessage, quantizeAllowedLegPose,
} from "../src/protocol.js";
import { RobotLink } from "../src/robot.js";
import { parsePort, startServer } from "../serve.mjs";

const L = JSON.parse(readFileSync(new URL("../src/limits.json", import.meta.url), "utf8"));
const rad = (d) => (d * Math.PI) / 180;

test("joint limits match the Python definition on known poses", () => {
  assert.equal(jointPoseAllowed(L, "front", [0, 0, 0]), true);
  assert.equal(jointPoseAllowed(L, "rear", [0, 0, 0]), true);
  assert.equal(jointPoseAllowed(L, "front", [rad(29), 0, 0]), true);
  assert.equal(jointPoseAllowed(L, "front", [rad(31), 0, 0]), false);
  assert.equal(jointPoseAllowed(L, "front", [0, rad(-30), rad(-30)]), false);  // D19 toward centre
  assert.equal(jointPoseAllowed(L, "rear", [0, rad(-30), rad(-30)]), true);
  assert.equal(jointPoseAllowed(L, "rear", [0, rad(30), rad(30)]), false);
  assert.equal(jointPoseAllowed(L, "front", [0, rad(-60), rad(60)]), false);  // crossed cranks
  assert.equal(jointPoseAllowed(L, "front", [NaN, 0, 0]), false);
  assert.equal(mradPoseAllowedF32(L, "front", 0, 0, 0), true);
  assert.equal(mradPoseAllowedF32(L, "front", 0, -1047, 1047), false);  // crossed cranks spread limit (f32)
  assert.equal(mradPoseAllowedF32(L, "front", 0.5, 0, 0), false);  // non-integer mrad rejected
});

test("commands are clamped and complete", () => {
  const c = buildCommand(L, { enable: true, gait: "trot", vx: 1e6, vy: -1e6, wz: NaN, joints: [1, 2] });
  assert.equal(c.type, "command");
  assert.equal(c.enable, true);
  assert.equal(c.clear_fault, false);
  assert.equal(c.gait, "trot");
  const expectedDiag = L.speed_max_mm_s / Math.SQRT2;
  assert.ok(Math.abs(c.vx - expectedDiag) < 1e-9, `expected diag vx=${expectedDiag}, got ${c.vx}`);
  assert.ok(Math.abs(c.vy + expectedDiag) < 1e-9, `expected diag vy=${-expectedDiag}, got ${c.vy}`);
  assert.ok(Math.hypot(c.vx, c.vy) <= L.speed_max_mm_s + 1e-9);
  assert.equal(c.wz, 0);
  assert.equal(buildCommand(L, { gait: "trot", wz: 1e6 }).wz, L.yaw_rate_max_rad_s);
  assert.equal(buildCommand(L, { gait: "trot", wz: -1e6 }).wz, -L.yaw_rate_max_rad_s);
  assert.deepEqual(c.joints, new Array(12).fill(0));
  assert.equal(buildCommand(L, { enable: "yes", gait: "fly" }).enable, false);
  assert.equal(buildCommand(L, { gait: "fly" }).gait, "stand");
});

test("R16 M1: buildCommand caps combined planar speed vector hypot(vx, vy) <= speed_max_mm_s", () => {
  const vmax = L.speed_max_mm_s;
  // Diagonal (600, 600, 1) scales proportionally onto the 600 mm/s disk.
  const diag = buildCommand(L, { enable: true, gait: "trot", vx: vmax, vy: vmax, wz: L.yaw_rate_max_rad_s });
  assert.ok(Math.hypot(diag.vx, diag.vy) <= vmax + 1e-9);
  assert.ok(Math.abs(diag.vx - vmax / Math.SQRT2) < 1e-9);
  assert.ok(Math.abs(diag.vy - vmax / Math.SQRT2) < 1e-9);
  assert.equal(diag.wz, L.yaw_rate_max_rad_s);

  // Axis-aligned clamping remains exact (including 1 mm/s overspeed boundary).
  const ax = buildCommand(L, { gait: "trot", vx: 1e6, vy: 0 });
  assert.equal(ax.vx, vmax);
  assert.equal(ax.vy, 0);
  assert.equal(buildCommand(L, { gait: "trot", vx: vmax + 1, vy: 0 }).vx, vmax);
  const ay = buildCommand(L, { gait: "trot", vx: 0, vy: -1e6 });
  assert.equal(ay.vx, 0);
  assert.equal(ay.vy, -vmax);

  // Asymmetric overspeed preserves direction ratio (vx : vy = 2 : 1).
  const asym = buildCommand(L, { gait: "trot", vx: 600, vy: 300 });
  assert.ok(Math.abs(Math.hypot(asym.vx, asym.vy) - vmax) < 1e-9);
  assert.ok(Math.abs(asym.vx / asym.vy - 2.0) < 1e-9);

  // Inside-disk speed passes through unchanged.
  const inside = buildCommand(L, { gait: "trot", vx: 300, vy: -400 });
  assert.equal(inside.vx, 300);
  assert.equal(inside.vy, -400);

  // Overflow-huge finite numbers still scale cleanly without NaN or Infinity.
  const huge = buildCommand(L, { gait: "trot", vx: 1e308, vy: -1e308 });
  assert.ok(Number.isFinite(huge.vx) && Number.isFinite(huge.vy));
  assert.ok(Math.abs(Math.hypot(huge.vx, huge.vy) - vmax) < 1e-9);
});

test("R16 M3: armPoseBand accounts for +-0.5 mrad D23 telemetry quantization band", () => {
  // 581 mrad (33.289 deg): even +0.5 mrad (33.318 deg) <= 33.333 deg -> definitely allowed.
  assert.equal(armPoseBand(L, "front", [0.581, 0, 0]), "allowed");
  // 582 mrad (33.346 deg): -0.5 mrad (33.318 deg) passes while +0.5 mrad (33.375 deg) fails -> borderline.
  assert.equal(armPoseBand(L, "front", [0.582, 0, 0]), "borderline");
  // 583 mrad (33.403 deg): even -0.5 mrad (33.375 deg) > 33.333 deg -> definitely faults.
  assert.equal(armPoseBand(L, "front", [0.583, 0, 0]), "fault");
  // Non-finite input is rejected as fault.
  assert.equal(armPoseBand(L, "front", [NaN, 0, 0]), "fault");
});

test("arming produces a rising enable edge", () => {
  const a = new ArmSequencer();
  assert.deepEqual([a.next(), a.next()], [false, false]);
  a.arm("fault");  // Fault must refuse arming directly
  assert.equal(a.state, "off");
  assert.equal(a.next(), false);
  a.arm();
  assert.deepEqual([a.next(), a.next(), a.next(), a.next()], [false, false, true, true]);
  a.arm();  // OPUS-R21-2: second Arm while already "on" is idempotent (must not drop enable)
  assert.deepEqual([a.next(), a.next()], [true, true]);
  a.disarm();
  assert.equal(a.next(), false);
  a.arm("idle");  // explicit Disarm resets cleanly for a fresh rising enable edge
  assert.deepEqual([a.next(), a.next(), a.next()], [false, false, true]);
});

test("OPUS-R21-2: second Arm press in telemetry-lag window while mode is still idle never drops enable", () => {
  const a = new ArmSequencer(2);
  a.arm("idle");
  // Two low cycles, then first enable:true transitions sequencer to "on" while telemetry still reports "idle".
  const firstThree = [a.step(), a.step(), a.step()];
  assert.deepEqual(firstThree.map((s) => s.enable), [false, false, true]);
  assert.equal(a.state, "on");

  // Pressing Arm again before the first "active" telemetry arrives must be a no-op (never re-edge enable off).
  a.arm("idle");
  assert.equal(a.state, "on");
  const nextThree = [a.step(), a.step(), a.step()];
  assert.deepEqual(nextThree.map((s) => s.enable), [true, true, true]);
  assert.deepEqual(nextThree.map((s) => s.resume), [false, false, false]);

  // Holding resume still works cleanly from "on" without dropping enable.
  a.arm("holding");
  assert.equal(a.state, "resuming");
  const resumeSeq = Array.from({ length: 5 }, () => a.step());
  assert.ok(resumeSeq.every((s) => s.enable === true));
  assert.deepEqual(resumeSeq.map((s) => s.resume), [false, false, true, true, false]);

  // Explicit disarm still disarms immediately and allows a fresh rising edge afterwards.
  a.disarm();
  assert.equal(a.state, "off");
  assert.deepEqual(a.step(), { enable: false, resume: false });
  a.arm("idle");
  assert.deepEqual([a.next(), a.next(), a.next()], [false, false, true]);
});

test("CARBON-R25-2 / NEON-R25-2 / NEON-R28-2 / CARBON-R28-2: adoptHolding aborts unstarted arming prelude into resuming without enable:false; cancelResume and adoptActive removed", () => {
  assert.equal("cancelResume" in ArmSequencer.prototype, false, "unused cancelResume() workaround must be removed");
  assert.equal("adoptActive" in ArmSequencer.prototype, false, "unconfirmed adoptActive() bypass must be removed (NEON-R28-2 / CARBON-R28-2)");

  // adoptHolding() from "arming" switches straight to "resuming" (enable:true + rising resume edge)
  // for BOTH Active and Holding telemetry so causal armConfirm and Holding resume always run.
  const a2 = new ArmSequencer(2);
  a2.arm("idle");
  assert.equal(a2.state, "arming");
  a2.adoptHolding();
  assert.equal(a2.state, "resuming");
  const seq = Array.from({ length: 5 }, () => a2.step());
  assert.ok(seq.every((s) => s.enable === true), `adoptHolding emitted enable:false: ${JSON.stringify(seq)}`);
  assert.deepEqual(seq.map((s) => s.resume), [false, false, true, true, false]);
  assert.equal(a2.state, "on");

  // No-op when not in "arming".
  const aOff = new ArmSequencer(2);
  aOff.adoptHolding();
  assert.equal(aOff.state, "off");

  // CARBON-R46-1: confirm() settles "resuming" straight into "on" (zeroing count & resumeHigh)
  // and is a no-op in "off", "arming", and "on".
  const aConf = new ArmSequencer(2);
  aConf.confirm();
  assert.equal(aConf.state, "off");
  aConf.arm("idle");
  aConf.confirm();
  assert.equal(aConf.state, "arming");
  assert.equal(aConf.count, 2);
  aConf.disarm();
  aConf.arm("holding");
  assert.deepEqual(aConf.step(), { enable: true, resume: false });  // Tick 1
  assert.deepEqual(aConf.step(), { enable: true, resume: false });  // Tick 2
  assert.deepEqual(aConf.step(), { enable: true, resume: true });   // Tick 3 (count=0, resumeHigh=1)
  assert.equal(aConf.state, "resuming");
  assert.equal(aConf.resumeHigh, 1);
  aConf.confirm();
  assert.equal(aConf.state, "on");
  assert.equal(aConf.count, 0);
  assert.equal(aConf.resumeHigh, 0);
  assert.deepEqual(aConf.step(), { enable: true, resume: false });

  // confirm() also zeroes count if called while count > 0 in "resuming".
  const aEarly = new ArmSequencer(2);
  aEarly.arm("holding");
  assert.equal(aEarly.count, 2);
  aEarly.confirm();
  assert.equal(aEarly.state, "on");
  assert.equal(aEarly.count, 0);
  assert.equal(aEarly.resumeHigh, 0);
});

test("keyboard and gamepad driving", () => {
  const d = driveFromKeys(new Set(["w", "q"]), L, 0.5);
  assert.equal(d.vx, 0.5 * L.speed_max_mm_s);
  assert.equal(d.vy, 0);
  assert.equal(d.wz, 0.5 * L.yaw_rate_max_rad_s);
  assert.equal(driveFromKeys(new Set(["w", "s"]), L, 1).vx, 0);
  const g = driveFromGamepad([0, -1, 0.05], L, 1);
  assert.equal(g.vx, L.speed_max_mm_s);
  assert.equal(g.wz === 0, true);  // inside the deadzone
  assert.equal(gamepadActive([0.05, 0.05, 0.05]), false);
  assert.equal(gamepadActive([0, 0.5, 0]), true);
});

test("a replaced link's old sockets cannot stop or disconnect the new one", () => {
  // Neon review 2026-12-02 M25: connect() opened new sockets while the old ones closed asynchronously; the late
  // close stopped the new link's command timer, cleared its driver flag and reported it disconnected.
  class FakeWS extends EventTarget {
    static OPEN = 1;
    constructor(url) {
      super();
      this.url = url;
      this.readyState = 0;
      FakeWS.all.push(this);
    }
    close() { this.readyState = 3; }
    send() {}
  }
  FakeWS.all = [];
  const saved = globalThis.WebSocket;
  globalThis.WebSocket = FakeWS;
  const link = new RobotLink("ws://robot", () => null, 50);
  try {
    const status = [];
    const hellos = [];
    link.addEventListener("status", (e) => status.push(e.detail.control));
    link.addEventListener("hello", (e) => hellos.push(e.detail));
    link.connect();
    const oldControl = FakeWS.all[0];
    link.connect();
    const control = FakeWS.all[2];
    control.readyState = 1;
    control.dispatchEvent(new Event("open"));
    control.dispatchEvent(new MessageEvent("message", { data: JSON.stringify({ type: "hello", driver: true }) }));
    assert.equal(link.driver, true);
    status.length = 0;
    hellos.length = 0;
    oldControl.dispatchEvent(new MessageEvent("message", { data: JSON.stringify({ type: "hello", driver: false }) }));
    assert.deepEqual(hellos, []);
    assert.equal(link.driver, true);
    oldControl.dispatchEvent(new Event("close"));
    assert.deepEqual(status, []);
    assert.equal(link.driver, true);
    assert.notEqual(link.timer, null);
    link.close();
    assert.equal(link.driver, false);
  } finally {
    link.close();
    globalThis.WebSocket = saved;
  }
});

test("pressing Arm while walking does not drop enable; from Holding it resumes without dropping enable (NEON-R5-1)", () => {
  // Neon review 2026-12-02 dog1 minor (protocol.js:91-94): arm() while active is a no-op.
  // Council R5 (NEON-R5-1): resuming from Holding must keep enable=true on every 50 ms tick
  // (never emitting enable=false, which drops all 12 motors to limp od::kIdle for ~110 ms)
  // and emit a rising resume edge (resume: false -> true -> false) so the supervisor transitions
  // directly Holding -> Active.
  const a = new ArmSequencer();
  a.arm("idle");
  assert.deepEqual(
    [a.step(), a.step(), a.step()],
    [
      { enable: false, resume: false },
      { enable: false, resume: false },
      { enable: true, resume: false },
    ],
  );
  a.arm("active");
  assert.deepEqual(
    [a.step(), a.step()],
    [
      { enable: true, resume: false },
      { enable: true, resume: false },
    ],
  );
  // Resuming from Holding (both from "on" in same session and from "off" after reconnect):
  for (const startOff of [false, true]) {
    if (startOff) a.disarm();
    a.arm("holding");
    const seq = Array.from({ length: 6 }, () => a.step());
    assert.ok(seq.every((s) => s.enable === true), `Holding resume emitted enable=false: ${JSON.stringify(seq)}`);
    assert.deepEqual(seq, [
      { enable: true, resume: false },
      { enable: true, resume: false },
      { enable: true, resume: true },
      { enable: true, resume: true },
      { enable: true, resume: false },
      { enable: true, resume: false },
    ]);
  }
  const cmd = buildCommand(L, { enable: true, resume: true, gait: "stand" });
  assert.equal(cmd.enable, true);
  assert.equal(cmd.resume, true);
  assert.equal(buildCommand(L, { enable: true, gait: "stand" }).resume, false);
});

test("messages", () => {
  assert.equal(parseMessage("not json"), null);
  assert.equal(parseMessage("[1, 2]"), null);
  assert.equal(parseMessage('{"type": "hello"}').type, "hello");
});

test("RobotLink preserves query strings, strips /control or /video suffix, and rejects malformed URLs", () => {
  // Audit 2026-12-07, DOG1-FIRMWARE-PI-SIM-APP-10: string concatenation turned ws://host:8765?token=abc
  // into ws://host:8765?token=abc/control, corrupting both path and token.
  class FakeWS extends EventTarget {
    static OPEN = 1;
    constructor(url) {
      super();
      this.url = url;
      this.readyState = 0;
      FakeWS.all.push(this);
    }
    close() { this.readyState = 3; }
    send() {}
  }
  FakeWS.all = [];
  const saved = globalThis.WebSocket;
  globalThis.WebSocket = FakeWS;
  try {
    const l1 = new RobotLink("ws://dog1.local:8765?token=abc", () => null, 50, "");
    l1.connect();
    assert.equal(FakeWS.all[0].url, "ws://dog1.local:8765/control?token=abc");
    assert.equal(FakeWS.all[1].url, "ws://dog1.local:8765/video?token=abc");
    l1.close();

    FakeWS.all.length = 0;
    const l2 = new RobotLink("ws://dog1.local:8765/control?token=old", () => null, 50, "new tok");
    l2.connect();
    assert.equal(FakeWS.all[0].url, "ws://dog1.local:8765/control?token=new+tok");
    assert.equal(FakeWS.all[1].url, "ws://dog1.local:8765/video?token=new+tok");
    l2.close();

    for (const bad of ["", "dog1.local:8765", "http://dog1.local:8765"]) {
      FakeWS.all.length = 0;
      const lb = new RobotLink(bad, () => null, 50, "");
      assert.throws(() => lb.connect());
      assert.equal(FakeWS.all.length, 0);
    }
  } finally {
    globalThis.WebSocket = saved;
  }
});

test("Cmd/Option/Ctrl modifiers and Option-mutated keyups never stick drive keys (OPUS-R4-3)", () => {
  const keys = new Set();

  // (1) Normal press/release by physical code.
  assert.equal(applyDriveKeyDown(keys, { key: "w", code: "KeyW" }), true);
  assert.equal(driveFromKeys(keys, L, 0.6).vx > 0, true);
  applyDriveKeyUp(keys, { key: "w", code: "KeyW" });
  assert.equal(keys.size, 0);

  // (2) macOS Option: keyup reports layout-mutated key ('∑', 'å', 'ß', '∂', 'œ', 'Dead'),
  // even if Alt keydown was not seen. Physical e.code must still release the drive key.
  for (const [key, code, altKeyChar] of [
    ["w", "KeyW", "∑"],
    ["a", "KeyA", "å"],
    ["s", "KeyS", "ß"],
    ["d", "KeyD", "∂"],
    ["q", "KeyQ", "œ"],
    ["e", "KeyE", "Dead"],
  ]) {
    assert.equal(applyDriveKeyDown(keys, { key, code }), true);
    assert.equal(keys.size, 1);
    applyDriveKeyUp(keys, { key: altKeyChar, code, altKey: true });
    assert.equal(keys.size, 0, `${code} stuck after Option keyup ${altKeyChar}`);
    assert.deepEqual(driveFromKeys(keys, L, 0.6), { vx: 0, vy: 0, wz: 0 });
  }

  // (3) macOS Option full sequence: W down, Alt down (clears immediately), W up '∑', Alt up.
  assert.equal(applyDriveKeyDown(keys, { key: "w", code: "KeyW" }), true);
  assert.equal(applyDriveKeyDown(keys, { key: "Alt", code: "AltLeft", altKey: true }), false);
  assert.equal(keys.size, 0);
  applyDriveKeyUp(keys, { key: "∑", code: "KeyW", altKey: true });
  applyDriveKeyUp(keys, { key: "Alt", code: "AltLeft", altKey: false });
  assert.deepEqual(driveFromKeys(keys, L, 0.6), { vx: 0, vy: 0, wz: 0 });

  // (4) macOS Cmd: W down, Meta down, W released while Meta held (no keyup delivered), Meta up.
  assert.equal(applyDriveKeyDown(keys, { key: "w", code: "KeyW" }), true);
  assert.equal(applyDriveKeyDown(keys, { key: "Meta", code: "MetaLeft", metaKey: true }), false);
  assert.equal(keys.size, 0);
  applyDriveKeyUp(keys, { key: "Meta", code: "MetaLeft", metaKey: false });
  assert.deepEqual(driveFromKeys(keys, L, 0.6), { vx: 0, vy: 0, wz: 0 });

  // (5) Releasing Meta/Alt/Control/OS clears keys even if modifier keydown was missed.
  for (const modKey of ["Meta", "Alt", "Control", "OS"]) {
    assert.equal(applyDriveKeyDown(keys, { key: "d", code: "KeyD" }), true);
    assert.equal(keys.size, 1);
    applyDriveKeyUp(keys, { key: modKey, code: `${modKey}Left` });
    assert.equal(keys.size, 0, `${modKey} keyup did not clear held drive keys`);
  }

  // (6) Modified drive keydowns from idle never add to keys and never consume shortcuts.
  for (const mod of ["metaKey", "altKey", "ctrlKey"]) {
    assert.equal(applyDriveKeyDown(keys, { key: "w", code: "KeyW", [mod]: true }), false);
    assert.equal(keys.size, 0);
  }
});

test("non-QWERTY layouts use physical e.code only when present, preventing Shift runaway (CARBON-R5-3)", () => {
  const keys = new Set();

  // Dvorak: physical Comma produces 'w', and '<' under Shift. Because e.code is non-empty
  // and not in DRIVE_CODE_MAP, it must NOT fall back to e.key and latch 'w'.
  assert.equal(applyDriveKeyDown(keys, { key: "w", code: "Comma" }), false);
  assert.equal(keys.size, 0);
  applyDriveKeyUp(keys, { key: "<", code: "Comma", shiftKey: true });
  assert.equal(keys.size, 0);
  assert.deepEqual(driveFromKeys(keys, L, 0.6), { vx: 0, vy: 0, wz: 0 });

  // Dvorak physical WASD cluster: KeyW produces ',' and '<' under Shift — still drives & releases cleanly.
  assert.equal(applyDriveKeyDown(keys, { key: ",", code: "KeyW" }), true);
  assert.equal(driveFromKeys(keys, L, 0.6).vx > 0, true);
  applyDriveKeyUp(keys, { key: "<", code: "KeyW", shiftKey: true });
  assert.equal(keys.size, 0);
  assert.deepEqual(driveFromKeys(keys, L, 0.6), { vx: 0, vy: 0, wz: 0 });

  // Synthetic events without e.code (undefined or "") still fall back to e.key cleanly.
  assert.equal(applyDriveKeyDown(keys, { key: "w" }), true);
  assert.equal(keys.size, 1);
  applyDriveKeyUp(keys, { key: "w" });
  assert.equal(keys.size, 0);

  assert.equal(applyDriveKeyDown(keys, { key: "s", code: "" }), true);
  assert.equal(keys.size, 1);
  applyDriveKeyUp(keys, { key: "s", code: "" });
  assert.equal(keys.size, 0);
});

test("repeated Arm calls during in-progress arming/resuming do not reset ArmSequencer (CARBON-R5-4)", () => {
  const a = new ArmSequencer(2);
  a.arm("idle");
  assert.equal(a.next(), false);  // tick 1 (50 ms)
  a.arm("idle");                  // repeat at ~33 ms must NOT reset count back to 2
  assert.equal(a.next(), false);  // tick 2 (100 ms) -> transitions to "on"
  assert.equal(a.next(), true);   // tick 3 (150 ms) -> armed!

  // Same for Holding resume sequence under rapid repeats
  a.arm("holding");
  assert.deepEqual(a.step(), { enable: true, resume: false });
  a.arm("holding");               // repeat must NOT reset count
  assert.deepEqual(a.step(), { enable: true, resume: false });
  a.arm("holding");               // repeat must NOT reset resumeHigh
  assert.deepEqual(a.step(), { enable: true, resume: true });
  assert.deepEqual(a.step(), { enable: true, resume: true });
  assert.deepEqual(a.step(), { enable: true, resume: false });
});

test("R16 (CARBON-R15-2): RobotLink.sendNow blocks viewer clear_fault/enable/resume and passes driver flag", () => {
  const sent = [];
  class FakeWS extends EventTarget {
    static OPEN = 1;
    constructor(url) {
      super();
      this.url = url;
      this.readyState = 1;
      FakeWS.all.push(this);
    }
    close() { this.readyState = 3; }
    send(data) { sent.push(JSON.parse(data)); }
  }
  FakeWS.all = [];
  const saved = globalThis.WebSocket;
  globalThis.WebSocket = FakeWS;
  let nextCmd = null;
  let seenDriver = [];
  const link = new RobotLink("ws://robot", (driver) => {
    seenDriver.push(driver);
    return nextCmd;
  }, 50);
  try {
    link.connect();
    const ctrl = FakeWS.all[0];
    ctrl.dispatchEvent(new MessageEvent("message", { data: JSON.stringify({ type: "hello", driver: false }) }));
    assert.equal(link.driver, false);

    for (const cmd of [
      buildCommand(L, { enable: true, gait: "stand" }),
      buildCommand(L, { enable: false, resume: true, gait: "stand" }),
      buildCommand(L, { enable: false, clearFault: true, gait: "stand" }),
    ]) {
      nextCmd = cmd;
      link.sendNow();
    }
    assert.equal(sent.length, 0, `viewer non-stop command leaked: ${JSON.stringify(sent)}`);
    assert.equal(link.sent, 0);
    assert.ok(seenDriver.length > 0 && seenDriver.every((d) => d === false));

    // Plain stop from a viewer IS allowed.
    nextCmd = buildCommand(L, { enable: false, gait: "stand" });
    link.sendNow();
    assert.equal(sent.length, 1);
    assert.equal(sent[0].enable, false);
    assert.equal(sent[0].clear_fault, false);
    assert.equal(sent[0].resume, false);
  } finally {
    link.close();
    globalThis.WebSocket = saved;
  }
});

test("OPUS-R18-1 (J1): RobotLink demotion stops command timer and interval guard blocks non-driver sends", () => {
  const sent = [];
  const sourceCalls = [];
  const timers = new Map();
  let nextId = 1;
  class FakeWS extends EventTarget {
    static OPEN = 1;
    constructor(url) {
      super();
      this.url = url;
      this.readyState = 1;
      FakeWS.all.push(this);
    }
    close() { this.readyState = 3; }
    send(data) { sent.push(JSON.parse(data)); }
  }
  FakeWS.all = [];
  const savedWS = globalThis.WebSocket;
  const savedSetInterval = globalThis.setInterval;
  const savedClearInterval = globalThis.clearInterval;
  globalThis.WebSocket = FakeWS;
  globalThis.setInterval = (fn, ms) => {
    const id = nextId++;
    timers.set(id, { fn, ms, cleared: false });
    return id;
  };
  globalThis.clearInterval = (id) => {
    const entry = timers.get(id);
    if (entry) entry.cleared = true;
  };
  const link = new RobotLink("ws://robot", (driver) => {
    sourceCalls.push(driver);
    return buildCommand(L, { enable: false, gait: "stand" });
  }, 50);
  try {
    link.connect();
    const ctrl = FakeWS.all[0];
    ctrl.dispatchEvent(new MessageEvent("message", { data: JSON.stringify({ type: "hello", driver: true }) }));
    assert.equal(link.driver, true);
    assert.notEqual(link.timer, null);
    const activeTimer = timers.get(link.timer);
    assert.ok(activeTimer, "driver hello must schedule command interval");

    // While driver, the interval tick calls commandSource(true) and sends a control frame.
    activeTimer.fn();
    assert.equal(sent.length, 1);
    assert.deepEqual(sourceCalls, [true]);

    // Another client takes over -> hello{driver:false} must clear the timer immediately (robot.js:68).
    sent.length = 0;
    sourceCalls.length = 0;
    ctrl.dispatchEvent(new MessageEvent("message", { data: JSON.stringify({ type: "hello", driver: false }) }));
    assert.equal(link.driver, false);
    assert.equal(link.timer, null, "OPUS-R18-1: demotion must clear link.timer");
    assert.equal(activeTimer.cleared, true, "OPUS-R18-1: demotion must call clearInterval");

    // Even if a stale interval callback runs while driver === false, the robot.js:112 guard
    // must never invoke commandSource or transmit a plain stop.
    for (let i = 0; i < 20; i += 1) activeTimer.fn();
    assert.equal(sourceCalls.length, 0, "OPUS-R18-1: interval callback must not call commandSource while non-driver");
    assert.equal(sent.length, 0, `OPUS-R18-1: demoted interval callback sent commands: ${JSON.stringify(sent)}`);
  } finally {
    link.close();
    globalThis.WebSocket = savedWS;
    globalThis.setInterval = savedSetInterval;
    globalThis.clearInterval = savedClearInterval;
  }
});


test("OPUS-R26-1: buildCommand optional seq, buildSync, and RobotLink.sendSync driver-only barrier", () => {
  assert.equal("seq" in buildCommand(L, { enable: false, gait: "stand" }), false);
  assert.equal("seq" in buildCommand(L, { seq: 0, enable: false }), false);
  assert.equal("seq" in buildCommand(L, { seq: -5, enable: false }), false);
  assert.equal("seq" in buildCommand(L, { seq: 1.5, enable: false }), false);
  assert.equal(buildCommand(L, { seq: 42, enable: true }).seq, 42);
  assert.deepEqual(buildSync(7), { type: "sync", seq: 7 });

  const sent = [];
  class FakeWS extends EventTarget {
    static OPEN = 1;
    constructor(url) {
      super();
      this.url = url;
      this.readyState = 1;
      FakeWS.all.push(this);
    }
    close() { this.readyState = 3; }
    send(data) { sent.push(JSON.parse(data)); }
  }
  FakeWS.all = [];
  const saved = globalThis.WebSocket;
  globalThis.WebSocket = FakeWS;
  const link = new RobotLink("ws://robot", () => null, 50);
  try {
    link.connect();
    const ctrl = FakeWS.all[0];
    // Non-driver cannot send sync.
    ctrl.dispatchEvent(new MessageEvent("message", { data: JSON.stringify({ type: "hello", driver: false }) }));
    assert.equal(link.sendSync(1), false);
    assert.equal(sent.length, 0);
    // Driver can send sync without incrementing link.sent (command counter).
    ctrl.dispatchEvent(new MessageEvent("message", { data: JSON.stringify({ type: "hello", driver: true }) }));
    assert.equal(link.sendSync(0), false);
    assert.equal(link.sendSync(1.5), false);
    assert.equal(link.sendSync(1), true);
    assert.equal(link.sent, 0);
    assert.equal(link.syncSent, 1);
    assert.deepEqual(sent, [{ type: "sync", seq: 1 }]);

    // Disconnected/closing socket must block both sendNow() and sendSync() even if driver===true.
    ctrl.readyState = 2;
    assert.equal(link.sendSync(2), false);
    assert.equal(link.syncSent, 1);
    assert.equal(sent.length, 1);
  } finally {
    link.close();
    globalThis.WebSocket = saved;
  }

  // sendNow() must no-op before connect(), while CONNECTING, and after close() even with a non-null command.
  const sent2 = [];
  class FakeWS2 extends EventTarget {
    static OPEN = 1;
    constructor(url) {
      super();
      this.url = url;
      this.readyState = 0;
      FakeWS2.all.push(this);
    }
    close() { this.readyState = 3; }
    send(data) { sent2.push(JSON.parse(data)); }
  }
  FakeWS2.all = [];
  globalThis.WebSocket = FakeWS2;
  const link2 = new RobotLink("ws://robot", () => buildCommand(L, { enable: false, gait: "stand" }), 50);
  try {
    link2.sendNow();
    assert.equal(sent2.length, 0);
    link2.connect();
    link2.sendNow();  // readyState === 0 (CONNECTING)
    assert.equal(sent2.length, 0);
    assert.equal(link2.sent, 0);
    FakeWS2.all[0].readyState = 1;
    link2.sendNow();
    assert.equal(sent2.length, 1);
    assert.equal(link2.sent, 1);
    FakeWS2.all[0].readyState = 3;
    link2.sendNow();
    assert.equal(sent2.length, 1);
    assert.equal(link2.sent, 1);
  } finally {
    link2.close();
    globalThis.WebSocket = saved;
  }
});

test("R44 (OPUS-R43-1): server/network control socket close resets link.driver, clears timer, and emits driver:false status", () => {
  const sent = [];
  const statuses = [];
  const timers = new Map();
  let nextId = 1;
  class FakeWS extends EventTarget {
    static OPEN = 1;
    constructor(url) {
      super();
      this.url = url;
      this.readyState = 1;
      FakeWS.all.push(this);
    }
    close() { this.readyState = 3; }
    send(data) { sent.push(JSON.parse(data)); }
  }
  FakeWS.all = [];
  const savedWS = globalThis.WebSocket;
  const savedSetInterval = globalThis.setInterval;
  const savedClearInterval = globalThis.clearInterval;
  globalThis.WebSocket = FakeWS;
  globalThis.setInterval = (fn, ms) => {
    const id = nextId++;
    timers.set(id, { fn, ms, cleared: false });
    return id;
  };
  globalThis.clearInterval = (id) => {
    const entry = timers.get(id);
    if (entry) entry.cleared = true;
  };
  const link = new RobotLink("ws://robot", () => buildCommand(L, { enable: false, gait: "stand" }), 50);
  link.addEventListener("status", (e) => statuses.push(e.detail));
  try {
    link.connect();
    const ctrl = FakeWS.all[0];
    ctrl.dispatchEvent(new MessageEvent("message", { data: JSON.stringify({ type: "hello", driver: true }) }));
    assert.equal(link.driver, true);
    assert.notEqual(link.timer, null);
    const activeTimer = timers.get(link.timer);

    // Server/network drops /control without calling link.close(): close handler (robot.js:53-58)
    // must clear link.driver, stop the command timer, and emit status with driver:false.
    ctrl.readyState = 3;
    ctrl.dispatchEvent(new Event("close"));
    assert.equal(link.driver, false, "OPUS-R43-1: control close handler left link.driver===true");
    assert.equal(link.timer, null, "OPUS-R43-1: control close handler left link.timer active");
    assert.equal(activeTimer.cleared, true);
    assert.deepEqual(statuses.at(-1), { control: false, video: true, driver: false });

    // Stale interval callback after socket drop must send nothing.
    activeTimer.fn();
    assert.equal(sent.length, 0);
  } finally {
    link.close();
    globalThis.WebSocket = savedWS;
    globalThis.setInterval = savedSetInterval;
    globalThis.clearInterval = savedClearInterval;
  }
});

test("R51 (OPUS-R50-1 / CARBON-R50-1): serve.mjs sends anti-framing headers and blocks traversal, sibling-prefix, and malformed URIs", async () => {
  const server = await startServer(0, "127.0.0.1");
  const { port } = server.address();

  const rawGet = (rawPath) => new Promise((resolve, reject) => {
    const req = httpRequest(
      { host: "127.0.0.1", port, path: rawPath, method: "GET", agent: false },
      (res) => {
        const chunks = [];
        res.on("data", (c) => chunks.push(c));
        res.on("end", () => resolve({
          status: res.statusCode,
          headers: res.headers,
          body: Buffer.concat(chunks).toString("utf8"),
        }));
      },
    );
    req.setTimeout(2000, () => req.destroy(new Error(`request timeout for ${rawPath}`)));
    req.on("error", reject);
    req.end();
  });

  const assertSecurityHeaders = (res, label) => {
    assert.equal(res.headers["x-frame-options"], "DENY", `${label}: missing X-Frame-Options: DENY`);
    assert.ok(
      String(res.headers["content-security-policy"] ?? "").includes("frame-ancestors 'none'"),
      `${label}: missing CSP frame-ancestors 'none' (${res.headers["content-security-policy"]})`,
    );
    assert.equal(res.headers["x-content-type-options"], "nosniff", `${label}: missing X-Content-Type-Options: nosniff`);
  };

  try {
    // 200 OK responses carry anti-framing & nosniff headers (kills OPUS-R50-1).
    for (const okPath of ["/", "/index.html"]) {
      const res = await rawGet(okPath);
      assert.equal(res.status, 200, okPath);
      assert.equal(res.headers["content-type"], "text/html; charset=utf-8");
      assert.equal(res.headers["cache-control"], "no-store");
      assert.ok(res.body.includes("<title>dog1 control</title>"));
      assertSecurityHeaders(res, okPath);
    }

    const lim = await rawGet("/limits.json");
    assert.equal(lim.status, 200);
    assert.equal(lim.headers["content-type"], "application/json; charset=utf-8");
    assertSecurityHeaders(lim, "/limits.json");

    // Percent-encoded parent traversal returns 403 with empty body (kills M01).
    for (const trav of ["/%2e%2e%2fpackage.json", "/..%2fserve.mjs"]) {
      const res = await rawGet(trav);
      assert.equal(res.status, 403, `${trav} must return 403`);
      assert.equal(res.body, "");
      assertSecurityHeaders(res, trav);
    }

    // Sibling-directory prefix sharing ROOT ("app/src-sibling/..." and "app/src" itself)
    // must return 403, never 404 or 200 (kills M01b: dropping "+ sep").
    for (const sib of ["/..%2fsrc-sibling%2fsecret.txt", "/..%2fsrc"]) {
      const res = await rawGet(sib);
      assert.equal(res.status, 403, `${sib} must return 403, not ${res.status}`);
      assert.equal(res.body, "");
      assertSecurityHeaders(res, sib);
    }

    // Malformed percent-encoding returns 400 and leaves server alive (kills M02).
    for (const badUri of ["/%ZZ", "/%E0%A4%A"]) {
      const res = await rawGet(badUri);
      assert.equal(res.status, 400, `${badUri} must return 400`);
      assert.equal(res.body, "");
      assertSecurityHeaders(res, badUri);
    }

    // Server remains healthy after malformed URI requests.
    const afterBad = await rawGet("/");
    assert.equal(afterBad.status, 200);
    assertSecurityHeaders(afterBad, "/ after malformed URI");

    // Missing file inside ROOT returns 404 with security headers.
    const missing = await rawGet("/nonexistent.js");
    assert.equal(missing.status, 404);
    assert.equal(missing.headers["content-type"], "text/plain");
    assert.equal(missing.body, "not found");
    assertSecurityHeaders(missing, "/nonexistent.js");
  } finally {
    server.closeAllConnections?.();
    await new Promise((ok) => server.close(ok));
  }
});

test("R52 (NEON-R51-1): mradPoseAllowedF32 enforces spread_max_deg and all 7 float32 facets, pulling inward on quantization", () => {
  // Continuous pose q passes float64 jointPoseAllowed (spread 139.99945 deg <= 140.0 deg),
  // but Pi D23 int16 mrad rounding (0, 448, -447) yields Teensy float32 spread 140.0407 deg > 140.0 deg.
  const q = [0, 0.44751, -0.44677];
  assert.equal(jointPoseAllowed(L, "front", q), true);
  assert.equal(mradPoseAllowedF32(L, "front", 0, 448, -447), false);
  assert.equal(mradPoseAllowedF32(L, "front", 0, 447, -447), true);
  assert.deepEqual(quantizeAllowedLegPose(L, "front", q), [0, 0.447, -0.447]);

  // Independently pin all 7 float32 facets of mradPoseAllowedF32 at 1-mrad boundary resolution:
  // (1) abad_range_deg (30 deg)
  assert.equal(mradPoseAllowedF32(L, "front", 524, 0, 0), false);
  assert.equal(mradPoseAllowedF32(L, "front", 523, 0, 0), true);
  // (2) joint_a_range_deg (60 deg; qb=436 keeps spread and direction strictly inside)
  assert.equal(mradPoseAllowedF32(L, "front", 0, 1048, 436), false);
  assert.equal(mradPoseAllowedF32(L, "front", 0, 1047, 436), true);
  // (3) joint_b_range_deg (60 deg; rear with qa=-436 keeps spread and direction strictly inside)
  assert.equal(mradPoseAllowedF32(L, "rear", 0, -436, -1048), false);
  assert.equal(mradPoseAllowedF32(L, "rear", 0, -436, -1047), true);
  // (4) spread_min_deg (20 deg)
  assert.equal(mradPoseAllowedF32(L, "front", 0, -600, 601), false);
  assert.equal(mradPoseAllowedF32(L, "front", 0, -600, 600), true);
  // (5) spread_max_deg (140 deg)
  assert.equal(mradPoseAllowedF32(L, "rear", 0, 448, -447), false);
  assert.equal(mradPoseAllowedF32(L, "rear", 0, 447, -447), true);
  // (6) direction_max_deg (45 deg, away from centre so toward_centre passes)
  assert.equal(mradPoseAllowedF32(L, "front", 0, 786, 786), false);
  assert.equal(mradPoseAllowedF32(L, "front", 0, 785, 785), true);
  // (7) toward_centre_max_deg (20 deg, front negative / rear positive)
  assert.equal(mradPoseAllowedF32(L, "front", 0, -350, -350), false);
  assert.equal(mradPoseAllowedF32(L, "front", 0, -349, -349), true);
  assert.equal(mradPoseAllowedF32(L, "rear", 0, 350, 350), false);
  assert.equal(mradPoseAllowedF32(L, "rear", 0, 349, 349), true);
});

test("R53 (NEON-R52-5): quantizeAllowedLegPose pulls inward on negative half-mrad ties where JS Math.round and Python half-to-even diverge", () => {
  // At q = [-0.5235, 0, 0] (-29.99434 deg), continuous float64 passes and JS Math.round(-523.5) = -523
  // passes Teensy float32, but Python round-half-to-even produces -524 (-30.023 deg), rejected by Teensy.
  const qAbadNeg = [-0.5235, 0, 0];
  assert.equal(jointPoseAllowed(L, "front", qAbadNeg), true);
  assert.equal(Math.round(qAbadNeg[0] * 1000), -523);
  assert.equal(mradPoseAllowedF32(L, "front", -523, 0, 0), true);
  assert.equal(mradPoseAllowedF32(L, "front", -524, 0, 0), false);
  assert.deepEqual(quantizeAllowedLegPose(L, "front", qAbadNeg), [-0.523, 0, 0]);

  // Rear direction_max negative half-mrad tie: (-785 + -785.5)/2 = -44.9915 deg (allowed),
  // JS Math.round(-785.5) = -785 (allowed), Python round-half-to-even = -786 (-45.0058 deg, rejected).
  const qDirNeg = [0, -0.785, -0.7855];
  assert.equal(jointPoseAllowed(L, "rear", qDirNeg), true);
  assert.equal(Math.round(qDirNeg[2] * 1000), -785);
  assert.equal(mradPoseAllowedF32(L, "rear", 0, -785, -785), true);
  assert.equal(mradPoseAllowedF32(L, "rear", 0, -785, -786), false);
  assert.deepEqual(quantizeAllowedLegPose(L, "rear", qDirNeg), [0, -0.785, -0.785]);

  // Positive half-mrad tie also pulls strictly inward to +0.523.
  const qAbadPos = [0.5235, 0, 0];
  assert.equal(jointPoseAllowed(L, "front", qAbadPos), true);
  assert.equal(mradPoseAllowedF32(L, "front", 524, 0, 0), false);
  assert.deepEqual(quantizeAllowedLegPose(L, "front", qAbadPos), [0.523, 0, 0]);
});

test("R54 (OPUS-R53-5): app/src/style.css meets WCAG 2.x AA (>= 4.5:1) contrast in both light and dark schemes", () => {
  const css = readFileSync(new URL("../src/style.css", import.meta.url), "utf8");
  const split = css.split("@media (prefers-color-scheme: dark)");
  assert.equal(split.length, 2, "style.css must define light defaults and @media (prefers-color-scheme: dark) overrides");
  const parseVars = (block) => {
    const vars = {};
    for (const m of block.matchAll(/--([a-z0-9-]+)\s*:\s*(#[0-9a-fA-F]{6})\s*;/g)) {
      vars[m[1]] = m[2].toLowerCase();
    }
    return vars;
  };
  const light = parseVars(split[0]);
  const dark = { ...light, ...parseVars(split[1]) };
  const lum = (hex) => {
    const ch = [1, 3, 5].map((i) => parseInt(hex.slice(i, i + 2), 16) / 255);
    const lin = ch.map((c) => (c <= 0.04045 ? c / 12.92 : ((c + 0.055) / 1.055) ** 2.4));
    return 0.2126 * lin[0] + 0.7152 * lin[1] + 0.0722 * lin[2];
  };
  const contrast = (c1, c2) => {
    const [l1, l2] = [lum(c1), lum(c2)].sort((a, b) => b - a);
    return (l1 + 0.05) / (l2 + 0.05);
  };
  for (const key of ["muted", "ok-bg", "warn-bg", "fault-fg", "holding-fg", "active-fg"]) {
    assert.ok(light[key], `missing light CSS var --${key}`);
    assert.ok(dark[key], `missing dark CSS var --${key}`);
  }
  const checks = [
    ["pill.ok", "#ffffff", light["ok-bg"]],
    ["pill.warn", "#ffffff", light["warn-bg"]],
    ["muted (light)", light.muted, "#ffffff"],
    ["fault/warn-text (light)", light["fault-fg"], "#ffffff"],
    ["holding (light)", light["holding-fg"], "#ffffff"],
    ["active (light)", light["active-fg"], "#ffffff"],
    ["muted (dark #121212)", dark.muted, "#121212"],
    ["muted (dark #1e1e1e)", dark.muted, "#1e1e1e"],
    ["fault/warn-text (dark #121212)", dark["fault-fg"], "#121212"],
    ["fault/warn-text (dark #1e1e1e)", dark["fault-fg"], "#1e1e1e"],
    ["holding (dark #121212)", dark["holding-fg"], "#121212"],
    ["holding (dark #1e1e1e)", dark["holding-fg"], "#1e1e1e"],
    ["active (dark #121212)", dark["active-fg"], "#121212"],
    ["active (dark #1e1e1e)", dark["active-fg"], "#1e1e1e"],
  ];
  for (const [name, fg, bg] of checks) {
    const ratio = contrast(fg, bg);
    assert.ok(ratio >= 4.5, `OPUS-R53-5: ${name} (${fg} on ${bg}) contrast ${ratio.toFixed(2)}:1 < 4.5:1`);
  }
});

test("R54 (I-9 SE5 & I-12): serve.mjs defaults to 127.0.0.1, validates ports, enforces GET/HEAD, Host allow-list, full CSP, and error rejection", async () => {
  // SE5: startServer(0) with omitted host binds strictly to 127.0.0.1.
  const server = await startServer(0);
  try {
    const addr = server.address();
    assert.equal(addr.address, "127.0.0.1", `I-9 SE5: startServer default bind was ${addr.address}`);

    const rawReq = (method, rawPath, headers = {}) => new Promise((resolve, reject) => {
      const req = httpRequest(
        { host: "127.0.0.1", port: addr.port, path: rawPath, method, headers, agent: false },
        (res) => {
          const chunks = [];
          res.on("data", (c) => chunks.push(c));
          res.on("end", () => resolve({
            status: res.statusCode,
            headers: res.headers,
            body: Buffer.concat(chunks).toString("utf8"),
          }));
        },
      );
      req.setTimeout(2000, () => req.destroy(new Error(`timeout for ${method} ${rawPath}`)));
      req.on("error", reject);
      req.end();
    });

    // Tightened CSP on 200 response.
    const ok = await rawReq("GET", "/");
    assert.equal(ok.status, 200);
    const csp = String(ok.headers["content-security-policy"] ?? "");
    for (const dir of ["default-src 'self'", "connect-src 'self' ws: wss:", "frame-ancestors 'none'", "base-uri 'none'", "form-action 'none'"]) {
      assert.ok(csp.includes(dir), `I-12: CSP missing ${dir}: ${csp}`);
    }

    // HEAD returns 200 with empty body; POST/DELETE return 405 with Allow: GET, HEAD.
    const head = await rawReq("HEAD", "/");
    assert.equal(head.status, 200);
    assert.equal(head.body, "");
    for (const m of ["POST", "PUT", "DELETE"]) {
      const res = await rawReq(m, "/");
      assert.equal(res.status, 405, `I-12: ${m} must return 405, got ${res.status}`);
      assert.equal(res.headers.allow, "GET, HEAD");
      assert.equal(res.headers["x-frame-options"], "DENY");
    }

    // DNS rebinding Host allow-list on loopback: evil Host -> 403, localhost/[::1] -> 200.
    for (const badHost of ["evil.example", "evil.example:8080", "127.0.0.2:8080", "127.0.0.1.evil.com", "127.0.0.1:abc"]) {
      const res = await rawReq("GET", "/", { Host: badHost });
      assert.equal(res.status, 403, `I-12: Host=${badHost} must return 403, got ${res.status}`);
    }
    for (const goodHost of [`127.0.0.1:${addr.port}`, `localhost:${addr.port}`, `[::1]:${addr.port}`]) {
      const res = await rawReq("GET", "/", { Host: goodHost });
      assert.equal(res.status, 200, `I-12: loopback Host=${goodHost} was rejected (${res.status})`);
    }

    // Listen error (busy port) rejects startServer() cleanly via server.on('error').
    await assert.rejects(() => startServer(addr.port, "127.0.0.1"));

    // Invalid ports reject cleanly without raw ERR_SOCKET_BAD_PORT.
    for (const badPort of [NaN, -1, 65536, 1.5, "abc"]) {
      await assert.rejects(() => startServer(badPort, "127.0.0.1"), RangeError);
    }
    assert.equal(parsePort("0"), 0);
    assert.equal(parsePort("8080"), 8080);
    assert.throws(() => parsePort("abc"), RangeError);
    assert.throws(() => parsePort("70000"), RangeError);
  } finally {
    server.closeAllConnections?.();
    await new Promise((ok) => server.close(ok));
  }

  // CLI invalid --port exits 1 cleanly without unhandled RangeError stack.
  let cliErr = null;
  try {
    execFileSync(process.execPath, ["./app/serve.mjs", "--port", "abc"], {
      cwd: new URL("../..", import.meta.url),
      encoding: "utf8",
      stdio: ["ignore", "pipe", "pipe"],
    });
  } catch (err) {
    cliErr = err;
  }
  assert.ok(cliErr && cliErr.status === 1, "CLI --port abc must exit 1");
  assert.match(String(cliErr.stderr), /invalid --port/);
  assert.doesNotMatch(String(cliErr.stderr), /ERR_SOCKET_BAD_PORT/);

  // SE5 CLI default host without --host binds 127.0.0.1.
  const line = await new Promise((resolve, reject) => {
    const child = spawn(process.execPath, ["./app/serve.mjs", "--port", "0"], {
      cwd: new URL("../..", import.meta.url),
      stdio: ["ignore", "pipe", "pipe"],
    });
    let out = "";
    const timer = setTimeout(() => { child.kill("SIGKILL"); reject(new Error("serve.mjs CLI timeout")); }, 4000);
    child.stdout.on("data", (d) => {
      out += d.toString("utf8");
      if (out.includes("\n")) {
        clearTimeout(timer);
        child.kill("SIGTERM");
        resolve(out.trim());
      }
    });
    child.on("error", (e) => { clearTimeout(timer); reject(e); });
  });
  assert.match(line, /^dog1 app at http:\/\/127\.0\.0\.1:\d+\//, `I-9 SE5 CLI default host: ${line}`);
});
