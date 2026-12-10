// Direct behavioral tests of app/src/main.js safety guards and reconnect cleanup
// (NEON-R6-2, CARBON-R6-2, NEON-R6-3) using a deterministic DOM / WebSocket / clock harness.
import test, { after, before, beforeEach } from "node:test";
import assert from "node:assert/strict";
import { execFileSync } from "node:child_process";
import { readFileSync } from "node:fs";
import { createConnection } from "node:net";
import { isAllowedLoopbackHostHeader, startServer } from "../serve.mjs";

const LIMITS = JSON.parse(readFileSync(new URL("../src/limits.json", import.meta.url), "utf8"));

const elements = new Map();
let nowMs = 1000;
let nextTimerId = 1;
const intervals = new Map();
const fakeSockets = [];
const sentControl = [];
const sentSync = [];
let wireOrder = 0;
let padRaf = null;
let fakeDoc = null;

class FakeNode extends EventTarget {
  constructor(tagName = "DIV", id = "") {
    super();
    this.tagName = tagName.toUpperCase();
    this.type = "";
    this._id = "";
    this.value = "";
    this.textContent = "";
    this.className = "";
    this._disabled = false;
    this.children = [];
    this.attrs = {};
    if (id) this.id = id;
  }
  get disabled() { return this._disabled; }
  set disabled(v) {
    this._disabled = Boolean(v);
    if (this._disabled && fakeDoc && fakeDoc.activeElement === this) {
      fakeDoc.activeElement = fakeDoc.body;
    }
  }
  focus() {
    if (this.disabled || !fakeDoc) return;
    fakeDoc.activeElement = this;
  }
  blur() {
    if (fakeDoc && fakeDoc.activeElement === this) {
      fakeDoc.activeElement = fakeDoc.body;
      this.dispatchEvent(new Event("blur"));
    }
  }
  get id() { return this._id; }
  set id(v) {
    this._id = String(v);
    if (this._id) elements.set(this._id, this);
  }
  append(...nodes) {
    for (const n of nodes) {
      this.children.push(n);
      if (n instanceof FakeNode && n.id) elements.set(n.id, n);
    }
  }
  replaceChildren(...nodes) {
    this.children = [];
    this.append(...nodes);
  }
  setAttribute(k, v) { this.attrs[k] = String(v); }
  insertRow() {
    const tr = new FakeNode("TR");
    tr.insertCell = () => {
      const td = new FakeNode("TD");
      tr.append(td);
      return td;
    };
    this.append(tr);
    return tr;
  }
  // Matches real browser HTMLButtonElement.click(): disabled buttons do not dispatch click.
  click() {
    if (this.disabled) return;
    this.dispatchEvent(new Event("click"));
  }
}

// Simulates a real Chromium mouse click: focuses the button, then dispatches click with detail=1.
function pointerClick(node) {
  if (node.disabled) return;
  node.focus();
  const ev = new Event("click", { bubbles: true, cancelable: true });
  Object.defineProperty(ev, "detail", { value: 1 });
  node.dispatchEvent(ev);
}

function dispatchKey(key, code, target = fakeDoc.activeElement, extra = {}) {
  const ev = new Event("keydown", { cancelable: true });
  Object.defineProperties(ev, {
    key: { value: key },
    code: { value: code },
    repeat: { value: Boolean(extra.repeat) },
    target: { value: target },
    ctrlKey: { value: Boolean(extra.ctrlKey) },
    metaKey: { value: Boolean(extra.metaKey) },
    altKey: { value: Boolean(extra.altKey) },
  });
  globalThis.window.dispatchEvent(ev);
  return ev;
}

function pollPad() {
  assert.equal(typeof padRaf, "function", "pollGamepad rAF callback was not scheduled");
  const fn = padRaf;
  padRaf = null;
  fn();
}

class FakeWS {
  static OPEN = 1;
  constructor(url) {
    this.url = url;
    this.readyState = 0;
    this.binaryType = "";
    this._listeners = Object.create(null);
    fakeSockets.push(this);
  }
  addEventListener(type, fn) {
    (this._listeners[type] ??= []).push(fn);
  }
  dispatchEvent(ev) {
    const fns = this._listeners[ev.type];
    if (fns) for (let i = 0; i < fns.length; i += 1) fns[i](ev);
    return true;
  }
  close() { this.readyState = 3; }
  send(data) {
    if (this.url.includes("/control")) {
      const msg = JSON.parse(data);
      Object.defineProperty(msg, "__ord", { value: ++wireOrder });
      if (msg.type === "sync") sentSync.push(msg);
      else sentControl.push(msg);
    }
  }
}

function el(id) { return elements.get(id); }

function latestControlWS() {
  for (let i = fakeSockets.length - 1; i >= 0; i -= 1) {
    if (fakeSockets[i].url.includes("/control")) return fakeSockets[i];
  }
  throw new Error("no control WebSocket created");
}

function latestVideoWS() {
  for (let i = fakeSockets.length - 1; i >= 0; i -= 1) {
    if (fakeSockets[i].url.includes("/video")) return fakeSockets[i];
  }
  throw new Error("no video WebSocket created");
}

function runIntervals(periodMs) {
  for (const [, entry] of Array.from(intervals.entries())) {
    if (entry.ms === periodMs) entry.fn();
  }
}

function tickCommands(n = 3) {
  for (let i = 0; i < n; i += 1) {
    runIntervals(LIMITS.command_period_ms);
  }
}

function tickUi() {
  runIntervals(100);
}

function resetPageState() {
  if (!window?.dog1?.state) return;
  const s = window.dog1.state;
  window.dog1.arm.disarm();
  s.telemetry = null;
  s.telemetryAt = 0;
  s.armConfirm = null;
  s.awaitingSync = null;
  s.armUnconfirmed = false;
  s.armStartSeq = null;
  s.armFirstSeq = null;
  s.armConfirmedAck = false;
  s.lastConfirmedMode = null;
  s.unconfirmedPowerRisk = false;
  s.unconfirmedPowerSeq = null;
  s.powerArmEdgeSeq = null;
  s.powerSyncSeq = null;
  s.unconfirmedPowerEpoch = null;
  s.unconfirmedPowerBridgeId = null;
  s.priorLinkPowerRisk = null;
  s.demotedUnconfirmed = false;
  s.readoutCommand = null;
  s.armedLegEdited.fill(false);
}

function connectAsDriver() {
  sentControl.length = 0;
  sentSync.length = 0;
  el("connect").dispatchEvent(new Event("click"));
  const ws = latestControlWS();
  ws.readyState = FakeWS.OPEN;
  ws.dispatchEvent(new Event("open"));
  ws.dispatchEvent(new MessageEvent("message", {
    data: JSON.stringify({ type: "hello", driver: true, has_driver: true, source: "sim" }),
  }));
  return ws;
}

function lastSentSeq() {
  return window.dog1?.state?.lastCommand?.seq ?? null;
}

const DEFAULT_CONTACT = { FL: true, FR: true, BL: true, BR: true };
const DEFAULT_JOINTS = new Array(12).fill(0);

function sendTelemetry(ws, mode, extra = {}) {
  ws.dispatchEvent({
    type: "message",
    data: JSON.stringify({
      type: "telemetry",
      mode,
      fault: mode === "fault" ? "tilt" : "none",
      fault_node: 0,
      battery_low: false,
      battery_known: true,
      obstacle_stop: false,
      contact: DEFAULT_CONTACT,
      imu_ok: true,
      roll: 0,
      pitch: 0,
      range_mm: 800,
      self_test_ok: true,
      joints: DEFAULT_JOINTS,
      ack: null,
      sync_ack: null,
      ...extra,
    }),
  });
}

function dispatchBodyEnter() {
  const ev = new Event("keydown", { cancelable: true });
  Object.defineProperties(ev, {
    key: { value: "Enter" },
    code: { value: "Enter" },
    repeat: { value: false },
    target: { value: globalThis.document.body },
  });
  globalThis.window.dispatchEvent(ev);
}

const savedGlobals = {};
const globalKeys = [
  "window", "document", "location", "history", "navigator", "fetch",
  "WebSocket", "Node", "requestAnimationFrame", "setInterval", "clearInterval",
];
let origPerfNow;

before(async () => {
  for (const k of globalKeys) savedGlobals[k] = Object.getOwnPropertyDescriptor(globalThis, k);
  origPerfNow = performance.now;
  Object.defineProperty(performance, "now", { configurable: true, value: () => nowMs });

  const body = new FakeNode("BODY");
  const docEl = new FakeNode("HTML");
  const doc = new EventTarget();
  doc.hidden = false;
  doc.hasFocus = () => true;
  doc.body = body;
  doc.documentElement = docEl;
  doc.activeElement = body;
  doc.getElementById = (id) => elements.get(id) ?? null;
  doc.createElement = (tag) => new FakeNode(tag);
  fakeDoc = doc;

  for (const [id, tag] of [
    ["robot-url", "input"],
    ["connect", "button"],
    ["link-status", "span"],
    ["video", "canvas"],
    ["video-status", "div"],
    ["arm", "button"],
    ["disarm", "button"],
    ["clear-fault", "button"],
    ["gait", "select"],
    ["speed", "input"],
    ["speed-value", "span"],
    ["drive-readout", "div"],
    ["telemetry", "div"],
    ["joints", "div"],
  ]) {
    const node = new FakeNode(tag, id);
    if (id === "robot-url") node.type = "text";
    if (id === "speed") {
      node.type = "range";
      node.value = "0.6";
    }
    if (id === "gait") node.value = "stand";
    if (id === "video") {
      node.width = 1280;
      node.height = 720;
      const ctx = {
        drawn: [],
        clears: [],
        drawImage(bmp, x, y, w, h) { this.drawn.push({ bmp, x, y, w, h }); },
        clearRect(x, y, w, h) { this.clears.push({ x, y, w, h }); },
      };
      node._ctx = ctx;
      node.getContext = () => ctx;
    }
  }

  const win = new EventTarget();
  Object.defineProperty(globalThis, "window", { configurable: true, writable: true, value: win });
  Object.defineProperty(globalThis, "document", { configurable: true, writable: true, value: doc });
  Object.defineProperty(globalThis, "location", {
    configurable: true, writable: true, value: { href: "http://127.0.0.1:8080/", hostname: "127.0.0.1" },
  });
  Object.defineProperty(globalThis, "history", {
    configurable: true, writable: true, value: { replaceState() {} },
  });
  Object.defineProperty(globalThis, "navigator", {
    configurable: true, writable: true, value: { getGamepads: () => [] },
  });
  Object.defineProperty(globalThis, "fetch", {
    configurable: true, writable: true, value: async () => ({ json: async () => LIMITS }),
  });
  Object.defineProperty(globalThis, "WebSocket", { configurable: true, writable: true, value: FakeWS });
  Object.defineProperty(globalThis, "Node", { configurable: true, writable: true, value: FakeNode });
  Object.defineProperty(globalThis, "requestAnimationFrame", {
    configurable: true, writable: true, value: (fn) => { padRaf = fn; return 1; },
  });
  Object.defineProperty(globalThis, "setInterval", {
    configurable: true,
    writable: true,
    value: (fn, ms) => {
      const id = nextTimerId++;
      intervals.set(id, { fn, ms });
      return id;
    },
  });
  Object.defineProperty(globalThis, "clearInterval", {
    configurable: true,
    writable: true,
    value: (id) => { intervals.delete(id); },
  });

  await import("../src/main.js");
  // Wait for init()'s awaited fetch("./limits.json") microtasks to complete.
  await new Promise((r) => setTimeout(r, 10));
  assert.ok(window.dog1?.state?.limits, "main.js failed to finish init()");
});

after(() => {
  intervals.clear();
  Object.defineProperty(performance, "now", { configurable: true, value: origPerfNow });
  for (const k of globalKeys) {
    if (savedGlobals[k]) Object.defineProperty(globalThis, k, savedGlobals[k]);
    else delete globalThis[k];
  }
});

beforeEach(() => {
  resetPageState();
});

test("NEON-R6-2: Clear fault is disabled and blocked in Holding (never emits enable: false)", () => {
  nowMs = 2000;
  const ws = connectAsDriver();
  sendTelemetry(ws, "holding");
  tickUi();

  assert.equal(el("clear-fault").disabled, true, "Clear fault button must be disabled while mode === 'holding'");
  assert.equal(el("arm").disabled, false, "Arm button should be enabled on fresh Holding telemetry");

  // Even if click listener is invoked directly (bypassing button.disabled), guard must refuse!
  el("clear-fault").dispatchEvent(new Event("click"));
  tickCommands(4);
  assert.equal(window.dog1.state.clearFault, 0, "Clear fault in Holding must not arm clearFault");
  assert.equal(sentControl.length, 0, `Clear fault in Holding emitted commands: ${JSON.stringify(sentControl)}`);

  // When fresh telemetry reports mode === 'fault', Clear fault becomes enabled and works;
  // once telemetry goes stale (>= 500 ms), Clear fault is disabled and blocked again.
  sendTelemetry(ws, "fault");
  tickUi();
  assert.equal(el("clear-fault").disabled, false, "Clear fault must be enabled on fresh Fault telemetry");
  assert.equal(el("arm").disabled, true, "Arm must be disabled while mode === 'fault'");
  el("clear-fault").click();
  assert.ok(window.dog1.state.clearFault > 0, "Clear fault should fire on fresh Fault telemetry");

  // Reset clearFault and advance past TELEMETRY_STALE_MS (500 ms).
  window.dog1.state.clearFault = 0;
  nowMs += 500;
  tickUi();
  assert.equal(el("clear-fault").disabled, true, "Clear fault must disable once Fault telemetry is stale (>= 500 ms)");
  el("clear-fault").dispatchEvent(new Event("click"));
  assert.equal(window.dog1.state.clearFault, 0, "Clear fault handler must refuse stale Fault telemetry");
});

test("NEON-R6-2 / CARBON-R6-2: Arm and Enter right after hello before first telemetry never emit enable: false", () => {
  nowMs = 4000;
  const ws = connectAsDriver();
  // hello{driver: true} arrived, but NO telemetry has arrived yet (state.telemetry === null).
  assert.equal(window.dog1.state.telemetry, null);
  assert.equal(el("arm").disabled, true, "Arm button must be disabled before first telemetry arrives");
  assert.equal(el("clear-fault").disabled, true, "Clear fault button must be disabled before first telemetry arrives");

  // Try clicking Arm directly (bypassing disabled) AND pressing Enter on body.
  el("arm").dispatchEvent(new Event("click"));
  dispatchBodyEnter();
  tickCommands(4);
  assert.equal(window.dog1.arm.state, "off", "Arm/Enter before first telemetry must not enter 'arming'");
  assert.equal(sentControl.length, 0, `Pre-telemetry Arm/Enter emitted commands: ${JSON.stringify(sentControl)}`);

  // Once fresh Holding telemetry arrives, Arm/Enter resumes cleanly with enable: true (never enable: false).
  sendTelemetry(ws, "holding");
  assert.equal(el("arm").disabled, false, "Arm should enable immediately upon fresh Holding telemetry");
  dispatchBodyEnter();
  assert.equal(window.dog1.arm.state, "resuming");
  tickCommands(5);
  assert.ok(sentControl.length === 5 && sentControl.every((c) => c.enable === true),
    `Holding resume emitted enable:false: ${JSON.stringify(sentControl)}`);
  assert.ok(sentControl.some((c) => c.resume === true), "Holding resume did not emit resume:true");
});

test("NEON-R6-2 / CARBON-R6-2: Arm and Enter on stale telemetry (>= 500 ms) are blocked", () => {
  nowMs = 6000;
  const ws = connectAsDriver();
  sendTelemetry(ws, "holding");
  assert.equal(el("arm").disabled, false);

  // Advance exactly 500 ms -> telemetry is now stale (>= TELEMETRY_STALE_MS).
  nowMs += 500;
  tickUi();
  assert.equal(el("arm").disabled, true, "Arm button must disable when telemetry is stale (>= 500 ms)");

  el("arm").dispatchEvent(new Event("click"));
  dispatchBodyEnter();
  tickCommands(4);
  assert.equal(window.dog1.arm.state, "off", "Arm/Enter on stale telemetry must stay 'off'");
  assert.equal(sentControl.length, 0, `Stale-telemetry Arm/Enter emitted commands: ${JSON.stringify(sentControl)}`);

  // Stale "idle" telemetry must ALSO refuse Arm/Enter (robot may have entered Fault or Holding since).
  nowMs += 100;
  sendTelemetry(ws, "idle");
  nowMs += 500;
  tickUi();
  assert.equal(el("arm").disabled, true);
  el("arm").dispatchEvent(new Event("click"));
  dispatchBodyEnter();
  assert.equal(window.dog1.arm.state, "off", "Arm/Enter on stale idle telemetry must stay 'off'");
});

test("NEON-R6-3: connect() clears state.lastCommand so reconnecting to Holding shows no stale gait/velocity", () => {
  nowMs = 8000;
  // Session 1: drive forward in trot so state.lastCommand records trot + vx > 0.
  let ws = connectAsDriver();
  sendTelemetry(ws, "idle");
  el("arm").click();
  el("gait").value = "trot";
  el("gait").dispatchEvent(new Event("change"));
  window.dog1.state.keys.add("w");
  tickCommands(3);
  tickUi();
  assert.equal(window.dog1.state.lastCommand?.gait, "trot");
  assert.ok(window.dog1.state.lastCommand.vx > 0);
  assert.ok(el("drive-readout").textContent.includes("trot"), el("drive-readout").textContent);

  // Session 2: reconnect while robot is standing in Holding (currentCommand() returns null).
  nowMs += 100;
  ws = connectAsDriver();
  assert.equal(window.dog1.state.lastCommand, null, "NEON-R6-3: connect() must clear state.lastCommand");
  assert.doesNotMatch(el("drive-readout").textContent, /trot|vx/,
    `NEON-R6-3: #drive-readout kept stale gait/velocity after connect(): ${el("drive-readout").textContent}`);
  assert.match(el("drive-readout").textContent, /^disarmed — reconnecting: prior Arm unconfirmed \(robot may be powered\)$/,
    `OPUS-R31-1: connect() after unconfirmed Arm must preserve power warning until fresh Idle/Fault: ${el("drive-readout").textContent}`);

  sendTelemetry(ws, "holding", { sync_ack: 1 });
  tickCommands(3);
  tickUi();
  assert.equal(sentControl.length, 0, "reconnecting to Holding must not send enable:false");
  assert.equal(window.dog1.state.lastCommand, null);
  assert.doesNotMatch(el("drive-readout").textContent, /trot|vx/,
    `NEON-R6-3: #drive-readout showed stale gait/velocity in Holding: ${el("drive-readout").textContent}`);
  assert.match(
    el("drive-readout").textContent,
    /^holding — Arm confirmed late \(link stall\): robot Holding; press Arm to resume or Disarm$/,
    `NEON-R32-1: late Holding confirmation after unconfirmed Arm reconnect: ${el("drive-readout").textContent}`,
  );
});

test("OPUS-R8-2: null joint telemetry renders dash and refuses joint mode", () => {
  nowMs = 10000;
  const ws = connectAsDriver();

  // Helper to collect the 12 rendered joint cells (4 rows x 3 joints) from #telemetry.
  function renderedJointCells() {
    const dl = el("telemetry").children[0];
    assert.ok(dl, "#telemetry should render a <dl>");
    const table = dl.children
      .flatMap((n) => n.children || [])
      .find((n) => n.tagName === "TABLE" && n.className === "joint-readings");
    assert.ok(table, "#telemetry missing joint-readings table");
    assert.equal(table.children.length, 4);
    const cells = [];
    for (const tr of table.children) {
      assert.equal(tr.children.length, 4);
      for (let j = 1; j <= 3; j += 1) cells.push(tr.children[j].textContent);
    }
    return cells;
  }

  // Case 1: All 12 drivers unheard -> bridge emits 12 nulls -> all 12 cells show "—" and joint mode is refused.
  sendTelemetry(ws, "idle", { joints: new Array(12).fill(null) });
  tickUi();
  assert.deepEqual(renderedJointCells(), new Array(12).fill("—"),
    "OPUS-R8-2: unheard null joints must render '—', never '0.0'");
  el("gait").value = "joint";
  el("gait").dispatchEvent(new Event("change"));
  assert.equal(window.dog1.state.gait, "stand", "OPUS-R8-2: joint mode must be refused when all joints are null");
  assert.equal(el("gait").value, "stand");
  assert.equal(el("leg-FL").disabled, true);

  // Case 2: Mixed heard + unheard joints -> only null joints show "—", valid zero shows "0.0", joint mode still refused.
  const mixed = [0, null, 0.1, 0, 0, 0, null, 0, 0, 0, 0, 0];
  sendTelemetry(ws, "idle", { joints: mixed });
  tickUi();
  const cells = renderedJointCells();
  assert.equal(cells[0], "0.0", "heard joint at calibrated zero must render '0.0'");
  assert.equal(cells[1], "—", "unheard null joint #1 must render '—'");
  assert.equal(cells[2], "5.7", "heard joint at 0.1 rad must render '5.7'");
  assert.equal(cells[6], "—", "unheard null joint #6 must render '—'");
  el("gait").value = "joint";
  el("gait").dispatchEvent(new Event("change"));
  assert.equal(window.dog1.state.gait, "stand", "OPUS-R8-2: joint mode must be refused if ANY joint is null");
  assert.equal(el("leg-FL").disabled, true);

  // Case 3: Once all 12 joints are finite, joint mode succeeds; if a joint later becomes null,
  // re-entering joint mode falls back to stand.
  sendTelemetry(ws, "idle", { joints: new Array(12).fill(0) });
  tickUi();
  assert.deepEqual(renderedJointCells(), new Array(12).fill("0.0"));
  el("gait").value = "joint";
  el("gait").dispatchEvent(new Event("change"));
  assert.equal(window.dog1.state.gait, "joint", "joint mode should succeed when all 12 joints are finite");
  assert.equal(el("leg-FL").disabled, false);

  sendTelemetry(ws, "idle", { joints: mixed });
  tickUi();
  el("gait").value = "joint";
  el("gait").dispatchEvent(new Event("change"));
  assert.equal(window.dog1.state.gait, "stand",
    "OPUS-R8-2: setGait('joint') with a null joint while already in joint mode must fall back to 'stand'");
  assert.equal(el("gait").value, "stand");
  assert.equal(el("leg-FL").disabled, true);

  // Case 4: null roll/pitch with imu_ok=true must render "—" rather than coercing null to 0.0.
  sendTelemetry(ws, "idle", { imu_ok: true, roll: null, pitch: null, joints: new Array(12).fill(0) });
  tickUi();
  const dl = el("telemetry").children[0];
  const rpIdx = dl.children.findIndex((n) => n.tagName === "DT" && n.textContent === "Roll / pitch");
  assert.ok(rpIdx >= 0);
  assert.equal(dl.children[rpIdx + 1].textContent, "—° / —°");
});

test("CARBON-R10-1/2/3: joint-mode projection, mrad boundary quantization, reconnect cleanup, range dash, and autofill keydown", async () => {
  const { mradPoseAllowedF32 } = await import("../src/protocol.js");
  const ws = connectAsDriver();

  // 1. CARBON-R10-1 / OPUS-R11-3: Entering joint mode with FL resting at 30.4 deg and FR at
  // (-21.5, -21.5) deg (legal to arm under D44, outside running soft limits) projects them into
  // allowed mrad poses so sentJoints is valid and sibling sliders (#j1) remain responsive, while
  // warning the operator on FL/FR (and showing no warning on in-limit BL/BR) per D32.
  const d44Joints = [30.4 * Math.PI / 180, 0, 0, 0, -21.5 * Math.PI / 180, -21.5 * Math.PI / 180, 0, 0, 0, 0, 0, 0];
  sendTelemetry(ws, "idle", { joints: d44Joints });
  tickUi();
  el("gait").value = "joint";
  el("gait").dispatchEvent(new Event("change"));
  assert.equal(window.dog1.state.gait, "joint");
  assert.match(el("leg-FL-warn").textContent, /outside the joint limits.*nearest allowed pose/);
  assert.match(el("leg-FR-warn").textContent, /outside the joint limits.*nearest allowed pose/);
  assert.equal(el("leg-BL-warn").textContent, "");
  assert.equal(el("leg-BR-warn").textContent, "");
  assert.equal(window.dog1.state.blocked[0], false);
  const flSent0 = window.dog1.state.sentJoints.slice(0, 3);
  assert.equal(
    mradPoseAllowedF32(LIMITS, "front", ...flSent0.map((r) => Math.round(r * 1000))),
    true,
    `FL sentJoints must pass float32 mrad guard: ${flSent0}`,
  );
  // Dragging sibling slider #j1 to 10 deg updates sentJoints[1] while keeping the live telemetry
  // pre-arm warning honest (now pointing to the slider pose) until telemetry returns inside limits
  // or the robot arms (CARBON-R13-1).
  el("j1").value = "10";
  el("j1").dispatchEvent(new Event("input"));
  assert.ok(window.dog1.state.sentJoints[1] > 0.17, `sibling slider j1 locked out: ${window.dog1.state.sentJoints[1]}`);
  assert.match(el("leg-FL-warn").textContent, /outside the joint limits.*slider pose/);
  // Once live FL telemetry returns inside limits, the warning clears while preserving the edited slider.
  const flInLimits = [...d44Joints];
  flInLimits[0] = 0;
  sendTelemetry(ws, "idle", { joints: flInLimits });
  assert.equal(el("leg-FL-warn").textContent, "");
  assert.ok(window.dog1.state.sentJoints[1] > 0.17, "edited slider must not be overwritten by idle telemetry");

  // 2. CARBON-R10-1: Dragging slider #j0 to +30.0 deg and coupled boundary (-21.0, -19.0) passes
  // without warning and quantizes inward to float32-allowed mrad (never +-524 mrad).
  el("j0").value = "30";
  el("j0").dispatchEvent(new Event("input"));
  assert.equal(el("leg-FL-warn").textContent, "");
  assert.equal(Math.round(window.dog1.state.sentJoints[0] * 1000), 523);
  el("j1").value = "-21";
  el("j1").dispatchEvent(new Event("input"));
  el("j2").value = "-19";
  el("j2").dispatchEvent(new Event("input"));
  assert.equal(el("leg-FL-warn").textContent, "");
  const flBoundary = window.dog1.state.sentJoints.slice(0, 3).map((r) => Math.round(r * 1000));
  assert.equal(mradPoseAllowedF32(LIMITS, "front", ...flBoundary), true, `boundary mrad rejected: ${flBoundary}`);

  // 3. CARBON-R10-1: Triggering a genuine limit warning and then reconnecting clears warnings, blocked, and sliders.
  el("j1").value = "-40";
  el("j1").dispatchEvent(new Event("input"));
  el("j2").value = "-40";
  el("j2").dispatchEvent(new Event("input"));
  assert.equal(window.dog1.state.blocked[0], true);
  assert.notEqual(el("leg-FL-warn").textContent, "");
  const ws2 = connectAsDriver();
  assert.deepEqual(window.dog1.state.blocked, [false, false, false, false]);
  assert.equal(el("leg-FL-warn").textContent, "");
  assert.equal(window.dog1.state.sentJoints[0], 0);
  assert.equal(el("j0-value").textContent, "0.0°");

  // 4. CARBON-R10-2: range_mm === 0 or null renders "—", positive renders "<N> mm".
  sendTelemetry(ws2, "idle", { range_mm: 0, obstacle_stop: true });
  tickUi();
  let dl = el("telemetry").children[0];
  let rIdx = dl.children.findIndex((n) => n.tagName === "DT" && n.textContent === "Range");
  assert.equal(dl.children[rIdx + 1].textContent, "—");
  sendTelemetry(ws2, "idle", { range_mm: null });
  tickUi();
  dl = el("telemetry").children[0];
  rIdx = dl.children.findIndex((n) => n.tagName === "DT" && n.textContent === "Range");
  assert.equal(dl.children[rIdx + 1].textContent, "—");
  sendTelemetry(ws2, "idle", { range_mm: 800 });
  tickUi();
  dl = el("telemetry").children[0];
  rIdx = dl.children.findIndex((n) => n.tagName === "DT" && n.textContent === "Range");
  assert.equal(dl.children[rIdx + 1].textContent, "800 mm");

  // 5. CARBON-R10-3: Synthetic browser autofill keydown event without e.key does not throw.
  const autofillEv = new Event("keydown", { cancelable: true });
  Object.defineProperty(autofillEv, "target", { value: el("robot-url") });
  assert.doesNotThrow(() => globalThis.window.dispatchEvent(autofillEv));

  // 6. OPUS-R12-1 / OPUS-R13-2 / CARBON-R13-1: Pre-arm D44 warnings derive purely from current
  // state while disarmed, unedited legs re-sync sliders & sentJoints to live telemetry on hand
  // repositioning, slider edits preserve D44 pose-fault warnings, hand overshoot re-warns, and
  // already-active mode suppresses pre-arm warnings.
  const d44FarJoints = [
    0, -35 * Math.PI / 180, -35 * Math.PI / 180,  // FL: outside D44 arming band -> pose fault
    36 * Math.PI / 180, 0, 0,                      // FR: outside D44 arming band -> pose fault
    30.4 * Math.PI / 180, 0, 0,                    // BL: inside D44 arming band -> arming moves it
    0, 0, 0,                                       // BR: inside running limits -> no warning
  ];
  sendTelemetry(ws2, "idle", { joints: d44FarJoints });
  tickUi();
  el("gait").value = "joint";
  el("gait").dispatchEvent(new Event("change"));
  assert.match(el("leg-FL-warn").textContent, /arming will fault \(pose\); move the leg back by hand$/);
  assert.match(el("leg-FR-warn").textContent, /arming will fault \(pose\); move the leg back by hand$/);
  assert.doesNotMatch(el("leg-FL-warn").textContent, /\bD\d+\b/);
  assert.doesNotMatch(el("leg-FR-warn").textContent, /\bD\d+\b/);
  assert.match(el("leg-BL-warn").textContent, /outside the joint limits.*arming moves it to the nearest allowed pose/);
  assert.equal(el("leg-BR-warn").textContent, "");

  // Case B (OPUS-R13-2): Moving unedited FL by hand from (0,-35,-35) to (0,0,0) in idle clears the
  // warning AND re-syncs sentJoints + sliders to (0,0,0) immediately (no 20 deg jump on arming).
  const flFixed = [...d44FarJoints];
  flFixed[0] = 0; flFixed[1] = 0; flFixed[2] = 0;
  sendTelemetry(ws2, "idle", { joints: flFixed });
  assert.equal(el("leg-FL-warn").textContent, "");
  for (let k = 0; k < 3; k += 1) {
    assert.ok(Math.abs(window.dog1.state.sentJoints[k]) < 0.001, `FL sentJoints[${k}] stayed stale: ${window.dog1.state.sentJoints[k]}`);
    assert.equal(el(`j${k}-value`).textContent, "0.0°");
  }
  assert.match(el("leg-FR-warn").textContent, /arming will fault \(pose\)/);

  // Case C (OPUS-R13-2): Entering far outside at (35,-35,-35) and moving by hand into the D44 band
  // at (31,0,0) re-syncs FL target to the nearest allowed pose of (31,0,0) (~29.97, 0, 0).
  const flBandStart = [...d44FarJoints];
  flBandStart[0] = 35 * Math.PI / 180; flBandStart[1] = -35 * Math.PI / 180; flBandStart[2] = -35 * Math.PI / 180;
  sendTelemetry(ws2, "idle", { joints: flBandStart });
  assert.match(el("leg-FL-warn").textContent, /arming will fault \(pose\)/);
  const flBandLive = [...d44FarJoints];
  flBandLive[0] = 31 * Math.PI / 180; flBandLive[1] = 0; flBandLive[2] = 0;
  sendTelemetry(ws2, "idle", { joints: flBandLive });
  assert.match(el("leg-FL-warn").textContent, /outside the joint limits.*nearest allowed pose/);
  assert.ok(Math.abs(window.dog1.state.sentJoints[0] - 0.523) < 0.002, `FL abad target wrong: ${window.dog1.state.sentJoints[0]}`);
  assert.ok(Math.abs(window.dog1.state.sentJoints[1]) < 0.001, `FL A target stayed stale: ${window.dog1.state.sentJoints[1]}`);
  assert.ok(Math.abs(window.dog1.state.sentJoints[2]) < 0.001, `FL B target stayed stale: ${window.dog1.state.sentJoints[2]}`);

  // Case CARBON-R13-1(b): Hand overshoot on unedited FL (+36 -> 0 -> -36 deg) clears at 0 and re-warns at -36.
  const flPos36 = [...d44FarJoints]; flPos36[0] = 36 * Math.PI / 180; flPos36[1] = 0; flPos36[2] = 0;
  const flZero = [...d44FarJoints]; flZero[0] = 0; flZero[1] = 0; flZero[2] = 0;
  const flNeg36 = [...d44FarJoints]; flNeg36[0] = -36 * Math.PI / 180; flNeg36[1] = 0; flNeg36[2] = 0;
  sendTelemetry(ws2, "idle", { joints: flPos36 });
  assert.match(el("leg-FL-warn").textContent, /arming will fault \(pose\)/);
  sendTelemetry(ws2, "idle", { joints: flZero });
  assert.equal(el("leg-FL-warn").textContent, "");
  sendTelemetry(ws2, "idle", { joints: flNeg36 });
  assert.match(el("leg-FL-warn").textContent, /arming will fault \(pose\)/);

  // Case CARBON-R13-1(a) + CARBON-R14-2 / OPUS-R14-1: Moving slider #j1 in-bounds OR dragging
  // coupled sliders out-of-bounds (#j1=-30, #j2=-30 -> blocked[0]=true) while live FL is still
  // at -36 deg in idle preserves the D44 pose-fault warning and locks FL out of idle overwrites.
  el("j1").value = "10";
  el("j1").dispatchEvent(new Event("input"));
  assert.match(el("leg-FL-warn").textContent, /arming will fault \(pose\)/);
  el("j1").value = "-30";
  el("j1").dispatchEvent(new Event("input"));
  el("j2").value = "-30";
  el("j2").dispatchEvent(new Event("input"));
  assert.equal(window.dog1.state.blocked[0], true);
  assert.match(el("leg-FL-warn").textContent, /arming will fault \(pose\)/);
  // Restore FL slider in-bounds (10, 0) and confirm live FL returning to 0 clears warn & keeps j1=10.
  el("j1").value = "10";
  el("j1").dispatchEvent(new Event("input"));
  el("j2").value = "0";
  el("j2").dispatchEvent(new Event("input"));
  sendTelemetry(ws2, "idle", { joints: flZero });
  assert.equal(el("leg-FL-warn").textContent, "");
  assert.ok(window.dog1.state.sentJoints[1] > 0.17, "edited FL j1 must survive idle hand move");

  // Case CARBON-R14-1: Armed slider edits (both valid and blocked) reset when leaving armed mode
  // (Disarm -> idle or active -> fault -> idle) so limp legs re-sync to live telemetry instead of
  // re-commanding stale targets on next Arm, while intentional disarmed edits in fault survive Clear fault.
  const allZero = new Array(12).fill(0);
  sendTelemetry(ws2, "active", { joints: allZero });
  el("j1").value = "45";
  el("j1").dispatchEvent(new Event("input"));
  el("j4").value = "-40";
  el("j4").dispatchEvent(new Event("input"));
  el("j5").value = "-40";
  el("j5").dispatchEvent(new Event("input"));
  assert.equal(window.dog1.state.legEdited[0], true);
  assert.equal(window.dog1.state.blocked[1], true);
  el("disarm").click();
  sendTelemetry(ws2, "idle", { joints: allZero, ack: lastSentSeq() });
  assert.deepEqual(window.dog1.state.legEdited, [false, false, false, false]);
  assert.deepEqual(window.dog1.state.blocked, [false, false, false, false]);
  assert.equal(el("leg-FR-warn").textContent, "");
  assert.ok(Math.abs(window.dog1.state.sentJoints[1]) < 0.001, `FL j1 stayed stale after Disarm: ${window.dog1.state.sentJoints[1]}`);
  assert.equal(el("j1-value").textContent, "0.0°");

  // Active -> Fault -> Idle also clears armed edits and re-syncs to live resting pose.
  sendTelemetry(ws2, "active", { joints: allZero });
  el("j1").value = "45";
  el("j1").dispatchEvent(new Event("input"));
  assert.ok(window.dog1.state.sentJoints[1] > 0.7);
  sendTelemetry(ws2, "fault", { joints: allZero, fault: "following" });
  assert.equal(window.dog1.state.legEdited[0], false);
  assert.ok(Math.abs(window.dog1.state.sentJoints[1]) < 0.001, "FL j1 must re-sync on Fault");
  // Intentional slider edit while already disarmed in fault survives Clear fault -> idle.
  el("j1").value = "12";
  el("j1").dispatchEvent(new Event("input"));
  sendTelemetry(ws2, "idle", { joints: allZero });
  assert.equal(window.dog1.state.legEdited[0], true);
  assert.ok(window.dog1.state.sentJoints[1] > 0.2, "intentional fault-mode pre-arm edit must survive Clear fault");

  // Case CARBON-R13-1(c): Entering joint mode while already active suppresses pre-arm warnings.
  el("gait").value = "stand";
  el("gait").dispatchEvent(new Event("change"));
  assert.equal(el("leg-FR-warn").textContent, "");
  assert.equal(el("leg-BL-warn").textContent, "");
  sendTelemetry(ws2, "active", { joints: d44FarJoints });
  el("gait").value = "joint";
  el("gait").dispatchEvent(new Event("change"));
  assert.equal(el("leg-FL-warn").textContent, "");
  assert.equal(el("leg-FR-warn").textContent, "");
  assert.equal(el("leg-BL-warn").textContent, "");
  // Leaving joint mode clears remaining state.
  el("gait").value = "stand";
  el("gait").dispatchEvent(new Event("change"));
});

test("R16 (NEON-R15-1 / CARBON-R15-1 / OPUS-R15-6 f3): local Disarm resyncs immediately before idle telemetry and preserves post-Disarm edits", () => {
  nowMs = 12000;
  const ws = connectAsDriver();
  const allZero = new Array(12).fill(0);
  sendTelemetry(ws, "idle", { joints: allZero });
  el("gait").value = "joint";
  el("gait").dispatchEvent(new Event("change"));
  el("arm").click();
  tickCommands(4);
  assert.equal(window.dog1.arm.state, "on");

  for (const armedMode of ["active", "holding"]) {
    sendTelemetry(ws, armedMode, { joints: allZero, ack: lastSentSeq() });
    el("j1").value = "45";
    el("j1").dispatchEvent(new Event("input"));
    el("j4").value = "-40";
    el("j4").dispatchEvent(new Event("input"));
    el("j5").value = "-40";
    el("j5").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], true);
    assert.equal(window.dog1.state.blocked[1], true);
    assert.match(el("leg-FR-warn").textContent, /outside the joint limits: holding the last allowed pose/);

    sentControl.length = 0;
    // Click Disarm BEFORE any idle telemetry arrives.
    el("disarm").click();
    assert.deepEqual(window.dog1.state.legEdited, [false, false, false, false], `${armedMode}: legEdited must clear immediately`);
    assert.deepEqual(window.dog1.state.blocked, [false, false, false, false], `${armedMode}: blocked must clear immediately after projection`);
    assert.equal(el("leg-FR-warn").textContent, "", `${armedMode}: FR warn must clear immediately`);
    assert.ok(Math.abs(window.dog1.state.sentJoints[1]) < 0.001, `${armedMode}: FL sentJoints[1] stayed stale before idle: ${window.dog1.state.sentJoints[1]}`);
    assert.equal(el("j1-value").textContent, "0.0°", `${armedMode}: FL j1 readout stayed stale before idle`);
    assert.equal(el("j4-value").textContent, "0.0°", `${armedMode}: FR j4 readout stayed stale before idle`);
    assert.equal(el("j5-value").textContent, "0.0°", `${armedMode}: FR j5 readout stayed stale before idle`);
    assert.ok(sentControl.length >= 1, `${armedMode}: disarmNow must transmit immediately`);
    const disarmCmd = sentControl[sentControl.length - 1];
    assert.equal(disarmCmd.enable, false);
    assert.ok(Math.abs(disarmCmd.joints[1]) < 0.001, `${armedMode}: Disarm packet carried stale FL joint target ${disarmCmd.joints[1]}`);

    // Operator edits FL slider right after clicking Disarm, BEFORE delayed idle telemetry arrives.
    el("j1").value = "15";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], true);
    assert.ok(window.dog1.state.sentJoints[1] > 0.25);

    // Delayed idle telemetry arrives -> MUST NOT clobber the post-Disarm edit!
    sendTelemetry(ws, "idle", { joints: allZero, ack: lastSentSeq() });
    assert.equal(window.dog1.state.legEdited[0], true, `${armedMode}: delayed idle clobbered post-Disarm edit`);
    assert.ok(window.dog1.state.sentJoints[1] > 0.25, `${armedMode}: delayed idle overwrote post-Disarm sentJoints[1]`);
    assert.equal(el("j1-value").textContent, "15.0°");

    // Re-arm for next iteration.
    el("arm").click();
    tickCommands(4);
  }
});

test("R16 (MAJOR-3 / OPUS-R15-6 f1): unexpected active|holding -> idle disarms arm and resets armed joint edits", () => {
  nowMs = 14000;
  const ws = connectAsDriver();
  const allZero = new Array(12).fill(0);
  sendTelemetry(ws, "idle", { joints: allZero });
  el("gait").value = "joint";
  el("gait").dispatchEvent(new Event("change"));

  for (const armedMode of ["active", "holding"]) {
    el("arm").click();
    tickCommands(4);
    assert.equal(window.dog1.arm.state, "on");
    sendTelemetry(ws, armedMode, { joints: allZero, ack: lastSentSeq() });

    el("j1").value = "40";
    el("j1").dispatchEvent(new Event("input"));
    el("j4").value = "-40";
    el("j4").dispatchEvent(new Event("input"));
    el("j5").value = "-40";
    el("j5").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], true);
    assert.equal(window.dog1.state.blocked[1], true);

    // Unexpected transition to idle (remote Disarm or Teensy brownout/reset) with NO local disarm click.
    sentControl.length = 0;
    sendTelemetry(ws, "idle", { joints: allZero });
    assert.equal(window.dog1.arm.state, "off", `${armedMode} -> idle must disarm ArmSequencer`);
    assert.ok(el("drive-readout").textContent.startsWith("disarmed"),
      `${armedMode} -> idle left stale #drive-readout: ${el("drive-readout").textContent}`);
    tickCommands(3);
    assert.ok(sentControl.length === 3 && sentControl.every((c) => c.enable === false),
      `${armedMode} -> idle kept streaming enable:true: ${JSON.stringify(sentControl)}`);
    assert.deepEqual(window.dog1.state.legEdited, [false, false, false, false]);
    assert.deepEqual(window.dog1.state.blocked, [false, false, false, false]);
    assert.ok(Math.abs(window.dog1.state.sentJoints[1]) < 0.001, `${armedMode} -> idle did not resync FL j1`);
    assert.equal(el("j1-value").textContent, "0.0°");
    assert.equal(el("leg-FR-warn").textContent, "");
  }
});

test("R16 (NEON-R15-2 / OPUS-R15-6 f2): idle->fault preserves pre-arm edits and null-reading fault preserves blocked warnings", () => {
  nowMs = 16000;
  const ws = connectAsDriver();
  const allZero = new Array(12).fill(0);
  sendTelemetry(ws, "idle", { joints: allZero });
  el("gait").value = "joint";
  el("gait").dispatchEvent(new Event("change"));

  // Part A (OPUS-R15-6 f2 / NEON-R15-2): Pre-arm slider edits in idle survive idle -> fault
  // (including when a leg has null driver_silent readings) and preserve state.blocked + limit warning.
  el("j1").value = "15";
  el("j1").dispatchEvent(new Event("input"));
  el("j4").value = "-40";
  el("j4").dispatchEvent(new Event("input"));
  el("j5").value = "-40";
  el("j5").dispatchEvent(new Event("input"));
  assert.equal(window.dog1.state.legEdited[0], true);
  assert.equal(window.dog1.state.blocked[1], true);

  const idleFaultNull = [...allZero];
  idleFaultNull[4] = null;
  sendTelemetry(ws, "fault", { joints: idleFaultNull, fault: "driver_silent", fault_node: 5 });
  assert.equal(window.dog1.state.legEdited[0], true, "OPUS-R15-6: idle->fault must preserve pre-arm FL edit");
  assert.ok(window.dog1.state.sentJoints[1] > 0.25, "OPUS-R15-6: idle->fault wiped pre-arm sentJoints[1]");
  assert.equal(window.dog1.state.blocked[1], true, "NEON-R15-2: idle->fault with null reading must preserve blocked[1]");
  assert.match(el("leg-FR-warn").textContent, /outside the joint limits: holding the last allowed pose/);

  // Part B (CARBON-R15-1 / NEON-R15-2): Active -> Fault with driver_silent (null readings on FL & FR)
  // clears stale armed targets (projecting finite sibling readings with 0 fallback), preserves the
  // blocked === !jointPoseAllowed invariant, prevents stale armed targets leaking if a sibling slider
  // is nudged before Clear fault, and lets untouched legs snap to live readings once finite again.
  sendTelemetry(ws, "idle", { joints: allZero });
  sendTelemetry(ws, "active", { joints: allZero });
  el("j1").value = "45";
  el("j1").dispatchEvent(new Event("input"));
  el("j4").value = "-40";
  el("j4").dispatchEvent(new Event("input"));
  el("j5").value = "-40";
  el("j5").dispatchEvent(new Event("input"));
  assert.equal(window.dog1.state.blocked[1], true);

  const bothSilent = [...allZero];
  bothSilent[1] = null;  // FL joint A driver_silent / turn_lost
  bothSilent[4] = null;  // FR joint A driver_silent / turn_lost
  sendTelemetry(ws, "fault", { joints: bothSilent, fault: "driver_silent", fault_node: 2 });
  assert.equal(window.dog1.state.legEdited[0], false);
  assert.equal(window.dog1.state.legEdited[1], false);
  assert.ok(Math.abs(window.dog1.state.sentJoints[1]) < 0.001, "CARBON-R15-1: null FL joint must not retain stale armed 45°");
  assert.equal(el("j1-value").textContent, "0.0°");
  assert.equal(window.dog1.state.blocked[1], false, "projected fallback pose is legal so blocked[1] must be false");
  assert.equal(el("j4-value").textContent, "0.0°");
  assert.equal(el("j5-value").textContent, "0.0°");
  assert.equal(el("leg-FR-warn").textContent, "");

  // Nudge sibling slider j0 = 5° on FL during fault, then reseat node 2 & Clear fault -> idle:
  // FL keeps the intentional 5° nudge on j0 and 0° on j1 (NEVER stale armed 45°!), while untouched FR
  // snaps to its newly finite live telemetry (10° on j4).
  el("j0").value = "5";
  el("j0").dispatchEvent(new Event("input"));
  const recovered = [...allZero];
  recovered[4] = 10 * Math.PI / 180;
  sendTelemetry(ws, "idle", { joints: recovered });
  assert.equal(el("j0-value").textContent, "5.0°");
  assert.equal(el("j1-value").textContent, "0.0°", "CARBON-R15-1: stale armed 45° must not leak across Clear fault");
  assert.ok(Math.abs(window.dog1.state.sentJoints[1]) < 0.001);
  assert.equal(el("j4-value").textContent, "10.0°", "untouched FR must snap to live telemetry once finite");
  assert.ok(Math.abs(window.dog1.state.sentJoints[4] - recovered[4]) < 0.002);

  // Part C (CARBON-R15-2 / MINOR-4): Non-driver viewer calling link.sendNow() with pending clearFault
  // or arm state must not mutate clearFault, arm.state, or lastCommand, and sends 0 frames.
  ws.dispatchEvent(new MessageEvent("message", {
    data: JSON.stringify({ type: "hello", driver: false, has_driver: true, source: "sim" }),
  }));
  window.dog1.state.clearFault = 3;
  window.dog1.state.lastCommand = null;
  sentControl.length = 0;
  window.dog1.state.link.sendNow();
  assert.equal(window.dog1.state.clearFault, 3, "viewer sendNow must not decrement clearFault");
  assert.equal(window.dog1.state.lastCommand, null, "viewer sendNow must not overwrite lastCommand");
  assert.equal(sentControl.length, 0, "viewer sendNow must not send clear_fault");
  window.dog1.state.clearFault = 0;
});

test("R16 M3: D44 boundary telemetry within +-0.5 mrad warns 'may fault' instead of false 'will fault'", () => {
  nowMs = 18000;
  const ws = connectAsDriver();
  const q = new Array(12).fill(0);
  q[0] = 0.582;  // FL: 582 mrad (33.346 deg) straddles 33.333 deg within +-0.5 mrad quantization band
  q[3] = 0.583;  // FR: 583 mrad (33.403 deg) strictly outside even at -0.5 mrad -> guaranteed fault
  q[6] = 0.581;  // BL: 581 mrad (33.289 deg) strictly inside D44 even at +0.5 mrad -> arming moves it
  sendTelemetry(ws, "idle", { joints: q });
  el("gait").value = "joint";
  el("gait").dispatchEvent(new Event("change"));
  assert.match(el("leg-FL-warn").textContent, /reading near the arming joint limit.*arming may fault \(pose\); move the leg back by hand$/);
  assert.match(el("leg-FR-warn").textContent, /arming will fault \(pose\); move the leg back by hand$/);
  assert.doesNotMatch(el("leg-FL-warn").textContent, /\bD\d+\b/);
  assert.doesNotMatch(el("leg-FR-warn").textContent, /\bD\d+\b/);
  assert.match(el("leg-BL-warn").textContent, /outside the joint limits.*nearest allowed pose/);
  assert.equal(el("leg-BR-warn").textContent, "");
});

test("OPUS-R18-1 (J1): demoted driver stops sending plain stops, clears timer, and cannot re-arm as viewer", () => {
  nowMs = 20000;
  const ws = connectAsDriver();
  sendTelemetry(ws, "idle");  // sets allowDisarmSend = true so currentCommand(false) would emit a plain stop
  assert.equal(window.dog1.state.allowDisarmSend, true);

  el("arm").click();
  tickCommands(3);
  assert.equal(window.dog1.arm.state, "on");
  assert.equal(sentControl.length, 3);
  const timerId = window.dog1.state.link.timer;
  assert.notEqual(timerId, null);
  const cmdInterval = intervals.get(timerId);
  assert.ok(cmdInterval, "expected active command interval for driver");

  // Another client takes the driver seat -> hello{driver:false}.
  sentControl.length = 0;
  ws.dispatchEvent(new MessageEvent("message", {
    data: JSON.stringify({ type: "hello", driver: false, has_driver: true, source: "sim" }),
  }));
  assert.equal(window.dog1.state.link.driver, false);
  assert.equal(window.dog1.state.link.timer, null, "OPUS-R18-1: demoted driver must clear link.timer");
  assert.equal(intervals.has(timerId), false, "OPUS-R18-1: demoted driver interval must be removed");
  assert.equal(window.dog1.arm.state, "off");
  assert.equal(window.dog1.state.clearFault, 0);

  // Advance 20 command periods: zero control frames may be sent (otherwise plain stops disarm
  // the new driver and reclaim the seat after the 0.5 s grace window).
  tickCommands(20);
  assert.equal(sentControl.length, 0, `OPUS-R18-1: demoted page kept sending stops: ${JSON.stringify(sentControl)}`);

  // Even invoking the captured interval callback directly must send 0 frames while driver === false.
  cmdInterval.fn();
  assert.equal(sentControl.length, 0, "OPUS-R18-1: interval callback emitted a stop after demotion");

  // Fresh idle telemetry as non-driver viewer keeps Arm disabled and blocked.
  sendTelemetry(ws, "idle");
  tickUi();
  assert.equal(el("arm").disabled, true, "Arm must stay disabled for non-driver viewer");
  el("arm").dispatchEvent(new Event("click"));
  dispatchBodyEnter();
  assert.equal(window.dog1.arm.state, "off", "non-driver viewer must not arm");
});

test("OPUS-R18-1 (J2): idle -> fault (refused Arm) disarms local arm, updates readout, and never streams enable:true", () => {
  nowMs = 22000;
  const ws = connectAsDriver();
  sendTelemetry(ws, "idle");

  // Case A: Operator clicks Arm while idle -> ArmSequencer reaches 'on', firmware refuses directly
  // with idle -> fault (prevConfirmedMode === 'idle', so leftArmed is false; Fault handler is the sole guard).
  el("arm").click();
  tickCommands(3);
  assert.equal(window.dog1.arm.state, "on");
  assert.equal(sentControl[sentControl.length - 1].enable, true);

  sentControl.length = 0;
  sendTelemetry(ws, "fault", { fault: "pose", fault_node: 1 });
  assert.equal(window.dog1.arm.state, "off", "OPUS-R18-1: idle -> fault must disarm local ArmSequencer");
  tickUi();
  assert.ok(el("drive-readout").textContent.startsWith("disarmed"),
    `OPUS-R18-1: #drive-readout claimed armed in fault: ${el("drive-readout").textContent}`);
  assert.equal(el("drive-readout").textContent.startsWith("on"), false);

  tickCommands(5);
  assert.equal(sentControl.length, 5);
  assert.ok(sentControl.every((c) => c.enable === false),
    `OPUS-R18-1: kept sending enable:true during fault: ${JSON.stringify(sentControl)}`);

  // Clicking Clear fault sends clear_fault:true with enable:false, and Disarm clears pending clearFault.
  sentControl.length = 0;
  el("clear-fault").click();
  assert.ok(window.dog1.state.clearFault > 0);
  tickCommands(2);
  assert.ok(sentControl.length === 2 && sentControl.every((c) => c.enable === false && c.clear_fault === true),
    `Clear fault commands invalid: ${JSON.stringify(sentControl)}`);
  el("disarm").click();
  assert.equal(window.dog1.state.clearFault, 0, "disarmNow() must clear pending clearFault");
  assert.equal(sentControl[sentControl.length - 1].clear_fault, false);
  assert.equal(sentControl[sentControl.length - 1].enable, false);

  // Returning to idle after Clear fault must stay disarmed (never re-stream enable:true).
  sentControl.length = 0;
  sendTelemetry(ws, "idle");
  tickCommands(3);
  assert.ok(sentControl.length === 3 && sentControl.every((c) => c.enable === false && c.clear_fault === false),
    `Post-fault idle streamed enable:true: ${JSON.stringify(sentControl)}`);

  // Case B: Firmware faults while ArmSequencer is still in 'arming' (0 ticks elapsed after Arm click).
  el("arm").click();
  assert.equal(window.dog1.arm.state, "arming");
  sentControl.length = 0;
  sendTelemetry(ws, "fault", { fault: "tilt" });
  assert.equal(window.dog1.arm.state, "off", "OPUS-R18-1: idle -> fault during 'arming' must disarm");
  tickCommands(4);
  assert.ok(sentControl.length === 4 && sentControl.every((c) => c.enable === false),
    `OPUS-R18-1: 'arming' -> fault kept arming into enable:true: ${JSON.stringify(sentControl)}`);
});

test("OPUS-R18-1 (J3): window blur drops held drive keys while document remains visible", () => {
  nowMs = 24000;
  const ws = connectAsDriver();
  sendTelemetry(ws, "idle");
  el("arm").click();
  tickCommands(3);
  sendTelemetry(ws, "active");
  assert.equal(globalThis.document.hidden, false);

  try {
    const keyDownW = new Event("keydown", { cancelable: true });
    Object.defineProperties(keyDownW, {
      key: { value: "w" },
      code: { value: "KeyW" },
      repeat: { value: false },
      target: { value: globalThis.document.body },
    });
    globalThis.window.dispatchEvent(keyDownW);
    assert.equal(window.dog1.state.keys.has("w"), true);
    assert.ok(window.dog1.drive().vx > 0, "holding 'w' must produce positive forward velocity");
    sentControl.length = 0;
    tickCommands(1);
    assert.ok(sentControl.length === 1 && sentControl[0].vx > 0);

    // Window loses focus (alt-tab / click another window) while document.hidden stays false.
    globalThis.window.dispatchEvent(new Event("blur"));
    assert.equal(globalThis.document.hidden, false);
    assert.equal(window.dog1.state.windowBlurred, true);
    assert.equal(window.dog1.state.keys.size, 0, "OPUS-R18-1: window blur must clear held drive keys");
    assert.deepEqual(
      { vx: window.dog1.drive().vx, vy: window.dog1.drive().vy, wz: window.dog1.drive().wz },
      { vx: 0, vy: 0, wz: 0 },
      "OPUS-R18-1: window blur must zero currentDrive()",
    );
    sentControl.length = 0;
    tickCommands(2);
    assert.equal(sentControl.length, 2);
    assert.ok(sentControl.every((c) => c.vx === 0 && c.vy === 0 && c.wz === 0),
      `OPUS-R18-1: commands after window blur kept nonzero velocity: ${JSON.stringify(sentControl)}`);
  } finally {
    globalThis.window.dispatchEvent(new Event("focus"));
    assert.equal(window.dog1.state.windowBlurred, false);
  }
});

test("OPUS-R21-1 / NEON-R22-2 / CARBON-R22-2: connect() resets video state and canvas and guards in-flight decode across reconnect to video:false", async () => {
  nowMs = 25000;
  const canvas = el("video");
  const ctx = canvas._ctx;
  const savedCreateImageBitmap = globalThis.createImageBitmap;
  const closedBmps = [];
  let pendingResolve = null;
  let pendingReject = null;
  let mode = "immediate";
  globalThis.createImageBitmap = () => {
    if (mode === "immediate") {
      const bmp = { width: 1280, height: 720, close() { closedBmps.push(this); } };
      return Promise.resolve(bmp);
    }
    if (mode === "pending-resolve") {
      return new Promise((resolve) => { pendingResolve = resolve; });
    }
    return new Promise((_, reject) => { pendingReject = reject; });
  };
  try {
    // Link 1: healthy video session receives 2 frames, then starts an in-flight 3rd decode.
    sentControl.length = 0;
    ctx.drawn.length = 0;
    ctx.clears.length = 0;
    el("connect").dispatchEvent(new Event("click"));
    const ws1 = latestControlWS();
    const vid1 = fakeSockets[fakeSockets.length - 1];
    ws1.readyState = FakeWS.OPEN;
    vid1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    vid1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, source: "sim", video: true }),
    }));
    vid1.dispatchEvent(new MessageEvent("message", { data: new Uint8Array([0xff, 0xd8]).buffer }));
    await new Promise((r) => setTimeout(r, 0));
    vid1.dispatchEvent(new MessageEvent("message", { data: new Uint8Array([0xff, 0xd8]).buffer }));
    await new Promise((r) => setTimeout(r, 0));
    runIntervals(1000);
    assert.equal(window.dog1.state.frames, 2);
    assert.equal(ctx.drawn.length, 2);
    assert.equal(el("video-status").textContent, "1280x720, 2 fps, 2 frames");

    // Start an in-flight decode on Link 1 that will resolve only AFTER reconnecting to Link 2.
    mode = "pending-resolve";
    vid1.dispatchEvent(new MessageEvent("message", { data: new Uint8Array([0xff, 0xd8]).buffer }));
    assert.equal(window.dog1.state.decoding, true);
    assert.equal(typeof pendingResolve, "function");

    // Reconnect to Link 2 (camera unavailable: hello.video === false) WITHOUT manually zeroing frames!
    ctx.drawn.length = 0;
    ctx.clears.length = 0;
    el("connect").dispatchEvent(new Event("click"));
    assert.equal(window.dog1.state.frames, 0, "NEON-R22-2: connect() must reset state.frames");
    assert.equal(window.dog1.state.frameErrors, 0, "NEON-R22-2: connect() must reset state.frameErrors");
    assert.deepEqual(window.dog1.state.frameSize, [0, 0], "NEON-R22-2: connect() must reset state.frameSize");
    assert.equal(window.dog1.state.fps, 0, "NEON-R22-2: connect() must reset state.fps");
    assert.equal(window.dog1.state.pendingFrame, null, "NEON-R22-2: connect() must clear pendingFrame");
    assert.equal(el("video-status").textContent, "no video", "NEON-R22-2: connect() must reset #video-status");
    assert.deepEqual(ctx.clears, [{ x: 0, y: 0, w: 1280, h: 720 }], "NEON-R22-2: connect() must clear canvas");

    const ws2 = latestControlWS();
    const vid2 = fakeSockets[fakeSockets.length - 1];
    ws2.readyState = FakeWS.OPEN;
    vid2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    vid2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, source: "pi", video: false }),
    }));
    assert.equal(el("link-status").textContent, "driving (pi), no video");
    assert.match(el("video-status").textContent, /camera unavailable/i,
      "NEON-R22-2: hello{video:false} must immediately report camera unavailable after reconnect");

    // Stale Link 1 decode resolves now: must close bitmap, NOT draw onto canvas, and NOT increment frames.
    const staleBmp = { width: 1280, height: 720, close() { closedBmps.push(this); } };
    pendingResolve(staleBmp);
    await new Promise((r) => setTimeout(r, 0));
    assert.ok(closedBmps.includes(staleBmp), "CARBON-R22-2: stale decoded bitmap must be closed");
    assert.equal(ctx.drawn.length, 0, "CARBON-R22-2: stale Link 1 frame must not paint on Link 2 canvas");
    assert.equal(window.dog1.state.frames, 0, "CARBON-R22-2: stale Link 1 frame must not increment Link 2 frames");

    runIntervals(1000);
    assert.equal(window.dog1.state.fps, 0, "framesAtLastTick must reset in connect() so fps never goes negative");
    assert.match(el("video-status").textContent, /camera unavailable/i,
      "everySecond() must keep reporting camera unavailable after reconnect");

    // Also verify a stale failed decode from an old link does not increment frameErrors on the new link.
    mode = "pending-reject";
    vid2.dispatchEvent(new MessageEvent("message", { data: new Uint8Array([0x00]).buffer }));
    assert.equal(typeof pendingReject, "function");
    el("connect").dispatchEvent(new Event("click"));
    pendingReject(new Error("corrupt jpeg"));
    await new Promise((r) => setTimeout(r, 0));
    assert.equal(window.dog1.state.frameErrors, 0, "stale decode error must not increment new link frameErrors");
  } finally {
    if (savedCreateImageBitmap === undefined) delete globalThis.createImageBitmap;
    else globalThis.createImageBitmap = savedCreateImageBitmap;
  }
});

test("OPUS-R21-2 / OPUS-R22-2: double Arm in lag window stays idempotent, while lost edge / Teensy reset mid-arm recovers cleanly", () => {
  nowMs = 26000;
  const ws = connectAsDriver();
  sendTelemetry(ws, "idle");
  sentControl.length = 0;

  // First Arm click, then 3 command ticks -> [false, false, true], arm.state === "on", telemetry still "idle".
  el("arm").click();
  tickCommands(3);
  assert.equal(window.dog1.arm.state, "on");
  assert.deepEqual(sentControl.map((c) => c.enable), [false, false, true]);
  assert.equal(el("arm").disabled, true, "OPUS-R21-2: Arm button must disable while arming/armed in idle");

  // One idle telemetry frame inside the lag window (< 300 ms) must NOT drop enable;
  // second Arm attempt (via click, direct dispatch, and Enter) stays idempotent.
  nowMs += 50;
  sendTelemetry(ws, "idle");
  assert.equal(window.dog1.arm.state, "on", "single idle frame in lag window must not disarm");
  assert.equal(el("arm").disabled, true);
  el("arm").dispatchEvent(new Event("click"));
  dispatchBodyEnter();
  tickCommands(2);
  assert.equal(window.dog1.arm.state, "on");
  assert.deepEqual(
    sentControl.map((c) => c.enable),
    [false, false, true, true, true],
    `OPUS-R21-2: second Arm press dropped enable: ${JSON.stringify(sentControl.map((c) => c.enable))}`,
  );

  // Active telemetry arrives -> stays armed, Arm stays disabled while active.
  sendTelemetry(ws, "active", { ack: lastSentSeq() });
  assert.equal(window.dog1.arm.state, "on");
  assert.equal(el("arm").disabled, true, "Arm button must remain disabled while active and armed");

  // Disarm -> Arm race before "idle" telemetry arrives (OPUS-R21-2):
  // Disarm sends enable:false immediately and locks Arm until idle confirms (no stale "resuming").
  sentControl.length = 0;
  el("disarm").click();
  assert.equal(window.dog1.arm.state, "off");
  assert.equal(window.dog1.state.localDisarmPending, true);
  assert.equal(el("arm").disabled, true, "Arm must wait for idle confirmation after local Disarm");
  assert.equal(sentControl.length, 1);
  assert.equal(sentControl[0].enable, false);
  el("arm").dispatchEvent(new Event("click"));
  dispatchBodyEnter();
  assert.equal(window.dog1.arm.state, "off", "Arm before idle telemetry must not enter stale resuming");

  // Once causal "idle" telemetry arrives, Arm re-enables and emits a fresh rising edge.
  // Idle frames arriving during the 2-tick enable:false prelude (including after tick 2 flips
  // arm.state to "on" before tick 3 emits enable:true) must NOT prematurely trip armConfirm.
  sentControl.length = 0;
  sendTelemetry(ws, "idle", { ack: lastSentSeq() });
  assert.equal(window.dog1.state.localDisarmPending, false);
  assert.equal(el("arm").disabled, false);
  el("arm").click();
  tickCommands(2);  // [false, false] -> arm.state === "on", enable:true NOT yet sent
  assert.equal(window.dog1.arm.state, "on");
  assert.deepEqual(sentControl.map((c) => c.enable), [false, false]);
  sendTelemetry(ws, "idle");
  sendTelemetry(ws, "idle");
  sendTelemetry(ws, "idle");
  assert.equal(window.dog1.arm.state, "on", "idle frames before first enable:true must not trip armConfirm");
  tickCommands(1);  // emits first enable:true -> starts armConfirm window
  assert.deepEqual(sentControl.map((c) => c.enable), [false, false, true]);
  const enable1Seq = sentControl[2].seq;
  assert.ok(Number.isSafeInteger(enable1Seq) && enable1Seq > 0, "driver command must carry monotonic seq");

  // NEON-R23-1 / OPUS-R23-1 (A): A burst of 6 pre-arm Idle frames (ack < enable1Seq) at elapsedMs === 0
  // right after enable:true must NOT disarm (no frame-count-only OR trigger).
  assert.equal(LIMITS.arm_confirm_ms, 500, "arm_confirm_ms must match COMMAND_TIMEOUT_MS + DRIVER_FEEDBACK_TIMEOUT_MS");
  const confirmStart = nowMs;
  for (let i = 0; i < 6; i += 1) sendTelemetry(ws, "idle", { ack: enable1Seq - 1 });
  assert.equal(window.dog1.arm.state, "on", "burst of 6 pre-arm Idle frames at elapsedMs === 0 must not disarm");
  assert.equal(window.dog1.state.armNotice, "");
  assert.equal(el("arm").disabled, true);

  // NEON-R23-1 / OPUS-R23-1 (B): Lagging pre-arm Idle telemetry (ack < enable1Seq) across 0..499 ms
  // stays armed and NEVER re-stamps armConfirm.sinceAt (kills mutant M7); at +500 ms without ack >= enable1Seq,
  // pauses safely into awaitingSync (locking #arm disabled and sending a side-effect-free sync probe!).
  sentControl.length = 0;
  sentSync.length = 0;
  for (let dt = 10; dt <= 480; dt += 10) {
    nowMs = confirmStart + dt;
    if (dt % 50 === 0) {
      tickCommands(1);
      assert.equal(sentControl[sentControl.length - 1].enable, true, `unexpected enable:false at +${dt} ms`);
    }
    if (dt % 20 === 0) {
      sendTelemetry(ws, "idle", { ack: enable1Seq - 1 });
      assert.equal(window.dog1.arm.state, "on", `prematurely disarmed at +${dt} ms (< ${LIMITS.arm_confirm_ms} ms)`);
      assert.equal(window.dog1.state.armNotice, "");
    }
  }
  assert.equal(window.dog1.state.armConfirm?.sinceAt, confirmStart,
    "subsequent enable:true ticks must not re-stamp armConfirm.sinceAt (M7)");
  nowMs = confirmStart + 499;
  sendTelemetry(ws, "idle", { ack: enable1Seq - 1 });
  assert.equal(window.dog1.arm.state, "on",
    "OPUS-R24-3: lagging pre-arm Idle at +499 ms (< arm_confirm_ms) must NOT disarm");
  nowMs = confirmStart + 500;
  sentControl.length = 0;
  tickCommands(1);
  assert.equal(window.dog1.arm.state, "off",
    "OPUS-R26-1: unacked armConfirm at +500 ms must pause locally into awaitingSync");
  assert.equal(window.dog1.state.armUnconfirmed, true);
  assert.equal(window.dog1.state.allowDisarmSend, false);
  assert.ok(window.dog1.state.awaitingSync !== null, "must lock behind causal awaitingSync barrier");
  assert.equal(el("arm").disabled, true, "OPUS-R26-1: Arm must stay disabled until causal ack/sync_ack resolves");
  assert.equal(sentControl.length, 0, "must stop streaming commands immediately on pause");
  assert.equal(sentSync.length, 1, "must emit a side-effect-free sync probe on pause");
  assert.match(el("drive-readout").textContent, /^disarmed.*Arm not confirmed: waiting for robot state/);

  // Lagging pre-arm Idle (ack < enable1Seq, sync_ack: null) keeps #arm DISABLED and emits ZERO commands.
  sendTelemetry(ws, "idle", { ack: enable1Seq - 1 });
  assert.equal(el("arm").disabled, true);
  tickCommands(3);
  assert.equal(sentControl.length, 0);

  // Causal Idle confirmation (ack >= enable1Seq OR sync_ack >= awaitingSync.syncSeq) unlocks #arm cleanly!
  const barrierSyncSeq = window.dog1.state.awaitingSync.syncSeq;
  sendTelemetry(ws, "idle", { ack: null, sync_ack: barrierSyncSeq });
  assert.equal(window.dog1.state.awaitingSync, null);
  assert.equal(window.dog1.state.armUnconfirmed, false);
  assert.equal(el("arm").disabled, false, "causal sync_ack + Idle must re-enable Arm");
  assert.match(el("drive-readout").textContent, /^disarmed.*Arm not confirmed: robot still Idle/);

  // Next Arm press clears the notice and produces a fresh rising edge [false, false, true].
  sentControl.length = 0;
  el("arm").click();
  assert.doesNotMatch(el("drive-readout").textContent, /Arm not confirmed/);
  tickCommands(3);
  assert.deepEqual(sentControl.map((c) => c.enable), [false, false, true]);
  const enable2Seq = sentControl[2].seq;

  // Immediate causal expiry: Idle telemetry echoing ack === enable2Seq proves Teensy processed
  // our enable:true and stayed Idle (e.g. lost prelude), immediately disarming and re-enabling #arm!
  nowMs += 20;
  sendTelemetry(ws, "idle", { ack: enable2Seq });
  assert.equal(window.dog1.arm.state, "off", "causal ack >= cmdSeq with Idle must expire immediately");
  assert.equal(window.dog1.state.armConfirm, null);
  assert.equal(window.dog1.state.awaitingSync, null);
  assert.equal(el("arm").disabled, false);
  assert.match(el("drive-readout").textContent, /^disarmed.*Arm not confirmed: robot still Idle/);

  // OPUS-R26-1 (C): Teensy brownout pauses telemetry >= arm_confirm_ms (500 ms), then streams
  // post-reboot Idle (ack: null). App pauses into awaitingSync on outage, keeps #arm disabled across
  // unacked frames, and unlocks immediately once the rebooted Teensy echoes sync_ack.
  sentControl.length = 0;
  sentSync.length = 0;
  el("arm").click();
  tickCommands(3);
  nowMs += LIMITS.arm_confirm_ms + 50;
  tickCommands(1);
  assert.equal(window.dog1.arm.state, "off");
  assert.ok(window.dog1.state.awaitingSync !== null);
  assert.equal(el("arm").disabled, true);
  // Pre-sync post-reboot Idle (ack: null, sync_ack: null) keeps #arm disabled.
  sendTelemetry(ws, "idle", { ack: null, sync_ack: null });
  assert.equal(el("arm").disabled, true);
  // Holding arriving instead of sync_ack (robot actually armed behind stall) clears awaitingSync,
  // keeps allowDisarmSend === false, shows persistent late-stall notice, emits ZERO enable:false,
  // and re-enables Arm so operator can resume cleanly without dropping enable.
  sentControl.length = 0;
  sendTelemetry(ws, "holding", { ack: lastSentSeq() });
  assert.equal(window.dog1.state.awaitingSync, null);
  assert.equal(window.dog1.state.allowDisarmSend, false,
    "OPUS-R24-1 / CARBON-R24-1: Holding after unconfirmed Arm must keep allowDisarmSend false");
  assert.match(el("drive-readout").textContent, /^holding.*Arm confirmed late \(link stall\): robot Holding/);
  tickCommands(2);
  assert.equal(sentControl.length, 0,
    `OPUS-R24-1: Holding after unconfirmed Arm emitted commands: ${JSON.stringify(sentControl)}`);
  assert.equal(el("arm").disabled, false, "Arm must re-enable in Holding");
  el("arm").click();
  assert.doesNotMatch(el("drive-readout").textContent, /Arm confirmed late/);
  tickCommands(5);
  assert.ok(sentControl.every((c) => c.enable === true));
  assert.deepEqual(sentControl.map((c) => c.resume), [false, false, true, true, false]);
});

test("OPUS-R21-3 / CARBON-R22-1 / OPUS-R22-3: pointer vs keyboard focus on buttons and #gait (no-op clicks, Space/WASD, keyboard focus preservation)", () => {
  nowMs = 28000;
  const ws = connectAsDriver();
  sendTelemetry(ws, "idle");
  fakeDoc.activeElement = fakeDoc.body;

  // 1. Pointer-clicking Arm in idle blurs Arm so Space stands even if robot later enters Holding.
  pointerClick(el("arm"));
  assert.equal(fakeDoc.activeElement, fakeDoc.body, "OPUS-R21-3: pointer click on Arm must blur it");
  tickCommands(3);
  sendTelemetry(ws, "active");

  // 2. Pointer-initiated gait change on #gait blurs #gait so W/A/S/D and Space immediately work.
  el("gait").dispatchEvent(new Event("pointerdown"));
  el("gait").focus();
  assert.equal(fakeDoc.activeElement, el("gait"));
  el("gait").value = "trot";
  el("gait").dispatchEvent(new Event("change"));
  assert.equal(window.dog1.state.gait, "trot");
  assert.equal(fakeDoc.activeElement, fakeDoc.body, "OPUS-R21-3 / CARBON-R22-1: pointer gait change must blur #gait");

  const wEv = dispatchKey("w", "KeyW");
  assert.equal(wEv.defaultPrevented, true, "KeyW after gait pick must be handled as drive key");
  assert.equal(window.dog1.state.keys.has("w"), true);
  assert.ok(window.dog1.drive().vx > 0);
  globalThis.window.dispatchEvent(Object.assign(new Event("keyup"), { key: "w", code: "KeyW" }));
  assert.equal(window.dog1.state.keys.size, 0);

  // 2b. No-op mouse click on #gait (focus stays on #gait with no change event):
  // W/S must still drive (with defaultPrevented so <select> typeahead cannot hijack them),
  // Space must still stand (matching index.html), and Arrow keys must pass through to native <select>.
  el("gait").dispatchEvent(new Event("pointerdown"));
  el("gait").focus();
  assert.equal(fakeDoc.activeElement, el("gait"));
  assert.equal(window.dog1.state.gait, "trot");

  const noopW = dispatchKey("w", "KeyW", el("gait"));
  assert.equal(noopW.defaultPrevented, true, "CARBON-R22-1 / OPUS-R22-3: KeyW on focused #gait must drive");
  assert.equal(window.dog1.state.keys.has("w"), true);
  assert.ok(window.dog1.drive().vx > 0);
  globalThis.window.dispatchEvent(Object.assign(new Event("keyup"), { key: "w", code: "KeyW" }));

  const noopS = dispatchKey("s", "KeyS", el("gait"));
  assert.equal(noopS.defaultPrevented, true, "CARBON-R22-1: KeyS on focused #gait must drive without select typeahead");
  assert.ok(window.dog1.drive().vx < 0);
  globalThis.window.dispatchEvent(Object.assign(new Event("keyup"), { key: "s", code: "KeyS" }));

  const noopSpace = dispatchKey(" ", "Space", el("gait"));
  assert.equal(noopSpace.defaultPrevented, true, "CARBON-R22-1 / OPUS-R22-3: Space on focused #gait must stand");
  assert.equal(window.dog1.state.gait, "stand");
  assert.equal(el("gait").value, "stand");

  const noopEnter = dispatchKey("Enter", "Enter", el("gait"));
  assert.equal(noopEnter.defaultPrevented, false, "Enter on focused #gait must pass to native select, not arm");

  // 2c. Keyboard selection on #gait (Tab/focus + ArrowDown + change) must NOT blur #gait to document.body!
  el("gait").focus();
  const arrowDown = dispatchKey("ArrowDown", "ArrowDown", el("gait"));
  el("gait").dispatchEvent(new Event("keydown"));
  assert.equal(arrowDown.defaultPrevented, false, "ArrowDown on #gait must pass to native select");
  el("gait").value = "trot";
  el("gait").dispatchEvent(new Event("change"));
  assert.equal(window.dog1.state.gait, "trot");
  assert.equal(fakeDoc.activeElement, el("gait"), "CARBON-R22-1 / OPUS-R22-3: keyboard change on #gait must keep focus");
  // Space still stands from keyboard-focused #gait, and T trots with preventDefault (no select typeahead).
  const kbSpaceGait = dispatchKey(" ", "Space", el("gait"));
  assert.equal(kbSpaceGait.defaultPrevented, true);
  assert.equal(window.dog1.state.gait, "stand");
  assert.equal(fakeDoc.activeElement, el("gait"));
  const kbT = dispatchKey("t", "KeyT", el("gait"));
  assert.equal(kbT.defaultPrevented, true, "KeyT on focused #gait must be handled by app, not select typeahead");
  assert.equal(window.dog1.state.gait, "trot");
  el("gait").blur();

  // 3. Robot enters Holding while trotting; Space must stand (NOT resume trot via focused Arm!).
  sendTelemetry(ws, "holding");
  sentControl.length = 0;
  const spEv = dispatchKey(" ", "Space");
  assert.equal(spEv.defaultPrevented, true, "Space after pointer-clicked Arm must preventDefault and stand");
  assert.equal(window.dog1.state.gait, "stand", "Space must switch gait to stand");
  assert.equal(window.dog1.arm.state, "on", "Space must not start a Holding resume edge");
  tickCommands(3);
  assert.ok(sentControl.every((c) => c.resume === false && c.gait === "stand"),
    `Space in Holding produced resume edge: ${JSON.stringify(sentControl)}`);

  // 4. Even when pointer-clicking Arm in Holding fails the neutral check (W held), Arm still blurs
  // so releasing W and pressing Space stands without resuming.
  el("gait").dispatchEvent(new Event("pointerdown"));
  el("gait").focus();
  el("gait").value = "trot";
  el("gait").dispatchEvent(new Event("change"));
  window.dog1.state.keys.add("w");
  pointerClick(el("arm"));
  assert.equal(fakeDoc.activeElement, fakeDoc.body, "blocked pointer click on Arm must still blur it");
  window.dog1.state.keys.clear();
  const spEv2 = dispatchKey(" ", "Space");
  assert.equal(spEv2.defaultPrevented, true);
  assert.equal(window.dog1.state.gait, "stand");
  assert.equal(window.dog1.arm.state, "on");

  // 5. Pointer-clicking Disarm, Clear fault, and Connect also blur the button.
  pointerClick(el("disarm"));
  assert.equal(fakeDoc.activeElement, fakeDoc.body, "pointer click on Disarm must blur it");
  sendTelemetry(ws, "fault");
  pointerClick(el("clear-fault"));
  assert.equal(fakeDoc.activeElement, fakeDoc.body, "pointer click on Clear fault must blur it");
  pointerClick(el("connect"));
  assert.equal(fakeDoc.activeElement, fakeDoc.body, "pointer click on Connect must blur it");

  // 6. Keyboard-focused Disarm (Tab / .focus() with no pointer click) preserves C30: Space activates Disarm.
  const ws2 = connectAsDriver();
  sendTelemetry(ws2, "idle");
  el("disarm").focus();
  assert.equal(fakeDoc.activeElement, el("disarm"));
  const kbSpace = dispatchKey(" ", "Space", el("disarm"));
  assert.equal(kbSpace.defaultPrevented, false, "Space on keyboard-focused Disarm must let button activate (C30)");

  // 7. Text input (#robot-url) still accepts typing Space/W while Escape still disarms.
  el("robot-url").focus();
  const urlSpace = dispatchKey(" ", "Space", el("robot-url"));
  const urlW = dispatchKey("w", "KeyW", el("robot-url"));
  assert.equal(urlSpace.defaultPrevented, false);
  assert.equal(urlW.defaultPrevented, false);
  assert.equal(window.dog1.state.keys.size, 0);
  fakeDoc.activeElement = fakeDoc.body;
});

test("OPUS-R21-4 / NEON-R22-1 / OPUS-R22-1: gamepad button held across connect, dropout, pad switch, hidden tab (no hidden rAF), or window blur requires release-before-press", () => {
  nowMs = 30000;
  const ws = connectAsDriver();
  sendTelemetry(ws, "idle");
  const mkPad = (index, pressedBtns, id = "pad-a") => ({
    index,
    id,
    connected: true,
    axes: [0, 0, 0, 0],
    buttons: pressedBtns.map((p) => ({ pressed: p })),
  });
  let currentPads = [];
  globalThis.navigator.getGamepads = () => currentPads;
  try {
    // Ensure absent baseline.
    pollPad();
    assert.equal(window.dog1.arm.state, "off");

    // 1. Pad connects for the first time with A (btn 0) and Y (btn 3, trot) already held down:
    // must latch prev and NOT arm or switch gait!
    currentPads = [mkPad(0, [true, false, false, true])];
    pollPad();
    assert.equal(window.dog1.arm.state, "off", "OPUS-R21-4: initial connect with A held must not arm");
    assert.equal(window.dog1.state.gait, "stand", "OPUS-R21-4: initial connect with Y held must not trot");
    pollPad();
    assert.equal(window.dog1.arm.state, "off");

    // 2. Dropout during a command tick (readPad() sees no pad) followed by pad returning with A still held:
    currentPads = [];
    tickCommands(1);  // calls readPad() while pad is absent
    currentPads = [mkPad(0, [true, false, false, true])];
    pollPad();
    assert.equal(window.dog1.arm.state, "off", "OPUS-R21-4: held A across command-tick dropout must not arm");
    assert.equal(window.dog1.state.gait, "stand");

    // 3. Multi-frame Bluetooth dropout (pollPad sees no pad, then pad reconnects with A still held):
    currentPads = [];
    pollPad();
    currentPads = [mkPad(0, [true, false, false, true])];
    pollPad();
    assert.equal(window.dog1.arm.state, "off", "OPUS-R21-4: held A across rAF dropout must not arm");
    assert.equal(window.dog1.state.gait, "stand");

    // 4. Release A and Y, then press A -> cleanly arms!
    currentPads = [mkPad(0, [false, false, false, false])];
    pollPad();
    assert.equal(window.dog1.arm.state, "off");
    currentPads = [mkPad(0, [true, false, false, false])];
    pollPad();
    assert.equal(window.dog1.arm.state, "arming", "fresh A press after release must arm");

    // 5. Disarm cleanly, then verify a second pad appearing ahead with A already held does not arm.
    el("disarm").click();
    sendTelemetry(ws, "idle", { ack: lastSentSeq() });
    currentPads = [mkPad(1, [false, false, false, false], "pad-b")];
    pollPad();
    currentPads = [mkPad(0, [true, false, false, false], "pad-a"), mkPad(1, [false, false, false, false], "pad-b")];
    pollPad();
    assert.equal(window.dog1.arm.state, "off", "OPUS-R21-4: second pad appearing first with A held must not arm");

    // 6. Real-browser tab hide -> visible (ZERO rAF pollPad() calls while hidden!):
    // visibilitychange + command timer ticks run while hidden, then returning with A held must latch, NOT arm!
    currentPads = [mkPad(0, [false, false, false, false], "pad-a")];
    pollPad();
    assert.equal(window.dog1.state.padKey, "0:pad-a");
    fakeDoc.hidden = true;
    fakeDoc.dispatchEvent(new Event("visibilitychange"));
    assert.equal(window.dog1.state.padKey, null, "NEON-R22-1 / OPUS-R22-1: visibilitychange(hidden) must clear padKey");
    tickCommands(2);  // NO pollPad() while hidden (real browsers suspend rAF)
    currentPads = [mkPad(0, [true, false, false, false], "pad-a")];
    fakeDoc.hidden = false;
    fakeDoc.dispatchEvent(new Event("visibilitychange"));
    pollPad();
    assert.equal(window.dog1.arm.state, "off", "NEON-R22-1 / OPUS-R22-1: held A across hidden tab (no hidden rAF) must not arm");
    // Release A, then press A -> cleanly arms!
    currentPads = [mkPad(0, [false, false, false, false], "pad-a")];
    pollPad();
    currentPads = [mkPad(0, [true, false, false, false], "pad-a")];
    pollPad();
    assert.equal(window.dog1.arm.state, "arming", "fresh A press after tab-return release must arm");

    // 7. NEON-R23-2: Window blur while document stays visible must keep drive zeroed and block
    // blurred-window arming across multiple 50 ms command ticks and 60 Hz rAF pollPad() ticks,
    // then require release-before-press when focus returns with A held!
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws, "active", { ack: lastSentSeq() });
    el("gait").value = "trot";
    el("gait").dispatchEvent(new Event("change"));
    const mkStickPad = (axes, pressedBtns, id = "pad-a") => ({
      index: 0,
      id,
      connected: true,
      axes,
      buttons: pressedBtns.map((p) => ({ pressed: p })),
    });
    currentPads = [mkStickPad([0, -1, 0, 0], [false, false, false, false])];
    pollPad();
    tickCommands(1);
    assert.equal(window.dog1.state.padKey, "0:pad-a");
    assert.ok(window.dog1.state.pad.vx > 0, "focused stick forward must drive");
    assert.ok(window.dog1.state.lastCommand.vx > 0, "focused command must transmit forward vx");

    // Window blurs while stick stays frozen forward (Chromium freezes getGamepads() on blur).
    globalThis.window.dispatchEvent(new Event("blur"));
    assert.equal(fakeDoc.hidden, false);
    assert.equal(window.dog1.state.windowBlurred, true);
    assert.equal(window.dog1.state.padKey, null, "NEON-R22-1: window blur must clear padKey");
    assert.equal(window.dog1.state.pad.vx, 0);
    sentControl.length = 0;
    for (let i = 0; i < 4; i += 1) {
      pollPad();
      tickCommands(1);
      assert.equal(window.dog1.state.pad.vx, 0, "NEON-R23-2: blurred pollPad/tickCommands resumed frozen stick");
      assert.equal(window.dog1.state.lastCommand.vx, 0, "NEON-R23-2: blurred command sent nonzero vx");
      assert.equal(window.dog1.state.padKey, null, "NEON-R23-2: blurred pollPad re-latched padKey");
    }
    assert.ok(sentControl.length === 4 && sentControl.every((c) => c.vx === 0 && c.vy === 0 && c.wz === 0));

    // Disarm while blurred, release stick, press A while still blurred -> must NOT arm!
    el("disarm").click();
    sendTelemetry(ws, "idle", { ack: lastSentSeq() });
    currentPads = [mkStickPad([0, 0, 0, 0], [true, false, false, false])];
    for (let i = 0; i < 4; i += 1) {
      pollPad();
      tickCommands(1);
      assert.equal(window.dog1.arm.state, "off", "NEON-R23-2: pressing A while blurred must not arm");
      assert.equal(window.dog1.state.padKey, null);
    }

    // Focus returns with A still held -> latches and requires release before fresh press arms!
    globalThis.window.dispatchEvent(new Event("focus"));
    assert.equal(window.dog1.state.windowBlurred, false);
    pollPad();
    assert.equal(window.dog1.state.padKey, "0:pad-a");
    assert.equal(window.dog1.arm.state, "off", "NEON-R23-2: held A on window focus return must latch, not arm");
    pollPad();
    assert.equal(window.dog1.arm.state, "off");
    currentPads = [mkStickPad([0, 0, 0, 0], [false, false, false, false])];
    pollPad();
    currentPads = [mkStickPad([0, 0, 0, 0], [true, false, false, false])];
    pollPad();
    assert.equal(window.dog1.arm.state, "arming", "fresh A press after focus release must arm");
    el("disarm").click();
    sendTelemetry(ws, "idle", { ack: lastSentSeq() });
    el("gait").value = "stand";
    el("gait").dispatchEvent(new Event("change"));

    // 8. Hidden currentDrive() without visibilitychange also clears padKey.
    currentPads = [mkPad(0, [false, false, false, false], "pad-a")];
    pollPad();
    assert.equal(window.dog1.state.padKey, "0:pad-a");
    fakeDoc.hidden = true;
    assert.deepEqual(window.dog1.drive(), { vx: 0, vy: 0, wz: 0, active: false });
    assert.equal(window.dog1.state.padKey, null, "NEON-R22-1: hidden currentDrive() must clear padKey");
    fakeDoc.hidden = false;
    currentPads = [mkPad(0, [true, false, false, false], "pad-a")];
    pollPad();
    assert.equal(window.dog1.arm.state, "off", "NEON-R22-1: held A after hidden currentDrive() must not arm");

    // 9. connect() clears padKey so held A across reconnect latches cleanly.
    currentPads = [mkPad(0, [false, false, false, false], "pad-a")];
    pollPad();
    assert.equal(window.dog1.state.padKey, "0:pad-a");
    const ws2 = connectAsDriver();
    sendTelemetry(ws2, "idle");
    assert.equal(window.dog1.state.padKey, null, "NEON-R22-1: connect() must clear padKey");
    currentPads = [mkPad(0, [true, false, false, false], "pad-a")];
    pollPad();
    assert.equal(window.dog1.arm.state, "off", "NEON-R22-1: held A across connect() must not arm");
  } finally {
    fakeDoc.hidden = false;
    globalThis.window.dispatchEvent(new Event("focus"));
    currentPads = [];
    globalThis.navigator.getGamepads = () => [];
    pollPad();
  }
});

test("NEON-R23-1 / OPUS-R23-1: armConfirm survives 200 ms 50 Hz Idle lag and ~250 ms post-Clear-fault wait without false disarm", () => {
  nowMs = 34000;
  const ws = connectAsDriver();
  sendTelemetry(ws, "idle");
  sentControl.length = 0;

  // (a) 200 ms of 50 Hz Idle frames (10 frames advancing nowMs by 20 ms) after first enable:true,
  // followed by active telemetry: must stay armed with zero notice and zero enable:false after enable:true.
  el("arm").click();
  tickCommands(2);
  nowMs += 100;
  tickCommands(1);  // first enable:true -> starts 500 ms armConfirm window
  assert.deepEqual(sentControl.map((c) => c.enable), [false, false, true]);
  sentControl.length = 0;

  const t0 = nowMs;
  for (let dt = 20; dt <= 200; dt += 20) {
    nowMs = t0 + dt;
    if (dt % 50 === 0) tickCommands(1);
    sendTelemetry(ws, "idle");
    assert.equal(window.dog1.arm.state, "on", `false disarm at +${dt} ms of 200 ms lag`);
    assert.equal(window.dog1.state.armNotice, "");
  }
  nowMs = t0 + 220;
  sendTelemetry(ws, "active", { ack: lastSentSeq() });
  assert.equal(window.dog1.arm.state, "on");
  assert.equal(window.dog1.state.armNotice, "");
  assert.equal(window.dog1.state.armConfirm, null);
  assert.ok(sentControl.length > 0 && sentControl.every((c) => c.enable === true),
    `unexpected enable:false during 200 ms arm lag: ${JSON.stringify(sentControl.map((c) => c.enable))}`);

  // (d) Clear fault -> Arm (~260 ms of 50 Hz Idle frames during heardSinceClear driver heartbeats)
  // followed by active telemetry: must arm cleanly without aborting.
  sendTelemetry(ws, "fault", { fault: "tilt" });
  assert.equal(window.dog1.arm.state, "off");
  el("clear-fault").click();
  tickCommands(2);
  nowMs += 100;
  sendTelemetry(ws, "idle");
  assert.equal(el("arm").disabled, false);

  sentControl.length = 0;
  el("arm").click();
  tickCommands(2);
  nowMs += 100;
  tickCommands(1);  // first enable:true
  assert.deepEqual(sentControl.map((c) => c.enable), [false, false, true]);
  sentControl.length = 0;

  const tClear = nowMs;
  for (let dt = 20; dt <= 260; dt += 20) {
    nowMs = tClear + dt;
    if (dt % 50 === 0) tickCommands(1);
    sendTelemetry(ws, "idle");
    assert.equal(window.dog1.arm.state, "on", `post-Clear-fault Arm aborted at +${dt} ms`);
    assert.equal(window.dog1.state.armNotice, "");
  }
  nowMs = tClear + 280;
  sendTelemetry(ws, "active", { ack: lastSentSeq() });
  assert.equal(window.dog1.arm.state, "on");
  assert.equal(window.dog1.state.armNotice, "");
  assert.ok(sentControl.length > 0 && sentControl.every((c) => c.enable === true),
    `post-Clear-fault Arm emitted enable:false: ${JSON.stringify(sentControl.map((c) => c.enable))}`);
});

test("NEON-R23-3: gamepaddisconnected and gamepadconnected zero drive and latch sub-rAF reconnects", () => {
  nowMs = 36000;
  const ws = connectAsDriver();
  sendTelemetry(ws, "idle");
  const mkPad = (axes, pressedBtns, id = "pad-a") => ({
    index: 0,
    id,
    connected: true,
    axes,
    buttons: pressedBtns.map((p) => ({ pressed: p })),
  });
  let currentPads = [];
  globalThis.navigator.getGamepads = () => currentPads;
  try {
    // 1. Connect pad driving forward with neutral buttons.
    currentPads = [mkPad([0, -1, 0, 0], [false, false, false, false])];
    pollPad();
    assert.equal(window.dog1.state.padKey, "0:pad-a");
    assert.ok(window.dog1.state.pad.vx > 0);
    assert.equal(window.dog1.state.pad.active, true);

    // 2. gamepaddisconnected immediately zeroes drive and clears padKey WITHOUT an intervening absent pollPad().
    globalThis.window.dispatchEvent(new Event("gamepaddisconnected"));
    assert.equal(window.dog1.state.pad.vx, 0, "NEON-R23-3: gamepaddisconnected must zero state.pad.vx");
    assert.equal(window.dog1.state.pad.active, false, "NEON-R23-3: gamepaddisconnected must clear state.pad.active");
    assert.equal(window.dog1.state.padKey, null, "NEON-R23-3: gamepaddisconnected must clear state.padKey");

    // Sub-rAF reconnect with SAME index:id and A already held -> must latch and NOT arm.
    currentPads = [mkPad([0, 0, 0, 0], [true, false, false, false])];
    globalThis.window.dispatchEvent(new Event("gamepadconnected"));
    pollPad();
    assert.equal(window.dog1.arm.state, "off", "NEON-R23-3: held A across sub-rAF disconnect/reconnect must not arm");
    assert.equal(window.dog1.state.padKey, "0:pad-a");
    // Release A then press A -> arms cleanly.
    currentPads = [mkPad([0, 0, 0, 0], [false, false, false, false])];
    pollPad();
    currentPads = [mkPad([0, 0, 0, 0], [true, false, false, false])];
    pollPad();
    assert.equal(window.dog1.arm.state, "arming", "fresh A press after sub-rAF reconnect release must arm");

    // 3. Disarm and verify gamepaddisconnected ALONE (no gamepadconnected) also latches sub-rAF reconnect.
    el("disarm").click();
    sendTelemetry(ws, "idle", { ack: lastSentSeq() });
    currentPads = [mkPad([0, 0, 0, 0], [false, false, false, false])];
    pollPad();
    assert.equal(window.dog1.state.padKey, "0:pad-a");
    globalThis.window.dispatchEvent(new Event("gamepaddisconnected"));
    currentPads = [mkPad([0, 0, 0, 0], [true, false, false, false])];
    pollPad();
    assert.equal(window.dog1.arm.state, "off", "NEON-R23-3: gamepaddisconnected alone must latch held A");

    // 4. Verify gamepadconnected ALONE (missed disconnect) also clears padKey and latches held A.
    currentPads = [mkPad([0, 0, 0, 0], [false, false, false, false])];
    pollPad();
    assert.equal(window.dog1.state.padKey, "0:pad-a");
    globalThis.window.dispatchEvent(new Event("gamepadconnected"));
    assert.equal(window.dog1.state.padKey, null, "NEON-R23-3: gamepadconnected must clear state.padKey");
    currentPads = [mkPad([0, 0, 0, 0], [true, false, false, false])];
    pollPad();
    assert.equal(window.dog1.arm.state, "off", "NEON-R23-3: gamepadconnected alone must latch held A");
    currentPads = [mkPad([0, 0, 0, 0], [false, false, false, false])];
    pollPad();
    currentPads = [mkPad([0, 0, 0, 0], [true, false, false, false])];
    pollPad();
    assert.equal(window.dog1.arm.state, "arming", "fresh A press after gamepadconnected release must arm");
  } finally {
    el("disarm").click();
    currentPads = [];
    globalThis.navigator.getGamepads = () => [];
    pollPad();
  }
});

test("NEON-R24-1 / CARBON-R23-1: unconfirmed Arm expires on complete telemetry outage and stale arming/resuming preludes abort cleanly", () => {
  // (a) Complete telemetry/UART outage after first enable:true: currentCommand() expires armConfirm
  // at arm_confirm_ms and immediately emits enable:false instead of streaming enable:true forever.
  nowMs = 40000;
  const ws = connectAsDriver();
  sendTelemetry(ws, "idle");
  sentControl.length = 0;

  el("arm").click();
  for (let i = 0; i < 3; i += 1) {
    nowMs += 50;
    sendTelemetry(ws, "idle");
    tickCommands(1);
  }
  const confirmAt = nowMs;  // 40150 (telemetryAt === 40150)
  assert.deepEqual(sentControl.map((c) => c.enable), [false, false, true]);
  assert.equal(window.dog1.arm.state, "on");
  assert.equal(window.dog1.state.armConfirm?.sinceAt, confirmAt);

  // Zero further telemetry arrives. Stay armed while elapsed < arm_confirm_ms (500 ms).
  sentControl.length = 0;
  sentSync.length = 0;
  for (let dt = 50; dt < LIMITS.arm_confirm_ms; dt += 50) {
    nowMs = confirmAt + dt;
    tickCommands(1);
    assert.equal(window.dog1.arm.state, "on", `premature silent disarm at +${dt} ms`);
    assert.equal(sentControl[sentControl.length - 1].enable, true);
  }

  // At +arm_confirm_ms (500 ms) with stale telemetry: VERY FIRST command tick pauses locally
  // (ZERO enable:true AND ZERO uncommanded enable:false; emits side-effect-free sync probe)!
  sentControl.length = 0;
  nowMs = confirmAt + LIMITS.arm_confirm_ms;
  tickCommands(1);
  tickUi();
  assert.equal(window.dog1.arm.state, "off", "NEON-R24-1: silent Arm must disarm at arm_confirm_ms");
  assert.equal(window.dog1.state.armConfirm, null);
  assert.equal(window.dog1.state.armUnconfirmed, true);
  assert.equal(window.dog1.state.allowDisarmSend, false,
    "OPUS-R24-1 / CARBON-R24-1: silent Arm expiry must not emit uncommanded enable:false");
  assert.ok(window.dog1.state.awaitingSync !== null);
  assert.equal(sentControl.length, 0,
    `NEON-R24-1 / OPUS-R24-1: commands emitted at outage expiry: ${JSON.stringify(sentControl)}`);
  assert.equal(sentSync.length, 1, "must send causal sync probe on outage pause");
  assert.match(el("drive-readout").textContent, /^disarmed.*Arm not confirmed: telemetry lost/);
  assert.equal(el("arm").disabled, true, "Arm must remain disabled while telemetry is still stale");
  tickCommands(4);
  assert.equal(sentControl.length, 0,
    `NEON-R24-1 / OPUS-R24-1: kept sending commands after outage expiry: ${JSON.stringify(sentControl)}`);

  // Explicit operator Disarm STILL sends enable:false immediately even after unconfirmed Arm expiry!
  el("disarm").click();
  assert.equal(sentControl.length, 1);
  assert.equal(sentControl[0].enable, false, "explicit Disarm must still send enable:false immediately");
  assert.equal(window.dog1.state.armUnconfirmed, false);
  assert.equal(window.dog1.state.awaitingSync, null);

  // Once fresh causal idle telemetry returns, Arm re-enables and produces a fresh rising edge.
  nowMs += 50;
  sendTelemetry(ws, "idle", { ack: lastSentSeq() });
  assert.equal(el("arm").disabled, false);
  sentControl.length = 0;
  el("arm").click();
  tickCommands(3);
  assert.deepEqual(sentControl.map((c) => c.enable), [false, false, true]);

  // (b) everyTenth() (tickUi) alone also expires silent armConfirm even before the next command tick,
  // and stops sending commands altogether (zero enable:true and zero enable:false).
  nowMs += LIMITS.arm_confirm_ms + 50;
  tickUi();
  assert.equal(window.dog1.arm.state, "off", "NEON-R24-1: everyTenth() must expire silent armConfirm");
  assert.equal(window.dog1.state.armConfirm, null);
  assert.equal(window.dog1.state.allowDisarmSend, false);
  assert.ok(window.dog1.state.awaitingSync !== null);
  assert.match(el("drive-readout").textContent, /^disarmed.*Arm not confirmed: telemetry lost/);
  sentControl.length = 0;
  tickCommands(2);
  assert.equal(sentControl.length, 0,
    `OPUS-R24-1: tickCommands after tickUi outage expiry emitted commands: ${JSON.stringify(sentControl)}`);
  // Pre-sync Idle frame keeps allowDisarmSend false AND #arm disabled; causal sync_ack unlocks Arm!
  nowMs += 50;
  sendTelemetry(ws, "idle");
  assert.equal(window.dog1.state.allowDisarmSend, false,
    "OPUS-R24-1 / OPUS-R26-1: unacked idle frame while awaitingSync must keep allowDisarmSend false");
  assert.equal(el("arm").disabled, true, "OPUS-R26-1: unacked idle frame must keep Arm disabled");
  sendTelemetry(ws, "idle", { sync_ack: window.dog1.state.awaitingSync.syncSeq });
  assert.equal(window.dog1.state.awaitingSync, null);
  assert.equal(el("arm").disabled, false);
  sentControl.length = 0;
  el("arm").click();
  tickCommands(3);
  assert.deepEqual(sentControl.map((c) => c.enable), [false, false, true]);
  el("disarm").click();
  sendTelemetry(ws, "idle", { ack: lastSentSeq() });

  // (c1) Telemetry goes stale during the 2-tick "arming" prelude (clicked at age 450 ms -> stale at 500 ms):
  // aborts cleanly BEFORE ever sending enable:true!
  nowMs = 45000;
  sendTelemetry(ws, "idle");
  nowMs = 45450;  // age 450 ms < 500 ms TELEMETRY_STALE_MS
  sentControl.length = 0;
  el("arm").click();
  assert.equal(window.dog1.arm.state, "arming");
  for (let i = 0; i < 4; i += 1) {
    nowMs += 50;  // 45500 (age 500 ms -> stale), 45550, 45600, 45650
    tickCommands(1);
  }
  assert.equal(window.dog1.arm.state, "off", "NEON-R24-1: stale arming prelude must abort");
  assert.ok(sentControl.every((c) => c.enable === false),
    `NEON-R24-1: stale arming prelude emitted enable:true: ${JSON.stringify(sentControl.map((c) => c.enable))}`);
  assert.match(el("drive-readout").textContent, /^disarmed.*Arm not confirmed: telemetry lost/);

  // (c2) Telemetry stays fresh for ticks 1 & 2 (flipping arm.state to "on" with enable:false),
  // then turns stale right BEFORE tick 3: must still abort and NEVER emit enable:true!
  nowMs = 47000;
  sendTelemetry(ws, "idle", { sync_ack: window.dog1.state.awaitingSync.syncSeq });
  nowMs = 47390;  // age 390 ms
  sentControl.length = 0;
  el("arm").click();
  nowMs = 47440; tickCommands(1);  // tick 1 (age 440 ms, fresh) -> enable:false
  nowMs = 47490; tickCommands(1);  // tick 2 (age 490 ms, fresh) -> enable:false, arm.state === "on"
  assert.equal(window.dog1.arm.state, "on");
  assert.equal(window.dog1.state.armConfirm, null);
  nowMs = 47540; tickCommands(1);  // tick 3 (age 540 ms, STALE!) -> must abort before enable:true!
  tickCommands(2);
  assert.equal(window.dog1.arm.state, "off", "NEON-R24-1: stale before first enable:true must abort");
  assert.ok(sentControl.every((c) => c.enable === false),
    `NEON-R24-1: emitted enable:true after tick-2 flip on stale link: ${JSON.stringify(sentControl.map((c) => c.enable))}`);

  // (d1) Holding resume prelude while allowDisarmSend === true (entered Holding from Active):
  // stale telemetry pauses locally WITHOUT sending resume:true, WITHOUT streaming blind enable:true,
  // AND WITHOUT sending enable:false (never collapses Holding to Idle; NEON-R25-2).
  nowMs = 49000;
  const wsHold1 = connectAsDriver();
  sendTelemetry(wsHold1, "idle");
  el("arm").click();
  tickCommands(3);
  sendTelemetry(wsHold1, "active", { ack: lastSentSeq() });
  sendTelemetry(wsHold1, "holding", { ack: lastSentSeq() });
  assert.equal(window.dog1.state.allowDisarmSend, true);
  nowMs = 49450;
  sentControl.length = 0;
  el("arm").click();
  assert.equal(window.dog1.arm.state, "resuming");
  for (let i = 0; i < 4; i += 1) {
    nowMs += 50;  // 49500 -> stale
    tickCommands(1);
  }
  assert.equal(window.dog1.arm.state, "off");
  assert.equal(window.dog1.state.allowDisarmSend, false);
  assert.equal(window.dog1.state.armUnconfirmed, true);
  assert.equal(sentControl.length, 0,
    `NEON-R25-2: stale Holding resume (allowDisarmSend=true) emitted commands: ${JSON.stringify(sentControl)}`);
  assert.match(el("drive-readout").textContent, /^holding.*Arm not confirmed: telemetry lost/);

  // (d2) Freshly reconnected to Holding (allowDisarmSend === false): stale telemetry aborts resuming
  // cleanly and sends NOTHING (neither resume:true nor enable:false).
  resetPageState();
  nowMs = 51000;
  const wsHold = connectAsDriver();
  sendTelemetry(wsHold, "holding");
  assert.equal(window.dog1.state.allowDisarmSend, false);
  nowMs = 51450;
  sentControl.length = 0;
  el("arm").click();
  assert.equal(window.dog1.arm.state, "resuming");
  for (let i = 0; i < 4; i += 1) {
    nowMs += 50;  // 51500 -> stale
    tickCommands(1);
  }
  assert.equal(window.dog1.arm.state, "off");
  assert.equal(sentControl.length, 0,
    `NEON-R24-1: stale reconnected Holding resume emitted commands: ${JSON.stringify(sentControl)}`);
});

test("OPUS-R24-1 / CARBON-R24-1: downlink burst stalls and silent armConfirm expiry never emit enable:false or erase late-stall notice", () => {
  // (a) [idle, idle, active] burst delivered at +450 ms (< arm_confirm_ms) confirms directly to "on";
  //     and at +550 ms (>= arm_confirm_ms) pauses safely into awaitingSync on pre-arm Idle (0 enable:false,
  //     #arm stays disabled across the burst) and surfaces late-stall Active without ever dropping limp!
  nowMs = 54000;
  const ws = connectAsDriver();
  sendTelemetry(ws, "idle");
  el("arm").click();
  tickCommands(2);
  nowMs += 100;
  sendTelemetry(ws, "idle");
  tickCommands(1);  // first enable:true at 54100
  const tEnable1 = nowMs;
  sentControl.length = 0;
  nowMs = tEnable1 + 80;
  sendTelemetry(ws, "idle");
  // Burst at +450 ms (< 500 ms) confirms straight to "on" with zero enable:false.
  nowMs = tEnable1 + 450;
  sendTelemetry(ws, "idle");
  sendTelemetry(ws, "idle");
  assert.equal(window.dog1.arm.state, "on");
  sendTelemetry(ws, "active", { ack: lastSentSeq() });
  tickCommands(2);
  assert.equal(window.dog1.arm.state, "on", "active frame in burst must confirm Arm cleanly");
  assert.equal(window.dog1.state.armNotice, "");
  assert.ok(sentControl.length === 2 && sentControl.every((c) => c.enable === true),
    `OPUS-R24-1: burst stall emitted enable:false: ${JSON.stringify(sentControl)}`);

  // (b) [idle, holding] burst delivered at +550 ms (>= arm_confirm_ms) after first enable:true:
  // pauses safely on pre-arm idle (ZERO enable:false, #arm disabled) and confirms late Holding cleanly!
  el("disarm").click();
  nowMs += 20;
  sendTelemetry(ws, "idle", { ack: lastSentSeq() });
  el("arm").click();
  tickCommands(3);
  const tEnable2 = nowMs;
  sentControl.length = 0;
  nowMs = tEnable2 + 80;
  sendTelemetry(ws, "idle");
  nowMs = tEnable2 + 550;
  sendTelemetry(ws, "idle");
  assert.equal(window.dog1.arm.state, "off");
  assert.equal(window.dog1.state.allowDisarmSend, false);
  assert.equal(el("arm").disabled, true, "OPUS-R26-1: #arm must stay disabled across pre-arm idle burst");
  sendTelemetry(ws, "holding", { ack: lastSentSeq() });
  tickCommands(2);
  assert.equal(sentControl.length, 0,
    `CARBON-R24-1: [idle, holding] burst emitted enable:false: ${JSON.stringify(sentControl)}`);
  assert.match(el("drive-readout").textContent, /^holding.*Arm confirmed late \(link stall\): robot Holding/);

  // (c) Long downlink stall (>= 500 ms silent -> silentExpired fires at +500 ms), followed by
  // TCP burst [idle, idle, active] at +650 ms and then Holding at +900 ms:
  // ZERO enable:false emitted across the entire stall/recovery, persistent notice shown,
  // Arm resumes cleanly without enable:false, and explicit Disarm still sends enable:false!
  el("disarm").click();
  nowMs += 20;
  sendTelemetry(ws, "idle", { ack: lastSentSeq() });
  el("arm").click();
  tickCommands(3);
  const tEnable3 = nowMs;
  sentControl.length = 0;

  // Silent until +500 ms -> silentExpired aborts locally with allowDisarmSend === false.
  nowMs = tEnable3 + LIMITS.arm_confirm_ms;
  tickCommands(1);
  assert.equal(window.dog1.arm.state, "off");
  assert.equal(window.dog1.state.armUnconfirmed, true);
  assert.equal(window.dog1.state.allowDisarmSend, false);
  assert.equal(sentControl.length, 0, "silent expiry must emit zero commands");

  // At +650 ms TCP burst drains [idle, idle, active]; command ticks MUST NOT emit enable:false!
  nowMs = tEnable3 + 650;
  sendTelemetry(ws, "idle");
  assert.equal(window.dog1.state.allowDisarmSend, false,
    "CARBON-R24-1: burst pre-arm idle after silent expiry must not re-enable allowDisarmSend");
  sendTelemetry(ws, "idle");
  tickCommands(1);
  assert.equal(sentControl.length, 0, "must not send enable:false between burst frames");
  sendTelemetry(ws, "active", { ack: lastSentSeq() });
  tickCommands(2);
  assert.equal(sentControl.length, 0,
    `OPUS-R24-1 / CARBON-R24-1: late active after silent expiry sent enable:false: ${JSON.stringify(sentControl)}`);
  assert.equal(window.dog1.state.allowDisarmSend, false);
  assert.match(el("drive-readout").textContent, /^active.*Arm confirmed late \(link stall\): commands paused/);

  // At +900 ms Teensy watchdog enters closed-loop Holding: notice persists and commands stay silent.
  nowMs = tEnable3 + 900;
  sendTelemetry(ws, "holding", { ack: lastSentSeq() });
  tickCommands(2);
  assert.equal(sentControl.length, 0,
    `OPUS-R24-1 / CARBON-R24-1: late holding after silent expiry sent enable:false: ${JSON.stringify(sentControl)}`);
  assert.equal(window.dog1.state.allowDisarmSend, false);
  assert.match(el("drive-readout").textContent, /^holding.*Arm confirmed late \(link stall\): robot Holding/);
  assert.equal(el("arm").disabled, false);

  // Clicking Arm resumes cleanly with enable:true + resume edge (ZERO enable:false) and clears notice.
  el("arm").click();
  assert.equal(window.dog1.state.armUnconfirmed, false);
  assert.equal(window.dog1.state.armNotice, "");
  tickCommands(5);
  assert.ok(sentControl.length === 5 && sentControl.every((c) => c.enable === true),
    `resume after late-stall Holding emitted enable:false: ${JSON.stringify(sentControl)}`);
  assert.deepEqual(sentControl.map((c) => c.resume), [false, false, true, true, false]);
  sendTelemetry(ws, "active", { ack: lastSentSeq() });

  // Explicit Disarm still sends enable:false immediately.
  sentControl.length = 0;
  el("disarm").click();
  assert.equal(sentControl.length, 1);
  assert.equal(sentControl[0].enable, false);
  sendTelemetry(ws, "idle", { ack: lastSentSeq() });
});

test("OPUS-R24-2 / CARBON-R24-2: unfocused window (!document.hasFocus()) gates gamepad drive and Arm from initial load until focus + release", () => {
  nowMs = 60000;
  const ws = connectAsDriver();
  sendTelemetry(ws, "idle");
  const mkPad = (axes, pressedBtns) => ({
    index: 0,
    id: "pad-unfocused",
    connected: true,
    axes,
    buttons: pressedBtns.map((p) => ({ pressed: p })),
  });
  let currentPads = [mkPad([0, -1, 0, 0], [true, false, false, false])];
  globalThis.navigator.getGamepads = () => currentPads;

  // (a) Live !document.hasFocus() with windowBlurred === false and hidden === false:
  // drive returns 0, gamepad A cannot arm, and padKey stays null until focus returns.
  fakeDoc.hasFocus = () => false;
  try {
    assert.equal(window.dog1.state.windowBlurred, false);
    assert.equal(fakeDoc.hidden, false);
    assert.deepEqual(window.dog1.drive(), { vx: 0, vy: 0, wz: 0, active: false },
      "OPUS-R24-2 / CARBON-R24-2: !document.hasFocus() must zero currentDrive()");
    for (let i = 0; i < 4; i += 1) {
      pollPad();
      tickCommands(1);
      assert.equal(window.dog1.arm.state, "off",
        "OPUS-R24-2 / CARBON-R24-2: gamepad A while !document.hasFocus() must not arm");
      assert.equal(window.dog1.state.padKey, null);
      assert.equal(window.dog1.state.pad.vx, 0);
    }

    // Focus returns with A STILL held -> latches without arming; requires release before fresh press arms.
    currentPads = [mkPad([0, 0, 0, 0], [true, false, false, false])];
    fakeDoc.hasFocus = () => true;
    globalThis.window.dispatchEvent(new Event("focus"));
    pollPad();
    assert.equal(window.dog1.state.padKey, "0:pad-unfocused");
    assert.equal(window.dog1.arm.state, "off", "held A on focus gain must latch, not arm");
    currentPads = [mkPad([0, 0, 0, 0], [false, false, false, false])];
    pollPad();
    currentPads = [mkPad([0, 0, 0, 0], [true, false, false, false])];
    pollPad();
    assert.equal(window.dog1.arm.state, "arming", "fresh A press after focus + release must arm");
  } finally {
    fakeDoc.hasFocus = () => true;
    globalThis.window.dispatchEvent(new Event("focus"));
    el("disarm").click();
    sendTelemetry(ws, "idle");
    currentPads = [];
    globalThis.navigator.getGamepads = () => [];
    pollPad();
  }

  // (b) Initial load with document.hasFocus() === false (isolated fresh ESM load):
  // state.windowBlurred must be seeded true on startup, drive must be 0, and gamepad A blocked
  // until focus event + hasFocus() === true (with release-before-press latching).
  const probe = `
    import assert from "node:assert/strict";
    import { readFileSync } from "node:fs";
    const LIMITS = JSON.parse(readFileSync(new URL("./app/src/limits.json", "file://" + process.cwd() + "/"), "utf8"));
    const els = new Map();
    class N extends EventTarget {
      constructor(t = "DIV", id = "") {
        super(); this.tagName = t.toUpperCase(); this.type = ""; this._id = "";
        this.value = ""; this.textContent = ""; this.className = ""; this.disabled = false;
        this.children = []; if (id) this.id = id;
      }
      get id() { return this._id; }
      set id(v) { this._id = String(v); if (this._id) els.set(this._id, this); }
      append(...ns) { for (const n of ns) { this.children.push(n); if (n instanceof N && n.id) els.set(n.id, n); } }
      replaceChildren(...ns) { this.children = []; this.append(...ns); }
      setAttribute() {}
      blur() {}
    }
    for (const [id, tag] of [["robot-url","input"],["connect","button"],["link-status","span"],["video","canvas"],
      ["video-status","div"],["arm","button"],["disarm","button"],["clear-fault","button"],["gait","select"],
      ["speed","input"],["speed-value","span"],["drive-readout","div"],["telemetry","div"],["joints","div"]]) {
      const n = new N(tag, id);
      if (id === "speed") { n.type = "range"; n.value = "0.6"; }
      if (id === "gait") n.value = "stand";
      if (id === "video") n.getContext = () => ({ clearRect() {}, drawImage() {} });
    }
    let focused = false;
    const doc = new EventTarget();
    doc.hidden = false;
    doc.hasFocus = () => focused;
    doc.body = new N("BODY"); doc.documentElement = new N("HTML"); doc.activeElement = doc.body;
    doc.getElementById = (id) => els.get(id) ?? null;
    doc.createElement = (tag) => new N(tag);
    const sockets = [];
    class WS extends EventTarget {
      static OPEN = 1;
      constructor(u) { super(); this.url = u; this.readyState = 0; sockets.push(this); }
      close() { this.readyState = 3; }
      send() {}
    }
    let padRaf = null;
    const pad = { index: 0, id: "init-pad", connected: true, axes: [0, -1, 0, 0], buttons: [{ pressed: true }, { pressed: false }, { pressed: false }, { pressed: false }] };
    globalThis.window = new EventTarget();
    globalThis.document = doc;
    globalThis.location = { href: "http://127.0.0.1:8080/", hostname: "127.0.0.1" };
    globalThis.history = { replaceState() {} };
    Object.defineProperty(globalThis, "navigator", { configurable: true, writable: true, value: { getGamepads: () => [pad] } });
    globalThis.fetch = async () => ({ json: async () => LIMITS });
    globalThis.WebSocket = WS;
    globalThis.Node = N;
    globalThis.requestAnimationFrame = (fn) => { padRaf = fn; return 1; };
    globalThis.setInterval = () => 1;
    globalThis.clearInterval = () => {};
    await import("./app/src/main.js");
    await new Promise((r) => setTimeout(r, 15));
    const ws = sockets.find((s) => s.url.includes("/control"));
    ws.readyState = WS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", { data: JSON.stringify({ type: "hello", driver: true, has_driver: true, source: "sim" }) }));
    ws.dispatchEvent(new MessageEvent("message", { data: JSON.stringify({ type: "telemetry", mode: "idle", fault: "none", fault_node: 0, battery_low: false, battery_known: true, obstacle_stop: false, contact: { FL: true, FR: true, BL: true, BR: true }, imu_ok: true, roll: 0, pitch: 0, range_mm: 800, self_test_ok: true, joints: new Array(12).fill(0) }) }));
    assert.equal(window.dog1.state.windowBlurred, true, "windowBlurred must seed true when !document.hasFocus() at load");
    assert.equal(window.dog1.drive().vx, 0, "drive().vx must be 0 when loaded unfocused");
    pad.axes = [0, 0, 0, 0];
    for (let i = 0; i < 3; i += 1) { const f = padRaf; padRaf = null; f(); }
    assert.equal(window.dog1.arm.state, "off", "gamepad A must not arm on unfocused initial load");
    assert.equal(window.dog1.state.padKey, null);
    focused = true;
    window.dispatchEvent(new Event("focus"));
    assert.equal(window.dog1.state.windowBlurred, false);
    { const f = padRaf; padRaf = null; f(); }
    assert.equal(window.dog1.arm.state, "off", "held A on focus gain must latch, not arm");
    pad.buttons[0].pressed = false;
    { const f = padRaf; padRaf = null; f(); }
    pad.buttons[0].pressed = true;
    { const f = padRaf; padRaf = null; f(); }
    assert.equal(window.dog1.arm.state, "arming", "fresh A press after focus + release must arm");
  `;
  execFileSync(process.execPath, ["--input-type=module", "-e", probe], {
    cwd: new URL("../..", import.meta.url),
    stdio: "pipe",
  });
});

test("CARBON-R24-3: armIfNeutral() ignores frozen pre-blur gamepad snapshot while unfocused and does not corrupt state.pad or #drive-readout", () => {
  nowMs = 64000;
  const ws = connectAsDriver();
  sendTelemetry(ws, "idle");
  const frozenPad = {
    index: 0,
    id: "pad-frozen",
    connected: true,
    axes: [0, -1, 0, 0],
    buttons: Array.from({ length: 4 }, () => ({ pressed: false })),
  };
  globalThis.navigator.getGamepads = () => [frozenPad];
  try {
    // 1. Drive forward while focused so state.pad.active === true and lastCommand has vx > 0.
    pollPad();
    el("arm").click();
    assert.equal(window.dog1.arm.state, "off", "focused deflected stick must still block Arm");
    frozenPad.axes = [0, 0, 0, 0];
    pollPad();
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws, "active", { ack: lastSentSeq() });
    frozenPad.axes = [0, -1, 0, 0];
    pollPad();
    tickCommands(1);
    assert.equal(window.dog1.state.pad.active, true);
    assert.ok(window.dog1.state.pad.vx > 0);

    // 2. Blur window while Chromium freezes navigator.getGamepads() at axes = [0, -1, 0, 0].
    globalThis.window.dispatchEvent(new Event("blur"));
    assert.equal(window.dog1.state.windowBlurred, true);
    assert.equal(window.dog1.state.pad.active, false);
    assert.equal(window.dog1.state.pad.vx, 0);
    el("disarm").click();
    sendTelemetry(ws, "idle", { ack: lastSentSeq() });

    // 3. Clicking #arm while blurred must NOT call readPad() or corrupt state.pad / #drive-readout!
    el("arm").click();
    assert.equal(window.dog1.state.pad.active, false,
      "CARBON-R24-3: blurred #arm.click() corrupted state.pad.active from frozen stick");
    assert.equal(window.dog1.state.pad.vx, 0,
      "CARBON-R24-3: blurred #arm.click() corrupted state.pad.vx from frozen stick");
    assert.equal(window.dog1.state.padKey, null,
      "CARBON-R24-3: blurred #arm.click() mutated state.padKey");
    assert.doesNotMatch(el("drive-readout").textContent, /\(gamepad\)/,
      `CARBON-R24-3: #drive-readout corrupted with (gamepad): ${el("drive-readout").textContent}`);
    assert.equal(window.dog1.arm.state, "arming",
      "CARBON-R24-3: frozen pre-blur stick must not block explicit #arm.click()");

    // 4. Same check via !document.hasFocus() with windowBlurred === false.
    el("disarm").click();
    sendTelemetry(ws, "idle", { ack: lastSentSeq() });
    globalThis.window.dispatchEvent(new Event("focus"));
    fakeDoc.hasFocus = () => false;
    el("arm").click();
    assert.equal(window.dog1.state.pad.active, false);
    assert.equal(window.dog1.state.pad.vx, 0);
    assert.doesNotMatch(el("drive-readout").textContent, /\(gamepad\)/);
    assert.equal(window.dog1.arm.state, "arming");
  } finally {
    fakeDoc.hasFocus = () => true;
    globalThis.window.dispatchEvent(new Event("focus"));
    el("disarm").click();
    sendTelemetry(ws, "idle", { ack: lastSentSeq() });
    globalThis.navigator.getGamepads = () => [];
    pollPad();
  }
});

test("NEON-R25-1 / CARBON-R25-1 / OPUS-R25-1: causal armConfirm never livelocks on steady/batched Idle telemetry and unlocks cleanly on ack or sync_ack", () => {
  // Pin exported telemetry rate/period from cad/parameters.py (OPUS-R25-1).
  assert.equal(LIMITS.telemetry_rate_hz, 50);
  assert.equal(LIMITS.telemetry_period_ms, 20);
  assert.equal(LIMITS.arm_confirm_ms, 500);

  function armToFirstEnable(startMs) {
    nowMs = startMs;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    sentControl.length = 0;
    sentSync.length = 0;
    el("arm").click();
    for (let i = 0; i < 3; i += 1) {
      nowMs += 50;
      sendTelemetry(ws, "idle");
      tickCommands(1);
    }
    assert.deepEqual(sentControl.map((c) => c.enable), [false, false, true]);
    assert.equal(window.dog1.arm.state, "on");
    const cmdSeq = sentControl[2].seq;
    sentControl.length = 0;
    sentSync.length = 0;
    return { ws, tEnable: nowMs, cmdSeq };
  }

  // (1) Steady 35/40/45/50/100/450 ms Idle cadences WITHOUT ack >= cmdSeq (dropped uplink):
  // never livelock, pause into awaitingSync at <= 550 ms, emit sync probe (+ 250 ms retry),
  // keep #arm disabled until sync_ack resolves, and emit zero enable:false while paused!
  for (const [idx, periodMs] of [35, 40, 45, 50, 100, 450].entries()) {
    const { ws, tEnable, cmdSeq } = armToFirstEnable(72000 + idx * 3000);
    let pausedAt = null;
    for (let dt = 1; dt <= 800; dt += 1) {
      nowMs = tEnable + dt;
      if (dt % periodMs === 0) sendTelemetry(ws, "idle", { ack: cmdSeq - 1 });
      if (dt % 50 === 0) tickCommands(1);
      if (dt % 100 === 0) tickUi();
      if (pausedAt === null && window.dog1.arm.state === "off") pausedAt = dt;
    }
    assert.ok(pausedAt !== null && pausedAt <= 550,
      `NEON-R25-1 / OPUS-R26-1: ${periodMs} ms Idle cadence failed to pause <= 550 ms (got ${pausedAt})`);
    assert.equal(window.dog1.state.armConfirm, null);
    assert.equal(window.dog1.state.armUnconfirmed, true);
    assert.equal(window.dog1.state.allowDisarmSend, false);
    assert.ok(window.dog1.state.awaitingSync !== null);
    assert.equal(el("arm").disabled, true, `Arm must stay disabled before causal proof for ${periodMs} ms cadence`);
    assert.ok(sentSync.length >= 2, `sync probe must retry every 250 ms while paused (${sentSync.length})`);
    assert.ok(sentControl.every((c) => c.enable === true),
      `${periodMs} ms cadence emitted enable:false: ${JSON.stringify(sentControl)}`);
    // Causal sync_ack unlocks #arm immediately!
    sendTelemetry(ws, "idle", { ack: null, sync_ack: sentSync[sentSync.length - 1].seq });
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(el("arm").disabled, false);
    assert.match(el("drive-readout").textContent, /^disarmed.*Arm not confirmed: robot still Idle/);
  }

  // (2) Batched Wi-Fi delivery (41 ms, 45 ms, and 100 ms batches of 2-5 frames spaced 1 ms apart)
  // WITH causal ack === cmdSeq: expires immediately on the first post-command batch without livelock!
  for (const [idx, [batchMs, framesPerBatch]] of [[41, 2], [45, 2], [100, 5]].entries()) {
    const { ws, tEnable, cmdSeq } = armToFirstEnable(95000 + idx * 3000);
    let expiredAt = null;
    for (let dt = 1; dt <= 500; dt += 1) {
      nowMs = tEnable + dt;
      const mod = dt % batchMs;
      if (mod < framesPerBatch && dt >= batchMs) sendTelemetry(ws, "idle", { ack: cmdSeq });
      if (dt % 50 === 0) tickCommands(1);
      if (dt % 100 === 0) tickUi();
      if (expiredAt === null && window.dog1.arm.state === "off") expiredAt = dt;
    }
    assert.ok(expiredAt !== null && expiredAt <= batchMs + 5,
      `NEON-R25-1 / OPUS-R26-1: ${batchMs} ms batched Idle failed causal expiry (got ${expiredAt})`);
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(el("arm").disabled, false);
    assert.match(el("drive-readout").textContent, /^disarmed.*Arm not confirmed: robot still Idle/);
  }
});

test("NEON-R25-2: stale-telemetry abort mid-Holding-resume (after tick-3 resume:true, allowDisarmSend=true) stops streaming enable:true and drive velocities", () => {
  nowMs = 110000;
  const ws = connectAsDriver();
  sendTelemetry(ws, "idle");
  el("arm").click();
  tickCommands(3);
  sendTelemetry(ws, "active", { ack: lastSentSeq() });
  el("gait").value = "trot";
  el("gait").dispatchEvent(new Event("change"));
  assert.equal(window.dog1.state.allowDisarmSend, true);

  // Robot enters Holding; last fresh telemetry is at nowMs = 110200.
  nowMs = 110200;
  sendTelemetry(ws, "holding", { ack: lastSentSeq() });

  // At telemetry age 340 ms (< 500 ms fresh), operator clicks Arm to resume, then holds W.
  nowMs = 110540;
  sentControl.length = 0;
  el("arm").click();
  assert.equal(window.dog1.arm.state, "resuming");
  dispatchKey("w", "KeyW");
  assert.ok(window.dog1.drive().vx > 0);

  // Ticks 1..3 run while telemetry is still fresh (ages 390, 440, 490 ms); tick 3 sends resume:true!
  nowMs = 110590; tickCommands(1);
  nowMs = 110640; tickCommands(1);
  nowMs = 110690; tickCommands(1);
  assert.equal(sentControl.length, 3);
  assert.deepEqual(sentControl.map((c) => ({ en: c.enable, res: c.resume })), [
    { en: true, res: false },
    { en: true, res: false },
    { en: true, res: true },
  ]);
  assert.ok(sentControl[2].vx > 0);
  assert.equal(window.dog1.arm.state, "resuming", "still in resuming after first resume:true tick");

  // At age 540 ms (>= 500 ms STALE), tick 4 and subsequent ticks MUST pause completely:
  // ZERO commands emitted (no blind enable:true+vx, no resume:true, no enable:false)!
  sentControl.length = 0;
  for (let i = 0; i < 5; i += 1) {
    nowMs += 50;
    tickCommands(1);
  }
  assert.equal(window.dog1.arm.state, "off", "NEON-R25-2: stale Holding resume must disarm locally");
  assert.equal(window.dog1.state.allowDisarmSend, false, "NEON-R25-2: must clear allowDisarmSend");
  assert.equal(window.dog1.state.armUnconfirmed, true, "NEON-R25-2: must latch armUnconfirmed");
  assert.equal(sentControl.length, 0,
    `NEON-R25-2: streamed commands blindly into stale link after tick-3 resume: ${JSON.stringify(sentControl)}`);
  assert.match(el("drive-readout").textContent, /^holding.*Arm not confirmed: telemetry lost/);
  assert.equal(el("arm").disabled, true);

  // Telemetry recovers showing active (tick-3 resume took effect before watchdog) -> paused notice, 0 commands.
  globalThis.window.dispatchEvent(Object.assign(new Event("keyup"), { key: "w", code: "KeyW" }));
  nowMs += 50;
  sendTelemetry(ws, "active", { ack: lastSentSeq() });
  tickCommands(2);
  assert.equal(sentControl.length, 0, "late active recovery must keep commands paused (zero enable:false)");
  assert.match(el("drive-readout").textContent, /^active.*Arm confirmed late \(link stall\): commands paused/);
  assert.equal(el("arm").disabled, false);

  // Teensy 300 ms watchdog enters Holding -> notice updates, Arm resumes cleanly without enable:false.
  nowMs += 300;
  sendTelemetry(ws, "holding", { ack: lastSentSeq() });
  tickCommands(2);
  assert.equal(sentControl.length, 0);
  assert.match(el("drive-readout").textContent, /^holding.*Arm confirmed late \(link stall\): robot Holding/);
  el("arm").click();
  tickCommands(5);
  assert.ok(sentControl.length === 5 && sentControl.every((c) => c.enable === true));
  assert.deepEqual(sentControl.map((c) => c.resume), [false, false, true, true, false]);
  el("disarm").click();
  sendTelemetry(ws, "idle", { ack: lastSentSeq() });
});

test("CARBON-R25-2: active or holding telemetry arriving during arming prelude never drops standing robot limp or emits uncommanded re-arm", () => {
  // (a) Unstarted prelude (arm.count === arm.low, 0 enable:false sent): mode === "active"
  // arrives right after Arm #2 click -> routes through adoptHolding() ("resuming" + rising
  // resume edge + causal armConfirm) with ZERO enable:false emitted (NEON-R28-2 / CARBON-R28-2)!
  {
    nowMs = 120000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    el("arm").click();
    tickCommands(3);
    const arm1Seq = sentControl[sentControl.length - 1].seq;
    // Causally confirm Arm #1 stayed Idle so Arm #2 is legally enabled, then race Active during unstarted prelude.
    nowMs += 20;
    sendTelemetry(ws, "idle", { ack: arm1Seq });
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(el("arm").disabled, false);

    sentControl.length = 0;
    nowMs += 10;
    el("arm").click();
    assert.equal(window.dog1.arm.state, "arming");
    assert.equal(window.dog1.arm.count, window.dog1.arm.low);

    nowMs += 5;
    sendTelemetry(ws, "active");
    assert.equal(window.dog1.arm.state, "resuming", "NEON-R28-2 / CARBON-R28-2: unstarted arming + active must transition to resuming");
    assert.equal(window.dog1.state.armConfirm, null);
    assert.equal(window.dog1.state.armUnconfirmed, false);
    assert.equal(window.dog1.state.allowDisarmSend, false);
    assert.equal(window.dog1.state.armNotice, "");
    // A second active frame before the first command tick must stay "resuming".
    nowMs += 20;
    sendTelemetry(ws, "active");
    assert.equal(window.dog1.arm.state, "resuming");

    tickCommands(5);
    assert.ok(sentControl.length === 5 && sentControl.every((c) => c.enable === true),
      `CARBON-R25-2: active during unstarted arming emitted enable:false: ${JSON.stringify(sentControl)}`);
    assert.deepEqual(sentControl.map((c) => c.resume), [false, false, true, true, false]);
    assert.equal(window.dog1.arm.state, "on");
    assert.equal(window.dog1.state.armConfirm?.pendingMode, "holding");
    assert.equal(window.dog1.state.armConfirm?.cmdSeq, sentControl[2].seq);
    sendTelemetry(ws, "active", { ack: sentControl[2].seq });
    assert.equal(window.dog1.state.armConfirm, null);
    assert.equal(window.dog1.state.armConfirmedAck, true);
  }

  // (b) Unstarted prelude (arm.count === arm.low, 0 enable:false sent): mode === "holding"
  // arrives right after Arm #2 click -> switches straight to "resuming" with ZERO enable:false!
  {
    resetPageState();
    nowMs = 123000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    el("arm").click();
    tickCommands(3);
    const arm1Seq = sentControl[sentControl.length - 1].seq;
    nowMs += 20;
    sendTelemetry(ws, "idle", { ack: arm1Seq });
    assert.equal(window.dog1.arm.state, "off");

    sentControl.length = 0;
    nowMs += 10;
    el("arm").click();
    assert.equal(window.dog1.arm.state, "arming");
    assert.equal(window.dog1.arm.count, window.dog1.arm.low);

    nowMs += 5;
    sendTelemetry(ws, "holding");
    assert.equal(window.dog1.arm.state, "resuming", "CARBON-R25-2: unstarted arming + holding must transition to resuming");
    assert.equal(window.dog1.state.armConfirm, null);
    assert.equal(window.dog1.state.armUnconfirmed, false);
    assert.equal(window.dog1.state.allowDisarmSend, false);
    assert.equal(window.dog1.state.armNotice, "");

    tickCommands(5);
    assert.ok(sentControl.length === 5 && sentControl.every((c) => c.enable === true),
      `CARBON-R25-2: holding during unstarted arming emitted enable:false: ${JSON.stringify(sentControl)}`);
    assert.deepEqual(sentControl.map((c) => c.resume), [false, false, true, true, false]);
    assert.equal(window.dog1.arm.state, "on");
  }

  // (c) Partially transmitted prelude (arm.count < arm.low: 1 enable:false already on wire) for BOTH
  // "active" and "holding": aborts remaining prelude cleanly (0 further enable:false AND 0 uncommanded re-arm).
  for (const [idx, mode] of ["active", "holding"].entries()) {
    resetPageState();
    nowMs = 126000 + idx * 2000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    sentControl.length = 0;
    el("arm").click();
    nowMs += 50;
    tickCommands(1);  // emits 1st enable:false -> count drops 2 -> 1
    assert.equal(sentControl.length, 1);
    assert.equal(sentControl[0].enable, false);
    assert.equal(window.dog1.arm.state, "arming");
    assert.equal(window.dog1.arm.count, 1);

    sentControl.length = 0;
    nowMs += 10;
    sendTelemetry(ws, mode);
    assert.equal(window.dog1.arm.state, "off", `CARBON-R25-2: count<low + ${mode} must abort prelude`);
    assert.equal(window.dog1.state.armUnconfirmed, true);
    assert.equal(window.dog1.state.allowDisarmSend, false);
    assert.match(el("drive-readout").textContent, /Arm confirmed late \(link stall\)/);
    tickCommands(4);
    assert.equal(sentControl.length, 0,
      `CARBON-R25-2: count<low + ${mode} emitted post-abort commands: ${JSON.stringify(sentControl)}`);
  }

  // (d) Post-tick-2 prelude (2 enable:false already sent, arm.state flipped to "on" before tick 3 enable:true)
  // for BOTH "active" and "holding": aborts before emitting an uncommanded enable:true re-arm!
  for (const [idx, mode] of ["active", "holding"].entries()) {
    resetPageState();
    nowMs = 130000 + idx * 2000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    sentControl.length = 0;
    el("arm").click();
    nowMs += 50; tickCommands(1);
    nowMs += 50; tickCommands(1);
    assert.deepEqual(sentControl.map((c) => c.enable), [false, false]);
    assert.equal(window.dog1.arm.state, "on");
    assert.equal(window.dog1.state.armConfirm, null);

    sentControl.length = 0;
    nowMs += 10;
    sendTelemetry(ws, mode);
    assert.equal(window.dog1.arm.state, "off", `CARBON-R25-2: post-tick-2 prelude + ${mode} must abort before enable:true`);
    assert.equal(window.dog1.state.armUnconfirmed, true);
    assert.equal(window.dog1.state.allowDisarmSend, false);
    tickCommands(4);
    assert.equal(sentControl.length, 0,
      `CARBON-R25-2: post-tick-2 prelude + ${mode} emitted commands: ${JSON.stringify(sentControl)}`);
  }
});


test("OPUS-R26-1 / OPUS-R27-1: closed-loop Supervisor co-simulation (G1-G8 including 120-cell warm-start Arm->Disarm->Arm matrix): 0 limp drops, 0 false enable:false, 0 blind drive", () => {
  // Faithful 1 kHz JS port of firmware/src/safety.cpp (including NEON-R26-2/NEON-R27-4
  // command_timed_out_, CARBON-R27-4 disarm_requested_, and D23 cmd_ack/sync_ack).
  class SimSupervisor {
    constructor(commandTimeoutMs = LIMITS.command_timeout_ms) {
      this.timeoutMs = commandTimeoutMs;
      this.mode = "idle";
      this.commandSeen = false;
      this.lastCommandMs = 0;
      this.enable = true;
      this.armRequest = false;
      this.resume = true;
      this.resumeRequest = false;
      this.disarmRequested = false;
      this.commandTimedOut = false;
      this.rxCmdSeq = null;
      this.appliedCmdSeq = null;
      this.rxSyncSeq = null;
      this.appliedSyncSeq = null;
      this.transitions = [];
      this.limpDrops = 0;
      this.falseIntoArmed = 0;
      this.enableFalseEvents = [];
      this.lastCmdEnableFalseAt = null;
      this.activeDrivingTicksAfter = 0;
    }
    reboot() {
      this.mode = "idle";
      this.commandSeen = false;
      this.lastCommandMs = 0;
      this.enable = true;
      this.armRequest = false;
      this.resume = true;
      this.resumeRequest = false;
      this.disarmRequested = false;
      this.commandTimedOut = false;
      this.rxCmdSeq = null;
      this.appliedCmdSeq = null;
      this.rxSyncSeq = null;
      this.appliedSyncSeq = null;
    }
    commandsFresh(t) {
      return this.commandSeen && (t - this.lastCommandMs) < this.timeoutMs;
    }
    onCommand(t, cmd, sentAt = t) {
      const enable = Boolean(cmd.enable);
      const resume = Boolean(cmd.resume);
      if ((this.mode === "active" || this.mode === "holding") && !enable) {
        this.falseIntoArmed += 1;
        this.lastCmdEnableFalseAt = t;
        this.enableFalseEvents.push({ t, sentAt, seq: cmd.seq, mode: this.mode });
      }
      if (Number.isSafeInteger(cmd.seq) && cmd.seq > 0) this.rxCmdSeq = cmd.seq;
      const wasFresh = this.commandsFresh(t);
      this.lastCommandMs = t;
      this.commandSeen = true;
      if (!wasFresh) {
        this.armRequest = false;
        this.resumeRequest = false;
        this.enable = true;
        this.resume = true;
        if (this.mode === "active") this.commandTimedOut = true;
      }
      if (this.mode !== "active") this.commandTimedOut = false;
      if (!enable) {
        this.armRequest = false;
        this.resumeRequest = false;
        if (this.mode === "active" || this.mode === "holding") this.disarmRequested = true;
      } else if (this.mode === "idle" && !this.enable) {
        this.armRequest = true;
      }
      if (this.mode === "holding" && !this.disarmRequested && enable && resume && !this.resume) {
        this.resumeRequest = true;
      }
      this.enable = enable;
      this.resume = resume;
    }
    onSync(sync) {
      // Side-effect-free causal barrier: NEVER touches Supervisor timers or mode!
      if (Number.isSafeInteger(sync.seq) && sync.seq > 0) this.rxSyncSeq = sync.seq;
    }
    update(t) {
      const prev = this.mode;
      const fresh = this.commandsFresh(t);
      if (this.mode === "idle") {
        this.resumeRequest = false;
        this.disarmRequested = false;
        this.commandTimedOut = false;
        if (!fresh) {
          this.enable = true;
          this.resume = true;
          this.armRequest = false;
        } else if (this.enable && this.armRequest) {
          this.armRequest = false;
          this.mode = "active";
        }
      } else if (this.mode === "active") {
        this.armRequest = false;
        this.resumeRequest = false;
        if (this.disarmRequested || (!this.enable && fresh)) {
          this.disarmRequested = false;
          this.commandTimedOut = false;
          this.armRequest = false;
          this.resumeRequest = false;
          if (!fresh) {
            this.enable = true;
            this.resume = true;
          }
          this.mode = "idle";
        } else if (!fresh || this.commandTimedOut) {
          this.disarmRequested = false;
          this.commandTimedOut = false;
          this.enable = true;
          this.resume = true;
          this.armRequest = false;
          this.resumeRequest = false;
          this.mode = "holding";
        }
      } else if (this.mode === "holding") {
        this.armRequest = false;
        this.commandTimedOut = false;
        if (this.disarmRequested || (!this.enable && fresh)) {
          this.disarmRequested = false;
          this.armRequest = false;
          this.resumeRequest = false;
          if (!fresh) {
            this.enable = true;
            this.resume = true;
          }
          this.mode = "idle";
        } else if (!fresh) {
          this.enable = true;
          this.resume = true;
          this.armRequest = false;
          this.resumeRequest = false;
        } else if (this.resumeRequest) {
          this.armRequest = false;
          this.resumeRequest = false;
          this.mode = "active";
        }
      }
      if (this.mode !== prev) {
        const cause = this.enableFalseEvents.length > 0
          ? this.enableFalseEvents[this.enableFalseEvents.length - 1]
          : null;
        this.transitions.push({ t, from: prev, to: this.mode, cause });
        if ((prev === "active" || prev === "holding") && this.mode === "idle") this.limpDrops += 1;
      }
      if (this.rxCmdSeq !== null) this.appliedCmdSeq = this.rxCmdSeq;
      if (this.rxSyncSeq !== null) this.appliedSyncSeq = this.rxSyncSeq;
    }
  }

  let simBaseMs = 200000;
  function runScenario(cfg) {
    resetPageState();
    simBaseMs += 40000;
    const base = simBaseMs;
    const U = cfg.U ?? 10;
    const D = cfg.D ?? 10;
    const telPeriod = cfg.telPeriod ?? 20;
    const batchMs = cfg.batchMs ?? 0;
    const totalMs = cfg.totalMs ?? 4500;
    nowMs = cfg.warmup ? base - (D + 1000) : base;
    const ws = connectAsDriver();
    const sup = new SimSupervisor();
    const upQueue = [];
    const downQueue = [];
    let lastCmdLen = 0;
    let lastSyncLen = 0;
    let firstEnableTrueAt = null;
    let firstPauseNoticeAt = null;
    const repressOffsets = new Set(cfg.repressAfterNoticeMs ?? []);
    const repressFired = new Set();
    let armedClickDone = false;
    let disarmClickDone = false;
    let rearmClickDone = false;
    let rearmOnUnlockDone = false;
    let lastArmClickAt = null;
    let rearmAtBtnDisabled = null;
    let holdingEnteredAt = null;
    let holdingResumeClicked = false;
    let blindDriveTicks = 0;

    if (cfg.warmup) {
      // Steady-lag warm-up (OPUS-R27-1): fill the downlink pipe continuously from t = -(D + 1000)..-1.
      const warmStart = -(D + 1000);
      for (let t = warmStart; t < 0; t += 1) {
        nowMs = base + t;
        if (t % telPeriod === 0) {
          downQueue.push({ mode: sup.mode, ack: sup.appliedCmdSeq, sync_ack: sup.appliedSyncSeq, readyAt: t + D });
        }
        while (downQueue.length > 0 && downQueue[0].readyAt <= t) {
          const frame = downQueue.shift();
          sendTelemetry(ws, frame.mode, { ack: frame.ack, sync_ack: frame.sync_ack });
        }
      }
      nowMs = base;
    } else {
      // Seed initial fresh Idle telemetry so the app is ready to arm at t = 100.
      sendTelemetry(ws, "idle", { ack: null, sync_ack: null });
    }

    const inWindow = (t, win) => win && t >= win[0] && t < win[1];
    const inAnyWindow = (t, wins) => (wins ?? []).some((w) => inWindow(t, w));

    for (let t = 0; t <= totalMs; t += 1) {
      nowMs = base + t;

      // 1. Trigger initial Arm at t = 100.
      if (!armedClickDone && t === 100) {
        armedClickDone = true;
        lastArmClickAt = t;
        el("arm").click();
      }

      // 1b. Optional explicit Disarm & re-Arm schedule (G8: OPUS-R27-1 / CARBON-R27-1 / NEON-R27-2).
      if (cfg.disarmAt !== undefined && !disarmClickDone && t === cfg.disarmAt) {
        disarmClickDone = true;
        el("disarm").click();
      }
      if (cfg.rearmAt !== undefined && !rearmClickDone && t === cfg.rearmAt) {
        rearmClickDone = true;
        rearmAtBtnDisabled = el("arm").disabled;
        if (!el("arm").disabled) lastArmClickAt = t;
        el("arm").click();
      }
      if (cfg.rearmOnceUnlocked && disarmClickDone && !rearmOnUnlockDone && t > cfg.disarmAt && !el("arm").disabled) {
        rearmOnUnlockDone = true;
        lastArmClickAt = t;
        el("arm").click();
      }

      // 2. Optional Teensy reboot.
      if (cfg.rebootAt !== undefined && t === cfg.rebootAt) {
        sup.reboot();
      }

      // 3. Optional operator re-press attempts (only when UI leaves #arm enabled!).
      if (firstPauseNoticeAt !== null) {
        for (const off of repressOffsets) {
          if (!repressFired.has(off) && t >= firstPauseNoticeAt + off) {
            repressFired.add(off);
            if (!el("arm").disabled) lastArmClickAt = t;
            el("arm").click();
          }
        }
        if (cfg.spamRepressEvery10 && t % 10 === 0 && !el("arm").disabled) {
          lastArmClickAt = t;
          el("arm").click();
        }
      }
      if (cfg.repressAtAbs !== undefined && firstEnableTrueAt !== null && t === firstEnableTrueAt + cfg.repressAtAbs) {
        if (!el("arm").disabled) lastArmClickAt = t;
        el("arm").click();
      }

      // 4. Optional Holding-resume scenario (G6): arm first -> uplink stall -> Holding -> downlink stall -> resume + W!
      if (cfg.holdingResume && !holdingResumeClicked && holdingEnteredAt !== null) {
        const resumeAt = holdingEnteredAt + cfg.holdingResume.clickAfterMs;
        if (t === resumeAt) {
          holdingResumeClicked = true;
          lastArmClickAt = t;
          el("arm").click();
          if (cfg.holdingResume.holdW) dispatchKey("w", "KeyW");
        }
      }

      // 5. App 50 ms command ticks & 100 ms UI ticks.
      if (t > 0 && t % 50 === 0) tickCommands(1);
      if (t > 0 && t % 100 === 0) tickUi();

      // Collect newly sent commands and sync probes into FIFO uplink queue.
      while (lastCmdLen < sentControl.length) {
        const c = sentControl[lastCmdLen++];
        if (firstEnableTrueAt === null && c.enable === true) firstEnableTrueAt = t;
        const drop = cfg.dropUplink?.(t, c) ?? false;
        if (!drop) upQueue.push({ kind: "cmd", payload: c, sentAt: t, readyAt: t + U });
      }
      while (lastSyncLen < sentSync.length) {
        const s = sentSync[lastSyncLen++];
        const drop = cfg.dropSync?.(t, s) ?? false;
        if (!drop) upQueue.push({ kind: "sync", payload: s, sentAt: t, readyAt: t + U });
      }

      if (firstPauseNoticeAt === null && window.dog1.state.armNotice.startsWith("Arm not confirmed")) {
        firstPauseNoticeAt = t;
      }

      // 6. Deliver FIFO uplink to Teensy (paused during uplink stall windows).
      const upStalled = inAnyWindow(t, cfg.upStalls) ||
        (firstEnableTrueAt !== null && inAnyWindow(t - firstEnableTrueAt, cfg.upStallsRel));
      if (!upStalled) {
        while (upQueue.length > 0 && upQueue[0].readyAt <= t) {
          const item = upQueue.shift();
          if (item.kind === "cmd") sup.onCommand(t, item.payload, item.sentAt);
          else sup.onSync(item.payload);
        }
      }

      // 7. Teensy 1 kHz Supervisor::update(t).
      sup.update(t);

      // Track blind driving past outage for G6 Holding resume.
      if (cfg.holdingResume && holdingResumeClicked && sup.mode === "active" &&
          t >= (holdingEnteredAt + cfg.holdingResume.downStallStartMs + 900) &&
          t < (holdingEnteredAt + cfg.holdingResume.downStallStartMs + cfg.holdingResume.downStallLenMs)) {
        blindDriveTicks += 1;
      }

      // 8. Teensy emits telemetry every telPeriod ms into FIFO downlink queue.
      if (t % telPeriod === 0) {
        downQueue.push({
          mode: sup.mode,
          ack: sup.appliedCmdSeq,
          sync_ack: sup.appliedSyncSeq,
          readyAt: t + D,
        });
      }

      // 9. Deliver FIFO downlink to browser (respecting stall windows & optional Wi-Fi batching).
      const downStalled = inAnyWindow(t, cfg.downStalls) ||
        (firstEnableTrueAt !== null && inAnyWindow(t - firstEnableTrueAt, cfg.downStallsRel)) ||
        (cfg.holdingResume && holdingEnteredAt !== null &&
          t >= holdingEnteredAt + cfg.holdingResume.downStallStartMs &&
          t < holdingEnteredAt + cfg.holdingResume.downStallStartMs + cfg.holdingResume.downStallLenMs);
      const batchReady = batchMs === 0 || (t % batchMs === 0);
      if (!downStalled && batchReady) {
        while (downQueue.length > 0 && downQueue[0].readyAt <= t) {
          const frame = downQueue.shift();
          sendTelemetry(ws, frame.mode, { ack: frame.ack, sync_ack: frame.sync_ack });
          if (holdingEnteredAt === null && frame.mode === "holding") holdingEnteredAt = t;
        }
      }
    }

    // Release KeyW if held.
    globalThis.window.dispatchEvent(Object.assign(new Event("keyup"), { key: "w", code: "KeyW" }));
    const uncommandedDrops = sup.transitions.filter(
      (tr) =>
        (tr.from === "active" || tr.from === "holding") &&
        tr.to === "idle" &&
        tr.cause !== null &&
        (
          !disarmClickDone ||
          tr.cause.sentAt < cfg.disarmAt ||
          (lastArmClickAt !== null && lastArmClickAt > cfg.disarmAt && tr.cause.sentAt >= lastArmClickAt)
        ),
    );
    const uncommandedFalseIntoArmed = sup.enableFalseEvents.filter(
      (ev) =>
        !disarmClickDone ||
        ev.sentAt < cfg.disarmAt ||
        (lastArmClickAt !== null && lastArmClickAt > cfg.disarmAt && ev.sentAt >= lastArmClickAt),
    );
    return {
      sup,
      finalRobotMode: sup.mode,
      finalArmState: window.dog1.arm.state,
      finalNotice: window.dog1.state.armNotice,
      armDisabled: el("arm").disabled,
      awaitingSync: window.dog1.state.awaitingSync,
      blindDriveTicks,
      rearmAtBtnDisabled,
      rearmOnUnlockDone,
      lastArmClickAt,
      uncommandedDrops,
      uncommandedFalseIntoArmed,
    };
  }

  // G1: Robot never arms (dropped enable:false prelude) across steady 20/40/50/100/450 & batched 41/100 -> causal expiry!
  for (const [telPeriod, batchMs] of [[20, 0], [40, 0], [50, 0], [100, 0], [450, 0], [20, 41], [20, 100]]) {
    const r = runScenario({
      telPeriod,
      batchMs,
      dropUplink: (_t, c) => c.enable === false,
      totalMs: 2500,
    });
    assert.equal(r.sup.limpDrops, 0, `G1 (${telPeriod}/${batchMs}) limpDrop`);
    assert.equal(r.finalRobotMode, "idle");
    assert.equal(r.finalArmState, "off");
    assert.equal(r.armDisabled, false, `G1 (${telPeriod}/${batchMs}) Arm failed to unlock`);
    assert.match(r.finalNotice, /robot still Idle/, `G1 (${telPeriod}/${batchMs}) notice=${r.finalNotice}`);
  }

  // G2: Robot arms cleanly across steady & batched cadences.
  for (const [telPeriod, batchMs] of [[20, 0], [40, 0], [50, 0], [100, 0], [450, 0], [20, 41], [20, 100]]) {
    const r = runScenario({ telPeriod, batchMs, totalMs: 2000 });
    assert.equal(r.sup.limpDrops, 0);
    assert.equal(r.sup.falseIntoArmed, 0);
    assert.equal(r.finalRobotMode, "active");
    assert.equal(r.finalArmState, "on");
    assert.equal(r.finalNotice, "");
  }

  // G3/G4: Downlink stalls [-100,495), [-200,550), [0,750) (steady + batched) and uplink stalls: 0 limp drops!
  for (const [downStallsRel, batchMs] of [
    [[[-100, 495]], 0],
    [[[-200, 550]], 0],
    [[[0, 750]], 0],
    [[[0, 750]], 45],
  ]) {
    const r = runScenario({ downStallsRel, batchMs, spamRepressEvery10: true, totalMs: 3000 });
    assert.equal(r.sup.limpDrops, 0, `G3/G4 stall ${JSON.stringify(downStallsRel)} caused limp drop`);
    assert.equal(r.sup.falseIntoArmed, 0, `G3/G4 stall emitted enable:false into armed robot`);
  }

  // G5 (OPUS-R26-1 KILLER MATRIX with steady-lag warm-up per OPUS-R27-1 P3):
  // U=10 D=700/1000/3000 and U=300 D=300 WITH operator re-press attempts: ZERO limp drops, ZERO false enable:false!
  for (const [U, D, repressAfterNoticeMs, totalMs] of [
    [10, 700, [], 3500],
    [10, 700, [50], 3500],
    [10, 700, [150], 3500],
    [10, 700, [50, 150, 300], 3500],
    [10, 1000, [300], 4500],
    [10, 3000, [50, 150, 300, 1000], 7000],
    [300, 300, [50], 3500],
    [300, 300, [50, 150, 300], 3500],
  ]) {
    const r = runScenario({ U, D, warmup: true, repressAfterNoticeMs, spamRepressEvery10: true, totalMs });
    assert.equal(r.sup.limpDrops, 0,
      `OPUS-R26-1 REGRESSION (U=${U}, D=${D}, repress=${repressAfterNoticeMs}): limp=${r.sup.limpDrops}`);
    assert.equal(r.sup.falseIntoArmed, 0,
      `OPUS-R26-1 REGRESSION (U=${U}, D=${D}): falseIntoArmed=${r.sup.falseIntoArmed}`);
    assert.ok(r.finalRobotMode === "holding" || r.finalRobotMode === "active",
      `OPUS-R26-1 (U=${U}, D=${D}): unexpected final mode ${r.finalRobotMode}`);
  }
  for (const repressAtAbs of [695, 705]) {
    const r = runScenario({ U: 10, D: 700, warmup: true, repressAtAbs, totalMs: 3500 });
    assert.equal(r.sup.limpDrops, 0, `G7 repress@${repressAtAbs} caused limp drop`);
    assert.equal(r.sup.falseIntoArmed, 0, `G7 repress@${repressAtAbs} sent enable:false into armed`);
  }

  // G6 (CARBON-R26-1 + NEON-R25-2 MATRIX): Holding resume + 1500/3000 ms downlink stall at X = 0, 20, 100, 200, 350, 499, 500 ms!
  // Zero limp drops, zero enable:false into armed, AND ZERO blind driving past outage (SimSupervisor settles in Holding)!
  for (const clickAfterMs of [0, 20, 100, 200, 350, 499, 500]) {
    const r = runScenario({
      upStalls: [[600, 1050]],  // triggers Active -> Holding
      holdingResume: {
        clickAfterMs,
        downStallStartMs: 0,
        downStallLenMs: 2500,
        holdW: true,
      },
      totalMs: 5500,
    });
    assert.equal(r.sup.limpDrops, 0, `G6 X=${clickAfterMs}: limp drop`);
    assert.equal(r.sup.falseIntoArmed, 0, `G6 X=${clickAfterMs}: false enable:false into armed`);
    assert.equal(r.blindDriveTicks, 0, `CARBON-R26-1 G6 X=${clickAfterMs}: blind driving persisted past outage!`);
    assert.equal(r.finalRobotMode, "holding", `G6 X=${clickAfterMs}: must settle in Holding`);
  }

  // G7b: Genuine lost uplink enable:true (and transient Sync drop recovered on 250 ms retry) + Teensy reboot mid-arm!
  {
    let syncDrops = 0;
    const rDrop = runScenario({
      dropUplink: (t, c) => c.enable === true && t < 900,
      dropSync: () => (syncDrops++ === 0),  // drop 1st Sync probe -> 250 ms retry must recover!
      totalMs: 2500,
    });
    assert.equal(rDrop.sup.limpDrops, 0);
    assert.equal(rDrop.finalRobotMode, "idle");
    assert.equal(rDrop.awaitingSync, null, "Sync retry must resolve causal barrier");
    assert.equal(rDrop.armDisabled, false, "Arm must unlock cleanly after Sync retry confirms Idle");
    assert.match(rDrop.finalNotice, /robot still Idle/);

    const rReboot = runScenario({
      U: 10,
      D: 20,
      rebootAt: 300,  // Teensy reboots right after arming
      downStalls: [[250, 850]],  // downlink stalled across reboot so Active frames are lost
      totalMs: 2500,
    });
    assert.equal(rReboot.finalRobotMode, "idle");
    assert.equal(rReboot.awaitingSync, null, "Teensy reboot must resolve via sync_ack");
    assert.equal(rReboot.armDisabled, false, "Arm must unlock cleanly after Teensy reboot");
  }

  // G8 (OPUS-R27-1 + CARBON-R27-1 + NEON-R27-2): Full 120-cell warm-start Arm -> Disarm -> re-Arm co-sim matrix!
  // U in {10, 300}, D in {300, 500, 700, 1000, 3000}, Disarm @350/@400/@600, re-Arm +50/+100/+200/+400:
  // ZERO uncommanded limp drops (0/120!), ZERO uncommanded enable:false into armed robot, 100% reliable explicit Disarm!
  {
    const ctrl = runScenario({ U: 10, D: 700, warmup: true, disarmAt: 400, totalMs: 3000 });
    assert.equal(ctrl.sup.limpDrops, 1, "G8 control: operator's own Disarm drops Active -> Idle once");
    assert.equal(ctrl.uncommandedDrops.length, 0);
    assert.equal(ctrl.finalRobotMode, "idle");
    assert.equal(ctrl.finalArmState, "off");

    let cellsRun = 0;
    for (const U of [10, 300]) {
      for (const D of [300, 500, 700, 1000, 3000]) {
        for (const disarmAt of [350, 400, 600]) {
          for (const rearmOff of [50, 100, 200, 400]) {
            cellsRun += 1;
            const totalMs = Math.max(4500, D * 2 + 2200);
            const r = runScenario({
              U,
              D,
              warmup: true,
              disarmAt,
              rearmAt: disarmAt + rearmOff,
              rearmOnceUnlocked: true,
              totalMs,
            });
            assert.equal(r.uncommandedDrops.length, 0,
              `OPUS-R27-1 G8 (U=${U} D=${D} disarm@${disarmAt} rearm+${rearmOff}): uncommanded limp drop ${JSON.stringify(r.uncommandedDrops)} transitions=${JSON.stringify(r.sup.transitions)}`);
            assert.equal(r.uncommandedFalseIntoArmed.length, 0,
              `OPUS-R27-1 G8 (U=${U} D=${D} disarm@${disarmAt} rearm+${rearmOff}): uncommanded enable:false into armed ${JSON.stringify(r.uncommandedFalseIntoArmed)}`);
            assert.equal(r.rearmOnUnlockDone, true,
              `G8 (U=${U} D=${D} disarm@${disarmAt} rearm+${rearmOff}): #arm never unlocked after causal Idle`);
            assert.ok(r.finalRobotMode === "active" || r.finalRobotMode === "holding",
              `G8 (U=${U} D=${D} disarm@${disarmAt} rearm+${rearmOff}): re-arm did not leave robot standing (${r.finalRobotMode})`);
          }
        }
      }
    }
    assert.equal(cellsRun, 120, "G8 must execute all 120 Arm->Disarm->re-Arm cells");

    // G8 VARIANT (OPUS-R27-1): Dropped 2nd Arm enable:true after causal Disarm unlock must NEVER
    // falsely confirm "on" -> silent "off"; it must report "Arm not confirmed: robot still Idle"!
    const rDrop2 = runScenario({
      U: 10,
      D: 700,
      warmup: true,
      disarmAt: 400,
      rearmOnceUnlocked: true,
      dropUplink: (t, c) => t > 400 && c.enable === true,
      totalMs: 4500,
    });
    assert.equal(rDrop2.uncommandedDrops.length, 0);
    assert.equal(rDrop2.finalRobotMode, "idle");
    assert.equal(rDrop2.finalArmState, "off");
    assert.match(rDrop2.finalNotice, /robot still Idle/, `G8 dropped-rearm notice=${rDrop2.finalNotice}`);

    // G8b (NEON-R27-2 M4-1 / CARBON-R27-1 PROBE_B): Explicit Disarm during awaitingSync (lagging Idle on screen)
    // with 1st disarm frame DROPPED 5 ms before lagging Active arrives: retries MUST continue and disarm robot to Idle!
    let droppedDisarmFrames = 0;
    const rDropDisarm = runScenario({
      U: 10,
      D: 700,
      warmup: true,
      disarmAt: 850,  // during awaitingSync while lagging Idle is still on screen (Active arrives ~910)
      dropUplink: (t, c) => {
        if (t >= 850 && c.enable === false && droppedDisarmFrames === 0) {
          droppedDisarmFrames += 1;
          return true;
        }
        return false;
      },
      totalMs: 3500,
    });
    assert.equal(droppedDisarmFrames, 1, "must have dropped the initial disarm frame");
    assert.equal(rDropDisarm.finalRobotMode, "idle",
      `NEON-R27-2 M4-1: dropped 1st disarm frame left robot energized (${rDropDisarm.finalRobotMode}), transitions=${JSON.stringify(rDropDisarm.sup.transitions)}`);
    assert.equal(rDropDisarm.finalArmState, "off");
    assert.equal(rDropDisarm.armDisabled, false, "Arm must unlock once causal post-disarm Idle confirms");
  }

  // G9 (NEON-R27-1 + CARBON-R27-2 closed-loop 700 ms & 3000 ms latency):
  // Arm -> link stall pauses into awaitingSync -> delayed Active confirms late ("commands paused;
  // press Arm to resume") -> operator switches to trot, clicks Arm (arm.arm("active")), holds W,
  // while resume:true is dropped on uplink -> MUST expire cleanly to "robot still Holding" with
  // arm.state === "off", ZERO blind drive commands past pause, and ZERO limp drops!
  for (const D of [700, 3000]) {
    simBaseMs += 40000;
    const base = simBaseMs;
    const U = 10;
    const telPeriod = 20;
    nowMs = base - (D + 1000);
    const ws = connectAsDriver();
    const sup = new SimSupervisor();
    const upQueue = [];
    const downQueue = [];
    let lastCmdLen = 0;
    let lastSyncLen = 0;
    for (let t = -(D + 1000); t < 0; t += 1) {
      nowMs = base + t;
      if (t % telPeriod === 0) downQueue.push({ mode: sup.mode, ack: sup.appliedCmdSeq, sync_ack: sup.appliedSyncSeq, readyAt: t + D });
      while (downQueue.length > 0 && downQueue[0].readyAt <= t) {
        const f = downQueue.shift();
        sendTelemetry(ws, f.mode, { ack: f.ack, sync_ack: f.sync_ack });
      }
    }
    let clickedResume = false;
    let resumeSeq = null;
    let blindDriveAfterCausalHolding = 0;
    const totalMs = D * 3 + 3000;
    for (let t = 0; t <= totalMs; t += 1) {
      nowMs = base + t;
      if (t === 100) el("arm").click();
      if (
        !clickedResume &&
        window.dog1.state.telemetry?.mode === "active" &&
        window.dog1.arm.state === "off" &&
        !el("arm").disabled
      ) {
        clickedResume = true;
        el("gait").value = "trot";
        el("gait").dispatchEvent(new Event("change"));
        el("arm").click();
        dispatchKey("w", "KeyW");
      }
      if (t > 0 && t % 50 === 0) tickCommands(1);
      if (t > 0 && t % 100 === 0) tickUi();
      while (lastCmdLen < sentControl.length) {
        const c = sentControl[lastCmdLen++];
        if (clickedResume && c.resume === true) {
          if (resumeSeq === null) resumeSeq = c.seq;
          continue;  // drop resume:true on uplink!
        }
        if (
          resumeSeq !== null &&
          window.dog1.state.telemetry?.mode === "holding" &&
          (window.dog1.state.telemetry?.ack ?? 0) >= resumeSeq &&
          c.enable === true &&
          c.vx > 0
        ) {
          blindDriveAfterCausalHolding += 1;
        }
        upQueue.push({ kind: "cmd", payload: c, readyAt: t + U });
      }
      while (lastSyncLen < sentSync.length) {
        upQueue.push({ kind: "sync", payload: sentSync[lastSyncLen++], readyAt: t + U });
      }
      while (upQueue.length > 0 && upQueue[0].readyAt <= t) {
        const item = upQueue.shift();
        if (item.kind === "cmd") sup.onCommand(t, item.payload);
        else sup.onSync(item.payload);
      }
      sup.update(t);
      if (t % telPeriod === 0) {
        downQueue.push({ mode: sup.mode, ack: sup.appliedCmdSeq, sync_ack: sup.appliedSyncSeq, readyAt: t + D });
      }
      while (downQueue.length > 0 && downQueue[0].readyAt <= t) {
        const f = downQueue.shift();
        sendTelemetry(ws, f.mode, { ack: f.ack, sync_ack: f.sync_ack });
      }
    }
    globalThis.window.dispatchEvent(Object.assign(new Event("keyup"), { key: "w", code: "KeyW" }));
    assert.equal(clickedResume, true, `G9 D=${D}: never reached late-Active resume state`);
    assert.ok(resumeSeq !== null, `G9 D=${D}: never emitted resume:true`);
    assert.equal(sup.limpDrops, 0, `G9 D=${D}: limp drop`);
    assert.equal(sup.falseIntoArmed, 0, `G9 D=${D}: false enable:false into armed`);
    assert.equal(blindDriveAfterCausalHolding, 0, `G9 D=${D}: streamed blind drive into Holding`);
    assert.equal(sup.mode, "holding", `G9 D=${D}: robot mode=${sup.mode}`);
    assert.equal(window.dog1.arm.state, "off", `G9 D=${D}: arm.state stuck ${window.dog1.arm.state}`);
    assert.match(window.dog1.state.armNotice, /robot still Holding/, `G9 D=${D}: notice=${window.dog1.state.armNotice}`);
    assert.equal(el("arm").disabled, false, `G9 D=${D}: #arm failed to unlock after causal Holding`);
  }
});

test("CARBON-R26-1: Holding resume (arm.arm('holding') and adoptHolding()) at normal 0-20 ms telemetry age pauses on downlink outage and expires on dropped resume:true", () => {
  // (1) arm.arm("holding") at normal 20 ms telemetry age + KeyW held + downlink dies:
  //     armConfirm(pendingMode: "holding") pauses cleanly (zero blind streaming past outage!).
  {
    nowMs = 900000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws, "active", { ack: sentControl[sentControl.length - 1].seq });
    el("gait").value = "trot";
    el("gait").dispatchEvent(new Event("change"));

    nowMs = 900200;
    sendTelemetry(ws, "holding");
    nowMs = 900220;  // normal 20 ms telemetry age!
    sentControl.length = 0;
    sentSync.length = 0;
    el("arm").click();
    assert.equal(window.dog1.arm.state, "resuming");
    dispatchKey("w", "KeyW");

    // Ticks 1..4 run at 900270..900420: Tick 3 sets armConfirm(pendingMode: "holding"), Tick 4 flips arm.state -> "on".
    for (let i = 0; i < 4; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    assert.equal(window.dog1.arm.state, "on");
    assert.equal(window.dog1.state.armConfirm?.pendingMode, "holding",
      "CARBON-R26-1: Holding resume must set armConfirm with pendingMode === 'holding'");
    assert.equal(el("arm").disabled, true,
      "CARBON-R26-1: #arm must stay disabled/idempotent while Holding resume is awaiting confirmation");

    // Downlink dead -> at 900700 (500 ms stale), pauses immediately and stops streaming enable:true + vx!
    nowMs = 900700;
    sentControl.length = 0;
    for (let i = 0; i < 10; i += 1) {
      tickCommands(1);
      nowMs += 50;
    }
    assert.equal(window.dog1.arm.state, "off", "CARBON-R26-1: must pause locally instead of driving blind forever");
    assert.equal(window.dog1.state.allowDisarmSend, false);
    assert.ok(window.dog1.state.awaitingSync !== null);
    assert.equal(sentControl.length, 0, `CARBON-R26-1: streamed blind commands past outage: ${JSON.stringify(sentControl)}`);
    assert.ok(sentSync.length >= 1);
    assert.match(el("drive-readout").textContent, /^holding.*Arm not confirmed: telemetry lost/);
    globalThis.window.dispatchEvent(Object.assign(new Event("keyup"), { key: "w", code: "KeyW" }));
  }

  // (2) adoptHolding() at 0 ms telemetry age + KeyW held + downlink dies: also arms armConfirm and pauses!
  {
    resetPageState();
    nowMs = 910000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    el("arm").click();
    assert.equal(window.dog1.arm.state, "arming");
    sendTelemetry(ws, "holding");  // 0 ms age -> adoptHolding() -> arm.state === "resuming"
    assert.equal(window.dog1.arm.state, "resuming");
    dispatchKey("w", "KeyW");
    for (let i = 0; i < 4; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    assert.equal(window.dog1.state.armConfirm?.pendingMode, "holding");
    nowMs = 910500;
    sentControl.length = 0;
    tickCommands(5);
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(sentControl.length, 0, "CARBON-R26-1: adoptHolding() streamed blind commands past outage");
    globalThis.window.dispatchEvent(Object.assign(new Event("keyup"), { key: "w", code: "KeyW" }));
  }

  // (3) Live 50 Hz Holding telemetry when resume:true is dropped/ignored on Teensy (ack >= cmdSeq):
  //     expires cleanly to arm.state === "off", notice "robot still Holding", #arm re-enabled, ZERO enable:false!
  {
    resetPageState();
    nowMs = 920000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding");
    sentControl.length = 0;
    el("arm").click();
    for (let i = 0; i < 4; i += 1) {
      nowMs += 50;
      // Echo pre-resume acks (< Tick 3's resume:true seq) while the resume sequence completes.
      const preResumeAck = i === 0 ? null : sentControl[Math.min(i - 1, 1)].seq;
      sendTelemetry(ws, "holding", { ack: preResumeAck });
      tickCommands(1);
    }
    const resumeCmdSeq = sentControl[2].seq;
    assert.equal(sentControl[2].resume, true);
    assert.equal(window.dog1.arm.state, "on");
    assert.equal(window.dog1.state.armConfirm?.cmdSeq, resumeCmdSeq);
    assert.equal(el("arm").disabled, true, "Arm must stay disabled while awaiting causal resume ack");

    sentControl.length = 0;
    nowMs += 20;
    sendTelemetry(ws, "holding", { ack: resumeCmdSeq });
    assert.equal(window.dog1.arm.state, "off", "CARBON-R26-1: causal Holding ack must disarm locally instead of sticking 'on'");
    assert.equal(window.dog1.state.allowDisarmSend, false, "must NEVER emit background enable:false into Holding");
    assert.equal(el("arm").disabled, false, "Arm must re-enable cleanly for retry");
    assert.match(el("drive-readout").textContent, /^holding.*Arm not confirmed: robot still Holding/);
    // Subsequent 50 Hz Holding frames preserve the notice and emit ZERO enable:false!
    nowMs += 20;
    sendTelemetry(ws, "holding", { ack: resumeCmdSeq });
    tickCommands(4);
    assert.equal(sentControl.length, 0, `emitted commands into Holding after expiry: ${JSON.stringify(sentControl)}`);
    assert.match(el("drive-readout").textContent, /^holding.*Arm not confirmed: robot still Holding/);
  }
});

test("CARBON-R26-2 / NEON-R26-1: idlePrelude stale abort latches armUnconfirmed + awaitingSync and currentCommand() structurally forbids background enable:false into Active/Holding", () => {
  // (1) PROBE 1 (NEON-R26-1) & CARBON-R26-2: stale abort of zero-frame idlePrelude latches
  //     armUnconfirmed = true and awaitingSync !== null; neither a subsequent pre-arm Idle frame
  //     nor a [idle, holding] / [idle, active] burst can re-enable allowDisarmSend or emit enable:false!
  for (const [idx, burstMode] of ["holding", "active"].entries()) {
    resetPageState();
    nowMs = 950000 + idx * 5000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    el("arm").click();
    nowMs += 450;  // still fresh (< 500 ms) at click time? Re-run exact sequence:
    el("disarm").click();
    nowMs += 50;
    sendTelemetry(ws, "idle", { ack: lastSentSeq() });  // telemetryAt = t0
    nowMs += 460;  // age 460 ms < 500 ms -> Arm #2 enters unstarted "arming"
    sentControl.length = 0;
    sentSync.length = 0;
    el("arm").click();
    assert.equal(window.dog1.arm.state, "arming");
    // Age hits 510 ms >= 500 ms before Tick 1 -> idlePrelude stale abort!
    nowMs += 50;
    tickCommands(1);
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.armUnconfirmed, true, "NEON-R26-1: idlePrelude stale abort must latch armUnconfirmed");
    assert.equal(window.dog1.state.allowDisarmSend, false);
    assert.ok(window.dog1.state.awaitingSync !== null, "idlePrelude stale abort must set awaitingSync");
    assert.equal(sentControl.length, 0);

    // Pre-sync [idle, holding|active] burst (both split across a command tick and back-to-back):
    // ZERO enable:false emitted, allowDisarmSend stays false, and late-stall notice is preserved!
    nowMs += 20;
    sendTelemetry(ws, "idle");
    assert.equal(window.dog1.state.allowDisarmSend, false,
      "NEON-R26-1: post-abort pre-sync Idle must not re-enable allowDisarmSend");
    tickCommands(2);
    assert.equal(sentControl.length, 0,
      `NEON-R26-1: emitted enable:false after post-abort Idle: ${JSON.stringify(sentControl)}`);
    sendTelemetry(ws, burstMode);
    assert.equal(window.dog1.state.allowDisarmSend, false,
      `CARBON-R26-2: [idle, ${burstMode}] burst must keep allowDisarmSend false`);
    assert.match(el("drive-readout").textContent, /Arm confirmed late \(link stall\)/);
    tickCommands(4);
    assert.equal(sentControl.length, 0,
      `CARBON-R26-2: emitted uncommanded enable:false into standing ${burstMode}: ${JSON.stringify(sentControl)}`);
  }

  // (2) Direct structural guard check (CARBON-R26-2): even if idle -> holding arrives while arm.state === "off"
  //     with !armUnconfirmed and !localDisarmPending (or even if allowDisarmSend were forced true),
  //     currentCommand() NEVER emits background enable:false into Active or Holding!
  for (const [idx, mode] of ["holding", "active"].entries()) {
    resetPageState();
    nowMs = 970000 + idx * 2000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    assert.equal(window.dog1.state.allowDisarmSend, true);
    sentControl.length = 0;
    sendTelemetry(ws, mode);
    assert.equal(window.dog1.state.allowDisarmSend, false,
      `CARBON-R26-2: ${mode} telemetry while disarmed must clear allowDisarmSend`);
    tickCommands(3);
    assert.equal(sentControl.length, 0, `emitted enable:false into ${mode}`);
    // Even if allowDisarmSend is artificially forced true, structural guard in currentCommand() still blocks!
    window.dog1.state.allowDisarmSend = true;
    tickCommands(3);
    assert.equal(sentControl.length, 0,
      `CARBON-R26-2: structural guard failed to block background enable:false into ${mode}`);
    // Explicit Disarm (setting localDisarmPending = true) STILL sends enable:false immediately!
    el("disarm").click();
    assert.equal(sentControl.length, 1);
    assert.equal(sentControl[0].enable, false);
  }
});

test("OPUS-R27-1 / CARBON-R27-1 / NEON-R27-2: deterministic causal Disarm barrier, stale pre-Arm Active/Idle rejection, and NEON-R27-1 / CARBON-R27-2 arm.arm('active') causal armConfirm", () => {
  // (1) OPUS-R27-1 deterministic unit test:
  //     Arm -> Disarm while view is lagging Idle (#arm stays disabled across lagging pre-Disarm Idle/Active)
  //     -> causal Idle unlocks #arm -> re-Arm (seq N2) -> stale Active(ack < N2) then stale Idle(ack < N2)
  //     MUST NOT falsely confirm armConfirm, trigger leftArmed, or emit enable:false!
  {
    nowMs = 990000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    el("arm").click();
    tickCommands(3);
    const arm1Seq = sentControl[sentControl.length - 1].seq;
    assert.equal(window.dog1.arm.state, "on");

    // Disarm while view is still lagging Idle (during armConfirm)!
    sentControl.length = 0;
    el("disarm").click();
    const disarmSeq = sentControl[0].seq;
    assert.equal(sentControl[0].enable, false);
    assert.equal(window.dog1.state.localDisarmPending, true, "disarmNow during lagging Idle must set localDisarmPending");
    assert.equal(window.dog1.state.localDisarmSeq, disarmSeq);
    assert.equal(el("arm").disabled, true, "#arm must stay disabled until causal post-disarm Idle");

    // Lagging pre-Disarm Idle(ack: null), Idle(ack < disarmSeq), and Active(ack: arm1Seq < disarmSeq)
    // MUST NOT clear localDisarmPending, unlock #arm, flip readout to 'active', or stop enable:false retries!
    sendTelemetry(ws, "idle", { ack: null });
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(el("arm").disabled, true);
    sendTelemetry(ws, "idle", { ack: disarmSeq - 1 });
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(el("arm").disabled, true);
    sendTelemetry(ws, "active", { ack: arm1Seq });
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(window.dog1.state.allowDisarmSend, true);
    assert.equal(el("arm").disabled, true);
    assert.match(el("drive-readout").textContent, /^disarmed/);
    sentControl.length = 0;
    tickCommands(2);
    assert.equal(sentControl.length, 2, "must continue 20 Hz enable:false retries across lagging Active");
    assert.ok(sentControl.every((c) => c.enable === false));

    // Causal post-disarm Idle (ack >= disarmSeq) unlocks #arm cleanly!
    sendTelemetry(ws, "idle", { ack: disarmSeq });
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(window.dog1.state.localDisarmSeq, null);
    assert.equal(el("arm").disabled, false);

    // Re-Arm (seq N2), then inject stale Active(ack < N2) followed by stale Idle(ack < N2):
    sentControl.length = 0;
    el("arm").click();
    tickCommands(3);
    const arm2Seq = sentControl[sentControl.length - 1].seq;
    assert.equal(window.dog1.state.armConfirm?.cmdSeq, arm2Seq);

    sentControl.length = 0;
    sendTelemetry(ws, "active", { ack: arm1Seq });
    assert.equal(window.dog1.state.armConfirm?.cmdSeq, arm2Seq,
      "OPUS-R27-1: stale Active(ack < N2) must NOT falsely confirm armConfirm");
    sendTelemetry(ws, "idle", { ack: disarmSeq });
    assert.equal(window.dog1.arm.state, "on",
      "OPUS-R27-1: stale Idle(ack < N2) after stale Active must NOT trigger leftArmed");
    assert.equal(window.dog1.state.armConfirm?.cmdSeq, arm2Seq);
    tickCommands(2);
    assert.ok(sentControl.length === 2 && sentControl.every((c) => c.enable === true),
      `OPUS-R27-1: stale frames caused uncommanded enable:false: ${JSON.stringify(sentControl)}`);

    // Genuine causal Active(ack >= N2) confirms cleanly!
    sendTelemetry(ws, "active", { ack: arm2Seq });
    assert.equal(window.dog1.state.armConfirm, null);
    assert.equal(window.dog1.state.armConfirmedAck, true);
  }

  // (2) NEON-R27-1 / CARBON-R27-2 (M1a/b/c, PROBE_C_EXACT, PROBE_D_EXACT):
  //     Resuming via arm.arm("active") from late-stall paused Active MUST arm state.armConfirm(pendingMode: "holding"),
  //     reject stale pre-resume Active/Holding frames, expire cleanly on causal Holding(ack >= cmdSeq),
  //     and pause cleanly on downlink outage with ZERO blind {enable: true, vx: 360} streaming!
  {
    resetPageState();
    nowMs = 1010000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    el("arm").click();
    tickCommands(3);
    const arm1Seq = sentControl[sentControl.length - 1].seq;
    // Pause via link stall (awaitingSync) -> delayed Active confirms late with commands paused!
    nowMs += LIMITS.arm_confirm_ms + 50;
    tickCommands(1);
    assert.ok(window.dog1.state.awaitingSync !== null);
    sendTelemetry(ws, "active", { ack: arm1Seq });
    assert.equal(window.dog1.arm.state, "off");
    assert.match(window.dog1.state.armNotice, /Arm confirmed late \(link stall\): commands paused/);
    el("gait").value = "trot";
    el("gait").dispatchEvent(new Event("change"));

    // Operator follows UI prompt and clicks Arm while telemetry.mode === "active", holding W!
    sentControl.length = 0;
    sentSync.length = 0;
    el("arm").click();
    assert.equal(window.dog1.arm.state, "resuming");
    dispatchKey("w", "KeyW");
    for (let i = 0; i < 4; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    const resumeSeq = sentControl[2].seq;
    assert.equal(sentControl[2].resume, true);
    assert.equal(window.dog1.arm.state, "on");
    assert.equal(window.dog1.state.armConfirm?.pendingMode, "holding",
      "NEON-R27-1 / CARBON-R27-2: arm.arm('active') MUST arm state.armConfirm");
    assert.equal(window.dog1.state.armConfirm?.cmdSeq, resumeSeq);
    assert.equal(el("arm").disabled, true);

    // Pre-resume lagging Active(ack < resumeSeq) and Holding(ack < resumeSeq) MUST NOT clear armConfirm or unlock #arm!
    nowMs += 20;
    sendTelemetry(ws, "active", { ack: arm1Seq });
    assert.equal(window.dog1.state.armConfirm?.cmdSeq, resumeSeq,
      "stale pre-resume Active(ack < resumeSeq) must not prematurely clear armConfirm");
    sendTelemetry(ws, "holding", { ack: arm1Seq });
    assert.equal(window.dog1.state.armConfirm?.cmdSeq, resumeSeq);
    assert.equal(el("arm").disabled, true, "delayed pre-resume Holding must not unlock #arm mid-flight");

    // PROBE_D / M1(b): causal Holding(ack >= resumeSeq) (dropped resume:true) expires immediately!
    sentControl.length = 0;
    sendTelemetry(ws, "holding", { ack: resumeSeq });
    assert.equal(window.dog1.arm.state, "off", "NEON-R27-1: causal Holding ack must disarm arm.arm('active')");
    assert.equal(window.dog1.state.armConfirm, null);
    assert.equal(window.dog1.state.allowDisarmSend, false);
    assert.equal(el("arm").disabled, false);
    assert.match(el("drive-readout").textContent, /^holding.*Arm not confirmed: robot still Holding/);
    tickCommands(4);
    assert.equal(sentControl.length, 0, `streamed blind commands into Holding: ${JSON.stringify(sentControl)}`);
    globalThis.window.dispatchEvent(Object.assign(new Event("keyup"), { key: "w", code: "KeyW" }));
  }

  // (3) PROBE_C / M1(c) + buffered pre-resume Active during awaitingSync (D = 700..3000 ms):
  //     arm.arm("active") + KeyW + downlink outage -> pauses cleanly with ZERO blind drive commands,
  //     and buffered pre-resume Active(ack < resumeSeq) during awaitingSync NEVER unlocks #arm prematurely!
  {
    resetPageState();
    nowMs = 1030000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "active");  // reconnect to already-Active robot (arm.state === "off")
    el("gait").value = "trot";
    el("gait").dispatchEvent(new Event("change"));
    sentControl.length = 0;
    sentSync.length = 0;
    el("arm").click();
    assert.equal(window.dog1.arm.state, "resuming");
    dispatchKey("w", "KeyW");
    for (let i = 0; i < 4; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    const resumeSeq = sentControl[2].seq;
    assert.equal(window.dog1.state.armConfirm?.cmdSeq, resumeSeq);

    // Downlink dies past 500 ms stale -> MUST pause cleanly into awaitingSync with ZERO blind drive commands!
    nowMs += LIMITS.arm_confirm_ms + 100;
    sentControl.length = 0;
    for (let i = 0; i < 10; i += 1) {
      tickCommands(1);
      nowMs += 50;
    }
    assert.equal(window.dog1.arm.state, "off", "CARBON-R27-2 PROBE_C: must pause instead of streaming blind drive");
    assert.equal(window.dog1.state.allowDisarmSend, false);
    assert.ok(window.dog1.state.awaitingSync !== null);
    assert.equal(el("arm").disabled, true);
    assert.equal(sentControl.length, 0, `CARBON-R27-2 PROBE_C: streamed blind commands: ${JSON.stringify(sentControl)}`);
    assert.ok(sentSync.length >= 1);

    // Buffered pre-resume Active(ack: null) and Active(ack: resumeSeq - 1) MUST NOT clear awaitingSync!
    sendTelemetry(ws, "active", { ack: null });
    assert.ok(window.dog1.state.awaitingSync !== null, "pre-resume Active(ack:null) cleared awaitingSync");
    assert.equal(el("arm").disabled, true);
    sendTelemetry(ws, "active", { ack: resumeSeq - 1 });
    assert.ok(window.dog1.state.awaitingSync !== null, "pre-resume Active(ack<resumeSeq) cleared awaitingSync");
    assert.equal(el("arm").disabled, true);

    // Causal Holding(ack >= resumeSeq) resolves awaitingSync cleanly to "robot still Holding"!
    sendTelemetry(ws, "holding", { ack: resumeSeq });
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(window.dog1.state.allowDisarmSend, false);
    assert.equal(el("arm").disabled, false);
    assert.match(el("drive-readout").textContent, /^holding.*Arm not confirmed: robot still Holding/);
    globalThis.window.dispatchEvent(Object.assign(new Event("keyup"), { key: "w", code: "KeyW" }));
  }
});

test("R29 (NEON-R28-2 / CARBON-R28-2): unstarted arming + Active routes through resuming + causal armConfirm (0 blind drive on outage, resumes Holding)", () => {
  // (1) PROBE 2A / M1: Active arrives during unstarted "arming" prelude while KeyW held in trot,
  //     then downlink dies -> pauses cleanly into awaitingSync with ZERO blind drive commands!
  {
    nowMs = 1100000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    el("gait").value = "trot";
    el("gait").dispatchEvent(new Event("change"));
    sentControl.length = 0;
    sentSync.length = 0;

    el("arm").click();
    assert.equal(window.dog1.arm.state, "arming");
    assert.equal(window.dog1.arm.count, window.dog1.arm.low);

    nowMs += 5;
    sendTelemetry(ws, "active");
    assert.equal(window.dog1.arm.state, "resuming");
    assert.equal(window.dog1.state.allowDisarmSend, false);
    dispatchKey("w", "KeyW");

    // Ticks 1..4 send enable:true + rising resume edge and arm causal armConfirm(pendingMode: "holding").
    for (let i = 0; i < 4; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    assert.equal(sentControl.length, 4);
    assert.ok(sentControl.every((c) => c.enable === true));
    assert.deepEqual(sentControl.map((c) => c.resume), [false, false, true, true]);
    assert.equal(window.dog1.state.armConfirm?.pendingMode, "holding");
    assert.equal(window.dog1.state.armConfirm?.cmdSeq, sentControl[2].seq);

    // Downlink dies past 500 ms stale -> MUST pause cleanly into awaitingSync with ZERO blind trot streaming!
    nowMs += LIMITS.arm_confirm_ms + 100;
    sentControl.length = 0;
    for (let i = 0; i < 15; i += 1) {
      tickCommands(1);
      nowMs += 50;
    }
    assert.equal(window.dog1.arm.state, "off", "NEON-R28-2 / CARBON-R28-2: streamed blind trot across dead downlink");
    assert.equal(window.dog1.state.allowDisarmSend, false);
    assert.ok(window.dog1.state.awaitingSync !== null);
    assert.equal(el("arm").disabled, true);
    assert.equal(sentControl.length, 0, `blind commands streamed after outage: ${JSON.stringify(sentControl)}`);
    assert.ok(sentSync.length >= 1);
    globalThis.window.dispatchEvent(Object.assign(new Event("keyup"), { key: "w", code: "KeyW" }));
  }

  // (2) PROBE 2B / M1: Teensy timed out Active -> Holding on the wire right after emitting Active.
  //     (a) Normal link: rising resume:true edge resumes Holding -> Active cleanly with 0 limp drops.
  //     (b) Dropped resume edge: causal Holding(ack >= resumeSeq) expires cleanly to "robot still Holding" (0 blind drive).
  {
    resetPageState();
    nowMs = 1110000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    el("gait").value = "trot";
    el("gait").dispatchEvent(new Event("change"));
    sentControl.length = 0;

    el("arm").click();
    nowMs += 5;
    sendTelemetry(ws, "active");
    assert.equal(window.dog1.arm.state, "resuming");
    dispatchKey("w", "KeyW");

    // Simulate Teensy entering Holding on the wire right after sending that Active frame:
    // Ticks 1..2 emit {enable:true, resume:false}, Tick 3 emits {enable:true, resume:true} (rising edge!),
    // which resumes Teensy from Holding -> Active!
    let sawResumeRising = false;
    let prevResume = false;
    for (let i = 0; i < 4; i += 1) {
      nowMs += 50;
      tickCommands(1);
      const last = sentControl[sentControl.length - 1];
      assert.equal(last.enable, true);
      if (last.resume && !prevResume) sawResumeRising = true;
      prevResume = last.resume;
    }
    assert.equal(sawResumeRising, true, "NEON-R28-2 / CARBON-R28-2: must emit rising resume edge for Holding race");
    const resumeSeq = sentControl[2].seq;
    assert.equal(window.dog1.state.armConfirm?.cmdSeq, resumeSeq);

    // Subcase (b): if Teensy stayed Holding and echoed causal ack >= resumeSeq, MUST disarm locally (0 blind drive).
    sentControl.length = 0;
    nowMs += 20;
    sendTelemetry(ws, "holding", { ack: resumeSeq });
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.allowDisarmSend, false);
    assert.equal(el("arm").disabled, false);
    assert.match(el("drive-readout").textContent, /^holding.*Arm not confirmed: robot still Holding/);
    tickCommands(4);
    assert.equal(sentControl.length, 0, `streamed commands into Holding: ${JSON.stringify(sentControl)}`);
    globalThis.window.dispatchEvent(Object.assign(new Event("keyup"), { key: "w", code: "KeyW" }));
  }
});

test("R29 (OPUS-R28-1 / NEON-R28-3 / CARBON-R28-3): armed joint edits always clear on brownout Idle during resume/awaitingSync and on Disarm during lagging Idle", () => {
  const allZero = new Array(12).fill(0);

  // (1) OPUS-R28-1 / NEON-R28-3 (Probe B2 & M2): brownout Idle with ack:null OR ack:(armStartSeq - 1)
  //     during unconfirmed Holding -> Active resume clears armed joint edits IMMEDIATELY, preserves
  //     "Arm not confirmed: robot still Idle" on causal Idle, and fresh Arm commands live telemetry pose!
  for (const [idx, ackMode] of ["null", "preResume"].entries()) {
    resetPageState();
    nowMs = 1120000 + idx * 5000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));

    // Arm -> causal Active -> edit FL j1 to +20 deg -> Holding -> click Arm (resume) -> past resume edge.
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq() });
    assert.equal(window.dog1.state.armConfirmedAck, true);

    el("j1").value = "20";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], true);
    assert.ok(window.dog1.state.sentJoints[1] > 0.34);

    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: lastSentSeq() });
    el("arm").click();
    assert.equal(window.dog1.arm.state, "resuming");
    for (let i = 0; i < 4; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    const resumeSeq = window.dog1.state.armStartSeq;
    assert.ok(resumeSeq !== null && window.dog1.state.armConfirm?.pendingMode === "holding");

    // Teensy browns out / reboots -> Frame 1 Idle(ack: null) or Idle(ack: resumeSeq - 1):
    nowMs += 20;
    const brownoutAck = ackMode === "null" ? null : resumeSeq - 1;
    sendTelemetry(ws, "idle", { joints: allZero, ack: brownoutAck });
    assert.equal(window.dog1.state.legEdited[0], false,
      `OPUS-R28-1 (${ackMode}): armed legEdited[0] leaked into Idle after brownout`);
    assert.ok(Math.abs(window.dog1.state.sentJoints[1]) < 0.001,
      `OPUS-R28-1 (${ackMode}): stale armed target survived in sentJoints[1]=${window.dog1.state.sentJoints[1]}`);
    assert.equal(el("j1-value").textContent, "0.0°");

    // Causal Frame 2 Idle(ack >= resumeSeq) resolves cleanly with honest notice and re-enables #arm.
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: resumeSeq });
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.armNotice, "Arm not confirmed: robot still Idle");
    assert.equal(el("arm").disabled, false);
    assert.equal(window.dog1.state.legEdited[0], false);

    // Fresh Arm MUST send the live telemetry pose (0 rad), NOT stale +20 deg!
    sentControl.length = 0;
    el("arm").click();
    tickCommands(3);
    const firstEnable = sentControl.find((c) => c.enable === true);
    assert.ok(firstEnable, "fresh Arm did not emit enable:true");
    assert.ok(Math.abs(firstEnable.joints[1]) < 0.001,
      `OPUS-R28-1 (${ackMode}): next Arm commanded stale pre-brownout j1=${firstEnable.joints[1]}`);
  }

  // (2) NEON-R28-3 (Probe M2b): brownout Idle(ack:null) -> Idle(sync_ack) during awaitingSync clears edits!
  {
    resetPageState();
    nowMs = 1135000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq() });
    el("j1").value = "20";
    el("j1").dispatchEvent(new Event("input"));
    sendTelemetry(ws, "holding", { joints: allZero, ack: lastSentSeq() });

    el("arm").click();
    for (let i = 0; i < 4; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    // Expire armConfirm -> awaitingSync(pendingMode: "holding").
    nowMs += LIMITS.arm_confirm_ms + 50;
    tickCommands(1);
    assert.equal(window.dog1.state.awaitingSync?.pendingMode, "holding");
    const syncSeq = window.dog1.state.awaitingSync.syncSeq;

    // Teensy reboots -> Idle(ack:null), then causal Idle(sync_ack: syncSeq).
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null });
    assert.equal(window.dog1.state.legEdited[0], false, "NEON-R28-3 M2b: legEdited[0] leaked during awaitingSync");
    assert.ok(Math.abs(window.dog1.state.sentJoints[1]) < 0.001);
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: syncSeq });
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(window.dog1.state.armNotice, "Arm not confirmed: robot still Idle");
    assert.equal(window.dog1.state.legEdited[0], false);
    assert.ok(Math.abs(window.dog1.state.sentJoints[1]) < 0.001);
  }

  // (3) Pre-Arm stale Active(N1) -> Idle(disarmSeq) during Idle -> Arm #2 MUST preserve disarmed pre-arm edits!
  {
    resetPageState();
    nowMs = 1140000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    tickCommands(3);
    const arm1Seq = lastSentSeq();
    el("disarm").click();
    const disarmSeq = lastSentSeq();
    sendTelemetry(ws, "idle", { joints: allZero, ack: disarmSeq });

    // Legitimate disarmed pre-arm slider edit in Idle (+15 deg).
    el("j1").value = "15";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], true);

    el("arm").click();
    tickCommands(3);
    const arm2Seq = lastSentSeq();
    sendTelemetry(ws, "active", { joints: allZero, ack: arm1Seq });
    sendTelemetry(ws, "idle", { joints: allZero, ack: disarmSeq });
    assert.equal(window.dog1.arm.state, "on", "stale Idle must not disarm Arm #2");
    assert.equal(window.dog1.state.armConfirm?.cmdSeq, arm2Seq);
    assert.equal(window.dog1.state.legEdited[0], true, "stale Active->Idle must not wipe disarmed pre-arm edit");
    assert.ok(window.dog1.state.sentJoints[1] > 0.25);
  }

  // (4) CARBON-R28-3 (Probe 3): pressing Disarm while arm.state === "on" and view is still lagging Idle
  //     MUST immediately clear armed slider edits AND still preserve post-Disarm edits (CARBON-R15-1)!
  {
    resetPageState();
    nowMs = 1145000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    tickCommands(3);
    assert.equal(window.dog1.arm.state, "on");
    assert.equal(window.dog1.state.telemetry.mode, "idle");

    el("j1").value = "20";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], true);

    el("disarm").click();
    const disarmSeq = lastSentSeq();
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(window.dog1.state.legEdited[0], false, "CARBON-R28-3: disarmNow during lagging Idle skipped resetArmedJointEdits");
    assert.equal(el("j1").value, "0.0");
    assert.ok(Math.abs(window.dog1.state.sentJoints[1]) < 0.001);

    // Lagging Active followed by causal post-Disarm Idle with joints=[0..0] keeps sliders synced to telemetry.
    sendTelemetry(ws, "active", { joints: allZero, ack: disarmSeq - 1 });
    sendTelemetry(ws, "idle", { joints: allZero, ack: disarmSeq });
    assert.equal(window.dog1.state.legEdited[0], false);
    assert.equal(el("j1").value, "0.0");
    assert.ok(Math.abs(window.dog1.state.sentJoints[1]) < 0.001);

    // Repeat Disarm while localDisarmPending === true still preserves intentional post-Disarm edit (CARBON-R15-1).
    el("arm").click();
    tickCommands(3);
    el("j1").value = "20";
    el("j1").dispatchEvent(new Event("input"));
    el("disarm").click();
    assert.equal(window.dog1.state.legEdited[0], false);
    el("j1").value = "12";
    el("j1").dispatchEvent(new Event("input"));
    el("disarm").click();  // repeat press while wasPending === true
    assert.equal(window.dog1.state.legEdited[0], true, "CARBON-R15-1: repeat Disarm clobbered post-Disarm edit");
    assert.ok(window.dog1.state.sentJoints[1] > 0.2);
  }
});

test("R29 (OPUS-R28-2): #drive-readout honestly flags unconfirmed Disarm while robot is Active/Holding and Holding while arm.state === 'on'", () => {
  // (1) Probe B4 analogue: uplink stall + Disarm while robot stays Active then Holding -> honest suffix!
  {
    nowMs = 1150000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    el("arm").click();
    tickCommands(3);
    const armSeq = lastSentSeq();
    sendTelemetry(ws, "active", { ack: armSeq });

    el("disarm").click();
    const disarmSeq = lastSentSeq();
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.match(el("drive-readout").textContent, /^disarmed.* — Disarm not confirmed: robot still Active$/);

    // Robot times out to Holding while uplink is dead: notice updates to Holding!
    nowMs += 350;
    sendTelemetry(ws, "holding", { ack: armSeq });
    assert.match(el("drive-readout").textContent, /^disarmed.* — Disarm not confirmed: robot still Holding$/);

    // Causal post-Disarm Idle clears the warning immediately.
    nowMs += 50;
    sendTelemetry(ws, "idle", { ack: disarmSeq });
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.match(el("drive-readout").textContent, /^disarmed/);
    assert.doesNotMatch(el("drive-readout").textContent, /Disarm not confirmed/);
  }

  // (2) Probe B3 analogue: robot drops into Holding while arm.state === "on" with no armConfirm -> honest suffix!
  {
    nowMs = 1160000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    el("arm").click();
    tickCommands(3);
    const armSeq = lastSentSeq();
    sendTelemetry(ws, "active", { ack: armSeq });
    assert.equal(window.dog1.arm.state, "on");
    assert.equal(window.dog1.state.armConfirm, null);
    assert.doesNotMatch(el("drive-readout").textContent, /robot Holding/);

    nowMs += 400;
    sendTelemetry(ws, "holding", { ack: armSeq });
    assert.equal(window.dog1.arm.state, "on");
    assert.match(el("drive-readout").textContent, /^on.* — robot Holding: press Arm to resume$/);

    // Clicking Arm to resume clears the Holding hint once Active confirms.
    el("arm").click();
    for (let i = 0; i < 4; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    sendTelemetry(ws, "active", { ack: lastSentSeq() });
    assert.doesNotMatch(el("drive-readout").textContent, /robot Holding/);
  }
});

test("R30 (NEON-R29-3 / OPUS-R29-3): #drive-readout warns honestly on disconnect, viewer demotion, and stale telemetry", () => {
  // (1) NEON-R29-3 PROBE 3A: WebSocket drop while Active or Holding IMMEDIATELY surfaces powered link-lost warning!
  for (const [idx, armedMode] of ["active", "holding"].entries()) {
    nowMs = 1200000 + idx * 10000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    el("arm").click();
    tickCommands(3);
    const armSeq = lastSentSeq();
    sendTelemetry(ws, "active", { ack: armSeq });
    if (armedMode === "holding") {
      nowMs += 50;
      sendTelemetry(ws, "holding", { ack: armSeq });
    }
    assert.equal(window.dog1.arm.state, "on");

    // Control socket drops abruptly (Wi-Fi loss): hardware may still be powered in Active/Holding!
    ws.readyState = 3;
    ws.dispatchEvent(new Event("close"));
    const expectedLabel = armedMode === "holding" ? "Holding" : "Active";
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.allowDisarmSend, false, "disconnect must clear allowDisarmSend");
    assert.match(
      el("drive-readout").textContent,
      new RegExp(`^${armedMode}.* — link lost: last robot state ${expectedLabel} \\(may still be powered\\)$`),
      `NEON-R29-3 Probe 3A (${armedMode}) immediate readout: ${el("drive-readout").textContent}`,
    );
    nowMs += 100;
    tickUi();
    assert.match(
      el("drive-readout").textContent,
      new RegExp(`^${armedMode}.* — link lost: last robot state ${expectedLabel} \\(may still be powered\\)$`),
    );
  }

  // (2) NEON-R29-3 PROBE 3B: Disarm clicked while Active, then Wi-Fi drops BEFORE Idle arrives -> MUST NOT show bare "disarmed"!
  {
    nowMs = 1220000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws, "active", { ack: lastSentSeq() });
    el("disarm").click();
    assert.match(el("drive-readout").textContent, /^disarmed.* — Disarm not confirmed: robot still Active$/);

    ws.readyState = 3;
    ws.dispatchEvent(new Event("close"));
    assert.equal(window.dog1.state.allowDisarmSend, false);
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.match(
      el("drive-readout").textContent,
      /^active.* — link lost: last robot state Active \(may still be powered\)$/,
      `NEON-R29-3 Probe 3B readout: ${el("drive-readout").textContent}`,
    );

    // Clicking Disarm again while disconnected must keep allowDisarmSend=false and keep link-lost warning.
    el("disarm").click();
    assert.equal(window.dog1.state.allowDisarmSend, false);
    assert.match(
      el("drive-readout").textContent,
      /^active.* — link lost: last robot state Active \(may still be powered\)$/,
    );
  }

  // (3) NEON-R29-3 PROBE 3C: Demoted to viewer while telemetry is still Active/Holding -> immediate viewer warning!
  {
    nowMs = 1230000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws, "active", { ack: lastSentSeq() });

    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, source: "sim" }),
    }));
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.allowDisarmSend, false, "demotion must clear allowDisarmSend");
    assert.match(
      el("drive-readout").textContent,
      /^active.* — viewer only: robot Active$/,
      `NEON-R29-3 Probe 3C immediate readout: ${el("drive-readout").textContent}`,
    );

    // If telemetry goes stale while watching an Active robot, notice reflects telemetry loss.
    nowMs += 1000;
    tickUi();
    assert.match(
      el("drive-readout").textContent,
      /^active.* — viewer only: telemetry lost \(last robot state Active\)$/,
    );

    // Once new driver's stop reaches Idle, readout cleanly becomes disarmed.
    nowMs += 50;
    sendTelemetry(ws, "idle", { ack: null });
    assert.match(el("drive-readout").textContent, /^disarmed/);
    assert.doesNotMatch(el("drive-readout").textContent, /viewer only|link lost/);
  }

  // (4) OPUS-R29-3 PROBE B1 & B2: stale telemetry gates BOTH readout notice branches (never tell operator to press disabled Arm!).
  {
    // Probe B1: 5 s without telemetry after Disarm -> "Disarm not confirmed: telemetry lost"
    nowMs = 1240000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    el("arm").click();
    tickCommands(3);
    const armSeq = lastSentSeq();
    sendTelemetry(ws, "active", { ack: armSeq });
    el("disarm").click();
    assert.match(el("drive-readout").textContent, /Disarm not confirmed: robot still Active$/);

    nowMs += 5000;
    tickUi();
    assert.match(
      el("drive-readout").textContent,
      /^disarmed.* — Disarm not confirmed: telemetry lost$/,
      `OPUS-R29-3 Probe B1 stale disarm readout: ${el("drive-readout").textContent}`,
    );
    assert.doesNotMatch(el("drive-readout").textContent, /robot still Active/);

    // Probe B2: 3 s without telemetry in Holding while arm.state === "on" -> "robot state unknown: telemetry lost"
    nowMs = 1250000;
    const ws2 = connectAsDriver();
    sendTelemetry(ws2, "idle");
    el("arm").click();
    tickCommands(3);
    const armSeq2 = lastSentSeq();
    sendTelemetry(ws2, "active", { ack: armSeq2 });
    nowMs += 100;
    sendTelemetry(ws2, "holding", { ack: armSeq2 });
    assert.equal(el("arm").disabled, false);
    assert.match(el("drive-readout").textContent, /^on.* — robot Holding: press Arm to resume$/);

    nowMs += 3000;
    tickUi();
    assert.equal(el("arm").disabled, true);
    assert.match(
      el("drive-readout").textContent,
      /^on.* — robot state unknown: telemetry lost$/,
      `OPUS-R29-3 Probe B2 stale holding readout: ${el("drive-readout").textContent}`,
    );
    assert.doesNotMatch(el("drive-readout").textContent, /press Arm/);
  }
});

test("R30 (NEON-R29-4 / CARBON-R29-2): demoted viewer pressing Disarm within grace never wedges localDisarmPending, readout, or slider reset", () => {
  const allZero = new Array(12).fill(0);

  // (1) Without server hello re-send: Idle telemetry clears non-driver localDisarmPending, readout never
  //     falsely shows "Disarm not confirmed", and Joint mode never falsely treats Active as disarmed.
  {
    nowMs = 1260000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq() });

    // Demoted by Client 2 takeover while telemetry still reports Active.
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.link.driver, false);

    // Demoted viewer presses Disarm within DEMOTED_GRACE_S while telemetry still Active.
    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmSeq, null);
    assert.doesNotMatch(
      el("drive-readout").textContent,
      /Disarm not confirmed/,
      `CARBON-R29-2: viewer readout falsely claimed Disarm not confirmed: ${el("drive-readout").textContent}`,
    );
    assert.match(el("drive-readout").textContent, /^active.* — viewer only: robot Active$/);

    // Pre-hello Idle telemetry MUST NOT clear viewer localDisarmPending (NEON-R31-4), so a real
    // takeover never loses its sequenced follow-up; server hello(driver:false, demoted:true) clears demoted stops!
    nowMs += 40;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null });
    assert.equal(window.dog1.state.localDisarmPending, true, "NEON-R31-4: pre-hello Idle must NOT clear viewer localDisarmPending");
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.localDisarmPending, false, "NEON-R29-4: hello(driver:false, demoted:true) must clear viewer localDisarmPending");
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null });
    assert.equal(window.dog1.state.lastConfirmedMode, "idle");

    // Client 2 re-arms to Active: passive viewer sees clean viewer readout and armed Joint mode!
    nowMs += 40;
    sendTelemetry(ws, "active", { joints: allZero, ack: null });
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(window.dog1.state.lastConfirmedMode, "active");
    assert.match(el("drive-readout").textContent, /^active.* — viewer only: robot Active$/);
  }

  // (2) With server hello(driver:false) re-send AND CARBON-R29-2 slider reset on subsequent real takeover:
  {
    nowMs = 1270000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq() });

    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, source: "sim" }),
    }));
    el("disarm").click();
    // Server echoes hello(driver:false, demoted:true) on demoted rejection -> clears localDisarmPending immediately!
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.localDisarmPending, false);

    // Even if viewer had localDisarmPending set (pre-hello), editing j1 and then pressing Disarm to
    // take over MUST NOT skip resetArmedJointEdits(true) via stale wasPending!
    el("disarm").click();  // viewer stop while still Active (no hello yet -> localDisarmPending=true, driver=false)
    el("j1").value = "20";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], true);
    el("disarm").click();  // real takeover Disarm press
    assert.equal(window.dog1.state.legEdited[0], false, "CARBON-R29-2: takeover Disarm skipped resetArmedJointEdits");
    assert.equal(el("j1").value, "0.0");
  }
});

test("R30 (CARBON-R29-3): brownout Idle(ack:null) during unconfirmed Holding->Active resume immediately disarms and resets sliders without breaking Idle->Arm pre-arm edits", () => {
  const allZero = new Array(12).fill(0);

  // (1) CARBON-R29-3: brownout Idle(ack:null) during unconfirmed Holding->Active resume disarms IMMEDIATELY on Frame #1!
  {
    nowMs = 1280000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq() });
    el("j1").value = "20";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], true);

    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: lastSentSeq() });
    el("arm").click();
    for (let i = 0; i < 4; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    assert.equal(window.dog1.arm.state, "on");
    assert.equal(window.dog1.state.armConfirm?.pendingMode, "holding");

    // Frame #1: Teensy brownout/reboot Idle(ack: null)!
    sentControl.length = 0;
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null });
    assert.equal(window.dog1.arm.state, "off", "CARBON-R29-3: brownout Idle(ack:null) kept arm.state === 'on'");
    assert.equal(window.dog1.state.armConfirm, null);
    assert.equal(window.dog1.state.allowDisarmSend, true);
    assert.equal(window.dog1.state.legEdited[0], false);
    assert.equal(el("j1").value, "0.0");
    assert.match(el("drive-readout").textContent, /^disarmed.* — Arm not confirmed: robot still Idle$/);

    // Must NEVER keep streaming enable:true after brownout Idle!
    nowMs += 50;
    tickCommands(2);
    assert.ok(sentControl.every((c) => c.enable === false), `streamed enable:true after brownout: ${JSON.stringify(sentControl)}`);
  }

  // (2) CARBON-R29-3 (preResume): slider edited after Idle(ack: resumeSeq-1) while arm.state==='on' is reset on causal Idle(ack: resumeSeq)!
  {
    nowMs = 1290000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq() });
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: lastSentSeq() });
    el("arm").click();
    for (let i = 0; i < 4; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    const resumeSeq = window.dog1.state.armStartSeq;

    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: resumeSeq - 1 });
    assert.equal(window.dog1.arm.state, "on");
    el("j1").value = "20";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], true);

    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: resumeSeq });
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.legEdited[0], false, "CARBON-R29-3: slider edit during failed resume leaked into Idle");
    assert.equal(el("j1").value, "0.0");
  }

  // (3) Guard: failed Arm from disarmed Idle MUST still preserve intentional disarmed pre-arm edits (D32)!
  {
    nowMs = 1300000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("j1").value = "15";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], true);

    el("arm").click();
    tickCommands(3);
    const armSeq = lastSentSeq();
    sendTelemetry(ws, "idle", { joints: allZero, ack: armSeq });
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.armNotice, "Arm not confirmed: robot still Idle");
    assert.equal(window.dog1.state.legEdited[0], true, "failed Arm from Idle must preserve disarmed pre-arm edit");
    assert.ok(window.dog1.state.sentJoints[1] > 0.25);
  }
});

test("R31 (CARBON-R30-1): unconfirmed enable:true from Idle preserves Disarm, disconnect, and viewer-demotion power warnings", () => {
  // (1) S1a & S1b: Arm -> tick 3 sends enable:true -> Disarm before first Active telemetry arrives.
  //     Readout MUST show Disarm-not-confirmed while Idle lags (S1a) and telemetry-lost on stall (S1b),
  //     and clear cleanly once causal post-Disarm Idle(ack >= disarmSeq) arrives.
  {
    nowMs = 1310000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { ack: null });
    el("arm").click();
    for (const dt of [50, 50, 50]) {
      nowMs += dt;
      tickCommands(1);
    }
    assert.equal(sentControl[2]?.enable, true);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);

    nowMs += 20;
    el("disarm").click();
    const disarmSeq = lastSentSeq();
    assert.equal(sentControl.at(-1)?.enable, false);
    assert.equal(el("arm").disabled, true);

    // S1a: fresh lagging Idle with ack < disarmSeq (or ack: null) explains #arm lockout!
    nowMs += 30;
    sendTelemetry(ws, "idle", { ack: disarmSeq - 2 });
    assert.equal(el("arm").disabled, true);
    assert.match(
      el("drive-readout").textContent,
      /^disarmed.* — Disarm not confirmed: waiting for robot state$/,
      `CARBON-R30-1 S1a readout: ${el("drive-readout").textContent}`,
    );

    // S1b: telemetry goes stale while Disarm is unconfirmed -> Disarm not confirmed: telemetry lost!
    nowMs += 1000;
    tickUi();
    assert.equal(el("arm").disabled, true);
    assert.match(
      el("drive-readout").textContent,
      /^disarmed.* — Disarm not confirmed: telemetry lost$/,
      `CARBON-R30-1 S1b readout: ${el("drive-readout").textContent}`,
    );

    // Causal post-Disarm Idle clears localDisarmPending and unconfirmedPowerRisk cleanly.
    nowMs += 50;
    sendTelemetry(ws, "idle", { ack: disarmSeq });
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(el("arm").disabled, false);
    assert.doesNotMatch(el("drive-readout").textContent, /Disarm not confirmed|link lost|viewer only/);
  }

  // (2) S2: WebSocket closes after enable:true left from Idle while armConfirm is still awaiting Active.
  {
    nowMs = 1320000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { ack: null });
    el("arm").click();
    for (const dt of [50, 50, 50]) {
      nowMs += dt;
      tickCommands(1);
    }
    assert.equal(sentControl[2]?.enable, true);
    nowMs += 100;
    ws.readyState = 3;
    ws.dispatchEvent(new Event("close"));
    assert.match(
      el("drive-readout").textContent,
      /^disarmed.* — link lost: Arm was not confirmed \(robot may be powered\)$/,
      `CARBON-R30-1 S2 readout: ${el("drive-readout").textContent}`,
    );
    // Disarm click while disconnected must NOT wipe the power warning.
    el("disarm").click();
    assert.match(
      el("drive-readout").textContent,
      /^disarmed.* — link lost: Arm was not confirmed \(robot may be powered\)$/,
    );
  }

  // (3) S3: Telemetry lost during armConfirm ("Arm not confirmed: telemetry lost"), then dead socket closes.
  {
    resetPageState();
    nowMs = 1330000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { ack: null });
    el("arm").click();
    for (const dt of [50, 50, 50]) {
      nowMs += dt;
      tickCommands(1);
    }
    nowMs += 600;
    tickUi();
    assert.match(el("drive-readout").textContent, /Arm not confirmed: telemetry lost$/);
    ws.readyState = 3;
    ws.dispatchEvent(new Event("close"));
    assert.match(
      el("drive-readout").textContent,
      /^disarmed.* — link lost: Arm was not confirmed \(robot may be powered\)$/,
      `CARBON-R30-1 S3 readout after close: ${el("drive-readout").textContent}`,
    );
  }

  // (4) S4: Viewer demotion right after enable:true left from Idle (before first Active returns).
  {
    resetPageState();
    nowMs = 1340000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { ack: null });
    el("arm").click();
    for (const dt of [50, 50, 50]) {
      nowMs += dt;
      tickCommands(1);
    }
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, source: "sim" }),
    }));
    assert.match(
      el("drive-readout").textContent,
      /^disarmed.* — viewer only: prior Arm unconfirmed \(waiting for robot state\)$/,
      `CARBON-R30-1 S4 fresh readout: ${el("drive-readout").textContent}`,
    );
    // Pre-Arm Idle draining < 100 ms after demotion MUST NOT wipe the warning prematurely.
    nowMs += 30;
    sendTelemetry(ws, "idle", { ack: null });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    assert.match(
      el("drive-readout").textContent,
      /^disarmed.* — viewer only: prior Arm unconfirmed \(waiting for robot state\)$/,
    );
    // Telemetry going stale after demotion MUST report viewer-only telemetry loss with prior Arm unconfirmed!
    nowMs += 700;
    tickUi();
    assert.match(
      el("drive-readout").textContent,
      /^disarmed.* — viewer only: telemetry lost \(prior Arm unconfirmed\)$/,
      `CARBON-R30-1 S4 stale readout: ${el("drive-readout").textContent}`,
    );
    // Buffered post-stall pre-takeover Idle(ack: null) MUST NOT clear unconfirmedPowerRisk (NEON-R31-3)!
    nowMs += 50;
    sendTelemetry(ws, "idle", { ack: null });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
      "NEON-R31-3: post-stall Idle(ack:null) cleared demoted viewer unconfirmedPowerRisk");
    assert.match(
      el("drive-readout").textContent,
      /^disarmed.* — viewer only: prior Arm unconfirmed \(waiting for robot state\)$/,
    );
    // Causal post-takeover Idle(ack: 1) clears unconfirmedPowerRisk cleanly!
    nowMs += 20;
    sendTelemetry(ws, "idle", { ack: 1 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.match(el("drive-readout").textContent, /^disarmed/);
    assert.doesNotMatch(el("drive-readout").textContent, /viewer only|unconfirmed|link lost/);
  }

  // (5) Control: disconnecting when enable:true NEVER left onto the wire shows plain "disarmed" (no false alarm).
  {
    nowMs = 1350000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { ack: null });
    el("arm").click();
    nowMs += 50;
    tickCommands(1);  // prelude enable:false only!
    assert.equal(sentControl.at(-1)?.enable, false);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    ws.readyState = 3;
    ws.dispatchEvent(new Event("close"));
    assert.match(el("drive-readout").textContent, /^disarmed/);
    assert.doesNotMatch(el("drive-readout").textContent, /link lost|may be powered/);
  }
});

test("R31 (NEON-R30-1): /video open/error/close events during viewer Disarm takeover never wipe localDisarmPending or suppress sequenced follow-up", () => {
  for (const [idx, armedMode] of ["active", "holding"].entries()) {
    nowMs = 1360000 + idx * 10000;
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").dispatchEvent(new Event("click"));
    const cws = latestControlWS();
    const vws = latestVideoWS();
    cws.readyState = FakeWS.OPEN;
    cws.dispatchEvent(new Event("open"));
    cws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, source: "sim" }),
    }));
    sendTelemetry(cws, armedMode);

    // Viewer clicks Disarm to stop and take over.
    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(window.dog1.state.localDisarmSeq, null);
    assert.equal(window.dog1.state.allowDisarmSend, true);
    assert.equal(sentControl.length, 1);
    assert.equal(sentControl[0].enable, false);

    // Independent /video lifecycle events (open, error, close) arrive BEFORE hello(driver: true)!
    vws.readyState = FakeWS.OPEN;
    vws.dispatchEvent(new Event("open"));
    vws.dispatchEvent(new Event("error"));
    vws.readyState = 3;
    vws.dispatchEvent(new Event("close"));

    assert.equal(window.dog1.state.localDisarmPending, true, `NEON-R30-1 (${armedMode}): /video events wiped localDisarmPending`);
    assert.equal(window.dog1.state.allowDisarmSend, true, `NEON-R30-1 (${armedMode}): /video events wiped allowDisarmSend`);

    // Server promotes viewer to driver -> MUST send sequenced Disarm follow-up and lock #arm until causal Idle!
    cws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, source: "sim" }),
    }));
    assert.equal(sentControl.length, 2, `NEON-R30-1 (${armedMode}): sequenced Disarm follow-up was suppressed`);
    assert.equal(sentControl[1].enable, false);
    assert.ok(Number.isSafeInteger(sentControl[1].seq) && sentControl[1].seq > 0);
    assert.equal(window.dog1.state.localDisarmSeq, sentControl[1].seq);
    assert.equal(el("arm").disabled, true, `NEON-R30-1 (${armedMode}): #arm unlocked before causal Idle`);
    const expectedLabel = armedMode === "holding" ? "Holding" : "Active";
    assert.match(
      el("drive-readout").textContent,
      new RegExp(`^disarmed.* — Disarm not confirmed: robot still ${expectedLabel}$`),
      `NEON-R30-1 (${armedMode}) readout: ${el("drive-readout").textContent}`,
    );

    // Causal post-Disarm Idle unlocks #arm and clears readout warning cleanly.
    nowMs += 40;
    sendTelemetry(cws, "idle", { ack: sentControl[1].seq });
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(el("arm").disabled, false);
    assert.doesNotMatch(el("drive-readout").textContent, /Disarm not confirmed/);
  }
});

test("R31 (NEON-R30-3): telemetry-lost overrides stale 'Arm not confirmed' notices and live powered telemetry clears contradictory Idle/Holding notices", () => {
  // (1) Failed Holding -> Active resume ("Arm not confirmed: robot still Holding"), then telemetry stops >= 500 ms.
  {
    nowMs = 1380000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { ack: null });
    el("arm").click();
    for (let i = 0; i < 4; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    const resumeSeq = window.dog1.state.armConfirm.cmdSeq;
    nowMs += 20;
    sendTelemetry(ws, "holding", { ack: resumeSeq });
    assert.equal(window.dog1.arm.state, "off");
    assert.match(el("drive-readout").textContent, /^holding.* — Arm not confirmed: robot still Holding$/);

    // Telemetry stalls for 5 s -> MUST surface "robot state unknown: telemetry lost" instead of stale Holding notice!
    nowMs += 5000;
    tickUi();
    assert.equal(el("arm").disabled, true);
    assert.match(
      el("drive-readout").textContent,
      /^holding.* — robot state unknown: telemetry lost$/,
      `NEON-R30-3 stale Holding readout: ${el("drive-readout").textContent}`,
    );
    assert.doesNotMatch(el("drive-readout").textContent, /robot still Holding/);

    // Fresh Active arriving while arm.state === "off" clears contradictory "robot still Holding" notice!
    nowMs += 50;
    sendTelemetry(ws, "active", { ack: resumeSeq });
    assert.equal(window.dog1.state.armNotice, "");
    assert.match(el("drive-readout").textContent, /^active/);
    assert.doesNotMatch(el("drive-readout").textContent, /robot still Holding|telemetry lost/);
  }

  // (2) Failed Idle -> Arm ("Arm not confirmed: robot still Idle"), then stale telemetry & live Active arrival.
  {
    resetPageState();
    nowMs = 1390000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { ack: null });
    el("arm").click();
    for (let i = 0; i < 3; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    const armSeq = lastSentSeq();
    nowMs += 20;
    sendTelemetry(ws, "idle", { ack: armSeq });
    assert.equal(window.dog1.arm.state, "off");
    assert.match(el("drive-readout").textContent, /^disarmed.* — Arm not confirmed: robot still Idle$/);

    // Stale telemetry overrides "robot still Idle" with telemetry-lost honesty.
    nowMs += 5000;
    tickUi();
    assert.match(
      el("drive-readout").textContent,
      /^disarmed.* — robot state unknown: telemetry lost$/,
      `NEON-R30-3 stale Idle readout: ${el("drive-readout").textContent}`,
    );

    // Live Active telemetry arriving while arm.state === "off" clears contradictory "robot still Idle"!
    nowMs += 50;
    sendTelemetry(ws, "active", { ack: armSeq });
    assert.equal(window.dog1.state.armNotice, "", "NEON-R30-3: stale 'robot still Idle' stuck after Active arrived");
    assert.match(el("drive-readout").textContent, /^active/);
    assert.doesNotMatch(el("drive-readout").textContent, /robot still Idle/);
  }
});

test("R32 (NEON-R31-2): disarmNow() before first telemetry (state.telemetry === null) latches localDisarmPending, retries enable:false, and locks #arm", () => {
  // (1) Driver clicks Disarm after hello(driver:true) while telemetry is still null.
  {
    nowMs = 1400000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");  // clear any prior-test power risk first
    const ws2 = connectAsDriver();
    assert.equal(window.dog1.state.telemetry, null);

    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true, "NEON-R31-2: driver Disarm before telemetry must latch localDisarmPending");
    assert.equal(window.dog1.state.localDisarmSeq, 1);
    assert.equal(sentControl.length, 1);
    assert.equal(sentControl[0].enable, false);
    assert.equal(el("arm").disabled, true);
    assert.match(
      el("drive-readout").textContent,
      /^disarmed.* — Disarm not confirmed: waiting for robot state$/,
      `NEON-R31-2 pre-telemetry readout: ${el("drive-readout").textContent}`,
    );

    // Active telemetry arrives: MUST keep sending 50 ms enable:false retries and keep #arm disabled!
    nowMs += 40;
    sendTelemetry(ws2, "active", { ack: null });
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(el("arm").disabled, true);
    assert.match(el("drive-readout").textContent, /^disarmed.* — Disarm not confirmed: robot still Active$/);
    nowMs += 50;
    tickCommands(2);
    assert.equal(sentControl.length, 3, "NEON-R31-2: 50 ms enable:false retries were blocked by backgroundDisarmBlocked()");
    assert.ok(sentControl.every((c) => c.enable === false));

    // Holding telemetry arrives: still retrying & locked.
    nowMs += 40;
    sendTelemetry(ws2, "holding", { ack: null });
    assert.equal(el("arm").disabled, true);
    assert.match(el("drive-readout").textContent, /^disarmed.* — Disarm not confirmed: robot still Holding$/);

    // Causal post-Disarm Idle(ack >= 1) clears localDisarmPending and unlocks #arm!
    nowMs += 40;
    sendTelemetry(ws2, "idle", { ack: 1 });
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(el("arm").disabled, false);
    assert.doesNotMatch(el("drive-readout").textContent, /Disarm not confirmed/);
  }

  // (2) Viewer clicks Disarm after hello(driver:false) while telemetry is still null -> takeover sends sequenced Disarm!
  {
    nowMs = 1410000;
    sentControl.length = 0;
    el("connect").dispatchEvent(new Event("click"));
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.telemetry, null);

    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(window.dog1.state.localDisarmSeq, null);
    assert.equal(sentControl.length, 1);

    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, source: "sim" }),
    }));
    assert.equal(sentControl.length, 2, "NEON-R31-2: viewer Disarm before telemetry skipped sequenced follow-up");
    assert.equal(window.dog1.state.localDisarmSeq, sentControl[1].seq);
    nowMs += 30;
    sendTelemetry(ws, "holding", { ack: null });
    assert.equal(el("arm").disabled, true);
    nowMs += 50;
    tickCommands(1);
    assert.equal(sentControl.length, 3);
    assert.equal(sentControl[2].enable, false);
    nowMs += 30;
    sendTelemetry(ws, "idle", { ack: sentControl[1].seq });
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(el("arm").disabled, false);
  }
});

test("R32 (CARBON-R31-3): resuming Ticks 1-2 latch armStartSeq, gate pre-command Idle frames (P1a & P1b), and pass cmdSeq on stale abort", () => {
  // (1) P1a: fresh reconnect sees Holding(ack: null) (sawDriverAck === false) -> click Arm -> Tick 1 sends
  //     enable:true (seq=1) -> lagging pre-command Idle(ack: null) MUST NOT disarm, wipe power risk, or send enable:false!
  {
    nowMs = 1420000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { ack: null });
    assert.equal(window.dog1.state.sawDriverAck, false);
    el("arm").click();
    assert.equal(window.dog1.arm.state, "resuming");
    nowMs += 50;
    tickCommands(1);  // Tick 1: enable:true, resume:false, seq=1
    assert.equal(sentControl.at(-1)?.enable, true);
    assert.equal(sentControl.at(-1)?.resume, false);
    assert.equal(window.dog1.state.armStartSeq, sentControl.at(-1).seq);

    nowMs += 10;
    sendTelemetry(ws, "idle", { ack: null });  // lagging pre-command Idle(ack:null)!
    assert.equal(window.dog1.arm.state, "resuming", "CARBON-R31-3 P1a: lagging Idle(ack:null) disarmed resuming");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true, "CARBON-R31-3 P1a: wiped unconfirmedPowerRisk");

    nowMs += 50;
    tickCommands(1);  // Tick 2 MUST still send enable:true (NEVER uncommanded enable:false limp drop!)
    assert.equal(sentControl.at(-1)?.enable, true, "CARBON-R31-3 P1a: emitted uncommanded enable:false");

    ws.readyState = 3;
    ws.dispatchEvent(new Event("close"));
    assert.match(
      el("drive-readout").textContent,
      /^disarmed.* — link lost: Arm was not confirmed \(robot may be powered\)$/,
      `CARBON-R31-3 P1a readout after close: ${el("drive-readout").textContent}`,
    );
  }

  // (2) P1b: single client in Idle(ack: 5) clicks Arm -> lagging Active(ack: 4) triggers adoptHolding() ->
  //     Tick 1 sends enable:true (seq=6) -> lagging pre-command Idle(ack: 5 < 6) MUST NOT disarm or wipe power risk!
  {
    resetPageState();
    nowMs = 1430000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { ack: 5 });
    for (let i = 0; i < 5; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    sendTelemetry(ws, "idle", { ack: 5 });
    nowMs += 10;
    el("arm").click();
    nowMs += 10;
    sendTelemetry(ws, "active", { ack: 4 });  // adoptHolding() -> resuming
    assert.equal(window.dog1.arm.state, "resuming");
    nowMs += 50;
    tickCommands(1);  // Tick 1: seq=6, enable:true
    assert.equal(sentControl.at(-1)?.seq, 6);
    assert.equal(sentControl.at(-1)?.enable, true);
    assert.equal(window.dog1.state.armStartSeq, 6);

    nowMs += 10;
    sendTelemetry(ws, "idle", { ack: 5 });  // pre-command Idle(ack=5 < 6)!
    assert.equal(window.dog1.arm.state, "resuming", "CARBON-R31-3 P1b: lagging Idle(ack=5) disarmed resuming");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true, "CARBON-R31-3 P1b: wiped unconfirmedPowerRisk");

    nowMs += 50;
    tickCommands(1);  // Tick 2 MUST send enable:true (seq=7), NEVER enable:false!
    assert.equal(sentControl.at(-1)?.enable, true, "CARBON-R31-3 P1b: emitted uncommanded enable:false");

    ws.readyState = 3;
    ws.dispatchEvent(new Event("close"));
    assert.match(
      el("drive-readout").textContent,
      /^disarmed.* — link lost: Arm was not confirmed \(robot may be powered\)$/,
      `CARBON-R31-3 P1b readout after close: ${el("drive-readout").textContent}`,
    );
  }

  // (3) P1c: telemetry goes stale during resuming Ticks 1-2 -> expireUnconfirmedArm passes cmdSeq=unconfirmedPowerSeq!
  {
    resetPageState();
    nowMs = 1440000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    sendTelemetry(ws, "holding", { ack: null });
    el("arm").click();
    nowMs += 50;
    tickCommands(1);  // Tick 1: seq=1, enable:true
    const tick1Seq = sentControl.at(-1).seq;
    nowMs += 600;
    tickUi();  // telemetry stale during resuming Tick 1 (before armConfirm!)
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.awaitingSync?.cmdSeq, tick1Seq,
      "CARBON-R31-3: stale resuming Tick 1-2 abort must pass unconfirmedPowerSeq as awaitingSync.cmdSeq");
  }

  // (4) P1d: armIfNeutral() from arm.state === "on" + Holding resets stale armStartSeq/armConfirmedAck before Tick 1!
  {
    resetPageState();
    nowMs = 1450000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    el("arm").click();
    tickCommands(3);
    const oldArmSeq = lastSentSeq();
    sendTelemetry(ws, "active", { ack: oldArmSeq });
    nowMs += 20;
    sendTelemetry(ws, "holding", { ack: oldArmSeq });
    assert.equal(window.dog1.state.armStartSeq, oldArmSeq);
    assert.equal(window.dog1.state.armConfirmedAck, true);

    el("arm").click();  // Holding resume while arm.state === "on"!
    assert.equal(window.dog1.state.armStartSeq, null, "CARBON-R31-3: armIfNeutral must reset stale armStartSeq");
    assert.equal(window.dog1.state.armConfirmedAck, false);
    nowMs += 50;
    tickCommands(1);  // Tick 1 of resuming
    const tick1Seq = sentControl.at(-1).seq;
    assert.equal(window.dog1.state.armStartSeq, tick1Seq);
    // Lagging Idle carrying oldArmSeq (< tick1Seq) MUST NOT disarm resuming!
    nowMs += 10;
    sendTelemetry(ws, "idle", { ack: oldArmSeq });
    assert.equal(window.dog1.arm.state, "resuming");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
  }
});

test("R32 (NEON-R31-3 & NEON-R31-4): strict causal viewerIdleSafe (no 100 ms timer) and pre-takeover Idle preserving viewer localDisarmPending", () => {
  // (1) NEON-R31-3: lagging Idle(ack:null) at +110 ms, +550 ms, and burst after 600 ms stall NEVER clear unconfirmedPowerRisk!
  {
    nowMs = 1460000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { ack: null });
    el("arm").click();
    for (const dt of [50, 50, 50]) {
      nowMs += dt;
      tickCommands(1);
    }
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);

    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, source: "sim" }),
    }));
    // Probe N1: +110 ms lagging Idle(ack: null)
    nowMs += 110;
    sendTelemetry(ws, "idle", { ack: null });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true, "NEON-R31-3 Probe N1: 110 ms Idle(ack:null) cleared power risk");
    assert.match(el("drive-readout").textContent, /viewer only: prior Arm unconfirmed \(waiting for robot state\)$/);

    // Probe N9: 600 ms stall + burst of 3 buffered Idle(ack: null) frames
    nowMs += 600;
    tickUi();
    assert.match(el("drive-readout").textContent, /viewer only: telemetry lost \(prior Arm unconfirmed\)$/);
    for (let i = 0; i < 3; i += 1) {
      nowMs += 1;
      sendTelemetry(ws, "idle", { ack: null });
      assert.equal(window.dog1.state.unconfirmedPowerRisk, true, `NEON-R31-3 Probe N9: buffered Idle #${i + 1} cleared power risk`);
    }

    // Causal post-takeover sync_ack (or ack) clears unconfirmedPowerRisk cleanly!
    nowMs += 20;
    sendTelemetry(ws, "idle", { ack: null, sync_ack: 1 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.doesNotMatch(el("drive-readout").textContent, /viewer only|unconfirmed/);
  }

  // (2) NEON-R31-4: pre-takeover Idle arriving between viewer Disarm click and hello(driver:true) MUST NOT
  //     clear localDisarmPending or suppress the sequenced Disarm follow-up!
  {
    nowMs = 1470000;
    sentControl.length = 0;
    el("connect").dispatchEvent(new Event("click"));
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, source: "sim" }),
    }));
    sendTelemetry(ws, "active", { ack: null });

    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(sentControl.length, 1);

    // Pre-takeover Idle frames (both ack: null AND the previous driver's non-null ack/sync_ack
    // broadcast by server.py:667) arrive BEFORE hello(driver: true) (NEON-R31-4, OPUS-R32-2)!
    for (const preAck of [{ ack: null }, { ack: 7 }, { ack: 7, sync_ack: 3 }]) {
      nowMs += 10;
      sendTelemetry(ws, "idle", preAck);
      assert.equal(window.dog1.state.localDisarmPending, true,
        `NEON-R31-4 / OPUS-R32-2: pre-takeover Idle(${JSON.stringify(preAck)}) cleared viewer localDisarmPending`);
      assert.equal(window.dog1.state.localDisarmSeq, null);
      assert.equal(el("arm").disabled, true);
    }

    // Server promotes viewer to driver -> MUST send sequenced Disarm follow-up and keep #arm locked!
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, source: "sim" }),
    }));
    assert.equal(sentControl.length, 2, "NEON-R31-4: sequenced Disarm follow-up was suppressed");
    const disarmSeq = sentControl[1].seq;
    assert.ok(Number.isSafeInteger(disarmSeq) && disarmSeq > 0);
    assert.equal(window.dog1.state.localDisarmSeq, disarmSeq);
    assert.equal(el("arm").disabled, true, "NEON-R31-4: #arm unlocked before causal post-takeover Idle");

    // Causal post-takeover Idle(ack >= disarmSeq) unlocks #arm cleanly!
    nowMs += 20;
    sendTelemetry(ws, "idle", { ack: disarmSeq });
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(el("arm").disabled, false);
  }
});

test("R32 (OPUS-R31-1): clicking Connect after link loss preserves power-risk warnings until fresh Idle/Fault telemetry arrives", () => {
  // (1) Confirmed Active -> WS close -> Connect (CONNECTING) -> socket error/close -> Connect again -> open+hello -> Idle clears!
  {
    nowMs = 1480000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws, "active", { ack: lastSentSeq() });
    ws.readyState = 3;
    ws.dispatchEvent(new Event("close"));
    assert.match(el("drive-readout").textContent, /^active.* — link lost: last robot state Active \(may still be powered\)$/);

    // User clicks Connect while Pi is unreachable (socket still CONNECTING, no open event yet!)
    el("connect").click();
    const ws2 = latestControlWS();
    assert.equal(window.dog1.state.telemetry, null);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    assert.match(
      el("drive-readout").textContent,
      /^disarmed — reconnecting: last robot state Active \(may still be powered\)$/,
      `OPUS-R31-1 CONNECTING readout: ${el("drive-readout").textContent}`,
    );

    // Reconnect attempt fails (error + close) -> warning MUST persist!
    ws2.readyState = 3;
    ws2.dispatchEvent(new Event("error"));
    ws2.dispatchEvent(new Event("close"));
    assert.match(el("drive-readout").textContent, /^disarmed — reconnecting: last robot state Active \(may still be powered\)$/);

    // Second Connect click + open + hello(driver:true) before first telemetry -> warning STILL persists!
    el("connect").click();
    const ws3 = latestControlWS();
    ws3.readyState = FakeWS.OPEN;
    ws3.dispatchEvent(new Event("open"));
    ws3.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, source: "sim" }),
    }));
    assert.match(el("drive-readout").textContent, /^disarmed — reconnecting: last robot state Active \(may still be powered\)$/);

    // First fresh Idle on new link clears priorLinkPowerRisk and unconfirmedPowerRisk cleanly!
    nowMs += 20;
    sendTelemetry(ws3, "idle", { ack: null });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(window.dog1.state.priorLinkPowerRisk, null);
    assert.equal(el("drive-readout").textContent, "disarmed");
  }

  // (2) Confirmed Holding -> WS close -> Connect -> open+hello -> fresh Holding shows "holding" (no stale "reconnecting").
  {
    nowMs = 1490000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    el("arm").click();
    tickCommands(3);
    const armSeq = lastSentSeq();
    sendTelemetry(ws, "active", { ack: armSeq });
    nowMs += 20;
    sendTelemetry(ws, "holding", { ack: armSeq });
    ws.readyState = 3;
    ws.dispatchEvent(new Event("close"));

    const ws2 = connectAsDriver();
    assert.match(el("drive-readout").textContent, /^disarmed — reconnecting: last robot state Holding \(may still be powered\)$/);
    nowMs += 20;
    sendTelemetry(ws2, "holding", { ack: null });
    assert.equal(el("drive-readout").textContent, "holding");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
  }

  // (3) Unconfirmed enable:true from Idle -> WS close -> Connect -> error/close -> reconnect + Fault clears!
  {
    nowMs = 1500000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    el("arm").click();
    tickCommands(3);
    ws.readyState = 3;
    ws.dispatchEvent(new Event("close"));
    assert.match(el("drive-readout").textContent, /link lost: Arm was not confirmed \(robot may be powered\)$/);

    el("connect").click();
    const ws2 = latestControlWS();
    assert.match(el("drive-readout").textContent, /^disarmed — reconnecting: prior Arm unconfirmed \(robot may be powered\)$/);
    ws2.readyState = 3;
    ws2.dispatchEvent(new Event("error"));
    ws2.dispatchEvent(new Event("close"));
    assert.match(el("drive-readout").textContent, /^disarmed — reconnecting: prior Arm unconfirmed \(robot may be powered\)$/);

    const ws3 = connectAsDriver();
    sendTelemetry(ws3, "fault");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(window.dog1.state.priorLinkPowerRisk, null);
    assert.equal(el("drive-readout").textContent, "disarmed");

    // Clean disarmed disconnect + Connect shows plain "disarmed" with NO false power warning.
    ws3.readyState = 3;
    ws3.dispatchEvent(new Event("close"));
    el("connect").click();
    assert.equal(el("drive-readout").textContent, "disarmed");
  }
});

test("R32 (OPUS-R31-3): revert-killing guards for Active/Holding latch (a2), causal driver Idle clear (a9 + leftArmed), and unconfirmedPowerRisk Disarm latch (a5)", () => {
  // (1) Kills Mutant a2 (telemetry Active/Holding power-risk latch): fresh client observing Holding/Active without sending enable:true
  //     latches unconfirmedPowerRisk === true; also unexpected Active after failed Arm re-latches it!
  {
    nowMs = 1510000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    // Freshly observe Holding without ever sending enable:true!
    sendTelemetry(ws, "holding", { ack: null });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true, "OPUS-R31-3 (a2): Holding telemetry did not latch unconfirmedPowerRisk");
    sendTelemetry(ws, "idle", { ack: null });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    // Freshly observe Active without ever sending enable:true!
    sendTelemetry(ws, "active", { ack: null });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true, "OPUS-R31-3 (a2): Active telemetry did not latch unconfirmedPowerRisk");
    sendTelemetry(ws, "idle", { ack: null });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
  }

  // (2) Kills Mutant a9 (Block 6 causal Idle clear) AND leftArmed clearPowerRisk guard (CARBON-R31-3):
  //     Confirmed Active(ack:3) -> Tick 4 sends enable:true (seq=4, unconfirmedPowerSeq=4) ->
  //     Idle(ack:3) #1 (hits leftArmed) AND Idle(ack:3) #2 (hits L569!) MUST keep unconfirmedPowerRisk=true
  //     and show power warning on close; Idle(ack:4) clears it cleanly!
  {
    nowMs = 1520000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    el("arm").click();
    tickCommands(3);
    const seq3 = lastSentSeq();
    sendTelemetry(ws, "active", { ack: seq3 });
    assert.equal(window.dog1.state.armConfirm, null);

    nowMs += 50;
    tickCommands(1);  // seq4 with enable:true -> unconfirmedPowerSeq === seq4!
    const seq4 = lastSentSeq();
    assert.equal(seq4, seq3 + 1);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, seq4);

    // Frame 1: Active -> Idle with ack === seq3 (< seq4): hits leftArmed AND L569!
    nowMs += 20;
    sendTelemetry(ws, "idle", { ack: seq3 });
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
      "CARBON-R31-3 / OPUS-R31-3 (a9): leftArmed cleared power risk on ack < unconfirmedPowerSeq");

    // Frame 2: Idle -> Idle with ack === seq3 (< seq4) and zero pending flags: hits ONLY L569!
    nowMs += 20;
    sendTelemetry(ws, "idle", { ack: seq3 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
      "OPUS-R31-3 (a9): L569 cleared power risk on driver Idle with ack < unconfirmedPowerSeq");

    // Closing WS right now MUST warn "robot may be powered"!
    ws.readyState = 3;
    ws.dispatchEvent(new Event("close"));
    assert.match(el("drive-readout").textContent, /link lost: Arm was not confirmed \(robot may be powered\)$/);

    // Repeat and verify causal Idle(ack: seq4) clears cleanly!
    resetPageState();
    const ws2 = connectAsDriver();
    sendTelemetry(ws2, "idle");
    el("arm").click();
    tickCommands(3);
    const s3 = lastSentSeq();
    sendTelemetry(ws2, "active", { ack: s3 });
    nowMs += 50;
    tickCommands(1);
    const s4 = lastSentSeq();
    nowMs += 20;
    sendTelemetry(ws2, "idle", { ack: s3 });
    nowMs += 20;
    sendTelemetry(ws2, "idle", { ack: s3 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    nowMs += 20;
    sendTelemetry(ws2, "idle", { ack: s4 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    ws2.readyState = 3;
    ws2.dispatchEvent(new Event("close"));
    assert.match(el("drive-readout").textContent, /^disarmed/);
    assert.doesNotMatch(el("drive-readout").textContent, /link lost|may be powered/);
  }

  // (3) Kills Mutant a5 (|| state.unconfirmedPowerRisk in disarmNow()) AND verifies
  //     CARBON-R37-2(b): Active(ack: s3) -> tick1(s4) -> Idle(ack: s3) pauses behind awaitingSync
  //     (never setting allowDisarmSend=true while s4 is unacked) and Disarm latches localDisarmPending!
  {
    // Driver path: Active(ack: s3) -> tick1(s4) -> Idle(ack: s3) arms pauseForCausalSync(cmdSeq: s4).
    nowMs = 1530000;
    sentControl.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle");
    el("arm").click();
    tickCommands(3);
    const s3 = lastSentSeq();
    sendTelemetry(ws, "active", { ack: s3 });
    nowMs += 50;
    tickCommands(1);
    const s4 = lastSentSeq();
    sentControl.length = 0;
    nowMs += 20;
    sendTelemetry(ws, "idle", { ack: s3 });
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.telemetry.mode, "idle");
    assert.equal(window.dog1.state.armConfirm, null);
    assert.equal(window.dog1.state.awaitingSync?.cmdSeq, s4);
    assert.equal(window.dog1.state.armUnconfirmed, true);
    assert.equal(window.dog1.state.allowDisarmSend, false);
    assert.equal(window.dog1.state.armStartSeq, null);
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    assert.equal(el("arm").disabled, true);
    nowMs += 50;
    tickCommands(2);
    assert.equal(sentControl.length, 0, "CARBON-R37-2: emitted enable:false while s4 remained unacked");

    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(el("arm").disabled, true);
    assert.match(el("drive-readout").textContent, /^disarmed.* — Disarm not confirmed: waiting for robot state$/);
    const dSeq = window.dog1.state.localDisarmSeq;
    sendTelemetry(ws, "idle", { ack: dSeq });
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(el("arm").disabled, false);

    // Demoted viewer path: telemetry.mode==="idle", all other latches false, ONLY unconfirmedPowerRisk===true!
    // In joint mode, disarmNow() MUST reset FL slider via needsSliderReset (killing Mutant a5!).
    nowMs = 1540000;
    const ws2 = connectAsDriver();
    sendTelemetry(ws2, "idle");
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    tickCommands(3);
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, source: "sim" }),
    }));
    el("j1").value = "12";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.telemetry.mode, "idle");
    assert.equal(window.dog1.state.armConfirm, null);
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(window.dog1.state.armUnconfirmed, false);
    assert.equal(window.dog1.state.armStartSeq, null);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    sentControl.length = 0;
    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true,
      "OPUS-R31-3 (a5): demoted viewer disarmNow() skipped localDisarmPending under unconfirmedPowerRisk");
    assert.equal(window.dog1.state.legEdited[0], false,
      "OPUS-R31-3 (a5): disarmNow() skipped resetArmedJointEdits when only unconfirmedPowerRisk was true");
    assert.equal(el("j1").value, "0.0");
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, source: "sim" }),
    }));
    assert.equal(sentControl.length, 2);
    assert.equal(el("arm").disabled, true);
    sendTelemetry(ws2, "idle", { ack: sentControl[1].seq });
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(el("arm").disabled, false);
  }
});

test("R33 (NEON-R32-1): reconnecting after unconfirmed Arm from Idle arms causal sync barrier on driver hello and latches demotedUnconfirmed on viewer hello", () => {
  // (1a) Driver reconnect -> sync probe armed -> lagging pre-Arm Idle(ack:null) keeps warning,
  //      #arm locked, and 0 enable:false -> causal Idle(sync_ack >= 1) clears cleanly.
  {
    nowMs = 1550000;
    const ws1 = connectAsDriver();
    sendTelemetry(ws1, "idle", { ack: null });
    el("arm").click();
    tickCommands(3);  // enable:true leaves on ws1 before Active returns
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);

    nowMs += 20;
    const ws2 = connectAsDriver();
    assert.equal(sentSync.length, 1, "NEON-R32-1: driver reconnect after unconfirmed Arm did not emit causal sync probe");
    assert.equal(sentSync[0].seq, 1);
    assert.equal(window.dog1.state.awaitingSync?.syncSeq, 1);
    assert.equal(window.dog1.state.allowDisarmSend, false);
    assert.equal(el("arm").disabled, true);
    assert.match(
      el("drive-readout").textContent,
      /^disarmed — reconnecting: prior Arm unconfirmed \(robot may be powered\)$/,
    );
    // Periodic UI tick before first telemetry arrives must keep the reconnect notice and not claim telemetry lost.
    nowMs += 100;
    tickUi();
    assert.match(
      el("drive-readout").textContent,
      /^disarmed — reconnecting: prior Arm unconfirmed \(robot may be powered\)$/,
    );

    // Lagging pre-Arm Idle(ack: null, sync_ack: null) MUST NOT clear power risk, unlock #arm, or emit enable:false!
    nowMs += 20;
    sendTelemetry(ws2, "idle", { ack: null, sync_ack: null });
    assert.notEqual(window.dog1.state.priorLinkPowerRisk, null, "NEON-R32-1: lagging Idle cleared priorLinkPowerRisk");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true, "NEON-R32-1: lagging Idle cleared unconfirmedPowerRisk");
    assert.equal(window.dog1.state.allowDisarmSend, false, "NEON-R32-1: lagging Idle enabled allowDisarmSend");
    assert.equal(el("arm").disabled, true, "NEON-R32-1: lagging Idle unlocked #arm");
    assert.notEqual(window.dog1.state.awaitingSync, null);
    assert.match(el("drive-readout").textContent, /^disarmed — Arm not confirmed: waiting for robot state$/);

    nowMs += 50;
    tickCommands(3);
    assert.equal(sentControl.length, 0, "NEON-R32-1: emitted uncommanded enable:false after lagging pre-Arm Idle");

    // Sync probe retries every 250 ms while paused without emitting enable:false.
    nowMs += 260;
    tickCommands(1);
    assert.ok(sentSync.length >= 2, "NEON-R32-1: awaitingSync did not retry sync probe");
    assert.equal(sentControl.length, 0);

    // Causal Idle(sync_ack >= 1) resolves barrier cleanly.
    nowMs += 20;
    sendTelemetry(ws2, "idle", { ack: null, sync_ack: 1 });
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(window.dog1.state.priorLinkPowerRisk, null);
    assert.equal(window.dog1.state.allowDisarmSend, true);
    assert.equal(el("arm").disabled, false);
    assert.match(el("drive-readout").textContent, /^disarmed — Arm not confirmed: robot still Idle$/);
  }

  // (1b) Driver reconnect -> lagging Idle(ack:null) -> robot actually armed (causal Active(sync_ack:1) arrives) ->
  //      enters late-confirm pause with 0 enable:false limp drops and unlocks #arm to resume!
  {
    resetPageState();
    nowMs = 1560000;
    const ws1 = connectAsDriver();
    sendTelemetry(ws1, "idle", { ack: null });
    el("arm").click();
    tickCommands(3);

    nowMs += 20;
    const ws2 = connectAsDriver();
    assert.equal(sentSync.length, 1);
    nowMs += 20;
    sendTelemetry(ws2, "idle", { ack: null, sync_ack: null });
    nowMs += 50;
    tickCommands(2);
    assert.equal(sentControl.length, 0);

    nowMs += 20;
    sendTelemetry(ws2, "active", { ack: null, sync_ack: 1 });
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(window.dog1.state.armUnconfirmed, true);
    assert.equal(window.dog1.state.allowDisarmSend, false);
    assert.equal(el("arm").disabled, false);
    assert.match(
      el("drive-readout").textContent,
      /^active — Arm confirmed late \(link stall\): commands paused; press Arm to resume or Disarm$/,
    );
    nowMs += 50;
    tickCommands(3);
    assert.equal(sentControl.length, 0, "NEON-R32-1: emitted enable:false after late Active arrival");
  }

  // (1c) Viewer reconnect (hello driver:false) -> demotedUnconfirmed latched -> first lagging
  //      Idle(ack:null) AND same-epoch pre-Arm ack / stale sync_ack (NEON-R33-1 / OPUS-R33-1)
  //      preserve power risk -> post-epoch causal ack or sync_ack clears cleanly!
  {
    resetPageState();
    nowMs = 1570000;
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws1, "idle", { ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);  // seq 1 (false), seq 2 (false), seq 3 (true)
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, 1);

    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, true,
      "NEON-R32-1: viewer reconnect after unconfirmed Arm must latch demotedUnconfirmed");
    assert.equal(window.dog1.state.priorLinkPowerRisk?.label, null);
    assert.equal(window.dog1.state.priorLinkPowerRisk?.driverEpoch, 1);

    // First telemetry on new link (prevMode === undefined!) is lagging Idle(ack:null, sync_ack:null).
    nowMs += 20;
    sendTelemetry(ws2, "idle", { ack: null, sync_ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
      "NEON-R32-1: viewerIdleSafe treated prevMode===undefined Idle(ack:null) as safe");
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    assert.notEqual(window.dog1.state.priorLinkPowerRisk, null);
    assert.match(el("drive-readout").textContent, /^disarmed — viewer only: prior Arm unconfirmed \(waiting for robot state\)$/);

    // Same-epoch pre-Arm ack (ack: 1, ack: 2) AND stale sync_ack while ws1 is still Bridge.driver
    // MUST NOT clear power risk (NEON-R33-1 / OPUS-R33-1)!
    for (const staleFrame of [
      { ack: 1, sync_ack: null, driver_epoch: 1 },
      { ack: 2, sync_ack: null, driver_epoch: 1 },
      { ack: null, sync_ack: 1, driver_epoch: 1 },
      { ack: 1, sync_ack: null },  // omitted frame driver_epoch inherits hello's same epoch 1
    ]) {
      nowMs += 20;
      sendTelemetry(ws2, "idle", staleFrame);
      assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
        `NEON-R33-1 / OPUS-R33-1: same-epoch Idle(${JSON.stringify(staleFrame)}) cleared power risk`);
      assert.equal(window.dog1.state.demotedUnconfirmed, true);
      assert.notEqual(window.dog1.state.priorLinkPowerRisk, null);
      assert.match(el("drive-readout").textContent, /^disarmed — viewer only: prior Arm unconfirmed \(waiting for robot state\)$/);
    }

    // Once driver_epoch advances (e.g. another client took over and reset acks), lagging Idle(ack:null)
    // still waits, and post-epoch causal Idle(ack:1, driver_epoch:2) clears cleanly!
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: false, source: "sim" }),
    }));
    nowMs += 20;
    sendTelemetry(ws2, "idle", { ack: null, sync_ack: null, driver_epoch: 2 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    nowMs += 20;
    sendTelemetry(ws2, "idle", { ack: 1, sync_ack: null, driver_epoch: 2 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(window.dog1.state.demotedUnconfirmed, false);
    assert.equal(window.dog1.state.priorLinkPowerRisk, null);
    assert.equal(el("drive-readout").textContent, "disarmed");
  }

  // (1d) NEON-R37-1: Viewer reconnect -> lagging Idle(ack:null) -> buffered pre-Arm [Active(ack:null),
  //      Idle(ack:null)] MUST NOT clear power risk (Bridge stamps driver_epoch on Pi UART receipt, so
  //      unacked prevMode -> Idle never proves Teensy is Idle); only post-epoch causal ack/sync_ack or Fault clears!
  {
    resetPageState();
    nowMs = 1580000;
    const ws1 = connectAsDriver();
    sendTelemetry(ws1, "idle", { ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);

    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, source: "sim" }),
    }));
    nowMs += 20;
    sendTelemetry(ws2, "idle", { ack: null, sync_ack: null, driver_epoch: 2 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    // Same-epoch Idle(ack:1, driver_epoch:1) MUST fail closed.
    nowMs += 20;
    sendTelemetry(ws2, "idle", { ack: 1, sync_ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
      "OPUS-R33-1: viewer reconnect without epoch advance must not clear on Idle(ack:1)");

    // Buffered pre-Arm [Active(ack:null), Idle(ack:null)] at epoch 2 MUST stay warned!
    nowMs += 20;
    sendTelemetry(ws2, "active", { ack: null, sync_ack: null, driver_epoch: 2 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    assert.match(el("drive-readout").textContent, /^active — viewer only: robot Active$/);

    nowMs += 20;
    sendTelemetry(ws2, "idle", { ack: null, sync_ack: null, driver_epoch: 2 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
      "NEON-R37-1: unacked Active->Idle(ack:null) must not bypass viewerIdleSafe");
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    assert.match(el("drive-readout").textContent, /viewer only: prior Arm unconfirmed/);

    // Post-epoch causal Idle(ack:1, driver_epoch:2) clears cleanly!
    nowMs += 20;
    sendTelemetry(ws2, "idle", { ack: 1, sync_ack: null, driver_epoch: 2 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(window.dog1.state.demotedUnconfirmed, false);
    assert.equal(el("drive-readout").textContent, "disarmed");
  }

  // (1e) NEON-R33-1 Probe 1B: single-tab Connect race while ws1 is still Bridge.driver ->
  //      ws2 rejects ws1's pre-Arm Idle(ack:2) and stale sync_ack -> ws1 closes (has_driver:false, epoch 2) ->
  //      follow-up Connect (ws3, driver:true, epoch 3) STILL arms pauseForCausalSync and emits 0 enable:false!
  {
    resetPageState();
    nowMs = 1585000;
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws1, "idle", { ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    assert.equal(sentControl.at(-1)?.enable, true);

    // Connect #1: ws2 joins while ws1 is still Bridge.driver (same epoch 1).
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    nowMs += 20;
    sendTelemetry(ws2, "idle", { ack: 2, sync_ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    assert.notEqual(window.dog1.state.priorLinkPowerRisk, null);
    nowMs += 20;
    sendTelemetry(ws2, "idle", { ack: null, sync_ack: 1, driver_epoch: 1 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    assert.notEqual(window.dog1.state.priorLinkPowerRisk, null);

    // ws1 disconnects -> epoch advances to 2, has_driver: false, acks reset to null -> risk stays!
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: false, driver_epoch: 2, demoted: false, source: "sim" }),
    }));
    nowMs += 20;
    sendTelemetry(ws2, "idle", { ack: null, sync_ack: null, driver_epoch: 2 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    assert.notEqual(window.dog1.state.priorLinkPowerRisk, null);

    // Follow-up Connect #2 -> ws3 becomes driver (epoch 3): MUST arm pauseForCausalSync!
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws3 = latestControlWS();
    ws3.readyState = FakeWS.OPEN;
    ws3.dispatchEvent(new Event("open"));
    ws3.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 3, demoted: false, source: "sim" }),
    }));
    assert.equal(sentSync.length, 1, "NEON-R33-1: follow-up Connect skipped pauseForCausalSync");
    assert.notEqual(window.dog1.state.awaitingSync, null);
    assert.equal(window.dog1.state.allowDisarmSend, false);
    assert.equal(el("arm").disabled, true);

    // Lagging Idle(ack:null) + command ticks MUST emit 0 enable:false limp drops!
    nowMs += 20;
    sendTelemetry(ws3, "idle", { ack: null, sync_ack: null, driver_epoch: 3 });
    nowMs += 50;
    tickCommands(3);
    assert.equal(sentControl.length, 0, "NEON-R33-1: follow-up Connect emitted uncommanded enable:false limp drop");
    assert.equal(el("arm").disabled, true);

    // Causal Idle(sync_ack: 1, driver_epoch: 3) resolves cleanly.
    nowMs += 20;
    sendTelemetry(ws3, "idle", { ack: null, sync_ack: 1, driver_epoch: 3 });
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(window.dog1.state.priorLinkPowerRisk, null);
    assert.equal(el("arm").disabled, false);
  }
});

test("R33 (NEON-R32-2): viewer Disarm on lagging Idle latches localDisarmPending, sends sequenced follow-up on takeover, retries through Active, preserves pre-arm edits, and clears on demoted hello(driver:false)", () => {
  const allZero = new Array(12).fill(0);

  // (1) Viewer observing lagging Idle(ack: 7) clicks Disarm while active driver concurrently arms!
  {
    nowMs = 1590000;
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, source: "sim" }),
    }));
    sendTelemetry(ws, "idle", { ack: 7, joints: allZero });

    // Pre-arm joint slider edit while viewer observes Idle must survive viewer Idle Disarm takeover.
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("j1").value = "10";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], true);

    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true,
      "NEON-R32-2: viewer Disarm on lagging Idle did not latch localDisarmPending");
    assert.equal(window.dog1.state.localDisarmSeq, null);
    assert.equal(sentControl.length, 1);
    assert.equal(sentControl[0].enable, false);
    assert.equal(sentControl[0].seq, undefined);
    assert.equal(window.dog1.state.legEdited[0], true,
      "NEON-R32-2: viewer Idle Disarm unnecessarily wiped disarmed pre-arm slider edit");

    // Pre-takeover lagging Idle(ack: 7) before hello(driver: true) MUST NOT clear localDisarmPending.
    nowMs += 10;
    sendTelemetry(ws, "idle", { ack: 7, joints: allZero });
    assert.equal(window.dog1.state.localDisarmPending, true);

    // Server accepts takeover -> MUST immediately emit sequenced Disarm follow-up and keep #arm locked!
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, source: "sim" }),
    }));
    assert.equal(sentControl.length, 2, "NEON-R32-2: sequenced Disarm follow-up was skipped on hello(driver:true)");
    assert.equal(sentControl[1].enable, false);
    const disarmSeq = sentControl[1].seq;
    assert.ok(Number.isSafeInteger(disarmSeq) && disarmSeq > 0);
    assert.equal(window.dog1.state.localDisarmSeq, disarmSeq);
    assert.equal(el("arm").disabled, true, "NEON-R32-2: #arm unlocked before causal Idle confirmation");

    // First driver's concurrent Arm arrives as Active(ack: null) -> MUST retry enable:false and warn!
    nowMs += 20;
    sendTelemetry(ws, "active", { ack: null, joints: allZero });
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(el("arm").disabled, true);
    assert.match(
      el("drive-readout").textContent,
      /^disarmed.* — Disarm not confirmed: robot still Active$/,
      `NEON-R32-2 Active readout: ${el("drive-readout").textContent}`,
    );

    nowMs += 50;
    tickCommands(1);
    assert.equal(sentControl.length, 3, "NEON-R32-2: backgroundDisarmBlocked() suppressed enable:false retry on Active");
    assert.equal(sentControl[2].enable, false);

    // Causal post-Disarm Idle(ack >= disarmSeq) confirms stop and unlocks #arm cleanly!
    nowMs += 20;
    sendTelemetry(ws, "idle", { ack: disarmSeq, joints: allZero });
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(window.dog1.state.localDisarmSeq, null);
    assert.equal(el("arm").disabled, false);
    assert.doesNotMatch(el("drive-readout").textContent, /Disarm not confirmed/);
  }

  // (2) Demoted-grace viewer clicking Disarm on Idle is deterministically cleared by hello(driver:false, demoted:true).
  {
    resetPageState();
    nowMs = 1600000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { ack: null });
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, demoted: true, source: "sim" }),
    }));
    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true);
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.localDisarmPending, false,
      "NEON-R32-2: demoted hello(driver:false, demoted:true) did not clear viewer localDisarmPending");
    assert.equal(window.dog1.state.localDisarmSeq, null);
  }

  // (3) NEON-R33-2 / CARBON-R33-1: viewer Disarm on lagging Fault (and pre-takeover Fault during Active
  //     takeover) latches localDisarmPending, preserves pre-arm edits, ignores pre-takeover Fault frames,
  //     emits sequenced follow-up on hello(driver:true), retries through Active, and clears only on causal ack!
  {
    // (3a) Viewer on lagging Fault racing active driver Clear fault + Arm (Fault -> Idle -> Active):
    resetPageState();
    nowMs = 1610000;
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws, "fault", { ack: null, joints: allZero });

    // Pre-arm joint edit in Fault survives viewer Fault Disarm takeover.
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("j1").value = "10";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], true);

    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true,
      "NEON-R33-2 / CARBON-R33-1: viewer Disarm on lagging Fault did not latch localDisarmPending");
    assert.equal(window.dog1.state.localDisarmSeq, null);
    assert.equal(sentControl.length, 1);
    assert.equal(window.dog1.state.legEdited[0], true,
      "CARBON-R33-1: viewer Fault Disarm unnecessarily wiped disarmed pre-arm edit");

    // Pre-takeover lagging Fault frames before hello(driver:true) MUST NOT wipe localDisarmPending!
    for (const preAck of [{ ack: null }, { ack: 7 }]) {
      nowMs += 10;
      sendTelemetry(ws, "fault", { ...preAck, joints: allZero });
      assert.equal(window.dog1.state.localDisarmPending, true,
        `CARBON-R33-1: pre-takeover Fault(${JSON.stringify(preAck)}) wiped viewer localDisarmPending`);
    }

    // Promotion to driver sends sequenced Disarm follow-up and keeps #arm locked across Idle/Active!
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, demoted: false, source: "sim" }),
    }));
    assert.equal(sentControl.length, 2, "NEON-R33-2: sequenced follow-up skipped after viewer Fault Disarm");
    const disarmSeq = sentControl[1].seq;
    assert.equal(window.dog1.state.localDisarmSeq, disarmSeq);
    assert.equal(el("arm").disabled, true);

    // Lagging Idle(ack:null) keeps #arm locked; lagging Active(ack:null) retries enable:false and warns!
    nowMs += 20;
    sendTelemetry(ws, "idle", { ack: null, joints: allZero });
    assert.equal(el("arm").disabled, true, "NEON-R33-2: lagging pre-takeover Idle unlocked #arm");
    nowMs += 20;
    sendTelemetry(ws, "active", { ack: null, joints: allZero });
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(el("arm").disabled, true);
    assert.match(el("drive-readout").textContent, /^disarmed.* — Disarm not confirmed: robot still Active$/);
    nowMs += 50;
    tickCommands(2);
    assert.equal(sentControl.length, 4, "NEON-R33-2: enable:false retries blocked on Active after Fault Disarm");
    assert.ok(sentControl.every((c) => c.enable === false));

    // Causal post-Disarm Idle(ack >= disarmSeq) confirms and unlocks #arm cleanly.
    nowMs += 20;
    sendTelemetry(ws, "idle", { ack: disarmSeq, joints: allZero });
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(el("arm").disabled, false);
    assert.doesNotMatch(el("drive-readout").textContent, /Disarm not confirmed/);

    // (3b) Viewer on real Fault -> causal Fault(ack >= disarmSeq) clears localDisarmPending cleanly!
    resetPageState();
    nowMs = 1615000;
    sentControl.length = 0;
    el("connect").click();
    const wsF = latestControlWS();
    wsF.readyState = FakeWS.OPEN;
    wsF.dispatchEvent(new Event("open"));
    wsF.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, demoted: false, source: "sim" }),
    }));
    sendTelemetry(wsF, "fault", { ack: null });
    el("disarm").click();
    wsF.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, demoted: false, source: "sim" }),
    }));
    const dSeqF = sentControl[1].seq;
    assert.equal(window.dog1.state.localDisarmPending, true);
    // Un-acked Fault does not clear prematurely; causal Fault(ack: dSeqF) clears immediately.
    // NEON-R39-1: #clear-fault stays disabled while localDisarmPending is active so no premature
    // clear_fault: true is emitted before Disarm is causally confirmed.
    nowMs += 20;
    sendTelemetry(wsF, "fault", { ack: null });
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(el("clear-fault").disabled, true);
    nowMs += 20;
    sendTelemetry(wsF, "fault", { ack: dSeqF });
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(window.dog1.state.localDisarmSeq, null);
    assert.equal(el("clear-fault").disabled, false);
    assert.doesNotMatch(el("drive-readout").textContent, /Disarm not confirmed/);

    // (3c) CARBON-R33-1 PROBE 1B: viewer clicks Disarm on Active, then buffered pre-takeover Fault drains
    //      before hello(driver:true) while Driver A already cleared Fault and re-armed -> MUST NOT wipe latch!
    resetPageState();
    nowMs = 1618000;
    sentControl.length = 0;
    el("connect").click();
    const wsB = latestControlWS();
    wsB.readyState = FakeWS.OPEN;
    wsB.dispatchEvent(new Event("open"));
    wsB.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, demoted: false, source: "sim" }),
    }));
    sendTelemetry(wsB, "active", { ack: null });
    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true);
    nowMs += 10;
    sendTelemetry(wsB, "fault", { ack: 9 });
    assert.equal(window.dog1.state.localDisarmPending, true,
      "CARBON-R33-1 Probe 1B: buffered pre-takeover Fault wiped localDisarmPending");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
      "CARBON-R33-1 Probe 1B: buffered pre-takeover Fault wiped unconfirmedPowerRisk");
    wsB.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, demoted: false, source: "sim" }),
    }));
    assert.equal(sentControl.length, 2, "CARBON-R33-1 Probe 1B: sequenced Disarm follow-up was skipped");
    const dSeqB = sentControl[1].seq;
    nowMs += 20;
    sendTelemetry(wsB, "active", { ack: null });
    assert.equal(el("arm").disabled, true);
    assert.match(el("drive-readout").textContent, /^disarmed.* — Disarm not confirmed: robot still Active$/);
    nowMs += 50;
    tickCommands(1);
    assert.equal(sentControl.length, 3, "CARBON-R33-1 Probe 1B: enable:false retry suppressed on Active");
    nowMs += 20;
    sendTelemetry(wsB, "idle", { ack: dSeqB });
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(el("arm").disabled, false);
  }
});

test("R34 (CARBON-R33-2): unsolicited bystander hello(driver:false) preserves in-flight viewer localDisarmPending until hello(driver:true)", () => {
  // (1) Driver A disconnects (bystander hello(driver:false, has_driver:false, demoted:false)) while
  //     Viewer B's Disarm takeover is in flight on Holding/Active!
  for (const [idx, armedMode] of ["holding", "active"].entries()) {
    resetPageState();
    nowMs = 1620000 + idx * 5000;
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws, armedMode, { ack: null, driver_epoch: 1 });

    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(window.dog1.state.allowDisarmSend, true);
    assert.equal(sentControl.length, 1);

    // Unsolicited bystander hello: Driver A disconnected, then another client briefly claimed seat.
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: false, driver_epoch: 2, demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.localDisarmPending, true,
      `CARBON-R33-2 (${armedMode}): bystander disconnect hello wiped viewer localDisarmPending`);
    assert.equal(window.dog1.state.allowDisarmSend, true);
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 3, demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.localDisarmPending, true,
      `CARBON-R33-2 (${armedMode}): third-client bystander hello wiped viewer localDisarmPending`);

    // Bridge processes Viewer B's stop and promotes Viewer B -> MUST send sequenced Disarm follow-up!
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 4, demoted: false, source: "sim" }),
    }));
    assert.equal(sentControl.length, 2,
      `CARBON-R33-2 (${armedMode}): sequenced Disarm follow-up skipped after bystander hello`);
    const disarmSeq = sentControl[1].seq;
    assert.ok(Number.isSafeInteger(disarmSeq) && disarmSeq > 0);
    assert.equal(window.dog1.state.localDisarmSeq, disarmSeq);
    assert.equal(el("arm").disabled, true);

    nowMs += 20;
    sendTelemetry(ws, armedMode, { ack: null, driver_epoch: 4 });
    const expectedLabel = armedMode === "holding" ? "Holding" : "Active";
    assert.match(el("drive-readout").textContent, new RegExp(`^disarmed.* — Disarm not confirmed: robot still ${expectedLabel}$`));
    assert.equal(el("arm").disabled, true);
    nowMs += 50;
    tickCommands(1);
    assert.equal(sentControl.length, 3,
      `CARBON-R33-2 (${armedMode}): 50 ms enable:false retry suppressed after bystander hello`);
    assert.equal(sentControl[2].enable, false);

    nowMs += 20;
    sendTelemetry(ws, "idle", { ack: disarmSeq, driver_epoch: 4 });
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(el("arm").disabled, false);
    assert.doesNotMatch(el("drive-readout").textContent, /Disarm not confirmed/);
  }

  // (2) Viewer presses Disarm right after WebSocket.OPEN before initial hello(driver:false) arrives.
  {
    resetPageState();
    nowMs = 1630000;
    sentControl.length = 0;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(sentControl.length, 1);

    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.localDisarmPending, true,
      "CARBON-R33-2: initial viewer hello wiped pre-hello Disarm takeover latch");

    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 2, demoted: false, source: "sim" }),
    }));
    assert.equal(sentControl.length, 2);
    assert.equal(window.dog1.state.localDisarmSeq, sentControl[1].seq);
    sendTelemetry(ws, "idle", { ack: sentControl[1].seq, driver_epoch: 2 });
    assert.equal(window.dog1.state.localDisarmPending, false);
  }
});

test("R34 (CARBON-R33-3): Teensy brownout Idle(ack:null) preceded by suppressed pre-resume Idle(ack < armStartSeq) immediately disarms", () => {
  const allZero = new Array(12).fill(0);

  for (const [idx, phase] of ["resuming", "on"].entries()) {
    resetPageState();
    nowMs = 1640000 + idx * 10000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq() });
    el("j1").value = "20";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], true);

    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: lastSentSeq() });
    assert.equal(window.dog1.state.lastConfirmedMode, "holding");
    assert.equal(window.dog1.state.sawDriverAck, true);

    el("arm").click();
    const ticks = phase === "resuming" ? 1 : 4;
    for (let i = 0; i < ticks; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    assert.equal(window.dog1.arm.state, phase);
    const armStartSeq = window.dog1.state.armStartSeq;
    assert.ok(Number.isSafeInteger(armStartSeq) && armStartSeq > 1);

    // Frame 1: suppressed pre-resume Idle(ack: armStartSeq - 1) sets telemetry.mode = "idle"
    // while arm.state remains armed and lastConfirmedMode stays "holding".
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: armStartSeq - 1 });
    assert.equal(window.dog1.arm.state, phase);
    assert.equal(window.dog1.state.telemetry.mode, "idle");
    assert.equal(window.dog1.state.lastConfirmedMode, "holding");
    assert.equal(window.dog1.state.legEdited[0], false);

    // Frame 2: Teensy brownout/reboot Idle(ack: null) MUST immediately disarm arm.state,
    // display "Arm not confirmed: robot still Idle", and emit ONLY enable:false on subsequent ticks!
    sentControl.length = 0;
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null });
    assert.equal(window.dog1.arm.state, "off",
      `CARBON-R33-3 (${phase}): brownout Idle(ack:null) after pre-resume Idle left arm.state === '${window.dog1.arm.state}'`);
    assert.equal(window.dog1.state.armConfirm, null);
    assert.equal(window.dog1.state.allowDisarmSend, true);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(window.dog1.state.lastConfirmedMode, "idle");
    assert.match(
      el("drive-readout").textContent,
      /^disarmed.* — Arm not confirmed: robot still Idle$/,
      `CARBON-R33-3 (${phase}) readout: ${el("drive-readout").textContent}`,
    );

    nowMs += 50;
    tickCommands(2);
    assert.ok(sentControl.length === 2 && sentControl.every((c) => c.enable === false),
      `CARBON-R33-3 (${phase}): streamed enable:true after brownout: ${JSON.stringify(sentControl)}`);
  }
});

test("R35 (NEON-R34-1 / CARBON-R34-1 / OPUS-R34-1): serial-reset same-session reconnect preserves power warnings and pauseForCausalSync; telemetry epoch vs hello epoch cannot bypass viewerAckCausal", () => {
  // (a) Serial link reset + rapid reconnect with same-session pre-Arm Idle(ack: 1, driver_epoch: 1):
  //     Bridge keeps driver_epoch invariant across serial reset while ws1 stays seated, so ws2's
  //     lagging Idle(ack: 1, driver_epoch: 1) preserves power risk and ws3 still arms pauseForCausalSync.
  {
    resetPageState();
    nowMs = 1660000;
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    // Post-serial-reset telemetry resets ack to null while keeping driver_epoch == 1.
    sendTelemetry(ws1, "idle", { ack: null, driver_epoch: 1 });
    tickCommands(1);  // seq 1 pre-Arm keepalive
    nowMs += 20;
    sendTelemetry(ws1, "idle", { ack: 1, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);  // seq 2 (false), seq 3 (false), seq 4 (true)
    assert.equal(sentControl.at(-1)?.enable, true);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, 1);

    // Rapid reconnect while ws1 is still Bridge.driver (same epoch 1).
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    nowMs += 20;
    sendTelemetry(ws2, "idle", { ack: 1, sync_ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    assert.notEqual(window.dog1.state.priorLinkPowerRisk, null);
    assert.equal(window.dog1.state.priorLinkPowerRisk?.driverEpoch, 1);
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    assert.match(el("drive-readout").textContent, /^disarmed — viewer only: prior Arm unconfirmed \(waiting for robot state\)$/);

    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: false, driver_epoch: 2, demoted: false, source: "sim" }),
    }));
    nowMs += 20;
    sendTelemetry(ws2, "idle", { ack: null, sync_ack: null, driver_epoch: 2 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    assert.notEqual(window.dog1.state.priorLinkPowerRisk, null);

    // Follow-up Connect (ws3 becomes driver, epoch 3): MUST arm pauseForCausalSync and emit 0 enable:false!
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws3 = latestControlWS();
    ws3.readyState = FakeWS.OPEN;
    ws3.dispatchEvent(new Event("open"));
    ws3.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 3, demoted: false, source: "sim" }),
    }));
    assert.equal(sentSync.length, 1);
    assert.notEqual(window.dog1.state.awaitingSync, null);
    assert.equal(el("arm").disabled, true);
    nowMs += 20;
    sendTelemetry(ws3, "idle", { ack: null, sync_ack: null, driver_epoch: 3 });
    nowMs += 50;
    tickCommands(3);
    assert.equal(sentControl.length, 0);
    assert.equal(el("arm").disabled, true);
    nowMs += 20;
    sendTelemetry(ws3, "idle", { ack: null, sync_ack: 1, driver_epoch: 3 });
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(el("arm").disabled, false);
  }

  // (b) Defense-in-depth: telemetry driver_epoch > hello driver_epoch (3 > 1) MUST be latched into
  //     unconfirmedPowerEpoch / priorLinkPowerRisk.driverEpoch so same-session Idle(ack: 2, driver_epoch: 3)
  //     cannot bypass viewerAckCausal or skip pauseForCausalSync on follow-up Connect!
  {
    resetPageState();
    nowMs = 1670000;
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws1, "idle", { ack: null, driver_epoch: 3 });
    tickCommands(1);
    nowMs += 20;
    sendTelemetry(ws1, "idle", { ack: 1, driver_epoch: 3 });
    el("arm").click();
    tickCommands(3);
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, 3,
      "NEON-R34-1 / OPUS-R34-1: unconfirmedPowerEpoch lagged behind telemetry driver_epoch (3 > 1)");

    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 3, demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.priorLinkPowerRisk?.driverEpoch, 3);
    nowMs += 20;
    sendTelemetry(ws2, "idle", { ack: 2, sync_ack: null, driver_epoch: 3 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
      "NEON-R34-1 / OPUS-R34-1: telemetry epoch > hello epoch bypassed viewerAckCausal");
    assert.notEqual(window.dog1.state.priorLinkPowerRisk, null);
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    assert.match(el("drive-readout").textContent, /^disarmed — viewer only: prior Arm unconfirmed \(waiting for robot state\)$/);

    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: false, driver_epoch: 4, demoted: false, source: "sim" }),
    }));
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws3 = latestControlWS();
    ws3.readyState = FakeWS.OPEN;
    ws3.dispatchEvent(new Event("open"));
    ws3.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 5, demoted: false, source: "sim" }),
    }));
    assert.equal(sentSync.length, 1);
    assert.notEqual(window.dog1.state.awaitingSync, null);
    nowMs += 20;
    sendTelemetry(ws3, "idle", { ack: null, sync_ack: null, driver_epoch: 5 });
    nowMs += 50;
    tickCommands(3);
    assert.equal(sentControl.length, 0);
    assert.equal(el("arm").disabled, true);
  }

  // (c) Direct Opus M14 killer + post-Arm telemetry epoch bump before Connect:
  //     (c1) Frame explicitly stamped driver_epoch: 1 MUST NOT inherit hello.driver_epoch: 2 in frameEpoch;
  //     (c2) Telemetry epoch bumping 1 -> 3 after enable:true leaves while still driver MUST update epoch before Connect.
  {
    resetPageState();
    nowMs = 1680000;
    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws1, "idle", { ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, 1);

    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: false, source: "sim" }),
    }));
    nowMs += 20;
    sendTelemetry(ws2, "idle", { ack: 2, sync_ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
      "OPUS-R34-1 M14: frameEpoch ignored e.detail.driver_epoch (1) in favor of hello.driver_epoch (2)");
    assert.notEqual(window.dog1.state.priorLinkPowerRisk, null);
    nowMs += 20;
    sendTelemetry(ws2, "idle", { ack: 1, sync_ack: null, driver_epoch: 2 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(window.dog1.state.priorLinkPowerRisk, null);

    // (c2) Telemetry epoch advances 1 -> 3 AFTER Tick 3 enable:true while still driver, BEFORE Connect.
    resetPageState();
    nowMs = 1685000;
    el("connect").click();
    const wsA = latestControlWS();
    wsA.readyState = FakeWS.OPEN;
    wsA.dispatchEvent(new Event("open"));
    wsA.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(wsA, "idle", { ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, 1);
    nowMs += 20;
    sendTelemetry(wsA, "idle", { ack: 2, driver_epoch: 3 });
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, 3);

    el("connect").click();
    const wsB = latestControlWS();
    wsB.readyState = FakeWS.OPEN;
    wsB.dispatchEvent(new Event("open"));
    wsB.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 3, demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.priorLinkPowerRisk?.driverEpoch, 3);
    nowMs += 20;
    sendTelemetry(wsB, "idle", { ack: 2, sync_ack: null, driver_epoch: 3 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    assert.notEqual(window.dog1.state.priorLinkPowerRisk, null);

    // (c3) Refreshed driver hello epoch before Connect AND viewer powered telemetry epoch update:
    //      kills reverting connect() liveEpoch carry (M16) and Active/Holding epoch refresh (M21).
    resetPageState();
    nowMs = 1687000;
    el("connect").click();
    const wsH = latestControlWS();
    wsH.readyState = FakeWS.OPEN;
    wsH.dispatchEvent(new Event("open"));
    wsH.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(wsH, "idle", { ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, 1);
    wsH.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 3, demoted: false, source: "sim" }),
    }));
    el("connect").click();
    const wsH2 = latestControlWS();
    wsH2.readyState = FakeWS.OPEN;
    wsH2.dispatchEvent(new Event("open"));
    wsH2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 3, demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.priorLinkPowerRisk?.driverEpoch, 3);
    nowMs += 20;
    sendTelemetry(wsH2, "idle", { ack: 2, sync_ack: null, driver_epoch: 3 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);

    // Demoted viewer observing unacked Active(driver_epoch: 4) MUST preserve own-intent epoch (3),
    // while causal post-epoch Active(ack: 1, driver_epoch: 4) supersedes demotedUnconfirmed and
    // carries { label: "Active", driverEpoch: 4, unconfirmedArm: false } across Connect (OPUS-R36-1).
    nowMs += 20;
    sendTelemetry(wsH2, "active", { ack: null, driver_epoch: 4 });
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, null);
    assert.equal(window.dog1.state.priorLinkPowerRisk?.driverEpoch, 3);
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    nowMs += 20;
    sendTelemetry(wsH2, "active", { ack: 1, driver_epoch: 4 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    assert.equal(window.dog1.state.demotedUnconfirmed, false);
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, null);
    assert.equal(window.dog1.state.priorLinkPowerRisk, null);
    el("connect").click();
    assert.equal(window.dog1.state.priorLinkPowerRisk?.label, "Active");
    assert.equal(window.dog1.state.priorLinkPowerRisk?.driverEpoch, 4);
    assert.equal(window.dog1.state.priorLinkPowerRisk?.unconfirmedArm, false);
  }
});

test("R35 (CARBON-R34-2): leftArmed checks prevConfirmedMode so suppressed pre-Arm Idle followed by causal Idle(ack >= armStartSeq) during Holding->Active resuming Ticks 1-2 disarms immediately", () => {
  const allZero = new Array(12).fill(0);

  // (a) Driver reconnects to Holding(ack: null) (hadDriverAck === false) -> clicks Arm (Tick 1 resuming,
  //     armConfirm === null) -> suppressed Idle(ack: null) -> causal Idle(ack >= armStartSeq)!
  {
    resetPageState();
    nowMs = 1690000;
    sentControl.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { joints: allZero, ack: null });
    assert.equal(window.dog1.state.lastConfirmedMode, "holding");
    assert.equal(window.dog1.state.sawDriverAck, false);

    el("arm").click();
    nowMs += 50;
    tickCommands(1);  // Tick 1: resuming, enable:true, resume:false, armConfirm === null
    assert.equal(window.dog1.arm.state, "resuming");
    assert.equal(window.dog1.state.armConfirm, null);
    const armStartSeq = window.dog1.state.armStartSeq;
    assert.equal(armStartSeq, 1);

    // Frame 1: suppressed isPreArmFrame Idle(ack: null) sets telemetry.mode = "idle", keeps lastConfirmedMode = "holding".
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null });
    assert.equal(window.dog1.arm.state, "resuming");
    assert.equal(window.dog1.state.telemetry.mode, "idle");
    assert.equal(window.dog1.state.lastConfirmedMode, "holding");

    // Frame 2: causal Idle(ack: armStartSeq) MUST disarm immediately via prevConfirmedMode in leftArmed!
    sentControl.length = 0;
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: armStartSeq });
    assert.equal(window.dog1.arm.state, "off",
      `CARBON-R34-2 (a): causal Idle(ack:${armStartSeq}) left arm.state === '${window.dog1.arm.state}'`);
    assert.equal(el("arm").disabled, false, "CARBON-R34-2 (a): #arm stayed disabled after causal Idle");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(window.dog1.state.allowDisarmSend, true);
    assert.equal(window.dog1.state.lastConfirmedMode, "idle");
    assert.match(
      el("drive-readout").textContent,
      /^disarmed.* — Arm not confirmed: robot still Idle$/,
      `CARBON-R34-2 (a) readout: ${el("drive-readout").textContent}`,
    );

    nowMs += 50;
    tickCommands(2);
    assert.ok(sentControl.length === 2 && sentControl.every((c) => c.enable === false),
      `CARBON-R34-2 (a): streamed enable:true into confirmed Idle: ${JSON.stringify(sentControl)}`);
  }

  // (b) Holding(ack: K) (hadDriverAck === true) -> clicks Arm (Tick 1 resuming, armConfirm === null) ->
  //     suppressed Idle(ack: armStartSeq - 1) -> causal Idle(ack: armStartSeq)!
  {
    resetPageState();
    nowMs = 1700000;
    sentControl.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq() });
    el("j1").value = "15";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], true);

    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: lastSentSeq() });
    assert.equal(window.dog1.state.lastConfirmedMode, "holding");
    assert.equal(window.dog1.state.sawDriverAck, true);

    el("arm").click();
    nowMs += 50;
    tickCommands(1);  // Tick 1: resuming, enable:true, resume:false, armConfirm === null
    assert.equal(window.dog1.arm.state, "resuming");
    assert.equal(window.dog1.state.armConfirm, null);
    const armStartSeq = window.dog1.state.armStartSeq;
    assert.ok(Number.isSafeInteger(armStartSeq) && armStartSeq > 1);

    // Frame 1: suppressed pre-Arm Idle(ack: armStartSeq - 1) clears armed edits, preserves lastConfirmedMode = "holding".
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: armStartSeq - 1 });
    assert.equal(window.dog1.arm.state, "resuming");
    assert.equal(window.dog1.state.telemetry.mode, "idle");
    assert.equal(window.dog1.state.lastConfirmedMode, "holding");
    assert.equal(window.dog1.state.legEdited[0], false);

    // Frame 2: causal Idle(ack: armStartSeq) MUST disarm immediately, stop enable:true, and unlock #arm!
    sentControl.length = 0;
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: armStartSeq });
    assert.equal(window.dog1.arm.state, "off",
      `CARBON-R34-2 (b): causal Idle(ack:${armStartSeq}) left arm.state === '${window.dog1.arm.state}'`);
    assert.equal(el("arm").disabled, false, "CARBON-R34-2 (b): #arm stayed disabled after causal Idle");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(window.dog1.state.allowDisarmSend, true);
    assert.equal(window.dog1.state.lastConfirmedMode, "idle");
    assert.match(
      el("drive-readout").textContent,
      /^disarmed.* — Arm not confirmed: robot still Idle$/,
      `CARBON-R34-2 (b) readout: ${el("drive-readout").textContent}`,
    );

    nowMs += 50;
    tickCommands(2);
    assert.ok(sentControl.length === 2 && sentControl.every((c) => c.enable === false),
      `CARBON-R34-2 (b): streamed enable:true into confirmed Idle: ${JSON.stringify(sentControl)}`);
  }

  // (c) awaitingSync resolving confirmedArmed via sync_ack (ack: null) updates lastConfirmedMode so
  //     a subsequent Idle frame clears armUnconfirmed via leftArmed cleanly!
  {
    resetPageState();
    nowMs = 1710000;
    sentControl.length = 0;
    sentSync.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null });
    el("arm").click();
    tickCommands(3);
    assert.notEqual(window.dog1.state.armConfirm, null);

    // Timeout Arm confirmation into awaitingSync.
    nowMs += 600;
    tickCommands(1);
    assert.notEqual(window.dog1.state.awaitingSync, null);
    const syncSeq = window.dog1.state.awaitingSync.syncSeq;

    // syncProven Active(ack: null, sync_ack: syncSeq) resolves awaitingSync and updates lastConfirmedMode = "active".
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: null, sync_ack: syncSeq });
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(window.dog1.state.armUnconfirmed, true);
    assert.equal(window.dog1.state.lastConfirmedMode, "active");

    // Subsequent Idle(ack: null, sync_ack: syncSeq) transitions cleanly via leftArmed and clears armUnconfirmed!
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: syncSeq });
    assert.equal(window.dog1.state.armUnconfirmed, false);
    assert.equal(window.dog1.state.allowDisarmSend, true);
    assert.equal(window.dog1.state.lastConfirmedMode, "idle");
  }
});

test("R36 (CARBON-R35-1): reconnecting after unconfirmed enable:true from Holding/Active preserves causal sync barrier (requireSync) on driver hello and demotedUnconfirmed on viewer hello", () => {
  const allZero = new Array(12).fill(0);

  // (a) Driver reconnect after unacked enable:true from Holding (Tick 1 resuming) and Active (Tick 4):
  //     both [Idle(ack:null)] AND buffered [Holding/Active(ack:null), Idle(ack:null)] MUST keep
  //     awaitingSync active, emit 0 enable:false, keep #arm disabled, and preserve power warnings
  //     until causal sync_ack >= 1 (tested both direct Connect and after ws.close() first).
  for (const [idx, cfg] of [
    { startMode: "holding", closeFirst: false, burst: ["idle"], resolveMode: "active" },
    { startMode: "holding", closeFirst: false, burst: ["holding", "idle"], resolveMode: "active" },
    { startMode: "holding", closeFirst: true, burst: ["holding", "idle"], resolveMode: "idle" },
    { startMode: "active", closeFirst: false, burst: ["active", "idle"], resolveMode: "active" },
    { startMode: "active", closeFirst: true, burst: ["idle"], resolveMode: "idle" },
  ].entries()) {
    resetPageState();
    nowMs = 1720000 + idx * 10000;
    sentControl.length = 0;
    sentSync.length = 0;
    const expectedLabel = cfg.startMode === "holding" ? "Holding" : "Active";

    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 3, demoted: false, source: "sim" }),
    }));
    if (cfg.startMode === "holding") {
      sendTelemetry(ws1, "holding", { joints: allZero, ack: null, driver_epoch: 3 });
      el("arm").click();
      nowMs += 50;
      tickCommands(1);  // Tick 1 resuming: { enable: true, resume: false }
      assert.equal(sentControl.at(-1)?.enable, true);
    } else {
      sendTelemetry(ws1, "idle", { joints: allZero, ack: null, driver_epoch: 3 });
      el("arm").click();
      tickCommands(3);
      sendTelemetry(ws1, "active", { joints: allZero, ack: lastSentSeq(), driver_epoch: 3 });
      nowMs += 50;
      tickCommands(1);  // Unacked steady-state enable:true in flight
      assert.equal(sentControl.at(-1)?.enable, true);
    }

    if (cfg.closeFirst) {
      ws1.readyState = 3;
      ws1.dispatchEvent(new Event("close"));
    }

    // Reconnect as driver (also test a failed intermediate Connect attempt on idx === 0).
    sentControl.length = 0;
    sentSync.length = 0;
    if (idx === 0) {
      el("connect").click();
      const wsFail = latestControlWS();
      assert.equal(window.dog1.state.priorLinkPowerRisk?.label, expectedLabel);
      assert.equal(window.dog1.state.priorLinkPowerRisk?.unconfirmedArm, true);
      wsFail.readyState = 3;
      wsFail.dispatchEvent(new Event("error"));
      wsFail.dispatchEvent(new Event("close"));
    }
    el("connect").click();
    const ws2 = latestControlWS();
    assert.equal(window.dog1.state.priorLinkPowerRisk?.label, expectedLabel);
    assert.equal(window.dog1.state.priorLinkPowerRisk?.unconfirmedArm, true);
    assert.equal(window.dog1.state.priorLinkPowerRisk?.driverEpoch, 3);
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 4, demoted: false, source: "sim" }),
    }));

    assert.equal(sentSync.length, 1, `CARBON-R35-1 (${idx}): driver reconnect did not emit sync probe`);
    assert.equal(window.dog1.state.awaitingSync?.syncSeq, 1);
    assert.equal(window.dog1.state.awaitingSync?.requireSync, true);
    assert.equal(window.dog1.state.allowDisarmSend, false);
    assert.equal(el("arm").disabled, true);
    assert.equal(
      el("drive-readout").textContent,
      `disarmed — reconnecting: last robot state ${expectedLabel} (may still be powered)`,
    );

    // Buffered pre-stop Holding/Active and/or lagging pre-Arm Idle frames MUST NOT dissolve awaitingSync
    // or emit uncommanded enable:false!
    for (const frameMode of cfg.burst) {
      nowMs += 20;
      sendTelemetry(ws2, frameMode, { joints: allZero, ack: null, sync_ack: null, driver_epoch: 4 });
      assert.notEqual(window.dog1.state.awaitingSync, null,
        `CARBON-R35-1 (${idx}): buffered ${frameMode}(ack:null) cleared awaitingSync`);
      assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
      assert.equal(window.dog1.state.allowDisarmSend, false);
      assert.equal(el("arm").disabled, true);
      assert.match(el("drive-readout").textContent, /Arm not confirmed: waiting for robot state$/);
      nowMs += 50;
      tickCommands(2);
      assert.equal(sentControl.length, 0,
        `CARBON-R35-1 (${idx}): emitted uncommanded command after buffered ${frameMode}: ${JSON.stringify(sentControl)}`);
    }

    // Causal sync_ack >= 1 resolves cleanly!
    nowMs += 20;
    sendTelemetry(ws2, cfg.resolveMode, { joints: allZero, ack: null, sync_ack: 1, driver_epoch: 4 });
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(el("arm").disabled, false);
    if (cfg.resolveMode === "active") {
      assert.equal(window.dog1.state.armUnconfirmed, true);
      assert.equal(window.dog1.state.allowDisarmSend, false);
      assert.equal(window.dog1.state.lastConfirmedMode, "active");
      assert.match(el("drive-readout").textContent, /^active — Arm confirmed late \(link stall\): commands paused/);
      nowMs += 50;
      tickCommands(2);
      assert.equal(sentControl.length, 0);
    } else {
      assert.equal(window.dog1.state.armUnconfirmed, false);
      assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
      assert.equal(window.dog1.state.priorLinkPowerRisk, null);
      assert.equal(window.dog1.state.allowDisarmSend, true);
      assert.match(el("drive-readout").textContent, /^disarmed — Arm not confirmed: robot still Idle$/);
    }
  }

  // (b) Viewer reconnect after unacked enable:true from Holding and Active:
  //     latches demotedUnconfirmed, preserves power warning across lagging Idle(ack:null),
  //     same-epoch Idle(ack:1, driver_epoch:5), AND same-epoch [Holding/Active, Idle],
  //     and clears cleanly on post-epoch causal Idle(ack:1, driver_epoch:6).
  for (const [idx, startMode] of ["holding", "active"].entries()) {
    resetPageState();
    nowMs = 1780000 + idx * 10000;
    sentControl.length = 0;
    sentSync.length = 0;
    const expectedLabel = startMode === "holding" ? "Holding" : "Active";

    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 5, demoted: false, source: "sim" }),
    }));
    if (startMode === "holding") {
      sendTelemetry(ws1, "holding", { joints: allZero, ack: 1, driver_epoch: 5 });
      el("arm").click();
      nowMs += 50;
      tickCommands(1);
    } else {
      sendTelemetry(ws1, "idle", { joints: allZero, ack: null, driver_epoch: 5 });
      el("arm").click();
      tickCommands(3);
      sendTelemetry(ws1, "active", { joints: allZero, ack: lastSentSeq(), driver_epoch: 5 });
      nowMs += 50;
      tickCommands(1);
    }

    el("connect").click();
    const wsB = latestControlWS();
    wsB.readyState = FakeWS.OPEN;
    wsB.dispatchEvent(new Event("open"));
    wsB.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 5, demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, true,
      `CARBON-R35-1 viewer (${startMode}): did not latch demotedUnconfirmed`);
    assert.equal(window.dog1.state.priorLinkPowerRisk?.label, expectedLabel);
    assert.equal(window.dog1.state.priorLinkPowerRisk?.unconfirmedArm, true);
    assert.equal(window.dog1.state.priorLinkPowerRisk?.driverEpoch, 5);

    for (const frame of [
      { mode: "idle", ack: null, sync_ack: null, driver_epoch: 5 },
      { mode: "idle", ack: 1, sync_ack: null, driver_epoch: 5 },
      { mode: startMode, ack: 1, sync_ack: null, driver_epoch: 5 },
      { mode: "idle", ack: 1, sync_ack: null, driver_epoch: 5 },
    ]) {
      nowMs += 20;
      sendTelemetry(wsB, frame.mode, { joints: allZero, ack: frame.ack, sync_ack: frame.sync_ack, driver_epoch: frame.driver_epoch });
      assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
        `CARBON-R35-1 viewer (${startMode}): cleared power risk on ${JSON.stringify(frame)}`);
      assert.equal(window.dog1.state.demotedUnconfirmed, true);
      if (frame.mode === "idle") {
        assert.match(el("drive-readout").textContent, /^disarmed — viewer only: prior Arm unconfirmed \(waiting for robot state\)$/);
      }
    }

    // Post-epoch causal Idle clears cleanly.
    nowMs += 20;
    sendTelemetry(wsB, "idle", { joints: allZero, ack: 1, sync_ack: null, driver_epoch: 6 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(window.dog1.state.demotedUnconfirmed, false);
    assert.equal(window.dog1.state.priorLinkPowerRisk, null);
    assert.equal(el("drive-readout").textContent, "disarmed");
  }
});

test("R36 (NEON-R35-1): awaitingSync exclusively resolves causal Holding->Idle(ack >= cmdSeq) without leftArmed wiping armNotice or leaving stale unconfirmedPowerRisk", () => {
  const allZero = new Array(12).fill(0);

  // (a) Holding -> Arm (4 ticks: cmdSeq=6, unconfirmedPowerSeq=7) -> timeout into awaitingSync ->
  //     [with and without suppressed Idle(cmdSeq - 1)] -> causal Idle(ack: cmdSeq, sync_ack: null).
  for (const [idx, withSuppressedIdle] of [false, true].entries()) {
    resetPageState();
    nowMs = 1810000 + idx * 10000;
    sentControl.length = 0;
    sentSync.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq() });
    el("j1").value = "18";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], true);
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: lastSentSeq() });
    assert.equal(window.dog1.state.lastConfirmedMode, "holding");

    el("arm").click();
    for (let i = 0; i < 4; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    const cmdSeq = window.dog1.state.armConfirm.cmdSeq;
    const powerSeq = window.dog1.state.unconfirmedPowerSeq;
    assert.equal(powerSeq, cmdSeq + 1);

    // Timeout armConfirm into awaitingSync.
    nowMs += LIMITS.arm_confirm_ms + 50;
    tickCommands(1);
    assert.equal(window.dog1.state.awaitingSync?.pendingMode, "holding");
    assert.equal(window.dog1.state.awaitingSync?.cmdSeq, cmdSeq);

    if (withSuppressedIdle) {
      nowMs += 20;
      sendTelemetry(ws, "idle", { joints: allZero, ack: cmdSeq - 1, sync_ack: null });
      assert.notEqual(window.dog1.state.awaitingSync, null);
      assert.equal(window.dog1.state.lastConfirmedMode, "holding");
    }

    // Causal Idle(ack: cmdSeq, sync_ack: null) MUST resolve via Block 2:
    // preserves "Arm not confirmed: robot still Idle", clears unconfirmedPowerRisk, resets edits, unlocks #arm!
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: cmdSeq, sync_ack: null });
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(window.dog1.state.armUnconfirmed, false);
    assert.equal(window.dog1.state.armStartSeq, null);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false,
      `NEON-R35-1 (suppressed=${withSuppressedIdle}): stale unconfirmedPowerRisk left behind disarmed readout`);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, null);
    assert.equal(window.dog1.state.allowDisarmSend, true);
    assert.equal(window.dog1.state.lastConfirmedMode, "idle");
    assert.equal(window.dog1.state.legEdited[0], false);
    assert.equal(el("arm").disabled, false);
    assert.equal(window.dog1.state.armNotice, "Arm not confirmed: robot still Idle");
    assert.match(el("drive-readout").textContent, /^disarmed.* — Arm not confirmed: robot still Idle$/);

    // Immediate WS close MUST show clean disarmed readout (no false link-lost power warning or reconnect sync stall).
    ws.readyState = 3;
    ws.dispatchEvent(new Event("close"));
    assert.doesNotMatch(el("drive-readout").textContent, /link lost|may be powered|unconfirmed/);
    sentSync.length = 0;
    connectAsDriver();
    assert.equal(sentSync.length, 0);
    assert.equal(window.dog1.state.awaitingSync, null);
  }

  // (b) Stale telemetry abort on resuming Tick 1 (armConfirm === null -> awaitingSync(cmdSeq: tick1Seq))
  //     followed by causal Idle(ack: tick1Seq, sync_ack: null) resolves identically.
  {
    resetPageState();
    nowMs = 1840000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { joints: allZero, ack: null });
    el("arm").click();
    nowMs += 50;
    tickCommands(1);
    const tick1Seq = lastSentSeq();
    nowMs += 600;
    tickUi();
    assert.equal(window.dog1.state.awaitingSync?.cmdSeq, tick1Seq);

    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: tick1Seq, sync_ack: null });
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(window.dog1.state.armNotice, "Arm not confirmed: robot still Idle");
    assert.equal(el("arm").disabled, false);
  }
});

test("R36 (OPUS-R35-1): viewer leftArmed gates power-risk clear on viewerIdleSafe across P1a, P1b, and P1c reconnect cascade", () => {
  const allZero = new Array(12).fill(0);

  // (a) Probe P1a + P1c: Holding -> Arm Tick 1 -> suppressed Idle(ack:null) freezes lastConfirmedMode="holding" ->
  //     demotion hello(driver:false, demoted:true, epoch:2) -> lagging Idle(ack:null, epoch:2) MUST preserve
  //     power risk, demotedUnconfirmed, and viewer warning; P1c reconnect MUST arm pauseForCausalSync;
  //     causal Idle(ack:7, epoch:2) on viewer clears cleanly.
  {
    resetPageState();
    nowMs = 1860000;
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.lastConfirmedMode, "holding");

    el("arm").click();
    nowMs += 50;
    tickCommands(1);
    assert.equal(window.dog1.state.armStartSeq, 1);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, 1);

    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.lastConfirmedMode, "holding");

    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    assert.equal(window.dog1.state.armStartSeq, null);

    // Non-causal post-takeover Idle(ack: null, sync_ack: null, epoch: 2) MUST NOT clear power risk!
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 2 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
      "OPUS-R35-1 P1a: viewer leftArmed dropped power risk on non-causal Idle(ack:null)");
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    assert.equal(window.dog1.state.allowDisarmSend, false);
    assert.match(el("drive-readout").textContent, /viewer only: prior Arm unconfirmed/);

    // Probe P1c: clicking Connect right now -> hello(driver:true, epoch:4) MUST arm pauseForCausalSync!
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 4, demoted: false, source: "sim" }),
    }));
    assert.notEqual(window.dog1.state.awaitingSync, null, "OPUS-R35-1 P1c: lost reconnect causal sync barrier");
    assert.equal(window.dog1.state.armUnconfirmed, true);
    assert.equal(window.dog1.state.priorLinkPowerRisk?.driverEpoch, 1);
    assert.equal(window.dog1.state.priorLinkPowerRisk?.unconfirmedArm, true);
    assert.equal(el("drive-readout").textContent, "disarmed — reconnecting: prior Arm unconfirmed (robot may be powered)");
    nowMs += 20;
    sendTelemetry(ws2, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 4 });
    nowMs += 50;
    tickCommands(2);
    assert.equal(sentControl.length, 0);

    // Repeat P1a and verify causal post-epoch Idle(ack: 7, epoch: 2) DOES clear on viewer.
    resetPageState();
    nowMs = 1870000;
    el("connect").click();
    const ws3 = latestControlWS();
    ws3.readyState = FakeWS.OPEN;
    ws3.dispatchEvent(new Event("open"));
    ws3.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws3, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    nowMs += 50;
    tickCommands(1);
    nowMs += 20;
    sendTelemetry(ws3, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    ws3.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim" }),
    }));
    nowMs += 20;
    sendTelemetry(ws3, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 2 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    nowMs += 20;
    sendTelemetry(ws3, "idle", { joints: allZero, ack: 7, sync_ack: null, driver_epoch: 2 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(window.dog1.state.demotedUnconfirmed, false);
    assert.doesNotMatch(el("drive-readout").textContent, /viewer only|unconfirmed/);
  }

  // (b) Probe P1b: Active(ack: null) -> Arm(resuming Tick 1, seq: 1 unconfirmed!) -> Disarm(localDisarmSeq: 2)
  //     -> lagging Idle(ack: null) freezes lastConfirmedMode="active" with unconfirmedPowerSeq=1 ->
  //     demotion hello(driver:false, demoted:true, epoch:2) -> lagging Idle(ack:null, epoch:2) MUST
  //     preserve power risk and demotedUnconfirmed! (Updated in R44 / NEON-R43-1 to exercise genuine
  //     unresolved wire enable:true rather than confirmed Active(ack: 5).)
  {
    resetPageState();
    nowMs = 1880000;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws, "active", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    nowMs += 50;
    tickCommands(1);  // seq 1 enable:true (unconfirmedPowerSeq = 1)
    assert.equal(window.dog1.state.unconfirmedPowerSeq, 1);
    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, 1);

    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(window.dog1.state.lastConfirmedMode, "active");

    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(window.dog1.state.demotedUnconfirmed, true);

    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 2 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
      "OPUS-R35-1 P1b: viewer leftArmed dropped power risk after localDisarmPending demotion");
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    assert.match(el("drive-readout").textContent, /viewer only: prior Arm unconfirmed/);

    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: 1, sync_ack: null, driver_epoch: 2 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(window.dog1.state.demotedUnconfirmed, false);
  }
});

test("R36 (CARBON-R35-2): awaitingSync late-armed resolution via sync_ack clears armStartSeq and unconfirmedPowerSeq so subsequent Idle(ack < old armStartSeq) disarms cleanly", () => {
  const allZero = new Array(12).fill(0);

  for (const [idx, armedMode] of ["active", "holding"].entries()) {
    resetPageState();
    nowMs = 1900000 + idx * 10000;
    sentControl.length = 0;
    sentSync.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null });

    // Arm: Ticks 1-2 (seq 1, 2 enable:false) are acked; Tick 3 (seq 3 enable:true, armStartSeq = 3)
    // is untracked under Bridge _cmd_overflow_seq saturation so Bridge._cmd_acked remains 2.
    el("arm").click();
    tickCommands(3);
    assert.equal(window.dog1.state.armStartSeq, 3);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, 3);
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: 2, sync_ack: null });

    // Timeout armConfirm into awaitingSync.
    nowMs += LIMITS.arm_confirm_ms + 50;
    tickCommands(1);
    assert.notEqual(window.dog1.state.awaitingSync, null);
    const syncSeq = window.dog1.state.awaitingSync.syncSeq;

    // syncProven Active/Holding with frozen ack: 2 (< old armStartSeq: 3) resolves awaitingSync
    // and MUST clear armStartSeq (and unconfirmedPowerSeq since sync_ack proved FIFO drain).
    nowMs += 20;
    sendTelemetry(ws, armedMode, { joints: allZero, ack: 2, sync_ack: syncSeq });
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(window.dog1.state.armStartSeq, null,
      `CARBON-R35-2 (${armedMode}): awaitingSync late-armed resolution left stale armStartSeq`);
    assert.equal(window.dog1.state.armConfirmedAck, false);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, null);
    assert.equal(window.dog1.state.armUnconfirmed, true);
    assert.equal(window.dog1.state.lastConfirmedMode, armedMode);

    // Subsequent post-sync Idle(ack: 2, sync_ack: syncSeq) MUST NOT misclassify as isPreArmFrame:
    // triggers leftArmed cleanly, clears armUnconfirmed and unconfirmedPowerRisk, enables allowDisarmSend!
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: 2, sync_ack: syncSeq });
    assert.equal(window.dog1.state.armUnconfirmed, false,
      `CARBON-R35-2 (${armedMode}): post-sync Idle(ack:2) wedged armUnconfirmed`);
    assert.equal(window.dog1.state.allowDisarmSend, true);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(window.dog1.state.lastConfirmedMode, "idle");
    assert.equal(window.dog1.state.armNotice, "");
    assert.doesNotMatch(el("drive-readout").textContent, /Arm confirmed late|paused/);
  }
});

const BFS_PINS = {
  partA: {
    actions: 24,
    states: 281529,
    transitions: 6756696,
    nonSelfLoop: 4530512,
    maxDepth: 39,
    postResetPreExistingCmdAcks: 253419,
    postResetPowPreEdges: 105,
    postResetHoldingFaultEdges: 43182,
    holdingNullFaultEdges: 53015,
    freshArmConfirmExpiryEdges: 55076,
    powPreDiffStates: 58213,
  },
  partC: {
    actions: 11,
    states: 72,
    transitions: 792,
    nonSelfLoop: 368,
  },
  partD: {
    actions: 15,
    states: 39041,
    transitions: 585615,
    nonSelfLoop: 392719,
    maxDepth: 35,
  },
};

test("R36 (Property / BFS): closed forward-stable simulation quotients (Parts A/C/D) and 500,000-step seeded fuzzer (Part B) over modeled actions", () => {
  const allZero = new Array(12).fill(0);

  function checkUniversalInvariants(ctx, newCmds, prevStateSnap, isExplicitDisarm = false, env = null, newSyncs = []) {
    const s = window.dog1.state;
    const isConnected = Boolean(s.link?.connected);
    const isDriver = Boolean(s.link?.driver);
    const readout = el("drive-readout").textContent;

    // Invariant 1: #arm must NEVER be enabled while disconnected, non-driver, awaitingSync, or localDisarmPending.
    if (!isConnected || !isDriver || s.awaitingSync !== null || s.localDisarmPending) {
      assert.equal(el("arm").disabled, true, `${ctx}: #arm enabled in unsafe state`);
    }

    // Invariant 1b (NEON-R39-1, OPUS-R49-1): #clear-fault must NEVER be enabled while
    // localDisarmPending is active, and clearFault must stay bounded [0, 5], only live in Fault,
    // and match the independent wire oracle's 5-command countdown.
    if (s.localDisarmPending) {
      assert.equal(el("clear-fault").disabled, true, `${ctx}: #clear-fault enabled during localDisarmPending`);
    }
    if (env) {
      assert.equal(s.clearFault, env.clearFaultRemaining, `${ctx}: clearFault=${s.clearFault} diverged from oracle ${env.clearFaultRemaining}`);
      assert.ok(s.clearFault >= 0 && s.clearFault <= 5, `${ctx}: clearFault out of bounds: ${s.clearFault}`);
      if (s.clearFault > 0) {
        assert.equal(s.telemetry?.mode, "fault", `${ctx}: clearFault=${s.clearFault} persisted outside Fault (${s.telemetry?.mode})`);
      }
    }

    // Invariant 2: A non-driver without localDisarmPending must NEVER have allowDisarmSend === true.
    if (!isDriver && !s.localDisarmPending) {
      assert.equal(s.allowDisarmSend, false, `${ctx}: viewer allowDisarmSend === true without localDisarmPending`);
    }

    // Invariant 3: Whenever awaitingSync is active, ZERO control commands (enable:false or enable:true) may be emitted
    // by background ticks (unless explicit Disarm cleared awaitingSync).
    if (prevStateSnap.hadAwaitingSync && s.awaitingSync !== null) {
      assert.equal(newCmds.length, 0, `${ctx}: emitted commands during awaitingSync: ${JSON.stringify(newCmds)}`);
    }

    // Invariant 4: No uncommanded enable:false keepalive while awaitingSync, armUnconfirmed, armConfirm,
    // or live powered telemetry (unless explicit localDisarmPending or arming prelude or clear_fault).
    for (const c of newCmds) {
      if (!c.enable && !c.clear_fault && prevStateSnap.armState === "off" && !prevStateSnap.localDisarmPending && !isExplicitDisarm) {
        assert.equal(prevStateSnap.hadAwaitingSync, false, `${ctx}: enable:false during awaitingSync`);
        assert.equal(prevStateSnap.armUnconfirmed, false, `${ctx}: enable:false during armUnconfirmed`);
        assert.equal(prevStateSnap.telMode === "active" || prevStateSnap.telMode === "holding", false,
          `${ctx}: uncommanded enable:false into ${prevStateSnap.telMode}`);
      }
    }

    // Invariant 5: When awaitingSync resolves to null with arm.state === "off", armStartSeq MUST be null (CARBON-R35-2).
    // While awaitingSync stays active across a non-causal frame, lastConfirmedMode MUST NOT be overwritten.
    if (prevStateSnap.hadAwaitingSync && s.awaitingSync === null && window.dog1.arm.state === "off") {
      assert.equal(s.armStartSeq, null, `${ctx}: stale armStartSeq=${s.armStartSeq} after awaitingSync resolved`);
    }
    if (prevStateSnap.hadAwaitingSync && s.awaitingSync !== null && s.telemetryCount > prevStateSnap.telemetryCount) {
      assert.equal(
        s.lastConfirmedMode,
        prevStateSnap.lastConfirmedMode,
        `${ctx}: non-causal frame while awaitingSync overwrote lastConfirmedMode (${prevStateSnap.lastConfirmedMode} -> ${s.lastConfirmedMode})`,
      );
    }

    // Invariant 6: Never leave stale unconfirmedPowerRisk === true behind "Arm not confirmed: robot still Idle" (NEON-R35-1)
    // or behind an idle arm-off allowDisarmSend keepalive (CARBON-R37-2).
    if (
      s.telemetry?.mode === "idle" &&
      s.armConfirm === null &&
      s.awaitingSync === null &&
      !s.localDisarmPending &&
      s.armNotice === "Arm not confirmed: robot still Idle"
    ) {
      assert.equal(s.unconfirmedPowerRisk, false, `${ctx}: stale unconfirmedPowerRisk behind 'robot still Idle'`);
    }
    if (
      s.telemetry?.mode === "idle" &&
      window.dog1.arm.state === "off" &&
      s.allowDisarmSend &&
      !s.localDisarmPending
    ) {
      assert.equal(s.unconfirmedPowerRisk, false, `${ctx}: allowDisarmSend===true in Idle alongside unconfirmedPowerRisk===true`);
    }

    // Invariant 7: Connected viewer or disconnected link with power risk MUST display an honest power warning,
    // preserving priorLinkPowerRisk.label before first telemetry, preserving ownUnconfirmed when label===null,
    // distinguishing pre-telemetry reconnect vs post-telemetry disconnect, and flagging stale telemetry on
    // connected links (CARBON-R47-2, CARBON-R47-3, NEON-R47-1, NEON-R48-2).
    if (isConnected && !isDriver && (s.unconfirmedPowerRisk || s.priorLinkPowerRisk)) {
      assert.match(readout, /viewer only:/, `${ctx}: viewer power risk missing readout warning: '${readout}'`);
      if (s.telemetry === null && s.priorLinkPowerRisk?.label) {
        assert.match(
          readout,
          new RegExp(`viewer only: waiting for robot state \\(last robot state ${s.priorLinkPowerRisk.label}\\)`),
          `${ctx}: viewer reconnect missing priorLinkPowerRisk.label (${s.priorLinkPowerRisk.label}): '${readout}'`,
        );
      }
      if (
        s.telemetry === null &&
        !s.priorLinkPowerRisk?.label &&
        (s.priorLinkPowerRisk?.unconfirmedArm || s.demotedUnconfirmed)
      ) {
        assert.match(
          readout,
          /viewer only: prior Arm unconfirmed \(waiting for robot state\)/,
          `${ctx}: viewer reconnect with label===null and ownUnconfirmed missing warning: '${readout}'`,
        );
      }
      if (s.telemetry !== null && nowMs - s.telemetryAt >= 500) {
        assert.match(
          readout,
          /viewer only: telemetry lost/,
          `${ctx}: stale viewer power-risk readout missing telemetry-lost warning: '${readout}'`,
        );
      }
    }
    if (!isConnected && (s.unconfirmedPowerRisk || s.priorLinkPowerRisk)) {
      if (s.telemetry === null && s.priorLinkPowerRisk !== null) {
        assert.match(
          readout,
          /reconnecting:/,
          `${ctx}: disconnected pre-telemetry reconnect risk missing 'reconnecting:' warning: '${readout}'`,
        );
      } else {
        assert.match(
          readout,
          /link lost:/,
          `${ctx}: disconnected power risk missing 'link lost:' warning: '${readout}'`,
        );
      }
    }
    if (
      isConnected &&
      isDriver &&
      (s.telemetry?.mode === "active" || s.telemetry?.mode === "holding") &&
      nowMs - s.telemetryAt >= 500
    ) {
      assert.match(
        readout,
        /telemetry lost/,
        `${ctx}: stale powered driver readout missing telemetry-lost warning: '${readout}'`,
      );
    }

    // Invariant 8 (CARBON-R37-4): Whenever this client has an unresolved wire enable:true on the independent
    // wire-level oracle, main.js MUST keep unconfirmedPowerRisk or priorLinkPowerRisk latched!
    if (env?.ownEnableUnresolved) {
      assert.ok(
        s.unconfirmedPowerRisk || s.priorLinkPowerRisk !== null,
        `${ctx}: dropped power risk while env.ownEnableUnresolved===true`,
      );
    }

    // Invariant 9 (OPUS-R37-2, OPUS-R39-1, NEON-R45-3, CARBON-R45-2): structural latch implications
    // across every explored abstract state under Part A's 24-action causal/reconnect/demotion model
    // and Part B's 500,000-step fuzzer.
    if (s.armConfirm !== null) {
      assert.notEqual(window.dog1.arm.state, "off", `${ctx}: armConfirm active with arm.state==='off'`);
      assert.equal(s.armStartSeq, s.armConfirm.cmdSeq, `${ctx}: armConfirm.cmdSeq=${s.armConfirm.cmdSeq} diverged from armStartSeq=${s.armStartSeq}`);
    }
    if (s.priorLinkPowerRisk !== null) {
      assert.equal(s.unconfirmedPowerRisk, true, `${ctx}: priorLinkPowerRisk set without unconfirmedPowerRisk`);
    }
    if (s.telemetry?.mode === "active" || s.telemetry?.mode === "holding") {
      assert.equal(s.unconfirmedPowerRisk, true, `${ctx}: powered telemetry (${s.telemetry.mode}) without unconfirmedPowerRisk`);
    }
    if (isConnected && isDriver && !s.localDisarmPending && !s.armNotice && s.priorLinkPowerRisk !== null) {
      assert.equal(s.telemetry, null, `${ctx}: driver kept priorLinkPowerRisk with telemetry!==null and empty armNotice`);
    }
    if (s.awaitingSync !== null) {
      assert.equal(s.armUnconfirmed, true, `${ctx}: awaitingSync active with armUnconfirmed===false`);
    }
    if (s.armStartSeq !== null) {
      assert.ok(
        window.dog1.arm.state !== "off" || s.armUnconfirmed,
        `${ctx}: armStartSeq=${s.armStartSeq} with arm.state==='off' and armUnconfirmed===false`,
      );
    }
    if (window.dog1.arm.state !== "off") {
      assert.equal(s.armUnconfirmed, false, `${ctx}: armUnconfirmed===true with arm.state=${window.dog1.arm.state}`);
      assert.equal(s.armNotice, "", `${ctx}: non-empty armNotice='${s.armNotice}' with arm.state=${window.dog1.arm.state}`);
    }
    if (window.dog1.arm.state === "arming") {
      assert.equal(s.unconfirmedPowerSeq, null, `${ctx}: unconfirmedPowerSeq=${s.unconfirmedPowerSeq} during arming prelude`);
    }
    if (s.localDisarmPending) {
      assert.equal(window.dog1.arm.state, "off", `${ctx}: arm.state=${window.dog1.arm.state} during localDisarmPending`);
    }

    // Structural invariant (OPUS-R42-2, R44, CARBON-R45-3): driver-only sequence latches never exist while !isDriver,
    // demotedUnconfirmed never exists while isDriver, and Fault postconditions hold on every Fault frame.
    if (s.localDisarmSeq !== null) {
      assert.equal(isDriver, true, `${ctx}: localDisarmSeq=${s.localDisarmSeq} set while !isDriver`);
      assert.equal(s.localDisarmPending, true, `${ctx}: localDisarmSeq=${s.localDisarmSeq} set while !localDisarmPending`);
    }
    if (isConnected && !isDriver) {
      assert.equal(s.unconfirmedPowerSeq, null, `${ctx}: unconfirmedPowerSeq=${s.unconfirmedPowerSeq} set while connected !isDriver`);
      assert.equal(s.powerArmEdgeSeq, null, `${ctx}: powerArmEdgeSeq=${s.powerArmEdgeSeq} set while connected !isDriver`);
      assert.equal(s.powerSyncSeq, null, `${ctx}: powerSyncSeq=${s.powerSyncSeq} set while connected !isDriver`);
    }
    if (isDriver) {
      assert.equal(s.demotedUnconfirmed, false, `${ctx}: demotedUnconfirmed=true while isDriver`);
    }
    const lastEnableOrd = newCmds.reduce((best, c) => (c.enable ? Math.max(best, c.__ord) : best), -1);
    if (lastEnableOrd >= 0 && s.powerSyncSeq !== null) {
      assert.equal(
        newSyncs.some((sy) => sy.seq === s.powerSyncSeq && sy.__ord > lastEnableOrd),
        true,
        `${ctx}: powerSyncSeq=${s.powerSyncSeq} still set after enable:true (ord=${lastEnableOrd}) without a later sync`,
      );
    }
    if (s.telemetry?.mode === "fault") {
      assert.equal(s.awaitingSync, null, `${ctx}: Fault left awaitingSync active`);
      assert.equal(s.armUnconfirmed, false, `${ctx}: Fault left armUnconfirmed=true`);
      assert.equal(s.armNotice, "", `${ctx}: Fault left non-empty armNotice='${s.armNotice}'`);
      if (s.telemetryCount > prevStateSnap.telemetryCount && !s.localDisarmPending) {
        assert.equal(s.lastConfirmedMode, "fault", `${ctx}: fresh Fault failed to update lastConfirmedMode (got ${s.lastConfirmedMode})`);
        if (isDriver) {
          assert.equal(s.allowDisarmSend, true, `${ctx}: fresh driver Fault without localDisarmPending left allowDisarmSend=false`);
        }
      }
    }

    // Invariant 10 (OPUS-R39-1): Oracle Disarm latch and sequence must stay aligned with main.js.
    if (env) {
      assert.equal(
        s.localDisarmPending,
        env.localDisarmPending,
        `${ctx}: localDisarmPending diverged (app=${s.localDisarmPending}, oracle=${env.localDisarmPending})`,
      );
      assert.equal(
        s.localDisarmSeq,
        env.localDisarmSeq,
        `${ctx}: localDisarmSeq diverged (app=${s.localDisarmSeq}, oracle=${env.localDisarmSeq})`,
      );
    }

    // Invariant 11 (CARBON-R43-1, OPUS-R44-1): Non-Fault telemetry with ack >= armFirstSeq
    // always latches armConfirmedAck (surviving Tick 3 resume edge), unexpected confirmed-armed ->
    // Idle transitions and post-causal-ack Idle(ack:null) always disarm arm.state, and zero
    // enable:true commands may be pumped into Idle after causal arm/resume confirmation.
    if (
      s.telemetryCount > prevStateSnap.telemetryCount &&
      s.armFirstSeq !== null &&
      s.telemetry?.mode !== "fault" &&
      typeof s.telemetry?.ack === "number" &&
      s.telemetry.ack >= s.armFirstSeq
    ) {
      assert.equal(s.armConfirmedAck, true, `${ctx}: ${s.telemetry.mode}(ack:${s.telemetry.ack}) >= armFirstSeq(${s.armFirstSeq}) left armConfirmedAck=false`);
    }
    if (
      (prevStateSnap.lastConfirmedMode === "active" || prevStateSnap.lastConfirmedMode === "holding") &&
      s.lastConfirmedMode === "idle"
    ) {
      assert.equal(window.dog1.arm.state, "off", `${ctx}: confirmed-${prevStateSnap.lastConfirmedMode}->Idle left arm.state=${window.dog1.arm.state}`);
    }
    if (
      s.telemetryCount > prevStateSnap.telemetryCount &&
      isDriver &&
      s.telemetry?.mode === "idle" &&
      s.telemetry.ack === null &&
      s.telemetry.sync_ack === null &&
      env?.causalResumeAckSeen
    ) {
      assert.equal(window.dog1.arm.state, "off", `${ctx}: post-causal-ack Idle(ack:null) left arm.state=${window.dog1.arm.state}`);
    }
    if (
      prevStateSnap.isDriver &&
      prevStateSnap.telMode === "idle" &&
      prevStateSnap.telAck === null &&
      prevStateSnap.telSyncAck === null &&
      env?.causalResumeAckSeen
    ) {
      assert.equal(newCmds.some((c) => c.enable), false, `${ctx}: pumped enable:true into Idle after post-causal-ack Idle(ack:null)`);
    }
    if (
      prevStateSnap.isDriver &&
      prevStateSnap.telMode === "idle" &&
      prevStateSnap.armState === "resuming" &&
      env &&
      !env.ownEnableUnresolved
    ) {
      assert.equal(newCmds.some((c) => c.enable), false, `${ctx}: pumped enable:true into Idle during resolved resuming`);
    }

    // Invariant 12 (OPUS-R43-2 M26 structural invariant): priorLinkPowerRisk with unconfirmedArm===false
    // can never coexist with demotedUnconfirmed or awaitingSync.
    if (s.priorLinkPowerRisk !== null && !s.priorLinkPowerRisk.unconfirmedArm) {
      assert.equal(s.demotedUnconfirmed, false, `${ctx}: demotedUnconfirmed with unconfirmedArm=false priorLinkPowerRisk`);
      assert.equal(s.awaitingSync, null, `${ctx}: awaitingSync with unconfirmedArm=false priorLinkPowerRisk`);
    }

    // Invariant 13 (NEON-R43-2): UI notices never claim "prior Arm unconfirmed" or "Arm was not confirmed"
    // unless this client genuinely holds unresolved own energizing intent.
    if (s.unconfirmedPowerSeq === null && !s.demotedUnconfirmed && !s.priorLinkPowerRisk?.unconfirmedArm) {
      assert.doesNotMatch(readout, /prior Arm unconfirmed|Arm was not confirmed/,
        `${ctx}: fabricated unconfirmed-Arm notice with zero own unresolved enable: '${readout}'`);
    }

    // Invariant 13b (CARBON-R46-1, CARBON-R47-1): once Tick 3 emits resume:true (resumeHigh < low),
    // arm.state === "resuming" MUST always have armConfirm !== null; causal Active(ack >= armStartSeq)
    // during Ticks 1-2 or Tick 3+ settles arm.state cleanly to "on" so stale telemetry, Idle, or fresh
    // Holding never trigger uncommanded resume edges, false stale aborts, or fabricated notices.
    if (window.dog1.arm.state === "resuming" && window.dog1.arm.resumeHigh < window.dog1.arm.low) {
      assert.notEqual(s.armConfirm, null, `${ctx}: arm.state==='resuming' post-Tick-3 with armConfirm===null`);
    }
    if (
      isDriver &&
      s.telemetryCount > prevStateSnap.telemetryCount &&
      prevStateSnap.armState === "resuming" &&
      s.telemetry?.mode === "active" &&
      s.armStartSeq !== null &&
      typeof s.telemetry.ack === "number" &&
      s.telemetry.ack >= s.armStartSeq
    ) {
      assert.equal(
        window.dog1.arm.state,
        "on",
        `${ctx}: causal Active(ack:${s.telemetry.ack} >= armStartSeq:${s.armStartSeq}) left arm.state==='${window.dog1.arm.state}'`,
      );
    }
    const prevConfirmedArmed =
      prevStateSnap.isDriver &&
      (prevStateSnap.armState === "on" ||
        (prevStateSnap.armState === "resuming" && prevStateSnap.armResumeHigh < window.dog1.arm.low)) &&
      prevStateSnap.lastCmdEnable &&
      !prevStateSnap.hadArmConfirm &&
      !prevStateSnap.hadAwaitingSync &&
      !prevStateSnap.armUnconfirmed;
    if (prevConfirmedArmed && s.link === prevStateSnap.link && isConnected && isDriver && !isExplicitDisarm) {
      if (s.telemetryCount === prevStateSnap.telemetryCount) {
        assert.equal(s.awaitingSync, null, `${ctx}: confirmed armed session falsely paused into awaitingSync`);
        assert.equal(s.armUnconfirmed, false, `${ctx}: confirmed armed session falsely latched armUnconfirmed`);
        assert.doesNotMatch(readout, /Arm not confirmed:|Arm confirmed late/,
          `${ctx}: confirmed armed session fabricated unconfirmed notice: '${readout}'`);
      }
      if (
        prevStateSnap.unconfirmedPowerSeq === null &&
        s.telemetryCount > prevStateSnap.telemetryCount &&
        s.telemetry?.mode === "idle" &&
        !env?.ownEnableUnresolved
      ) {
        assert.equal(s.awaitingSync, null, `${ctx}: confirmed armed->Idle falsely paused into awaitingSync`);
        assert.doesNotMatch(readout, /Arm not confirmed:|Arm confirmed late/,
          `${ctx}: confirmed armed->Idle fabricated unconfirmed notice: '${readout}'`);
      }
    }
    // Invariant 13c (OPUS-R53-1): while confirmed Active with stale downlink telemetry (>= 500 ms),
    // zero velocity and non-trot gait must be emitted (never streaming blind velocity), and the
    // readout must never display non-zero velocity beside "telemetry lost".
    if (window.dog1.arm.state === "on" && s.telemetry && nowMs - s.telemetryAt >= 500) {
      for (const c of newCmds) {
        assert.equal(c.vx, 0, `${ctx}: OPUS-R53-1 non-zero vx=${c.vx} into stale link`);
        assert.equal(c.vy, 0, `${ctx}: OPUS-R53-1 non-zero vy=${c.vy} into stale link`);
        assert.equal(c.wz, 0, `${ctx}: OPUS-R53-1 non-zero wz=${c.wz} into stale link`);
        assert.notEqual(c.gait, "trot", `${ctx}: OPUS-R53-1 trot gait streamed into stale link`);
      }
      if (readout.includes("vx ")) {
        assert.match(readout, /vx 0 mm\/s, vy 0 mm\/s, wz 0\.00 rad\/s/, `${ctx}: stale Active readout leaked non-zero velocity: '${readout}'`);
      }
    }
  }

  function snapshot() {
    const s = window.dog1.state;
    return {
      link: s.link,
      telemetryCount: s.telemetryCount,
      armState: window.dog1.arm.state,
      armResumeHigh: window.dog1.arm.resumeHigh,
      telMode: s.telemetry?.mode ?? null,
      telAck: s.telemetry?.ack ?? null,
      telSyncAck: s.telemetry?.sync_ack ?? null,
      lastConfirmedMode: s.lastConfirmedMode,
      armStartSeq: s.armStartSeq,
      armFirstSeq: s.armFirstSeq,
      armConfirmedAck: s.armConfirmedAck,
      hadArmConfirm: s.armConfirm !== null,
      hadAwaitingSync: s.awaitingSync !== null,
      armUnconfirmed: s.armUnconfirmed,
      lastCmdEnable: Boolean(s.lastCommand?.enable),
      localDisarmPending: s.localDisarmPending,
      unconfirmedPowerRisk: s.unconfirmedPowerRisk,
      unconfirmedPowerSeq: s.unconfirmedPowerSeq,
      demotedUnconfirmed: s.demotedUnconfirmed,
      priorRisk: s.priorLinkPowerRisk ? { ...s.priorLinkPowerRisk } : null,
      isDriver: Boolean(s.link?.driver),
      isConnected: Boolean(s.link?.connected),
    };
  }

  // ---- Part A: Deterministic BFS with independent wire-level client-intent oracle (OPUS-R36-1) ----
  const ACTIONS = [
    "arm",
    "tick1",
    "tick3",
    "timeout",
    "lagIdleNull",
    "lagIdlePreAck",
    "lagHoldingNull",
    "causalIdleAck",
    "causalIdleSync",
    "causalActiveSyncOldAck",
    "causalActiveEdgeAck",
    "causalHoldingEdgeAck",
    "causalActiveAck",
    "causalHoldingAck",
    "fault",
    "clearFault",
    "demote",
    "bystanderHello",
    "graceRejectHello",
    "postEpochCausalIdle",
    "disarm",
    "reconnectDriver",
    "reconnectViewerSameEpoch",
    "close",
  ];

  function createSession(baseNow) {
    resetPageState();
    nowMs = baseNow;
    fakeSockets.length = 0;
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    return {
      ws,
      epoch: 1,
      wireAck: null,
      maxWireAck: null,
      wireSyncAck: null,
      maxSyncAckEver: null,
      cmdAckFloor: 0,
      syncAckFloor: 0,
      preResetCmdSeq: 0,
      cmdBase: sentControl.length,
      syncBase: sentSync.length,
      isDriver: true,
      ownUnackedEnableSeq: null,
      ownArmEdgeSeq: null,
      attemptFirstEnableSeq: null,
      causalResumeAckSeen: false,
      ownEnableEpoch: null,
      ownEnableUnresolved: false,
      wirePrevEnable: false,
      wirePrevResume: false,
      syncAfterEnable: null,
      prevTelMode: "idle",
      prevArmedConfirmed: false,
      sawDriverAck: false,
      localDisarmPending: false,
      localDisarmSeq: null,
      clearFaultRemaining: 0,
    };
  }

  function recordWireSends(env, cmdStart, syncStart) {
    for (let i = cmdStart; i < sentControl.length; i += 1) {
      const c = sentControl[i];
      const wasEnable = env.wirePrevEnable;
      const wasResume = env.wirePrevResume;
      env.wirePrevEnable = c.enable === true;
      env.wirePrevResume = c.resume === true;
      if (c.enable === true) {
        if (typeof c.seq === "number") {
          // Record ownArmEdgeSeq strictly on the rising Idle->Active enable edge or rising
          // Holding->Active resume edge (matching armConfirm.cmdSeq), never on resuming Ticks 1-2
          // or steady-state enable:true ticks (CARBON-R37-4).
          const isIdleArmEdge = !wasEnable && env.prevTelMode === "idle";
          const isResumeEdge = c.resume === true && !wasResume;
          if (isIdleArmEdge || isResumeEdge) {
            env.ownArmEdgeSeq = c.seq;
          }
          if (env.attemptFirstEnableSeq === null) {
            env.attemptFirstEnableSeq = c.seq;
          }
          env.ownUnackedEnableSeq = c.seq;
        }
        env.ownEnableEpoch = env.epoch;
        env.ownEnableUnresolved = true;
        env.syncAfterEnable = null;
      } else if (env.localDisarmPending && env.localDisarmSeq === null && typeof c.seq === "number") {
        env.localDisarmSeq = c.seq;
      }
      if (c.clear_fault === true) {
        assert.ok(env.clearFaultRemaining > 0, "OPUS-R49-1: clear_fault:true exceeded 5-command pulse budget");
        assert.equal(env.prevTelMode, "fault", `OPUS-R49-1: clear_fault:true emitted outside Fault (${env.prevTelMode})`);
        assert.equal(c.enable, false, "OPUS-R49-1: clear_fault:true emitted alongside enable:true");
        assert.equal(env.isDriver, true, "OPUS-R49-1: clear_fault:true emitted by non-driver");
        env.clearFaultRemaining -= 1;
      } else {
        assert.equal(
          env.clearFaultRemaining,
          0,
          `OPUS-R49-1: clear_fault:false emitted while clearFaultRemaining=${env.clearFaultRemaining}`,
        );
      }
    }
    for (let i = syncStart; i < sentSync.length; i += 1) {
      const sy = sentSync[i];
      if (env.ownEnableUnresolved && env.syncAfterEnable === null && typeof sy.seq === "number") {
        env.syncAfterEnable = sy.seq;
      }
    }
  }

  // Over-approximated symmetric FIFO channel floors on Bridge._reset_acks(link_reset=True)
  // (OPUS-R40-1, NEON-R41-2, OPUS-R41-1, OPUS-R42-2):
  // Bridge._reset_acks(link_reset=True) quarantines wire-written in-flight seqs, scrubs queued
  // energizing/clear_fault/sync items, and strips client_seq from queued stops. Modeling the
  // symmetric WebSocket/TX FIFO lower bound over send order (__ord) anchored on each channel's
  // highest pre-reset acked sequence (or carried-over prior floor across repeated resets) —
  // cmdFloor = max(prior cmdFloor, pre-reset acked cmds, cmds sent before highest pre-reset acked
  // sync / prior syncFloor) and syncFloor = max(prior syncFloor, pre-reset acked syncs, syncs sent
  // before highest pre-reset acked cmd / prior cmdFloor) — is a looser, sound over-approximation of
  // the real Bridge post-reset ackable set without re-acking pre-reset acked seqs in either channel.
  function pfloor(env) {
    let cmdFloor = Math.max(env.cmdAckFloor, env.maxWireAck ?? 0);
    let syncFloor = Math.max(env.syncAckFloor, env.maxSyncAckEver ?? 0);
    if (cmdFloor === 0 && syncFloor === 0) return { cmdFloor: 0, syncFloor: 0 };
    let cmdOrd = -1;
    if (cmdFloor > 0) {
      const idx = env.cmdBase + cmdFloor - 1;
      if (idx < sentControl.length && sentControl[idx].seq === cmdFloor) {
        cmdOrd = sentControl[idx].__ord;
      } else {
        for (let i = sentControl.length - 1; i >= env.cmdBase; i -= 1) {
          if (sentControl[i].seq === cmdFloor) {
            cmdOrd = sentControl[i].__ord;
            break;
          }
        }
      }
    }
    let syncOrd = -1;
    if (syncFloor > 0) {
      const idx = env.syncBase + syncFloor - 1;
      if (idx < sentSync.length && sentSync[idx].seq === syncFloor) {
        syncOrd = sentSync[idx].__ord;
      } else {
        for (let i = sentSync.length - 1; i >= env.syncBase; i -= 1) {
          if (sentSync[i].seq === syncFloor) {
            syncOrd = sentSync[i].__ord;
            break;
          }
        }
      }
    }
    if (cmdOrd >= 0) {
      for (let i = sentSync.length - 1; i >= env.syncBase; i -= 1) {
        if (sentSync[i].__ord < cmdOrd && typeof sentSync[i].seq === "number") {
          if (sentSync[i].seq > syncFloor) syncFloor = sentSync[i].seq;
          break;
        }
      }
    }
    if (syncOrd >= 0) {
      for (let i = sentControl.length - 1; i >= env.cmdBase; i -= 1) {
        if (sentControl[i].__ord < syncOrd && typeof sentControl[i].seq === "number") {
          if (sentControl[i].seq > cmdFloor) cmdFloor = sentControl[i].seq;
          break;
        }
      }
    }
    return { cmdFloor, syncFloor };
  }

  function emitTel(env, mode, { ack = null, sync_ack = null, driver_epoch = env.epoch } = {}) {
    const prevMode = env.prevTelMode;
    if (env.isDriver && ack === null && sync_ack === null && (env.maxWireAck !== null || env.maxSyncAckEver !== null)) {
      const { cmdFloor, syncFloor } = pfloor(env);
      env.cmdAckFloor = cmdFloor;
      env.syncAckFloor = syncFloor;
      env.preResetCmdSeq = Math.max(env.preResetCmdSeq, window.dog1.state.cmdSeq);
    }
    if (ack !== null) {
      env.wireAck = env.wireAck === null ? ack : Math.max(env.wireAck, ack);
      env.maxWireAck = env.maxWireAck === null ? env.wireAck : Math.max(env.maxWireAck, env.wireAck);
    } else {
      env.wireAck = null;
    }
    if (sync_ack !== null) {
      env.wireSyncAck = env.wireSyncAck === null ? sync_ack : Math.max(env.wireSyncAck, sync_ack);
      env.maxSyncAckEver = env.maxSyncAckEver === null ? env.wireSyncAck : Math.max(env.maxSyncAckEver, env.wireSyncAck);
    } else {
      env.wireSyncAck = null;
    }
    sendTelemetry(env.ws, mode, {
      joints: allZero,
      ack: env.wireAck,
      sync_ack: env.wireSyncAck,
      driver_epoch,
    });
    // Advance independent ground-truth wire oracle purely from wire telemetry (never reading main.js latches).
    if (
      env.localDisarmPending &&
      (mode === "idle" || mode === "fault") &&
      env.localDisarmSeq !== null &&
      env.wireAck !== null &&
      env.wireAck >= env.localDisarmSeq
    ) {
      env.localDisarmPending = false;
      env.localDisarmSeq = null;
      if (mode === "fault" || env.isDriver) {
        env.ownUnackedEnableSeq = null;
        env.ownArmEdgeSeq = null;
        env.ownEnableEpoch = null;
        env.ownEnableUnresolved = false;
        env.syncAfterEnable = null;
      }
    }
    if (mode !== "fault") {
      env.clearFaultRemaining = 0;
    }
    if (mode === "fault") {
      env.attemptFirstEnableSeq = null;
      env.causalResumeAckSeen = false;
    }
    let edgeConfirmedThisFrame = false;
    if (mode === "fault" && !env.localDisarmPending) {
      env.ownUnackedEnableSeq = null;
      env.ownArmEdgeSeq = null;
      env.ownEnableEpoch = null;
      env.ownEnableUnresolved = false;
      env.syncAfterEnable = null;
    } else if (env.isDriver) {
      const latestAcked = env.ownUnackedEnableSeq !== null && env.wireAck !== null && env.wireAck >= env.ownUnackedEnableSeq;
      const risingIdleAcked = mode === "idle" && env.ownArmEdgeSeq !== null && env.wireAck !== null && env.wireAck >= env.ownArmEdgeSeq;
      const syncAcked = env.syncAfterEnable !== null && env.wireSyncAck !== null && env.wireSyncAck >= env.syncAfterEnable;
      const rebootIdleFromArmed =
        mode === "idle" &&
        env.wireAck === null &&
        env.wireSyncAck === null &&
        env.sawDriverAck &&
        env.syncAfterEnable === null &&
        env.prevArmedConfirmed;
      if (latestAcked || risingIdleAcked || syncAcked || rebootIdleFromArmed) {
        env.ownUnackedEnableSeq = null;
        env.ownArmEdgeSeq = null;
        env.ownEnableUnresolved = false;
        env.syncAfterEnable = null;
        if (mode === "idle") env.ownEnableEpoch = null;
        if (syncAcked || mode === "idle") {
          env.attemptFirstEnableSeq = null;
          env.causalResumeAckSeen = false;
        }
      } else if (env.ownArmEdgeSeq !== null && env.wireAck !== null && env.wireAck >= env.ownArmEdgeSeq) {
        env.ownArmEdgeSeq = null;
        edgeConfirmedThisFrame = true;
      }
      if (
        env.attemptFirstEnableSeq !== null &&
        env.wireAck !== null &&
        env.wireAck >= env.attemptFirstEnableSeq
      ) {
        env.causalResumeAckSeen = true;
      }
      if (
        (mode === "fault" || mode === "idle") &&
        env.ownUnackedEnableSeq === null &&
        !env.ownEnableUnresolved &&
        (env.wireAck !== null || env.wireSyncAck !== null)
      ) {
        env.ownEnableEpoch = null;
      }
      const oraclePreArmNow =
        (env.ownArmEdgeSeq !== null && (env.wireAck === null || env.wireAck < env.ownArmEdgeSeq)) ||
        (env.ownUnackedEnableSeq !== null && (env.wireAck === null || env.wireAck < env.ownUnackedEnableSeq));
      if (env.wireAck === null && env.wireSyncAck === null) env.sawDriverAck = false;
      else if (!oraclePreArmNow) env.sawDriverAck = true;
    } else {
      // NEON-R37-1 + CARBON-R37-2 V4: strictly causal post-epoch ack/sync_ack retires prior-epoch
      // ownEnableUnresolved even during a grace-period viewer Disarm (no postEpochArmedToIdle bypass!).
      const postEpochAck =
        env.ownEnableEpoch !== null &&
        driver_epoch > env.ownEnableEpoch &&
        (env.wireAck !== null || env.wireSyncAck !== null);
      if (postEpochAck) {
        env.ownUnackedEnableSeq = null;
        env.ownArmEdgeSeq = null;
        env.ownEnableEpoch = null;
        env.ownEnableUnresolved = false;
        env.syncAfterEnable = null;
      }
    }
    const oracleEdgeSeq = env.ownArmEdgeSeq ?? env.attemptFirstEnableSeq;
    const oraclePreArm =
      mode !== "fault" &&
      oracleEdgeSeq !== null &&
      (env.wireAck !== null ? env.wireAck < oracleEdgeSeq : !env.causalResumeAckSeen);
    if (!oraclePreArm && !env.localDisarmPending && (env.syncAfterEnable === null || edgeConfirmedThisFrame)) {
      env.prevArmedConfirmed = mode === "active" || mode === "holding";
    }
    env.prevTelMode = mode;
  }

  function applyAction(env, action, trace = "", verify = true) {
    const s = window.dog1.state;
    const prev = verify ? snapshot() : null;
    const cmdStart = sentControl.length;
    const syncStart = sentSync.length;
    const label = verify ? (trace ? `${trace}->${action}` : action) : "";
    const beforeDemotedU = s.demotedUnconfirmed;
    const beforeAwaiting = verify && s.awaitingSync ? { ...s.awaitingSync } : null;
    const beforePrior = s.priorLinkPowerRisk ? { ...s.priorLinkPowerRisk } : null;
    // Ground-truth client intent: whether THIS client actually emitted an enable:true on the wire
    // whose outcome has not yet been causally resolved (independent of main.js internal latches!).
    const ownEnableUnresolvedBefore = env.ownEnableUnresolved;

    switch (action) {
      case "arm":
        if (!el("arm").disabled) {
          env.attemptFirstEnableSeq = null;
          env.causalResumeAckSeen = false;
          el("arm").click();
        }
        break;
      case "tick1":
        nowMs += 50;
        tickCommands(1);
        tickUi();
        break;
      case "tick3":
        for (let i = 0; i < 3; i += 1) {
          nowMs += 50;
          tickCommands(1);
        }
        tickUi();
        break;
      case "timeout":
        nowMs += LIMITS.arm_confirm_ms + 50;
        tickCommands(1);
        tickUi();
        break;
      case "lagIdleNull":
        if (env.ws.readyState === FakeWS.OPEN) {
          nowMs += 20;
          emitTel(env, "idle", { ack: null, sync_ack: null });
          if (verify) {
            // NEON-R37-1: Non-causal Idle(ack:null) on demoted viewer MUST NEVER clear power risk regardless of prevMode!
            if (!prev.isDriver && beforeDemotedU) {
              assert.equal(s.unconfirmedPowerRisk, true, `BFS(${label}): lagIdleNull cleared viewer power risk`);
              assert.equal(s.demotedUnconfirmed, true, `BFS(${label}): lagIdleNull cleared demotedUnconfirmed`);
            }
            // Non-causal Idle(ack:null) during awaitingSync MUST NEVER clear awaitingSync!
            if (beforeAwaiting !== null) {
              assert.notEqual(s.awaitingSync, null, `BFS(${label}): lagIdleNull cleared awaitingSync`);
            }
            // CARBON-R43-1: Confirmed armed -> Idle(ack:null) outside pre-arm must disarm arm.state!
            if (
              prev.isDriver &&
              (prev.lastConfirmedMode === "active" || prev.lastConfirmedMode === "holding") &&
              !prev.localDisarmPending &&
              !prev.hadAwaitingSync &&
              (prev.armStartSeq === null || prev.armConfirmedAck)
            ) {
              assert.equal(window.dog1.arm.state, "off", `BFS(${label}): confirmed-${prev.lastConfirmedMode}->Idle(ack:null) left arm.state=${window.dog1.arm.state}`);
            }
          }
        }
        break;
      case "lagIdlePreAck":
        if (env.ws.readyState === FakeWS.OPEN) {
          // Respect FIFO Bridge._cmd_acked monotonicity and post-reset quarantine floors (OPUS-R40-1).
          const upper = s.armStartSeq !== null && s.armStartSeq > 1
            ? s.armStartSeq - 1
            : (s.unconfirmedPowerSeq !== null && s.unconfirmedPowerSeq > 1 ? s.unconfirmedPowerSeq - 1 : 1);
          const preSeq = env.maxWireAck !== null ? Math.max(env.maxWireAck, upper) : upper;
          if ((s.cmdSeq === 0 || preSeq <= s.cmdSeq) && (!env.isDriver || preSeq > env.cmdAckFloor)) {
            nowMs += 20;
            emitTel(env, "idle", { ack: preSeq, sync_ack: env.wireSyncAck });
            if (verify && !prev.isDriver && beforeDemotedU && beforePrior && beforePrior.driverEpoch !== null && env.epoch <= beforePrior.driverEpoch) {
              assert.equal(s.unconfirmedPowerRisk, true, `BFS(${label}): same-epoch lagIdlePreAck cleared viewer power risk`);
            }
          }
        }
        break;
      case "lagHoldingNull":
        // Serial link loss + reopen (Bridge._lost -> _try_reopen -> _reset_acks(link_reset=True))
        // clears both acks at unchanged driver_epoch while Teensy drops Active -> Holding after
        // COMMAND_TIMEOUT_MS (300 ms < 500 ms reconnect_s, OPUS-R40-1). emitTel raises channel floors.
        if (env.ws.readyState === FakeWS.OPEN) {
          nowMs += 20;
          emitTel(env, "holding", { ack: null, sync_ack: null });
          if (verify && beforeAwaiting?.requireSync) {
            assert.notEqual(s.awaitingSync, null, `BFS(${label}): lagHoldingNull cleared requireSync awaitingSync`);
          }
        }
        break;
      case "causalIdleAck":
        if (env.ws.readyState === FakeWS.OPEN && s.cmdSeq > 0) {
          const ackVal = s.armConfirm?.cmdSeq ?? s.awaitingSync?.cmdSeq ?? s.localDisarmSeq ?? s.cmdSeq;
          if (!env.isDriver || ackVal > env.cmdAckFloor) {
            nowMs += 20;
            emitTel(env, "idle", { ack: ackVal, sync_ack: env.wireSyncAck });
          }
        }
        break;
      case "causalIdleSync":
        if (env.ws.readyState === FakeWS.OPEN && s.syncSeq > 0 && (!env.isDriver || s.syncSeq > env.syncAckFloor)) {
          nowMs += 20;
          emitTel(env, "idle", { ack: env.wireAck, sync_ack: s.syncSeq });
        }
        break;
      case "causalActiveSyncOldAck":
        if (env.ws.readyState === FakeWS.OPEN && s.syncSeq > 0 && (!env.isDriver || s.syncSeq > env.syncAckFloor)) {
          nowMs += 20;
          let oldAck = s.armStartSeq !== null && s.armStartSeq > 1
            ? (env.wireAck !== null ? Math.max(env.wireAck, s.armStartSeq - 1) : s.armStartSeq - 1)
            : env.wireAck;
          if (env.isDriver && oldAck !== null && oldAck <= env.cmdAckFloor) {
            oldAck = env.wireAck;
          }
          emitTel(env, "active", { ack: oldAck, sync_ack: s.syncSeq });
        }
        break;
      case "causalActiveEdgeAck":
      case "causalHoldingEdgeAck":
        if (env.ws.readyState === FakeWS.OPEN && env.isDriver && s.cmdSeq > 0) {
          const edgeAck = [s.awaitingSync?.cmdSeq, s.armConfirm?.cmdSeq, s.armFirstSeq].find(
            (v) => v !== null && v !== undefined && v < s.cmdSeq,
          ) ?? null;
          if (
            edgeAck !== null &&
            edgeAck > env.cmdAckFloor &&
            (env.maxWireAck === null || edgeAck >= env.maxWireAck)
          ) {
            nowMs += 20;
            emitTel(env, action === "causalActiveEdgeAck" ? "active" : "holding", {
              ack: edgeAck,
              sync_ack: env.wireSyncAck,
            });
          }
        }
        break;
      case "causalActiveAck":
        if (env.ws.readyState === FakeWS.OPEN && s.cmdSeq > 0 && (!env.isDriver || s.cmdSeq > env.cmdAckFloor)) {
          nowMs += 20;
          emitTel(env, "active", { ack: s.cmdSeq, sync_ack: env.wireSyncAck });
        }
        break;
      case "causalHoldingAck":
        if (env.ws.readyState === FakeWS.OPEN && s.cmdSeq > 0 && (!env.isDriver || s.cmdSeq > env.cmdAckFloor)) {
          nowMs += 20;
          emitTel(env, "holding", { ack: s.cmdSeq, sync_ack: env.wireSyncAck });
        }
        break;
      case "fault":
        if (env.ws.readyState === FakeWS.OPEN) {
          nowMs += 20;
          emitTel(env, "fault", { ack: env.wireAck, sync_ack: env.wireSyncAck });
          if (
            env.isDriver &&
            s.localDisarmPending &&
            !env.ownEnableUnresolved &&
            env.ownUnackedEnableSeq === null &&
            (env.wireAck !== null || env.wireSyncAck !== null)
          ) {
            assert.equal(s.unconfirmedPowerRisk, false, `BFS(${label}): causal driver Fault during localDisarmPending left unconfirmedPowerRisk`);
            assert.equal(s.unconfirmedPowerSeq, null, `BFS(${label}): causal driver Fault during localDisarmPending left unconfirmedPowerSeq`);
            assert.equal(s.unconfirmedPowerEpoch, null, `BFS(${label}): causal driver Fault during localDisarmPending left unconfirmedPowerEpoch`);
            assert.equal(s.priorLinkPowerRisk, null, `BFS(${label}): causal driver Fault during localDisarmPending left priorLinkPowerRisk`);
            assert.equal(env.ownEnableEpoch, null, `BFS(${label}): causal driver Fault during localDisarmPending left oracle ownEnableEpoch`);
          }
        }
        break;
      case "clearFault":
        if (!el("clear-fault").disabled) {
          env.clearFaultRemaining = 5;
          el("clear-fault").click();
        }
        break;
      case "demote":
        if (env.ws.readyState === FakeWS.OPEN && s.link?.driver) {
          env.clearFaultRemaining = 0;
          env.epoch += 1;
          env.wireAck = null;
          env.maxWireAck = null;
          env.wireSyncAck = null;
          env.maxSyncAckEver = null;
          env.cmdAckFloor = 0;
          env.syncAckFloor = 0;
          env.preResetCmdSeq = 0;
          env.isDriver = false;
          env.wirePrevEnable = false;
          env.wirePrevResume = false;
          env.ownUnackedEnableSeq = null;
          env.ownArmEdgeSeq = null;
          env.attemptFirstEnableSeq = null;
          env.causalResumeAckSeen = false;
          env.prevArmedConfirmed = false;
          env.localDisarmPending = false;
          env.localDisarmSeq = null;
          env.sawDriverAck = false;
          env.syncAfterEnable = null;
          env.ws.dispatchEvent(new MessageEvent("message", {
            data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: env.epoch, demoted: true, source: "sim" }),
          }));
          if (verify) {
            if (ownEnableUnresolvedBefore) {
              assert.equal(s.demotedUnconfirmed, true, `BFS(${label}): demote dropped demotedUnconfirmed with unresolved wire enable:true`);
            } else {
              assert.equal(s.demotedUnconfirmed, false, `BFS(${label}): demote fabricated demotedUnconfirmed with zero unresolved enable:true`);
              assert.equal(s.unconfirmedPowerEpoch, null, `BFS(${label}): demote kept stale unconfirmedPowerEpoch`);
              assert.equal(s.unconfirmedPowerBridgeId, null, `BFS(${label}): demote kept stale unconfirmedPowerBridgeId`);
            }
            if (!ownEnableUnresolvedBefore && prev.telMode === "fault" && !prev.unconfirmedPowerRisk) {
              assert.equal(s.demotedUnconfirmed, false, `BFS(${label}): demote after causal Fault fabricated demotedUnconfirmed`);
              assert.equal(s.unconfirmedPowerRisk, false, `BFS(${label}): demote after causal Fault left unconfirmedPowerRisk`);
            }
          }
        }
        break;
      case "bystanderHello":
        if (env.ws.readyState === FakeWS.OPEN && !env.isDriver) {
          env.ws.dispatchEvent(new MessageEvent("message", {
            data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: env.epoch, demoted: false, source: "sim" }),
          }));
          if (!beforeDemotedU && !beforePrior?.unconfirmedArm) {
            assert.equal(s.demotedUnconfirmed, false, `BFS(${label}): bystanderHello falsely latched demotedUnconfirmed`);
          }
        }
        break;
      case "graceRejectHello":
        if (env.ws.readyState === FakeWS.OPEN && !env.isDriver && env.localDisarmPending) {
          const beforeTel = s.telemetry;
          const hadFaultTel = beforeTel?.mode === "fault";
          const hadCausalIdleTel = Boolean(
            beforeTel !== null &&
            beforeTel.mode === "idle" &&
            ((Number.isSafeInteger(beforeTel.ack) && beforeTel.ack > 0) ||
              (Number.isSafeInteger(beforeTel.sync_ack) && beforeTel.sync_ack > 0)) &&
            Number.isSafeInteger(beforeTel.driver_epoch) &&
            beforeTel.driver_epoch >= env.epoch,
          );
          env.localDisarmPending = false;
          env.localDisarmSeq = null;
          if (hadFaultTel) {
            env.ownUnackedEnableSeq = null;
            env.ownArmEdgeSeq = null;
            env.ownEnableEpoch = null;
            env.ownEnableUnresolved = false;
            env.syncAfterEnable = null;
          }
          env.ws.dispatchEvent(new MessageEvent("message", {
            data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: env.epoch, demoted: true, source: "sim" }),
          }));
          assert.equal(s.localDisarmPending, false, `BFS(${label}): graceRejectHello left localDisarmPending`);
          if (hadFaultTel) {
            assert.equal(s.unconfirmedPowerRisk, false, `BFS(${label}): graceRejectHello on Fault kept unconfirmedPowerRisk`);
            assert.equal(s.demotedUnconfirmed, false, `BFS(${label}): graceRejectHello on Fault kept demotedUnconfirmed`);
            assert.equal(s.priorLinkPowerRisk, null, `BFS(${label}): graceRejectHello on Fault kept priorLinkPowerRisk`);
            assert.equal(el("drive-readout").textContent, "disarmed", `BFS(${label}): stale readout after graceRejectHello on Fault`);
          } else if (hadCausalIdleTel && !beforeDemotedU && !beforePrior?.unconfirmedArm) {
            assert.equal(s.unconfirmedPowerRisk, false, `BFS(${label}): graceRejectHello kept stale unconfirmedPowerRisk`);
            assert.equal(s.priorLinkPowerRisk, null, `BFS(${label}): graceRejectHello kept stale priorLinkPowerRisk`);
            assert.equal(el("drive-readout").textContent, "disarmed", `BFS(${label}): stale readout after graceRejectHello`);
          }
        }
        break;
      case "postEpochCausalIdle":
        if (
          env.ws.readyState === FakeWS.OPEN &&
          !env.isDriver &&
          (env.ownEnableEpoch === null || env.epoch > env.ownEnableEpoch) &&
          (beforePrior === null || beforePrior.driverEpoch === null || env.epoch > beforePrior.driverEpoch)
        ) {
          nowMs += 20;
          emitTel(env, "idle", { ack: 1, sync_ack: null, driver_epoch: env.epoch });
          assert.equal(s.demotedUnconfirmed, false, `BFS(${label}): postEpochCausalIdle failed to clear demotedUnconfirmed`);
          if (!s.localDisarmPending) {
            assert.equal(s.unconfirmedPowerRisk, false, `BFS(${label}): postEpochCausalIdle failed to clear viewer power risk`);
            assert.equal(s.priorLinkPowerRisk, null, `BFS(${label}): postEpochCausalIdle left priorLinkPowerRisk`);
            assert.equal(el("drive-readout").textContent, "disarmed", `BFS(${label}): stale readout after postEpochCausalIdle`);
          }
        }
        break;
      case "disarm":
        if (env.ws.readyState === FakeWS.OPEN) {
          const wasPending = env.localDisarmPending && env.isDriver;
          // OPUS-R39-1 / NEON-R45-3 / CARBON-R45-2 / NEON-R47-2: mirror disarmNow() prime-implicant preconditions
          // and preserve the first localDisarmSeq on repeat driver presses.
          const needsCausal =
            !env.isDriver ||
            env.ownEnableUnresolved ||
            env.prevTelMode === null ||
            env.prevTelMode === "active" ||
            env.prevTelMode === "holding" ||
            window.dog1.arm.state !== "off" ||
            s.armUnconfirmed ||
            s.unconfirmedPowerRisk;
          if (!wasPending && needsCausal) {
            env.localDisarmPending = true;
            env.localDisarmSeq = null;
          }
        }
        env.clearFaultRemaining = 0;
        env.attemptFirstEnableSeq = null;
        env.causalResumeAckSeen = false;
        el("disarm").click();
        break;
      case "reconnectDriver": {
        env.epoch += 1;
        env.clearFaultRemaining = 0;
        env.wireAck = null;
        env.maxWireAck = null;
        env.wireSyncAck = null;
        env.maxSyncAckEver = null;
        env.cmdAckFloor = 0;
        env.syncAckFloor = 0;
        env.preResetCmdSeq = 0;
        env.cmdBase = sentControl.length;
        env.syncBase = sentSync.length;
        env.isDriver = true;
        env.wirePrevEnable = false;
        env.wirePrevResume = false;
        env.ownUnackedEnableSeq = null;
        env.ownArmEdgeSeq = null;
        env.attemptFirstEnableSeq = null;
        env.causalResumeAckSeen = false;
        env.syncAfterEnable = null;
        env.prevTelMode = null;
        env.prevArmedConfirmed = false;
        env.sawDriverAck = false;
        env.localDisarmPending = false;
        env.localDisarmSeq = null;
        el("connect").click();
        env.ws = latestControlWS();
        env.ws.readyState = FakeWS.OPEN;
        env.ws.dispatchEvent(new Event("open"));
        env.ws.dispatchEvent(new MessageEvent("message", {
          data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: env.epoch, demoted: false, source: "sim" }),
        }));
        if (ownEnableUnresolvedBefore) {
          assert.notEqual(s.awaitingSync, null, `BFS(${label}): reconnectDriver skipped awaitingSync with unresolved wire enable:true`);
          assert.equal(s.priorLinkPowerRisk?.unconfirmedArm, true, `BFS(${label}): reconnectDriver dropped unconfirmedArm`);
        } else {
          assert.equal(s.priorLinkPowerRisk?.unconfirmedArm ?? false, false, `BFS(${label}): reconnectDriver fabricated unconfirmedArm with zero unresolved enable:true`);
          assert.equal(s.awaitingSync, null, `BFS(${label}): reconnectDriver armed unnecessary awaitingSync`);
        }
        break;
      }
      case "reconnectViewerSameEpoch": {
        env.isDriver = false;
        env.clearFaultRemaining = 0;
        env.wireAck = null;
        env.maxWireAck = null;
        env.wireSyncAck = null;
        env.maxSyncAckEver = null;
        env.cmdAckFloor = 0;
        env.syncAckFloor = 0;
        env.preResetCmdSeq = 0;
        env.cmdBase = sentControl.length;
        env.syncBase = sentSync.length;
        env.wirePrevEnable = false;
        env.wirePrevResume = false;
        env.ownUnackedEnableSeq = null;
        env.ownArmEdgeSeq = null;
        env.attemptFirstEnableSeq = null;
        env.causalResumeAckSeen = false;
        env.syncAfterEnable = null;
        env.prevTelMode = null;
        env.prevArmedConfirmed = false;
        env.sawDriverAck = false;
        env.localDisarmPending = false;
        env.localDisarmSeq = null;
        el("connect").click();
        env.ws = latestControlWS();
        env.ws.readyState = FakeWS.OPEN;
        env.ws.dispatchEvent(new Event("open"));
        env.ws.dispatchEvent(new MessageEvent("message", {
          data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: env.epoch, demoted: false, source: "sim" }),
        }));
        if (ownEnableUnresolvedBefore) {
          assert.equal(s.demotedUnconfirmed, true, `BFS(${label}): reconnectViewerSameEpoch skipped demotedUnconfirmed with unresolved wire enable:true`);
        } else {
          assert.equal(s.priorLinkPowerRisk?.unconfirmedArm ?? false, false, `BFS(${label}): reconnectViewerSameEpoch fabricated unconfirmedArm with zero unresolved enable:true`);
          assert.equal(s.demotedUnconfirmed, false, `BFS(${label}): reconnectViewerSameEpoch fabricated demotedUnconfirmed`);
        }
        break;
      }
      case "close":
        if (env.ws.readyState === FakeWS.OPEN) {
          env.isDriver = false;
          env.clearFaultRemaining = 0;
          env.maxSyncAckEver = null;
          env.cmdAckFloor = 0;
          env.syncAckFloor = 0;
          env.preResetCmdSeq = 0;
          env.wirePrevEnable = false;
          env.wirePrevResume = false;
          env.ownUnackedEnableSeq = null;
          env.ownArmEdgeSeq = null;
          env.attemptFirstEnableSeq = null;
          env.causalResumeAckSeen = false;
          env.prevArmedConfirmed = false;
          env.sawDriverAck = false;
          env.localDisarmPending = false;
          env.localDisarmSeq = null;
          env.syncAfterEnable = null;
          env.ws.readyState = 3;
          env.ws.dispatchEvent(new Event("close"));
        }
        break;
    }

    recordWireSends(env, cmdStart, syncStart);
    if (verify) {
      const newCmds = sentControl.slice(cmdStart);
      // NEON-R43-2: Causal driver Idle during localDisarmPending mirrors Fault by clearing power risk
      // when zero own enable:true commands remain unresolved on the wire.
      if (
        (action === "causalIdleAck" || action === "causalIdleSync" || action === "lagIdlePreAck") &&
        env.isDriver &&
        s.localDisarmPending &&
        s.telemetry?.mode === "idle" &&
        !env.ownEnableUnresolved &&
        env.ownUnackedEnableSeq === null &&
        (env.wireAck !== null || env.wireSyncAck !== null)
      ) {
        assert.equal(s.unconfirmedPowerRisk, false, `BFS(${label}): causal driver Idle during localDisarmPending left unconfirmedPowerRisk`);
        assert.equal(s.unconfirmedPowerSeq, null, `BFS(${label}): causal driver Idle during localDisarmPending left unconfirmedPowerSeq`);
        assert.equal(s.unconfirmedPowerEpoch, null, `BFS(${label}): causal driver Idle during localDisarmPending left unconfirmedPowerEpoch`);
        assert.equal(s.priorLinkPowerRisk, null, `BFS(${label}): causal driver Idle during localDisarmPending left priorLinkPowerRisk`);
        assert.equal(env.ownEnableEpoch, null, `BFS(${label}): causal driver Idle during localDisarmPending left oracle ownEnableEpoch`);
      }
      checkUniversalInvariants(`BFS(${label})`, newCmds, prev, action === "disarm", env, sentSync.slice(syncStart));
    }
  }

  function relSeq(seq, ref) {
    if (seq === null) return "null";
    if (ref === null) return "unacked";
    return ref < seq ? "lt" : "ge";
  }
  function relEpoch(ep, cur) {
    if (ep === null) return "null";
    if (cur === null) return "set";
    return ep < cur ? "lt" : (ep === cur ? "eq" : "gt");
  }

  const powPreSeen = new Map();
  const powPreDiffKeys = new Set();

  function abstractKey(env = null, recordPowPre = false) {
    const s = window.dog1.state;
    const telAck = s.telemetry?.ack ?? null;
    const curEpoch = env ? env.epoch : (s.hello?.driver_epoch ?? null);
    const preAckUpper = s.armStartSeq !== null && s.armStartSeq > 1
      ? s.armStartSeq - 1
      : (s.unconfirmedPowerSeq !== null && s.unconfirmedPowerSeq > 1 ? s.unconfirmedPowerSeq - 1 : 1);
    const ackRel = s.unconfirmedPowerSeq === null
      ? "null"
      : `${relSeq(s.unconfirmedPowerSeq, telAck)}:${s.unconfirmedPowerSeq <= preAckUpper ? "lePre" : "gtPre"}`;
    const armPhase = window.dog1.arm.state === "arming"
      ? (window.dog1.arm.count < window.dog1.arm.low ? "arming:lt" : "arming:eq")
      : (window.dog1.arm.state === "resuming"
        ? `resuming:${window.dog1.arm.count}:${window.dog1.arm.resumeHigh}`
        : window.dog1.arm.state);
    const disarmSeqRel = s.localDisarmSeq === null
      ? "null"
      : `${relSeq(s.localDisarmSeq, telAck)}:${s.localDisarmSeq <= preAckUpper ? "lePre" : "gtPre"}`;
    const parts = [
      Boolean(s.link?.connected) ? 1 : 0,
      Boolean(s.link?.driver) ? 1 : 0,
      s.gait === "joint" ? 1 : 0,
      armPhase,
      s.telemetry?.mode ?? "null",
      s.lastConfirmedMode ?? "null",
      s.armConfirm ? s.armConfirm.pendingMode : "none",
      s.awaitingSync ? `${s.awaitingSync.pendingMode}:${s.awaitingSync.requireSync ? 1 : 0}:${s.awaitingSync.cmdSeq !== null ? 1 : 0}` : "none",
      s.armUnconfirmed ? 1 : 0,
      s.unconfirmedPowerRisk ? 1 : 0,
      ackRel,
      relSeq(s.powerArmEdgeSeq, telAck),
      relSeq(s.powerSyncSeq, s.telemetry?.sync_ack ?? null),
      relEpoch(s.unconfirmedPowerEpoch, curEpoch),
      s.demotedUnconfirmed ? 1 : 0,
      s.priorLinkPowerRisk
        ? `${s.priorLinkPowerRisk.label ?? "null"}:${s.priorLinkPowerRisk.unconfirmedArm ? 1 : 0}:${relEpoch(s.priorLinkPowerRisk.driverEpoch ?? null, curEpoch)}`
        : "none",
      s.localDisarmPending ? 1 : 0,
      disarmSeqRel,
      s.allowDisarmSend ? 1 : 0,
      s.armStartSeq !== null ? `${relSeq(s.armStartSeq, telAck)}:${s.armStartSeq > 1 ? "gt1" : "1"}` : "null",
      s.armFirstSeq !== null ? `${relSeq(s.armFirstSeq, telAck)}:${s.armStartSeq !== null && s.armFirstSeq < s.armStartSeq ? "ltStart" : "eqStart"}` : "null",
      s.armConfirmedAck ? 1 : 0,
      s.sawDriverAck ? 1 : 0,
      s.clearFault,
      Boolean(s.lastCommand?.enable) ? 1 : 0,
      Boolean(s.lastCommand?.resume) ? 1 : 0,
      s.cmdSeq > 0 ? 1 : 0,
      s.syncSeq > 0 ? 1 : 0,
      telAck !== null ? 1 : 0,
      (s.telemetry?.sync_ack ?? null) !== null ? 1 : 0,
      (Boolean(s.link?.connected) && s.telemetry !== null) ? Math.min(nowMs - s.telemetryAt, 500) : -1,
      relEpoch(s.telemetry?.driver_epoch ?? null, curEpoch),
      s.armNotice,
      s.armConfirm !== null ? Math.min(nowMs - s.armConfirm.sinceAt, LIMITS.arm_confirm_ms) : -1,
      s.awaitingSync !== null ? Math.min(nowMs - s.awaitingSync.sentAt, 250) : -1,
      s.readoutCommand !== null ? 1 : 0,
    ];
    if (env) {
      const envDisarmRel = env.localDisarmSeq === null
        ? "null"
        : `${relSeq(env.localDisarmSeq, env.wireAck)}:${env.localDisarmSeq <= preAckUpper ? "lePre" : "gtPre"}:${env.localDisarmSeq === s.localDisarmSeq ? "same" : "diff"}`;
      const envArmEdgeRel = env.ownArmEdgeSeq === null
        ? "null"
        : `${relSeq(env.ownArmEdgeSeq, env.wireAck)}:${env.ownArmEdgeSeq <= preAckUpper ? "lePre" : "gtPre"}:${env.ownUnackedEnableSeq !== null && env.ownArmEdgeSeq < env.ownUnackedEnableSeq ? "ltUnacked" : "eqUnacked"}`;
      const pf = env.isDriver ? pfloor(env) : { cmdFloor: 0, syncFloor: 0 };
      const idleAckVal = s.armConfirm?.cmdSeq ?? s.awaitingSync?.cmdSeq ?? s.localDisarmSeq ?? s.cmdSeq;
      const preSeq = env.maxWireAck !== null ? Math.max(env.maxWireAck, preAckUpper) : preAckUpper;
      const powPreUpper = s.unconfirmedPowerSeq !== null && s.unconfirmedPowerSeq > 1
        ? s.unconfirmedPowerSeq - 1
        : 1;
      const powPreSeq = env.maxWireAck !== null ? Math.max(env.maxWireAck, powPreUpper) : powPreUpper;
      const fallbackPreSeq = env.maxWireAck !== null ? env.maxWireAck : 1;
      const lastCmdOrd = sentControl.length > env.cmdBase ? sentControl[sentControl.length - 1].__ord : -1;
      const lastSyncOrd = sentSync.length > env.syncBase ? sentSync[sentSync.length - 1].__ord : -1;
      let maxCmdBeforeSync = 0;
      if (env.isDriver && lastSyncOrd >= 0) {
        for (let i = sentControl.length - 1; i >= env.cmdBase; i -= 1) {
          if (sentControl[i].__ord < lastSyncOrd) {
            maxCmdBeforeSync = sentControl[i].seq;
            break;
          }
        }
      }
      const syncAfterCmd = (seq) => (
        maxCmdBeforeSync > 0 && seq !== null && seq !== undefined && seq > 0 && seq <= maxCmdBeforeSync ? 1 : 0
      );
      // NEON-R48-1 / CARBON-R48-1 / OPUS-R48-1: close all sequence/order quotient splits via
      // (a) full per-candidate relational signatures over [awaitingSync.cmdSeq, armConfirm.cmdSeq, armFirstSeq]
      //     (including candidates currently === s.cmdSeq),
      // (b) powPreUpper/preAckUpper/idleAckVal order vs each edge candidate,
      // (c) wire-order syncAfterCmd(...) for idleAckVal, preSeq, powPreSeq, edge candidates, and
      //     tier-3 fallbackPreSeq (maxWireAck ?? 1) exposed when Fault/Idle clears armStartSeq & unconfirmedPowerSeq.
      const edgeCandSig = (v) => {
        if (!env.isDriver || v === null || v === undefined) return "n";
        return `${v < s.cmdSeq ? 1 : 0}${v > env.cmdAckFloor ? 1 : 0}${v > pf.cmdFloor ? 1 : 0}${env.maxWireAck === null || v >= env.maxWireAck ? 1 : 0}${preAckUpper > v ? 1 : 0}${powPreUpper > v ? 1 : 0}${idleAckVal > v ? 1 : 0}${syncAfterCmd(v)}`;
      };
      parts.push(
        env.ownEnableUnresolved ? 1 : 0,
        relEpoch(env.ownEnableEpoch, env.epoch),
        relSeq(env.syncAfterEnable, env.wireSyncAck),
        env.localDisarmPending ? 1 : 0,
        envDisarmRel,
        env.prevArmedConfirmed ? 1 : 0,
        env.sawDriverAck ? 1 : 0,
        env.prevTelMode ?? "null",
        env.wirePrevEnable ? 1 : 0,
        env.wirePrevResume ? 1 : 0,
        env.maxWireAck !== null ? 1 : 0,
        env.isDriver && s.cmdSeq > env.cmdAckFloor ? 1 : 0,
        env.isDriver && idleAckVal > env.cmdAckFloor ? 1 : 0,
        env.isDriver && s.syncSeq > env.syncAckFloor ? 1 : 0,
        env.isDriver && s.cmdSeq > pf.cmdFloor ? 1 : 0,
        env.isDriver && s.syncSeq > pf.syncFloor ? 1 : 0,
        env.isDriver && s.cmdSeq > preSeq ? 1 : 0,
        env.isDriver && preSeq > env.cmdAckFloor ? 1 : 0,
        env.isDriver && preSeq > pf.cmdFloor ? 1 : 0,
        // CARBON-R41-1 / OPUS-R42-2 / R44 / OPUS-R46-1: powPreSeq > pf.cmdFloor keeps post-reopen
        // Holding->Arm->Idle(ack<unconfirmedPowerSeq) pause edges unpruned; Part A directly tracks
        // powPreDiffKeys and powPreSeen below to verify both powPreDiffStates and 0 additional splits.
        env.isDriver && powPreSeq > pf.cmdFloor ? 1 : 0,
        env.isDriver && s.cmdSeq > idleAckVal ? 1 : 0,
        env.isDriver && lastSyncOrd > lastCmdOrd ? 1 : 0,
        syncAfterCmd(idleAckVal),
        syncAfterCmd(preSeq),
        syncAfterCmd(powPreSeq),
        env.isDriver && fallbackPreSeq > env.cmdAckFloor ? 1 : 0,
        env.isDriver && fallbackPreSeq > pf.cmdFloor ? 1 : 0,
        env.isDriver && s.cmdSeq > fallbackPreSeq ? 1 : 0,
        syncAfterCmd(fallbackPreSeq),
        relSeq(env.ownUnackedEnableSeq, env.wireAck),
        envArmEdgeRel,
        env.causalResumeAckSeen ? 1 : 0,
        relSeq(env.attemptFirstEnableSeq, env.wireAck),
        edgeCandSig(s.awaitingSync?.cmdSeq ?? null),
        edgeCandSig(s.armConfirm?.cmdSeq ?? null),
        edgeCandSig(s.armFirstSeq ?? null),
      );
      const key = parts.join("|");
      if (recordPowPre) {
        const powPreAboveAckFloor = env.isDriver && powPreSeq > env.cmdAckFloor;
        const powPreAbovePostResetFloor = env.isDriver && powPreSeq > pf.cmdFloor;
        powPreSeen.set(key, (powPreSeen.get(key) ?? 0) | (powPreAboveAckFloor ? 2 : 1));
        if (powPreAboveAckFloor !== powPreAbovePostResetFloor) powPreDiffKeys.add(key);
      }
      return key;
    }
    return parts.join("|");
  }

  // OPUS-R39-1 explicit regression trace: arm -> disarm -> lagHoldingNull -> disarm ->
  // lagIdlePreAck -> arm -> tick3 -> fault must stay aligned between app and oracle with zero false failures.
  {
    const trace = ["arm", "disarm", "lagHoldingNull", "disarm", "lagIdlePreAck", "arm", "tick3", "fault"];
    const traceEnv = createSession(1990000);
    for (let i = 0; i < trace.length; i += 1) {
      applyAction(traceEnv, trace[i], trace.slice(0, i).join("->"));
    }
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(traceEnv.localDisarmPending, false);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(traceEnv.ownEnableUnresolved, false);
  }

  // NEON-R41-2 explicit symmetric FIFO quarantine trace: after causalActiveSyncOldAck -> lagHoldingNull,
  // all pre-sync commands (seq <= 3, sent before sync 1) must be quarantined <= env.cmdAckFloor.
  {
    const trace = ["arm", "tick3", "timeout", "causalActiveSyncOldAck", "lagHoldingNull"];
    const traceEnv = createSession(1992000);
    for (let i = 0; i < trace.length; i += 1) {
      applyAction(traceEnv, trace[i], trace.slice(0, i).join("->"));
    }
    assert.ok(traceEnv.syncAckFloor >= 1, `NEON-R41-2: expected syncAckFloor>=1, got ${traceEnv.syncAckFloor}`);
    assert.ok(
      traceEnv.cmdAckFloor >= 3,
      `NEON-R41-2: syncFloor->cmdFloor propagation failed to quarantine pre-sync cmds (cmdAckFloor=${traceEnv.cmdAckFloor})`,
    );
  }

  // CARBON-R41-1 explicit 7-step trace: post-reopen Holding(ack:null) -> Arm -> Idle(ack < unconfirmedPowerSeq)
  // must remain enabled above cmdAckFloor and pause cleanly behind awaitingSync (Block 5 leftArmed).
  {
    const trace = ["arm", "tick3", "causalActiveAck", "tick3", "lagHoldingNull", "arm", "lagIdlePreAck"];
    const traceEnv = createSession(1994000);
    for (let i = 0; i < trace.length; i += 1) {
      applyAction(traceEnv, trace[i], trace.slice(0, i).join("->"));
    }
    assert.equal(traceEnv.cmdAckFloor, 3);
    assert.equal(traceEnv.wireAck, 5);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, 6);
    assert.notEqual(window.dog1.state.awaitingSync, null, "CARBON-R41-1: post-reopen Idle(ack<unconfirmedPowerSeq) failed to pause behind awaitingSync");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
  }

  // OPUS-R47-1 explicit composite-tick3 trace: arm -> tick1 -> tick3 -> tick3 -> tick3 crosses the 500 ms
  // stale threshold on sub-tick 3 of the final tick3, sending a causal sync AFTER the last enable:true on the
  // FIFO wire and preserving awaitingSync.cmdSeq === 3 (pre-pause armConfirm.cmdSeq).
  {
    const trace = ["arm", "tick1", "tick3", "tick3", "tick3"];
    const traceEnv = createSession(1996000);
    let prePauseCmdSeq = null;
    for (let i = 0; i < trace.length; i += 1) {
      if (i === trace.length - 1) prePauseCmdSeq = window.dog1.state.armConfirm?.cmdSeq ?? null;
      applyAction(traceEnv, trace[i], trace.slice(0, i).join("->"));
    }
    assert.equal(prePauseCmdSeq, 3);
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.awaitingSync?.cmdSeq, 3);
    assert.equal(window.dog1.state.armNotice, "Arm not confirmed: telemetry lost");
    const lastEnable = sentControl.filter((c) => c.enable).at(-1);
    const pauseSync = sentSync.find((sy) => sy.seq === window.dog1.state.powerSyncSeq);
    assert.ok(lastEnable && pauseSync && pauseSync.__ord > lastEnable.__ord,
      "OPUS-R47-1: pause sync must strictly follow last enable:true on the wire");
  }

  // OPUS-R47-1 explicit P6 witness trace: Holding-resume armConfirm hits the fresh-telemetry arm_confirm_ms
  // (500 ms) deadline on causalActiveSyncOldAck and pauses cleanly into awaitingSync(pendingMode='holding', cmdSeq=3).
  {
    const trace = [
      "arm", "timeout", "lagHoldingNull", "arm", "tick3",
      "lagIdlePreAck", "causalIdleSync", "tick3", "tick3", "tick3", "causalActiveSyncOldAck",
    ];
    const traceEnv = createSession(1998000);
    for (let i = 0; i < trace.length; i += 1) {
      applyAction(traceEnv, trace[i], trace.slice(0, i).join("->"));
    }
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.armConfirm, null);
    assert.equal(window.dog1.state.awaitingSync?.pendingMode, "holding");
    assert.equal(window.dog1.state.awaitingSync?.cmdSeq, 3);
    assert.equal(window.dog1.state.armNotice, "Arm not confirmed: waiting for robot state");
    assert.ok(nowMs - window.dog1.state.telemetryAt < 500, "OPUS-R47-1: witness pause must occur on fresh telemetry");
  }

  function captureConcrete(env) {
    const s = window.dog1.state;
    const lk = s.link;
    return {
      nowMs,
      wireOrder,
      nextTimerId,
      sentControlLen: sentControl.length,
      sentSyncLen: sentSync.length,
      fakeSocketsLen: fakeSockets.length,
      intervals: new Map(intervals),
      env: { ...env },
      arm: {
        state: window.dog1.arm.state,
        count: window.dog1.arm.count,
        resumeHigh: window.dog1.arm.resumeHigh,
        low: window.dog1.arm.low,
      },
      link: lk,
      linkDriver: lk?.driver ?? false,
      linkSent: lk?.sent ?? 0,
      linkSyncSent: lk?.syncSent ?? 0,
      linkTimer: lk?.timer ?? null,
      linkControl: lk?.control ?? null,
      linkVideo: lk?.video ?? null,
      ctrlReady: lk?.control?.readyState ?? 0,
      vidReady: lk?.video?.readyState ?? 0,
      wsReady: env.ws.readyState,
      state: {
        ...s,
        hello: s.hello ? { ...s.hello } : null,
        telemetry: s.telemetry ? { ...s.telemetry } : null,
        armConfirm: s.armConfirm ? { ...s.armConfirm } : null,
        awaitingSync: s.awaitingSync ? { ...s.awaitingSync } : null,
        priorLinkPowerRisk: s.priorLinkPowerRisk ? { ...s.priorLinkPowerRisk } : null,
        lastCommand: s.lastCommand ? { ...s.lastCommand } : null,
        readoutCommand: s.readoutCommand ? { ...s.readoutCommand } : null,
        pad: { ...s.pad },
        keys: new Set(s.keys),
        joints: s.joints.slice(),
        sentJoints: s.sentJoints.slice(),
        blocked: s.blocked.slice(),
        legEdited: s.legEdited.slice(),
        armedLegEdited: s.armedLegEdited.slice(),
        frameSize: s.frameSize.slice(),
        padPrev: s.padPrev.slice(),
      },
      armDisabled: el("arm").disabled,
      cfDisabled: el("clear-fault").disabled,
      readout: el("drive-readout").textContent,
      linkStatus: el("link-status").textContent,
      linkStatusClass: el("link-status").className,
      videoStatus: el("video-status").textContent,
      gaitVal: el("gait").value,
      activeEl: fakeDoc.activeElement,
    };
  }
  function restoreConcrete(snap) {
    nowMs = snap.nowMs;
    wireOrder = snap.wireOrder;
    nextTimerId = snap.nextTimerId;
    sentControl.length = snap.sentControlLen;
    sentSync.length = snap.sentSyncLen;
    fakeSockets.length = snap.fakeSocketsLen;
    intervals.clear();
    for (const [k, v] of snap.intervals) intervals.set(k, v);
    const s = window.dog1.state;
    Object.assign(s, snap.state);
    s.hello = snap.state.hello ? { ...snap.state.hello } : null;
    s.telemetry = snap.state.telemetry ? { ...snap.state.telemetry } : null;
    s.armConfirm = snap.state.armConfirm ? { ...snap.state.armConfirm } : null;
    s.awaitingSync = snap.state.awaitingSync ? { ...snap.state.awaitingSync } : null;
    s.priorLinkPowerRisk = snap.state.priorLinkPowerRisk ? { ...snap.state.priorLinkPowerRisk } : null;
    s.lastCommand = snap.state.lastCommand ? { ...snap.state.lastCommand } : null;
    s.readoutCommand = snap.state.readoutCommand ? { ...snap.state.readoutCommand } : null;
    s.pad = { ...snap.state.pad };
    s.keys = new Set(snap.state.keys);
    s.joints = snap.state.joints.slice();
    s.sentJoints = snap.state.sentJoints.slice();
    s.blocked = snap.state.blocked.slice();
    s.legEdited = snap.state.legEdited.slice();
    s.armedLegEdited = snap.state.armedLegEdited.slice();
    s.frameSize = snap.state.frameSize.slice();
    s.padPrev = snap.state.padPrev.slice();
    s.link = snap.link;
    if (snap.link) {
      snap.link.driver = snap.linkDriver;
      snap.link.sent = snap.linkSent;
      snap.link.syncSent = snap.linkSyncSent;
      snap.link.timer = snap.linkTimer;
      snap.link.control = snap.linkControl;
      snap.link.video = snap.linkVideo;
      if (snap.linkControl) snap.linkControl.readyState = snap.ctrlReady;
      if (snap.linkVideo) snap.linkVideo.readyState = snap.vidReady;
    }
    window.dog1.arm.state = snap.arm.state;
    window.dog1.arm.count = snap.arm.count;
    window.dog1.arm.resumeHigh = snap.arm.resumeHigh;
    window.dog1.arm.low = snap.arm.low;
    el("arm").disabled = snap.armDisabled;
    el("clear-fault").disabled = snap.cfDisabled;
    el("drive-readout").textContent = snap.readout;
    el("link-status").textContent = snap.linkStatus;
    el("link-status").className = snap.linkStatusClass;
    el("video-status").textContent = snap.videoStatus;
    el("gait").value = snap.gaitVal;
    fakeDoc.activeElement = snap.activeEl;
    const env = { ...snap.env };
    env.ws.readyState = snap.wsReady;
    return env;
  }
  function obsSignature() {
    const s = window.dog1.state;
    return [
      el("drive-readout").textContent,
      el("arm").disabled ? 1 : 0,
      el("clear-fault").disabled ? 1 : 0,
      window.dog1.arm.state,
      window.dog1.arm.count,
      window.dog1.arm.resumeHigh,
      s.armNotice,
      s.readoutCommand ? 1 : 0,
    ].join("#");
  }

  const visited = new Set();
  const obsByKey = new Map();
  const transTable = new Map();
  const queue = [[]];
  const queueKeys = [];
  let qHead = 0;
  let bfsTransitions = 0;
  let nonSelfLoopTransitions = 0;
  let maxReachedDepth = 0;
  let postResetPreExistingCmdAcks = 0;
  let postResetPowPreEdges = 0;
  let postResetHoldingFaultEdges = 0;
  let holdingNullFaultEdges = 0;
  let freshArmConfirmExpiryEdges = 0;
  let clearFaultPulseCmds = 0;
  let clearFaultNonFaultResets = 0;
  let obsSplits = 0;
  let bfsBase = 2000000;
  const MAX_STATES = 400000;
  const MAX_DEPTH = 99;

  // Seed initial state.
  const initEnv = createSession(bfsBase);
  const initKey = abstractKey(initEnv, true);
  visited.add(initKey);
  obsByKey.set(initKey, obsSignature());
  queueKeys.push(initKey);

  while (qHead < queue.length && visited.size < MAX_STATES) {
    const srcKey = queueKeys[qHead];
    const path = queue[qHead++];
    if (path.length > maxReachedDepth) maxReachedDepth = path.length;
    if (path.length >= MAX_DEPTH) continue;
    const pathTrace = path.join("->");
    bfsBase += 2000;
    const baseEnv = createSession(bfsBase);
    for (let i = 0; i < path.length; i += 1) applyAction(baseEnv, path[i], "", false);
    const snap = captureConcrete(baseEnv);
    const outArr = new Array(ACTIONS.length);
    transTable.set(srcKey, outArr);
    for (let ai = 0; ai < ACTIONS.length; ai += 1) {
      const action = ACTIONS[ai];
      const env = restoreConcrete(snap);
      const preCmdFloor = env.cmdAckFloor;
      const preResetCmdSeq = env.preResetCmdSeq;
      const preWireAck = env.wireAck;
      const preWireSyncAck = env.wireSyncAck;
      const preTelMode = env.prevTelMode;
      const preArmStartNull = window.dog1.state.armStartSeq === null;
      const prePowSeq = window.dog1.state.unconfirmedPowerSeq;
      const preAwaitingNull = window.dog1.state.awaitingSync === null;
      const preArmConfirm = window.dog1.state.armConfirm ? { ...window.dog1.state.armConfirm } : null;
      const preClearFault = window.dog1.state.clearFault;
      const preSentControlLen = sentControl.length;
      applyAction(env, action, pathTrace, true);
      for (let ci = preSentControlLen; ci < sentControl.length; ci += 1) {
        if (sentControl[ci].clear_fault === true) clearFaultPulseCmds += 1;
      }
      if (preClearFault > 0 && window.dog1.state.clearFault === 0 && window.dog1.state.telemetry?.mode !== "fault") {
        clearFaultNonFaultResets += 1;
      }
      if (
        env.isDriver &&
        preCmdFloor > 0 &&
        preResetCmdSeq > preCmdFloor &&
        env.wireAck !== null &&
        env.wireAck > preCmdFloor &&
        env.wireAck <= preResetCmdSeq &&
        env.wireAck !== preWireAck
      ) {
        postResetPreExistingCmdAcks += 1;
      }
      if (
        action === "lagIdlePreAck" &&
        env.isDriver &&
        preCmdFloor > 0 &&
        preArmStartNull &&
        prePowSeq !== null &&
        preAwaitingNull &&
        env.wireAck !== null &&
        env.wireAck > preCmdFloor &&
        env.wireAck < prePowSeq &&
        window.dog1.state.awaitingSync !== null
      ) {
        postResetPowPreEdges += 1;
      }
      if (
        action === "fault" &&
        env.isDriver &&
        preTelMode === "holding" &&
        preWireAck === null &&
        preWireSyncAck === null &&
        env.wireAck === null &&
        env.wireSyncAck === null
      ) {
        holdingNullFaultEdges += 1;
        if (preCmdFloor > 0) postResetHoldingFaultEdges += 1;
      }
      if (
        preArmConfirm !== null &&
        preAwaitingNull &&
        window.dog1.state.awaitingSync !== null &&
        window.dog1.state.awaitingSync.pendingMode === preArmConfirm.pendingMode &&
        window.dog1.state.awaitingSync.cmdSeq === preArmConfirm.cmdSeq &&
        window.dog1.state.telemetry !== null &&
        nowMs - window.dog1.state.telemetryAt < 500 &&
        nowMs - preArmConfirm.sinceAt >= LIMITS.arm_confirm_ms &&
        window.dog1.state.armNotice === "Arm not confirmed: waiting for robot state"
      ) {
        freshArmConfirmExpiryEdges += 1;
      }
      bfsTransitions += 1;
      const key = abstractKey(env, true);
      outArr[ai] = key;
      const sig = obsSignature();
      const prevSig = obsByKey.get(key);
      if (prevSig === undefined) obsByKey.set(key, sig);
      else if (prevSig !== sig) obsSplits += 1;
      if (key !== srcKey) nonSelfLoopTransitions += 1;
      if (!visited.has(key)) {
        visited.add(key);
        queue.push([...path, action]);
        queueKeys.push(key);
        if (visited.size >= MAX_STATES) break;
      }
    }
  }
  const truncated = qHead < queue.length;
  assert.equal(truncated, false, `CARBON-R37-4: Causal BFS truncated at ${visited.size} states with ${queue.length - qHead} queued`);
  assert.equal(obsSplits, 0, `OPUS-R47-1 / CARBON-R47-2: Part A abstractKey had ${obsSplits} observable state splits`);
  assert.ok(freshArmConfirmExpiryEdges > 0, "OPUS-R47-1: Part A BFS failed to exercise fresh-telemetry arm_confirm_ms deadline expiry");
  assert.ok(clearFaultPulseCmds > 0, "OPUS-R49-1: Part A BFS failed to emit clear_fault commands");
  assert.ok(clearFaultNonFaultResets > 0, "OPUS-R49-1: Part A BFS failed to exercise non-Fault clearFault reset");
  const powPreDiffStates = powPreDiffKeys.size;
  let powPreSplitStates = 0;
  for (const mask of powPreSeen.values()) {
    if (mask === 3) powPreSplitStates += 1;
  }
  assert.equal(powPreSeen.size, visited.size, `OPUS-R46-1: powPreSeen coverage mismatch (${powPreSeen.size} vs ${visited.size})`);
  // OPUS-R41-1 / OPUS-R42-1 / R44 / R45 / R46 / R47 / R48: Exact deterministic fixed-order BFS pins (re-baseline deliberately when
  // the client state machine or environment model changes). Pinning exact state counts, non-self-loop
  // edge counts, and post-reset/deadline transition counters rejects narrower environment models and unreviewed oracle drift.
  assert.equal(ACTIONS.length, BFS_PINS.partA.actions);
  assert.equal(visited.size, BFS_PINS.partA.states, `OPUS-R42-1: Part A BFS abstract state count drifted: ${visited.size}`);
  assert.equal(bfsTransitions, BFS_PINS.partA.transitions);
  assert.equal(bfsTransitions, visited.size * ACTIONS.length);
  assert.equal(nonSelfLoopTransitions, BFS_PINS.partA.nonSelfLoop, `OPUS-R42-1: Part A BFS non-self-loop edge count drifted: ${nonSelfLoopTransitions}`);
  assert.equal(maxReachedDepth, BFS_PINS.partA.maxDepth, `Part A BFS max depth drifted: ${maxReachedDepth}`);
  assert.equal(postResetPreExistingCmdAcks, BFS_PINS.partA.postResetPreExistingCmdAcks, `OPUS-R42-1: Part A post-reset pre-existing cmd acks drifted: ${postResetPreExistingCmdAcks}`);
  assert.equal(postResetPowPreEdges, BFS_PINS.partA.postResetPowPreEdges, `CARBON-R41-1 / OPUS-R42-1: Part A post-reopen Holding->Arm->Idle(ack<unconfirmedPowerSeq) pause edges drifted: ${postResetPowPreEdges}`);
  assert.equal(postResetHoldingFaultEdges, BFS_PINS.partA.postResetHoldingFaultEdges, `OPUS-R42-1: Part A post-serial-reopen Holding(ack:null)->Fault(ack:null) edges drifted: ${postResetHoldingFaultEdges}`);
  assert.equal(holdingNullFaultEdges, BFS_PINS.partA.holdingNullFaultEdges, `OPUS-R42-1: Part A driver Holding(ack:null)->Fault(ack:null) edges drifted: ${holdingNullFaultEdges}`);
  assert.equal(freshArmConfirmExpiryEdges, BFS_PINS.partA.freshArmConfirmExpiryEdges, `OPUS-R47-1: Part A fresh-telemetry arm_confirm_ms expiry edges drifted: ${freshArmConfirmExpiryEdges}`);
  assert.equal(powPreDiffStates, BFS_PINS.partA.powPreDiffStates, `OPUS-R46-1: Part A powPreDiffStates drifted: ${powPreDiffStates}`);
  assert.equal(powPreSplitStates, 0, `OPUS-R46-1: powPreSeq > env.cmdAckFloor split ${powPreSplitStates} additional abstract states`);

  // NEON-R48-1 / CARBON-R48-1 / OPUS-R48-1: explicit deterministic quotient-closure witnesses for all
  // three Round 48 split families plus the post-Fault tier-3 fallbackPreSeq witness.
  {
    const actionIdx = new Map(ACTIONS.map((a, i) => [a, i]));
    const replayAndCheckQuotient = (trace, baseNow, tag) => {
      const env = createSession(baseNow);
      for (let i = 0; i < trace.length; i += 1) {
        const srcKey = abstractKey(env, false);
        assert.ok(visited.has(srcKey), `${tag}: pre-step ${i} state outside Part A visited`);
        const ai = actionIdx.get(trace[i]);
        applyAction(env, trace[i], trace.slice(0, i).join("->"), true);
        const dstKey = abstractKey(env, false);
        assert.ok(visited.has(dstKey), `${tag}: step ${i} (${trace[i]}) escaped Part A visited`);
        assert.equal(dstKey, transTable.get(srcKey)?.[ai], `${tag}: step ${i} (${trace[i]}) split Part A quotient`);
        assert.equal(obsSignature(), obsByKey.get(dstKey), `${tag}: step ${i} (${trace[i]}) split Part A obsSignature`);
      }
      return abstractKey(env, false);
    };
    const distinctPairs = [
      ["FamilyA-Neon", ["arm", "tick3", "causalActiveAck"], ["arm", "tick1", "tick3", "causalActiveAck"], ["tick1"]],
      ["FamilyA-OpusW0", ["arm", "tick3", "causalActiveAck"], ["arm", "tick3", "tick3", "tick3", "causalActiveAck"], ["tick1"]],
      ["FamilyA-Carbon", ["arm", "tick3", "causalHoldingAck"], ["arm", "tick3", "tick3", "causalHoldingAck"], ["tick3", "causalActiveEdgeAck"]],
      ["FamilyB-Neon", ["arm", "tick1", "tick3", "timeout"], ["arm", "tick3", "tick3", "timeout"], ["causalActiveEdgeAck", "lagHoldingNull", "lagIdlePreAck"]],
      ["FamilyB-Carbon", ["arm", "tick3", "tick1", "timeout"], ["arm", "tick3", "tick3", "timeout"], ["causalHoldingEdgeAck", "lagHoldingNull", "arm", "lagIdlePreAck"]],
      ["FamilyC-Neon", ["arm", "timeout", "fault", "tick3"], ["arm", "tick1", "timeout", "fault", "tick3"], ["lagIdlePreAck", "lagHoldingNull", "causalIdleSync"]],
      ["FamilyC-Carbon", ["arm", "timeout", "fault", "tick1", "fault", "tick1"], ["lagIdleNull", "tick1", "arm", "timeout", "fault", "tick1"], ["lagIdlePreAck", "lagHoldingNull", "causalIdleSync"]],
    ];
    for (let idx = 0; idx < distinctPairs.length; idx += 1) {
      const [tag, p1, p2, suffix] = distinctPairs[idx];
      const k1 = replayAndCheckQuotient(p1, 3500000 + idx * 40000, `${tag}-p1`);
      const k2 = replayAndCheckQuotient(p2, 3510000 + idx * 40000, `${tag}-p2`);
      assert.notEqual(k1, k2, `${tag}: pre-suffix paths collided in Part A abstractKey`);
      replayAndCheckQuotient([...p1, ...suffix], 3520000 + idx * 40000, `${tag}-p1+suf`);
      replayAndCheckQuotient([...p2, ...suffix], 3530000 + idx * 40000, `${tag}-p2+suf`);
    }
    replayAndCheckQuotient(
      ["arm", "lagHoldingNull", "tick1", "timeout", "causalIdleSync", "arm", "tick3", "fault"],
      3900000,
      "FallbackPreSeq-Fault",
    );
  }

  // OPUS-R48-1: strided two-step Q1 forward-stability cross-check over Part A queue entries
  // (verifies every b-successor from non-representative a-successors matches transTable and obsByKey).
  {
    const Q1_STRIDE = 500;
    let q1Checked = 0;
    for (let qi = 0; qi < queue.length; qi += Q1_STRIDE) {
      const path = queue[qi];
      bfsBase += 2000;
      const baseEnv = createSession(bfsBase);
      for (let i = 0; i < path.length; i += 1) applyAction(baseEnv, path[i], "", false);
      const snapA = captureConcrete(baseEnv);
      for (let ai = 0; ai < ACTIONS.length; ai += 1) {
        const envA = restoreConcrete(snapA);
        applyAction(envA, ACTIONS[ai], "", false);
        const k1 = abstractKey(envA, false);
        const expRow = transTable.get(k1);
        assert.ok(expRow !== undefined, `Part A Q1 (qi=${qi}, a=${ACTIONS[ai]}): k1 outside transTable`);
        const snapB = captureConcrete(envA);
        for (let bi = 0; bi < ACTIONS.length; bi += 1) {
          const envB = restoreConcrete(snapB);
          applyAction(envB, ACTIONS[bi], "", false);
          const k2 = abstractKey(envB, false);
          assert.ok(visited.has(k2), `Part A Q1 (qi=${qi}, a=${ACTIONS[ai]}, b=${ACTIONS[bi]}): k2 escaped visited`);
          assert.equal(k2, expRow[bi], `Part A Q1 (qi=${qi}, a=${ACTIONS[ai]}, b=${ACTIONS[bi]}): split simulation quotient`);
          assert.equal(obsSignature(), obsByKey.get(k2), `Part A Q1 (qi=${qi}, a=${ACTIONS[ai]}, b=${ACTIONS[bi]}): obsSignature split`);
          q1Checked += 1;
        }
      }
    }
    assert.ok(q1Checked > 250000, `Part A Q1 checked too few two-step transitions: ${q1Checked}`);
  }

  // ---- Part B: Deterministic seeded adversarial fuzzer (5,000 seeds x 100 steps = 500,000 transitions) ----
  // Seeds 1..5000 explicitly include R48 split witnesses (804, 1105, 1218, 1912, 2719, 2926, 3777, 3956).
  function mulberry32(seed) {
    let a = seed >>> 0;
    return () => {
      a = (a + 0x6d2b79f5) >>> 0;
      let t = Math.imul(a ^ (a >>> 15), 1 | a);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }

  let fuzzSteps = 0;
  for (let seed = 1; seed <= 5000; seed += 1) {
    const rng = mulberry32(seed * 2654435761);
    const env = createSession(4000000 + seed * 20000);
    for (let step = 0; step < 100; step += 1) {
      const srcKey = abstractKey(env, false);
      const ai = Math.floor(rng() * ACTIONS.length);
      const action = ACTIONS[ai];
      applyAction(env, action);
      const dstKey = abstractKey(env, false);
      assert.ok(visited.has(dstKey), `NEON-R48-1: Part B fuzzer (seed=${seed}, step=${step}, act=${action}) reached state outside Part A quotient`);
      assert.equal(
        dstKey,
        transTable.get(srcKey)?.[ai],
        `NEON-R48-1: Part B fuzzer (seed=${seed}, step=${step}, act=${action}) split Part A simulation quotient`,
      );
      assert.equal(
        obsSignature(),
        obsByKey.get(dstKey),
        `NEON-R48-1: Part B fuzzer (seed=${seed}, step=${step}, act=${action}) split Part A obsSignature`,
      );
      fuzzSteps += 1;
    }
  }
  assert.equal(fuzzSteps, 500000);

  // ---- Part C: Passive-viewer BFS (zero enable:true ever sent -> never latches demotedUnconfirmed or awaitingSync) ----
  const VIEWER_ACTIONS = [
    "active",
    "holding",
    "idleAck",
    "idleNull",
    "fault",
    "bystanderDrop",
    "bystanderClaim",
    "bystanderTakeover",
    "reconnectViewerSameEpoch",
    "reconnectDriver",
    "close",
  ];
  function createViewerSession(baseNow) {
    resetPageState();
    nowMs = baseNow;
    fakeSockets.length = 0;
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    return { ws, epoch: 1, claimedDriver: false };
  }
  function applyViewerAction(env, action, trace) {
    const s = window.dog1.state;
    const label = `${trace}->${action}`;
    switch (action) {
      case "active":
        if (env.ws.readyState === FakeWS.OPEN) {
          nowMs += 20;
          sendTelemetry(env.ws, "active", { joints: allZero, ack: 1, driver_epoch: env.epoch });
        }
        break;
      case "holding":
        if (env.ws.readyState === FakeWS.OPEN) {
          nowMs += 20;
          sendTelemetry(env.ws, "holding", { joints: allZero, ack: null, driver_epoch: env.epoch });
        }
        break;
      case "idleAck":
        if (env.ws.readyState === FakeWS.OPEN) {
          nowMs += 20;
          sendTelemetry(env.ws, "idle", { joints: allZero, ack: 1, driver_epoch: env.epoch });
          assert.equal(s.unconfirmedPowerRisk, false, `ViewerBFS(${label}): idleAck failed to clear passive viewer power risk`);
          assert.equal(s.priorLinkPowerRisk, null, `ViewerBFS(${label}): idleAck left priorLinkPowerRisk`);
          if (!env.claimedDriver) assert.equal(el("drive-readout").textContent, "disarmed");
        }
        break;
      case "idleNull":
        if (env.ws.readyState === FakeWS.OPEN) {
          nowMs += 20;
          sendTelemetry(env.ws, "idle", { joints: allZero, ack: null, driver_epoch: env.epoch });
          assert.equal(s.unconfirmedPowerRisk, false, `ViewerBFS(${label}): idleNull failed to clear passive viewer power risk`);
          assert.equal(s.priorLinkPowerRisk, null, `ViewerBFS(${label}): idleNull left priorLinkPowerRisk`);
        }
        break;
      case "fault":
        if (env.ws.readyState === FakeWS.OPEN) {
          nowMs += 20;
          sendTelemetry(env.ws, "fault", { joints: allZero, ack: null, driver_epoch: env.epoch });
        }
        break;
      case "bystanderDrop":
        if (env.ws.readyState === FakeWS.OPEN && !env.claimedDriver) {
          env.epoch += 1;
          env.ws.dispatchEvent(new MessageEvent("message", {
            data: JSON.stringify({ type: "hello", driver: false, has_driver: false, driver_epoch: env.epoch, demoted: false, source: "sim" }),
          }));
        }
        break;
      case "bystanderClaim":
      case "bystanderTakeover":
        if (env.ws.readyState === FakeWS.OPEN && !env.claimedDriver) {
          env.epoch += 1;
          env.ws.dispatchEvent(new MessageEvent("message", {
            data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: env.epoch, demoted: false, source: "sim" }),
          }));
        }
        break;
      case "reconnectViewerSameEpoch":
        if (!env.claimedDriver) {
          el("connect").click();
          env.ws = latestControlWS();
          env.ws.readyState = FakeWS.OPEN;
          env.ws.dispatchEvent(new Event("open"));
          env.ws.dispatchEvent(new MessageEvent("message", {
            data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: env.epoch, demoted: false, source: "sim" }),
          }));
        }
        break;
      case "reconnectDriver":
        if (!env.claimedDriver) {
          env.epoch += 1;
          env.claimedDriver = true;
          el("connect").click();
          env.ws = latestControlWS();
          env.ws.readyState = FakeWS.OPEN;
          env.ws.dispatchEvent(new Event("open"));
          env.ws.dispatchEvent(new MessageEvent("message", {
            data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: env.epoch, demoted: false, source: "sim" }),
          }));
        }
        break;
      case "close":
        if (env.ws.readyState === FakeWS.OPEN) {
          env.ws.readyState = 3;
          env.ws.dispatchEvent(new Event("close"));
        }
        break;
    }
    assert.equal(s.demotedUnconfirmed, false, `ViewerBFS(${label}): passive viewer latched demotedUnconfirmed`);
    assert.equal(s.awaitingSync, null, `ViewerBFS(${label}): passive viewer armed awaitingSync`);
    assert.equal(sentSync.length, 0, `ViewerBFS(${label}): passive viewer emitted sync`);
    if (!env.claimedDriver) {
      assert.equal(sentControl.length, 0, `ViewerBFS(${label}): passive viewer emitted control`);
    }
  }
  const vVisited = new Set();
  const vObsByKey = new Map();
  const vTransTable = new Map();
  const vQueue = [[]];
  const vQueueKeys = [];
  let vHead = 0;
  let vTransitions = 0;
  let vNonSelfLoopTransitions = 0;
  let vObsSplits = 0;
  let vBase = 6500000;
  const V_MAX_STATES = 2000;
  const viewerKey = (env) => `${abstractKey()}|hd:${window.dog1.state.hello?.has_driver === false ? 0 : 1}|cd:${env.claimedDriver ? 1 : 0}`;
  const initViewerEnv = createViewerSession(vBase);
  const initVKey = viewerKey(initViewerEnv);
  vVisited.add(initVKey);
  vObsByKey.set(initVKey, obsSignature());
  vQueueKeys.push(initVKey);
  while (vHead < vQueue.length && vVisited.size < V_MAX_STATES) {
    const srcVKey = vQueueKeys[vHead];
    const path = vQueue[vHead++];
    if (path.length >= 99) continue;
    const outArr = new Array(VIEWER_ACTIONS.length);
    vTransTable.set(srcVKey, outArr);
    for (let ai = 0; ai < VIEWER_ACTIONS.length; ai += 1) {
      const action = VIEWER_ACTIONS[ai];
      vBase += 1000;
      const env = createViewerSession(vBase);
      for (const step of path) applyViewerAction(env, step, path.join("->"));
      applyViewerAction(env, action, path.join("->"));
      vTransitions += 1;
      const key = viewerKey(env);
      outArr[ai] = key;
      const sig = obsSignature();
      const prevSig = vObsByKey.get(key);
      if (prevSig === undefined) vObsByKey.set(key, sig);
      else if (prevSig !== sig) vObsSplits += 1;
      if (key !== srcVKey) vNonSelfLoopTransitions += 1;
      if (!vVisited.has(key)) {
        vVisited.add(key);
        vQueue.push([...path, action]);
        vQueueKeys.push(key);
        if (vVisited.size >= V_MAX_STATES) break;
      }
    }
  }
  assert.equal(vHead, vQueue.length, `ViewerBFS truncated at ${vVisited.size} states with ${vQueue.length - vHead} queued`);
  assert.equal(vObsSplits, 0, `ViewerBFS had ${vObsSplits} observable splits`);
  // Exhaustive 100% two-step Q1 forward-stability check on Part C (72 x 11 x 11 = 8,712 transitions).
  for (let qi = 0; qi < vQueue.length; qi += 1) {
    const path = vQueue[qi];
    for (let ai = 0; ai < VIEWER_ACTIONS.length; ai += 1) {
      for (let bi = 0; bi < VIEWER_ACTIONS.length; bi += 1) {
        vBase += 1000;
        const env = createViewerSession(vBase);
        for (const step of path) applyViewerAction(env, step, "");
        applyViewerAction(env, VIEWER_ACTIONS[ai], "");
        const k1 = viewerKey(env);
        applyViewerAction(env, VIEWER_ACTIONS[bi], "");
        const k2 = viewerKey(env);
        assert.ok(vVisited.has(k2), `Part C Q1 escaped visited at qi=${qi}`);
        assert.equal(k2, vTransTable.get(k1)?.[bi], `Part C Q1 split quotient at qi=${qi}`);
        assert.equal(obsSignature(), vObsByKey.get(k2), `Part C Q1 split obsSignature at qi=${qi}`);
      }
    }
  }
  // OPUS-R42-1: Exact deterministic fixed-order ViewerBFS pins (re-baseline deliberately on model change).
  assert.equal(VIEWER_ACTIONS.length, BFS_PINS.partC.actions);
  assert.equal(vVisited.size, BFS_PINS.partC.states, `OPUS-R42-1: ViewerBFS abstract state count drifted: ${vVisited.size}`);
  assert.equal(vTransitions, BFS_PINS.partC.transitions);
  assert.equal(vTransitions, vVisited.size * VIEWER_ACTIONS.length);
  assert.equal(vNonSelfLoopTransitions, BFS_PINS.partC.nonSelfLoop, `OPUS-R42-1: ViewerBFS non-self-loop edge count drifted: ${vNonSelfLoopTransitions}`);

  // ---- Part D: Bounded-Closure Joint-Slider BFS over 15 modeled slider/arm/link actions (NEON-R37-2, CARBON-R37-1, CARBON-R37-4, NEON-R38-2, OPUS-R39-1) ----
  const SLIDER_ACTIONS = [
    "editFL",
    "enterJoint",
    "arm",
    "tick3",
    "timeout",
    "disarm",
    "demote",
    "takeoverGrant",
    "close",
    "reconnect",
    "lagActiveNull",
    "lagHoldingNull",
    "causalActiveSyncNull",
    "causalIdleAck",
    "fault",
  ];
  function createSliderSession(baseNow) {
    resetPageState();
    nowMs = baseNow;
    fakeSockets.length = 0;
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    return { ws, epoch: 1, preArmPromoted: false };
  }
  function applySliderAction(env, action, trace = "", verify = true) {
    const s = window.dog1.state;
    const label = verify ? (trace ? `${trace}->${action}` : action) : "";
    const wasConnected = Boolean(s.link?.connected);
    const wasLeg0 = s.legEdited[0];
    const wasArmed0 = s.armedLegEdited[0];
    const wasLocalDisarm = s.localDisarmPending;
    const wasDriver = Boolean(s.link?.driver);
    switch (action) {
      case "editFL":
        if (!el("leg-FL").disabled) {
          el("j1").value = "15";
          el("j1").dispatchEvent(new Event("input"));
          if (verify && !wasConnected) {
            assert.equal(s.armedLegEdited[0], false, `SliderBFS(${label}): post-disconnect edit stamped armedLegEdited[0]=true`);
          }
          if (verify && wasLocalDisarm) {
            assert.equal(s.armedLegEdited[0], false, `SliderBFS(${label}): post-Disarm edit stamped armedLegEdited[0]=true`);
          }
        }
        break;
      case "enterJoint":
        if (s.gait !== "joint") {
          el("gait").value = "joint";
          el("gait").dispatchEvent(new Event("change"));
        }
        break;
      case "arm":
        if (!el("arm").disabled) el("arm").click();
        break;
      case "tick3":
        for (let i = 0; i < 3; i += 1) {
          nowMs += 50;
          tickCommands(1);
        }
        tickUi();
        break;
      case "timeout":
        nowMs += LIMITS.arm_confirm_ms + 50;
        tickCommands(1);
        tickUi();
        break;
      case "disarm":
        el("disarm").click();
        break;
      case "demote":
        if (env.ws.readyState === FakeWS.OPEN && wasDriver) {
          env.epoch += 1;
          env.ws.dispatchEvent(new MessageEvent("message", {
            data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: env.epoch, demoted: true, source: "sim" }),
          }));
          if (verify && wasArmed0) {
            assert.equal(s.legEdited[0], false, `SliderBFS(${label}): demote left promoted/armed FL edit`);
            assert.equal(s.armedLegEdited[0], false, `SliderBFS(${label}): demote left armedLegEdited[0]=true`);
            assert.equal(el("j1").value, "0.0");
          }
        }
        break;
      case "takeoverGrant":
        if (env.ws.readyState === FakeWS.OPEN && !wasDriver && s.localDisarmPending) {
          env.epoch += 1;
          env.ws.dispatchEvent(new MessageEvent("message", {
            data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: env.epoch, demoted: false, source: "sim" }),
          }));
        }
        break;
      case "close":
        if (env.ws.readyState === FakeWS.OPEN) {
          env.ws.readyState = 3;
          env.ws.dispatchEvent(new Event("close"));
          if (verify && wasArmed0) {
            assert.equal(s.legEdited[0], false, `SliderBFS(${label}): close left promoted/armed FL edit`);
            assert.equal(s.armedLegEdited[0], false, `SliderBFS(${label}): close left armedLegEdited[0]=true`);
            assert.equal(el("j1").value, "0.0");
          }
        }
        break;
      case "reconnect":
        env.epoch += 1;
        el("connect").click();
        env.ws = latestControlWS();
        env.ws.readyState = FakeWS.OPEN;
        env.ws.dispatchEvent(new Event("open"));
        env.ws.dispatchEvent(new MessageEvent("message", {
          data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: env.epoch, demoted: false, source: "sim" }),
        }));
        break;
      case "lagActiveNull":
        if (env.ws.readyState === FakeWS.OPEN) {
          const isPreArm = s.armStartSeq !== null && !s.armConfirmedAck;
          nowMs += 20;
          sendTelemetry(env.ws, "active", { joints: allZero, ack: null, driver_epoch: env.epoch });
          if (verify && wasLeg0 && !isPreArm && !wasLocalDisarm) {
            assert.equal(s.armedLegEdited[0], true, `SliderBFS(${label}): Active did not promote pre-arm FL edit`);
          }
        }
        break;
      case "lagHoldingNull":
        if (env.ws.readyState === FakeWS.OPEN) {
          const isPreArm = s.armStartSeq !== null && !s.armConfirmedAck;
          nowMs += 20;
          sendTelemetry(env.ws, "holding", { joints: allZero, ack: null, driver_epoch: env.epoch });
          if (verify && wasLeg0 && !isPreArm && !wasLocalDisarm) {
            assert.equal(s.armedLegEdited[0], true, `SliderBFS(${label}): Holding did not promote pre-arm FL edit`);
          }
        }
        break;
      case "causalActiveSyncNull":
        if (env.ws.readyState === FakeWS.OPEN && s.syncSeq > 0) {
          const wasAwaiting = s.awaitingSync !== null;
          nowMs += 20;
          sendTelemetry(env.ws, "active", { joints: allZero, ack: null, sync_ack: s.syncSeq, driver_epoch: env.epoch });
          if (verify && wasAwaiting && wasDriver) {
            assert.equal(s.sawDriverAck, true, `SliderBFS(${label}): sync_ack-proven Active left sawDriverAck=false`);
            if (wasLeg0 && !wasLocalDisarm) {
              assert.equal(s.armedLegEdited[0], true, `SliderBFS(${label}): sync_ack-proven Active did not promote FL edit`);
            }
          }
        }
        break;
      case "causalIdleAck":
        if (env.ws.readyState === FakeWS.OPEN) {
          nowMs += 20;
          const ackVal = Math.max(s.cmdSeq, s.localDisarmSeq ?? 0, s.armStartSeq ?? 0, 1);
          const syncVal = s.syncSeq > 0 ? s.syncSeq : null;
          sendTelemetry(env.ws, "idle", { joints: allZero, ack: ackVal, sync_ack: syncVal, driver_epoch: env.epoch });
        }
        break;
      case "fault":
        if (env.ws.readyState === FakeWS.OPEN) {
          nowMs += 20;
          sendTelemetry(env.ws, "fault", { joints: allZero, ack: s.cmdSeq > 0 ? s.cmdSeq : null, driver_epoch: env.epoch });
        }
        break;
    }
    if (!verify) return;
    // Slider invariants checked at every explored abstract state under Part D's 15 modeled actions:
    // (S1) armedLegEdited[l] === true always implies legEdited[l] === true.
    for (let l = 0; l < 4; l += 1) {
      if (s.armedLegEdited[l]) {
        assert.equal(s.legEdited[l], true, `SliderBFS(${label}): armedLegEdited[${l}] without legEdited[${l}]`);
      }
    }
    // (S2) In clean confirmed Idle, armedLegEdited MUST ALWAYS be [false, false, false, false]!
    if (
      Boolean(s.link?.connected) &&
      s.telemetry?.mode === "idle" &&
      window.dog1.arm.state === "off" &&
      !s.localDisarmPending &&
      s.armConfirm === null &&
      s.awaitingSync === null &&
      !s.armUnconfirmed
    ) {
      assert.deepEqual(
        s.armedLegEdited,
        [false, false, false, false],
        `SliderBFS(${label}): stale armedLegEdited in clean Idle: ${JSON.stringify(s.armedLegEdited)}`,
      );
    }
    // (S3) NEON-R38-2: Confirmed armed mode on a connected driver with !localDisarmPending
    //      MUST always promote legEdited[0] => armedLegEdited[0]!
    if (
      Boolean(s.link?.connected) &&
      Boolean(s.link?.driver) &&
      (s.lastConfirmedMode === "active" || s.lastConfirmedMode === "holding") &&
      !s.localDisarmPending &&
      s.legEdited[0]
    ) {
      assert.equal(
        s.armedLegEdited[0],
        true,
        `SliderBFS(${label}): confirmed ${s.lastConfirmedMode} left legEdited[0]=true unpromoted`,
      );
    }
  }
  function captureSliderConcrete(env) {
    const base = captureConcrete(env);
    base.jVals = [];
    base.jTexts = [];
    for (let i = 0; i < 12; i += 1) {
      base.jVals.push(el(`j${i}`).value);
      base.jTexts.push(el(`j${i}-value`).textContent);
    }
    base.legDisabled = ["FL", "FR", "BL", "BR"].map((l) => el(`leg-${l}`).disabled);
    base.legWarns = ["FL", "FR", "BL", "BR"].map((l) => el(`leg-${l}-warn`).textContent);
    return base;
  }
  function restoreSliderConcrete(snap) {
    const env = restoreConcrete(snap);
    for (let i = 0; i < 12; i += 1) {
      el(`j${i}`).value = snap.jVals[i];
      el(`j${i}-value`).textContent = snap.jTexts[i];
    }
    ["FL", "FR", "BL", "BR"].forEach((l, idx) => {
      el(`leg-${l}`).disabled = snap.legDisabled[idx];
      el(`leg-${l}-warn`).textContent = snap.legWarns[idx];
    });
    return env;
  }
  const sVisited = new Set();
  const sObsByKey = new Map();
  const sTransTable = new Map();
  const sQueue = [[]];
  const sQueueKeys = [];
  let sHead = 0;
  let sTransitions = 0;
  let sObsSplits = 0;
  let sMaxDepth = 0;
  let sBase = 8000000;
  const S_MAX_STATES = 80000;
  const S_MAX_DEPTH = 99;
  const sliderObsSignature = () => (
    `${obsSignature()}#${el("j1").value}#${el("leg-FL").disabled ? 1 : 0}#${window.dog1.state.legEdited[0] ? 1 : 0}#${window.dog1.state.armedLegEdited[0] ? 1 : 0}`
  );
  // NEON-R48-1: Part D sliderKey tracks exact saturated timer ages (telemetryAt capped at 500 ms,
  // armConfirm capped at arm_confirm_ms, awaitingSync capped at 250 ms), readoutCommand.gait,
  // relSeq(armStartSeq/armFirstSeq, telAck), and relEpoch(telemetry.driver_epoch, env.epoch)
  // so Part D forms a closed, forward-stable simulation quotient with 0 observable or transition splits.
  const sliderKey = (env) => {
    const s = window.dog1.state;
    const telAck = s.telemetry?.ack ?? null;
    const armPhase = window.dog1.arm.state === "arming"
      ? (window.dog1.arm.count < window.dog1.arm.low ? "arming:lt" : "arming:eq")
      : (window.dog1.arm.state === "resuming"
        ? `resuming:${window.dog1.arm.count}:${window.dog1.arm.resumeHigh}`
        : window.dog1.arm.state);
    return [
      Boolean(s.link?.connected) ? 1 : 0,
      Boolean(s.link?.driver) ? 1 : 0,
      s.gait === "joint" ? 1 : 0,
      armPhase,
      s.telemetry?.mode ?? "null",
      s.lastConfirmedMode ?? "null",
      s.armConfirm ? s.armConfirm.pendingMode : "none",
      s.awaitingSync ? `${s.awaitingSync.pendingMode}:${s.awaitingSync.requireSync ? 1 : 0}:${s.awaitingSync.cmdSeq !== null ? 1 : 0}` : "none",
      s.armUnconfirmed ? 1 : 0,
      s.unconfirmedPowerRisk ? 1 : 0,
      relSeq(s.unconfirmedPowerSeq, telAck),
      relSeq(s.powerArmEdgeSeq, telAck),
      relSeq(s.powerSyncSeq, s.telemetry?.sync_ack ?? null),
      relEpoch(s.unconfirmedPowerEpoch, env.epoch),
      s.demotedUnconfirmed ? 1 : 0,
      s.priorLinkPowerRisk
        ? `${s.priorLinkPowerRisk.label ?? "null"}:${s.priorLinkPowerRisk.unconfirmedArm ? 1 : 0}:${relEpoch(s.priorLinkPowerRisk.driverEpoch ?? null, env.epoch)}`
        : "none",
      s.localDisarmPending ? 1 : 0,
      relSeq(s.localDisarmSeq, telAck),
      s.allowDisarmSend ? 1 : 0,
      relSeq(s.armStartSeq, telAck),
      relSeq(s.armFirstSeq, telAck),
      s.armConfirmedAck ? 1 : 0,
      s.sawDriverAck ? 1 : 0,
      Boolean(s.lastCommand?.enable) ? 1 : 0,
      Boolean(s.lastCommand?.resume) ? 1 : 0,
      telAck !== null ? 1 : 0,
      (s.telemetry?.sync_ack ?? null) !== null ? 1 : 0,
      ((Boolean(s.link?.connected) || s.gait !== "joint") && s.telemetry !== null) ? Math.min(nowMs - s.telemetryAt, 500) : -1,
      relEpoch(s.telemetry?.driver_epoch ?? null, env.epoch),
      s.cmdSeq > 0 ? 1 : 0,
      s.syncSeq > 0 ? 1 : 0,
      s.armNotice,
      s.armConfirm !== null ? Math.min(nowMs - s.armConfirm.sinceAt, LIMITS.arm_confirm_ms) : -1,
      s.awaitingSync !== null ? Math.min(nowMs - s.awaitingSync.sentAt, 250) : -1,
      s.readoutCommand ? s.readoutCommand.gait : "null",
      el("j1").value,
      s.legEdited[0] ? 1 : 0,
      s.armedLegEdited[0] ? 1 : 0,
    ].join("|");
  };
  let sNonSelfLoopTransitions = 0;
  const initSliderEnv = createSliderSession(sBase);
  const initSKey = sliderKey(initSliderEnv);
  sVisited.add(initSKey);
  sObsByKey.set(initSKey, sliderObsSignature());
  sQueueKeys.push(initSKey);
  while (sHead < sQueue.length && sVisited.size < S_MAX_STATES) {
    const srcSKey = sQueueKeys[sHead];
    const path = sQueue[sHead++];
    if (path.length > sMaxDepth) sMaxDepth = path.length;
    if (path.length >= S_MAX_DEPTH) continue;
    const pathTrace = path.join("->");
    sBase += 2000;
    const baseEnv = createSliderSession(sBase);
    for (let i = 0; i < path.length; i += 1) applySliderAction(baseEnv, path[i], "", false);
    const snap = captureSliderConcrete(baseEnv);
    const outArr = new Array(SLIDER_ACTIONS.length);
    sTransTable.set(srcSKey, outArr);
    for (let ai = 0; ai < SLIDER_ACTIONS.length; ai += 1) {
      const action = SLIDER_ACTIONS[ai];
      const env = restoreSliderConcrete(snap);
      applySliderAction(env, action, pathTrace, true);
      sTransitions += 1;
      const key = sliderKey(env);
      outArr[ai] = key;
      const sig = sliderObsSignature();
      const prevSig = sObsByKey.get(key);
      if (prevSig === undefined) sObsByKey.set(key, sig);
      else if (prevSig !== sig) sObsSplits += 1;
      if (key !== srcSKey) sNonSelfLoopTransitions += 1;
      if (!sVisited.has(key)) {
        sVisited.add(key);
        sQueue.push([...path, action]);
        sQueueKeys.push(key);
        if (sVisited.size >= S_MAX_STATES) break;
      }
    }
  }
  assert.equal(sHead, sQueue.length, `SliderBFS truncated at ${sVisited.size} states with ${sQueue.length - sHead} queued`);
  assert.equal(sObsSplits, 0, `NEON-R48-1: SliderBFS had ${sObsSplits} observable splits`);
  // OPUS-R42-1 / R44 / R45 / R46 / NEON-R48-1: Exact deterministic fixed-order SliderBFS pins.
  assert.equal(SLIDER_ACTIONS.length, BFS_PINS.partD.actions);
  assert.equal(sVisited.size, BFS_PINS.partD.states, `OPUS-R42-1: SliderBFS abstract state count drifted: ${sVisited.size}`);
  assert.equal(sTransitions, BFS_PINS.partD.transitions);
  assert.equal(sTransitions, sVisited.size * SLIDER_ACTIONS.length);
  assert.equal(sNonSelfLoopTransitions, BFS_PINS.partD.nonSelfLoop, `OPUS-R42-1: SliderBFS non-self-loop edge count drifted: ${sNonSelfLoopTransitions}`);
  assert.equal(sMaxDepth, BFS_PINS.partD.maxDepth, `NEON-R48-1: SliderBFS max depth drifted: ${sMaxDepth}`);

  // NEON-R48-1: explicit Part D split witness (arm->tick3 vs arm->tick3 x 3) + strided Q1 + 1,000-seed walk.
  {
    const sIdx = new Map(SLIDER_ACTIONS.map((a, i) => [a, i]));
    const replaySlider = (trace, baseNow, tag) => {
      const env = createSliderSession(baseNow);
      for (let i = 0; i < trace.length; i += 1) {
        const sk = sliderKey(env);
        assert.ok(sVisited.has(sk), `${tag}: pre-step ${i} escaped sVisited`);
        applySliderAction(env, trace[i], trace.slice(0, i).join("->"), true);
        const dk = sliderKey(env);
        assert.ok(sVisited.has(dk), `${tag}: step ${i} (${trace[i]}) escaped sVisited`);
        assert.equal(dk, sTransTable.get(sk)?.[sIdx.get(trace[i])], `${tag}: step ${i} (${trace[i]}) split sliderKey`);
        assert.equal(sliderObsSignature(), sObsByKey.get(dk), `${tag}: step ${i} (${trace[i]}) split sliderObsSignature`);
      }
      return sliderKey(env);
    };
    const sk1 = replaySlider(["arm", "tick3"], 89000000, "PartD-short");
    const sk2 = replaySlider(["arm", "tick3", "tick3", "tick3"], 89010000, "PartD-long");
    assert.notEqual(sk1, sk2, "NEON-R48-1: arm->tick3 collided with arm->tick3 x 3 in sliderKey");
    replaySlider(["arm", "tick3", "tick3"], 89020000, "PartD-short+tick3");
    replaySlider(["arm", "tick3", "tick3", "tick3", "tick3"], 89030000, "PartD-long+tick3");

    // Strided two-step Q1 forward-stability cross-check on Part D.
    const DQ1_STRIDE = 100;
    let dq1Checked = 0;
    for (let qi = 0; qi < sQueue.length; qi += DQ1_STRIDE) {
      const path = sQueue[qi];
      sBase += 2000;
      const baseEnv = createSliderSession(sBase);
      for (let i = 0; i < path.length; i += 1) applySliderAction(baseEnv, path[i], "", false);
      const snapA = captureSliderConcrete(baseEnv);
      for (let ai = 0; ai < SLIDER_ACTIONS.length; ai += 1) {
        const envA = restoreSliderConcrete(snapA);
        applySliderAction(envA, SLIDER_ACTIONS[ai], "", false);
        const k1 = sliderKey(envA);
        const expRow = sTransTable.get(k1);
        assert.ok(expRow !== undefined, `Part D Q1 (qi=${qi}, a=${SLIDER_ACTIONS[ai]}): k1 outside sTransTable`);
        const snapB = captureSliderConcrete(envA);
        for (let bi = 0; bi < SLIDER_ACTIONS.length; bi += 1) {
          const envB = restoreSliderConcrete(snapB);
          applySliderAction(envB, SLIDER_ACTIONS[bi], "", false);
          const k2 = sliderKey(envB);
          assert.ok(sVisited.has(k2), `Part D Q1 (qi=${qi}, a=${SLIDER_ACTIONS[ai]}, b=${SLIDER_ACTIONS[bi]}): k2 escaped sVisited`);
          assert.equal(k2, expRow[bi], `Part D Q1 (qi=${qi}, a=${SLIDER_ACTIONS[ai]}, b=${SLIDER_ACTIONS[bi]}): split sliderKey`);
          assert.equal(sliderObsSignature(), sObsByKey.get(k2), `Part D Q1 (qi=${qi}, a=${SLIDER_ACTIONS[ai]}, b=${SLIDER_ACTIONS[bi]}): split obs`);
          dq1Checked += 1;
        }
      }
    }
    assert.ok(dq1Checked > 80000, `Part D Q1 checked too few two-step transitions: ${dq1Checked}`);

    // 1,000-seed x 80-step = 80,000-step restore-free Part D walk.
    let dFuzzSteps = 0;
    for (let seed = 1; seed <= 1000; seed += 1) {
      const rng = mulberry32(seed * 2654435761);
      const env = createSliderSession(90000000 + seed * 20000);
      for (let step = 0; step < 80; step += 1) {
        const sk = sliderKey(env);
        const ai = Math.floor(rng() * SLIDER_ACTIONS.length);
        applySliderAction(env, SLIDER_ACTIONS[ai], "", true);
        const dk = sliderKey(env);
        assert.ok(sVisited.has(dk), `NEON-R48-1: Part D fuzzer (seed=${seed}, step=${step}) escaped sVisited`);
        assert.equal(dk, sTransTable.get(sk)?.[ai], `NEON-R48-1: Part D fuzzer (seed=${seed}, step=${step}) split sliderKey`);
        assert.equal(sliderObsSignature(), sObsByKey.get(dk), `NEON-R48-1: Part D fuzzer (seed=${seed}, step=${step}) split sliderObsSignature`);
        dFuzzSteps += 1;
      }
    }
    assert.equal(dFuzzSteps, 80000);
  }
});

test("R37 (NEON-R36-2 / OPUS-R36-1): passive bystander hellos never latch demotedUnconfirmed and own-intent epoch clears all PROBE-1..5 cleanly", () => {
  const allZero = new Array(12).fill(0);

  // (a) NEON-R36-2 exact repro: passive viewer watches Active -> driver drops (demoted: false) ->
  //     clicks Connect as driver (Holding & Idle) OR returns as viewer -> zero false latches/notices.
  for (const [idx, followUp] of ["driverHolding", "driverIdle", "viewerIdle"].entries()) {
    resetPageState();
    nowMs = 7000000 + idx * 10000;
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws1, "active", { joints: allZero, ack: 5, driver_epoch: 1 });
    assert.equal(window.dog1.state.demotedUnconfirmed, false);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    assert.equal(el("drive-readout").textContent, "active — viewer only: robot Active");

    // Driver A disconnects -> bystander hello(driver: false, has_driver: false, demoted: false).
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: false, driver_epoch: 2, demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, false, `NEON-R36-2 (${followUp}): bystander hello latched demotedUnconfirmed`);
    assert.match(el("link-status").textContent, /watching: no driver connected/);

    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    if (followUp === "viewerIdle") {
      ws2.dispatchEvent(new MessageEvent("message", {
        data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 4, demoted: false, source: "sim" }),
      }));
      assert.equal(window.dog1.state.demotedUnconfirmed, false);
      nowMs += 20;
      sendTelemetry(ws2, "idle", { joints: allZero, ack: null, driver_epoch: 4 });
      assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
      assert.equal(window.dog1.state.demotedUnconfirmed, false);
      assert.equal(el("drive-readout").textContent, "disarmed");
    } else {
      ws2.dispatchEvent(new MessageEvent("message", {
        data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 3, demoted: false, source: "sim" }),
      }));
      assert.equal(window.dog1.state.awaitingSync, null, `NEON-R36-2 (${followUp}): armed unnecessary awaitingSync`);
      assert.equal(sentSync.length, 0);
      assert.equal(window.dog1.state.priorLinkPowerRisk?.unconfirmedArm, false);
      nowMs += 20;
      if (followUp === "driverHolding") {
        sendTelemetry(ws2, "holding", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 3 });
        assert.equal(window.dog1.state.awaitingSync, null);
        assert.equal(window.dog1.state.armUnconfirmed, false);
        assert.equal(window.dog1.state.armNotice, "");
        assert.equal(el("arm").disabled, false);
        assert.equal(el("drive-readout").textContent, "holding");
      } else {
        sendTelemetry(ws2, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 3 });
        assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
        assert.equal(el("arm").disabled, false);
        assert.equal(el("drive-readout").textContent, "disarmed");
      }
    }
  }

  // (b) OPUS-R36-1 PROBE-1 & PROBE-5: passive viewer A watches B Active(e1) -> B drops(e2) ->
  //     C claims Holding(e3) -> A clicks Connect as viewer(e3) -> C disarms Idle(ack, e3) ->
  //     C Arm->Active->Disarm->Idle -> C drops(e4) -> A takes empty seat(e5) with zero barrier/notices!
  {
    resetPageState();
    nowMs = 7050000;
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws1, "active", { joints: allZero, ack: 4, driver_epoch: 1 });
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: false, driver_epoch: 2, demoted: false, source: "sim" }),
    }));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 3, demoted: false, source: "sim" }),
    }));
    nowMs += 20;
    sendTelemetry(ws1, "holding", { joints: allZero, ack: null, driver_epoch: 3 });
    assert.equal(window.dog1.state.demotedUnconfirmed, false);

    // A clicks Connect and returns as viewer at e3.
    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 3, demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, false);
    nowMs += 20;
    sendTelemetry(ws2, "idle", { joints: allZero, ack: 1, driver_epoch: 3 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false, "PROBE-1: failed to clear on C Idle(ack, e3)");
    assert.equal(window.dog1.state.demotedUnconfirmed, false);
    assert.equal(window.dog1.state.priorLinkPowerRisk, null);
    assert.equal(el("drive-readout").textContent, "disarmed");
    // C does Arm->Active->Disarm->Idle at e3.
    nowMs += 20;
    sendTelemetry(ws2, "active", { joints: allZero, ack: 2, driver_epoch: 3 });
    nowMs += 20;
    sendTelemetry(ws2, "idle", { joints: allZero, ack: 3, driver_epoch: 3 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(el("drive-readout").textContent, "disarmed");
    assert.equal(sentControl.length, 0);
    assert.equal(sentSync.length, 0);

    // PROBE-5: C leaves (e4), A takes empty seat (e5) -> NO awaitingSync, NO false notice!
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: false, driver_epoch: 4, demoted: false, source: "sim" }),
    }));
    nowMs += 20;
    sendTelemetry(ws2, "idle", { joints: allZero, ack: null, driver_epoch: 4 });
    el("connect").click();
    const ws3 = latestControlWS();
    ws3.readyState = FakeWS.OPEN;
    ws3.dispatchEvent(new Event("open"));
    ws3.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 5, demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.awaitingSync, null, "PROBE-5: false awaitingSync barrier for passive viewer");
    assert.equal(sentSync.length, 0);
    assert.equal(window.dog1.state.priorLinkPowerRisk, null);
    nowMs += 20;
    sendTelemetry(ws3, "idle", { joints: allZero, ack: null, driver_epoch: 5 });
    assert.equal(el("arm").disabled, false);
    assert.equal(window.dog1.state.armNotice, "");
    assert.equal(el("drive-readout").textContent, "disarmed");
  }

  // (c) OPUS-R36-1 PROBE-2 & PROBE-3: takeover bystander hello + lagging Active(e2) -> Connect (PROBE-2)
  //     and Connect without bystander hello (PROBE-3).
  for (const [idx, withBystander] of [true, false].entries()) {
    resetPageState();
    nowMs = 7100000 + idx * 10000;
    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws1, "active", { joints: allZero, ack: 3, driver_epoch: 1 });
    if (withBystander) {
      ws1.dispatchEvent(new MessageEvent("message", {
        data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: false, source: "sim" }),
      }));
      nowMs += 20;
      sendTelemetry(ws1, "active", { joints: allZero, ack: null, driver_epoch: 2 });
    }
    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    const ep = withBystander ? 2 : 1;
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: ep, demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, false);
    nowMs += 20;
    sendTelemetry(ws2, "idle", { joints: allZero, ack: 1, driver_epoch: ep });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false, `PROBE-${withBystander ? 2 : 3} stayed stuck`);
    assert.equal(window.dog1.state.priorLinkPowerRisk, null);
    assert.equal(el("drive-readout").textContent, "disarmed");
  }

  // (d) OPUS-R36-1 PROBE-4: A drives Active(e1) with latest enable:true unacked -> C demotes A(e2) ->
  //     lagging Active(ack: null, e2) -> A clicks Connect (once AND twice) as viewer at e2 ->
  //     clears cleanly on C's Idle(ack: 1, e2) AND on C's Active(ack: 1, e2)->Idle(ack: 2, e2) / C drop(e3)!
  for (const [idx, scenario] of ["idleAck", "activeAckThenDrop", "doubleConnectThenIdleAck"].entries()) {
    resetPageState();
    nowMs = 7150000 + idx * 10000;
    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws1, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws1, "active", { joints: allZero, ack: lastSentSeq(), driver_epoch: 1 });
    nowMs += 50;
    tickCommands(1);  // Unacked steady-state enable:true in flight at e1
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, 1);

    // C takes over -> demotes A at e2; lagging Active(ack: null, e2) arrives.
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    nowMs += 20;
    sendTelemetry(ws1, "active", { joints: allZero, ack: null, driver_epoch: 2 });
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, 1, "PROBE-4: viewer Active(e2) overwrote own-intent epoch 1");

    // A clicks Connect -> returns as viewer at e2 with priorLinkPowerRisk.driverEpoch === 1!
    el("connect").click();
    let wsV = latestControlWS();
    wsV.readyState = FakeWS.OPEN;
    wsV.dispatchEvent(new Event("open"));
    wsV.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.priorLinkPowerRisk?.driverEpoch, 1);
    assert.equal(window.dog1.state.priorLinkPowerRisk?.unconfirmedArm, true);
    assert.equal(window.dog1.state.demotedUnconfirmed, true);

    if (scenario === "doubleConnectThenIdleAck") {
      nowMs += 20;
      sendTelemetry(wsV, "active", { joints: allZero, ack: null, driver_epoch: 2 });
      el("connect").click();
      wsV = latestControlWS();
      wsV.readyState = FakeWS.OPEN;
      wsV.dispatchEvent(new Event("open"));
      wsV.dispatchEvent(new MessageEvent("message", {
        data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: false, source: "sim" }),
      }));
      assert.equal(window.dog1.state.priorLinkPowerRisk?.driverEpoch, 1);
    }

    // Non-causal lagging Idle(ack: null, e2) still stays protected before C's ack arrives!
    nowMs += 20;
    sendTelemetry(wsV, "idle", { joints: allZero, ack: null, driver_epoch: 2 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    assert.equal(window.dog1.state.demotedUnconfirmed, true);

    if (scenario === "activeAckThenDrop") {
      // C's causal Active(ack: 1, e2) supersedes A's e1 demotedUnconfirmed, then C drops (e3) -> Idle(ack: null, e3) clears!
      nowMs += 20;
      sendTelemetry(wsV, "active", { joints: allZero, ack: 1, driver_epoch: 2 });
      assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
      assert.equal(window.dog1.state.demotedUnconfirmed, false);
      assert.equal(window.dog1.state.priorLinkPowerRisk, null);
      wsV.dispatchEvent(new MessageEvent("message", {
        data: JSON.stringify({ type: "hello", driver: false, has_driver: false, driver_epoch: 3, demoted: false, source: "sim" }),
      }));
      nowMs += 20;
      sendTelemetry(wsV, "idle", { joints: allZero, ack: null, driver_epoch: 3 });
    } else {
      // C's causal Idle(ack: 1, e2) clears immediately!
      nowMs += 20;
      sendTelemetry(wsV, "idle", { joints: allZero, ack: 1, driver_epoch: 2 });
    }
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false, `PROBE-4 (${scenario}): stayed stuck`);
    assert.equal(window.dog1.state.demotedUnconfirmed, false);
    assert.equal(window.dog1.state.priorLinkPowerRisk, null);
    assert.equal(el("drive-readout").textContent, "disarmed");
  }
});

test("R37 (NEON-R36-3): awaitingSync resolving Holding via sync_ack clears unconfirmedPowerSeq while preserving unconfirmedPowerRisk", () => {
  const allZero = new Array(12).fill(0);

  // (a) syncProven Holding(ack: cmdSeq, sync_ack: syncSeq) with unconfirmedPowerSeq > cmdSeq clears unconfirmedPowerSeq.
  {
    resetPageState();
    nowMs = 7200000;
    sentControl.length = 0;
    sentSync.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { joints: allZero, ack: null });
    el("arm").click();
    for (let i = 0; i < 4; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    const cmdSeq = window.dog1.state.armConfirm.cmdSeq;
    assert.equal(cmdSeq, 3);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, 4);

    // Expire armConfirm into awaitingSync.
    nowMs += LIMITS.arm_confirm_ms + 50;
    tickCommands(1);
    assert.equal(window.dog1.state.awaitingSync?.pendingMode, "holding");
    const syncSeq = window.dog1.state.awaitingSync.syncSeq;

    // Resolve Holding via sync_ack >= syncSeq (even with ack === cmdSeq < unconfirmedPowerSeq).
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: cmdSeq, sync_ack: syncSeq });
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, null, "NEON-R36-3: syncProven Holding left stale unconfirmedPowerSeq");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    assert.equal(window.dog1.state.armNotice, "Arm not confirmed: robot still Holding");
    assert.equal(el("arm").disabled, false);

    // Subsequent driver reconnect carries { label: "Holding", unconfirmedArm: false } (no false awaitingSync!).
    sentSync.length = 0;
    connectAsDriver();
    assert.equal(window.dog1.state.priorLinkPowerRisk?.label, "Holding");
    assert.equal(window.dog1.state.priorLinkPowerRisk?.unconfirmedArm, false);
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(sentSync.length, 0);
  }

  // (b) Control: cmdProven-only Holding(ack: cmdSeq, sync_ack: null) preserves unconfirmedPowerSeq === 4 until ack >= 4.
  {
    resetPageState();
    nowMs = 7220000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { joints: allZero, ack: null });
    el("arm").click();
    for (let i = 0; i < 4; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    const cmdSeq = window.dog1.state.armConfirm.cmdSeq;
    nowMs += LIMITS.arm_confirm_ms + 50;
    tickCommands(1);
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: cmdSeq, sync_ack: null });
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, 4);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: 4, sync_ack: null });
    assert.equal(window.dog1.state.unconfirmedPowerSeq, null);
  }
});

test("R37 (CARBON-R36-1): armed joint-slider edits made before first Active/Holding frame clear on Fault, remote Disarm demotion, causal Idle non-confirmation, and disconnect while preserving disarmed pre-arm edits", () => {
  const allZero = new Array(12).fill(0);

  function setupArmWithBothEdits(baseNow) {
    resetPageState();
    nowMs = baseNow;
    sentControl.length = 0;
    sentSync.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));

    // Leg 1 (FR, j4): intentional disarmed pre-arm edit (+10 deg) BEFORE clicking Arm!
    el("j4").value = "10";
    el("j4").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[1], true);
    assert.equal(window.dog1.state.armedLegEdited[1], false);

    // Click Arm and emit rising enable:true (still lagging Idle before first Active/Holding frame!).
    el("arm").click();
    tickCommands(3);
    assert.equal(window.dog1.arm.state, "on");
    assert.equal(window.dog1.state.telemetry.mode, "idle");

    // Leg 0 (FL, j1): armed in-flight slider edit (+25 deg) AFTER Arm!
    el("j1").value = "25";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], true);
    assert.equal(window.dog1.state.armedLegEdited[0], true);
    return ws;
  }

  // (1A) Idle -> Arm -> edit FL -> Fault -> Clear fault -> Idle -> Arm: FL cleared to 0, FR pre-arm preserved!
  {
    const ws = setupArmWithBothEdits(7300000);
    nowMs += 20;
    sendTelemetry(ws, "fault", { joints: allZero, ack: lastSentSeq() });
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.legEdited[0], false, "CARBON-R36-1A: armed FL edit survived Fault");
    assert.equal(window.dog1.state.armedLegEdited[0], false);
    assert.equal(el("j1").value, "0.0");
    assert.ok(Math.abs(window.dog1.state.sentJoints[1]) < 1e-6);
    assert.equal(window.dog1.state.legEdited[1], true, "OPUS-R15-6: disarmed FR pre-arm edit must survive Fault");

    el("clear-fault").click();
    tickCommands(1);
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: lastSentSeq() });
    sentControl.length = 0;
    el("arm").click();
    tickCommands(3);
    const rearmCmd = sentControl.find((c) => c.enable === true);
    assert.ok(rearmCmd, "expected re-Arm enable:true command");
    assert.ok(Math.abs(rearmCmd.joints[1]) < 1e-6, `CARBON-R36-1A: re-Arm commanded stale FL target ${rearmCmd.joints[1]}`);
    assert.ok(rearmCmd.joints[4] > 0.15, "disarmed FR pre-arm target should remain intact");
  }

  // (1B) Idle -> Arm -> edit FL -> remote viewer Disarm demotion -> Idle -> reclaim -> Arm!
  {
    const ws = setupArmWithBothEdits(7320000);
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.legEdited[0], false, "CARBON-R36-1B: armed FL edit survived remote Disarm demotion");
    assert.equal(window.dog1.state.armedLegEdited[0], false);
    assert.equal(el("j1").value, "0.0");
    assert.ok(Math.abs(window.dog1.state.sentJoints[1]) < 1e-6);
    assert.equal(window.dog1.state.legEdited[1], true, "NEON-R32-2: disarmed FR pre-arm edit must survive demotion");

    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: 1, driver_epoch: 2 });
    // Reclaim via viewer Disarm -> hello(driver: true) -> Idle(ack) -> Arm.
    el("disarm").click();
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 3, demoted: false, source: "sim" }),
    }));
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: lastSentSeq(), driver_epoch: 3 });
    sentControl.length = 0;
    el("arm").click();
    tickCommands(3);
    const rearmCmd = sentControl.find((c) => c.enable === true);
    assert.ok(rearmCmd && Math.abs(rearmCmd.joints[1]) < 1e-6,
      `CARBON-R36-1B: re-Arm after reclaim commanded stale FL target ${rearmCmd?.joints?.[1]}`);
  }

  // (1C) Idle -> Arm -> edit FL -> causal Idle non-confirmation (both via armConfirm AND via awaitingSync)!
  for (const [idx, viaSync] of [false, true].entries()) {
    const ws = setupArmWithBothEdits(7340000 + idx * 10000);
    const armSeq = lastSentSeq();
    if (viaSync) {
      nowMs += LIMITS.arm_confirm_ms + 50;
      tickCommands(1);
      assert.notEqual(window.dog1.state.awaitingSync, null);
      nowMs += 20;
      sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: window.dog1.state.awaitingSync.syncSeq });
    } else {
      nowMs += 20;
      sendTelemetry(ws, "idle", { joints: allZero, ack: armSeq });
    }
    assert.equal(window.dog1.state.armNotice, "Arm not confirmed: robot still Idle");
    assert.equal(window.dog1.state.legEdited[0], false, `CARBON-R36-1C (viaSync=${viaSync}): armed FL edit survived causal Idle`);
    assert.equal(window.dog1.state.armedLegEdited[0], false);
    assert.equal(el("j1").value, "0.0");
    assert.ok(Math.abs(window.dog1.state.sentJoints[1]) < 1e-6);
    assert.equal(window.dog1.state.legEdited[1], true, `CARBON-R29-3(3) (viaSync=${viaSync}): disarmed FR pre-arm edit lost`);
  }

  // (1D) Idle -> Arm -> edit FL -> WebSocket close clears armed FL edit while preserving disarmed FR edit!
  {
    const ws = setupArmWithBothEdits(7370000);
    ws.readyState = 3;
    ws.dispatchEvent(new Event("close"));
    assert.equal(window.dog1.state.legEdited[0], false, "CARBON-R36-1D: armed FL edit survived disconnect");
    assert.equal(window.dog1.state.armedLegEdited[0], false);
    assert.equal(el("j1").value, "0.0");
    assert.ok(Math.abs(window.dog1.state.sentJoints[1]) < 1e-6);
    assert.equal(window.dog1.state.legEdited[1], true);
  }
});

test("R37 (CARBON-R36-2): #drive-readout omits stale gait/velocities and drops drive inputs across viewer demotion, disconnect + Disarm, and pauseForCausalSync / Holding pauses", () => {
  const allZero = new Array(12).fill(0);

  function startTrotting(baseNow) {
    resetPageState();
    nowMs = baseNow;
    sentControl.length = 0;
    sentSync.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq(), driver_epoch: 1 });
    el("gait").value = "trot";
    el("gait").dispatchEvent(new Event("change"));
    window.dog1.state.keys.add("w");
    nowMs += 50;
    tickCommands(1);
    tickUi();
    assert.match(el("drive-readout").textContent, /^on, trot, vx [1-9]\d* mm\/s/);
    return ws;
  }

  // (2A) Viewer demotion clears keys + lastCommand and never shows stale trot/vx in Idle or other driver's Active.
  {
    const ws = startTrotting(7400000);
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.keys.size, 0, "CARBON-R36-2A: viewer demotion did not drop held keys");
    assert.equal(window.dog1.state.lastCommand, null, "CARBON-R36-2A: viewer demotion did not clear lastCommand");
    assert.doesNotMatch(el("drive-readout").textContent, /trot|vx/,
      `CARBON-R36-2A immediate readout: ${el("drive-readout").textContent}`);
    assert.equal(el("drive-readout").textContent, "active — viewer only: robot Active");

    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: 1, driver_epoch: 2 });
    assert.equal(el("drive-readout").textContent, "disarmed");

    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: 2, driver_epoch: 2 });
    assert.equal(el("drive-readout").textContent, "active — viewer only: robot Active");
  }

  // (2B) WebSocket disconnect + local Disarm / Escape clears keys + lastCommand and omits stale trot/vx.
  {
    const ws = startTrotting(7420000);
    ws.readyState = 3;
    ws.dispatchEvent(new Event("close"));
    assert.equal(window.dog1.state.keys.size, 0, "CARBON-R36-2B: disconnect did not drop held keys");
    assert.equal(window.dog1.state.lastCommand, null, "CARBON-R36-2B: disconnect did not clear lastCommand");
    assert.doesNotMatch(el("drive-readout").textContent, /trot|vx/,
      `CARBON-R36-2B disconnect readout: ${el("drive-readout").textContent}`);
    assert.equal(el("drive-readout").textContent, "active — link lost: last robot state Active (may still be powered)");

    el("disarm").click();
    assert.doesNotMatch(el("drive-readout").textContent, /trot|vx/,
      `CARBON-R36-2B post-Disarm readout: ${el("drive-readout").textContent}`);
    assert.equal(el("drive-readout").textContent, "active — link lost: last robot state Active (may still be powered)");
  }

  // (2C) pauseForCausalSync() and paused Holding/Active (backgroundDisarmBlocked() === true) drop keys,
  //      preserve lastCommand internally, and omit stale trot/vx from #drive-readout!
  {
    const ws = startTrotting(7440000);
    // Transition into Holding -> click Arm to resume -> hold W -> expire armConfirm into pauseForCausalSync().
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: lastSentSeq(), driver_epoch: 1 });
    window.dog1.state.keys.clear();
    el("arm").click();
    for (let i = 0; i < 3; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    window.dog1.state.keys.add("w");
    nowMs += 50;
    tickCommands(1);  // emits trot with vx > 0 while armConfirm is active
    assert.ok(window.dog1.state.lastCommand.vx > 0 && window.dog1.state.lastCommand.gait === "trot");
    const prePauseSeq = window.dog1.state.lastCommand.seq;

    nowMs += LIMITS.arm_confirm_ms + 50;
    tickCommands(1);  // expires into pauseForCausalSync()
    assert.notEqual(window.dog1.state.awaitingSync, null);
    assert.equal(window.dog1.state.keys.size, 0, "CARBON-R36-2C: pauseForCausalSync did not drop held keys");
    assert.equal(window.dog1.state.lastCommand?.seq, prePauseSeq, "lastCommand.seq preserved across pauseForCausalSync");
    assert.doesNotMatch(el("drive-readout").textContent, /trot|vx/,
      `CARBON-R36-2C awaitingSync readout: ${el("drive-readout").textContent}`);

    // Late Active confirm (commands still paused via armUnconfirmed) MUST also omit stale trot/vx!
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: null, sync_ack: window.dog1.state.awaitingSync.syncSeq, driver_epoch: 1 });
    assert.equal(window.dog1.state.armUnconfirmed, true);
    assert.doesNotMatch(el("drive-readout").textContent, /trot|vx/,
      `CARBON-R36-2C late-confirm paused readout: ${el("drive-readout").textContent}`);
    assert.equal(
      el("drive-readout").textContent,
      "active — Arm confirmed late (link stall): commands paused; press Arm to resume or Disarm",
    );
  }
});

test("R38 (NEON-R37-1): viewerIdleSafe rejects post-epoch buffered [Holding/Active, Idle(ack:null)] across Cases 1A/1B/1C and clears on sync_ack alone", () => {
  const allZero = new Array(12).fill(0);

  // Case 1A: driver arms from Idle -> buffered Holding(ack:null) -> demote(e2) -> buffered pre-Arm
  //          Idle(ack:null, sync_ack:null, e2) MUST keep unconfirmedPowerRisk & demotedUnconfirmed true!
  {
    resetPageState();
    nowMs = 9000000;
    const ws = connectAsDriver();
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });

    // Demoted at epoch 2 while pre-Arm buffered Idle(ack:null, sync_ack:null) drains at epoch 2!
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 2 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true, "NEON-R37-1 Case 1A: cleared power risk on unacked Idle");
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    assert.match(el("drive-readout").textContent, /viewer only: prior Arm unconfirmed/);

    // Case 1C: reconnecting as driver right now MUST arm pauseForCausalSync and emit 0 enable:false!
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const wsDrv = latestControlWS();
    wsDrv.readyState = FakeWS.OPEN;
    wsDrv.dispatchEvent(new Event("open"));
    wsDrv.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 3, demoted: false, source: "sim" }),
    }));
    assert.notEqual(window.dog1.state.awaitingSync, null, "NEON-R37-1 Case 1C: reconnectDriver skipped awaitingSync");
    assert.equal(window.dog1.state.priorLinkPowerRisk?.unconfirmedArm, true);
    nowMs += 20;
    sendTelemetry(wsDrv, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 3 });
    nowMs += 50;
    tickCommands(2);
    assert.equal(sentControl.length, 0, "NEON-R37-1 Case 1C: emitted enable:false on trailing pre-Arm Idle");
  }

  // Case 1B: viewer reconnect at epoch 3 receives buffered pre-Arm [Holding(ack:null), Idle(ack:null)] at epoch 3 ->
  //          MUST stay warned until post-epoch causal ack or sync_ack arrives!
  {
    resetPageState();
    nowMs = 9020000;
    const ws1 = connectAsDriver();
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws1, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);

    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 3, demoted: false, source: "sim" }),
    }));
    nowMs += 20;
    sendTelemetry(ws2, "holding", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 3 });
    nowMs += 20;
    sendTelemetry(ws2, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 3 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true, "NEON-R37-1 Case 1B: cleared power risk on buffered [Holding, Idle(ack:null)]");
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    assert.notEqual(window.dog1.state.priorLinkPowerRisk, null);
    assert.match(el("drive-readout").textContent, /viewer only: prior Arm unconfirmed/);

    // Post-epoch Active resolved by sync_ack ALONE (ack: null, sync_ack: 1 -> kills Opus M3e!)
    // clears demotedUnconfirmed & priorLinkPowerRisk while keeping unconfirmedPowerRisk true for live Active,
    // and then subsequent Idle(ack: null) after the other driver drops clears cleanly!
    nowMs += 20;
    sendTelemetry(ws2, "active", { joints: allZero, ack: null, sync_ack: 1, driver_epoch: 3 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    assert.equal(window.dog1.state.demotedUnconfirmed, false, "OPUS-R37-2 M3e: post-epoch Active(sync_ack:1) failed to retire demotedUnconfirmed");
    assert.equal(window.dog1.state.priorLinkPowerRisk, null);
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: false, driver_epoch: 4, demoted: false, source: "sim" }),
    }));
    nowMs += 20;
    sendTelemetry(ws2, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 4 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(el("drive-readout").textContent, "disarmed");
  }
});

test("R38 (OPUS-R37-1): per-process bridge_id resolves post-restart Idle(ack:1) and Active(ack:1) at lower driver_epoch while keeping unacked Idle warned", () => {
  const allZero = new Array(12).fill(0);

  // PROBE-E: B drives on bridge-1 at epoch 5 with an unacked steady-state enable:true -> demoted at epoch 6 ->
  //          bridge restarts as bridge-2 at epoch 1 -> B reconnects as viewer (once and twice) ->
  //          unacked Idle(ack:null, e1) stays warned; acked Idle(ack:1, e1) and sync_ack:1 clear cleanly!
  for (const [idx, clearMode] of ["idleAck", "idleSyncAck", "activeAckThenIdleNull"].entries()) {
    resetPageState();
    nowMs = 9100000 + idx * 10000;
    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 5, bridge_id: "bridge-1", demoted: false, source: "pi" }),
    }));
    sendTelemetry(ws1, "idle", { joints: allZero, ack: null, driver_epoch: 5, bridge_id: "bridge-1" });
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws1, "active", { joints: allZero, ack: lastSentSeq(), driver_epoch: 5, bridge_id: "bridge-1" });
    nowMs += 50;
    tickCommands(1);  // unacked steady-state enable:true on bridge-1 at e5
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, 5);
    assert.equal(window.dog1.state.unconfirmedPowerBridgeId, "bridge-1");

    // Demoted at e6 on bridge-1, then bridge restarts as bridge-2 at e1.
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 6, bridge_id: "bridge-1", demoted: true, source: "pi" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, true);

    // Reconnect as viewer on restarted bridge-2 (driver_epoch: 1 < 5).
    el("connect").click();
    let ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 1, bridge_id: "bridge-2", demoted: false, source: "pi" }),
    }));
    assert.equal(window.dog1.state.priorLinkPowerRisk?.driverEpoch, 5);
    assert.equal(window.dog1.state.priorLinkPowerRisk?.bridgeId, "bridge-1");
    assert.equal(window.dog1.state.demotedUnconfirmed, true);

    // Unacked Idle(ack:null, sync_ack:null) on restarted bridge-2 MUST STILL stay warned!
    nowMs += 20;
    sendTelemetry(ws2, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1, bridge_id: "bridge-2" });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true, `OPUS-R37-1 (${clearMode}): cleared on unacked Idle after restart`);
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    assert.match(el("drive-readout").textContent, /viewer only: prior Arm unconfirmed/);

    // Clicking Connect a second time on bridge-2 MUST preserve bridge-1 origin intact!
    el("connect").click();
    ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 1, bridge_id: "bridge-2", demoted: false, source: "pi" }),
    }));
    assert.equal(window.dog1.state.priorLinkPowerRisk?.bridgeId, "bridge-1");
    assert.equal(window.dog1.state.priorLinkPowerRisk?.driverEpoch, 5);

    if (clearMode === "idleAck") {
      nowMs += 20;
      sendTelemetry(ws2, "idle", { joints: allZero, ack: 1, sync_ack: null, driver_epoch: 1, bridge_id: "bridge-2" });
    } else if (clearMode === "idleSyncAck") {
      nowMs += 20;
      sendTelemetry(ws2, "idle", { joints: allZero, ack: null, sync_ack: 1, driver_epoch: 1, bridge_id: "bridge-2" });
    } else {
      nowMs += 20;
      sendTelemetry(ws2, "active", { joints: allZero, ack: 1, sync_ack: null, driver_epoch: 1, bridge_id: "bridge-2" });
      assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
      assert.equal(window.dog1.state.demotedUnconfirmed, false);
      assert.equal(window.dog1.state.priorLinkPowerRisk, null);
      nowMs += 20;
      sendTelemetry(ws2, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 2, bridge_id: "bridge-2" });
    }
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false, `OPUS-R37-1 (${clearMode}): stayed wedged after bridge restart`);
    assert.equal(window.dog1.state.demotedUnconfirmed, false);
    assert.equal(window.dog1.state.priorLinkPowerRisk, null);
    assert.equal(el("drive-readout").textContent, "disarmed");
  }
});

test("R38 (NEON-R37-2 / CARBON-R37-1 / OPUS-R37-2): armedLegEdited lifecycle invariants, Active/Holding promotion, rejected grace Disarm reset, and all 5 setJoint single-term mutant kills", () => {
  const allZero = new Array(12).fill(0);

  // (1) NEON-R37-2 / CARBON-R37-1 Case A: viewer Active -> Disarm -> edit FL during RTT ->
  //     hello(driver:true) -> Idle(ack) -> Arm -> Fault preserves post-Disarm FL edit with armedLegEdited[0] === false!
  {
    resetPageState();
    nowMs = 9200000;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws, "active", { joints: allZero, ack: 1, driver_epoch: 1 });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));

    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true);
    el("j1").value = "15";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], true);
    assert.equal(window.dog1.state.armedLegEdited[0], false,
      "NEON-R37-2: post-Disarm edit during viewer takeover RTT stamped armedLegEdited[0]=true");

    // Lagging Active before takeover must NOT promote post-Disarm edit while localDisarmPending!
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: 1, driver_epoch: 1 });
    assert.equal(window.dog1.state.armedLegEdited[0], false);

    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 2, demoted: false, source: "sim" }),
    }));
    const dSeq = window.dog1.state.localDisarmSeq;
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: dSeq, driver_epoch: 2 });
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(window.dog1.state.legEdited[0], true);
    assert.equal(window.dog1.state.armedLegEdited[0], false,
      "NEON-R37-2 / CARBON-R37-1 Case A: setJoint !localDisarmPending guard kept armedLegEdited[0] false across disarmConfirmed");
    assert.equal(el("j1").value, "15");

    // Refused Arm -> Fault MUST preserve the intentional post-Disarm FL edit!
    el("arm").click();
    tickCommands(3);
    nowMs += 20;
    sendTelemetry(ws, "fault", { joints: allZero, ack: lastSentSeq(), driver_epoch: 2 });
    assert.equal(window.dog1.state.legEdited[0], true, "NEON-R37-2: post-Disarm FL edit wiped on refused Arm Fault");
    assert.equal(window.dog1.state.armedLegEdited[0], false);
    assert.equal(el("j1").value, "15");
  }

  // (2) CARBON-R37-1 Case B: pre-arm edit promoted on live Active/Holding resets on remote demotion AND disconnect
  //     (while lagging pre-Arm Holding(ack:null) does NOT promote pre-arm edit!).
  for (const [idx, endAction] of ["demote", "close"].entries()) {
    resetPageState();
    nowMs = 9220000 + idx * 10000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("j1").value = "25";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], true);
    assert.equal(window.dog1.state.armedLegEdited[0], false);

    el("arm").click();
    tickCommands(3);
    // Lagging pre-Arm Holding(ack:null) MUST NOT promote FL!
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.armedLegEdited[0], false, "lagging pre-Arm Holding promoted disarmed pre-arm edit");

    // Causal Active(ack: lastSentSeq()) confirms closed-loop actuation -> promotes FL to armedLegEdited[0]=true!
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq(), driver_epoch: 1 });
    assert.equal(window.dog1.state.armedLegEdited[0], true, "CARBON-R37-1 Case B: Active failed to promote pre-arm FL edit");

    if (endAction === "demote") {
      ws.dispatchEvent(new MessageEvent("message", {
        data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim" }),
      }));
    } else {
      ws.readyState = 3;
      ws.dispatchEvent(new Event("close"));
    }
    assert.equal(window.dog1.state.legEdited[0], false, `CARBON-R37-1 Case B (${endAction}): promoted FL edit not reset`);
    assert.equal(window.dog1.state.armedLegEdited[0], false);
    assert.equal(el("j1").value, "0.0");
  }

  // (3) Rejected grace Disarm (isDemoted && !wasDriver) while telemetry is Active resets speculative post-Disarm edit!
  {
    resetPageState();
    nowMs = 9250000;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim" }),
    }));
    sendTelemetry(ws, "active", { joints: allZero, ack: 1, driver_epoch: 2 });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("disarm").click();
    el("j1").value = "18";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], true);
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(window.dog1.state.legEdited[0], false, "rejected grace Disarm while Active left speculative FL edit");
    assert.equal(el("j1").value, "0.0");
  }

  // (4) OPUS-R37-2 single-term deletion mutant kills for ALL 5 terms in setJoint()'s inFlightArmed predicate:
  //     (4a) Term 1: Boolean(state.link?.connected) -> Active -> close -> edit FL leaves armedLegEdited[0] === false!
  {
    resetPageState();
    nowMs = 9260000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "active", { joints: allZero, ack: 1 });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    ws.readyState = 3;
    ws.dispatchEvent(new Event("close"));
    el("j1").value = "15";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], true);
    assert.equal(window.dog1.state.armedLegEdited[0], false,
      "NEON-R37-2 / OPUS-R37-2 (connected): post-disconnect edit stamped armedLegEdited[0]=true");
  }

  //     (4b) Term 2: !state.localDisarmPending (OPUS-R37-2 PROBE-F1 / M9) ->
  //          Driver in Active clicks Disarm -> edits FL while localDisarmPending -> survives demote, close, and Fault!
  for (const [idx, endKind] of ["demote", "close", "fault"].entries()) {
    resetPageState();
    nowMs = 9270000 + idx * 1000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "active", { joints: allZero, ack: 1 });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true);
    const dSeq = window.dog1.state.localDisarmSeq;
    el("j1").value = "25";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], true);
    assert.equal(window.dog1.state.armedLegEdited[0], false, `OPUS-R37-2 M9 (${endKind}): Disarm-pending edit marked armed`);

    if (endKind === "demote") {
      ws.dispatchEvent(new MessageEvent("message", {
        data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim" }),
      }));
    } else if (endKind === "close") {
      ws.readyState = 3;
      ws.dispatchEvent(new Event("close"));
    } else {
      nowMs += 20;
      sendTelemetry(ws, "fault", { joints: allZero, ack: dSeq });
    }
    assert.equal(window.dog1.state.legEdited[0], true, `OPUS-R37-2 M9 (${endKind}): post-Disarm edit wiped`);
    assert.equal(el("j1").value, "25");
  }

  //     (4c) Term 3: arm.state !== "off" in isolation (Idle, arming prelude before tick3, armUnconfirmed===false) -> Fault resets FL!
  {
    resetPageState();
    nowMs = 9280000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    assert.equal(window.dog1.arm.state, "arming");
    assert.equal(window.dog1.state.armUnconfirmed, false);
    assert.equal(window.dog1.state.telemetry.mode, "idle");
    el("j1").value = "20";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.armedLegEdited[0], true, "OPUS-R37-2 (arm.state!=='off'): arming prelude edit not marked armed");
    nowMs += 20;
    sendTelemetry(ws, "fault", { joints: allZero, ack: null });
    assert.equal(window.dog1.state.legEdited[0], false);
    assert.equal(el("j1").value, "0.0");
  }

  //     (4d) Term 4: state.armUnconfirmed in isolation (Idle -> Arm -> tick3 -> timeout -> pauseForCausalSync:
  //          arm.state==='off', telemetry.mode==='idle', armUnconfirmed===true) -> causalIdleSync resets FL!
  {
    resetPageState();
    nowMs = 9290000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    tickCommands(3);
    nowMs += LIMITS.arm_confirm_ms + 50;
    tickCommands(1);
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.telemetry.mode, "idle");
    assert.equal(window.dog1.state.armUnconfirmed, true);
    el("j1").value = "20";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.armedLegEdited[0], true, "OPUS-R37-2 (armUnconfirmed): paused-sync edit not marked armed");
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: window.dog1.state.awaitingSync.syncSeq });
    assert.equal(window.dog1.state.legEdited[0], false);
    assert.equal(el("j1").value, "0.0");
  }

  //     (4e) Term 5: telemetry powered in isolation (OPUS-R37-2 PROBE-F2 / M9e) ->
  //          Holding with arm.state==='off' and armUnconfirmed===false -> edit FL -> Fault resets FL!
  {
    resetPageState();
    nowMs = 9300000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { joints: allZero, ack: null });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.armUnconfirmed, false);
    assert.equal(window.dog1.state.telemetry.mode, "holding");
    el("j1").value = "20";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.armedLegEdited[0], true, "OPUS-R37-2 M9e: Holding edit with arm off not marked armed");
    nowMs += 20;
    sendTelemetry(ws, "fault", { joints: allZero, ack: null });
    assert.equal(window.dog1.state.legEdited[0], false, "OPUS-R37-2 PROBE-F2: Holding edit survived Fault");
    assert.equal(el("j1").value, "0.0");
  }

  // (5) OPUS-R38-1: settled Idle armedLegEdited clear (mode === "idle" && arm.state === "off" && !armUnconfirmed)
  //     and single-term pins for all 3 terms:
  //     (5a) Arm -> tick3 -> lagging pre-Arm Active(ack:null) -> demote -> edit FL -> causal Idle clears armedLegEdited[0]
  //          while preserving legEdited[0];
  //     (5b) arm.state === "off" pin: edit FL during arming prelude + lagging Idle keeps armedLegEdited[0] === true;
  //     (5c) !armUnconfirmed pin: edit FL during awaitingSync + lagging Idle(ack:null) keeps armedLegEdited[0] === true!
  {
    resetPageState();
    nowMs = 9310000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    tickCommands(3);
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.lastConfirmedMode, "idle");
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim" }),
    }));
    el("j1").value = "15";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], true);
    assert.equal(window.dog1.state.armedLegEdited[0], true);
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: 1, driver_epoch: 2 });
    assert.equal(window.dog1.state.legEdited[0], true);
    assert.equal(window.dog1.state.armedLegEdited[0], false,
      "OPUS-R38-1: settled Idle failed to clear post-demotion pre-Arm Active armedLegEdited[0]");
  }
  {
    resetPageState();
    nowMs = 9320000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    el("j1").value = "15";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.armedLegEdited[0], true);
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.armedLegEdited[0], true,
      "OPUS-R38-1 (arm.state==='off'): lagging Idle during arming prelude wiped armedLegEdited[0]");
  }
  {
    resetPageState();
    nowMs = 9330000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    tickCommands(3);
    nowMs += LIMITS.arm_confirm_ms + 50;
    tickCommands(1);
    el("j1").value = "15";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.armedLegEdited[0], true);
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.armedLegEdited[0], true,
      "OPUS-R38-1 (!armUnconfirmed): lagging Idle during awaitingSync wiped armedLegEdited[0]");
  }
});

test("R38 (CARBON-R37-2 / CARBON-R37-3): grace-period viewer Disarm V4 cleanup, unstarted resuming leftArmed causal sync pause, and #drive-readout readoutCommand isolation", () => {
  const allZero = new Array(12).fill(0);

  // (1) CARBON-R37-2 V4: Driver A arms at e1 -> Peer C demotes A at e2 -> inside grace window A clicks Disarm
  //     (localDisarmPending=true) -> Peer C's causal Active(ack:1, e2) arrives BEFORE grace hello(demoted:true, e2) ->
  //     retires demotedUnconfirmed + unconfirmedPowerEpoch while keeping unconfirmedPowerRisk & localDisarmPending ->
  //     grace hello clears localDisarmPending WITHOUT re-latching demotedUnconfirmed -> C drops (e3) ->
  //     A reconnects as viewer (e3) -> Idle(ack:null, e3) clears cleanly!
  {
    resetPageState();
    nowMs = 9400000;
    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws1, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, 1);

    // Peer C takes over at e2 -> demotes A.
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, true);

    // Within 500 ms grace, Operator A clicks Disarm -> localDisarmPending = true.
    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true);

    // Peer C's causal Active(ack: 1, e2) arrives BEFORE Bridge's grace rejection hello(demoted: true)!
    nowMs += 20;
    sendTelemetry(ws1, "active", { joints: allZero, ack: 1, driver_epoch: 2 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(window.dog1.state.demotedUnconfirmed, false,
      "CARBON-R37-2 V4: localDisarmPending blocked post-epoch Active(ack:1) from retiring demotedUnconfirmed");
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, null);

    // Grace rejection hello(driver: false, demoted: true, e2) arrives -> clears localDisarmPending, MUST NOT re-latch demotedUnconfirmed
    // or clear unconfirmedPowerRisk while telemetry is still Active!
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
      "CARBON-R37-2 V4 / CARBON-R38-1: grace rejection hello cleared unconfirmedPowerRisk while robot is still Active");
    assert.equal(window.dog1.state.demotedUnconfirmed, false,
      "CARBON-R37-2 V4: grace rejection hello falsely re-latched demotedUnconfirmed");

    // Peer C disconnects (e3); A reconnects as viewer (e3) -> Idle(ack: null, e3) clears cleanly!
    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: false, driver_epoch: 3, demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, false);
    nowMs += 20;
    sendTelemetry(ws2, "idle", { joints: allZero, ack: null, driver_epoch: 3 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false, "CARBON-R37-2 V4: wedged on Idle(ack:null, e3)");
    assert.equal(window.dog1.state.demotedUnconfirmed, false);
    assert.equal(el("drive-readout").textContent, "disarmed");
  }

  // (2) CARBON-R37-2(2): Holding(ack: 3) -> tick1(seq: 4) -> Arm (resuming, armStartSeq: null) -> Idle(ack: 3)
  //     pauses behind awaitingSync(cmdSeq: 4) with allowDisarmSend=false and zero enable:false,
  //     and resolves cleanly on causal Idle(ack: 4) OR Active(ack: 4)!
  for (const [idx, resolveMode] of ["idle", "active"].entries()) {
    resetPageState();
    nowMs = 9420000 + idx * 10000;
    sentControl.length = 0;
    sentSync.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null });
    el("arm").click();
    tickCommands(3);
    const s3 = lastSentSeq();
    sendTelemetry(ws, "holding", { joints: allZero, ack: s3 });
    nowMs += 50;
    tickCommands(1);  // s4 steady-state enable:true
    const s4 = lastSentSeq();
    el("arm").click();  // arm.state = "resuming", armStartSeq = null, unconfirmedPowerSeq = s4
    assert.equal(window.dog1.arm.state, "resuming");
    assert.equal(window.dog1.state.armStartSeq, null);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, s4);

    sentControl.length = 0;
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: s3 });
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.allowDisarmSend, false, "CARBON-R37-2(2): allowDisarmSend=true while s4 unacked");
    assert.equal(window.dog1.state.awaitingSync?.cmdSeq, s4);
    assert.equal(window.dog1.state.armNotice, "Arm not confirmed: waiting for robot state");
    assert.equal(el("arm").disabled, true);
    nowMs += 50;
    tickCommands(2);
    assert.equal(sentControl.length, 0);

    nowMs += 20;
    sendTelemetry(ws, resolveMode, { joints: allZero, ack: s4 });
    assert.equal(window.dog1.state.awaitingSync, null);
    if (resolveMode === "idle") {
      assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
      assert.equal(window.dog1.state.allowDisarmSend, true);
      assert.equal(window.dog1.state.armNotice, "Arm not confirmed: robot still Idle");
      assert.equal(el("arm").disabled, false);
    } else {
      assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
      assert.equal(window.dog1.state.allowDisarmSend, false);
      assert.equal(window.dog1.state.armUnconfirmed, true);
      assert.match(el("drive-readout").textContent, /^active — Arm confirmed late/);
    }
  }

  // (2b) OPUS-R38-1: joint-mode variant of CARBON-R37-2(2) pinning Block 5 pause-branch resetArmedJointEdits(true):
  //      Holding(ack: s3) -> edit #j1 to 10° -> tick1(s4) -> Arm (resuming) -> Idle(ack: s3) resets armed
  //      slider edits to the Idle snapshot (0.0°) per D32 / CARBON-R15-1, and after late-confirm Active(ack: s4)
  //      at j1=10° + Arm resume, the resumed command targets j1=0 rather than carrying the pre-pause 10° edit!
  {
    resetPageState();
    nowMs = 9440000;
    sentControl.length = 0;
    sentSync.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    tickCommands(3);
    const s3 = lastSentSeq();
    sendTelemetry(ws, "holding", { joints: allZero, ack: s3 });

    el("j1").value = "10";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], true);
    assert.equal(window.dog1.state.armedLegEdited[0], true);
    nowMs += 50;
    tickCommands(1);
    const s4 = lastSentSeq();
    el("arm").click();
    assert.equal(window.dog1.arm.state, "resuming");
    assert.equal(window.dog1.state.armStartSeq, null);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, s4);

    sentControl.length = 0;
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: s3 });
    assert.equal(window.dog1.state.awaitingSync?.cmdSeq, s4);
    assert.equal(window.dog1.state.legEdited[0], false,
      "OPUS-R38-1: Block 5 pause branch failed to reset legEdited[0]");
    assert.equal(window.dog1.state.armedLegEdited[0], false,
      "OPUS-R38-1: Block 5 pause branch failed to reset armedLegEdited[0]");
    assert.equal(el("j1").value, "0.0",
      "OPUS-R38-1: Block 5 pause branch failed to reset #j1 to Idle snapshot");

    // Late-confirm Active(ack: s4) with physical j1=10° -> Arm resume targets the reset Idle pose (j1=0).
    const j10 = [0, (10 * Math.PI) / 180, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: j10, ack: s4 });
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(window.dog1.state.armUnconfirmed, true);
    assert.equal(el("j1").value, "0.0");

    el("arm").click();
    sentControl.length = 0;
    for (let i = 0; i < 4; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    assert.ok(sentControl.length >= 4);
    const resumed = sentControl[sentControl.length - 1];
    assert.equal(resumed.enable, true);
    assert.equal(resumed.gait, "joint");
    assert.equal(resumed.joints[1], 0,
      `OPUS-R38-1: resumed joint command carried pre-pause j1=${resumed.joints[1]} instead of 0`);
  }

  // (3) CARBON-R37-3: #drive-readout NEVER resurrects stale pre-pause trot/vx when clicking Arm from neutral stand!
  {
    resetPageState();
    nowMs = 9450000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq(), driver_epoch: 1 });
    el("gait").value = "trot";
    el("gait").dispatchEvent(new Event("change"));
    window.dog1.state.keys.add("w");
    nowMs += 50;
    tickCommands(1);
    tickUi();
    assert.match(el("drive-readout").textContent, /^on, trot, vx [1-9]\d* mm\/s/);

    // Enter Holding -> click Arm -> hold W -> expire armConfirm into pauseForCausalSync().
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: lastSentSeq(), driver_epoch: 1 });
    window.dog1.state.keys.clear();
    el("arm").click();
    for (let i = 0; i < 3; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    window.dog1.state.keys.add("w");
    nowMs += 50;
    tickCommands(1);
    assert.ok(window.dog1.state.lastCommand.vx > 0 && window.dog1.state.lastCommand.gait === "trot");
    const prePauseSeq = window.dog1.state.lastCommand.seq;

    nowMs += LIMITS.arm_confirm_ms + 50;
    tickCommands(1);
    assert.notEqual(window.dog1.state.awaitingSync, null);
    assert.equal(window.dog1.state.readoutCommand, null);
    assert.equal(window.dog1.state.lastCommand?.seq, prePauseSeq);

    // Resolve awaitingSync to Holding -> switch #gait to stand -> click Arm from neutral controls!
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, sync_ack: window.dog1.state.awaitingSync.syncSeq, driver_epoch: 1 });
    assert.equal(el("drive-readout").textContent, "holding — Arm not confirmed: robot still Holding");
    el("gait").value = "stand";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    assert.equal(window.dog1.arm.state, "resuming");
    assert.doesNotMatch(el("drive-readout").textContent, /trot|vx [1-9]/,
      `CARBON-R37-3: Arm click resurrected stale pre-pause drive readout: ${el("drive-readout").textContent}`);
    assert.equal(el("drive-readout").textContent, "resuming");

    // Next 50 ms command tick refreshes readoutCommand with neutral stand, vx 0.
    nowMs += 50;
    tickCommands(1);
    tickUi();
    assert.equal(el("drive-readout").textContent, "resuming, stand, vx 0 mm/s, vy 0 mm/s, wz 0.00 rad/s");
  }

  // (4) Unbounded-BFS discovery: pre-Arm Idle(ack:null, sync_ack:1) after Active(ack:null, sync_ack:1) ->
  //     Arm -> tick1 MUST NOT falsely trigger isRebootIdleFromArmed when sync_ack is still non-null!
  {
    resetPageState();
    nowMs = 9470000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null });
    el("arm").click();
    nowMs += LIMITS.arm_confirm_ms + 50;
    tickCommands(1);
    const sync1 = window.dog1.state.awaitingSync.syncSeq;
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: null, sync_ack: sync1 });
    assert.equal(window.dog1.state.sawDriverAck, true);
    el("arm").click();
    nowMs += 50;
    tickCommands(1);  // seq 1 enable:true
    assert.equal(window.dog1.arm.state, "resuming");
    assert.equal(window.dog1.state.unconfirmedPowerSeq, 1);

    // Buffered pre-Arm Idle(ack:null, sync_ack:sync1) — Teensy did NOT reboot (sync_ack still valid)!
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: sync1 });
    assert.equal(window.dog1.arm.state, "resuming", "non-reboot Idle(ack:null, sync_ack:1) triggered isRebootIdleFromArmed");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    assert.equal(window.dog1.state.allowDisarmSend, false);
  }
});

test("R39 (NEON-R38-1): driver reconnect after unconfirmed Arm from Idle unconditionally sets requireSync:true so buffered [Holding/Active(ack:null), Idle(ack:null)] emit zero enable:false", () => {
  const allZero = new Array(12).fill(0);

  for (const [idx, bufferedArmed] of ["holding", "active"].entries()) {
    for (const [jIdx, resolveMode] of ["active", "idle"].entries()) {
      resetPageState();
      nowMs = 9500000 + (idx * 2 + jIdx) * 10000;
      sentControl.length = 0;
      sentSync.length = 0;
      el("connect").click();
      const ws1 = latestControlWS();
      ws1.readyState = FakeWS.OPEN;
      ws1.dispatchEvent(new Event("open"));
      ws1.dispatchEvent(new MessageEvent("message", {
        data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, bridge_id: "b1", demoted: false, source: "sim" }),
      }));
      sendTelemetry(ws1, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
      el("arm").click();
      tickCommands(3);
      assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
      assert.equal(window.dog1.state.unconfirmedPowerSeq, 3);

      // Reconnect before first Active/Holding frame (priorLinkPowerRisk.label === null, unconfirmedArm === true).
      sentControl.length = 0;
      sentSync.length = 0;
      nowMs += 20;
      el("connect").click();
      const ws2 = latestControlWS();
      ws2.readyState = FakeWS.OPEN;
      ws2.dispatchEvent(new Event("open"));
      ws2.dispatchEvent(new MessageEvent("message", {
        data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 2, bridge_id: "b1", demoted: false, source: "sim" }),
      }));
      assert.equal(window.dog1.state.priorLinkPowerRisk?.label, null);
      assert.equal(window.dog1.state.priorLinkPowerRisk?.unconfirmedArm, true);
      assert.equal(window.dog1.state.awaitingSync?.requireSync, true,
        `NEON-R38-1 (${bufferedArmed}->${resolveMode}): reconnect with label===null must set requireSync:true`);
      assert.equal(sentSync.length, 1);

      // Buffered pre-sync [Holding/Active(ack:null), Idle(ack:null)] pair MUST keep awaitingSync active,
      // preserve unconfirmedPowerRisk === true, keep #arm disabled, and emit ZERO enable:false commands!
      nowMs += 20;
      sendTelemetry(ws2, bufferedArmed, { joints: allZero, ack: null, sync_ack: null, driver_epoch: 2, bridge_id: "b1" });
      assert.notEqual(window.dog1.state.awaitingSync, null,
        `NEON-R38-1 (${bufferedArmed}): unacked ${bufferedArmed} cleared requireSync awaitingSync`);
      assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
      assert.equal(el("arm").disabled, true);

      nowMs += 20;
      sendTelemetry(ws2, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 2, bridge_id: "b1" });
      assert.notEqual(window.dog1.state.awaitingSync, null,
        `NEON-R38-1 (${bufferedArmed}->idle): buffered Idle cleared awaitingSync`);
      assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
      assert.equal(window.dog1.state.allowDisarmSend, false);
      assert.equal(el("arm").disabled, true);

      nowMs += 50;
      tickCommands(1);
      assert.equal(sentControl.length, 0,
        `NEON-R38-1 (${bufferedArmed}->idle): emitted uncommanded enable:false before sync_ack >= 1`);

      // Causal sync_ack: 1 resolves awaitingSync cleanly.
      nowMs += 20;
      sendTelemetry(ws2, resolveMode, { joints: allZero, ack: null, sync_ack: 1, driver_epoch: 2, bridge_id: "b1" });
      assert.equal(window.dog1.state.awaitingSync, null);
      assert.equal(el("arm").disabled, false);
      if (resolveMode === "idle") {
        assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
        assert.equal(window.dog1.state.allowDisarmSend, true);
      } else {
        assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
        assert.equal(window.dog1.state.armUnconfirmed, true);
        assert.equal(window.dog1.state.allowDisarmSend, false);
        nowMs += 50;
        tickCommands(2);
        assert.equal(sentControl.length, 0);
      }
    }
  }
});

test("R39 (NEON-R38-2): awaitingSyncProven excludes sync_ack-proven frames from isPreArmFrame (PROBE-2A slider promotion and PROBE-2B sawDriverAck brownout disarm)", () => {
  const allZero = new Array(12).fill(0);

  // PROBE-2A: Pre-arm FL edit -> Arm -> tick3 -> timeout -> Active/Holding(ack: null, sync_ack: sSeq)
  //           promotes FL to armedLegEdited[0] === true so demote and close reset FL back to 0.0°!
  for (const [mIdx, armedMode] of ["active", "holding"].entries()) {
    for (const [eIdx, endAction] of ["demote", "close"].entries()) {
      resetPageState();
      nowMs = 9600000 + (mIdx * 2 + eIdx) * 10000;
      const ws = connectAsDriver();
      sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
      el("gait").value = "joint";
      el("gait").dispatchEvent(new Event("change"));
      el("j1").value = "25";
      el("j1").dispatchEvent(new Event("input"));
      assert.equal(window.dog1.state.legEdited[0], true);
      assert.equal(window.dog1.state.armedLegEdited[0], false);

      el("arm").click();
      tickCommands(3);
      nowMs += LIMITS.arm_confirm_ms + 50;
      tickCommands(1);
      assert.notEqual(window.dog1.state.awaitingSync, null);
      assert.equal(window.dog1.state.armStartSeq, 3);
      const sSeq = window.dog1.state.awaitingSync.syncSeq;

      nowMs += 20;
      sendTelemetry(ws, armedMode, { joints: allZero, ack: null, sync_ack: sSeq, driver_epoch: 1 });
      assert.equal(window.dog1.state.awaitingSync, null);
      assert.equal(window.dog1.state.lastConfirmedMode, armedMode);
      assert.equal(window.dog1.state.sawDriverAck, true,
        `NEON-R38-2 PROBE-2A (${armedMode}): sync_ack-proven frame left sawDriverAck=false`);
      assert.equal(window.dog1.state.armedLegEdited[0], true,
        `NEON-R38-2 PROBE-2A (${armedMode}): sync_ack-proven frame failed to promote pre-arm FL edit`);

      if (endAction === "demote") {
        ws.dispatchEvent(new MessageEvent("message", {
          data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim" }),
        }));
      } else {
        ws.readyState = 3;
        ws.dispatchEvent(new Event("close"));
      }
      assert.equal(window.dog1.state.legEdited[0], false,
        `NEON-R38-2 PROBE-2A (${armedMode}/${endAction}): promoted FL edit survived ${endAction}`);
      assert.equal(window.dog1.state.armedLegEdited[0], false);
      assert.equal(el("j1").value, "0.0");
      assert.equal(window.dog1.state.sentJoints[1], 0);
    }
  }

  // PROBE-2B: Active(ack: null, sync_ack: sSeq) sets sawDriverAck === true so subsequent
  //           Arm -> tick1 -> Teensy brownout Idle(ack: null, sync_ack: null) immediately disarms via isRebootIdleFromArmed!
  {
    resetPageState();
    nowMs = 9650000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    nowMs += LIMITS.arm_confirm_ms + 50;
    tickCommands(1);
    const sSeq = window.dog1.state.awaitingSync.syncSeq;

    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: null, sync_ack: sSeq, driver_epoch: 1 });
    assert.equal(window.dog1.state.sawDriverAck, true,
      "NEON-R38-2 PROBE-2B: Active(ack:null, sync_ack:sSeq) left sawDriverAck=false");
    assert.equal(window.dog1.state.lastConfirmedMode, "active");
    assert.equal(el("arm").disabled, false);

    el("arm").click();
    nowMs += 50;
    tickCommands(1);
    assert.equal(window.dog1.arm.state, "resuming");
    assert.equal(window.dog1.state.armStartSeq, 4);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, 4);

    // Teensy brownout emits Idle(ack: null, sync_ack: null) -> must disarm immediately!
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.arm.state, "off",
      "NEON-R38-2 PROBE-2B: brownout Idle(ack:null) failed to disarm after sync_ack-proven Active");
    assert.equal(window.dog1.state.lastConfirmedMode, "idle");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(window.dog1.state.allowDisarmSend, true);
    assert.equal(el("drive-readout").textContent, "disarmed — Arm not confirmed: robot still Idle");
  }
});

test("R39 (CARBON-R38-1 / CARBON-R38-2): grace-period viewer Disarm retires demotedUnconfirmed on post-epoch causal Idle/Fault and passive viewer Disarm/Connect never fabricates own-arm latches", () => {
  const allZero = new Array(12).fill(0);

  // (1) CARBON-R38-1: Arm (e1) -> peer Disarm takeover (e2) -> grace Disarm (localDisarmPending=true) ->
  //     post-epoch causal Idle(ack:1) / Idle(sync_ack:1) / Fault(ack:1) at e2 retires demotedUnconfirmed ->
  //     graceRejectHello clears power risk immediately to "disarmed" -> peer disconnect (e3) -> Idle(ack:null, e3) stays clean!
  for (const [idx, frameSpec] of [
    { mode: "idle", ack: 1, sync_ack: null, legacy: false },
    { mode: "idle", ack: null, sync_ack: 1, legacy: false },
    { mode: "fault", ack: 1, sync_ack: null, legacy: false },
    { mode: "idle", ack: 1, sync_ack: null, legacy: true },
  ].entries()) {
    resetPageState();
    nowMs = 9700000 + idx * 8000;
    const ep1 = frameSpec.legacy ? {} : { driver_epoch: 1, bridge_id: "b1" };
    const ep2 = frameSpec.legacy ? {} : { driver_epoch: 2, bridge_id: "b1" };
    const ep3 = frameSpec.legacy ? {} : { driver_epoch: 3, bridge_id: "b1" };
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, ...ep1, demoted: false, source: "robot" }),
    }));
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, ...ep1 });
    el("arm").click();
    tickCommands(3);
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, frameSpec.legacy ? null : 1);

    // Peer C takes over at e2 with a stop -> demotes A.
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, ...ep2, demoted: true, source: "robot" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, true);

    // Within 500 ms grace, Operator A also clicks Disarm -> localDisarmPending = true.
    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true);

    // Post-epoch causal Idle/Fault arrives BEFORE Bridge's grace rejection hello.
    nowMs += 20;
    sendTelemetry(ws, frameSpec.mode, { joints: allZero, ack: frameSpec.ack, sync_ack: frameSpec.sync_ack, ...ep2 });
    assert.equal(window.dog1.state.demotedUnconfirmed, false,
      `CARBON-R38-1 (${frameSpec.mode}): post-epoch causal frame failed to retire demotedUnconfirmed during localDisarmPending`);
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, null);
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);

    // Grace-rejection hello(driver: false, demoted: true, e2) clears localDisarmPending AND power risk immediately!
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, ...ep2, demoted: true, source: "robot" }),
    }));
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(window.dog1.state.demotedUnconfirmed, false);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false,
      `CARBON-R38-1 (${frameSpec.mode}): graceRejectHello left stale unconfirmedPowerRisk`);
    assert.equal(el("drive-readout").textContent, "disarmed",
      `CARBON-R38-1 (${frameSpec.mode}): stale readout after graceRejectHello: ${el("drive-readout").textContent}`);

    // Peer C disconnects (e3) and 50 Hz Idle(ack: null, e3) streams -> stays cleanly disarmed!
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: false, ...ep3, demoted: false, source: "robot" }),
    }));
    for (let i = 0; i < 3; i += 1) {
      nowMs += 20;
      sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, ...ep3 });
    }
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(window.dog1.state.demotedUnconfirmed, false);
    assert.equal(el("drive-readout").textContent, "disarmed");
  }

  // (1b) Negative guards on graceRejectHello clearPowerRisk():
  //      - stale pre-takeover Idle(ack:2, e1) before graceRejectHello(e2) MUST NOT clear (telEpoch >= helloEpoch);
  //      - unacked Idle(ack:null, sync_ack:null, e2) before graceRejectHello(e2) MUST NOT clear (ack/sync_ack required);
  //      - same-epoch Idle(ack:1, e1) with demotedUnconfirmed===true MUST NOT clear (!demotedUnconfirmed required);
  //      - driver demotion (wasDriver===true) on epoch-less bridge with lagging Idle(ack < localDisarmSeq) MUST NOT clear (hadViewerDisarm required)!
  {
    resetPageState();
    nowMs = 9740000;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 1, bridge_id: "b1", demoted: false, source: "robot" }),
    }));
    sendTelemetry(ws, "active", { joints: allZero, ack: 1, driver_epoch: 1, bridge_id: "b1" });
    el("disarm").click();
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: 2, driver_epoch: 1, bridge_id: "b1" });
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, bridge_id: "b1", demoted: true, source: "robot" }),
    }));
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
      "CARBON-R38-1: stale pre-takeover Idle(e1) must not clear unconfirmedPowerRisk on graceRejectHello(e2)");
  }
  {
    resetPageState();
    nowMs = 9745000;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, bridge_id: "b1", demoted: false, source: "robot" }),
    }));
    sendTelemetry(ws, "active", { joints: allZero, ack: 1, driver_epoch: 2, bridge_id: "b1" });
    el("disarm").click();
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 2, bridge_id: "b1" });
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, bridge_id: "b1", demoted: true, source: "robot" }),
    }));
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
      "CARBON-R38-1: unacked Idle(ack:null, e2) must not clear unconfirmedPowerRisk on graceRejectHello(e2)");
  }
  {
    resetPageState();
    nowMs = 9750000;
    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, bridge_id: "b1", demoted: false, source: "robot" }),
    }));
    sendTelemetry(ws1, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
    el("arm").click();
    tickCommands(3);
    // Reconnect as viewer in same epoch 1 -> demotedUnconfirmed === true.
    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 1, bridge_id: "b1", demoted: false, source: "robot" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    el("disarm").click();
    nowMs += 20;
    sendTelemetry(ws2, "idle", { joints: allZero, ack: 1, driver_epoch: 1, bridge_id: "b1" });
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 1, bridge_id: "b1", demoted: true, source: "robot" }),
    }));
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
      "CARBON-R38-1: same-epoch Idle(ack:1, e1) with demotedUnconfirmed=true must not clear on graceRejectHello(e1)");
  }
  {
    // CARBON-R38-1 / NEON-R43-2 negative guards for `hadViewerDisarm = !wasDriver && state.localDisarmPending`:
    // (1) Unacked Arm -> Disarm -> pre-Arm Idle(ack: s1 < s4) -> driver demotion keeps power risk & demotedUnconfirmed.
    resetPageState();
    nowMs = 9755000;
    const ws = connectAsDriver();  // legacy/epoch-less hello (helloEpoch === null)
    sendTelemetry(ws, "idle", { joints: allZero, ack: null });
    tickCommands(1);
    const s1 = lastSentSeq();
    sendTelemetry(ws, "idle", { joints: allZero, ack: s1 });
    el("arm").click();
    tickCommands(3);  // s4 enable:true (unconfirmedPowerSeq = 4)
    el("disarm").click();  // localDisarmSeq = 5
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: s1 });  // pre-Arm ack < unconfirmedPowerSeq
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
      "CARBON-R38-1: driver demotion (wasDriver=true) must not trigger hadViewerDisarm clearPowerRisk()");

    // (2) Unacked Arm -> Disarm -> non-causal Fault(ack: null) -> driver demotion MUST NOT run
    //     hadViewerDisarm's unconditional Fault clearPowerRisk() (kills mutating !wasDriver in hello(!isDriver)).
    resetPageState();
    nowMs = 9757000;
    const ws2 = connectAsDriver();
    sendTelemetry(ws2, "idle", { joints: allZero, ack: null });
    el("arm").click();
    tickCommands(3);  // unconfirmedPowerSeq = 3
    el("disarm").click();  // localDisarmSeq = 4
    nowMs += 20;
    sendTelemetry(ws2, "fault", { joints: allZero, ack: null, sync_ack: null });
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
      "CARBON-R38-1: driver demotion on non-causal Fault must not trigger hadViewerDisarm Fault clearPowerRisk()");
  }

  // (2A) CARBON-R38-2 Probe 2A: Passive viewer Disarm takeover + second-bystander demotion + disconnect
  //      never stamps unconfirmedPowerEpoch or latches demotedUnconfirmed!
  {
    resetPageState();
    nowMs = 9760000;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 11, bridge_id: "b1", demoted: false, source: "robot" }),
    }));
    sendTelemetry(ws, "active", { joints: allZero, ack: 1, driver_epoch: 11, bridge_id: "b1" });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, null);

    // Passive viewer V clicks Disarm -> takes over at e12 -> sees in-flight Idle(ack:null, e12).
    el("disarm").click();
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 12, bridge_id: "b1", demoted: false, source: "robot" }),
    }));
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 12, bridge_id: "b1" });
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, null,
      "CARBON-R38-2 Probe 2A: driver telemetry fabricated unconfirmedPowerEpoch for passive viewer Disarm takeover");

    // Second bystander C also clicks Disarm, demoting V at e13 -> MUST NOT latch demotedUnconfirmed!
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 13, bridge_id: "b1", demoted: true, source: "robot" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, false,
      "CARBON-R38-2 Probe 2A: passive viewer fabricated demotedUnconfirmed on bystander demotion");

    // Peer C disconnects (e14) -> unacked Idle(ack:null, e14) clears cleanly!
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: false, driver_epoch: 14, bridge_id: "b1", demoted: false, source: "robot" }),
    }));
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 14, bridge_id: "b1" });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(el("drive-readout").textContent, "disarmed");

    // Clicking Connect claims driver cleanly with #arm enabled and zero awaitingSync!
    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 15, bridge_id: "b1", demoted: false, source: "robot" }),
    }));
    nowMs += 20;
    sendTelemetry(ws2, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 15, bridge_id: "b1" });
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(el("drive-readout").textContent, "disarmed");
    assert.equal(el("arm").disabled, false);
  }

  // (2B) CARBON-R38-2 Probe 2B: Passive viewer watches Active(e21) -> clicks Disarm -> observes pre-takeover
  //      Idle(ack:6, e21) -> clicks Connect (driver e22) -> MUST NOT arm awaitingSync or disable #arm!
  {
    resetPageState();
    nowMs = 9780000;
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 21, bridge_id: "b1", demoted: false, source: "robot" }),
    }));
    sendTelemetry(ws1, "active", { joints: allZero, ack: 5, driver_epoch: 21, bridge_id: "b1" });
    el("disarm").click();
    nowMs += 20;
    sendTelemetry(ws1, "idle", { joints: allZero, ack: 6, driver_epoch: 21, bridge_id: "b1" });
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, null);

    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 22, bridge_id: "b1", demoted: false, source: "robot" }),
    }));
    assert.equal(window.dog1.state.priorLinkPowerRisk?.unconfirmedArm, false,
      "CARBON-R38-2 Probe 2B: passive viewer fabricated priorLinkPowerRisk.unconfirmedArm");
    assert.equal(window.dog1.state.awaitingSync, null,
      "CARBON-R38-2 Probe 2B: passive viewer armed false awaitingSync barrier on reconnect");
    assert.equal(sentSync.length, 0);

    nowMs += 20;
    sendTelemetry(ws2, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 22, bridge_id: "b1" });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(el("drive-readout").textContent, "disarmed");
    assert.equal(el("arm").disabled, false);
  }
});

test("R39 (NEON-R38-3 / CARBON-R38-3 / OPUS-R38-2): Block 1 causal non-confirmation, Idle armIfNeutral(), and Fault drop drive inputs and clear stale readoutCommand", () => {
  const allZero = new Array(12).fill(0);

  // (1) Block 1 causal Idle(ack: cmdSeq) non-confirmation after holding W in trot:
  //     drops keys, clears readoutCommand, omits trot/vx immediately AND after switching to stand + clicking Arm!
  {
    resetPageState();
    nowMs = 9800000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("gait").value = "trot";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    tickCommands(3);
    const armSeq = lastSentSeq();
    assert.equal(window.dog1.state.armConfirm?.cmdSeq, armSeq);

    window.dog1.state.keys.add("w");
    nowMs += 50;
    tickCommands(1);
    assert.equal(window.dog1.state.readoutCommand?.gait, "trot");
    assert.ok(window.dog1.state.readoutCommand.vx > 0);

    // Teensy refuses Arm (causal Idle with ack === armSeq).
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: armSeq, driver_epoch: 1 });
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.keys.size, 0, "NEON-R38-3: Block 1 Idle non-confirmation did not drop held keys");
    assert.equal(window.dog1.state.readoutCommand, null, "NEON-R38-3: Block 1 Idle non-confirmation left readoutCommand");
    assert.equal(el("drive-readout").textContent, "disarmed — Arm not confirmed: robot still Idle");

    el("gait").value = "stand";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    assert.equal(window.dog1.arm.state, "arming");
    assert.equal(el("drive-readout").textContent, "arming");
  }

  // (2) Block 1 causal Holding(ack: cmdSeq) non-confirmation after holding W in trot:
  //     drops keys, clears readoutCommand, omits trot/vx immediately AND after switching to stand + clicking Arm!
  {
    resetPageState();
    nowMs = 9820000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws, "holding", { joints: allZero, ack: lastSentSeq(), driver_epoch: 1 });
    el("gait").value = "trot";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    for (let i = 0; i < 3; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    const resumeSeq = window.dog1.state.armConfirm.cmdSeq;
    window.dog1.state.keys.add("w");
    nowMs += 50;
    tickCommands(1);
    assert.ok(window.dog1.state.readoutCommand.vx > 0);

    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: resumeSeq, driver_epoch: 1 });
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.keys.size, 0, "NEON-R38-3: Block 1 Holding non-confirmation did not drop held keys");
    assert.equal(window.dog1.state.readoutCommand, null, "NEON-R38-3: Block 1 Holding non-confirmation left readoutCommand");
    assert.equal(el("drive-readout").textContent, "holding — Arm not confirmed: robot still Holding");

    el("gait").value = "stand";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    assert.equal(window.dog1.arm.state, "resuming");
    assert.equal(el("drive-readout").textContent, "resuming");
  }

  // (3) CARBON-R38-3: Idle armIfNeutral() clears readoutCommand unconditionally even when allowDisarmSend === true!
  {
    resetPageState();
    nowMs = 9840000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.allowDisarmSend, true);

    el("gait").value = "trot";
    el("gait").dispatchEvent(new Event("change"));
    window.dog1.state.keys.add("w");
    nowMs += 50;
    tickCommands(1);
    assert.equal(window.dog1.state.readoutCommand?.gait, "trot");
    assert.ok(window.dog1.state.readoutCommand.vx > 0);

    // Release W, switch #gait to stand, click Arm before the next 50 ms tick.
    window.dog1.state.keys.clear();
    el("gait").value = "stand";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    assert.equal(window.dog1.arm.state, "arming");
    assert.equal(window.dog1.state.readoutCommand, null,
      "CARBON-R38-3: armIfNeutral() in Idle did not clear stale readoutCommand");
    assert.equal(el("drive-readout").textContent, "arming",
      `CARBON-R38-3: Idle Arm click resurrected stale readout: ${el("drive-readout").textContent}`);
  }

  // (4) OPUS-R38-2: Holding W in trot into Fault calls dropDrive() so next Fault and Clear fault ticks
  //     emit vx: 0 and omit stale velocity from #drive-readout (matching docs/decisions.md verbatim)!
  {
    resetPageState();
    nowMs = 9860000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq(), driver_epoch: 1 });
    el("gait").value = "trot";
    el("gait").dispatchEvent(new Event("change"));
    window.dog1.state.keys.add("w");
    nowMs += 50;
    tickCommands(1);
    assert.ok(window.dog1.state.lastCommand.vx > 0);

    // Fault arrives while W is still held.
    sentControl.length = 0;
    nowMs += 20;
    sendTelemetry(ws, "fault", { joints: allZero, ack: lastSentSeq(), driver_epoch: 1 });
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.keys.size, 0, "OPUS-R38-2: Fault branch did not call dropDrive()");
    assert.equal(window.dog1.state.readoutCommand, null);
    assert.equal(el("drive-readout").textContent, "disarmed");

    // Next Fault tick emits vx === 0 and readout shows vx 0 mm/s (never stale 360 mm/s).
    nowMs += 50;
    tickCommands(1);
    assert.equal(sentControl.length, 1);
    assert.equal(sentControl[0].enable, false);
    assert.equal(sentControl[0].vx, 0, `OPUS-R38-2: Fault tick kept stale vx=${sentControl[0].vx}`);
    assert.doesNotMatch(el("drive-readout").textContent, /vx [1-9]/,
      `OPUS-R38-2: Fault readout kept stale velocity: ${el("drive-readout").textContent}`);

    // Clicking Clear fault emits clear_fault: true with vx === 0!
    el("clear-fault").click();
    sentControl.length = 0;
    nowMs += 50;
    tickCommands(1);
    assert.equal(sentControl.length, 1);
    assert.equal(sentControl[0].clear_fault, true);
    assert.equal(sentControl[0].vx, 0, `OPUS-R38-2: Clear fault tick kept stale vx=${sentControl[0].vx}`);
    assert.doesNotMatch(el("drive-readout").textContent, /vx [1-9]/);
  }
});

test("R40 (NEON-R39-1): canClearFault() stays disabled during localDisarmPending on unconfirmed Fault frames and unlocks on causal Disarm ack", () => {
  const allZero = new Array(12).fill(0);

  // (1) Pre-takeover viewer Disarm + buffered Fault(ack: null) after hello(driver: true):
  //     #clear-fault MUST stay disabled and clicking it MUST emit zero clear_fault: true frames
  //     until causal Fault(ack >= localDisarmSeq) confirms Disarm.
  {
    resetPageState();
    nowMs = 9900000;
    sentControl.length = 0;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws, "active", { joints: allZero, ack: 5, driver_epoch: 1 });

    // Viewer clicks Disarm to take over; server grants driver seat and app sends sequenced Disarm.
    el("disarm").click();
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 2, demoted: false, source: "sim" }),
    }));
    const disarmSeq = window.dog1.state.localDisarmSeq;
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(typeof disarmSeq, "number");

    // Buffered pre-takeover Fault(ack: null) arrives before Teensy acks disarmSeq.
    nowMs += 20;
    sendTelemetry(ws, "fault", { joints: allZero, ack: null, driver_epoch: 2 });
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(el("arm").disabled, true);
    assert.equal(el("clear-fault").disabled, true,
      "NEON-R39-1: #clear-fault enabled on unconfirmed pre-takeover Fault(ack:null) during localDisarmPending");
    assert.match(el("drive-readout").textContent, /Disarm not confirmed: waiting for robot state/);

    // Clicking #clear-fault while localDisarmPending MUST NOT latch clearFault or emit clear_fault: true.
    sentControl.length = 0;
    el("clear-fault").dispatchEvent(new Event("click"));
    assert.equal(window.dog1.state.clearFault, 0);
    nowMs += 50;
    tickCommands(1);
    assert.equal(sentControl.filter((c) => c.clear_fault === true).length, 0,
      "NEON-R39-1: clicking #clear-fault during localDisarmPending emitted clear_fault: true");

    // Causal Fault(ack >= disarmSeq) confirms Disarm and unlocks #clear-fault cleanly.
    nowMs += 20;
    sendTelemetry(ws, "fault", { joints: allZero, ack: disarmSeq, driver_epoch: 2 });
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(el("clear-fault").disabled, false);
    assert.doesNotMatch(el("drive-readout").textContent, /Disarm not confirmed/);
    sentControl.length = 0;
    el("clear-fault").click();
    nowMs += 50;
    tickCommands(1);
    assert.equal(sentControl.length, 1);
    assert.equal(sentControl[0].clear_fault, true);
  }

  // (2) Active driver Disarm + pre-Disarm Fault(ack < localDisarmSeq):
  //     #clear-fault MUST stay disabled until Fault(ack >= localDisarmSeq) confirms Disarm.
  {
    resetPageState();
    nowMs = 9920000;
    sentControl.length = 0;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    const activeAck = lastSentSeq();
    sendTelemetry(ws, "active", { joints: allZero, ack: activeAck, driver_epoch: 1 });

    // Driver clicks Disarm -> localDisarmSeq > activeAck.
    el("disarm").click();
    const disarmSeq = window.dog1.state.localDisarmSeq;
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.ok(disarmSeq > activeAck);

    // Pre-Disarm Fault(ack === activeAck < disarmSeq) must keep #clear-fault disabled and emit zero clear_fault.
    nowMs += 20;
    sendTelemetry(ws, "fault", { joints: allZero, ack: activeAck, driver_epoch: 1 });
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(el("clear-fault").disabled, true,
      "NEON-R39-1: #clear-fault enabled on pre-Disarm Fault(ack < localDisarmSeq)");
    sentControl.length = 0;
    el("clear-fault").dispatchEvent(new Event("click"));
    nowMs += 50;
    tickCommands(1);
    assert.equal(sentControl.filter((c) => c.clear_fault === true).length, 0);

    // Causal Fault(ack === disarmSeq) unlocks #clear-fault.
    nowMs += 20;
    sendTelemetry(ws, "fault", { joints: allZero, ack: disarmSeq, driver_epoch: 1 });
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(el("clear-fault").disabled, false);
    sentControl.length = 0;
    el("clear-fault").click();
    nowMs += 50;
    tickCommands(1);
    assert.equal(sentControl[0].clear_fault, true);
  }
});

test("R40 (NEON-R39-2): Block 2 awaitingSync resolution, Block 4 prelude abort, and Block 5 leftArmed else all drop held drive keys", () => {
  const allZero = new Array(12).fill(0);

  function connectAsDriver() {
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    return ws;
  }

  // (1) Block 5 leftArmed else — REPRO 2A: Teensy brownout Active(trot + W) -> Idle(ack: null)
  //     MUST call dropDrive() so post-brownout Idle ticks emit vx === 0, readout is clean, and #arm works.
  {
    resetPageState();
    nowMs = 9940000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq(), driver_epoch: 1 });
    el("gait").value = "trot";
    el("gait").dispatchEvent(new Event("change"));
    window.dog1.state.keys.add("w");
    nowMs += 50;
    tickCommands(1);
    assert.ok(window.dog1.state.lastCommand.vx > 0);
    // Ack the steady-state command so sawDriverAck === true and brownout Idle(ack: null) hits Block 5 else.
    sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq(), driver_epoch: 1 });

    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.keys.size, 0, "NEON-R39-2 (Block 5 brownout): held W survived Active -> Idle");
    assert.equal(window.dog1.state.readoutCommand, null);
    assert.equal(el("drive-readout").textContent, "disarmed");

    sentControl.length = 0;
    nowMs += 50;
    tickCommands(1);
    assert.equal(sentControl.length, 1);
    assert.equal(sentControl[0].vx, 0, `NEON-R39-2 (Block 5 brownout): post-brownout Idle emitted vx=${sentControl[0].vx}`);
    assert.doesNotMatch(el("drive-readout").textContent, /vx [1-9]/);

    el("gait").value = "stand";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    assert.equal(window.dog1.arm.state, "arming", "NEON-R39-2 (Block 5 brownout): latched key blocked #arm");
  }

  // (2) Block 5 leftArmed else — REPRO 2B: Holding(trot) -> resuming Tick 1 + W -> causal Idle(ack: tick1Seq)
  //     MUST call dropDrive() so Idle ticks emit vx === 0 and subsequent #arm is unblocked.
  {
    resetPageState();
    nowMs = 9960000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws, "holding", { joints: allZero, ack: lastSentSeq(), driver_epoch: 1 });
    el("gait").value = "trot";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    assert.equal(window.dog1.arm.state, "resuming");
    nowMs += 50;
    tickCommands(1);  // Tick 1 of resuming (armConfirm still null, armStartSeq = tick1Seq)
    const tick1Seq = lastSentSeq();
    window.dog1.state.keys.add("w");

    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: tick1Seq, driver_epoch: 1 });
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.keys.size, 0, "NEON-R39-2 (Block 5 resuming Tick 1): held W survived causal Holding -> Idle");
    assert.equal(el("drive-readout").textContent, "disarmed — Arm not confirmed: robot still Idle");

    sentControl.length = 0;
    nowMs += 50;
    tickCommands(1);
    assert.equal(sentControl[0].vx, 0, `NEON-R39-2 (Block 5 resuming Tick 1): Idle emitted vx=${sentControl[0].vx}`);
    assert.doesNotMatch(el("drive-readout").textContent, /vx [1-9]/);

    el("gait").value = "stand";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    assert.equal(window.dog1.arm.state, "arming", "NEON-R39-2 (Block 5 resuming Tick 1): latched key blocked #arm");
  }

  // (3) Block 4 prelude abort — REPRO 2C: Idle -> arming Tick 1 + W -> late Active(ack: null)
  //     MUST call dropDrive() so held W does not block #arm when resuming from armUnconfirmed pause.
  {
    resetPageState();
    nowMs = 9980000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("gait").value = "trot";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    assert.equal(window.dog1.arm.state, "arming");
    nowMs += 50;
    tickCommands(1);  // arm.count < arm.low -> Block 4 prelude abort on unexpected Active
    window.dog1.state.keys.add("w");

    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.armUnconfirmed, true);
    assert.equal(window.dog1.state.keys.size, 0, "NEON-R39-2 (Block 4 prelude abort): held W survived late Active pause");
    assert.equal(window.dog1.state.readoutCommand, null);
    assert.match(el("drive-readout").textContent, /Arm confirmed late \(link stall\): commands paused/);

    el("arm").click();
    assert.equal(window.dog1.arm.state, "resuming", "NEON-R39-2 (Block 4 prelude abort): latched key blocked #arm resume");
  }

  // (4) Block 2 awaitingSync causal resolution — REPRO 2D:
  //     (a) causal Idle resolution with W held during awaitingSync -> vx === 0, clean readout, #arm unblocked.
  //     (b) late-arm Active resolution with W held during awaitingSync -> keys cleared, #arm resume unblocked.
  for (const [idx, resolvedMode] of ["idle", "active"].entries()) {
    resetPageState();
    nowMs = 10000000 + idx * 20000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("gait").value = "trot";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    tickCommands(3);
    const armSeq = lastSentSeq();
    // Expire armConfirm -> enters awaitingSync.
    nowMs += LIMITS.arm_confirm_ms + 50;
    tickCommands(1);
    assert.notEqual(window.dog1.state.awaitingSync, null);

    // Operator presses W while paused in awaitingSync.
    window.dog1.state.keys.add("w");

    nowMs += 20;
    sendTelemetry(ws, resolvedMode, { joints: allZero, ack: armSeq, driver_epoch: 1 });
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(window.dog1.state.keys.size, 0,
      `NEON-R39-2 (Block 2 ${resolvedMode}): held W survived awaitingSync causal resolution`);
    assert.equal(window.dog1.state.readoutCommand, null);

    if (resolvedMode === "idle") {
      assert.equal(el("drive-readout").textContent, "disarmed — Arm not confirmed: robot still Idle");
      sentControl.length = 0;
      nowMs += 50;
      tickCommands(1);
      assert.equal(sentControl[0].vx, 0, `NEON-R39-2 (Block 2 idle): post-resolution Idle emitted vx=${sentControl[0].vx}`);
      assert.doesNotMatch(el("drive-readout").textContent, /vx [1-9]/);
      el("gait").value = "stand";
      el("gait").dispatchEvent(new Event("change"));
      el("arm").click();
      assert.equal(window.dog1.arm.state, "arming", "NEON-R39-2 (Block 2 idle): latched key blocked #arm");
    } else {
      assert.match(el("drive-readout").textContent, /Arm confirmed late \(link stall\): commands paused/);
      el("arm").click();
      assert.equal(window.dog1.arm.state, "resuming", "NEON-R39-2 (Block 2 active): latched key blocked #arm resume");
    }
  }
});

test("R41 (CARBON-R40-1): grace-rejected viewer Disarm clears deferred power risk on Fault(ack:null) without fabricating reconnect barriers", () => {
  const allZero = new Array(12).fill(0);

  // (1) Unconfirmed Arm -> demote -> viewer Disarm -> Fault(ack: null) -> graceRejectHello -> Connect as driver:
  //     must clear unconfirmedPowerRisk, demotedUnconfirmed, and priorLinkPowerRisk immediately on graceRejectHello
  //     so reconnecting as driver never fabricates priorLinkPowerRisk.unconfirmedArm or an unnecessary requireSync barrier.
  {
    resetPageState();
    nowMs = 10100000;
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim", bridge_id: "b1" }),
    }));
    sendTelemetry(ws1, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });

    // Arm (unconfirmed on wire) -> demote -> viewer Disarm -> Fault(ack: null) -> graceRejectHello.
    el("arm").click();
    tickCommands(3);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim", bridge_id: "b1" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, true);

    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true);

    nowMs += 20;
    sendTelemetry(ws1, "fault", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 2, bridge_id: "b1" });
    assert.equal(window.dog1.state.localDisarmPending, true);

    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim", bridge_id: "b1" }),
    }));
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false,
      "CARBON-R40-1: graceRejectHello on Fault(ack:null) left unconfirmedPowerRisk=true");
    assert.equal(window.dog1.state.demotedUnconfirmed, false,
      "CARBON-R40-1: graceRejectHello on Fault(ack:null) left demotedUnconfirmed=true");
    assert.equal(window.dog1.state.priorLinkPowerRisk, null);
    assert.equal(el("drive-readout").textContent, "disarmed");

    // Reconnecting as driver after Fault + graceRejectHello must not fabricate priorLinkPowerRisk or requireSync.
    sentSync.length = 0;
    nowMs += 20;
    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 3, demoted: false, source: "sim", bridge_id: "b1" }),
    }));
    assert.equal(window.dog1.state.priorLinkPowerRisk, null,
      "CARBON-R40-1: Connect after Fault + graceRejectHello fabricated priorLinkPowerRisk");
    assert.equal(window.dog1.state.awaitingSync, null,
      "CARBON-R40-1: Connect after Fault + graceRejectHello armed unnecessary requireSync barrier");
    assert.equal(sentSync.length, 0);
    assert.equal(el("drive-readout").textContent, "disarmed");
  }

  // (2) Confirmed Active -> demote -> viewer Disarm -> Fault(ack: null) -> graceRejectHello:
  //     demotedUnconfirmed is already false, but Fault arrives with ack: null while localDisarmPending === true;
  //     graceRejectHello must clear deferred unconfirmedPowerRisk cleanly.
  {
    resetPageState();
    nowMs = 10120000;
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim", bridge_id: "b1" }),
    }));
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq(), driver_epoch: 1, bridge_id: "b1" });

    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim", bridge_id: "b1" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, false);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);

    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true);

    nowMs += 20;
    sendTelemetry(ws, "fault", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 2, bridge_id: "b1" });
    assert.equal(window.dog1.state.localDisarmPending, true);

    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim", bridge_id: "b1" }),
    }));
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false,
      "CARBON-R40-1: confirmed Active -> demote -> disarm -> Fault(ack:null) -> graceRejectHello kept unconfirmedPowerRisk");
    assert.equal(window.dog1.state.demotedUnconfirmed, false);
    assert.equal(window.dog1.state.priorLinkPowerRisk, null);
    assert.equal(el("drive-readout").textContent, "disarmed");
  }
});

test("R41 (CARBON-R40-2): viewer Disarm during Active in joint mode never flashes or flickers D44 warning before driver seating", () => {
  const outOfBand = new Array(12).fill(0);
  outOfBand[1] = 1.45;  // well outside D44 arming band for FL joint A

  resetPageState();
  nowMs = 10140000;
  sentControl.length = 0;
  el("connect").click();
  const ws = latestControlWS();
  ws.readyState = FakeWS.OPEN;
  ws.dispatchEvent(new Event("open"));
  ws.dispatchEvent(new MessageEvent("message", {
    data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
  }));
  sendTelemetry(ws, "active", { joints: outOfBand, ack: 5, driver_epoch: 1 });
  el("gait").value = "joint";
  el("gait").dispatchEvent(new Event("change"));
  assert.equal(window.dog1.state.gait, "joint");
  assert.equal(el("leg-FL-warn").textContent, "");

  // Viewer clicks Disarm while watching Active: must NOT flash D44 warning while !driverDisarmPending().
  el("disarm").click();
  assert.equal(window.dog1.state.localDisarmPending, true);
  assert.equal(el("leg-FL-warn").textContent, "",
    "CARBON-R40-2: viewer Disarm flashed false D44 pose warning on Active before hello(driver:true)");
  assert.equal(el("drive-readout").textContent, "active — viewer only: robot Active");

  // Next 50 Hz Active frame arrives before hello: stays cleanly empty (no flicker).
  nowMs += 20;
  sendTelemetry(ws, "active", { joints: outOfBand, ack: 6, driver_epoch: 1 });
  assert.equal(el("leg-FL-warn").textContent, "");

  // Grace rejection keeps viewer on Active with no D44 warning flash.
  ws.dispatchEvent(new MessageEvent("message", {
    data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 1, demoted: true, source: "sim" }),
  }));
  assert.equal(window.dog1.state.localDisarmPending, false);
  assert.equal(el("leg-FL-warn").textContent, "");

  // Subsequent viewer Disarm that succeeds (hello(driver: true)) shows D44 warning only once seated as driver.
  el("disarm").click();
  assert.equal(el("leg-FL-warn").textContent, "",
    "CARBON-R40-2: viewer Disarm flashed D44 warning ahead of driver takeover hello");
  nowMs += 20;
  sendTelemetry(ws, "active", { joints: outOfBand, ack: 7, driver_epoch: 1 });
  assert.equal(el("leg-FL-warn").textContent, "");
  ws.dispatchEvent(new MessageEvent("message", {
    data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 2, demoted: false, source: "sim" }),
  }));
  assert.equal(window.dog1.state.localDisarmPending, true);
  assert.match(el("leg-FL-warn").textContent, /arming will fault \(pose\)/);
});

test("R41 (OPUS-R40-1): acked Active driver experiencing serial loss/reopen Holding(ack:null, sync_ack:null, same epoch) retains power risk and gates Arm until causal ack", () => {
  const allZero = new Array(12).fill(0);

  for (const [idx, followUp] of ["resume", "disarm", "lagIdleAfterUnackedTick"].entries()) {
    resetPageState();
    nowMs = 10160000 + idx * 20000;
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    const armSeq = lastSentSeq();
    sendTelemetry(ws, "active", { joints: allZero, ack: armSeq, driver_epoch: 1 });
    assert.equal(window.dog1.state.sawDriverAck, true);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);

    if (followUp === "lagIdleAfterUnackedTick") {
      // One more steady-state enable:true tick leaves unconfirmedPowerSeq set on the wire right before serial loss.
      nowMs += 50;
      tickCommands(1);
      assert.equal(window.dog1.state.unconfirmedPowerSeq, lastSentSeq());
    }

    // Serial loss (_lost) -> reopen (_try_reopen) after 0.5 s > 300 ms COMMAND_TIMEOUT_MS:
    // Bridge resets acks (link_reset=True) at unchanged driver_epoch and Teensy reports Holding(ack:null, sync_ack:null).
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
      `OPUS-R40-1 (${followUp}): serial-reopen Holding(ack:null) dropped unconfirmedPowerRisk`);
    assert.equal(window.dog1.state.sawDriverAck, false,
      `OPUS-R40-1 (${followUp}): serial-reopen Holding(ack:null) failed to clear sawDriverAck`);
    assert.match(el("drive-readout").textContent, /robot Holding: press Arm to resume/);

    if (followUp === "resume") {
      // Press Arm to resume from post-reopen Holding: Arm must stay gated until causal ack >= resumeSeq.
      el("arm").click();
      assert.equal(window.dog1.arm.state, "resuming");
      assert.equal(el("arm").disabled, true);
      tickCommands(3);
      const resumeSeq = lastSentSeq();
      assert.notEqual(window.dog1.state.armConfirm, null);
      assert.equal(window.dog1.state.armConfirm.cmdSeq, resumeSeq);
      assert.equal(el("arm").disabled, true);

      // Additional unacked Holding(ack:null) must not confirm resume or unlock #arm.
      nowMs += 20;
      sendTelemetry(ws, "holding", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
      assert.notEqual(window.dog1.state.armConfirm, null);
      assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
      assert.equal(el("arm").disabled, true);

      // Causal Active(ack: resumeSeq) resolves confirmation cleanly.
      nowMs += 20;
      sendTelemetry(ws, "active", { joints: allZero, ack: resumeSeq, sync_ack: null, driver_epoch: 1 });
      assert.equal(window.dog1.state.armConfirm, null);
      assert.equal(window.dog1.state.sawDriverAck, true);
      assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    } else if (followUp === "disarm") {
      // Press Disarm from post-reopen Holding(ack:null): Arm must stay gated across unacked Idle(ack:null)
      // until causal Idle(ack >= localDisarmSeq) confirms the stop.
      el("disarm").click();
      const disarmSeq = window.dog1.state.localDisarmSeq;
      assert.equal(window.dog1.state.localDisarmPending, true);
      assert.equal(typeof disarmSeq, "number");
      assert.equal(el("arm").disabled, true);

      nowMs += 20;
      sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
      assert.equal(window.dog1.state.localDisarmPending, true,
        "OPUS-R40-1 (disarm): unacked Idle(ack:null) cleared localDisarmPending");
      assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
      assert.equal(el("arm").disabled, true);

      nowMs += 20;
      sendTelemetry(ws, "idle", { joints: allZero, ack: disarmSeq, sync_ack: null, driver_epoch: 1 });
      assert.equal(window.dog1.state.localDisarmPending, false);
      assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
      assert.equal(el("arm").disabled, false);
      assert.equal(el("drive-readout").textContent, "disarmed");
    } else {
      // After post-reopen Holding(ack:null) clears sawDriverAck, a subsequent unacked Idle(ack:null)
      // with an unacked enable:true still on the wire MUST NOT trigger isRebootIdleFromArmed:
      // it must pause behind awaitingSync, retain power risk, and keep #arm gated until causal proof.
      nowMs += 20;
      sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
      assert.notEqual(window.dog1.state.awaitingSync, null,
        "OPUS-R40-1 (lagIdleAfterUnackedTick): post-reopen Holding(ack:null)->Idle(ack:null) bypassed awaitingSync");
      assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
        "OPUS-R40-1 (lagIdleAfterUnackedTick): dropped unconfirmedPowerRisk without causal ack");
      assert.equal(window.dog1.state.allowDisarmSend, false);
      assert.equal(el("arm").disabled, true);

      // Causal sync_ack resolves awaitingSync and clears power risk cleanly.
      const syncSeq = window.dog1.state.awaitingSync.syncSeq;
      nowMs += 20;
      sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: syncSeq, driver_epoch: 1 });
      assert.equal(window.dog1.state.awaitingSync, null);
      assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
      assert.equal(el("arm").disabled, false);
    }
  }
});

test("R41 (M8): connect() calls dropDrive() to clear held keyboard keys and gamepad state across direct reconnect", () => {
  const allZero = new Array(12).fill(0);
  resetPageState();
  nowMs = 10200000;
  sentControl.length = 0;

  const ws1 = connectAsDriver();
  sendTelemetry(ws1, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
  el("gait").value = "trot";
  el("gait").dispatchEvent(new Event("change"));

  // Simulate held drive key + stale active pad snapshot on live connection, then click #connect directly
  // (RobotLink.close() suppresses old socket close events, so connect()'s own dropDrive() must clear them).
  window.dog1.state.keys.add("w");
  window.dog1.state.pad = { vx: 200, vy: 50, wz: 0.4, active: true };
  assert.equal(window.dog1.state.keys.size, 1);
  assert.equal(window.dog1.state.pad.active, true);

  el("connect").click();
  assert.equal(window.dog1.state.keys.size, 0, "M8: connect() failed to clear held state.keys via dropDrive()");
  assert.equal(window.dog1.state.pad.active, false, "M8: connect() failed to clear active state.pad via dropDrive()");
  assert.equal(window.dog1.state.pad.vx, 0);
  assert.equal(window.dog1.state.pad.vy, 0);
  assert.equal(window.dog1.state.pad.wz, 0);

  // New connection must emit zero drive velocity and allow immediate Arm without stale key interference.
  const ws2 = latestControlWS();
  ws2.readyState = FakeWS.OPEN;
  ws2.dispatchEvent(new Event("open"));
  ws2.dispatchEvent(new MessageEvent("message", {
    data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 2, demoted: false, source: "sim" }),
  }));
  sendTelemetry(ws2, "idle", { joints: allZero, ack: null, driver_epoch: 2 });
  sentControl.length = 0;
  nowMs += 50;
  tickCommands(1);
  assert.equal(sentControl.length, 1);
  assert.equal(sentControl[0].vx, 0, `M8: post-connect Idle tick leaked vx=${sentControl[0].vx}`);
  el("arm").click();
  assert.equal(window.dog1.arm.state, "arming", "M8: stale key across connect() blocked #arm");
});

test("R42 (NEON-R41-1 / OPUS-R42-2): causal driver Fault during localDisarmPending clears current-session and carried-over prior-link power risk without fabricating demotedUnconfirmed or reconnect barriers", () => {
  const allZero = new Array(12).fill(0);

  // (1) Case Y (two clients): confirmed Active(ack, e1) -> driver Disarm(seq 5) -> causal Fault(ack < seq 5, e1)
  //     -> peer demote(e2) -> peer clears fault & disconnects (5x Idle(ack:null, e3)) -> Connect(driver, e4).
  {
    resetPageState();
    nowMs = 10300000;
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim", bridge_id: "b1" }),
    }));
    sendTelemetry(ws1, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
    el("arm").click();
    tickCommands(3);
    const armSeq = lastSentSeq();
    sendTelemetry(ws1, "active", { joints: allZero, ack: armSeq, driver_epoch: 1, bridge_id: "b1" });
    assert.equal(window.dog1.state.unconfirmedPowerSeq, null);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);

    el("disarm").click();
    const disarmSeq = window.dog1.state.localDisarmSeq;
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.ok(disarmSeq > armSeq);

    // Causal driver Fault with ack < localDisarmSeq clears power risk while keeping
    // localDisarmPending and #arm/#clear-fault gating intact until ack >= localDisarmSeq.
    nowMs += 20;
    sendTelemetry(ws1, "fault", { joints: allZero, ack: armSeq, sync_ack: null, driver_epoch: 1, bridge_id: "b1" });
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false,
      "NEON-R41-1 (Case Y): causal driver Fault(ack < localDisarmSeq) kept unconfirmedPowerRisk=true");
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, null);
    assert.equal(el("arm").disabled, true);
    assert.equal(el("clear-fault").disabled, true);
    assert.equal(el("drive-readout").textContent, "disarmed — Disarm not confirmed: waiting for robot state");

    // Peer demotion must NOT fabricate demotedUnconfirmed or viewer power warnings.
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim", bridge_id: "b1" }),
    }));
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(window.dog1.state.demotedUnconfirmed, false,
      "NEON-R41-1 (Case Y): demote after causal Fault fabricated demotedUnconfirmed=true");
    assert.equal(el("drive-readout").textContent, "disarmed");

    // Peer clears fault and disconnects; 5x Idle(ack:null, e3) stay cleanly disarmed.
    for (let i = 0; i < 5; i += 1) {
      nowMs += 20;
      sendTelemetry(ws1, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 3, bridge_id: "b1" });
      assert.equal(window.dog1.state.demotedUnconfirmed, false);
      assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
      assert.equal(el("drive-readout").textContent, "disarmed");
    }

    // Reconnecting as driver must not fabricate priorLinkPowerRisk or requireSync barrier.
    sentSync.length = 0;
    nowMs += 20;
    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 4, demoted: false, source: "sim", bridge_id: "b1" }),
    }));
    assert.equal(window.dog1.state.priorLinkPowerRisk, null);
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(sentSync.length, 0);
    assert.equal(el("drive-readout").textContent, "disarmed");
  }

  // (2) Case Z (single client): confirmed Active(ack, e1) -> driver Disarm(seq 5) -> causal Fault(ack < seq 5, e1)
  //     -> direct Connect -> hello(driver: true, e2): must not fabricate priorLinkPowerRisk or requireSync.
  {
    resetPageState();
    nowMs = 10320000;
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim", bridge_id: "b1" }),
    }));
    sendTelemetry(ws1, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
    el("arm").click();
    tickCommands(3);
    const armSeq = lastSentSeq();
    sendTelemetry(ws1, "active", { joints: allZero, ack: armSeq, driver_epoch: 1, bridge_id: "b1" });
    el("disarm").click();
    nowMs += 20;
    sendTelemetry(ws1, "fault", { joints: allZero, ack: armSeq, sync_ack: null, driver_epoch: 1, bridge_id: "b1" });
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);

    sentSync.length = 0;
    nowMs += 20;
    el("connect").click();
    assert.equal(window.dog1.state.priorLinkPowerRisk, null,
      "NEON-R41-1 (Case Z): Connect after causal driver Fault fabricated priorLinkPowerRisk");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 2, demoted: false, source: "sim", bridge_id: "b1" }),
    }));
    assert.equal(window.dog1.state.priorLinkPowerRisk, null);
    assert.equal(window.dog1.state.awaitingSync, null,
      "NEON-R41-1 (Case Z): Connect after causal driver Fault armed unnecessary requireSync barrier");
    assert.equal(sentSync.length, 0);
    assert.equal(el("drive-readout").textContent, "disarmed");
  }

  // (3) Causal sync_ack-only driver Fault(ack: null, sync_ack: 1) during localDisarmPending clears power risk
  //     (pins the syncAck !== null clause against single-guard mutation).
  {
    resetPageState();
    nowMs = 10340000;
    sentControl.length = 0;
    sentSync.length = 0;
    const ws1 = connectAsDriver();
    sendTelemetry(ws1, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    nowMs += LIMITS.arm_confirm_ms + 50;
    tickCommands(1);
    tickUi();
    const syncSeq = window.dog1.state.awaitingSync.syncSeq;
    nowMs += 20;
    sendTelemetry(ws1, "active", { joints: allZero, ack: null, sync_ack: syncSeq, driver_epoch: 1 });
    assert.equal(window.dog1.state.unconfirmedPowerSeq, null);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);

    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true);
    nowMs += 20;
    sendTelemetry(ws1, "fault", { joints: allZero, ack: null, sync_ack: syncSeq, driver_epoch: 1 });
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false,
      "NEON-R41-1 (sync_ack): causal driver Fault(ack:null, sync_ack) kept unconfirmedPowerRisk=true");
    assert.equal(window.dog1.state.priorLinkPowerRisk, null);
  }

  // (4) Negative safety guard (pins state.unconfirmedPowerSeq === null): unacked enable:true still in flight
  //     behind Fault(ack < unconfirmedPowerSeq) MUST retain unconfirmedPowerRisk=true during localDisarmPending.
  {
    resetPageState();
    nowMs = 10360000;
    sentControl.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    tickCommands(1);
    const idleSeq = lastSentSeq();
    sendTelemetry(ws, "idle", { joints: allZero, ack: idleSeq, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    const armSeq = lastSentSeq();
    assert.equal(window.dog1.state.unconfirmedPowerSeq, armSeq);
    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true);

    nowMs += 20;
    sendTelemetry(ws, "fault", { joints: allZero, ack: idleSeq, sync_ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, armSeq);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
      "NEON-R41-1 (negative unconfirmedPowerSeq): Fault(ack < unconfirmedPowerSeq) dropped unconfirmedPowerRisk");
  }

  // (5) Negative safety guard (pins ack !== null || syncAck !== null): non-causal Fault(ack:null, sync_ack:null)
  //     during driver localDisarmPending MUST retain unconfirmedPowerRisk=true.
  {
    resetPageState();
    nowMs = 10380000;
    sentControl.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq(), driver_epoch: 1 });
    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true);

    nowMs += 20;
    sendTelemetry(ws, "fault", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
      "NEON-R41-1 (negative null acks): non-causal Fault(ack:null, sync_ack:null) dropped unconfirmedPowerRisk");
  }

  // (6) Negative safety guard (pins isDriver): non-driver viewer receiving Fault(ack: 4) during viewer
  //     localDisarmPending before hello(driver:true/demoted:true) MUST retain unconfirmedPowerRisk=true.
  {
    resetPageState();
    nowMs = 10400000;
    sentControl.length = 0;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws, "active", { joints: allZero, ack: 4, driver_epoch: 1 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, null);

    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true);
    nowMs += 20;
    sendTelemetry(ws, "fault", { joints: allZero, ack: 4, sync_ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
      "NEON-R41-1 (negative viewer): viewer Fault(ack:4) before hello dropped unconfirmedPowerRisk");
  }

  // (7) Cross-link carried-over priorLinkPowerRisk (OPUS-R42-2, kills P7 directly in unit test):
  //     unconfirmed Arm -> Connect(driver, e2) -> Disarm -> causal driver Fault(ack: null, sync_ack)
  //     must clear priorLinkPowerRisk as well as unconfirmedPowerRisk (Bridge takeover/disconnect
  //     _reset_acks precedes hello and the first post-reset ack/sync_ack).
  {
    resetPageState();
    nowMs = 10410000;
    sentControl.length = 0;
    sentSync.length = 0;
    const ws1 = connectAsDriver();
    sendTelemetry(ws1, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);

    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 2, demoted: false, source: "sim" }),
    }));
    const syncSeq = window.dog1.state.awaitingSync.syncSeq;
    assert.equal(window.dog1.state.priorLinkPowerRisk?.unconfirmedArm, true);

    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, null);
    assert.equal(window.dog1.state.priorLinkPowerRisk?.unconfirmedArm, true);

    nowMs += 20;
    sendTelemetry(ws2, "fault", { joints: allZero, ack: null, sync_ack: syncSeq, driver_epoch: 2 });
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(window.dog1.state.priorLinkPowerRisk, null,
      "OPUS-R42-2 (P7): causal driver Fault during localDisarmPending left carried-over priorLinkPowerRisk");
  }
});

test("R42 (OPUS-R41-2): syncJointsFromTelemetry pins driverDisarmPending() so driver sliders follow telemetry mid-Disarm while viewer sliders hold until seating", () => {
  const zeroPose = new Array(12).fill(0);
  const movedPose = new Array(12).fill(0);
  movedPose[1] = 0.25;  // FL joint A moved in-band (~14.3 deg)
  movedPose[4] = 1.45;  // FR joint A moved far outside D44 arming band

  // (1) Driver Disarm in Active joint mode (kills M-l): unedited sliders must follow live telemetry
  //     (and project out-of-band legs) immediately during the Disarm-pending window before Idle arrives.
  {
    resetPageState();
    nowMs = 10420000;
    sentControl.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: zeroPose, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    const armSeq = lastSentSeq();
    sendTelemetry(ws, "active", { joints: zeroPose, ack: armSeq, driver_epoch: 1 });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    assert.equal(window.dog1.state.gait, "joint");
    assert.equal(window.dog1.state.joints[1], 0);
    assert.equal(window.dog1.state.legEdited[0], false);

    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.ok(window.dog1.state.localDisarmSeq > armSeq);

    // Next Active frame arrives before Idle (ack < localDisarmSeq): driverDisarmPending() === true
    // must re-sync unedited FL and projected FR sliders immediately.
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: movedPose, ack: armSeq, driver_epoch: 1 });
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.ok(
      Math.abs(window.dog1.state.joints[1] - 0.25) < 0.002,
      `OPUS-R41-2 (M-l): driver Disarm-pending slider failed to track live telemetry (joints[1]=${window.dog1.state.joints[1]})`,
    );
    assert.ok(
      Math.abs(Number(el("j1").value) - (0.25 * 180 / Math.PI)) < 0.2,
      `OPUS-R41-2 (M-l): j1 DOM slider failed to track live telemetry (value=${el("j1").value})`,
    );
    assert.ok(
      window.dog1.state.joints[4] > 0.5,
      `OPUS-R41-2 (M-l): out-of-band FR leg was not projected during driver Disarm-pending (joints[4]=${window.dog1.state.joints[4]})`,
    );
    assert.match(el("leg-FR-warn").textContent, /arming will fault \(pose\)/);
  }

  // (2) Viewer Disarm in Active joint mode before seating (kills M-f2): unedited sliders must NOT
  //     re-sync to live telemetry while !driverDisarmPending(), then re-sync once hello(driver:true) seats it.
  {
    resetPageState();
    nowMs = 10440000;
    sentControl.length = 0;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws, "active", { joints: zeroPose, ack: 5, driver_epoch: 1 });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    assert.equal(window.dog1.state.gait, "joint");
    assert.equal(window.dog1.state.joints[1], 0);
    assert.equal(window.dog1.state.joints[4], 0);

    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(window.dog1.state.localDisarmSeq, null);

    // Active telemetry arrives before hello(driver:true): viewer sliders must stay unchanged.
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: movedPose, ack: 6, driver_epoch: 1 });
    assert.equal(
      window.dog1.state.joints[1],
      0,
      `OPUS-R41-2 (M-f2): unseated viewer Disarm re-synced FL slider before hello(driver:true) (joints[1]=${window.dog1.state.joints[1]})`,
    );
    assert.equal(
      Number(el("j1").value),
      0,
      `OPUS-R41-2 (M-f2): unseated viewer Disarm re-synced j1 DOM slider before seating (value=${el("j1").value})`,
    );
    assert.equal(
      window.dog1.state.joints[4],
      0,
      `OPUS-R41-2 (M-f2): unseated viewer Disarm projected FR slider before seating (joints[4]=${window.dog1.state.joints[4]})`,
    );
    assert.equal(el("leg-FR-warn").textContent, "");

    // Once hello(driver:true) seats the viewer, syncJointsFromTelemetry() re-syncs immediately.
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 2, demoted: false, source: "sim" }),
    }));
    assert.ok(
      Math.abs(window.dog1.state.joints[1] - 0.25) < 0.002,
      `OPUS-R41-2: seated driver failed to sync FL slider on hello(driver:true) (joints[1]=${window.dog1.state.joints[1]})`,
    );
    assert.ok(window.dog1.state.joints[4] > 0.5);
    assert.match(el("leg-FR-warn").textContent, /arming will fault \(pose\)/);
  }
});

test("R43 (NEON-R42-1): confirmed-Active/Holding demotion clears unconfirmedPowerEpoch/BridgeId while preserving unconfirmed-Arm demotion latches", () => {
  const allZero = new Array(12).fill(0);

  // (1) Confirmed Active & Holding demotion -> viewer Disarm -> causal Idle(ack:1, e2) or Fault(ack:1, e2)
  //     -> Connect(viewer e2 & driver e3) -> peer disconnects (5x Idle(ack:null, e3)):
  //     must never fabricate demotedUnconfirmed, priorLinkPowerRisk.unconfirmedArm, or requireSync.
  for (const [mIdx, armedMode] of ["active", "holding"].entries()) {
    for (const [tIdx, disarmMode] of ["idle", "fault"].entries()) {
      for (const [rIdx, reconnectAs] of ["viewer", "driver"].entries()) {
        resetPageState();
        nowMs = 10500000 + (mIdx * 4 + tIdx * 2 + rIdx) * 10000;
        sentControl.length = 0;
        sentSync.length = 0;
        el("connect").click();
        const ws1 = latestControlWS();
        ws1.readyState = FakeWS.OPEN;
        ws1.dispatchEvent(new Event("open"));
        ws1.dispatchEvent(new MessageEvent("message", {
          data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim", bridge_id: "b1" }),
        }));
        sendTelemetry(ws1, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
        el("arm").click();
        tickCommands(3);
        const armSeq = lastSentSeq();
        sendTelemetry(ws1, armedMode, { joints: allZero, ack: armSeq, driver_epoch: 1, bridge_id: "b1" });
        assert.equal(window.dog1.state.unconfirmedPowerSeq, null);
        assert.equal(window.dog1.state.unconfirmedPowerEpoch, 1);
        assert.equal(window.dog1.state.unconfirmedPowerBridgeId, "b1");

        // Peer demotes confirmed driver: demotedUnconfirmed stays false AND epoch/bridgeId clear.
        ws1.dispatchEvent(new MessageEvent("message", {
          data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim", bridge_id: "b1" }),
        }));
        assert.equal(window.dog1.state.demotedUnconfirmed, false);
        assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
        assert.equal(window.dog1.state.unconfirmedPowerEpoch, null,
          `NEON-R42-1 (${armedMode}/${disarmMode}/${reconnectAs}): confirmed demote kept stale unconfirmedPowerEpoch`);
        assert.equal(window.dog1.state.unconfirmedPowerBridgeId, null,
          `NEON-R42-1 (${armedMode}/${disarmMode}/${reconnectAs}): confirmed demote kept stale unconfirmedPowerBridgeId`);

        // Viewer clicks Disarm, then observes disarmed telemetry while localDisarmPending is active.
        el("disarm").click();
        assert.equal(window.dog1.state.localDisarmPending, true);
        nowMs += 20;
        sendTelemetry(ws1, disarmMode, { joints: allZero, ack: 1, sync_ack: null, driver_epoch: 2, bridge_id: "b1" });
        assert.equal(window.dog1.state.localDisarmPending, true);
        assert.equal(window.dog1.state.unconfirmedPowerEpoch, null);
        assert.equal(window.dog1.state.unconfirmedPowerBridgeId, null);

        // Reconnect before graceRejectHello arrives.
        sentSync.length = 0;
        nowMs += 20;
        el("connect").click();
        assert.equal(window.dog1.state.priorLinkPowerRisk?.unconfirmedArm, false,
          `NEON-R42-1 (${armedMode}/${disarmMode}/${reconnectAs}): Connect fabricated unconfirmedArm=true`);
        const ws2 = latestControlWS();
        ws2.readyState = FakeWS.OPEN;
        ws2.dispatchEvent(new Event("open"));
        const isDriver = reconnectAs === "driver";
        const nextEpoch = isDriver ? 3 : 2;
        ws2.dispatchEvent(new MessageEvent("message", {
          data: JSON.stringify({ type: "hello", driver: isDriver, has_driver: true, driver_epoch: nextEpoch, demoted: false, source: "sim", bridge_id: "b1" }),
        }));
        assert.equal(window.dog1.state.demotedUnconfirmed, false,
          `NEON-R42-1 (${armedMode}/${disarmMode}/${reconnectAs}): reconnect fabricated demotedUnconfirmed=true`);
        assert.equal(window.dog1.state.awaitingSync, null,
          `NEON-R42-1 (${armedMode}/${disarmMode}/${reconnectAs}): reconnect armed unnecessary awaitingSync`);
        assert.equal(sentSync.length, 0);

        // Peer disconnects -> unlimited Idle(ack: null, e3) must recover cleanly to "disarmed".
        for (let i = 0; i < 5; i += 1) {
          nowMs += 20;
          sendTelemetry(ws2, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 3, bridge_id: "b1" });
          assert.equal(window.dog1.state.demotedUnconfirmed, false);
          assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
          assert.equal(window.dog1.state.priorLinkPowerRisk, null);
          assert.equal(el("drive-readout").textContent, "disarmed");
        }
      }
    }
  }

  // (2) Confirmed Active demotion -> viewer Disarm -> Bridge's default unsequenced takeover Idle(ack: null, e2)
  //     -> graceRejectHello(e2) -> stay / Connect(viewer e2) / Connect(driver e3) -> peer disconnects (Idle(ack: null, e3)).
  for (const [pIdx, path] of ["stay", "reconnectViewer", "reconnectDriver"].entries()) {
    resetPageState();
    nowMs = 10600000 + pIdx * 10000;
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim", bridge_id: "b1" }),
    }));
    sendTelemetry(ws1, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
    el("arm").click();
    tickCommands(3);
    const armSeq = lastSentSeq();
    sendTelemetry(ws1, "active", { joints: allZero, ack: armSeq, driver_epoch: 1, bridge_id: "b1" });

    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim", bridge_id: "b1" }),
    }));
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, null);
    assert.equal(window.dog1.state.unconfirmedPowerBridgeId, null);

    // Viewer clicks Disarm during grace window; Peer B's takeover stop yields Idle(ack: null, e2),
    // followed by Bridge's graceRejectHello(driver: false, demoted: true, e2).
    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true);
    nowMs += 20;
    sendTelemetry(ws1, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 2, bridge_id: "b1" });
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim", bridge_id: "b1" }),
    }));
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(window.dog1.state.demotedUnconfirmed, false);
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, null);
    assert.equal(window.dog1.state.unconfirmedPowerBridgeId, null);

    let ws = ws1;
    if (path !== "stay") {
      sentSync.length = 0;
      nowMs += 20;
      el("connect").click();
      assert.equal(window.dog1.state.priorLinkPowerRisk?.unconfirmedArm, false,
        `NEON-R42-1 (graceReject/${path}): Connect fabricated unconfirmedArm=true`);
      ws = latestControlWS();
      ws.readyState = FakeWS.OPEN;
      ws.dispatchEvent(new Event("open"));
      const isDriver = path === "reconnectDriver";
      ws.dispatchEvent(new MessageEvent("message", {
        data: JSON.stringify({ type: "hello", driver: isDriver, has_driver: true, driver_epoch: isDriver ? 3 : 2, demoted: false, source: "sim", bridge_id: "b1" }),
      }));
      assert.equal(window.dog1.state.demotedUnconfirmed, false,
        `NEON-R42-1 (graceReject/${path}): fabricated demotedUnconfirmed=true`);
      assert.equal(window.dog1.state.awaitingSync, null,
        `NEON-R42-1 (graceReject/${path}): armed unnecessary awaitingSync`);
      assert.equal(sentSync.length, 0);
    }

    for (let i = 0; i < 5; i += 1) {
      nowMs += 20;
      sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 3, bridge_id: "b1" });
      assert.equal(window.dog1.state.demotedUnconfirmed, false);
      assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
      assert.equal(window.dog1.state.priorLinkPowerRisk, null);
      assert.equal(el("drive-readout").textContent, "disarmed");
    }
  }

  // (3) Negative safety guard (pins `else if (!state.demotedUnconfirmed)`):
  //     unconfirmed-Arm demotion MUST preserve unconfirmedPowerEpoch and unconfirmedPowerBridgeId
  //     across subsequent bystander hellos and graceRejectHello so pre-demotion same-epoch Idle(ack, e1)
  //     never clears demotedUnconfirmed / unconfirmedPowerRisk.
  {
    resetPageState();
    nowMs = 10650000;
    sentControl.length = 0;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim", bridge_id: "b1" }),
    }));
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
    el("arm").click();
    tickCommands(3);
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, 1);
    assert.equal(window.dog1.state.unconfirmedPowerBridgeId, "b1");

    // Demoted with unconfirmed Arm -> latches demotedUnconfirmed and preserves epoch/bridgeId.
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim", bridge_id: "b1" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, 1);
    assert.equal(window.dog1.state.unconfirmedPowerBridgeId, "b1");

    // Subsequent bystander hello(driver: false, demoted: false) MUST NOT clear epoch/bridgeId.
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: false, source: "sim", bridge_id: "b1" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, 1,
      "NEON-R42-1 (negative): bystander hello wiped unconfirmedPowerEpoch while demotedUnconfirmed===true");
    assert.equal(window.dog1.state.unconfirmedPowerBridgeId, "b1",
      "NEON-R42-1 (negative): bystander hello wiped unconfirmedPowerBridgeId while demotedUnconfirmed===true");

    // Pre-demotion same-epoch Idle(ack: 1, e1) MUST NOT clear demotedUnconfirmed or power risk.
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: 1, sync_ack: null, driver_epoch: 1, bridge_id: "b1" });
    assert.equal(window.dog1.state.demotedUnconfirmed, true,
      "NEON-R42-1 (negative): same-epoch Idle(ack:1, e1) cleared demotedUnconfirmed after bystander hello");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);

    // Grace-rejected viewer Disarm on Idle(ack: null, e2) also preserves epoch/bridgeId.
    el("disarm").click();
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 2, bridge_id: "b1" });
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim", bridge_id: "b1" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, 1);
    assert.equal(window.dog1.state.unconfirmedPowerBridgeId, "b1");

    // Post-epoch causal Idle(ack: 1, e2) resolves cleanly.
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: 1, sync_ack: null, driver_epoch: 2, bridge_id: "b1" });
    assert.equal(window.dog1.state.demotedUnconfirmed, false);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, null);
    assert.equal(window.dog1.state.unconfirmedPowerBridgeId, null);
  }

  // (4) Functional bridge-ID cleanup guard (pins `state.unconfirmedPowerBridgeId = null`):
  //     after confirmed-Active demotion on bridge "b1", a subsequent Connect while viewing restarted
  //     bridge "b2" must carry over ("b2", epoch 1), never stale ("b1", null).
  {
    resetPageState();
    nowMs = 10680000;
    sentControl.length = 0;
    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, demoted: false, source: "sim", bridge_id: "b1" }),
    }));
    sendTelemetry(ws1, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws1, "active", { joints: allZero, ack: lastSentSeq(), driver_epoch: 1, bridge_id: "b1" });

    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim", bridge_id: "b1" }),
    }));
    assert.equal(window.dog1.state.unconfirmedPowerBridgeId, null);

    // Observing restarted bridge "b2" at epoch 1 then clicking Connect must carry ("b2", 1),
    // not stale ("b1", null) from unconfirmedPowerBridgeId.
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 1, demoted: false, source: "sim", bridge_id: "b2" }),
    }));
    nowMs += 20;
    sendTelemetry(ws1, "active", { joints: allZero, ack: 1, driver_epoch: 1, bridge_id: "b2" });
    el("connect").click();
    assert.deepEqual(window.dog1.state.priorLinkPowerRisk, {
      label: "Active",
      driverEpoch: 1,
      bridgeId: "b2",
      unconfirmedArm: false,
    });
  }
});

test("R44 (CARBON-R43-1): Holding resume Ticks 1-2 latch armConfirmedAck on Holding/Active ack so post-serial-bounce Idle(ack:null) disarms and sends zero enable:true", () => {
  const allZero = new Array(12).fill(0);

  // (1) Holding(ack:null) -> Arm -> Tick 1 (seq 1) -> Holding/Active(ack: 1) -> Holding(ack: null)
  //     (serial reopen) -> Idle(ack: null) -> 3 command ticks MUST disarm cleanly and emit 0 enable:true!
  for (const [idx, confirmMode] of ["holding", "active"].entries()) {
    resetPageState();
    nowMs = 10700000 + idx * 10000;
    sentControl.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.lastConfirmedMode, "holding");

    el("arm").click();
    assert.equal(window.dog1.arm.state, "resuming");
    nowMs += 50;
    tickCommands(1);  // Tick 1: seq 1, enable: true, resume: false
    const seq1 = lastSentSeq();
    assert.equal(window.dog1.state.armStartSeq, seq1);
    assert.equal(window.dog1.state.armConfirmedAck, false);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, seq1);

    // Causal Holding/Active ack >= armStartSeq MUST latch armConfirmedAck = true.
    nowMs += 20;
    sendTelemetry(ws, confirmMode, { joints: allZero, ack: seq1, driver_epoch: 1 });
    assert.equal(window.dog1.state.armConfirmedAck, true,
      `CARBON-R43-1 (${confirmMode}): ack >= armStartSeq during resuming Tick 1 left armConfirmedAck=false`);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, null);
    assert.equal(window.dog1.state.sawDriverAck, true);

    // Serial link bounce clears acks (Holding(ack: null) resets sawDriverAck=false), then Teensy drops to Idle(ack: null).
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.sawDriverAck, false);
    assert.equal(window.dog1.state.armConfirmedAck, true);

    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.arm.state, "off",
      `CARBON-R43-1 (${confirmMode}): post-bounce Idle(ack:null) skipped leftArmed disarm`);
    assert.equal(window.dog1.state.armStartSeq, null);
    assert.equal(window.dog1.state.lastConfirmedMode, "idle");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);

    // Subsequent 50 ms ticks MUST NOT pump enable:true into Idle.
    const beforeTicks = sentControl.length;
    for (let i = 0; i < 3; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    const postIdleEnables = sentControl.slice(beforeTicks).filter((c) => c.enable);
    assert.equal(postIdleEnables.length, 0,
      `CARBON-R43-1 (${confirmMode}): pumped enable:true into Idle: ${JSON.stringify(postIdleEnables)}`);
  }

  // (2) Two-tick variant: Tick 1 (seq 1) + Tick 2 (seq 2) -> Holding(ack: 1) latches armConfirmedAck=true
  //     while keeping unconfirmedPowerSeq=2 -> Holding(ack: null) -> Idle(ack: null) MUST disarm arm.state
  //     behind awaitingSync (pausing cleanly with 0 post-Idle enable:true while retaining power risk!).
  {
    resetPageState();
    nowMs = 10730000;
    sentControl.length = 0;
    sentSync.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    nowMs += 50;
    tickCommands(1);  // seq 1
    const seq1 = lastSentSeq();
    nowMs += 50;
    tickCommands(1);  // seq 2 (unconfirmedPowerSeq = 2)
    const seq2 = lastSentSeq();
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: seq1, driver_epoch: 1 });
    assert.equal(window.dog1.state.armConfirmedAck, true);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, seq2);
    assert.equal(window.dog1.state.sawDriverAck, false,
      "CARBON-R43-2: ack < unconfirmedPowerSeq must not set sawDriverAck=true");

    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.arm.state, "off");
    assert.notEqual(window.dog1.state.awaitingSync, null);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    const beforeTicks = sentControl.length;
    for (let i = 0; i < 3; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    assert.equal(sentControl.slice(beforeTicks).length, 0);
  }
});

test("R44 (NEON-R43-1 / CARBON-R43-2): 3-term hasUnconfirmedOwnArm() and disarmNow() causal retirement eliminate Families A-D and PROBE_1A..PROBE_4", () => {
  const allZero = new Array(12).fill(0);

  // Family A: Zero-enable arming prelude abort -> demote -> peer drops -> 5x Idle(ack:null) recovers cleanly.
  {
    resetPageState();
    nowMs = 10800000;
    sentControl.length = 0;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
    el("arm").click();
    nowMs += 50;
    tickCommands(1);  // enable: false ONLY (arming prelude tick 1)
    assert.equal(sentControl.some((c) => c.enable), false);
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
    assert.equal(window.dog1.state.armUnconfirmed, true);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, null);

    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, bridge_id: "b1", demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, false, "NEON-R43-1 Family A: fabricated demotedUnconfirmed with 0 enable:true sent");
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: false, driver_epoch: 3, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    for (let i = 0; i < 5; i += 1) {
      nowMs += 20;
      sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 3, bridge_id: "b1" });
    }
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(el("drive-readout").textContent, "disarmed");
  }

  // Family B1 & B2 (PROBE_2): Zero-enable Holding Arm click (resuming / stale awaitingSync) -> demote -> Idle(ack:null).
  for (const [idx, triggerStale] of [false, true].entries()) {
    resetPageState();
    nowMs = 10810000 + idx * 10000;
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
    el("arm").click();  // 0 control ticks sent
    if (triggerStale) {
      nowMs += 600;
      tickUi();
      assert.notEqual(window.dog1.state.awaitingSync, null);
    }
    assert.equal(sentControl.length, 0);
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, bridge_id: "b1", demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, false, `NEON-R43-1 Family B (stale=${triggerStale}): fabricated demotedUnconfirmed`);
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: false, driver_epoch: 3, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 3, bridge_id: "b1" });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(el("drive-readout").textContent, "disarmed");
  }

  // Family C (PROBE_1A & PROBE_1B): Late-confirmed Active/Holding (ack: 3, sync_ack: 1) -> demote OR Connect.
  for (const [idx, armedMode] of ["active", "holding"].entries()) {
    // PROBE_1A: demote -> peer drops -> Idle(ack:null) recovers cleanly.
    resetPageState();
    nowMs = 10830000 + idx * 10000;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
    el("arm").click();
    tickCommands(3);
    const seq3 = lastSentSeq();
    nowMs += LIMITS.arm_confirm_ms + 50;
    tickCommands(1);
    const sy1 = window.dog1.state.awaitingSync.syncSeq;
    nowMs += 20;
    sendTelemetry(ws, armedMode, { joints: allZero, ack: seq3, sync_ack: sy1, driver_epoch: 1, bridge_id: "b1" });
    assert.equal(window.dog1.state.armUnconfirmed, true);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, null);
    assert.equal(window.dog1.state.awaitingSync, null);

    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, bridge_id: "b1", demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, false, `PROBE_1A (${armedMode}): late-confirmed demote fabricated demotedUnconfirmed`);
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: false, driver_epoch: 3, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 3, bridge_id: "b1" });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(el("drive-readout").textContent, "disarmed");

    // PROBE_1B: single-operator Connect after late-confirmed Holding/Active -> #arm enabled, no requireSync.
    resetPageState();
    nowMs = 10850000 + idx * 10000;
    sentSync.length = 0;
    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws1, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
    el("arm").click();
    tickCommands(3);
    const s3 = lastSentSeq();
    nowMs += LIMITS.arm_confirm_ms + 50;
    tickCommands(1);
    const sync1 = window.dog1.state.awaitingSync.syncSeq;
    nowMs += 20;
    sendTelemetry(ws1, armedMode, { joints: allZero, ack: s3, sync_ack: sync1, driver_epoch: 1, bridge_id: "b1" });

    sentSync.length = 0;
    el("connect").click();
    assert.equal(window.dog1.state.priorLinkPowerRisk?.unconfirmedArm, false,
      `PROBE_1B (${armedMode}): Connect fabricated unconfirmedArm after late-confirmed Arm`);
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 2, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.awaitingSync, null, `PROBE_1B (${armedMode}): Connect armed false requireSync barrier`);
    assert.equal(sentSync.length, 0);
    nowMs += 20;
    sendTelemetry(ws2, "holding", { joints: allZero, ack: null, driver_epoch: 2, bridge_id: "b1" });
    assert.equal(el("arm").disabled, false, `PROBE_1B (${armedMode}): #arm stayed disabled after Connect`);
  }

  // Family D2 (PROBE_3): Confirmed Active -> serial reopen Holding(ack:null) -> Disarm -> Fault(ack:null) -> demote -> Idle(ack:null).
  {
    resetPageState();
    nowMs = 10870000;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq(), driver_epoch: 1, bridge_id: "b1" });
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1, bridge_id: "b1" });
    el("disarm").click();
    nowMs += 20;
    sendTelemetry(ws, "fault", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1, bridge_id: "b1" });
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, bridge_id: "b1", demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, false, "PROBE_3: reopen Fault mid-Disarm fabricated demotedUnconfirmed");
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: false, driver_epoch: 3, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 3, bridge_id: "b1" });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(el("drive-readout").textContent, "disarmed");
  }

  // PROBE_4 (disarmNow() sync_ack retirement): Arm -> timeout(syncSeq:1) -> Disarm -> Fault(ack:null, sync_ack:1) -> demote.
  {
    resetPageState();
    nowMs = 10880000;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
    el("arm").click();
    tickCommands(3);
    nowMs += LIMITS.arm_confirm_ms + 50;
    tickCommands(1);
    const sy1 = window.dog1.state.awaitingSync.syncSeq;
    assert.equal(window.dog1.state.powerSyncSeq, sy1);

    el("disarm").click();
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(window.dog1.state.powerSyncSeq, sy1, "CARBON-R43-2: disarmNow wiped powerSyncSeq");

    nowMs += 20;
    sendTelemetry(ws, "fault", { joints: allZero, ack: null, sync_ack: sy1, driver_epoch: 1, bridge_id: "b1" });
    assert.equal(window.dog1.state.unconfirmedPowerSeq, null, "PROBE_4: sync_ack failed to retire unconfirmedPowerSeq after disarmNow");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false, "PROBE_4: causal Fault after sync_ack retirement kept power risk");
    assert.equal(window.dog1.state.localDisarmPending, true);

    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, bridge_id: "b1", demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, false, "PROBE_4: demote fabricated demotedUnconfirmed");
    assert.equal(el("drive-readout").textContent, "disarmed");
  }

  // disarmNow() rising-edge retirement: Arm(seq 3) -> Tick 4(seq 4) -> Disarm(seq 5) -> Idle(ack: 3) -> demote.
  {
    resetPageState();
    nowMs = 10890000;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
    el("arm").click();
    tickCommands(3);
    const edgeSeq = lastSentSeq();
    assert.equal(window.dog1.state.powerArmEdgeSeq, edgeSeq);
    nowMs += 50;
    tickCommands(1);  // seq 4 enable:true
    assert.equal(window.dog1.state.unconfirmedPowerSeq, edgeSeq + 1);
    assert.equal(window.dog1.state.powerArmEdgeSeq, edgeSeq);

    el("disarm").click();  // seq 5
    assert.equal(window.dog1.state.powerArmEdgeSeq, edgeSeq, "CARBON-R43-2: disarmNow wiped powerArmEdgeSeq");
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: edgeSeq, driver_epoch: 1, bridge_id: "b1" });
    assert.equal(window.dog1.state.unconfirmedPowerSeq, null, "CARBON-R43-2: Idle(ack>=powerArmEdgeSeq) failed to retire unconfirmedPowerSeq");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(window.dog1.state.localDisarmPending, true);

    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, bridge_id: "b1", demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, false);
  }

  // disarmNow() reboot retirement + negative guards (powerSyncSeq !== null blocks reboot; pre-power ack blocks sawDriverAck).
  {
    // Positive: Active(ack:3) -> Tick 4 (unconfirmedPowerSeq=4) -> Disarm(seq 5) -> reboot Idle(ack:null) retires power risk.
    resetPageState();
    nowMs = 10900000;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq(), driver_epoch: 1, bridge_id: "b1" });
    nowMs += 50;
    tickCommands(1);  // unconfirmedPowerSeq = 4
    el("disarm").click();  // localDisarmSeq = 5
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1, bridge_id: "b1" });
    assert.equal(window.dog1.state.unconfirmedPowerSeq, null, "CARBON-R43-2: reboot Idle mid-Disarm failed to retire unconfirmedPowerSeq");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(window.dog1.state.localDisarmPending, true);

    // Negative 1: powerSyncSeq !== null MUST block isRebootIdleFromArmed after disarmNow().
    resetPageState();
    nowMs = 10910000;
    const ws2 = connectAsDriver();
    sendTelemetry(ws2, "idle", { joints: allZero, ack: null });
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws2, "holding", { joints: allZero, ack: lastSentSeq() });  // sawDriverAck = true, lastConfirmedMode = holding
    el("arm").click();
    tickCommands(3);  // resume seq 6
    nowMs += LIMITS.arm_confirm_ms + 50;
    tickCommands(1);  // timeout -> powerSyncSeq = 1
    assert.notEqual(window.dog1.state.powerSyncSeq, null);
    el("disarm").click();  // clears awaitingSync, preserves powerSyncSeq
    nowMs += 20;
    sendTelemetry(ws2, "idle", { joints: allZero, ack: null, sync_ack: null });
    assert.notEqual(window.dog1.state.unconfirmedPowerSeq, null,
      "CARBON-R43-2: isRebootIdleFromArmed fired despite pending powerSyncSeq");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);

    // Negative 2: pre-unconfirmedPowerSeq non-Fault ack after disarmNow() MUST NOT set sawDriverAck=true.
    resetPageState();
    nowMs = 10920000;
    const ws3 = connectAsDriver();
    sendTelemetry(ws3, "idle", { joints: allZero, ack: null });
    tickCommands(1);  // seq 1
    const seq1 = lastSentSeq();
    sendTelemetry(ws3, "holding", { joints: allZero, ack: null, sync_ack: null });  // sawDriverAck = false, lastConfirmedMode = holding
    el("arm").click();
    tickCommands(3);  // seq 4 enable:true, unconfirmedPowerSeq = 4
    el("disarm").click();  // clears armStartSeq, unconfirmedPowerSeq stays 4
    nowMs += 20;
    sendTelemetry(ws3, "holding", { joints: allZero, ack: seq1 });  // pre-arm ack (1 < 4)
    assert.equal(window.dog1.state.sawDriverAck, false,
      "CARBON-R43-2: pre-unconfirmedPowerSeq Holding ack set sawDriverAck=true after disarmNow");
    nowMs += 20;
    sendTelemetry(ws3, "idle", { joints: allZero, ack: null, sync_ack: null });
    assert.notEqual(window.dog1.state.unconfirmedPowerSeq, null,
      "CARBON-R43-2: false sawDriverAck allowed Idle(ack:null) to retire unacked enable:true");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
  }

  // Link-2 reconnect sync_ack mid-Disarm retires priorLinkPowerRisk.unconfirmedArm cleanly on Active(sync_ack:1).
  {
    resetPageState();
    nowMs = 10930000;
    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws1, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
    el("arm").click();
    tickCommands(3);

    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 2, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.priorLinkPowerRisk?.unconfirmedArm, true);
    const sy1 = window.dog1.state.awaitingSync.syncSeq;
    assert.equal(window.dog1.state.powerSyncSeq, sy1);

    el("disarm").click();
    nowMs += 20;
    sendTelemetry(ws2, "active", { joints: allZero, ack: null, sync_ack: sy1, driver_epoch: 2, bridge_id: "b1" });
    assert.equal(window.dog1.state.priorLinkPowerRisk, null,
      "CARBON-R43-2: sync_ack mid-Disarm failed to retire priorLinkPowerRisk.unconfirmedArm");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);

    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 3, bridge_id: "b1", demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, false);
  }

  // Demoted viewer with unconfirmed Arm who takes over via Disarm (promoted to driver) and is immediately
  // re-demoted before localDisarmSeq is acked MUST preserve unresolved own-arm intent into demotedUnconfirmed!
  {
    resetPageState();
    nowMs = 10935000;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
    el("arm").click();
    tickCommands(3);
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, bridge_id: "b1", demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, null);

    // Viewer clicks Disarm -> promoted to driver at epoch 3 (sends localDisarmSeq = 4).
    el("disarm").click();
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 3, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, false);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, window.dog1.state.localDisarmSeq);

    // Re-demoted at epoch 4 before ack:4 -> MUST re-latch demotedUnconfirmed = true!
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 4, bridge_id: "b1", demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
  }
});

test("R44 (NEON-R43-2): readout/reconnect notices never claim unconfirmed Arm when unconfirmedArm===false, and causal driver Idle mid-Disarm clears power risk", () => {
  const allZero = new Array(12).fill(0);

  // (1) Confirmed Active -> demote -> viewer Disarm -> Idle(ack:null, e2) -> graceRejectHello(e2):
  //     unconfirmedArm===false & demotedUnconfirmed===false -> notices use neutral "waiting for robot state"
  //     and "robot state unconfirmed (may still be powered)", NEVER "prior Arm unconfirmed" / "Arm was not confirmed"!
  {
    resetPageState();
    nowMs = 10950000;
    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws1, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
    el("arm").click();
    tickCommands(3);
    sendTelemetry(ws1, "active", { joints: allZero, ack: lastSentSeq(), driver_epoch: 1, bridge_id: "b1" });

    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, bridge_id: "b1", demoted: true, source: "sim" }),
    }));
    el("disarm").click();
    nowMs += 20;
    sendTelemetry(ws1, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 2, bridge_id: "b1" });
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, bridge_id: "b1", demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, false);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    assert.equal(el("drive-readout").textContent, "disarmed — viewer only: waiting for robot state");

    // Stale telemetry with non-unconfirmed viewer risk.
    nowMs += 600;
    tickUi();
    assert.equal(el("drive-readout").textContent, "disarmed — viewer only: telemetry lost (waiting for robot state)");

    // Disconnect while non-unconfirmed power risk is latched on disarmed telemetry.
    ws1.readyState = 3;
    ws1.dispatchEvent(new Event("close"));
    assert.equal(el("drive-readout").textContent, "disarmed — link lost: robot state unconfirmed (may still be powered)");

    // Click Connect -> label===null && unconfirmedArm===false -> neutral reconnecting notice.
    el("connect").click();
    assert.equal(window.dog1.state.priorLinkPowerRisk?.label, null);
    assert.equal(window.dog1.state.priorLinkPowerRisk?.unconfirmedArm, false);
    assert.equal(el("drive-readout").textContent, "disarmed — reconnecting: robot state unconfirmed (may still be powered)");

    // Viewer hello before telemetry with label===null && unconfirmedArm===false -> neutral viewer notice.
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    assert.equal(el("drive-readout").textContent, "disarmed — viewer only: waiting for robot state");
  }

  // (2) Block 6 causal driver Idle mid-Disarm parity with the Fault handler:
  //     (a) causal ack, (b) causal sync_ack, and (c) Teensy reboot Idle(ack:null) all clear power risk while
  //     keeping localDisarmPending=true & #arm/#clear-fault disabled until ack >= localDisarmSeq;
  //     (d) negative: serial-reopen unacked Idle(ack:null, sawDriverAck=false) keeps power risk!
  for (const [idx, kind] of ["ack", "sync_ack", "reboot"].entries()) {
    resetPageState();
    nowMs = 10960000 + idx * 10000;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
    el("arm").click();
    tickCommands(3);
    const armSeq = lastSentSeq();
    sendTelemetry(ws, "active", { joints: allZero, ack: armSeq, driver_epoch: 1, bridge_id: "b1" });
    el("disarm").click();  // localDisarmSeq = armSeq + 1
    assert.equal(window.dog1.state.localDisarmPending, true);

    nowMs += 20;
    if (kind === "ack") {
      sendTelemetry(ws, "idle", { joints: allZero, ack: armSeq, sync_ack: null, driver_epoch: 1, bridge_id: "b1" });
    } else if (kind === "sync_ack") {
      sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: 1, driver_epoch: 1, bridge_id: "b1" });
    } else {
      sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1, bridge_id: "b1" });
    }
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false, `NEON-R43-2 (${kind}): causal driver Idle mid-Disarm left power risk`);
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, null);
    assert.equal(window.dog1.state.localDisarmPending, true, `NEON-R43-2 (${kind}): cleared localDisarmPending before ack>=localDisarmSeq`);
    assert.equal(el("arm").disabled, true);

    // Closing or reconnecting right now shows clean "disarmed" (no false link-lost/requireSync barrier).
    ws.readyState = 3;
    ws.dispatchEvent(new Event("close"));
    assert.equal(el("drive-readout").textContent, "disarmed");
    el("connect").click();
    assert.equal(window.dog1.state.priorLinkPowerRisk, null);
  }
  {
    // Negative: serial-reopen Holding(ack:null) -> Disarm -> unacked Idle(ack:null) keeps power risk.
    resetPageState();
    nowMs = 10995000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
    el("disarm").click();
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
      "NEON-R43-2 (negative): non-causal reopen Idle(ack:null) cleared power risk mid-Disarm");
    assert.equal(window.dog1.state.localDisarmPending, true);
  }
});

test("R44 (OPUS-R43-1): server-initiated control close resets link.driver so reconnect preserves priorLinkPowerRisk.driverEpoch", () => {
  const allZero = new Array(12).fill(0);
  resetPageState();
  nowMs = 11000000;

  // Link 1 (epoch 1): send unconfirmed Arm (unconfirmedPowerEpoch=1), then observe a refreshed
  // driver hello(epoch: 3) without sending any new enable:true at epoch 3.
  el("connect").click();
  const ws1 = latestControlWS();
  ws1.readyState = FakeWS.OPEN;
  ws1.dispatchEvent(new Event("open"));
  ws1.dispatchEvent(new MessageEvent("message", {
    data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, bridge_id: "b1", demoted: false, source: "sim" }),
  }));
  sendTelemetry(ws1, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
  el("arm").click();
  tickCommands(3);
  assert.equal(window.dog1.state.unconfirmedPowerEpoch, 1);
  ws1.dispatchEvent(new MessageEvent("message", {
    data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 3, bridge_id: "b1", demoted: false, source: "sim" }),
  }));
  assert.equal(window.dog1.state.link.driver, true);

  // Server drops Link 1's /control socket (WITHOUT calling link.close()): robot.js:56 must set driver=false!
  ws1.readyState = 3;
  ws1.dispatchEvent(new Event("close"));
  assert.equal(window.dog1.state.link.driver, false,
    "OPUS-R43-1: server-initiated control close left state.link.driver===true");

  // Operator clicks Connect -> Link 2 arrives as viewer at epoch 3 (another operator now drives at epoch 3).
  // Because wasDriver was false at connect(), priorLinkPowerRisk.driverEpoch MUST stay 1 (NOT inflated to 3)!
  el("connect").click();
  assert.equal(window.dog1.state.priorLinkPowerRisk?.driverEpoch, 1,
    "OPUS-R43-1: stale link.driver=true after close inflated priorLinkPowerRisk.driverEpoch from 1 to 3");
  const ws2 = latestControlWS();
  ws2.readyState = FakeWS.OPEN;
  ws2.dispatchEvent(new Event("open"));
  ws2.dispatchEvent(new MessageEvent("message", {
    data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 3, bridge_id: "b1", demoted: false, source: "sim" }),
  }));
  assert.equal(window.dog1.state.demotedUnconfirmed, true);

  // Epoch-3 causal Idle(ack:1) (3 > 1) MUST clear demotedUnconfirmed and unconfirmedPowerRisk cleanly!
  nowMs += 20;
  sendTelemetry(ws2, "idle", { joints: allZero, ack: 1, sync_ack: null, driver_epoch: 3, bridge_id: "b1" });
  assert.equal(window.dog1.state.demotedUnconfirmed, false,
    "OPUS-R43-1: inflated driverEpoch wedged viewer on epoch-3 causal Idle(ack:1)");
  assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
  assert.equal(el("drive-readout").textContent, "disarmed");
});

test("R45 (OPUS-R44-1): armFirstSeq preserves Tick 1-2 armConfirmedAck across Tick 3 so all H1/A1-delivered post-Tick-3 reboot Idle(ack:null) variants disarm with zero enable:true", () => {
  const allZero = new Array(12).fill(0);

  // Parametrized over all Opus R44 post-Tick-3 variants (Tables A-D):
  // F1a-holding: T, H1, T, T, Hn, In
  // F1a-active:  T, A1, T, T, Hn, In
  // F1c:         T, T, H1, T, Hn, In
  // F1b:         T, T, T, H1, Hn, In
  // F1e:         T, T, H1, T, In (RTT > 50 ms, no Hn)
  // F1e-300ms:   T, T, H1, T, +300 ms ticks, In (Table D realistic Teensy boot gap)
  // CTRL-f:      T, H1, T, T, In
  const variants = [
    { name: "F1a-holding", steps: ["T", "H1", "T", "T", "Hn", "In"] },
    { name: "F1a-active", steps: ["T", "A1", "T", "T", "Hn", "In"] },
    { name: "F1c", steps: ["T", "T", "H1", "T", "Hn", "In"] },
    { name: "F1b", steps: ["T", "T", "T", "H1", "Hn", "In"] },
    { name: "F1e", steps: ["T", "T", "H1", "T", "In"] },
    { name: "F1e-300ms", steps: ["T", "T", "H1", "T", "T", "T", "T", "T", "T", "T", "In"] },
    { name: "CTRL-f", steps: ["T", "H1", "T", "T", "In"] },
  ];

  for (const [idx, variant] of variants.entries()) {
    resetPageState();
    nowMs = 11100000 + idx * 10000;
    sentControl.length = 0;
    sentSync.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.lastConfirmedMode, "holding");

    el("arm").click();
    assert.equal(window.dog1.arm.state, "resuming");
    let seq1 = null;
    for (const step of variant.steps) {
      if (step === "T") {
        nowMs += 50;
        tickCommands(1);
        if (seq1 === null) seq1 = lastSentSeq();
      } else if (step === "H1") {
        nowMs += 20;
        sendTelemetry(ws, "holding", { joints: allZero, ack: seq1, driver_epoch: 1 });
      } else if (step === "A1") {
        nowMs += 20;
        sendTelemetry(ws, "active", { joints: allZero, ack: seq1, driver_epoch: 1 });
      } else if (step === "Hn") {
        nowMs += 20;
        sendTelemetry(ws, "holding", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
      } else if (step === "In") {
        nowMs += 20;
        sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
      }
    }

    assert.equal(window.dog1.arm.state, "off",
      `OPUS-R44-1 (${variant.name}): post-Tick-3 reboot Idle(ack:null) left arm.state=${window.dog1.arm.state}`);
    const beforePostTicks = sentControl.length;
    for (let i = 0; i < 3; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    const postIdleCmds = sentControl.slice(beforePostTicks);
    const postIdleEnables = postIdleCmds.filter((c) => c.enable);
    assert.equal(postIdleEnables.length, 0,
      `OPUS-R44-1 (${variant.name}): pumped enable:true into Idle: ${JSON.stringify(postIdleEnables)}`);

    if (window.dog1.state.awaitingSync !== null) {
      assert.equal(postIdleCmds.length, 0,
        `OPUS-R44-1 (${variant.name}): emitted commands while awaitingSync paused`);
      assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
        `OPUS-R44-1 (${variant.name}): dropped unconfirmedPowerRisk while awaitingSync`);
      const sy = window.dog1.state.awaitingSync.syncSeq;
      nowMs += 20;
      sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: sy, driver_epoch: 1 });
      assert.equal(window.dog1.state.awaitingSync, null);
      assert.equal(window.dog1.state.armNotice, "Arm not confirmed: robot still Idle");
      assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
      assert.equal(el("arm").disabled, false);
      const afterResolve = sentControl.length;
      nowMs += 50;
      tickCommands(1);
      assert.equal(sentControl.slice(afterResolve).some((c) => c.enable), false,
        `OPUS-R44-1 (${variant.name}): sent enable:true after sync_ack resolution`);
    }
  }

  // Control F1g (T, H1, T, T, I2): non-null ack=2 < armStartSeq=3 stays classified as pre-resume (R29/R30/R34).
  {
    resetPageState();
    nowMs = 11190000;
    sentControl.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    nowMs += 50;
    tickCommands(1);  // seq 1
    const seq1 = lastSentSeq();
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: seq1, driver_epoch: 1 });
    nowMs += 50;
    tickCommands(1);  // seq 2
    const seq2 = lastSentSeq();
    nowMs += 50;
    tickCommands(1);  // seq 3 (resume: true, armStartSeq = 3, armFirstSeq = 1)
    assert.equal(window.dog1.state.armFirstSeq, seq1);
    assert.equal(window.dog1.state.armStartSeq, seq2 + 1);
    assert.equal(window.dog1.state.armConfirmedAck, true);
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: seq2, driver_epoch: 1 });
    assert.notEqual(window.dog1.arm.state, "off",
      "OPUS-R44-1 (F1g control): pre-resume Idle(ack=2 < armStartSeq=3) must remain pre-arm");

    // clearArmLatches() resets armFirstSeq=null so a subsequent Disarm + post-Disarm Holding ack
    // never spuriously re-latches armConfirmedAck (kills omitting armFirstSeq=null in clearArmLatches).
    el("disarm").click();
    assert.equal(window.dog1.state.armFirstSeq, null);
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: seq2, driver_epoch: 1 });
    assert.equal(window.dog1.state.armConfirmedAck, false);
  }
});

test("R45 (NEON-R44-1): fresh driver enable:true clears powerSyncSeq so stale sync_ack never breaks demotion, reconnect, or second-timeout barriers", () => {
  const allZero = new Array(12).fill(0);

  function setupLateConfirmAndResume(baseNow, startMode = "idle") {
    resetPageState();
    nowMs = baseNow;
    sentControl.length = 0;
    sentSync.length = 0;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws, startMode, { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
    el("arm").click();
    for (let i = 0; i < 4; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    const seq4 = lastSentSeq();
    const seq3 = seq4 - 1;
    assert.equal(window.dog1.state.armConfirm?.cmdSeq, seq3);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, seq4);

    // Timeout -> pauseForCausalSync sends sync 1 and sets powerSyncSeq = 1.
    nowMs += LIMITS.arm_confirm_ms + 50;
    tickCommands(1);
    const sy1 = window.dog1.state.awaitingSync.syncSeq;
    assert.equal(window.dog1.state.powerSyncSeq, sy1);

    // Late confirmation at ack=3 (sync_ack: null) resolves awaitingSync via cmdProven while seq 4 stays unacked.
    nowMs += 20;
    sendTelemetry(ws, startMode === "idle" ? "active" : "holding", {
      joints: allZero, ack: seq3, sync_ack: null, driver_epoch: 1, bridge_id: "b1",
    });
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(el("arm").disabled, false);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, seq4);
    assert.equal(window.dog1.state.powerSyncSeq, sy1);

    // Operator clicks Arm to resume -> fresh enable:true (seq 5..7) MUST clear powerSyncSeq = null!
    el("arm").click();
    for (let i = 0; i < 3; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    const seq7 = lastSentSeq();
    assert.equal(window.dog1.state.unconfirmedPowerSeq, seq7);
    assert.equal(window.dog1.state.powerSyncSeq, null,
      `NEON-R44-1 (${startMode}): fresh enable:true failed to clear stale powerSyncSeq`);
    return { ws, seq3, seq4, seq7, sy1 };
  }

  // (1) PROBE 1A (demotion barrier): stale Active(ack:4, sync_ack:1) must NOT wipe unconfirmedPowerSeq=7.
  for (const [idx, startMode] of ["idle", "holding"].entries()) {
    const { ws, seq4, seq7, sy1 } = setupLateConfirmAndResume(11200000 + idx * 10000, startMode);
    nowMs += 20;
    sendTelemetry(ws, startMode === "idle" ? "active" : "holding", {
      joints: allZero, ack: seq4, sync_ack: sy1, driver_epoch: 1, bridge_id: "b1",
    });
    assert.equal(window.dog1.state.unconfirmedPowerSeq, seq7,
      `NEON-R44-1 PROBE 1A (${startMode}): stale sync_ack wiped unconfirmedPowerSeq mid-armConfirm`);
    assert.equal(window.dog1.state.armConfirm?.cmdSeq, seq7);

    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, bridge_id: "b1", demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, true,
      `NEON-R44-1 PROBE 1A (${startMode}): demotion dropped demotedUnconfirmed`);
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, 1);

    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 2, bridge_id: "b1" });
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
      `NEON-R44-1 PROBE 1A (${startMode}): lagging Idle(ack:null) cleared viewer power risk`);
    assert.match(el("drive-readout").textContent, /viewer only: prior Arm unconfirmed/);
  }

  // (2) PROBE 1A-variant2 (reconnect limp drop): Holding(ack:4, sync_ack:1) -> Connect -> driver hello
  //     must arm requireSync awaitingSync and emit 0 enable:false limp drops on lagging Idle(ack:null).
  {
    const { ws, seq4, seq7, sy1 } = setupLateConfirmAndResume(11220000, "idle");
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: seq4, sync_ack: sy1, driver_epoch: 1, bridge_id: "b1" });
    assert.equal(window.dog1.state.unconfirmedPowerSeq, seq7);

    el("connect").click();
    assert.equal(window.dog1.state.priorLinkPowerRisk?.unconfirmedArm, true,
      "NEON-R44-1 PROBE 1A-variant2: Connect lost priorLinkPowerRisk.unconfirmedArm");
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 2, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.awaitingSync?.requireSync, true,
      "NEON-R44-1 PROBE 1A-variant2: Link 2 skipped requireSync barrier");

    const beforeLag = sentControl.length;
    nowMs += 20;
    sendTelemetry(ws2, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 2, bridge_id: "b1" });
    nowMs += 50;
    tickCommands(1);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    assert.equal(el("arm").disabled, true);
    assert.equal(sentControl.slice(beforeLag).length, 0,
      "NEON-R44-1 PROBE 1A-variant2: emitted uncommanded enable:false limp drop on reconnect");
  }

  // (3) PROBE 1A-variant3 (second timeout): timeout sends sync 2 -> powerSyncSeq MUST be 2 (not stale 1),
  //     so late Idle(ack:4, sync_ack:1) does NOT retire unconfirmedPowerSeq=7 or awaitingSync!
  {
    const { ws, seq4, seq7, sy1 } = setupLateConfirmAndResume(11230000, "idle");
    nowMs += LIMITS.arm_confirm_ms + 50;
    tickCommands(1);
    const sy2 = window.dog1.state.awaitingSync.syncSeq;
    assert.ok(sy2 > sy1);
    assert.equal(window.dog1.state.powerSyncSeq, sy2,
      "NEON-R44-1 PROBE 1A-variant3: second timeout pinned powerSyncSeq to stale sync 1");

    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: seq4, sync_ack: sy1, driver_epoch: 1, bridge_id: "b1" });
    assert.equal(window.dog1.state.unconfirmedPowerSeq, seq7,
      "NEON-R44-1 PROBE 1A-variant3: stale sync_ack:1 retired unconfirmedPowerSeq=7");
    assert.equal(window.dog1.state.awaitingSync?.syncSeq, sy2);
  }
});

test("R45 (NEON-R44-2 / OPUS-R44-3): powerArmEdgeSeq retires on non-Idle ack>=edge and updates on later resume edges so pre-arm Idle never wipes unconfirmedPowerSeq", () => {
  const allZero = new Array(12).fill(0);

  // (1) PROBE 1B (two-edge test, kills NEON-R44-2 & OPUS-R44-3 M07):
  //     Idle -> Arm -> seq 3 (edge=3), seq 4 -> Active(ack:3) clears powerArmEdgeSeq=null while keeping
  //     unconfirmedPowerSeq=4 -> Holding(ack:3) -> Arm -> seq 5, 6, 7 (resume:true sets powerArmEdgeSeq=7)
  //     -> pre-arm Idle(ack:4 < armStartSeq=7) MUST NOT trigger idleEdgeRejected!
  {
    resetPageState();
    nowMs = 11300000;
    sentControl.length = 0;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
    el("arm").click();
    for (let i = 0; i < 4; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    const seq4 = lastSentSeq();
    const seq3 = seq4 - 1;
    assert.equal(window.dog1.state.powerArmEdgeSeq, seq3);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, seq4);

    // Active(ack: 3) proves seq 3 was accepted -> clears powerArmEdgeSeq while keeping unconfirmedPowerSeq=4.
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: seq3, driver_epoch: 1, bridge_id: "b1" });
    assert.equal(window.dog1.state.armConfirm, null);
    assert.equal(window.dog1.state.powerArmEdgeSeq, null,
      "NEON-R44-2: Active(ack>=powerArmEdgeSeq) failed to retire powerArmEdgeSeq");
    assert.equal(window.dog1.state.unconfirmedPowerSeq, seq4);

    // Holding(ack: 3) -> Arm -> 3 ticks (seq 5, 6, 7 resume:true) sets powerArmEdgeSeq = 7.
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: seq3, driver_epoch: 1, bridge_id: "b1" });
    el("arm").click();
    for (let i = 0; i < 3; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    const seq7 = lastSentSeq();
    assert.equal(window.dog1.state.powerArmEdgeSeq, seq7,
      "OPUS-R44-3 / NEON-R44-2: resume edge failed to update powerArmEdgeSeq to seq 7");
    assert.equal(window.dog1.state.armStartSeq, seq7);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, seq7);

    // Pre-arm Idle(ack: 4) (seq3 <= 4 < seq7) must NOT wipe unconfirmedPowerSeq mid-armConfirm!
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: seq4, driver_epoch: 1, bridge_id: "b1" });
    assert.equal(window.dog1.state.unconfirmedPowerSeq, seq7,
      "NEON-R44-2 PROBE 1B: pre-arm Idle(ack:4) wiped unconfirmedPowerSeq=7 mid-armConfirm");
    assert.equal(window.dog1.state.armConfirm?.cmdSeq, seq7);
    assert.equal(window.dog1.arm.state, "resuming");

    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, bridge_id: "b1", demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, true,
      "NEON-R44-2 PROBE 1B: demotion dropped demotedUnconfirmed with seq 5..7 unacked");
  }

  // (2) Direct non-Idle retirement kill test (kills deleting the powerArmEdgeSeq else-if even without set-once):
  //     Idle -> Arm -> seq 3 (edge=3), seq 4 -> Active(ack:3) clears powerArmEdgeSeq=null ->
  //     peer grace stop produces Idle(ack:3) while seq 4 (enable:true) is still on the wire ->
  //     MUST NOT trigger idleEdgeRejected; MUST keep unconfirmedPowerSeq=4 and pause behind awaitingSync!
  {
    resetPageState();
    nowMs = 11310000;
    sentControl.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    for (let i = 0; i < 4; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    const seq4 = lastSentSeq();
    const seq3 = seq4 - 1;
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: seq3, driver_epoch: 1 });
    assert.equal(window.dog1.state.powerArmEdgeSeq, null);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, seq4);

    const beforeIdle = sentControl.length;
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: seq3, driver_epoch: 1 });
    assert.equal(window.dog1.state.unconfirmedPowerSeq, seq4,
      "NEON-R44-2: Idle(ack:3) after Active(ack:3) falsely triggered idleEdgeRejected with seq 4 in flight");
    assert.notEqual(window.dog1.state.awaitingSync, null);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    nowMs += 50;
    tickCommands(1);
    assert.equal(sentControl.slice(beforeIdle).length, 0);
  }

  // (3) Mid-resume Tick 5 variant (before Tick 7 sets new powerArmEdgeSeq):
  //     Active(ack:3) -> Holding(ack:3) -> Arm -> Tick 5 (seq 5) -> Idle(ack:4) keeps unconfirmedPowerSeq=5!
  {
    resetPageState();
    nowMs = 11320000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    for (let i = 0; i < 4; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    const seq4 = lastSentSeq();
    const seq3 = seq4 - 1;
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: seq3, driver_epoch: 1 });
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: seq3, driver_epoch: 1 });
    el("arm").click();
    nowMs += 50;
    tickCommands(1);  // Tick 5: seq 5 (enable:true, resume:false), powerArmEdgeSeq is still null
    const seq5 = lastSentSeq();
    assert.equal(window.dog1.state.powerArmEdgeSeq, null);
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: seq4, driver_epoch: 1 });
    assert.equal(window.dog1.state.unconfirmedPowerSeq, seq5,
      "NEON-R44-2: Idle(ack:4) during Tick 5 falsely retired unconfirmedPowerSeq=5");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
  }

  // (4) Positive Holding-resume edge retirement: Holding -> Arm -> seq 1..4 (powerArmEdgeSeq=3) -> Disarm -> Idle(ack:3).
  {
    resetPageState();
    nowMs = 11330000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    for (let i = 0; i < 4; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    const seq4 = lastSentSeq();
    const seq3 = seq4 - 1;
    assert.equal(window.dog1.state.powerArmEdgeSeq, seq3);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, seq4);
    el("disarm").click();
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: seq3, driver_epoch: 1 });
    assert.equal(window.dog1.state.unconfirmedPowerSeq, null,
      "NEON-R44-2: causal Idle(ack>=resumeEdge) failed to retire unconfirmedPowerSeq");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
  }
});

test("R45 (NEON-R44-3): defensive bridge_id-without-epoch connect() carry and refreshed driver hello guards", () => {
  const allZero = new Array(12).fill(0);

  // (1) Epoch-less bridge_id provenance carry (kills removing `|| state.unconfirmedPowerBridgeId !== null` in connect()).
  {
    resetPageState();
    nowMs = 11400000;
    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws1, "idle", { joints: allZero, ack: null, bridge_id: "b1" });
    el("arm").click();
    tickCommands(3);
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, null);
    assert.equal(window.dog1.state.unconfirmedPowerBridgeId, "b1");

    // Demoted with unresolved Arm, then observes restarted bridge "b2" telemetry before clicking Connect.
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, bridge_id: "b1", demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, bridge_id: "b2", demoted: false, source: "sim" }),
    }));
    nowMs += 20;
    sendTelemetry(ws1, "active", { joints: allZero, ack: null, bridge_id: "b2" });
    el("connect").click();
    assert.equal(window.dog1.state.priorLinkPowerRisk?.bridgeId, "b1",
      "NEON-R44-3: epoch-less unconfirmedPowerBridgeId was overwritten by live bridge_id on connect()");
  }

  // (2) Refreshed driver hello while awaitingSync is active (kills removing `!state.awaitingSync` in hello(isDriver)).
  {
    resetPageState();
    nowMs = 11410000;
    sentSync.length = 0;
    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws1, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
    el("arm").click();
    tickCommands(3);

    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 2, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    const sy1 = window.dog1.state.awaitingSync.syncSeq;
    const syncCountBefore = sentSync.length;

    // Refreshed driver hello must NOT overwrite awaitingSync.syncSeq or emit a duplicate sync.
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 2, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.awaitingSync?.syncSeq, sy1,
      "NEON-R44-3: refreshed driver hello clobbered awaitingSync.syncSeq");
    assert.equal(sentSync.length, syncCountBefore);
  }

  // (3) Refreshed driver hello during localDisarmPending after localDisarmSeq is already set
  //     (kills removing `!state.localDisarmPending` in hello(isDriver)).
  {
    resetPageState();
    nowMs = 11420000;
    sentSync.length = 0;
    el("connect").click();
    const ws1 = latestControlWS();
    ws1.readyState = FakeWS.OPEN;
    ws1.dispatchEvent(new Event("open"));
    ws1.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws1, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
    el("arm").click();
    tickCommands(3);

    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 2, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.notEqual(window.dog1.state.localDisarmSeq, null);
    assert.equal(window.dog1.state.awaitingSync, null);
    const syncCountBefore = sentSync.length;
    const cmdCountBefore = sentControl.length;

    // Refreshed driver hello must NOT arm awaitingSync or emit an extra Disarm command during localDisarmPending!
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 2, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.awaitingSync, null,
      "NEON-R44-3: refreshed driver hello armed awaitingSync during localDisarmPending");
    assert.equal(sentSync.length, syncCountBefore);
    assert.equal(sentControl.length, cmdCountBefore,
      "refreshed driver hello during localDisarmPending with localDisarmSeq already set emitted an extra command");
  }

  // (4) sendCausalSync preserves the first powerSyncSeq across SYNC_RETRY_MS retries
  //     (kills removing `&& state.powerSyncSeq === null` in sendCausalSync()).
  {
    resetPageState();
    nowMs = 11430000;
    sentSync.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    nowMs += LIMITS.arm_confirm_ms + 50;
    tickCommands(1);  // sends sync 1 -> powerSyncSeq = 1
    const sy1 = window.dog1.state.awaitingSync.syncSeq;
    assert.equal(window.dog1.state.powerSyncSeq, sy1);

    // After SYNC_RETRY_MS (250 ms), retry sends sync 2 while powerSyncSeq MUST remain sy1!
    nowMs += 300;
    tickUi();
    assert.ok(sentSync.length >= 2);
    assert.equal(window.dog1.state.powerSyncSeq, sy1,
      "NEON-R44-3: sync retry overwrote first powerSyncSeq");

    // Disarm, then Fault(sync_ack: sy1) MUST still retire unconfirmedPowerSeq via sy1!
    el("disarm").click();
    nowMs += 20;
    sendTelemetry(ws, "fault", { joints: allZero, ack: null, sync_ack: sy1, driver_epoch: 1 });
    assert.equal(window.dog1.state.unconfirmedPowerSeq, null,
      "NEON-R44-3: overwritten powerSyncSeq prevented sync_ack:sy1 from retiring unconfirmedPowerSeq");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
  }
});

test("R46 (NEON-R45-1): expireUnconfirmedArm passes unconfirmedPowerSeq without armStartSeq fallback so pre-outage buffered Holding/Active frames cannot bypass awaitingSync", () => {
  const allZero = new Array(12).fill(0);

  // (1) Holding-ack after Tick 1 of resuming retires unconfirmedPowerSeq=null while armStartSeq=1 and
  //     arm.state stays "resuming" (Active-ack after Tick 1 settles arm.state to "on" per CARBON-R47-1).
  //     After a >= 500 ms telemetry outage before Tick 2, expireUnconfirmedArm MUST pass cmdSeq=null so pre-outage
  //     buffered Holding(ack:1, sync_ack:null) and Active(ack:1, sync_ack:null) keep awaitingSync locked until sync_ack!
  for (const [idx, bufferedMode] of ["holding", "active"].entries()) {
    resetPageState();
    nowMs = 11500000 + idx * 10000;
    sentControl.length = 0;
    sentSync.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, driver_epoch: 1 });

    el("arm").click();
    assert.equal(window.dog1.arm.state, "resuming");
    nowMs += 50;
    tickCommands(1);  // Tick 1: seq 1 (armStartSeq=1, unconfirmedPowerSeq=1)
    const seq1 = lastSentSeq();
    assert.equal(window.dog1.state.armStartSeq, seq1);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, seq1);

    // Tick 1 is acknowledged in Holding before the telemetry outage -> unconfirmedPowerSeq retires to null,
    // armStartSeq stays seq1, and arm.state stays "resuming".
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: seq1, sync_ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.unconfirmedPowerSeq, null);
    assert.equal(window.dog1.state.armStartSeq, seq1);
    assert.equal(window.dog1.arm.state, "resuming");

    // 520 ms telemetry outage before Tick 2 -> expireUnconfirmedArm must pause with cmdSeq: null!
    nowMs += 520;
    tickUi();
    assert.equal(window.dog1.arm.state, "off");
    assert.notEqual(window.dog1.state.awaitingSync, null);
    assert.equal(window.dog1.state.awaitingSync.pendingMode, "holding");
    assert.equal(window.dog1.state.awaitingSync.cmdSeq, null,
      `NEON-R45-1 (${bufferedMode}): expireUnconfirmedArm fell back to already-acked armStartSeq=${seq1}`);
    const sy1 = window.dog1.state.awaitingSync.syncSeq;
    assert.equal(el("arm").disabled, true);

    // Pre-outage buffered Holding(ack:seq1, sync_ack:null) or Active(ack:seq1, sync_ack:null) MUST NOT clear awaitingSync!
    nowMs += 20;
    sendTelemetry(ws, bufferedMode, { joints: allZero, ack: seq1, sync_ack: null, driver_epoch: 1 });
    assert.notEqual(window.dog1.state.awaitingSync, null,
      `NEON-R45-1 (${bufferedMode}): pre-outage buffered ${bufferedMode}(ack:${seq1}, sync_ack:null) bypassed awaitingSync`);
    assert.equal(el("arm").disabled, true,
      `NEON-R45-1 (${bufferedMode}): #arm unlocked without post-outage sync_ack`);
    assert.doesNotMatch(el("drive-readout").textContent, /Arm confirmed late|robot still Holding/);

    // Genuine post-outage sync_ack >= sy1 resolves awaitingSync cleanly.
    nowMs += 20;
    sendTelemetry(ws, bufferedMode, { joints: allZero, ack: seq1, sync_ack: sy1, driver_epoch: 1 });
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(el("arm").disabled, false);
    if (bufferedMode === "holding") {
      assert.equal(window.dog1.state.armNotice, "Arm not confirmed: robot still Holding");
    } else {
      assert.match(el("drive-readout").textContent, /Arm confirmed late/);
    }
  }

  // (2) When Tick 2 (seq 2) IS still unacked (unconfirmedPowerSeq=2 > armStartSeq=1), stale abort MUST pass
  //     cmdSeq=2 (unconfirmedPowerSeq) so Idle(ack:1, sync_ack:null) cannot resolve with stale power risk!
  {
    resetPageState();
    nowMs = 11520000;
    sentControl.length = 0;
    sentSync.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    nowMs += 50;
    tickCommands(1);  // seq 1
    const seq1 = lastSentSeq();
    nowMs += 50;
    tickCommands(1);  // seq 2 (unconfirmedPowerSeq=2, armStartSeq=1)
    const seq2 = lastSentSeq();
    assert.equal(window.dog1.state.armStartSeq, seq1);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, seq2);

    nowMs += 520;
    tickUi();
    assert.equal(window.dog1.state.awaitingSync?.cmdSeq, seq2);

    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: seq1, sync_ack: null, driver_epoch: 1 });
    assert.notEqual(window.dog1.state.awaitingSync, null,
      "NEON-R45-1: Idle(ack:seq1 < unconfirmedPowerSeq=seq2) resolved awaitingSync prematurely");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
  }
});

test("R46 (OPUS-R45-1 / OPUS-R46-3): pre-causal-ack reboot Idle(ack:null) pauses safely within arm_confirm_ms after Tick-3 resume edge (<= arm_confirm_ms + 2 ticks + poll cadence from Idle) and recovers on sync_ack; post-Idle(ack>=armFirstSeq) reboot disarms immediately", () => {
  const allZero = new Array(12).fill(0);
  const noH1Variants = [
    { name: "NH-pre-T1", steps: ["T", "In"] },
    { name: "NH-pre-T2", steps: ["T", "T", "In"] },
    { name: "NH-post-T3", steps: ["T", "T", "T", "In"] },
    { name: "NH-post-T3-Hn", steps: ["T", "T", "T", "Hn", "In"] },
  ];

  // (1) Under acked follow-up Idle frames: at most 1 enable:true after In, 0 enable:false overall,
  //     and causal Idle(ack>=cmdSeq) disarms with unconfirmedPowerRisk === false.
  for (const [idx, variant] of noH1Variants.entries()) {
    resetPageState();
    nowMs = 11600000 + idx * 10000;
    sentControl.length = 0;
    sentSync.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();

    let postInIndex = null;
    for (const step of variant.steps) {
      if (step === "T") {
        nowMs += 50;
        tickCommands(1);
      } else if (step === "Hn") {
        nowMs += 20;
        sendTelemetry(ws, "holding", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
      } else if (step === "In") {
        nowMs += 20;
        sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
        postInIndex = sentControl.length;
      }
    }
    assert.notEqual(window.dog1.arm.state, "off",
      `OPUS-R45-1 (${variant.name}, acked): pre-causal-ack In should stay pre-arm until causal ack or timeout`);
    assert.equal(window.dog1.state.armConfirmedAck, false);

    // Follow-up command ticks interleaved with acked Idle frames resolve within 1 post-In enable:true (absorbed by D22 rising-edge guard).
    for (let i = 0; i < 6 && window.dog1.arm.state !== "off"; i += 1) {
      nowMs += 50;
      tickCommands(1);
      nowMs += 20;
      sendTelemetry(ws, "idle", { joints: allZero, ack: lastSentSeq(), sync_ack: null, driver_epoch: 1 });
    }
    assert.equal(window.dog1.arm.state, "off", `OPUS-R45-1 (${variant.name}, acked): did not disarm on causal Idle ack`);
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    const postInEnables = sentControl.slice(postInIndex).filter((c) => c.enable);
    const allDisables = sentControl.filter((c) => !c.enable);
    assert.ok(postInEnables.length <= 1,
      `OPUS-R45-1 (${variant.name}, acked): expected <=1 enable:true after In, got ${postInEnables.length}`);
    assert.equal(allDisables.length, 0,
      `OPUS-R45-1 (${variant.name}, acked): expected 0 enable:false overall, got ${allDisables.length}`);
  }

  // (2) Under persistent ack:null at real 50 ms command / 20 ms telemetry / 100 ms UI cadence (OPUS-R46-3):
  //     pauses with "Arm not confirmed: waiting for robot state" within arm_confirm_ms (+ poll cadence)
  //     after the Tick-3 resume edge — i.e., <= arm_confirm_ms + 2 * command_period_ms + telemetry_period_ms
  //     (<= 590 ms measured, <= 11 post-In enable:true frames, 0 enable:false) from the reboot Idle — keeping
  //     unconfirmedPowerRisk === true until sync_ack resolves cleanly.
  for (const [idx, variant] of noH1Variants.entries()) {
    resetPageState();
    nowMs = 11650000 + idx * 10000;
    sentControl.length = 0;
    sentSync.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();

    let armConfirmAt = null;
    let inAt = null;
    let postInIndex = null;
    let lastCmdAt = nowMs;
    let lastTelAt = nowMs;
    let lastUiAt = nowMs;
    for (const step of variant.steps) {
      if (step === "T") {
        nowMs += LIMITS.command_period_ms;
        tickCommands(1);
        lastCmdAt = nowMs;
        if (armConfirmAt === null && window.dog1.state.armConfirm !== null) {
          armConfirmAt = window.dog1.state.armConfirm.sinceAt;
        }
      } else if (step === "Hn") {
        nowMs += LIMITS.telemetry_period_ms;
        sendTelemetry(ws, "holding", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
        lastTelAt = nowMs;
      } else if (step === "In") {
        nowMs += LIMITS.telemetry_period_ms;
        sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
        lastTelAt = nowMs;
        inAt = nowMs;
        postInIndex = sentControl.length;
      }
    }

    let pausedAt = null;
    for (let stepMs = 0; stepMs < 1000 && window.dog1.state.awaitingSync === null; stepMs += 10) {
      nowMs += 10;
      if (nowMs - lastCmdAt >= LIMITS.command_period_ms) {
        tickCommands(1);
        lastCmdAt = nowMs;
        if (armConfirmAt === null && window.dog1.state.armConfirm !== null) {
          armConfirmAt = window.dog1.state.armConfirm.sinceAt;
        }
      }
      if (window.dog1.state.awaitingSync === null && nowMs - lastTelAt >= LIMITS.telemetry_period_ms) {
        sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
        lastTelAt = nowMs;
      }
      if (window.dog1.state.awaitingSync === null && nowMs - lastUiAt >= 100) {
        tickUi();
        lastUiAt = nowMs;
      }
      if (window.dog1.state.awaitingSync !== null) pausedAt = nowMs;
    }
    assert.notEqual(armConfirmAt, null, `OPUS-R45-1 (${variant.name}, ack:null): never reached Tick-3 armConfirm`);
    assert.notEqual(inAt, null, `OPUS-R46-3 (${variant.name}, ack:null): missing In timestamp`);
    assert.notEqual(window.dog1.state.awaitingSync, null, `OPUS-R45-1 (${variant.name}, ack:null): never paused for sync`);
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.armNotice, "Arm not confirmed: waiting for robot state");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true,
      `OPUS-R46-3 (${variant.name}, ack:null): unconfirmedPowerRisk must remain latched at pause until sync_ack resolves`);
    assert.ok(
      pausedAt - armConfirmAt <= LIMITS.arm_confirm_ms + LIMITS.telemetry_period_ms,
      `OPUS-R46-3 (${variant.name}, ack:null): pause took ${pausedAt - armConfirmAt} ms after Tick-3 armConfirm`,
    );
    assert.ok(
      pausedAt - inAt <= LIMITS.arm_confirm_ms + 2 * LIMITS.command_period_ms + LIMITS.telemetry_period_ms,
      `OPUS-R46-3 (${variant.name}, ack:null): pause took ${pausedAt - inAt} ms after reboot Idle`,
    );
    const postInEnables = sentControl.slice(postInIndex).filter((c) => c.enable);
    assert.ok(
      postInEnables.length <= 11,
      `OPUS-R46-3 (${variant.name}, ack:null): sent ${postInEnables.length} > 11 post-Idle enable:true frames`,
    );
    assert.equal(sentControl.filter((c) => !c.enable).length, 0);

    // sync_ack resolves cleanly to "robot still Idle" with unconfirmedPowerRisk === false.
    const sy = window.dog1.state.awaitingSync.syncSeq;
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: sy, driver_epoch: 1 });
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(window.dog1.state.armNotice, "Arm not confirmed: robot still Idle");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(el("arm").disabled, false);
  }

  // (3) Post-Idle(ack:seq2 >= armFirstSeq) reboot Idle(ack:null) ([T, T, T, Idle(ack:seq2), Idle(ack:null)]):
  //     Idle(ack:seq2) stays pre-arm (seq2 < armStartSeq=seq3) while latching armConfirmedAck=true, so the
  //     subsequent reboot Idle(ack:null) disarms immediately with 0 post-In enable:true frames!
  {
    resetPageState();
    nowMs = 11700000;
    sentControl.length = 0;
    sentSync.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    nowMs += 50; tickCommands(1);  // seq 1 (armFirstSeq=1)
    nowMs += 50; tickCommands(1);  // seq 2
    const seq2 = lastSentSeq();
    nowMs += 50; tickCommands(1);  // seq 3 (resume:true, armStartSeq=3)
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: seq2, sync_ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.armConfirmedAck, true);
    assert.notEqual(window.dog1.arm.state, "off");

    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.arm.state, "off");
    const beforePost = sentControl.length;
    for (let i = 0; i < 3; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    assert.equal(sentControl.slice(beforePost).filter((c) => c.enable).length, 0);
  }
});

test("R46 (CARBON-R45-3 / NEON-R45-3): direct regression pins for !isDriver latches, Fault guards, and Block 2 pendingMode==='idle'", () => {
  const allZero = new Array(12).fill(0);

  // (1) !isDriver hello clears powerArmEdgeSeq and powerSyncSeq (CARBON-R45-3).
  {
    // (1a) Demotion while powerArmEdgeSeq !== null clears powerArmEdgeSeq=null.
    resetPageState();
    nowMs = 11750000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    assert.notEqual(window.dog1.state.powerArmEdgeSeq, null);
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.powerArmEdgeSeq, null, "CARBON-R45-3: demotion left powerArmEdgeSeq non-null");
    assert.equal(window.dog1.state.powerSyncSeq, null);

    // (1b) Demotion while powerSyncSeq !== null clears powerSyncSeq=null.
    resetPageState();
    nowMs = 11760000;
    const ws2 = connectAsDriver();
    sendTelemetry(ws2, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    nowMs += LIMITS.arm_confirm_ms + 50;
    tickCommands(1);
    assert.notEqual(window.dog1.state.powerSyncSeq, null);
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.powerSyncSeq, null, "CARBON-R45-3: demotion left powerSyncSeq non-null");
    assert.equal(window.dog1.state.powerArmEdgeSeq, null);
  }

  // (2) isPreArmFrame mode !== "fault" (CARBON-R45-3): Holding -> Arm -> Tick 1 -> Fault(ack:null) ->
  //     slider edit in Fault -> Clear fault -> Idle MUST preserve the intentional disarmed pre-arm edit!
  {
    resetPageState();
    nowMs = 11770000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    nowMs += 50;
    tickCommands(1);  // armStartSeq=1, armConfirmedAck=false
    assert.equal(window.dog1.state.lastConfirmedMode, "holding");

    nowMs += 20;
    sendTelemetry(ws, "fault", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.lastConfirmedMode, "fault",
      "CARBON-R45-3: Fault(ack:null) during unconfirmed resume failed to update lastConfirmedMode to fault");

    // Operator makes an intentional disarmed pre-arm slider edit in Fault, then clears the fault.
    el("j1").value = "15";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], true);
    assert.equal(window.dog1.state.armedLegEdited[0], false);
    el("clear-fault").click();
    nowMs += 50;
    tickCommands(1);
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: lastSentSeq(), driver_epoch: 1 });
    assert.equal(window.dog1.state.legEdited[0], true,
      "CARBON-R45-3: stale lastConfirmedMode='holding' caused Fault->Idle to wipe intentional disarmed edit");
    assert.equal(el("j1").value, "15");
    assert.equal(el("j1-value").textContent, "15.0°");
  }

  // (3) Block 5 mode === "idle" pause guard (CARBON-R45-3) & Block 3 mode === "fault" guard (NEON-R46-2):
  //     (3a) Active(ack:3) -> Tick 4 (unacked enable:true) -> Fault(ack:null) MUST NOT call pauseForCausalSync!
  //     (3b) Holding -> Arm -> Tick 1 (allowDisarmSend===false, unconfirmedPowerSeq=1) -> Fault(ack:null)
  //          MUST transition allowDisarmSend from false -> true (kills removing mode === "fault" at Block 3)!
  {
    resetPageState();
    nowMs = 11780000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    const seq3 = lastSentSeq();
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: seq3, driver_epoch: 1 });
    nowMs += 50;
    tickCommands(1);  // seq 4 (unconfirmedPowerSeq = 4 -> !driverIdleSafe)
    assert.notEqual(window.dog1.state.unconfirmedPowerSeq, null);

    nowMs += 20;
    sendTelemetry(ws, "fault", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.awaitingSync, null,
      "CARBON-R45-3: Fault with unacked enable:true falsely armed awaitingSync");
    assert.equal(window.dog1.state.armUnconfirmed, false);
    assert.equal(window.dog1.state.armNotice, "");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, false);
    assert.equal(window.dog1.state.allowDisarmSend, true);

    // (3b) NEON-R46-2: allowDisarmSend starts false in Holding + Tick 1 (!driverIdleSafe) -> Fault transitions false -> true.
    resetPageState();
    nowMs = 11785000;
    const wsH = connectAsDriver();
    sendTelemetry(wsH, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.allowDisarmSend, false);
    el("arm").click();
    nowMs += 50;
    tickCommands(1);  // seq 1 -> unconfirmedPowerSeq = 1 (!driverIdleSafe), allowDisarmSend still false
    assert.equal(window.dog1.state.allowDisarmSend, false);
    assert.notEqual(window.dog1.state.unconfirmedPowerSeq, null);
    nowMs += 20;
    sendTelemetry(wsH, "fault", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.allowDisarmSend, true,
      "NEON-R46-2: Block 3 mode==='fault' failed to transition allowDisarmSend false->true when !driverIdleSafe");
  }

  // (4) Block 5 && mode === "idle" armNotice guard (CARBON-R45-3): Holding -> Arm -> Tick 1 -> Holding(ack:1) ->
  //     Fault(ack:1) MUST leave armNotice === "" (never "Arm not confirmed: robot still Idle")!
  {
    resetPageState();
    nowMs = 11790000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    nowMs += 50;
    tickCommands(1);  // seq 1 (arm.state === "resuming")
    const seq1 = lastSentSeq();
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: seq1, driver_epoch: 1 });  // driverIdleSafe === true
    assert.equal(window.dog1.arm.state, "resuming");

    nowMs += 20;
    sendTelemetry(ws, "fault", { joints: allZero, ack: seq1, driver_epoch: 1 });
    assert.equal(window.dog1.state.armNotice, "",
      "CARBON-R45-3: Fault during resuming set non-empty armNotice");
    assert.equal(window.dog1.arm.state, "off");
  }

  // (5) Block 2 pendingMode === "idle" bypass guard (NEON-R45-3 / B15): Holding -> Arm -> stale before Tick 1
  //     (pendingMode="holding", cmdSeq=null, requireSync=false) -> lagging Active(ack:null, sync_ack:null)
  //     MUST stay locked in awaitingSync until sync_ack arrives!
  {
    resetPageState();
    nowMs = 11800000;
    sentSync.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    assert.equal(window.dog1.arm.state, "resuming");

    // Stale before Tick 1 -> awaitingSync = { pendingMode: "holding", cmdSeq: null, requireSync: false }.
    nowMs += 600;
    tickUi();
    assert.equal(window.dog1.state.awaitingSync?.pendingMode, "holding");
    assert.equal(window.dog1.state.awaitingSync?.cmdSeq, null);
    assert.equal(window.dog1.state.awaitingSync?.requireSync, false);
    const sy = window.dog1.state.awaitingSync.syncSeq;

    // Lagging Active(ack:null, sync_ack:null) MUST NOT clear awaitingSync!
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
    assert.notEqual(window.dog1.state.awaitingSync, null,
      "NEON-R45-3: lagging Active(ack:null) bypassed pendingMode='holding' awaitingSync");
    assert.equal(el("arm").disabled, true);

    // Causal sync_ack resolves cleanly.
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: null, sync_ack: sy, driver_epoch: 1 });
    assert.equal(window.dog1.state.awaitingSync, null);
    assert.equal(el("arm").disabled, false);
  }

  // (6) seqNum (>0), epochNum (>=0), bridgeIdStr (length>0), clearFault===0 in backgroundDisarmBlocked,
  //     epoch-less priorLinkPowerRisk strictness, Block 5 leftArmed null-reading Holding->Idle reset, and
  //     lastConfirmedMode preservation while awaitingSync (kills M001-M003, M006, M056, M083, M103).
  {
    // (6a) seqNum rejects ack:0 / sync_ack:0 and bridgeIdStr rejects empty string "" on demoted viewer.
    resetPageState();
    nowMs = 11810000;
    el("connect").click();
    const ws = latestControlWS();
    ws.readyState = FakeWS.OPEN;
    ws.dispatchEvent(new Event("open"));
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 1, bridge_id: "b1", demoted: false, source: "sim" }),
    }));
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1, bridge_id: "b1" });
    el("arm").click();
    tickCommands(3);
    ws.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, bridge_id: "b1", demoted: true, source: "sim" }),
    }));
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    nowMs += 20;
    // ack:0 / sync_ack:0 at epoch 2 must NOT count as valid causal ack!
    sendTelemetry(ws, "idle", { joints: allZero, ack: 0, sync_ack: 0, driver_epoch: 2, bridge_id: "b1" });
    assert.equal(window.dog1.state.demotedUnconfirmed, true, "seqNum accepted 0 as causal ack");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    nowMs += 20;
    // Empty bridge_id:"" at same epoch 1 must NOT trigger bridgeRestarted!
    sendTelemetry(ws, "idle", { joints: allZero, ack: 1, sync_ack: null, driver_epoch: 1, bridge_id: "" });
    assert.equal(window.dog1.state.demotedUnconfirmed, true, "bridgeIdStr accepted empty string as bridge restart");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);

    // (6b) epochNum rejects negative driver_epoch (-1) while accepting 0.
    resetPageState();
    nowMs = 11820000;
    el("connect").click();
    const wsNeg = latestControlWS();
    wsNeg.readyState = FakeWS.OPEN;
    wsNeg.dispatchEvent(new Event("open"));
    wsNeg.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: -1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(wsNeg, "idle", { joints: allZero, ack: null, driver_epoch: -1 });
    el("arm").click();
    tickCommands(3);
    assert.equal(window.dog1.state.unconfirmedPowerEpoch, null, "epochNum accepted negative driver_epoch");

    // (6c) backgroundDisarmBlocked clearFault===0: promoted viewer seeing fresh Fault (allowDisarmSend===false)
    //      clicks Clear fault and MUST emit clear_fault:true on the next command tick!
    resetPageState();
    nowMs = 11830000;
    sentControl.length = 0;
    el("connect").click();
    const wsCf = latestControlWS();
    wsCf.readyState = FakeWS.OPEN;
    wsCf.dispatchEvent(new Event("open"));
    wsCf.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 1, demoted: false, source: "sim" }),
    }));
    sendTelemetry(wsCf, "fault", { joints: allZero, ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.allowDisarmSend, false);
    wsCf.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 2, demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.allowDisarmSend, false);
    assert.equal(el("clear-fault").disabled, false);
    el("clear-fault").click();
    assert.ok(window.dog1.state.clearFault > 0);
    nowMs += 50;
    tickCommands(1);
    assert.equal(sentControl.at(-1)?.clear_fault, true,
      "backgroundDisarmBlocked suppressed clear_fault when allowDisarmSend===false");

    // (6d) priorLinkPowerRisk strict epoch guard (M056): epoch-less reconnect as viewer with prior unconfirmedArm
    //      MUST NOT clear demotedUnconfirmed on epoch-less Idle(ack:1) without bridge restart!
    resetPageState();
    nowMs = 11840000;
    const wsEp1 = connectAsDriver();  // epoch-less hello
    sendTelemetry(wsEp1, "idle", { joints: allZero, ack: null });
    el("arm").click();
    tickCommands(3);
    el("connect").click();
    const wsEp2 = latestControlWS();
    wsEp2.readyState = FakeWS.OPEN;
    wsEp2.dispatchEvent(new Event("open"));
    wsEp2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.priorLinkPowerRisk?.unconfirmedArm, true);
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    nowMs += 20;
    sendTelemetry(wsEp2, "idle", { joints: allZero, ack: 1 });
    assert.equal(window.dog1.state.demotedUnconfirmed, true,
      "epoch-less priorLinkPowerRisk viewer cleared demotedUnconfirmed on epoch-less Idle(ack:1)");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);

    // (6e) Block 5 leftArmed resetArmedJointEdits (main.js leftArmed branch, after R46 removed the Block 1
    //      resetResumeEdits path): unedited leg with non-zero Holding target receiving a lagging pre-arm
    //      Idle(ack<seq3, finite) followed by causal Idle(ack>=seq3) with null joint readings MUST reset
    //      target to 0.0 deg (prevTelMode is already "idle" while prevConfirmedMode is "holding", pinning
    //      Block 5 leftArmed resetArmedJointEdits independently of CARBON-R46-2's prevTelMode guard)!
    for (const [idx6e, withPreArmIdle] of [false, true].entries()) {
      resetPageState();
      nowMs = 11850000 + idx6e * 5000;
      const wsNull = connectAsDriver();
      const holdingJoints = [0, 0.25, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
      sendTelemetry(wsNull, "holding", { joints: holdingJoints, ack: null, driver_epoch: 1 });
      el("gait").value = "joint";
      el("gait").dispatchEvent(new Event("change"));
      assert.equal(window.dog1.state.legEdited[0], false);
      assert.ok(window.dog1.state.sentJoints[1] > 0.2);
      el("arm").click();
      nowMs += 50; tickCommands(1);
      const seq1 = lastSentSeq();
      nowMs += 50; tickCommands(1);
      nowMs += 50; tickCommands(1);  // resume edge seq 3
      const seq3 = lastSentSeq();
      if (withPreArmIdle) {
        nowMs += 20;
        sendTelemetry(wsNull, "idle", { joints: holdingJoints, ack: seq1, driver_epoch: 1 });
        assert.equal(window.dog1.state.lastConfirmedMode, "holding");
        assert.equal(window.dog1.state.telemetry.mode, "idle");
        assert.ok(window.dog1.state.sentJoints[1] > 0.2);
      }
      const nullJoints = [0, null, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
      nowMs += 20;
      sendTelemetry(wsNull, "idle", { joints: nullJoints, ack: seq3, driver_epoch: 1 });
      assert.equal(window.dog1.state.sentJoints[1], 0,
        "Block 5 leftArmed Holding->Idle with null joint reading kept stale armed target instead of resetting");
    }

    // (6f) lastConfirmedMode preservation while awaitingSync (M103): Holding -> Arm -> stale before Tick 1
    //      -> non-causal Idle(ack:null) MUST keep lastConfirmedMode === "holding"!
    resetPageState();
    nowMs = 11860000;
    const wsAw = connectAsDriver();
    sendTelemetry(wsAw, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    nowMs += 600;
    tickUi();
    assert.notEqual(window.dog1.state.awaitingSync, null);
    assert.equal(window.dog1.state.armStartSeq, null);
    nowMs += 20;
    sendTelemetry(wsAw, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
    assert.notEqual(window.dog1.state.awaitingSync, null);
    assert.equal(window.dog1.state.lastConfirmedMode, "holding",
      "non-causal Idle(ack:null) during awaitingSync overwrote lastConfirmedMode");

    // (6g) Stale replaced-link listener guards (kills M119-M121): synthetic hello/telemetry/status
    //      dispatched on an old RobotLink after connect() MUST be ignored completely.
    resetPageState();
    nowMs = 11870000;
    const wsOld = connectAsDriver();
    const oldLink = window.dog1.state.link;
    sendTelemetry(wsOld, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("connect").click();
    const wsNew = latestControlWS();
    wsNew.readyState = FakeWS.OPEN;
    wsNew.dispatchEvent(new Event("open"));
    wsNew.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 2, demoted: false, source: "sim" }),
    }));
    const newHello = window.dog1.state.hello;
    const newStatus = el("link-status").textContent;
    oldLink.dispatchEvent(new CustomEvent("hello", {
      detail: { type: "hello", driver: false, has_driver: true, driver_epoch: 1, demoted: true, source: "old" },
    }));
    assert.equal(window.dog1.state.hello, newHello, "stale link hello overwrote active link hello");
    oldLink.dispatchEvent(new CustomEvent("telemetry", {
      detail: { type: "telemetry", mode: "fault", fault: "estop", joints: allZero, ack: null, driver_epoch: 1 },
    }));
    assert.equal(window.dog1.state.telemetry, null, "stale link telemetry overwrote active link telemetry");
    oldLink.dispatchEvent(new CustomEvent("status", {
      detail: { control: false, video: false, driver: false },
    }));
    assert.equal(el("link-status").textContent, newStatus, "stale link status overwrote active link status");
  }
});

test("R46 (NEON-R45-2 / CARBON-R45-1): docs/decisions.md BFS counts and action counts match main_guards.test.mjs BFS_PINS", () => {
  const decisions = readFileSync(new URL("../../docs/decisions.md", import.meta.url), "utf8");
  const fmt = (n) => n.toLocaleString("en-US");
  const { partA: A, partC: C, partD: D } = BFS_PINS;
  const expectedSnippets = [
    `Part A ${A.actions}-action causal/reconnect/demotion ${fmt(A.states)} abstract states / ${fmt(A.transitions)} transitions`,
    `(${fmt(A.nonSelfLoop)} non-self-loop transitions) at max depth ${A.maxDepth} < 99`,
    `${fmt(A.postResetPreExistingCmdAcks)} post-reset`,
    `${fmt(A.postResetPowPreEdges)} post-reopen`,
    `${fmt(A.postResetHoldingFaultEdges)} post-serial-reopen`,
    `${fmt(A.holdingNullFaultEdges)} total driver`,
    `${fmt(A.freshArmConfirmExpiryEdges)} fresh-telemetry`,
    `Part C passive viewer ${fmt(C.states)} states / ${fmt(C.transitions)} transitions (${fmt(C.nonSelfLoop)} non-self-loop transitions)`,
    `Part D joint sliders ${fmt(D.states)} states / ${fmt(D.transitions)} transitions (${fmt(D.nonSelfLoop)} non-self-loop transitions) at max depth ${D.maxDepth} < 99`,
    `all ${fmt(A.powPreDiffStates)} reachable states where \`powPreSeq > env.cmdAckFloor\``,
    "splits 0 additional abstract states",
    "0 observable splits",
    "500,000-step",
  ];
  const normalized = decisions.replace(/\s+/g, " ");
  for (const snippet of expectedSnippets) {
    assert.ok(
      normalized.includes(snippet),
      `NEON-R45-2 / CARBON-R45-1: docs/decisions.md drifted from BFS_PINS (missing: "${snippet}")`,
    );
  }
});

test("R47 (CARBON-R46-1): post-Tick-3 causal Active(ack>=cmdSeq) settles ArmSequencer into 'on' so stale telemetry, Idle, and fresh Holding before Tick 4 behave cleanly", () => {
  const allZero = new Array(12).fill(0);

  // (1) Stale telemetry (>= 500 ms) right after post-Tick-3 Active(ack:3) MUST NOT abort the confirmed
  //     Active session, MUST continue enable:true keepalives with resume:false, MUST show honest
  //     "on, stand, ... — robot state unknown: telemetry lost", and recovering Active/Holding MUST NOT
  //     emit "Arm confirmed late" or "Arm not confirmed: robot still Holding"!
  for (const [idx, recoveryMode] of ["holding", "active"].entries()) {
    resetPageState();
    nowMs = 11900000 + idx * 10000;
    sentControl.length = 0;
    sentSync.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    nowMs += 50; tickCommands(1);
    nowMs += 50; tickCommands(1);
    nowMs += 50; tickCommands(1);  // Tick 3: resume:true, armConfirm={pendingMode:"holding", cmdSeq:3}
    const seq3 = lastSentSeq();
    assert.equal(window.dog1.arm.state, "resuming");
    assert.equal(window.dog1.arm.resumeHigh, 1);

    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: seq3, driver_epoch: 1 });
    assert.equal(window.dog1.state.armConfirm, null);
    assert.equal(window.dog1.arm.state, "on", "CARBON-R46-1: Block 1 Active confirmation left ArmSequencer in resuming");
    assert.equal(window.dog1.arm.resumeHigh, 0);
    assert.match(el("drive-readout").textContent, /^on, stand,/, "CARBON-R46-1: #drive-readout stayed 'resuming' after Active confirmation");

    // 520 ms downlink drop right after Active(ack:3), before Tick 4:
    const cmdsBeforeStall = sentControl.length;
    nowMs += 520;
    tickCommands(1);
    tickUi();
    assert.equal(window.dog1.arm.state, "on", "CARBON-R46-1: expireUnconfirmedArm falsely disarmed confirmed Active session");
    assert.equal(window.dog1.state.awaitingSync, null, "CARBON-R46-1: expireUnconfirmedArm falsely armed awaitingSync");
    assert.equal(window.dog1.state.armUnconfirmed, false);
    assert.equal(sentSync.length, 0, "CARBON-R46-1: confirmed Active session emitted unexpected sync probe");
    const postStallCmds = sentControl.slice(cmdsBeforeStall);
    assert.equal(postStallCmds.length, 1, "CARBON-R46-1: confirmed Active stopped sending enable:true keepalives");
    assert.equal(postStallCmds[0].enable, true);
    assert.equal(postStallCmds[0].resume, false);
    assert.match(el("drive-readout").textContent, /^on, stand,.*robot state unknown: telemetry lost/);
    assert.doesNotMatch(el("drive-readout").textContent, /Arm not confirmed|Arm confirmed late/);

    // Recovering telemetry MUST NOT fabricate "Arm confirmed late" or "Arm not confirmed: robot still Holding"!
    nowMs += 20;
    sendTelemetry(ws, recoveryMode, { joints: allZero, ack: seq3, driver_epoch: 1 });
    assert.equal(window.dog1.state.armUnconfirmed, false);
    assert.equal(window.dog1.state.armNotice, "");
    assert.doesNotMatch(el("drive-readout").textContent, /Arm not confirmed|Arm confirmed late/);
    if (recoveryMode === "holding") {
      assert.equal(el("arm").disabled, false);
      assert.match(el("drive-readout").textContent, /robot Holding: press Arm to resume/);
    }
  }

  // (2) Post-confirmation Active(ack:3) -> Idle(ack:null) and Active(ack:3) -> Idle(ack:3) before Tick 4
  //     MUST clear armNotice === "" (never "Arm not confirmed: robot still Idle"), while genuine
  //     unconfirmed Holding->Idle rejections (Tick 1 Idle(ack:1) and Tick 3 Idle(ack:3)) still emit
  //     "Arm not confirmed: robot still Idle" (killing mutations on both hadArmConfirm and arm.state==="resuming").
  for (const [idx, idleAck] of [null, "seq3"].entries()) {
    resetPageState();
    nowMs = 11920000 + idx * 10000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    nowMs += 50; tickCommands(1);
    nowMs += 50; tickCommands(1);
    nowMs += 50; tickCommands(1);
    const seq3 = lastSentSeq();
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: seq3, driver_epoch: 1 });
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: idleAck === "seq3" ? seq3 : null, driver_epoch: 1 });
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.armNotice, "",
      `CARBON-R46-1 (ack=${idleAck}): post-confirmation Active->Idle fabricated '${window.dog1.state.armNotice}'`);
    assert.equal(el("drive-readout").textContent, "disarmed");
  }
  // Genuine Tick-1 Holding->Idle(ack:1) and Tick-3 Holding->Idle(ack:3) still emit "Arm not confirmed: robot still Idle":
  for (const [idx, ticks] of [1, 3].entries()) {
    resetPageState();
    nowMs = 11940000 + idx * 10000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    for (let t = 0; t < ticks; t += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    const ackSeq = lastSentSeq();
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: ackSeq, driver_epoch: 1 });
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.armNotice, "Arm not confirmed: robot still Idle",
      `Block 5 Holding->Idle after ${ticks} tick(s) lost 'Arm not confirmed: robot still Idle' notice`);
  }

  // (3) Active(ack:3) -> fresh Holding(ack:3) before Tick 4 MUST enable #arm, display
  //     "robot Holding: press Arm to resume", and allow an immediate fresh resume click!
  {
    resetPageState();
    nowMs = 11960000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    nowMs += 50; tickCommands(1);
    nowMs += 50; tickCommands(1);
    nowMs += 50; tickCommands(1);
    const seq3 = lastSentSeq();
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: seq3, driver_epoch: 1 });
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: seq3, driver_epoch: 1 });
    assert.equal(window.dog1.arm.state, "on");
    assert.equal(el("arm").disabled, false, "CARBON-R46-1: fresh Holding before Tick 4 left #arm disabled");
    assert.match(el("drive-readout").textContent, /^on, stand,.*robot Holding: press Arm to resume/);
    el("arm").click();
    assert.equal(window.dog1.arm.state, "resuming");
  }
});

test("R47 (CARBON-R46-2): powered prevTelMode -> Fault/Idle with null joint clears unedited targets even when awaitingSync kept lastConfirmedMode null/idle, while preserving disarmed edits and powered/idle/stand cases", () => {
  const holdingJoints = [0, 0.25, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  const nullJoints = [0, null, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];

  // (1) Reconnect after unconfirmed Arm (awaitingSync requireSync=true, lastConfirmedMode=null) ->
  //     Holding or Active with joints[1]=0.25 -> enter Joint mode (unedited) -> Fault(null) or
  //     causal Idle(sync_ack, null): MUST reset sentJoints[1]=0 and #j1="0.0"!
  for (const [idx, [poweredMode, targetMode]] of [
    ["holding", "fault"],
    ["holding", "idle"],
    ["active", "fault"],
  ].entries()) {
    resetPageState();
    nowMs = 12000000 + idx * 10000;
    const ws1 = connectAsDriver();
    sendTelemetry(ws1, "idle", { joints: new Array(12).fill(0), ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 2, demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.lastConfirmedMode, null);
    assert.notEqual(window.dog1.state.awaitingSync, null);
    const sy = window.dog1.state.awaitingSync.syncSeq;

    nowMs += 20;
    sendTelemetry(ws2, poweredMode, { joints: holdingJoints, ack: null, driver_epoch: 2 });
    assert.equal(window.dog1.state.lastConfirmedMode, null);
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    assert.equal(window.dog1.state.legEdited[0], false);
    assert.ok(window.dog1.state.sentJoints[1] > 0.2);

    nowMs += 20;
    sendTelemetry(ws2, targetMode, {
      joints: nullJoints,
      ack: null,
      sync_ack: targetMode === "idle" ? sy : null,
      fault: targetMode === "fault" ? "driver_silent" : "none",
      driver_epoch: 2,
    });
    assert.equal(window.dog1.state.sentJoints[1], 0,
      `CARBON-R46-2 (${poweredMode}->${targetMode}): stale armed target survived into ${targetMode} with null joint`);
    assert.equal(el("j1").value, "0.0");
  }

  // (2) Intentional disarmed pre-arm and post-Disarm edit preservation (legEdited[1]===true && !armedLegEdited[1]):
  //     (2a) Idle(FL=0.25) -> edit FR=15° -> Arm -> Tick 3 -> timeout -> non-causal pre-Arm Holding(ack:null) ->
  //          Fault(FL=null, FR=null): unedited FL resets to 0 while intentional disarmed FR edit survives!
  //     (2b) Holding(FL=0.25) -> Disarm -> post-Disarm edit FR=15° -> Fault(ack:disarmSeq, FL=null, FR=null):
  //          unedited FL resets to 0 while intentional post-Disarm FR edit survives!
  {
    const bothNull = [0, null, 0, 0, null, 0, 0, 0, 0, 0, 0, 0];

    // (2a)
    resetPageState();
    nowMs = 12040000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: holdingJoints, ack: null, driver_epoch: 1 });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("j4").value = "15";
    el("j4").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], false);
    assert.ok(window.dog1.state.sentJoints[1] > 0.2);
    assert.equal(window.dog1.state.legEdited[1], true);
    assert.equal(window.dog1.state.armedLegEdited[1], false);
    el("arm").click();
    tickCommands(3);  // armStartSeq = 3, armConfirmedAck = false
    nowMs += LIMITS.arm_confirm_ms + 50;
    tickUi();  // awaitingSync = { pendingMode: "idle", cmdSeq: 3 } while lastConfirmedMode === "idle"
    assert.equal(window.dog1.state.lastConfirmedMode, "idle");

    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: holdingJoints, ack: null, sync_ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.lastConfirmedMode, "idle");
    assert.equal(window.dog1.state.armedLegEdited[1], false);
    nowMs += 20;
    sendTelemetry(ws, "fault", { joints: bothNull, ack: null, fault: "driver_silent", driver_epoch: 1 });
    assert.equal(window.dog1.state.sentJoints[1], 0, "CARBON-R46-2 (2a): unedited FL did not reset on Holding->Fault(null)");
    assert.equal(el("j1").value, "0.0");
    assert.equal(window.dog1.state.legEdited[1], true, "CARBON-R46-2 (2a): Holding->Fault(null) wiped intentional disarmed FR edit");
    assert.ok(window.dog1.state.sentJoints[4] > 0.2);
    assert.equal(el("j4").value, "15");

    // (2b)
    resetPageState();
    nowMs = 12045000;
    const wsD = connectAsDriver();
    sendTelemetry(wsD, "holding", { joints: holdingJoints, ack: null, driver_epoch: 1 });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("disarm").click();
    const dSeq = window.dog1.state.localDisarmSeq;
    assert.equal(window.dog1.state.legEdited[0], false);
    assert.ok(window.dog1.state.sentJoints[1] > 0.2);
    el("j4").value = "15";
    el("j4").dispatchEvent(new Event("input"));
    nowMs += 20;
    sendTelemetry(wsD, "fault", { joints: bothNull, ack: dSeq, fault: "driver_silent", driver_epoch: 1 });
    assert.equal(window.dog1.state.sentJoints[1], 0, "CARBON-R46-2 (2b): unedited FL did not reset on Disarm Holding->Fault(null)");
    assert.equal(el("j1").value, "0.0");
    assert.equal(window.dog1.state.legEdited[1], true, "CARBON-R46-2 (2b): Disarm Holding->Fault(null) wiped post-Disarm FR edit");
    assert.ok(window.dog1.state.sentJoints[4] > 0.2);
    assert.equal(el("j4").value, "15");
  }

  // (3) Boundary guards: powered Holding->Active(null), already-disarmed Idle->Fault(null), and
  //     stand-gait Holding->Fault([0.2, null, 0]) must not falsely zero or overwrite unrelated targets.
  {
    // (3a) Holding(0.25) -> Active(null) stays powered -> must NOT zero sentJoints[1]!
    resetPageState();
    nowMs = 12050000;
    const wsA = connectAsDriver();
    sendTelemetry(wsA, "holding", { joints: holdingJoints, ack: null, driver_epoch: 1 });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    nowMs += 20;
    sendTelemetry(wsA, "active", { joints: nullJoints, ack: null, driver_epoch: 1 });
    assert.ok(window.dog1.state.sentJoints[1] > 0.2, "Holding->Active(null) falsely zeroed powered leg target");

    // (3b) Idle(0.25) -> Fault(null) was already disarmed -> unedited Idle reading stays untouched.
    resetPageState();
    nowMs = 12060000;
    const wsI = connectAsDriver();
    sendTelemetry(wsI, "idle", { joints: holdingJoints, ack: null, driver_epoch: 1 });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    nowMs += 20;
    sendTelemetry(wsI, "fault", { joints: nullJoints, ack: null, fault: "driver_silent", driver_epoch: 1 });
    assert.ok(window.dog1.state.sentJoints[1] > 0.2, "Idle->Fault(null) falsely zeroed already-disarmed leg target");

    // (3c) Stand gait Holding([0.2, 0.25, 0]) -> Fault([0.2, null, 0]) must not mutate joint sliders or sentJoints!
    resetPageState();
    nowMs = 12070000;
    const wsS = connectAsDriver();
    sendTelemetry(wsS, "holding", { joints: [0.2, 0.25, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.gait, "stand");
    nowMs += 20;
    sendTelemetry(wsS, "fault", { joints: [0.2, null, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], ack: null, fault: "driver_silent", driver_epoch: 1 });
    assert.equal(window.dog1.state.sentJoints[0], 0, "stand-gait Holding->Fault mutated sentJoints[0]");
    assert.equal(el("j0").value, "0.0", "stand-gait Holding->Fault mutated #j0 slider");
  }
});

test("R47 (NEON-R46-3 / OPUS-R46-4): direct behavioral pins for !backgroundDisarmBlocked() readout gate, awaitingSync stale-notice update, and Block 5 !wasLocalDisarmPending D32 edit preservation", () => {
  const allZero = new Array(12).fill(0);

  // (1) NEON-R46-3 (#1, main.js:1422): !backgroundDisarmBlocked() suppresses stale readoutCommand on
  //     Idle -> Tick 1 -> Holding(ack:null), rendering "holding" (not "holding, stand, vx ...").
  {
    resetPageState();
    nowMs = 12100000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    nowMs += 50;
    tickCommands(1);  // populates state.readoutCommand while allowDisarmSend === true
    assert.notEqual(window.dog1.state.readoutCommand, null);
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.allowDisarmSend, false);
    assert.equal(el("drive-readout").textContent, "holding",
      "NEON-R46-3: renderDriveReadout leaked suppressed readoutCommand while backgroundDisarmBlocked()===true");
  }

  // (2) NEON-R46-3 (#2, main.js:258): awaitingSync stale-telemetry transition updates armNotice and
  //     #drive-readout from "waiting for robot state" to "Arm not confirmed: telemetry lost".
  {
    resetPageState();
    nowMs = 12110000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    nowMs += 50;
    tickCommands(1);  // Tick 1 of arming prelude (enable:false)
    nowMs += 600;
    tickUi();  // pauses into awaitingSync with "Arm not confirmed: telemetry lost"
    assert.notEqual(window.dog1.state.awaitingSync, null);
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.armNotice, "Arm not confirmed: waiting for robot state");
    assert.equal(el("drive-readout").textContent, "disarmed — Arm not confirmed: waiting for robot state");

    nowMs += 600;
    tickUi();
    assert.equal(window.dog1.state.armNotice, "Arm not confirmed: telemetry lost",
      "NEON-R46-3: expireUnconfirmedArm failed to update awaitingSync armNotice when telemetry went stale");
    assert.equal(el("drive-readout").textContent, "disarmed — Arm not confirmed: telemetry lost");
  }

  // (3) OPUS-R46-4 (main.js:803): Block 5 else-if !wasLocalDisarmPending preserves post-Disarm D32
  //     joint-slider edits across lagging Idle(ack < localDisarmSeq) while localDisarmPending stays true.
  {
    resetPageState();
    nowMs = 12120000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("gait").value = "joint";
    el("gait").dispatchEvent(new Event("change"));
    el("arm").click();
    tickCommands(3);
    const armSeq = lastSentSeq();
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: armSeq, driver_epoch: 1 });
    assert.equal(window.dog1.state.lastConfirmedMode, "active");

    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, true);
    const disarmSeq = window.dog1.state.localDisarmSeq;
    assert.ok(disarmSeq > armSeq);

    el("j1").value = "15";
    el("j1").dispatchEvent(new Event("input"));
    assert.equal(window.dog1.state.legEdited[0], true);
    assert.equal(window.dog1.state.armedLegEdited[0], false);
    assert.ok(window.dog1.state.sentJoints[1] > 0.2);

    // Lagging Idle with ack < localDisarmSeq leaves localDisarmPending === true (leftArmed === false -> Block 5 else-if).
    nowMs += 20;
    sendTelemetry(ws, "idle", { joints: allZero, ack: armSeq, driver_epoch: 1 });
    assert.equal(window.dog1.state.localDisarmPending, true);
    assert.equal(window.dog1.state.legEdited[0], true,
      "OPUS-R46-4: Block 5 else-if wiped post-Disarm D32 slider edit during localDisarmPending");
    assert.equal(el("j1").value, "15");
    assert.ok(window.dog1.state.sentJoints[1] > 0.2);
  }
});

test("R48 (CARBON-R47-1 / OPUS-R47-2): causal Active(ack>=armStartSeq) during resuming Ticks 1-2 settles ArmSequencer into 'on', and arm.confirm() never fires on causal Holding or pre-Tick-1 Active", () => {
  const allZero = new Array(12).fill(0);

  function enterResumingOnActive(entryKind, baseNow) {
    resetPageState();
    nowMs = baseNow;
    sentControl.length = 0;
    sentSync.length = 0;
    const ws = connectAsDriver();
    if (entryKind === "arm_active") {
      // Non-disarming reconnect to Active -> operator clicks Arm -> arm.arm("active") enters "resuming".
      sendTelemetry(ws, "active", { joints: allZero, ack: null, driver_epoch: 1 });
      assert.equal(window.dog1.arm.state, "off");
      el("arm").click();
      assert.equal(window.dog1.arm.state, "resuming");
    } else {
      // Unstarted arming prelude from Idle receives Active -> Block 4 calls arm.adoptHolding() -> "resuming".
      sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
      el("arm").click();
      assert.equal(window.dog1.arm.state, "arming");
      nowMs += 20;
      sendTelemetry(ws, "active", { joints: allZero, ack: null, driver_epoch: 1 });
      assert.equal(window.dog1.arm.state, "resuming");
    }
    return ws;
  }

  // (1) Both arm("active") and adoptHolding()-on-Active across Ticks 1 and 2:
  //     causal Active(ack >= armStartSeq) settles arm.state === "on" (count=0, resumeHigh=0), preventing:
  //     (a) uncommanded resume:true into Holding after a 310 ms stall (D22 watchdog safety),
  //     (b) false stale-telemetry abort / awaitingSync wedge after a 520 ms downlink drop, and
  //     (c) fabricated "Arm not confirmed: robot still Idle" notices on brownout Idle(ack:null | ack:seq).
  for (const [eIdx, entryKind] of ["arm_active", "adoptHolding_active"].entries()) {
    for (const [tIdx, confirmTick] of [1, 2].entries()) {
      // (1a) 310 ms stall -> Holding: zero uncommanded resume:true, #arm enabled, Holding prompt displayed.
      {
        const ws = enterResumingOnActive(entryKind, 12200000 + eIdx * 40000 + tIdx * 10000);
        for (let t = 0; t < confirmTick; t += 1) {
          nowMs += 50;
          tickCommands(1);
        }
        const ackSeq = lastSentSeq();
        assert.equal(window.dog1.state.armConfirm, null);
        assert.equal(window.dog1.arm.state, "resuming");

        nowMs += 20;
        sendTelemetry(ws, "active", { joints: allZero, ack: ackSeq, driver_epoch: 1 });
        assert.equal(window.dog1.arm.state, "on",
          `CARBON-R47-1 (${entryKind} T${confirmTick}): causal Active(ack:${ackSeq}) left arm.state='${window.dog1.arm.state}'`);
        assert.equal(window.dog1.arm.count, 0);
        assert.equal(window.dog1.arm.resumeHigh, 0);
        assert.equal(window.dog1.state.armConfirmedAck, true);
        assert.equal(window.dog1.state.lastConfirmedMode, "active");
        assert.match(el("drive-readout").textContent, /^on, stand,/);

        // One steady-state keepalive, then 310 ms stall into Holding -> next 4 ticks MUST NOT emit resume:true!
        const beforeHoldCmds = sentControl.length;
        nowMs += 50;
        tickCommands(1);
        const holdAckSeq = lastSentSeq();
        assert.equal(sentControl.at(-1).resume, false);
        nowMs += 310;
        sendTelemetry(ws, "holding", { joints: allZero, ack: holdAckSeq, driver_epoch: 1 });
        assert.equal(window.dog1.arm.state, "on");
        assert.equal(el("arm").disabled, false, `CARBON-R47-1 (${entryKind} T${confirmTick}): #arm disabled in Holding`);
        assert.match(el("drive-readout").textContent, /robot Holding: press Arm to resume/);
        for (let k = 0; k < 4; k += 1) {
          nowMs += 50;
          tickCommands(1);
        }
        const postConfirmCmds = sentControl.slice(beforeHoldCmds);
        assert.equal(postConfirmCmds.some((c) => c.resume), false,
          `CARBON-R47-1 (${entryKind} T${confirmTick}): emitted uncommanded resume:true after Active confirmation: ${JSON.stringify(postConfirmCmds)}`);
        assert.ok(postConfirmCmds.every((c) => c.enable === true));
      }

      // (1b) 520 ms stale telemetry after Tick-1/2 Active confirmation MUST NOT abort into awaitingSync.
      {
        const ws = enterResumingOnActive(entryKind, 12202000 + eIdx * 40000 + tIdx * 10000);
        for (let t = 0; t < confirmTick; t += 1) {
          nowMs += 50;
          tickCommands(1);
        }
        const ackSeq = lastSentSeq();
        nowMs += 20;
        sendTelemetry(ws, "active", { joints: allZero, ack: ackSeq, driver_epoch: 1 });
        assert.equal(window.dog1.arm.state, "on");

        const beforeStall = sentControl.length;
        nowMs += 520;
        tickCommands(1);
        tickUi();
        assert.equal(window.dog1.arm.state, "on");
        assert.equal(window.dog1.state.awaitingSync, null);
        assert.equal(window.dog1.state.armUnconfirmed, false);
        assert.equal(sentSync.length, 0);
        assert.equal(sentControl.slice(beforeStall).length, 1);
        assert.equal(sentControl.at(-1).enable, true);
        assert.equal(sentControl.at(-1).resume, false);
        assert.match(el("drive-readout").textContent, /^on, stand,.*robot state unknown: telemetry lost/);
        assert.doesNotMatch(el("drive-readout").textContent, /Arm not confirmed|Arm confirmed late/);

        nowMs += 20;
        sendTelemetry(ws, "active", { joints: allZero, ack: ackSeq, sync_ack: null, driver_epoch: 1 });
        assert.equal(window.dog1.state.awaitingSync, null);
        assert.equal(window.dog1.state.armNotice, "");
        assert.match(el("drive-readout").textContent, /^on, stand,/);
        assert.doesNotMatch(el("drive-readout").textContent, /telemetry lost|Arm not confirmed/);
      }

      // (1c) Subsequent Teensy brownout Idle(ack:null) and Idle(ack:ackSeq) MUST clear armNotice === "".
      for (const [iIdx, idleAck] of [null, "ackSeq"].entries()) {
        const ws = enterResumingOnActive(entryKind, 12204000 + eIdx * 40000 + tIdx * 10000 + iIdx * 1000);
        for (let t = 0; t < confirmTick; t += 1) {
          nowMs += 50;
          tickCommands(1);
        }
        const ackSeq = lastSentSeq();
        nowMs += 20;
        sendTelemetry(ws, "active", { joints: allZero, ack: ackSeq, driver_epoch: 1 });
        assert.equal(window.dog1.arm.state, "on");
        nowMs += 20;
        sendTelemetry(ws, "idle", { joints: allZero, ack: idleAck === "ackSeq" ? ackSeq : null, driver_epoch: 1 });
        assert.equal(window.dog1.arm.state, "off");
        assert.equal(window.dog1.state.armNotice, "",
          `CARBON-R47-1 (${entryKind} T${confirmTick} idleAck=${idleAck}): fabricated '${window.dog1.state.armNotice}'`);
        assert.equal(el("drive-readout").textContent, "disarmed");
      }
    }
  }

  // (2) Boundary guards (kills mutating state.armStartSeq !== null, ack !== null, ack >= armStartSeq, mode === "active"):
  //     (2a) Pre-Tick-1 lagging Active(ack: prevSeq) while arm.state === "resuming" and armStartSeq === null MUST keep "resuming".
  //     (2b) Post-Tick-1 lagging Active(ack: prevSeq < armStartSeq) and Active(ack: null) MUST keep "resuming".
  //     (2c) Post-Tick-1 causal Holding(ack: armStartSeq) MUST keep "resuming" so Tick 3 emits resume:true.
  {
    resetPageState();
    nowMs = 12300000;
    sentControl.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    const prevSeq = lastSentSeq();
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: prevSeq, driver_epoch: 1 });
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: prevSeq, driver_epoch: 1 });
    el("arm").click();
    assert.equal(window.dog1.arm.state, "resuming");
    assert.equal(window.dog1.state.armStartSeq, null);

    // (2a) Pre-Tick-1 Active(ack: prevSeq) with armStartSeq === null MUST NOT settle to "on".
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: prevSeq, driver_epoch: 1 });
    assert.equal(window.dog1.arm.state, "resuming",
      "CARBON-R47-1: pre-Tick-1 Active(ack:prevSeq) settled resuming while armStartSeq===null");

    // (2b) Tick 1 sets armStartSeq = prevSeq + 1; lagging Active(ack: prevSeq) and Active(ack: null) stay "resuming".
    nowMs += 50;
    tickCommands(1);
    const startSeq = window.dog1.state.armStartSeq;
    assert.ok(startSeq > prevSeq);
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: prevSeq, driver_epoch: 1 });
    assert.equal(window.dog1.arm.state, "resuming",
      "CARBON-R47-1: pre-command Active(ack < armStartSeq) settled resuming prematurely");
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.arm.state, "resuming",
      "CARBON-R47-1: unacked Active(ack:null) settled resuming prematurely");

    // (2c) Causal Holding(ack: startSeq) keeps "resuming" so Tick 3 still emits resume:true.
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: startSeq, driver_epoch: 1 });
    assert.equal(window.dog1.arm.state, "resuming",
      "CARBON-R47-1: causal Holding(ack:armStartSeq) settled resuming prematurely");
    nowMs += 50;
    tickCommands(1);  // Tick 2
    nowMs += 50;
    tickCommands(1);  // Tick 3: resume:true
    assert.equal(sentControl.at(-1).resume, true);
  }

  // (3) OPUS-R47-2 explicit contract test: arm.confirm() MUST ONLY fire on causal Active, NEVER on
  //     causal Holding (even if armConfirm.pendingMode === "idle" coexists with arm.state === "resuming").
  {
    resetPageState();
    nowMs = 12320000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    const seq3 = lastSentSeq();
    assert.equal(window.dog1.state.armConfirm?.pendingMode, "idle");
    assert.equal(window.dog1.state.armStartSeq, seq3);

    // Force arm.state === "resuming" alongside pendingMode === "idle" and deliver causal Holding(ack: seq3).
    window.dog1.arm.arm("holding");
    assert.equal(window.dog1.arm.state, "resuming");
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: seq3, driver_epoch: 1 });
    assert.equal(window.dog1.state.armConfirm, null);
    assert.equal(window.dog1.arm.state, "resuming",
      "OPUS-R47-2: causal Holding under pendingMode==='idle' must not call arm.confirm()");

    // Causal Active(ack >= armStartSeq) DOES settle arm.state to "on".
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: seq3, driver_epoch: 1 });
    assert.equal(window.dog1.arm.state, "on");
  }
});

test("R48 (NEON-R47-1 / NEON-R47-2 / CARBON-R47-3): stale-telemetry readout guard when arm.state==='off' on powered robot, viewer priorLinkPowerRisk.label readout, and renderDriveReadout boundary pins", () => {
  const allZero = new Array(12).fill(0);

  // (1) NEON-R47-1: non-disarming driver reconnect to Holding/Active (arm.state === "off", armNotice === "")
  //     followed by >= 500 ms telemetry loss MUST display "<mode> — robot state unknown: telemetry lost".
  for (const [idx, mode] of ["holding", "active"].entries()) {
    resetPageState();
    nowMs = 12400000 + idx * 10000;
    const ws = connectAsDriver();
    sendTelemetry(ws, mode, { joints: allZero, ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.armNotice, "");
    assert.equal(el("drive-readout").textContent, mode);

    nowMs += 600;
    tickUi();
    assert.equal(el("arm").disabled, true);
    assert.equal(
      el("drive-readout").textContent,
      `${mode} — robot state unknown: telemetry lost`,
      `NEON-R47-1 (${mode}): stale powered driver readout with arm.state==='off' dropped telemetry-lost warning`,
    );

    // Fresh telemetry returning restores clean mode readout.
    nowMs += 20;
    sendTelemetry(ws, mode, { joints: allZero, ack: null, driver_epoch: 1 });
    assert.equal(el("drive-readout").textContent, mode);
  }

  // (1b) NEON-R47-1 + NEON-R30-3: live Active clears prior "Arm not confirmed: robot still Holding" while
  //      arm.state === "off", then >= 500 ms telemetry loss surfaces "active — robot state unknown: telemetry lost".
  {
    resetPageState();
    nowMs = 12420000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    for (let i = 0; i < 4; i += 1) {
      nowMs += 50;
      tickCommands(1);
    }
    const resumeSeq = window.dog1.state.armConfirm.cmdSeq;
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: resumeSeq, driver_epoch: 1 });
    assert.equal(window.dog1.state.armNotice, "Arm not confirmed: robot still Holding");
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: resumeSeq, driver_epoch: 1 });
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.armNotice, "");

    nowMs += 600;
    tickUi();
    assert.equal(el("drive-readout").textContent, "active — robot state unknown: telemetry lost");
  }

  // (1c) Stale disarmed Idle (arm.state === "off", armNotice === "", !powered) stays plain "disarmed" (kills dropping `powered`).
  {
    resetPageState();
    nowMs = 12430000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    nowMs += 600;
    tickUi();
    assert.equal(el("drive-readout").textContent, "disarmed");
  }

  // (2) CARBON-R47-3: viewer reconnecting from Active/Holding before first telemetry MUST preserve
  //     priorLinkPowerRisk.label in #drive-readout, and stale viewer telemetry MUST surface "viewer only: telemetry lost".
  for (const [idx, [mode, label]] of [["active", "Active"], ["holding", "Holding"]].entries()) {
    resetPageState();
    nowMs = 12440000 + idx * 10000;
    const ws1 = connectAsDriver();
    sendTelemetry(ws1, mode, { joints: allZero, ack: null, driver_epoch: 1 });

    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.telemetry, null);
    assert.equal(window.dog1.state.priorLinkPowerRisk?.label, label);
    assert.equal(
      el("drive-readout").textContent,
      `disarmed — viewer only: waiting for robot state (last robot state ${label})`,
      `CARBON-R47-3 (${mode}): viewer reconnect dropped priorLinkPowerRisk.label`,
    );

    // Live powered telemetry on viewer, then >= 500 ms telemetry loss surfaces viewer stale warning.
    nowMs += 20;
    sendTelemetry(ws2, mode, { joints: allZero, ack: 1, driver_epoch: 2 });
    assert.equal(el("drive-readout").textContent, `${mode} — viewer only: robot ${label}`);
    nowMs += 600;
    tickUi();
    assert.equal(el("drive-readout").textContent, `${mode} — viewer only: telemetry lost (last robot state ${label})`);
  }

  // (3) NEON-R47-2: renderDriveReadout boundary pins:
  //     (3a) arm.state === "on" && mode === "holding" && !state.armConfirm: pre-ack Holding while armConfirm !== null
  //          MUST NOT show "robot Holding: press Arm to resume" (while #arm is disabled); causal Holding clears
  //          armConfirm and shows the Holding resume prompt.
  //     (3b) Stale "Arm confirmed late (link stall): ... press Arm to resume or Disarm" overrides to
  //          "robot state unknown: telemetry lost" when telemetry goes stale (>= 500 ms).
  {
    resetPageState();
    nowMs = 12460000;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);  // arm.state === "on", armConfirm = { pendingMode: "idle", cmdSeq: 3 }
    const seq3 = lastSentSeq();
    assert.equal(window.dog1.arm.state, "on");
    assert.notEqual(window.dog1.state.armConfirm, null);

    // Pre-ack Holding(ack: null) while armConfirm !== null -> #arm is disabled, MUST NOT prompt "press Arm"!
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    assert.equal(el("arm").disabled, true);
    assert.doesNotMatch(el("drive-readout").textContent, /robot Holding: press Arm to resume/);

    // Causal Holding(ack: seq3) clears armConfirm -> #arm unlocks and prompt appears.
    nowMs += 20;
    sendTelemetry(ws, "holding", { joints: allZero, ack: seq3, driver_epoch: 1 });
    assert.equal(window.dog1.state.armConfirm, null);
    assert.equal(el("arm").disabled, false);
    assert.match(el("drive-readout").textContent, /^on, stand,.* — robot Holding: press Arm to resume$/);

    // (3b) Late-confirmed Active ("Arm confirmed late ... press Arm to resume or Disarm") going stale >= 500 ms:
    resetPageState();
    nowMs = 12470000;
    const ws2 = connectAsDriver();
    sendTelemetry(ws2, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    const seqA = lastSentSeq();
    nowMs += LIMITS.arm_confirm_ms + 50;
    tickUi();  // pauses into awaitingSync
    nowMs += 20;
    sendTelemetry(ws2, "active", { joints: allZero, ack: seqA, driver_epoch: 1 });
    assert.match(el("drive-readout").textContent, /Arm confirmed late \(link stall\): commands paused; press Arm to resume or Disarm/);
    nowMs += 600;
    tickUi();
    assert.equal(el("drive-readout").textContent, "active — robot state unknown: telemetry lost");

    // (3c) NEON-R47-2: disconnected Disarm must not latch localDisarmPending (kills dropping state.link?.connected).
    ws2.readyState = 3;
    ws2.dispatchEvent(new Event("close"));
    el("disarm").click();
    assert.equal(window.dog1.state.localDisarmPending, false);
    assert.equal(window.dog1.state.localDisarmSeq, null);
  }
});

test("R48 (OPUS-R47-1): standalone composite tick3 expiry wire-order and fresh-telemetry armConfirm deadline regressions", () => {
  const allZero = new Array(12).fill(0);

  // (1) Standalone arm -> tick1 -> tick3 -> tick3 -> tick3: pause sync strictly follows last enable:true on FIFO wire.
  {
    resetPageState();
    nowMs = 12500000;
    sentControl.length = 0;
    sentSync.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    nowMs += 50; tickCommands(1); tickUi();
    for (let k = 0; k < 2; k += 1) {
      for (let i = 0; i < 3; i += 1) { nowMs += 50; tickCommands(1); }
      tickUi();
    }
    assert.equal(window.dog1.state.armConfirm?.cmdSeq, 3);
    const cmdBefore = sentControl.length;
    const syncBefore = sentSync.length;
    for (let i = 0; i < 3; i += 1) { nowMs += 50; tickCommands(1); }
    tickUi();
    const newCmds = sentControl.slice(cmdBefore);
    const newSyncs = sentSync.slice(syncBefore);
    const lastEn = newCmds.filter((c) => c.enable).at(-1);
    const pauseSy = newSyncs.find((sy) => sy.seq === window.dog1.state.powerSyncSeq);
    assert.ok(lastEn && pauseSy && pauseSy.__ord > lastEn.__ord,
      "OPUS-R47-1: composite tick3 pause sync did not follow last enable:true on the wire");
    assert.equal(window.dog1.state.awaitingSync?.cmdSeq, 3);
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.armNotice, "Arm not confirmed: telemetry lost");
  }

  // (2) Standalone fresh-telemetry Holding-resume arm_confirm_ms deadline expiry (P6 witness):
  {
    resetPageState();
    nowMs = 12520000;
    sentControl.length = 0;
    sentSync.length = 0;
    const ws = connectAsDriver();
    sendTelemetry(ws, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    for (let i = 0; i < 3; i += 1) { nowMs += 50; tickCommands(1); }
    tickUi();
    const seq3 = window.dog1.state.armConfirm?.cmdSeq;
    assert.equal(seq3, 3);
    // Keep telemetry fresh via pre-ack frames until armConfirm age reaches 490 ms (still armed),
    // then deliver one more fresh frame (+20 ms -> 510 ms >= 500 ms) to hit the fresh-telemetry deadline.
    nowMs += 20; sendTelemetry(ws, "idle", { joints: allZero, ack: 2, driver_epoch: 1 });
    nowMs += 20; sendTelemetry(ws, "idle", { joints: allZero, ack: 2, driver_epoch: 1 });
    for (let k = 0; k < 3; k += 1) {
      for (let i = 0; i < 3; i += 1) { nowMs += 50; tickCommands(1); }
      tickUi();
    }
    assert.equal(window.dog1.arm.state, "on");
    assert.equal(window.dog1.state.armConfirm?.cmdSeq, 3);
    assert.equal(nowMs - window.dog1.state.armConfirm.sinceAt, 490);
    assert.ok(nowMs - window.dog1.state.telemetryAt < 500);
    nowMs += 20;
    sendTelemetry(ws, "active", { joints: allZero, ack: 2, driver_epoch: 1 });
    assert.equal(window.dog1.arm.state, "off");
    assert.equal(window.dog1.state.armConfirm, null);
    assert.equal(window.dog1.state.awaitingSync?.pendingMode, "holding");
    assert.equal(window.dog1.state.awaitingSync?.cmdSeq, 3);
    assert.equal(window.dog1.state.armNotice, "Arm not confirmed: waiting for robot state");
  }
});

test("R49 (NEON-R48-2): renderDriveReadout guards on disconnected priorLinkPowerRisk with telemetry and viewer reconnect with null prior label", () => {
  const allZero = new Array(12).fill(0);

  // (1) Disconnected priorLinkPowerRisk guard (`state.priorLinkPowerRisk && !state.telemetry`):
  //     (1a) Holding -> Arm -> Tick 3 -> Connect(driver:true) -> non-causal Idle(ack:null) -> WS close:
  //          telemetry is non-null Idle while priorLinkPowerRisk is still latched, so unexpected disconnect
  //          MUST surface "link lost: Arm was not confirmed (robot may be powered)", NOT "reconnecting:".
  //          Kills mutating `state.priorLinkPowerRisk && !state.telemetry` -> `state.priorLinkPowerRisk`.
  {
    resetPageState();
    nowMs = 12600000;
    sentControl.length = 0;
    sentSync.length = 0;
    const ws1 = connectAsDriver();
    sendTelemetry(ws1, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    assert.ok(window.dog1.state.unconfirmedPowerSeq > 0);

    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 2, demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.telemetry, null);
    assert.equal(window.dog1.state.priorLinkPowerRisk?.label, "Holding");
    assert.equal(window.dog1.state.priorLinkPowerRisk?.unconfirmedArm, true);

    // Non-causal Idle(ack:null, sync_ack:null) populates state.telemetry without clearing priorLinkPowerRisk.
    nowMs += 20;
    sendTelemetry(ws2, "idle", { joints: allZero, ack: null, sync_ack: null, driver_epoch: 2 });
    assert.equal(window.dog1.state.telemetry?.mode, "idle");
    assert.notEqual(window.dog1.state.priorLinkPowerRisk, null);

    // Unexpected disconnect after receiving Idle telemetry MUST show "link lost:", not "reconnecting:".
    ws2.readyState = 3;
    ws2.dispatchEvent(new Event("close"));
    assert.equal(window.dog1.state.armNotice, "");
    assert.equal(
      el("drive-readout").textContent,
      "disarmed — link lost: Arm was not confirmed (robot may be powered)",
      "NEON-R48-2 (1a): disconnected post-telemetry priorLinkPowerRisk showed reconnecting instead of link lost",
    );
  }

  //     (1b) Same trace closing BEFORE first telemetry on ws2 (`telemetry === null`, `priorLinkPowerRisk !== null`):
  //          MUST preserve "reconnecting: last robot state Holding (may still be powered)".
  //          Kills mutating `state.priorLinkPowerRisk && !state.telemetry` -> `false`.
  {
    resetPageState();
    nowMs = 12610000;
    sentControl.length = 0;
    sentSync.length = 0;
    const ws1 = connectAsDriver();
    sendTelemetry(ws1, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);

    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: true, has_driver: true, driver_epoch: 2, demoted: false, source: "sim" }),
    }));
    ws2.readyState = 3;
    ws2.dispatchEvent(new Event("close"));
    assert.equal(window.dog1.state.telemetry, null);
    assert.notEqual(window.dog1.state.priorLinkPowerRisk, null);
    assert.equal(
      el("drive-readout").textContent,
      "disarmed — reconnecting: last robot state Holding (may still be powered)",
      "NEON-R48-2 (1b): disconnected pre-telemetry reconnect dropped reconnecting notice",
    );
  }

  // (2) Viewer reconnect with `priorLinkPowerRisk.label === null` guard (`ownUnconfirmed`):
  //     (2a) Idle -> Arm -> Tick 3 -> Connect(driver:false) before first telemetry:
  //          telemetry === null, priorLinkPowerRisk.label === null, demotedUnconfirmed === true.
  //          MUST render "disarmed — viewer only: prior Arm unconfirmed (waiting for robot state)".
  //          Kills mutating `: ownUnconfirmed` -> `: false`.
  {
    resetPageState();
    nowMs = 12620000;
    sentControl.length = 0;
    sentSync.length = 0;
    const ws1 = connectAsDriver();
    sendTelemetry(ws1, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    el("arm").click();
    tickCommands(3);
    assert.equal(window.dog1.state.telemetry?.mode, "idle");
    assert.ok(window.dog1.state.unconfirmedPowerSeq > 0);

    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.telemetry, null);
    assert.equal(window.dog1.state.priorLinkPowerRisk?.label, null);
    assert.equal(window.dog1.state.priorLinkPowerRisk?.unconfirmedArm, true);
    assert.equal(window.dog1.state.demotedUnconfirmed, true);
    assert.equal(
      el("drive-readout").textContent,
      "disarmed — viewer only: prior Arm unconfirmed (waiting for robot state)",
      "NEON-R48-2 (2a): viewer reconnect with label===null dropped prior Arm unconfirmed warning",
    );
  }

  //     (2b) Holding(ack:null) -> Disarm -> lagging Idle(ack:null) -> Connect(driver:false)
  //          before first telemetry: telemetry === null, priorLinkPowerRisk.label === null, ownUnconfirmed === false.
  //          MUST render "disarmed — viewer only: waiting for robot state" without fabricating prior Arm unconfirmed.
  //          Kills mutating `: ownUnconfirmed` -> `: true`.
  {
    resetPageState();
    nowMs = 12630000;
    sentControl.length = 0;
    sentSync.length = 0;
    const ws1 = connectAsDriver();
    sendTelemetry(ws1, "holding", { joints: allZero, ack: null, driver_epoch: 1 });
    el("disarm").click();
    nowMs += 20;
    sendTelemetry(ws1, "idle", { joints: allZero, ack: null, driver_epoch: 1 });
    assert.equal(window.dog1.state.telemetry?.mode, "idle");
    assert.equal(window.dog1.state.unconfirmedPowerRisk, true);
    assert.equal(window.dog1.state.unconfirmedPowerSeq, null);

    el("connect").click();
    const ws2 = latestControlWS();
    ws2.readyState = FakeWS.OPEN;
    ws2.dispatchEvent(new Event("open"));
    ws2.dispatchEvent(new MessageEvent("message", {
      data: JSON.stringify({ type: "hello", driver: false, has_driver: true, driver_epoch: 2, demoted: false, source: "sim" }),
    }));
    assert.equal(window.dog1.state.telemetry, null);
    assert.equal(window.dog1.state.priorLinkPowerRisk?.label, null);
    assert.equal(window.dog1.state.priorLinkPowerRisk?.unconfirmedArm, false);
    assert.equal(window.dog1.state.demotedUnconfirmed, false);
    assert.equal(
      el("drive-readout").textContent,
      "disarmed — viewer only: waiting for robot state",
      "NEON-R48-2 (2b): viewer reconnect without unresolved own arm fabricated prior Arm unconfirmed",
    );
  }
});

test("R50 (OPUS-R49-1a): Clear fault pulse is zeroed on the first non-Fault frame (main.js:658, NEON-R6-2)", () => {
  resetPageState();
  nowMs = 12700000;
  const ws = connectAsDriver();
  sendTelemetry(ws, "fault");
  tickUi();
  sentControl.length = 0;
  el("clear-fault").click();
  assert.equal(window.dog1.state.clearFault, 5);
  tickCommands(1);
  assert.equal(sentControl.length, 1);
  assert.equal(sentControl[0].clear_fault, true, "first Clear fault command must carry clear_fault");
  assert.equal(window.dog1.state.clearFault, 4);
  sendTelemetry(ws, "idle", { ack: lastSentSeq() });
  assert.equal(window.dog1.state.clearFault, 0, "OPUS-R49-1a: non-Fault telemetry did not zero state.clearFault");
  sentControl.length = 0;
  tickCommands(4);
  assert.deepEqual(
    sentControl.map((c) => c.clear_fault),
    [false, false, false, false],
    `OPUS-R49-1a: clear_fault:true kept streaming after causal Idle: ${JSON.stringify(sentControl.map((c) => c.clear_fault))}`,
  );
});

test("R50 (OPUS-R49-1b): Clear fault pulse is bounded to CLEAR_FAULT_CYCLES (5) commands while Fault persists (main.js:304)", () => {
  resetPageState();
  nowMs = 12710000;
  const ws = connectAsDriver();
  sendTelemetry(ws, "fault");
  tickUi();
  sentControl.length = 0;
  el("clear-fault").click();
  for (let i = 0; i < 8; i += 1) {
    tickCommands(1);
    sendTelemetry(ws, "fault", { ack: lastSentSeq() });
  }
  assert.equal(sentControl.length, 8);
  assert.equal(window.dog1.state.clearFault, 0);
  assert.deepEqual(
    sentControl.map((c) => c.clear_fault),
    [true, true, true, true, true, false, false, false],
    `OPUS-R49-1b: Clear fault pulse not bounded to 5 commands: ${JSON.stringify(sentControl.map((c) => c.clear_fault))}`,
  );
  // A fresh operator click after expiry starts a new 5-command pulse cleanly.
  sentControl.length = 0;
  el("clear-fault").click();
  assert.equal(window.dog1.state.clearFault, 5);
  tickCommands(6);
  assert.deepEqual(
    sentControl.map((c) => c.clear_fault),
    [true, true, true, true, true, false],
    "OPUS-R49-1b: second Clear fault click did not emit exact 5-command pulse",
  );
});

test("R50 (OPUS-R49-1c): Clear fault pulse never rides on the Arm prelude or enable:true edge after causal Idle", () => {
  resetPageState();
  nowMs = 12720000;
  const ws = connectAsDriver();
  sendTelemetry(ws, "fault");
  tickUi();
  el("clear-fault").click();
  tickCommands(1);
  sendTelemetry(ws, "idle", { ack: lastSentSeq() });
  assert.equal(window.dog1.state.clearFault, 0);
  assert.equal(el("arm").disabled, false, "Arm must be available on causal Idle after Clear fault");
  sentControl.length = 0;
  el("arm").click();
  tickCommands(3);
  assert.deepEqual(sentControl.map((c) => c.enable), [false, false, true]);
  assert.deepEqual(
    sentControl.map((c) => c.clear_fault),
    [false, false, false],
    `OPUS-R49-1c: clear_fault rode on the Arm prelude (enable ${JSON.stringify(sentControl.map((c) => c.enable))}): ${JSON.stringify(sentControl.map((c) => c.clear_fault))}`,
  );
});

test("R54 (OPUS-R53-1): confirmed Active session zeroes drive velocity and holds safe standing on stale downlink (>= 500 ms) without aborting or dropping limp", () => {
  const allZero = new Array(12).fill(0);
  resetPageState();
  nowMs = 12800000;
  sentControl.length = 0;
  sentSync.length = 0;

  const ws = connectAsDriver();
  sendTelemetry(ws, "idle", { joints: allZero });
  el("arm").click();
  tickCommands(3);
  sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq() });
  el("gait").value = "trot";
  el("gait").dispatchEvent(new Event("change"));
  for (let i = 0; i < 4; i += 1) {
    nowMs += 50;
    tickCommands(1);
    sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq() });
  }
  assert.equal(window.dog1.arm.state, "on");
  assert.equal(window.dog1.state.lastCommand?.enable, true);
  assert.equal(window.dog1.state.armConfirm, null);
  assert.equal(window.dog1.state.awaitingSync, null);

  // Hold W + D + Q while fresh -> non-zero trot drive flows normally.
  dispatchKey("w", "KeyW");
  dispatchKey("d", "KeyD");
  dispatchKey("q", "KeyQ");
  nowMs += 50;
  tickCommands(1);
  tickUi();
  const freshCmd = sentControl[sentControl.length - 1];
  assert.equal(freshCmd.enable, true);
  assert.equal(freshCmd.gait, "trot");
  assert.ok(freshCmd.vx > 0 && freshCmd.vy !== 0 && freshCmd.wz > 0, `expected active drive: ${JSON.stringify(freshCmd)}`);
  assert.match(el("drive-readout").textContent, /^on, trot, vx [1-9]\d* mm\/s/);

  // Downlink stops for 500 ms -> even BEFORE the next command tick, tickUi() must zero the displayed velocity & gait!
  nowMs += 500;
  tickUi();
  assert.equal(
    el("drive-readout").textContent,
    "on, stand, vx 0 mm/s, vy 0 mm/s, wz 0.00 rad/s — robot state unknown: telemetry lost",
    `OPUS-R53-1: stale Active readout leaked velocity before next command tick: '${el("drive-readout").textContent}'`,
  );

  // Stream 60 command ticks (3 s) while telemetry stays dark with W+D+Q still held:
  // EVERY command must hold safe standing (enable:true, resume:false, gait:"stand", vx=vy=wz=0)
  // with ZERO enable:false limp drops and ZERO sync probes.
  sentControl.length = 0;
  sentSync.length = 0;
  for (let i = 0; i < 60; i += 1) {
    nowMs += 50;
    tickCommands(1);
  }
  tickUi();
  assert.equal(window.dog1.arm.state, "on");
  assert.equal(window.dog1.state.awaitingSync, null);
  assert.equal(sentSync.length, 0);
  assert.equal(sentControl.length, 60);
  for (const [idx, c] of sentControl.entries()) {
    assert.equal(c.enable, true, `tick ${idx} emitted spurious enable:false`);
    assert.equal(c.resume, false, `tick ${idx} emitted unexpected resume:true`);
    assert.equal(c.gait, "stand", `tick ${idx} streamed trot into stale link`);
    assert.equal(c.vx, 0, `tick ${idx} streamed non-zero vx=${c.vx} into stale link`);
    assert.equal(c.vy, 0, `tick ${idx} streamed non-zero vy=${c.vy} into stale link`);
    assert.equal(c.wz, 0, `tick ${idx} streamed non-zero wz=${c.wz} into stale link`);
  }
  assert.equal(
    el("drive-readout").textContent,
    "on, stand, vx 0 mm/s, vy 0 mm/s, wz 0.00 rad/s — robot state unknown: telemetry lost",
  );

  // Fresh telemetry returns -> trot & held velocity resume cleanly.
  sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq() });
  sentControl.length = 0;
  nowMs += 50;
  tickCommands(1);
  tickUi();
  assert.equal(sentControl[0].gait, "trot");
  assert.ok(sentControl[0].vx > 0 && sentControl[0].wz > 0);
  assert.doesNotMatch(el("drive-readout").textContent, /telemetry lost/);

  // Joint mode on stale Active keeps gait:"joint" and sentJoints (never jumps back to stand) while zeroing drive.
  el("gait").value = "joint";
  el("gait").dispatchEvent(new Event("change"));
  el("j1").value = "10";
  el("j1").dispatchEvent(new Event("input"));
  const savedJ1 = window.dog1.state.sentJoints[1];
  nowMs += 600;
  sentControl.length = 0;
  tickCommands(2);
  tickUi();
  assert.ok(sentControl.every((c) => c.enable === true && c.gait === "joint" && c.vx === 0 && c.vy === 0 && c.wz === 0));
  assert.ok(Math.abs(sentControl[0].joints[1] - savedJ1) < 1e-6);
  assert.match(el("drive-readout").textContent, /^on, joint, vx 0 mm\/s, vy 0 mm\/s, wz 0\.00 rad\/s — robot state unknown: telemetry lost$/);

  // Also check stale Active hides "(gamepad)" suffix even if pad was active before stall.
  sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq() });
  el("gait").value = "trot";
  el("gait").dispatchEvent(new Event("change"));
  window.dog1.state.pad = { vx: 300, vy: 0, wz: 0, active: true };
  nowMs += 600;
  tickUi();
  assert.doesNotMatch(el("drive-readout").textContent, /\(gamepad\)/);
  window.dog1.state.pad = { vx: 0, vy: 0, wz: 0, active: false };
});

test("R54 (OPUS-R53-2 / I-8 A10 / I-15 / I-10): unknown battery rendering, telemetry panel clear on connect, frozen video STALE, and loopback-only window.dog1", () => {
  const allZero = new Array(12).fill(0);
  resetPageState();
  nowMs = 12850000;
  const ws = connectAsDriver();

  const rowValue = (label) => {
    const dl = el("telemetry").children[0];
    assert.ok(dl, "expected telemetry <dl>");
    for (let i = 0; i + 1 < dl.children.length; i += 2) {
      if (dl.children[i].textContent === label) return dl.children[i + 1].textContent;
    }
    return null;
  };

  // (1) OPUS-R53-2: Battery MUST report "unknown (no voltage reading)" before first Vbus reply (never "ok").
  sendTelemetry(ws, "idle", { joints: allZero, battery_low: false, battery_known: false });
  tickUi();
  assert.equal(rowValue("Battery"), "unknown (no voltage reading)");

  // Omitted battery_known also fails closed to unknown (never "ok").
  sendTelemetry(ws, "idle", { joints: allZero, battery_low: false, battery_known: undefined });
  tickUi();
  assert.equal(rowValue("Battery"), "unknown (no voltage reading)");

  // Confirmed nominal Vbus renders "ok".
  sendTelemetry(ws, "idle", { joints: allZero, battery_low: false, battery_known: true });
  tickUi();
  assert.equal(rowValue("Battery"), "ok");

  // Low/stale Vbus renders "LOW: stop and change the pack".
  sendTelemetry(ws, "idle", { joints: allZero, battery_low: true, battery_known: true });
  tickUi();
  assert.equal(rowValue("Battery"), "LOW: stop and change the pack");

  // (2) I-8 (A10): connect() immediately clears #telemetry DOM so prior-link readings never linger.
  assert.ok(el("telemetry").children.length > 0, "expected populated telemetry before reconnect");
  el("connect").click();
  assert.equal(el("telemetry").children.length, 0, "I-8 (A10): connect() left stale #telemetry rows on screen");

  // (3) I-15: Frozen video (frames > 0, fps === 0) marks #video-status STALE with .warn-text; connect() resets it.
  window.dog1.state.frames = 12;
  window.dog1.state.frameSize = [1280, 720];
  runIntervals(1000);  // first tick: 12 fps (live)
  assert.equal(el("video-status").textContent, "1280x720, 12 fps, 12 frames");
  assert.equal(el("video-status").className, "muted");
  runIntervals(1000);  // second tick with 0 new frames -> frozen!
  assert.equal(el("video-status").textContent, "1280x720, 0 fps, 12 frames — STALE (video frozen)");
  assert.equal(el("video-status").className, "warn-text");
  el("connect").click();
  assert.equal(el("video-status").textContent, "no video");
  assert.equal(el("video-status").className, "muted");

  // (4) I-10: window.dog1 is exposed ONLY on loopback host targeting loopback (omitted for remote robot / LAN host).
  for (const [href, hostname, expectedExposed] of [
    ["http://127.0.0.1:8080/?robot=ws://127.0.0.1:8765", "127.0.0.1", true],
    ["http://127.0.0.1:8080/?robot=ws://dog1.local:8765&token=abc", "127.0.0.1", false],
    ["http://192.168.1.5:8080/?robot=ws://192.168.1.5:8765", "192.168.1.5", false],
  ]) {
    const out = execFileSync(process.execPath, [
      "--input-type=module",
      "-e",
      `
        import { readFileSync } from "node:fs";
        const L = JSON.parse(readFileSync("./app/src/limits.json", "utf8"));
        const m = new Map();
        class N extends EventTarget {
          constructor(t="DIV", id="") { super(); this.tagName=t.toUpperCase(); this._id=""; this.value=""; this.textContent=""; this.className=""; this.disabled=false; this.children=[]; this.width=1280; this.height=720; if (id) this.id=id; }
          get id() { return this._id; }
          set id(v) { this._id=String(v); if (this._id) m.set(this._id, this); }
          append(...xs) { this.children.push(...xs); }
          replaceChildren(...xs) { this.children = xs; }
          setAttribute() {}
          getContext() { return { clearRect() {}, drawImage() {} }; }
        }
        for (const [id, tag] of [["robot-url","input"],["connect","button"],["link-status","span"],["video","canvas"],["video-status","div"],["arm","button"],["disarm","button"],["clear-fault","button"],["gait","select"],["speed","input"],["speed-value","span"],["drive-readout","div"],["telemetry","div"],["joints","div"]]) new N(tag, id);
        globalThis.window = new EventTarget();
        globalThis.document = Object.assign(new EventTarget(), { hidden:false, hasFocus:()=>true, body:new N("BODY"), documentElement:new N("HTML"), activeElement:null, getElementById:(id)=>m.get(id)??null, createElement:(t)=>new N(t) });
        globalThis.location = { href: ${JSON.stringify(href)}, hostname: ${JSON.stringify(hostname)} };
        globalThis.history = { replaceState() {} };
        Object.defineProperty(globalThis, "navigator", { configurable: true, writable: true, value: { getGamepads: () => [] } });
        globalThis.fetch = async () => ({ json: async () => L });
        globalThis.WebSocket = class extends EventTarget { static OPEN=1; constructor() { super(); this.readyState=0; } close() {} send() {} };
        globalThis.Node = N;
        globalThis.requestAnimationFrame = () => 1;
        globalThis.setInterval = () => 1;
        globalThis.clearInterval = () => {};
        await import("./app/src/main.js");
        console.log(Boolean(globalThis.window.dog1));
      `,
    ], { cwd: new URL("../..", import.meta.url), encoding: "utf8" }).trim();
    assert.equal(out, String(expectedExposed), `I-10 window.dog1 exposure mismatch for ${href}`);
  }
});

test("R55 (NEON-R54-3): stale-downlink confirmed Active joint mode disables leg fieldsets, blocks slider and direct setJoint mutations, resumes on fresh telemetry, and preserves disarmed editing", () => {
  const allZero = new Array(12).fill(0);
  const legIds = ["leg-FL", "leg-FR", "leg-BL", "leg-BR"];
  resetPageState();
  nowMs = 12900000;
  sentControl.length = 0;

  // Enter confirmed Active + joint mode.
  const ws = connectAsDriver();
  sendTelemetry(ws, "idle", { joints: allZero });
  el("arm").click();
  tickCommands(3);
  sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq() });
  el("gait").value = "joint";
  el("gait").dispatchEvent(new Event("change"));
  for (const id of legIds) assert.equal(el(id).disabled, false, `${id} should be enabled in fresh Active joint mode`);

  // Normal edit while fresh updates sentJoints and streams in currentCommand().
  el("j1").value = "12";
  el("j1").dispatchEvent(new Event("input"));
  const savedJ1 = window.dog1.state.sentJoints[1];
  const savedJoint1 = window.dog1.state.joints[1];
  assert.ok(Math.abs(savedJ1 - (12 * Math.PI) / 180) < 0.002, `expected ~12 deg in rad, got ${savedJ1}`);
  assert.equal(el("j1-value").textContent, "12.0°");
  tickCommands(1);
  assert.equal(sentControl[sentControl.length - 1].gait, "joint");
  assert.ok(Math.abs(sentControl[sentControl.length - 1].joints[1] - savedJ1) < 1e-6);

  // (1) Racing slider event right as downlink turns stale (>= 500 ms), BEFORE everyTenth() runs:
  //     setJoint() itself must refuse mutation, disable all leg fieldsets, and keep slider UI + sentJoints frozen.
  nowMs += 500;
  el("j1").value = "25";
  el("j1").dispatchEvent(new Event("input"));
  assert.equal(window.dog1.state.sentJoints[1], savedJ1, "NEON-R54-3: racing slider input mutated sentJoints while stale");
  assert.equal(window.dog1.state.joints[1], savedJoint1, "NEON-R54-3: racing slider input mutated state.joints while stale");
  assert.equal(el("j1").value, "12.0", "NEON-R54-3: racing slider DOM value was not restored to frozen pose");
  assert.equal(el("j1-value").textContent, "12.0°", "NEON-R54-3: racing slider readout was not restored to frozen pose");
  for (const id of legIds) assert.equal(el(id).disabled, true, `NEON-R54-3: ${id} not disabled after stale slider guard`);

  // Direct setJoint() on an unedited leg (FR) must also be blocked without flipping legEdited/armedLegEdited.
  window.dog1.setJoint(4, 0.4);
  assert.equal(window.dog1.state.sentJoints[4], 0);
  assert.equal(window.dog1.state.joints[4], 0);
  assert.equal(window.dog1.state.legEdited[1], false);
  assert.equal(window.dog1.state.armedLegEdited[1], false);
  assert.equal(el("j4").value, "0.0");
  assert.equal(el("j4-value").textContent, "0.0°");

  // (2) Fresh telemetry returns -> fieldsets immediately re-enable; then stall AGAIN and verify
  //     everyTenth() (tickUi) disables #leg-FL..#leg-BR on its own without any slider event!
  sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq() });
  for (const id of legIds) assert.equal(el(id).disabled, false, `NEON-R54-3: ${id} did not re-enable on fresh telemetry`);

  nowMs += 500;
  tickUi();
  for (const id of legIds) {
    assert.equal(el(id).disabled, true, `NEON-R54-3: everyTenth() failed to disable ${id} on stale Active downlink`);
  }

  // Even while fieldsets are disabled, programmatic slider events AND direct setJoint() calls cannot mutate sentJoints.
  el("j1").value = "30";
  el("j1").dispatchEvent(new Event("input"));
  window.dog1.setJoint(1, 0.5);
  assert.equal(window.dog1.state.sentJoints[1], savedJ1, "NEON-R54-3: stale Active mutation overwrote sentJoints");
  assert.equal(el("j1").value, "12.0");
  assert.equal(el("j1-value").textContent, "12.0°");

  sentControl.length = 0;
  tickCommands(3);
  for (const c of sentControl) {
    assert.equal(c.enable, true);
    assert.equal(c.gait, "joint");
    assert.equal(c.vx, 0);
    assert.equal(c.vy, 0);
    assert.equal(c.wz, 0);
    assert.ok(Math.abs(c.joints[1] - savedJ1) < 1e-6, `NEON-R54-3: command streamed drifted joint[1]=${c.joints[1]} vs ${savedJ1}`);
  }
  assert.equal(
    el("drive-readout").textContent,
    "on, joint, vx 0 mm/s, vy 0 mm/s, wz 0.00 rad/s — robot state unknown: telemetry lost",
  );

  // (3) Fresh telemetry resumption re-enables sliders and restores live joint updates.
  sendTelemetry(ws, "active", { joints: allZero, ack: lastSentSeq() });
  for (const id of legIds) assert.equal(el(id).disabled, false, `NEON-R54-3: ${id} stayed disabled after telemetry resumed`);
  el("j1").value = "20";
  el("j1").dispatchEvent(new Event("input"));
  const updatedJ1 = window.dog1.state.sentJoints[1];
  assert.ok(Math.abs(updatedJ1 - (20 * Math.PI) / 180) < 0.002, `expected ~20 deg after resume, got ${updatedJ1}`);
  assert.equal(el("j1-value").textContent, "20.0°");
  sentControl.length = 0;
  tickCommands(1);
  assert.ok(Math.abs(sentControl[0].joints[1] - updatedJ1) < 1e-6);

  // (4) Escape disarm during stale Active joint mode disarms cleanly and re-enables sliders for disarmed editing.
  nowMs += 500;
  tickUi();
  for (const id of legIds) assert.equal(el(id).disabled, true);
  dispatchKey("Escape", "Escape", el("j1"));
  assert.equal(window.dog1.arm.state, "off");
  for (const id of legIds) assert.equal(el(id).disabled, false, "Escape disarm from stale Active must re-enable disarmed joint sliders");

  // (5) Disarmed joint-mode slider editing remains unaffected on both fresh and stale telemetry.
  resetPageState();
  nowMs = 12950000;
  const ws2 = connectAsDriver();
  sendTelemetry(ws2, "idle", { joints: allZero });
  el("gait").value = "joint";
  el("gait").dispatchEvent(new Event("change"));
  for (const id of legIds) assert.equal(el(id).disabled, false);
  el("j1").value = "15";
  el("j1").dispatchEvent(new Event("input"));
  assert.ok(Math.abs(window.dog1.state.sentJoints[1] - (15 * Math.PI) / 180) < 0.002);

  nowMs += 600;
  tickUi();
  for (const id of legIds) assert.equal(el(id).disabled, false, `disarmed stale telemetry wrongly disabled ${id}`);
  el("j1").value = "18";
  el("j1").dispatchEvent(new Event("input"));
  assert.ok(Math.abs(window.dog1.state.sentJoints[1] - (18 * Math.PI) / 180) < 0.002);
  assert.equal(el("j1-value").textContent, "18.0°");
});

test("R55 (NEON-R54-4): serve.mjs strictly validates TCP port 1..65535 on loopback Host headers (unit + raw TCP)", async () => {
  const rejectedHosts = [
    "localhost:0",
    "127.0.0.1:0",
    "localhost:00",
    "127.0.0.1:00",
    "localhost:08080",
    "127.0.0.1:08080",
    "localhost:65536",
    "127.0.0.1:65536",
    "localhost:99999",
    "127.0.0.1:99999",
    "[::1]:0",
    "[::1]:00",
    "[::1]:08080",
    "[::1]:65536",
    "[::1]:99999",
  ];
  const unitOnlyRejected = [
    "",
    "   ",
    "localhost:",
    "127.0.0.1:",
    "[::1]:",
    "localhost:655350",
    "localhost:-1",
    "[::1].evil.com",
    "evil.com:8080",
    null,
    undefined,
  ];
  const acceptedHosts = [
    "localhost",
    "127.0.0.1",
    "[::1]",
    "localhost:1",
    "127.0.0.1:1",
    "localhost:80",
    "127.0.0.1:80",
    "localhost:8080",
    "127.0.0.1:8080",
    "localhost:65535",
    "127.0.0.1:65535",
    "[::1]:1",
    "[::1]:80",
    "[::1]:8080",
    "[::1]:65535",
  ];

  for (const h of [...rejectedHosts, ...unitOnlyRejected]) {
    assert.equal(isAllowedLoopbackHostHeader(h), false, `NEON-R54-4: expected reject for Host=${JSON.stringify(h)}`);
  }
  for (const h of acceptedHosts) {
    assert.equal(isAllowedLoopbackHostHeader(h), true, `NEON-R54-4: expected accept for Host=${JSON.stringify(h)}`);
  }

  const server = await startServer(0, "127.0.0.1");
  try {
    const { port } = server.address();
    const rawTcpStatus = (hostHeader) => new Promise((resolve, reject) => {
      const sock = createConnection({ host: "127.0.0.1", port }, () => {
        sock.write(`GET / HTTP/1.1\r\nHost: ${hostHeader}\r\nConnection: close\r\n\r\n`);
      });
      const chunks = [];
      sock.setTimeout(2000, () => sock.destroy(new Error(`TCP timeout for Host=${hostHeader}`)));
      sock.on("data", (d) => chunks.push(d));
      sock.on("error", reject);
      sock.on("end", () => {
        const text = Buffer.concat(chunks).toString("latin1");
        const m = /^HTTP\/1\.1 (\d{3})\b/.exec(text);
        if (!m) reject(new Error(`malformed HTTP response for Host=${hostHeader}: ${JSON.stringify(text.slice(0, 80))}`));
        else resolve(Number(m[1]));
      });
    });

    for (const h of rejectedHosts) {
      const status = await rawTcpStatus(h);
      assert.equal(status, 403, `NEON-R54-4 raw TCP: Host=${h} must return 403, got ${status}`);
    }
    for (const h of acceptedHosts) {
      const status = await rawTcpStatus(h);
      assert.equal(status, 200, `NEON-R54-4 raw TCP: Host=${h} must return 200, got ${status}`);
    }
  } finally {
    server.closeAllConnections?.();
    await new Promise((ok) => server.close(ok));
  }
});
