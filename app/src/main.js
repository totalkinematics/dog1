// dog1 control app (decisions D32): connection, arming, gait picker, keyboard
// and gamepad driving, per-joint sliders, live camera and telemetry.
import {
  ArmSequencer, DEG_PER_RAD, JOINTS, LEGS, MODIFIER_KEYS, applyDriveKeyDown, applyDriveKeyUp,
  armPoseBand, buildCommand, clampLegPoseToAllowed, driveFromGamepad, driveFromKeys,
  gamepadActive, isModifierEvent, jointPoseAllowed, legEnd, quantizeAllowedLegPose,
} from "./protocol.js";
import { RobotLink } from "./robot.js";

const $ = (id) => document.getElementById(id);
const CLEAR_FAULT_CYCLES = 5;
const TELEMETRY_STALE_MS = 500;
const SYNC_RETRY_MS = 250;  // retry interval for side-effect-free causal sync probes while paused (OPUS-R26-1)
const ARMABLE_MODES = new Set(["idle", "holding", "active"]);
const DISARMED_MODES = new Set(["idle", "fault"]);
const NO_DRIVE = { vx: 0, vy: 0, wz: 0, active: false };

const arm = new ArmSequencer();
let connectGen = 0;
let framesAtLastTick = 0;
let gaitPointer = false;
const state = {
  limits: null,
  link: null,
  hello: null,
  telemetry: null,
  telemetryCount: 0,
  telemetryAt: 0,  // performance.now() of the last telemetry
  frames: 0,
  frameErrors: 0,
  frameSize: [0, 0],
  fps: 0,
  gait: "stand",
  speedFrac: 0.6,
  keys: new Set(),
  pad: { vx: 0, vy: 0, wz: 0, active: false },
  padKey: null,
  padPrev: [],
  windowBlurred: typeof document.hasFocus === "function" ? !document.hasFocus() : false,
  joints: new Array(12).fill(0),
  sentJoints: new Array(12).fill(0),
  blocked: [false, false, false, false],
  legEdited: [false, false, false, false],
  armedLegEdited: [false, false, false, false],  // legs edited while armed or arm/resume/sync in flight (CARBON-R36-1)
  clearFault: 0,
  cmdSeq: 0,  // monotonically increasing positive integer attached to outgoing driver commands (OPUS-R26-1)
  syncSeq: 0,  // monotonically increasing positive integer for side-effect-free causal sync probes (OPUS-R26-1)
  allowDisarmSend: false,  // stays false on connect until telemetry shows idle/fault or operator Disarms (NEON-R5-1)
  localDisarmPending: false,  // explicit disarmNow() awaiting causal post-disarm Idle confirmation (CARBON-R15-1, NEON-R27-2, OPUS-R27-1)
  localDisarmSeq: null,  // client cmdSeq of explicit enable:false disarm that must be acked before unlocking #arm
  armStartSeq: null,  // client cmdSeq of the active Arm/Resume rising edge; gates non-null pre-arm stale frames (OPUS-R27-1, CARBON-R27-1)
  armFirstSeq: null,  // first energizing cmdSeq of the current Arm/Resume attempt (resume Tick 1); anchors armConfirmedAck across Tick 3 (OPUS-R44-1)
  armConfirmedAck: false,  // true once any non-Fault telemetry with ack >= armFirstSeq has been observed for the current Arm/Resume attempt (Fault clears it via clearArmLatches) (CARBON-R43-1, OPUS-R44-1, OPUS-R45-1)
  lastConfirmedMode: null,  // last non-stale telemetry mode; preserves armed->Idle slider reset across pre-arm brownouts (OPUS-R28-1, NEON-R28-3)
  armConfirm: null,  // { pendingMode: "idle" | "holding", cmdSeq, sinceAt } causal ack-gated confirmation (OPUS-R26-1, CARBON-R26-1, NEON-R27-1)
  awaitingSync: null,  // { pendingMode, cmdSeq, syncSeq, sentAt, requireSync } causal barrier while paused; disables #arm until resolved
  armUnconfirmed: false,  // latched on unconfirmed Arm/Resume pause; blocks uncommanded enable:false (OPUS-R24-1, CARBON-R24-1, NEON-R26-1)
  unconfirmedPowerRisk: false,  // latched once enable:true leaves from driver or robot reports Active/Holding; cleared only on causal Idle/Fault (CARBON-R30-1, OPUS-R31-1)
  unconfirmedPowerSeq: null,  // latest unretired own power-intent seq (enable:true, or the promoted localDisarmSeq)
  powerArmEdgeSeq: null,  // client cmdSeq of undecided rising Idle->Active enable or Holding->Active resume edge; retired on non-Idle ack>=edge, survives disarmNow() so causal Idle(ack>=edge) retires unconfirmedPowerSeq
  powerSyncSeq: null,  // first driver syncSeq sent while unconfirmedPowerSeq!==null or priorLinkPowerRisk.unconfirmedArm; cleared on fresh enable:true, survives disarmNow() so sync_ack retires power intent
  unconfirmedPowerEpoch: null,  // server driver_epoch of this client's own energizing session (never overwritten by passive viewer telemetry; NEON-R33-1, OPUS-R33-1, OPUS-R36-1)
  unconfirmedPowerBridgeId: null,  // server bridge_id paired with unconfirmedPowerEpoch for cross-restart causality (OPUS-R37-1)
  demotedUnconfirmed: false,  // true when demoted from driver or reconnecting as viewer with own unconfirmedArm; requires post-epoch/post-restart causal ack/sync_ack (NEON-R31-3, NEON-R33-1, NEON-R36-2, OPUS-R36-1, NEON-R37-1)
  priorLinkPowerRisk: null,  // { label: "Active" | "Holding" | null, driverEpoch: number | null, bridgeId: string | null, unconfirmedArm: boolean } preserved across connect() until causal Idle/Fault telemetry (OPUS-R31-1, NEON-R33-1, CARBON-R35-1, OPUS-R37-1)
  sawDriverAck: false,  // true once current driver session observed a valid ack/sync_ack; gates isRebootIdleFromArmed (CARBON-R31-3)
  armNotice: "",
  token: "",  // the Pi's access token, from ?token= (D41)
  lastCommand: null,
  readoutCommand: null,  // displayed in #drive-readout; cleared on pause/fault/demote/disconnect so pre-pause gait/vx never resurrect (CARBON-R37-3)
  decoding: false,
  pendingFrame: null,
};
// Test hook (loopback-only; omitted when served or targeting a remote robot, D32 / I-10).
const LOOPBACK_HOSTS = new Set(["127.0.0.1", "localhost", "::1", "[::1]"]);
function isLoopbackTarget() {
  if (typeof location === "undefined" || !LOOPBACK_HOSTS.has(location.hostname)) return false;
  try {
    const robot = new URL(location.href).searchParams.get("robot");
    return !robot || LOOPBACK_HOSTS.has(new URL(robot).hostname);
  } catch {
    return false;
  }
}
if (isLoopbackTarget()) {
  window.dog1 = { state, arm, drive: currentDrive, setJoint };
}

// The gamepad is read here, when a command is built: animation frames stop in a hidden tab while commands go
// on, and the last stick position was sent on. A hidden page drives nothing (Neon review 2026-12-02, M25).
function readPad() {
  const pads = navigator.getGamepads ? Array.from(navigator.getGamepads()) : [];
  const idx = pads.findIndex((p) => p && p.connected);
  const gp = idx >= 0 ? pads[idx] : null;
  if (!gp) {
    state.pad = { ...NO_DRIVE };
    state.padKey = null;  // do not clear padPrev; reconnect latches buttons (OPUS-R21-4)
    return null;
  }
  const key = `${gp.index ?? idx}:${gp.id ?? ""}`;
  if (state.padKey !== null && state.padKey !== key) state.padKey = null;
  state.pad = { ...driveFromGamepad(gp.axes, state.limits, state.speedFrac), active: gamepadActive(gp.axes) };
  return { gp, key };
}

function pageUnfocused() {
  return Boolean(
    document.hidden ||
    state.windowBlurred ||
    (typeof document.hasFocus === "function" && !document.hasFocus()),
  );
}

function currentDrive() {
  if (pageUnfocused()) {
    state.pad = { ...NO_DRIVE };
    state.padKey = null;
    return { ...NO_DRIVE };
  }
  readPad();
  return state.pad.active ? state.pad : driveFromKeys(state.keys, state.limits, state.speedFrac);
}

function seqNum(v) {
  return Number.isSafeInteger(v) && v > 0 ? v : null;
}

function epochNum(v) {
  return Number.isSafeInteger(v) && v >= 0 ? v : null;
}

function maxEpoch(...vals) {
  let best = null;
  for (const v of vals) {
    const n = epochNum(v);
    if (n !== null && (best === null || n > best)) best = n;
  }
  return best;
}

function currentDriverEpoch() {
  return maxEpoch(state.hello?.driver_epoch, state.telemetry?.driver_epoch);
}

function bridgeIdStr(v) {
  return typeof v === "string" && v.length > 0 ? v : null;
}

function currentBridgeId() {
  return bridgeIdStr(state.telemetry?.bridge_id) ?? bridgeIdStr(state.hello?.bridge_id);
}

function driverDisarmPending() {
  return state.localDisarmPending && Boolean(state.link?.driver);
}

function backgroundDisarmBlocked() {
  // Structural safety invariant (D22, D32, NEON-R5-1, OPUS-R24-1, CARBON-R26-2): NEVER emit an
  // automatic background enable:false keepalive while waiting for first telemetry, while paused
  // after an unconfirmed Arm/Resume, or while telemetry reports Active or Holding unless the
  // operator explicitly pressed Disarm (state.localDisarmPending).
  return (
    arm.state === "off" &&
    state.clearFault === 0 &&
    !state.localDisarmPending &&
    (!state.allowDisarmSend || state.telemetry?.mode === "active" || state.telemetry?.mode === "holding")
  );
}

function sendCausalSync(seq) {
  if (!state.link?.sendSync(seq)) return false;
  if ((state.unconfirmedPowerSeq !== null || state.priorLinkPowerRisk?.unconfirmedArm) && state.powerSyncSeq === null) {
    state.powerSyncSeq = seq;
  }
  return true;
}

function maybeRetrySync(now = performance.now()) {
  if (!state.awaitingSync || !state.link?.connected || !state.link?.driver) return;
  if (now - state.awaitingSync.sentAt < SYNC_RETRY_MS) return;
  const probeSeq = ++state.syncSeq;
  if (sendCausalSync(probeSeq)) {
    state.awaitingSync.sentAt = now;
  }
}

function clearArmLatches() {
  state.armConfirm = null;
  state.awaitingSync = null;
  state.armUnconfirmed = false;
  state.armStartSeq = null;
  state.armFirstSeq = null;
  state.armConfirmedAck = false;
}

function clearPowerRisk() {
  state.unconfirmedPowerRisk = false;
  state.unconfirmedPowerSeq = null;
  state.powerArmEdgeSeq = null;
  state.powerSyncSeq = null;
  state.unconfirmedPowerEpoch = null;
  state.unconfirmedPowerBridgeId = null;
  state.demotedUnconfirmed = false;
  state.priorLinkPowerRisk = null;
}

// True strictly when this client still has unresolved own energizing intent on the wire
// (carried prior-link unconfirmedArm, an unacked driver enable:true command, or a demoted
// viewer awaiting post-epoch/post-restart causal confirmation). Shared by connect(),
// demotion hello handling, and readout notices so UI copy and causal barriers never diverge.
function hasUnconfirmedOwnArm() {
  return Boolean(
    state.priorLinkPowerRisk?.unconfirmedArm ||
    state.unconfirmedPowerSeq !== null ||
    state.demotedUnconfirmed,
  );
}

function reconnectPowerNotice() {
  if (state.priorLinkPowerRisk?.label) {
    return `reconnecting: last robot state ${state.priorLinkPowerRisk.label} (may still be powered)`;
  }
  return state.priorLinkPowerRisk?.unconfirmedArm
    ? "reconnecting: prior Arm unconfirmed (robot may be powered)"
    : "reconnecting: robot state unconfirmed (may still be powered)";
}

// Pause locally without emitting enable:false and lock #arm behind a side-effect-free causal sync
// barrier until telemetry proves the robot's post-command state (OPUS-R26-1, CARBON-R26-1, NEON-R26-1, CARBON-R35-1).
function pauseForCausalSync(pendingMode, cmdSeq, notice, now = performance.now(), { requireSync = false } = {}) {
  arm.disarm();
  state.armConfirm = null;
  state.armUnconfirmed = true;
  state.allowDisarmSend = false;
  dropDrive();
  state.readoutCommand = null;
  const syncSeq = ++state.syncSeq;
  state.awaitingSync = { pendingMode, cmdSeq, syncSeq, sentAt: now, requireSync };
  sendCausalSync(syncSeq);
  state.armNotice = notice;
  updateActionButtons();
  renderDriveReadout();
}

// Bound Arm and Holding-resume confirmation causally across slow/stalled links and telemetry
// outages (OPUS-R26-1, CARBON-R26-1, NEON-R26-1). Never declare "robot still Idle/Holding" or
// re-enable #arm without causal ack/sync_ack proof, and never emit uncommanded enable:false or
// blind drive commands into an unconfirmed or stale link.
function expireUnconfirmedArm(now = performance.now()) {
  const fresh = telemetryFresh(now);
  const idlePrelude =
    arm.state === "arming" ||
    (arm.state === "on" && !state.lastCommand?.enable);
  if (!fresh && (idlePrelude || arm.state === "resuming")) {
    const pendingMode = arm.state === "resuming" ? "holding" : "idle";
    pauseForCausalSync(pendingMode, state.unconfirmedPowerSeq, "Arm not confirmed: telemetry lost", now);
    return;
  }
  if (state.armConfirm) {
    const expired = !fresh || now - state.armConfirm.sinceAt >= state.limits.arm_confirm_ms;
    if (expired) {
      const notice = !fresh
        ? "Arm not confirmed: telemetry lost"
        : "Arm not confirmed: waiting for robot state";
      pauseForCausalSync(state.armConfirm.pendingMode, state.armConfirm.cmdSeq, notice, now);
      return;
    }
  }
  if (state.awaitingSync) {
    if (state.telemetry && !fresh) state.armNotice = "Arm not confirmed: telemetry lost";
    maybeRetrySync(now);
  }
}

function currentCommand(driver = Boolean(state.link?.driver)) {
  const now = performance.now();
  // Check driver status before stepping arm/clearFault or overwriting state.lastCommand so
  // a non-driver viewer can only emit a plain stop and never mutates local state (CARBON-R15-2).
  if (!driver && (arm.state !== "off" || state.clearFault > 0)) return null;
  expireUnconfirmedArm(now);
  if (backgroundDisarmBlocked()) return null;
  // OPUS-R53-1 / NEON-R54-3: never stream blind held velocity or blind joint edits into a stale
  // downlink while confirmed Active. Hold safe standing (vx=vy=wz=0, dropping trot to stand while
  // keeping pre-stall joint targets frozen) with enable:true keepalives so the confirmed session is
  // neither aborted nor dropped limp.
  const staleActive = staleArmed(now);
  const drive = staleActive ? { ...NO_DRIVE } : currentDrive();
  const gait = staleActive && state.gait === "trot" ? "stand" : state.gait;
  const wasEnable = Boolean(state.lastCommand?.enable);
  const wasResume = Boolean(state.lastCommand?.resume);
  const { enable, resume } = arm.step();
  const seq = driver ? ++state.cmdSeq : undefined;
  if (state.localDisarmPending && state.localDisarmSeq === null && seq !== undefined) {
    state.localDisarmSeq = seq;
  }
  if (enable && !wasEnable && state.telemetry?.mode === "idle") {
    state.armConfirm = { pendingMode: "idle", cmdSeq: seq, sinceAt: now };
    state.armStartSeq = seq;
    state.armFirstSeq = seq;
  } else if (resume && !wasResume) {
    state.armConfirm = { pendingMode: "holding", cmdSeq: seq, sinceAt: now };
    state.armStartSeq = seq;
  } else if (enable && state.armStartSeq === null) {
    // Ticks 1-2 of arm.state === "resuming" already emit enable:true before resume rises on Tick 3
    // (CARBON-R31-3): latch armStartSeq and armFirstSeq on Tick 1 so lagging pre-command Idle frames
    // cannot trigger leftArmed, wipe unconfirmedPowerRisk, or emit an uncommanded enable:false limp
    // drop, while preserving armFirstSeq and any Tick 1-2 armConfirmedAck across Tick 3 (OPUS-R44-1).
    state.armStartSeq = seq;
    state.armFirstSeq = seq;
  }
  const cmd = buildCommand(state.limits, {
    seq,
    enable,
    resume,
    clearFault: state.clearFault > 0,
    gait,
    vx: drive.vx,
    vy: drive.vy,
    wz: drive.wz,
    joints: state.sentJoints,
  });
  if (state.clearFault > 0) state.clearFault -= 1;
  if (cmd.enable) {
    state.unconfirmedPowerRisk = true;
    state.unconfirmedPowerSeq = seq;
    state.powerSyncSeq = null;
    if ((!wasEnable && state.telemetry?.mode === "idle") || (cmd.resume && !wasResume)) {
      state.powerArmEdgeSeq = seq;
    }
    state.unconfirmedPowerEpoch = maxEpoch(state.unconfirmedPowerEpoch, currentDriverEpoch());
    state.unconfirmedPowerBridgeId = currentBridgeId() ?? state.unconfirmedPowerBridgeId;
  }
  state.lastCommand = cmd;
  state.readoutCommand = cmd;
  return cmd;
}

// ---- connection -------------------------------------------------------------
function connect() {
  connectGen += 1;
  const wasDriver = Boolean(state.link?.driver);
  if (state.link) state.link.close();
  // Preserve power-risk warning, server driver_epoch, and whether an unconfirmed energizing intent
  // was in flight across reconnect clicks until causal Idle/Fault arrives (OPUS-R31-1, NEON-R33-1,
  // NEON-R34-1, CARBON-R35-1). Never conflate in-flight unconfirmed Arm/Resume with label === null.
  const prevTelMode = state.telemetry?.mode;
  const prevPoweredLabel = prevTelMode === "holding" ? "Holding" : prevTelMode === "active" ? "Active" : null;
  const liveEpoch = currentDriverEpoch();
  const liveBridgeId = currentBridgeId();
  const priorRisk = state.priorLinkPowerRisk;
  let prevPowerBridgeId;
  let prevPowerEpoch;
  if (state.unconfirmedPowerEpoch !== null || state.unconfirmedPowerBridgeId !== null) {
    prevPowerBridgeId = state.unconfirmedPowerBridgeId ?? liveBridgeId;
    prevPowerEpoch = maxEpoch(state.unconfirmedPowerEpoch, wasDriver ? liveEpoch : null);
  } else if (priorRisk !== null) {
    prevPowerBridgeId = priorRisk.bridgeId ?? liveBridgeId;
    prevPowerEpoch = priorRisk.driverEpoch ?? liveEpoch;
  } else {
    prevPowerBridgeId = liveBridgeId;
    prevPowerEpoch = liveEpoch;
  }
  const hadUnconfirmedArm = hasUnconfirmedOwnArm();
  const carryPowerRisk = prevPoweredLabel
    ? { label: prevPoweredLabel, driverEpoch: prevPowerEpoch, bridgeId: prevPowerBridgeId, unconfirmedArm: hadUnconfirmedArm }
    : state.unconfirmedPowerRisk
      ? {
        label: priorRisk?.label ?? null,
        driverEpoch: prevPowerEpoch,
        bridgeId: prevPowerBridgeId,
        unconfirmedArm: hadUnconfirmedArm,
      }
      : null;
  arm.disarm();
  state.cmdSeq = 0;
  state.syncSeq = 0;
  state.allowDisarmSend = false;
  state.localDisarmPending = false;
  state.localDisarmSeq = null;
  clearArmLatches();
  state.lastConfirmedMode = null;
  state.sawDriverAck = false;
  state.priorLinkPowerRisk = carryPowerRisk;
  state.unconfirmedPowerRisk = Boolean(carryPowerRisk);
  state.unconfirmedPowerSeq = null;
  state.powerArmEdgeSeq = null;
  state.powerSyncSeq = null;
  state.unconfirmedPowerEpoch = null;
  state.unconfirmedPowerBridgeId = null;
  state.demotedUnconfirmed = false;
  state.armNotice = "";
  // Nothing from the last link carries over: old readings, video frames, last command, held keys, pending fault clears, or joint mode.
  state.hello = null;
  state.telemetry = null;
  state.telemetryAt = 0;
  state.frames = 0;
  state.frameErrors = 0;
  state.frameSize = [0, 0];
  state.fps = 0;
  framesAtLastTick = 0;
  state.pendingFrame = null;
  state.clearFault = 0;
  state.lastCommand = null;
  state.readoutCommand = null;
  dropDrive();
  state.padKey = null;
  state.joints.fill(0);
  state.sentJoints.fill(0);
  state.blocked.fill(false);
  state.legEdited.fill(false);
  state.armedLegEdited.fill(false);
  const canvas = $("video");
  canvas?.getContext?.("2d")?.clearRect?.(0, 0, canvas.width, canvas.height);
  $("video-status").textContent = "no video";
  $("video-status").className = "muted";
  for (let i = 0; i < state.joints.length; i += 1) showJoint(i);
  for (const leg of LEGS) $(`leg-${leg}-warn`).textContent = "";
  $("telemetry").replaceChildren();  // no readings from the last link left on screen without a STALE mark
  setGait("stand");
  renderStatus({ control: false, video: false, driver: false });
  updateActionButtons();
  renderDriveReadout();
  const link = new RobotLink($("robot-url").value.trim(), currentCommand, state.limits.command_period_ms, state.token);
  link.addEventListener("hello", (e) => {
    if (state.link !== link) return;
    const wasDriver = state.hello?.driver === true;
    const isDriver = e.detail.driver === true;
    const isDemoted = e.detail.demoted === true;
    state.hello = e.detail;
    if (!isDriver) {
      if (hasUnconfirmedOwnArm()) {
        state.demotedUnconfirmed = true;
      } else {
        // Confirmed-Active/Holding demotion and non-demoted viewers hold no unresolved own energizing
        // intent: clear unconfirmedPowerEpoch/BridgeId so connect() provenance stays clean and never
        // carries stale prior-session (bridgeId, driverEpoch) onto a restarted bridge (NEON-R42-1).
        state.unconfirmedPowerEpoch = null;
        state.unconfirmedPowerBridgeId = null;
      }
      arm.disarm();  // another client took over with a stop
      clearArmLatches();
      state.unconfirmedPowerSeq = null;
      state.powerArmEdgeSeq = null;
      state.powerSyncSeq = null;
      dropDrive();
      state.sawDriverAck = false;
      // Preserve an in-flight viewer Disarm takeover latch across unsolicited bystander
      // hello(driver:false) broadcasts (driver disconnect, third-client takeover, initial hello);
      // clear only on real driver demotion or explicit server demoted rejection (CARBON-R33-2).
      if (wasDriver || isDemoted) {
        const hadViewerDisarm = !wasDriver && state.localDisarmPending;
        state.localDisarmPending = false;
        state.localDisarmSeq = null;
        state.lastCommand = null;
        state.readoutCommand = null;
        if (!wasDriver && state.telemetry && !DISARMED_MODES.has(state.telemetry.mode)) {
          resetArmedJointEdits();
        } else {
          resetInFlightArmedJointEdits();
        }
        if (hadViewerDisarm && state.telemetry !== null) {
          if (state.telemetry.mode === "fault") {
            clearPowerRisk();
          } else if (
            !state.demotedUnconfirmed &&
            state.telemetry.mode === "idle" &&
            (seqNum(state.telemetry.ack) !== null || seqNum(state.telemetry.sync_ack) !== null)
          ) {
            const helloEpoch = epochNum(e.detail.driver_epoch);
            const telEpoch = epochNum(state.telemetry.driver_epoch);
            if (helloEpoch === null || (telEpoch !== null && telEpoch >= helloEpoch)) {
              clearPowerRisk();
            }
          }
        }
      }
      if (!state.localDisarmPending) state.allowDisarmSend = false;
      state.armNotice = "";
      state.clearFault = 0;
    } else {
      const wasDemotedUnconfirmed = state.demotedUnconfirmed;
      state.demotedUnconfirmed = false;
      if (state.localDisarmPending && state.localDisarmSeq === null) {
        link.sendNow();
        if (wasDemotedUnconfirmed) {
          state.unconfirmedPowerSeq = state.localDisarmSeq;
        }
      } else if (
        state.priorLinkPowerRisk?.unconfirmedArm &&
        !state.localDisarmPending &&
        !state.awaitingSync
      ) {
        // Reconnecting as driver after an unconfirmed Arm/Resume or unacked enable:true
        // (NEON-R32-1, CARBON-R35-1, NEON-R38-1): unconditionally require sync_ack proof so lagging
        // pre-Arm Idle(ack:null) or buffered [Holding/Active(ack:null), Idle(ack:null)] frames never
        // clear awaitingSync, wipe power warnings, unlock #arm, or emit an uncommanded enable:false.
        pauseForCausalSync("idle", null, reconnectPowerNotice(), performance.now(), {
          requireSync: true,
        });
      }
    }
    if (e.detail.video === false && !state.frames) {
      $("video-status").textContent = "no video (camera unavailable)";
    }
    syncJointsFromTelemetry();
    updateActionButtons();
    renderDriveReadout();
  });
  link.addEventListener("telemetry", (e) => {
    if (state.link !== link) return;
    const prevConfirmedMode = state.lastConfirmedMode;
    const prevTelMode = state.telemetry?.mode ?? null;
    const wasLocalDisarmPending = state.localDisarmPending;
    const hadDriverAck = state.sawDriverAck;
    const now = performance.now();
    const mode = e.detail.mode;
    const ack = seqNum(e.detail.ack);
    const syncAck = seqNum(e.detail.sync_ack);
    const isDriver = Boolean(state.link?.driver);
    state.telemetry = e.detail;
    state.telemetryAt = now;
    state.telemetryCount += 1;

    // Strictly causal post-demotion / viewer-reconnect Idle confirmation (NEON-R31-3, NEON-R32-1,
    // NEON-R33-1, OPUS-R33-1, OPUS-R35-1, CARBON-R35-1, NEON-R37-1, OPUS-R37-1): Bridge stamps
    // driver_epoch on Pi UART receipt (not Teensy), so buffered pre-Arm [Holding/Active, Idle(ack:null)]
    // frames still arrive at driver_epoch > priorEpoch while Teensy is energized in Active. Never
    // clear demotedUnconfirmed on unacked Idle; require a post-epoch (or post-bridge-restart) causal
    // ack/sync_ack or Fault.
    const frameEpoch = epochNum(e.detail.driver_epoch) ?? epochNum(state.hello?.driver_epoch);
    const frameBridgeId = bridgeIdStr(e.detail.bridge_id) ?? bridgeIdStr(state.hello?.bridge_id);
    const priorEpoch = state.priorLinkPowerRisk?.driverEpoch ?? state.unconfirmedPowerEpoch;
    const priorBridgeId = state.priorLinkPowerRisk?.bridgeId ?? state.unconfirmedPowerBridgeId;
    const bridgeRestarted = Boolean(
      frameBridgeId !== null && priorBridgeId !== null && frameBridgeId !== priorBridgeId,
    );
    const viewerAckCausal =
      bridgeRestarted ||
      (state.priorLinkPowerRisk !== null
        ? (priorEpoch !== null && frameEpoch !== null && frameEpoch > priorEpoch)
        : (priorEpoch === null || frameEpoch === null || frameEpoch > priorEpoch));
    const viewerIdleSafe =
      !state.demotedUnconfirmed ||
      (viewerAckCausal && (ack !== null || syncAck !== null));
    // FIFO UART/WS guarantee: Idle(ack: null) arriving after this driver session observed a valid
    // causal ack in Active/Holding with no post-enable sync probe pending is unambiguously a
    // Teensy brownout/reset, never a lagging pre-command frame (CARBON-R29-3, CARBON-R31-3).
    const isRebootIdleFromArmed = Boolean(
      isDriver &&
      mode === "idle" &&
      ack === null &&
      syncAck === null &&
      hadDriverAck &&
      state.powerSyncSeq === null &&
      prevConfirmedMode &&
      !DISARMED_MODES.has(prevConfirmedMode),
    );
    if (isDriver && (state.unconfirmedPowerSeq !== null || state.powerSyncSeq !== null)) {
      const latestAcked =
        state.unconfirmedPowerSeq !== null && ack !== null && ack >= state.unconfirmedPowerSeq;
      const powerSyncProven =
        state.powerSyncSeq !== null && syncAck !== null && syncAck >= state.powerSyncSeq;
      const idleEdgeRejected =
        mode === "idle" &&
        state.powerArmEdgeSeq !== null &&
        ack !== null &&
        ack >= state.powerArmEdgeSeq;
      if (latestAcked || powerSyncProven || idleEdgeRejected || isRebootIdleFromArmed) {
        state.unconfirmedPowerSeq = null;
        state.powerArmEdgeSeq = null;
        state.powerSyncSeq = null;
        if (powerSyncProven) state.priorLinkPowerRisk = null;
      } else if (state.powerArmEdgeSeq !== null && ack !== null && ack >= state.powerArmEdgeSeq) {
        state.powerArmEdgeSeq = null;
      }
    }
    const driverIdleSafe = state.unconfirmedPowerSeq === null;

    if (mode === "active" || mode === "holding") {
      state.unconfirmedPowerRisk = true;
    }
    if (
      !isDriver &&
      state.demotedUnconfirmed &&
      viewerAckCausal &&
      (ack !== null || syncAck !== null)
    ) {
      // Post-epoch (or post-bridge-restart) causal ack/sync_ack in any mode proves a new driver's
      // session has drained every pre-demotion frame from this client's old epoch (D25, D32,
      // OPUS-R36-1, CARBON-R37-2, CARBON-R38-1): keep unconfirmedPowerRisk and any in-flight
      // localDisarmPending intact until Block 6 or grace-rejection hello clears them, while
      // retiring stale own-intent demotion latches.
      state.demotedUnconfirmed = false;
      state.unconfirmedPowerEpoch = null;
      state.unconfirmedPowerBridgeId = null;
      state.priorLinkPowerRisk = null;
    } else if (
      (mode === "active" || mode === "holding") &&
      !state.priorLinkPowerRisk?.unconfirmedArm
    ) {
      state.priorLinkPowerRisk = null;
    }
    if (isDriver && state.unconfirmedPowerEpoch !== null) {
      state.unconfirmedPowerEpoch = maxEpoch(state.unconfirmedPowerEpoch, frameEpoch);
    }

    // Never let pre-takeover Idle or Fault clear localDisarmPending before hello(driver:true) sends
    // the sequenced Disarm follow-up and Teensy causally acks it (NEON-R31-4, CARBON-R33-1);
    // demoted grace stops are cleared by hello(driver:false, demoted:true). disarmNow() already
    // cleared arm latches and Fault/Block 6 immediately clears power risk on this same frame.
    const disarmConfirmed =
      state.localDisarmPending &&
      DISARMED_MODES.has(mode) &&
      state.localDisarmSeq !== null &&
      ack !== null &&
      ack >= state.localDisarmSeq;
    if (disarmConfirmed) {
      state.localDisarmPending = false;
      state.localDisarmSeq = null;
    }

    const awaitingSyncProven = Boolean(
      state.awaitingSync &&
      syncAck !== null &&
      syncAck >= state.awaitingSync.syncSeq,
    );
    if (state.armFirstSeq !== null && ack !== null && ack >= state.armFirstSeq) {
      state.armConfirmedAck = true;
    }
    const isPreArmFrame =
      !isRebootIdleFromArmed &&
      !awaitingSyncProven &&
      state.armStartSeq !== null &&
      mode !== "fault" &&
      (ack !== null ? ack < state.armStartSeq : !state.armConfirmedAck);

    if ((mode === "active" || mode === "holding") && !isPreArmFrame && !state.localDisarmPending) {
      // Promote pre-arm slider edits once live armed telemetry confirms closed-loop actuation so
      // remote demotion or disconnect resets them back to telemetry (CARBON-R37-1).
      for (let l = 0; l < LEGS.length; l += 1) {
        if (state.legEdited[l]) state.armedLegEdited[l] = true;
      }
    }

    const hadArmConfirm = Boolean(state.armConfirm);
    const hadAwaitingSync = Boolean(state.awaitingSync);
    const leftArmed = Boolean(
      prevConfirmedMode &&
      !DISARMED_MODES.has(prevConfirmedMode) &&
      DISARMED_MODES.has(mode) &&
      !isPreArmFrame &&
      !state.localDisarmPending &&
      !hadAwaitingSync,
    );

    // Fault e-stops the robot: sync local arm state to disarmed (keeping clearFault intact) so
    // #drive-readout never claims "on" or keeps sending enable: true through Fault / Clear fault (NEON-5).
    // Preserve an in-flight localDisarmPending latch until causal ack >= localDisarmSeq so buffered
    // pre-takeover Fault frames never drop Disarm retries across Clear fault + Arm races (CARBON-R33-1),
    // while clearing power risk (both current-session and prior-link carried-over risk) on a causal
    // driver Fault (any epoch: Bridge takeover/disconnect _reset_acks precedes hello and the first
    // post-reset ack/sync_ack) with zero unresolved enable:true commands so demotion or Connect never
    // fabricates demotedUnconfirmed / requireSync (NEON-R41-1, OPUS-R42-2).
    if (mode === "fault") {
      arm.disarm();
      clearArmLatches();
      dropDrive();
      state.readoutCommand = null;
      state.armNotice = "";
      if (!state.localDisarmPending) {
        clearPowerRisk();
        resetInFlightArmedJointEdits();
      } else if (isDriver && state.unconfirmedPowerSeq === null && (ack !== null || syncAck !== null)) {
        clearPowerRisk();
      }
    } else {
      state.clearFault = 0;  // Clear fault applies only while Fault is active (NEON-R6-2)
    }

    // 1. Causal ack-gated resolution of in-flight Arm / Resume confirmation (OPUS-R26-1, CARBON-R26-1,
    //    OPUS-R27-1, NEON-R27-1, CARBON-R46-1, CARBON-R47-1, OPUS-R47-2).
    if (state.armConfirm) {
      const { pendingMode, cmdSeq } = state.armConfirm;
      if (ack !== null && ack >= cmdSeq) {
        const confirmed =
          pendingMode === "idle"
            ? (mode === "active" || mode === "holding")
            : mode === "active";
        if (confirmed) {
          state.armConfirm = null;
        } else if (mode === "idle" || mode === "holding") {
          arm.disarm();
          clearArmLatches();
          dropDrive();
          state.readoutCommand = null;
          state.armNotice = mode === "holding"
            ? "Arm not confirmed: robot still Holding"
            : "Arm not confirmed: robot still Idle";
          if (mode === "idle") resetInFlightArmedJointEdits();
        }
      }
    }
    if (
      mode === "active" &&
      state.armStartSeq !== null &&
      ack !== null &&
      ack >= state.armStartSeq
    ) {
      arm.confirm();
    }

    // 2. Causal barrier resolution while paused after timeout, stale prelude abort, or unconfirmed reconnect
    //    (OPUS-R26-1, NEON-R26-1, CARBON-R27-2, NEON-R32-1, NEON-R35-1, CARBON-R35-1, CARBON-R35-2).
    //    While awaitingSync is active (and mode !== "fault"), this block exclusively owns resolution;
    //    leftArmed never preempts it and non-causal frames never overwrite lastConfirmedMode.
    if (state.awaitingSync) {
      const { pendingMode, cmdSeq, requireSync } = state.awaitingSync;
      const syncProven = awaitingSyncProven;
      const cmdProven = cmdSeq !== null && ack !== null && ack >= cmdSeq;
      const causallyProven = cmdProven || syncProven;
      const confirmedArmed =
        pendingMode === "idle"
          ? (mode === "active" || mode === "holding")
          : mode === "active";
      if (confirmedArmed && ((!requireSync && pendingMode === "idle" && cmdSeq === null) || causallyProven)) {
        clearArmLatches();
        dropDrive();
        state.armUnconfirmed = true;
        state.allowDisarmSend = false;
        state.armNotice = mode === "holding"
          ? "Arm confirmed late (link stall): robot Holding; press Arm to resume or Disarm"
          : "Arm confirmed late (link stall): commands paused; press Arm to resume or Disarm";
      } else if (causallyProven && (mode === "idle" || mode === "holding")) {
        clearArmLatches();
        dropDrive();
        state.armNotice = mode === "holding"
          ? "Arm not confirmed: robot still Holding"
          : "Arm not confirmed: robot still Idle";
        if (mode === "idle") resetInFlightArmedJointEdits();
      } else {
        state.allowDisarmSend = false;
        state.armNotice = "Arm not confirmed: waiting for robot state";
      }
    }

    // 3. Only enable automatic disarmed keepalives once driver telemetry causally confirms Idle/Fault
    //    and no causal Arm/Disarm barrier or unacked enable:true is active (OPUS-R27-1, CARBON-R27-1, NEON-R27-2, CARBON-R37-2).
    if (
      isDriver &&
      DISARMED_MODES.has(mode) &&
      !state.localDisarmPending &&
      !state.armUnconfirmed &&
      (mode === "fault" || driverIdleSafe)
    ) {
      state.allowDisarmSend = true;
    }

    // 4. Armed robot modes (Active / Holding): handle prelude races and preserve paused state (CARBON-R25-2, CARBON-R26-2).
    if (mode === "active" || mode === "holding") {
      if (arm.state === "arming" && arm.count === arm.low) {
        // Route both Active and Holding through a non-disarming "resuming" edge + causal armConfirm
        // (matching arm.arm("active") in protocol.js; NEON-R28-2, CARBON-R28-2): zero enable:false
        // limp drops, emits a rising resume edge if Teensy entered Holding on the wire, and pauses
        // cleanly under expireUnconfirmedArm() if downlink dies before causal confirmation.
        arm.adoptHolding();
        state.allowDisarmSend = false;
      } else if (
        (arm.state === "arming" && arm.count < arm.low) ||
        (arm.state === "on" && !state.lastCommand?.enable)
      ) {
        arm.disarm();
        clearArmLatches();
        dropDrive();
        state.readoutCommand = null;
        state.armUnconfirmed = true;
        state.allowDisarmSend = false;
        state.armNotice = mode === "holding"
          ? "Arm confirmed late (link stall): robot Holding; press Arm to resume or Disarm"
          : "Arm confirmed late (link stall): commands paused; press Arm to resume or Disarm";
      } else if (arm.state === "off" && !state.localDisarmPending) {
        state.allowDisarmSend = false;
        if (state.armUnconfirmed && !state.awaitingSync) {
          state.armNotice = mode === "holding"
            ? "Arm confirmed late (link stall): robot Holding; press Arm to resume or Disarm"
            : "Arm confirmed late (link stall): commands paused; press Arm to resume or Disarm";
        } else if (
          state.armNotice === "Arm not confirmed: robot still Idle" ||
          (mode === "active" && state.armNotice === "Arm not confirmed: robot still Holding")
        ) {
          state.armNotice = "";
        }
      }
    }

    // 5. Leaving armed control (active|holding -> idle|fault) outside Block 1/2 causal resolution
    //    disarms local state (covering unexpected Teensy reset/brownout, MAJOR-3, and causal
    //    Holding->Idle during resuming Ticks 1-2, CARBON-R34-2) and resets armed slider edits
    //    unless disarmNow() already did so (preserving post-Disarm edits until idle arrives,
    //    CARBON-R15-1). When an unacked driver enable:true is still on the wire behind Idle
    //    (!driverIdleSafe, e.g. a demoted peer's unsequenced grace stop transitioned Teensy to
    //    Idle with enable_=false right ahead of our steady-state enable:true), pause behind a
    //    causal sync barrier instead of claiming "robot still Idle" or emitting enable:false
    //    (CARBON-R37-2). Preserve idle -> fault and fault -> idle so intentional disarmed pre-arm
    //    edits survive per D32 (OPUS-R15-6). Never clear state.blocked blindly:
    //    syncJointsFromTelemetry() derives blocked[l] via checkLeg(l) (NEON-R15-2).
    if (leftArmed) {
      if (isDriver && mode === "idle" && !driverIdleSafe) {
        const pendingSeq = state.unconfirmedPowerSeq;
        clearArmLatches();
        pauseForCausalSync("idle", pendingSeq, "Arm not confirmed: waiting for robot state", now);
        resetArmedJointEdits();
      } else {
        const armAttemptInFlight = hadArmConfirm || arm.state === "resuming";
        arm.disarm();
        clearArmLatches();
        dropDrive();
        state.readoutCommand = null;
        if (isDriver && mode === "idle") {
          state.allowDisarmSend = true;
        }
        state.armNotice = armAttemptInFlight && mode === "idle"
          ? "Arm not confirmed: robot still Idle"
          : "";
        if (!wasLocalDisarmPending) resetArmedJointEdits();
      }
    } else if (
      prevConfirmedMode &&
      !DISARMED_MODES.has(prevConfirmedMode) &&
      DISARMED_MODES.has(mode) &&
      !wasLocalDisarmPending
    ) {
      // Decouple armed joint-edit reset from isPreArmFrame (OPUS-R28-1, NEON-R28-3): a Teensy
      // brownout/reboot during an unconfirmed Holding->Active resume (armConfirm or awaitingSync)
      // emits Idle with ack:null or ack<armStartSeq, which must clear stale armed slider edits
      // without falsely disarming stale pre-Arm Active->Idle frames (where prevConfirmedMode is Idle).
      // Preserve lastConfirmedMode while isPreArmFrame or awaitingSync is active so a subsequent
      // brownout Idle(ack:null) or causal sync_ack still resolves cleanly (CARBON-R33-3, CARBON-R35-1).
      resetArmedJointEdits();
    }
    // Clear stale unedited armed joint targets when leaving a live powered telemetry mode into
    // Fault or Idle with null joint readings even if awaitingSync/isPreArmFrame kept
    // lastConfirmedMode null or "idle" (or during localDisarmPending), while preserving
    // intentional disarmed pre-arm / post-Disarm edits where legEdited[l] === true (CARBON-R46-2).
    if (
      state.gait === "joint" &&
      (prevTelMode === "active" || prevTelMode === "holding") &&
      DISARMED_MODES.has(mode)
    ) {
      for (let l = 0; l < LEGS.length; l += 1) {
        if (!state.legEdited[l]) resetJointLegToTelemetry(l);
      }
    }

    // 6. Single unified causal Idle power-risk clear (CARBON-R30-1, OPUS-R31-3, CARBON-R31-3,
    //    OPUS-R35-1, CARBON-R37-2, NEON-R43-2, OPUS-R43-1): Blocks 3, 5, and 6 share driverIdleSafe /
    //    viewerIdleSafe so allowDisarmSend, armNotice, and unconfirmedPowerRisk never diverge.
    //    Under CARBON-R43-1 / OPUS-R44-1 (armConfirmedAck latched on ack >= armFirstSeq),
    //    driverIdleSafe already guarantees no unresolved pre-arm Idle clears power risk; causal driver Idle
    //    mid-Disarm mirrors the Fault handler above by clearing power risk while keeping localDisarmPending
    //    active until ack >= localDisarmSeq.
    if (
      mode === "idle" &&
      !state.localDisarmPending &&
      !state.armUnconfirmed &&
      (isDriver ? driverIdleSafe : viewerIdleSafe)
    ) {
      clearPowerRisk();
    } else if (
      mode === "idle" &&
      state.localDisarmPending &&
      isDriver &&
      state.unconfirmedPowerSeq === null &&
      (ack !== null || syncAck !== null || isRebootIdleFromArmed)
    ) {
      clearPowerRisk();
    }
    if (mode === "idle" && arm.state === "off" && !state.armUnconfirmed) {
      state.armedLegEdited.fill(false);
    }
    if (!isPreArmFrame && !state.localDisarmPending && !state.awaitingSync) {
      state.lastConfirmedMode = mode;
    }
    if (isDriver) {
      if (ack === null && syncAck === null) state.sawDriverAck = false;
      else if (state.unconfirmedPowerSeq === null) state.sawDriverAck = true;
    }
    expireUnconfirmedArm(state.telemetryAt);
    syncJointsFromTelemetry();
    updateActionButtons(state.telemetryAt);
    renderDriveReadout();
  });
  link.addEventListener("frame", (e) => { if (state.link === link) onFrame(e.detail); });
  link.addEventListener("status", (e) => {
    if (state.link !== link) return;
    if (!e.detail.control) {
      arm.disarm();  // a dropped link never re-enables on its own
      state.allowDisarmSend = false;
      state.sawDriverAck = false;
      clearArmLatches();
      dropDrive();
      state.localDisarmPending = false;
      state.localDisarmSeq = null;
      state.armNotice = "";
      state.clearFault = 0;
      state.lastCommand = null;
      state.readoutCommand = null;
      resetInFlightArmedJointEdits();
    }
    renderStatus(e.detail);
    syncJointsFromTelemetry();
    updateActionButtons();
    renderDriveReadout();
  });
  state.link = link;
  try {
    link.connect();
  } catch {
    state.link = null;
    const pill = $("link-status");
    pill.textContent = "invalid robot URL (use ws:// or wss://)";
    pill.className = "pill warn";
  }
}

function renderStatus(s) {
  const pill = $("link-status");
  if (!s.control) {
    pill.textContent = "disconnected";
    pill.className = "pill";
  } else if (!s.driver) {
    pill.textContent = state.hello?.has_driver === false
      ? "watching: no driver connected (click Disarm or Connect to take control)"
      : "watching: another client is driving (Disarm still stops it)";
    pill.className = "pill warn";
  } else {
    const src = state.hello?.source ?? "robot";
    const hasVideo = s.video && state.hello?.video !== false;
    pill.textContent = `driving (${src})${hasVideo ? "" : ", no video"}`;
    pill.className = "pill ok";
  }
}

// ---- video ------------------------------------------------------------------
function onFrame(buf) {
  state.pendingFrame = buf;  // newest frame only: a slow decode skips frames
  if (!state.decoding) drawNext();
}

async function drawNext() {
  const buf = state.pendingFrame;
  if (!buf) return;
  const gen = connectGen;
  state.pendingFrame = null;
  state.decoding = true;
  try {
    const bmp = await createImageBitmap(new Blob([buf], { type: "image/jpeg" }));
    if (gen !== connectGen) {
      bmp.close?.();
      return;
    }
    const canvas = $("video");
    canvas.getContext("2d").drawImage(bmp, 0, 0, canvas.width, canvas.height);
    state.frameSize = [bmp.width, bmp.height];
    bmp.close?.();
    state.frames += 1;
  } catch {
    if (gen === connectGen) state.frameErrors += 1;
  } finally {
    state.decoding = false;
    if (state.pendingFrame) drawNext();
  }
}

// ---- telemetry ----------------------------------------------------------------
function row(dl, label, value, attrs = {}) {
  const dt = document.createElement("dt");
  dt.textContent = label;
  const dd = document.createElement("dd");
  if (value instanceof Node) dd.append(value);
  else dd.textContent = String(value);
  for (const [k, v] of Object.entries(attrs)) dd.setAttribute(k, v);
  dl.append(dt, dd);
}

function renderTelemetry() {
  const t = state.telemetry;
  if (!t) return;
  const deg = (r) => (Number.isFinite(r) ? (r * DEG_PER_RAD).toFixed(1) : "—");
  const dl = document.createElement("dl");
  const age = performance.now() - state.telemetryAt;
  if (age >= TELEMETRY_STALE_MS) row(dl, "Telemetry", `STALE: nothing for ${(age / 1000).toFixed(1)} s`, { "data-stale": "1" });
  row(dl, "Mode", t.mode === "holding" ? "holding (press Arm to resume)" : t.mode, { "data-mode": t.mode });
  row(dl, "Fault", t.fault === "none" ? "none" : t.fault_node ? `${t.fault}, node ${t.fault_node}` : t.fault);
  row(
    dl,
    "Battery",
    t.battery_low
      ? "LOW: stop and change the pack"
      : t.battery_known === true
        ? "ok"
        : "unknown (no voltage reading)",
  );
  row(dl, "Obstacle stop", t.obstacle_stop ? "yes: forward blocked" : "no");
  const contact = document.createElement("span");
  contact.className = "contact";
  for (const leg of LEGS) {
    const s = document.createElement("span");
    s.className = t.contact?.[leg] ? "on" : "off";
    s.textContent = leg;
    contact.append(s, " ");
  }
  row(dl, "Foot contact", contact);
  row(dl, "Roll / pitch", t.imu_ok === false ? "IMU stale" : `${deg(t.roll)}° / ${deg(t.pitch)}°`);
  row(dl, "Range", Number.isFinite(t.range_mm) && t.range_mm > 0 ? `${t.range_mm} mm` : "—");
  row(dl, "Self-test", t.self_test_ok ? "ok" : "FAILED");
  if (Array.isArray(t.joints)) {
    const table = document.createElement("table");
    table.className = "joint-readings";
    LEGS.forEach((leg, l) => {
      const tr = table.insertRow();
      tr.insertCell().textContent = leg;
      for (let j = 0; j < 3; j++) {
        const v = t.joints[3 * l + j];  // degrees, as the sliders; a short or bad message shows a dash (M25)
        tr.insertCell().textContent = Number.isFinite(v) ? (v * DEG_PER_RAD).toFixed(1) : "—";
      }
    });
    row(dl, "Joints (deg: ab/ad, A, B)", table);
  }
  $("telemetry").replaceChildren(dl);
}

// ---- joints -----------------------------------------------------------------
function buildJointSliders() {
  const L = state.limits;
  const ranges = [L.abad_range_deg, L.joint_a_range_deg, L.joint_b_range_deg];
  LEGS.forEach((leg, l) => {
    const fs = document.createElement("fieldset");
    fs.id = `leg-${leg}`;
    const legend = document.createElement("legend");
    legend.textContent = leg;
    fs.append(legend);
    JOINTS.forEach((joint, k) => {
      const i = 3 * l + k;
      const label = document.createElement("label");
      const input = Object.assign(document.createElement("input"), {
        type: "range", min: -ranges[k], max: ranges[k], step: 0.5, value: 0, id: `j${i}`,
      });
      const out = document.createElement("output");
      out.id = `j${i}-value`;
      out.textContent = "0.0°";
      input.addEventListener("input", () => setJoint(i, Number(input.value) / DEG_PER_RAD));
      label.append(joint, input, out);
      fs.append(label);
    });
    const warn = document.createElement("div");
    warn.className = "warn-text";
    warn.id = `leg-${leg}-warn`;
    fs.append(warn);
    $("joints").append(fs);
  });
  setJointsEnabled(false);
}

function setJointsEnabled(on) {
  for (const leg of LEGS) $(`leg-${leg}`).disabled = !on;
}

function staleArmed(now = performance.now()) {
  return arm.state === "on" && !telemetryFresh(now);
}

function syncJointsEnabled(now = performance.now()) {
  setJointsEnabled(state.gait === "joint" && !staleArmed(now));
}

function showJoint(i) {
  const d = state.joints[i] * DEG_PER_RAD;
  $(`j${i}`).value = d.toFixed(1);
  $(`j${i}-value`).textContent = `${d.toFixed(1)}°`;
}

function legTelemetry(l) {
  const joints = state.telemetry?.joints;
  if (!Array.isArray(joints) || joints.length < 3 * (l + 1)) return null;
  const raw = joints.slice(3 * l, 3 * l + 3);
  return raw.every(Number.isFinite) ? raw : null;
}

function legWarningText(l) {
  if (state.gait !== "joint") return "";
  const disarmed = driverDisarmPending() || DISARMED_MODES.has(state.telemetry?.mode);
  const raw = disarmed ? legTelemetry(l) : null;
  // While disarmed, a physical leg outside the D44 arming band always faults pose on Arm regardless
  // of slider edits or coupled-slider blocks (CARBON-R14-2 / OPUS-R14-1). Account for the +-0.5 mrad
  // D23 telemetry quantization band before declaring a definite fault (R16 M3).
  if (raw) {
    const band = armPoseBand(state.limits, legEnd(l), raw);
    if (band === "fault") {
      return "reading far outside the joint limits: arming will fault (pose); move the leg back by hand";
    }
    if (band === "borderline") {
      return "reading near the arming joint limit (within telemetry rounding): arming may fault (pose); move the leg back by hand";
    }
  }
  if (state.blocked[l]) return "outside the joint limits: holding the last allowed pose";
  if (!raw || jointPoseAllowed(state.limits, legEnd(l), raw)) return "";
  return state.legEdited[l]
    ? "reading outside the joint limits: arming moves it to the slider pose"
    : "reading outside the joint limits: arming moves it to the nearest allowed pose";
}

function updateLegWarning(l) {
  $(`leg-${LEGS[l]}-warn`).textContent = legWarningText(l);
}

function setJoint(i, rad) {
  // NEON-R54-3: never mutate outgoing joint targets blindly while confirmed armed on a stale
  // downlink; keep fieldsets disabled and sliders consistent with the frozen pre-stall pose.
  if (staleArmed()) {
    syncJointsEnabled();
    showJoint(i);
    return;
  }
  const l = Math.floor(i / 3);
  state.legEdited[l] = true;
  // Minimal prime-implicant armed-edit classifier (CARBON-R36-1, NEON-R37-2, CARBON-R37-1, OPUS-R37-2):
  // armConfirm !== null implies arm.state !== "off" and awaitingSync !== null implies armUnconfirmed.
  const inFlightArmed =
    Boolean(state.link?.connected) &&
    !state.localDisarmPending &&
    (
      arm.state !== "off" ||
      state.armUnconfirmed ||
      (state.telemetry !== null && !DISARMED_MODES.has(state.telemetry.mode))
    );
  state.armedLegEdited[l] = inFlightArmed;
  state.joints[i] = rad;
  $(`j${i}-value`).textContent = `${(rad * DEG_PER_RAD).toFixed(1)}°`;
  checkLeg(l);
}

// A leg outside the limits keeps sending its last allowed pose (D32, CARBON-R10-1).
function checkLeg(l) {
  const q = state.joints.slice(3 * l, 3 * l + 3);
  const ok = jointPoseAllowed(state.limits, legEnd(l), q);
  if (ok) {
    const safe = quantizeAllowedLegPose(state.limits, legEnd(l), q);
    for (let k = 0; k < 3; k++) state.sentJoints[3 * l + k] = safe[k];
  }
  state.blocked[l] = !ok;
  updateLegWarning(l);
}

function applyProjectedLegPose(l, raw) {
  const safe = clampLegPoseToAllowed(state.limits, legEnd(l), raw);
  for (let k = 0; k < 3; k += 1) {
    const i = 3 * l + k;
    state.joints[i] = safe[k];
    state.sentJoints[i] = safe[k];
    showJoint(i);
  }
  checkLeg(l);
}

function resetJointLegToTelemetry(l) {
  const joints = state.telemetry?.joints;
  const raw = legTelemetry(l);
  const fallback = [0, 1, 2].map((k) => {
    const v = Array.isArray(joints) ? joints[3 * l + k] : null;
    return Number.isFinite(v) ? v : 0;
  });
  applyProjectedLegPose(l, raw ?? fallback);
}

// Clear armed slider edits on leaving active/holding control (Disarm, remote stop, Fault).
// For legs with a missing/null reading (driver_silent / turn_lost), project any finite sibling
// readings with 0 fallback so stale armed targets never survive into Fault or across Clear fault,
// while leaving legEdited[l] = false so live telemetry takes over once all 3 readings return (CARBON-R15-1).
function resetArmedJointEdits() {
  state.legEdited.fill(false);
  state.armedLegEdited.fill(false);
  if (state.gait !== "joint") return;
  for (let l = 0; l < LEGS.length; l += 1) {
    resetJointLegToTelemetry(l);
  }
}

// Clear only slider edits made while armed or arm/resume/sync in flight (preserving disarmed
// pre-arm edits per D32, OPUS-R15-6, NEON-R32-2, CARBON-R29-3) when an arm attempt terminates
// before the first Active/Holding frame arrives (CARBON-R36-1).
function resetInFlightArmedJointEdits() {
  for (let l = 0; l < LEGS.length; l += 1) {
    if (!state.armedLegEdited[l]) continue;
    state.armedLegEdited[l] = false;
    state.legEdited[l] = false;
    if (state.gait === "joint") resetJointLegToTelemetry(l);
  }
}

function syncJointsFromTelemetry() {
  if (state.gait !== "joint") return;
  const disarmed = driverDisarmPending() || DISARMED_MODES.has(state.telemetry?.mode);
  for (let l = 0; l < LEGS.length; l += 1) {
    if (disarmed && !state.legEdited[l]) {
      const raw = legTelemetry(l);
      if (raw) applyProjectedLegPose(l, raw);
      else checkLeg(l);
    } else {
      updateLegWarning(l);
    }
  }
}

function loadJointsFromTelemetry() {
  state.legEdited.fill(false);
  state.armedLegEdited.fill(false);
  const t = state.telemetry;
  if (!t || !Array.isArray(t.joints)) return;
  for (let l = 0; l < LEGS.length; l += 1) {
    const raw = legTelemetry(l);
    if (raw) applyProjectedLegPose(l, raw);
    else checkLeg(l);
  }
}

function telemetryFresh(now = performance.now()) {
  return !!state.telemetry && now - state.telemetryAt < TELEMETRY_STALE_MS;
}

function canArm(now = performance.now()) {
  if (
    !state.link?.connected ||
    !state.link?.driver ||
    !telemetryFresh(now) ||
    state.localDisarmPending ||
    state.awaitingSync !== null
  ) {
    return false;
  }
  const mode = state.telemetry.mode;
  if (!ARMABLE_MODES.has(mode)) return false;
  // Actionable only while disarmed, or when resuming from Holding with no in-flight confirmation (OPUS-R21-2, CARBON-R26-1).
  return arm.state === "off" || (mode === "holding" && arm.state === "on" && !state.armConfirm);
}

function canClearFault(now = performance.now()) {
  return Boolean(
    state.link?.connected &&
    state.link?.driver &&
    telemetryFresh(now) &&
    !state.localDisarmPending &&
    state.telemetry.mode === "fault",
  );
}

function updateActionButtons(now = performance.now()) {
  $("arm").disabled = !canArm(now);
  $("clear-fault").disabled = !canClearFault(now);
  syncJointsEnabled(now);
}

// Joint mode starts its sliders from the readings, so it needs a full, fresh set (M25).
function freshJoints() {
  const t = state.telemetry;
  return telemetryFresh() && Array.isArray(t.joints) &&
    t.joints.length === JOINTS.length * LEGS.length && t.joints.every(Number.isFinite);
}

function setGait(g) {
  if (g === "joint" && !freshJoints()) g = state.gait === "joint" ? "stand" : state.gait;
  state.gait = g;
  $("gait").value = g;
  if (g === "joint") {
    loadJointsFromTelemetry();
  } else {
    state.legEdited.fill(false);
    state.armedLegEdited.fill(false);
    state.blocked.fill(false);
    for (const leg of LEGS) $(`leg-${leg}-warn`).textContent = "";
  }
  syncJointsEnabled();
}

// ---- input ------------------------------------------------------------------
function typingIn(target) {
  return target.tagName === "INPUT" && target.type !== "range";
}

// Every stop: disarm, drop held drive inputs and any stale fault-clear request, resync armed sliders, and send enable off now.
function disarmNow() {
  const wasArmedOrUnknown = !state.telemetry || !DISARMED_MODES.has(state.telemetry.mode);
  const wasPending = driverDisarmPending();
  const needsSliderReset = Boolean(
    wasArmedOrUnknown ||
    arm.state !== "off" ||
    state.armUnconfirmed ||
    state.unconfirmedPowerRisk,
  );
  // A non-driver viewer clicking Disarm while observing lagging Idle or Fault may be racing an
  // active driver's concurrent Clear fault + Arm (NEON-R32-2, NEON-R33-2, CARBON-R33-1): latch
  // localDisarmPending so hello(driver:true) sends a sequenced Disarm follow-up, locks #arm until
  // causal confirmation, and keeps retrying enable:false if Active arrives; demoted grace stops are
  // cleared by hello(driver:false, demoted:true).
  const viewerTakeover = !state.link?.driver;
  state.allowDisarmSend = Boolean(state.link?.connected);
  arm.disarm();
  clearArmLatches();
  state.armNotice = "";
  state.clearFault = 0;
  dropDrive();
  if (!state.link?.connected) {
    state.lastCommand = null;
    state.readoutCommand = null;
  }
  if (!wasPending && (needsSliderReset || viewerTakeover) && state.link?.connected) {
    state.localDisarmPending = true;
    state.localDisarmSeq = null;
    // Clear armed slider edits whenever Disarm latches localDisarmPending from a powered/unconfirmed
    // state (even if telemetry is still lagging Idle before the first Active frame arrives, CARBON-R28-3),
    // while preserving disarmed pre-arm edits on a viewer Idle takeover (NEON-R32-2) and intentional
    // post-Disarm edits on a repeat Disarm press (wasPending === true, CARBON-R15-1).
    if (needsSliderReset) resetArmedJointEdits();
  }
  state.link?.sendNow();
  updateActionButtons();
  renderDriveReadout();
}

// Enter arms only with no control focused: on a focused button it presses that button
// (Neon review 2026-12-02, C30: Enter on Disarm used to arm).
function onButton(target) {
  return target.tagName === "BUTTON";
}

function nothingFocused(target) {
  return target === document.body || target === document.documentElement;
}

// No arming unless connected as driver, telemetry is fresh and armable/resumable (never null, stale,
// or fault), and drive input is neutral (M25, Audit 2026-12-07, NEON-R6-2, CARBON-R6-2).
function armIfNeutral() {
  if (!canArm()) return;
  if (pageUnfocused()) {
    state.pad = { ...NO_DRIVE };
    state.padKey = null;
  } else {
    readPad();
  }
  if (state.keys.size === 0 && !state.pad.active) {
    state.readoutCommand = null;
    clearArmLatches();
    state.armNotice = "";
    arm.arm(state.telemetry.mode);
    updateActionButtons();
    renderDriveReadout();
  }
}

function blurOnPointer(e) {
  if (e && e.detail) e.currentTarget?.blur?.();
}

function dropDrive() {
  state.keys.clear();
  state.pad = { ...NO_DRIVE };
}

function wireInput() {
  state.windowBlurred = typeof document.hasFocus === "function" ? !document.hasFocus() : false;
  window.addEventListener("keydown", (e) => {
    const k = typeof e.key === "string" ? e.key.toLowerCase() : "";
    if (k === "escape") {  // the keyboard stop works from any focus and with any modifier (C30, Audit 2026-12-07)
      disarmNow();
      e.preventDefault();
      return;
    }
    if (isModifierEvent(e)) {
      dropDrive();  // drop held drive keys & never intercept OS/browser shortcuts (macOS Meta/Option, OPUS-R4-3)
      return;
    }
    if (typingIn(e.target)) return;
    if (applyDriveKeyDown(state.keys, e)) {
      // handled by physical e.code / drive key
    } else if (k === " " && !onButton(e.target)) {
      if (!e.repeat) setGait("stand");  // Space on a button presses it; ignore OS key-repeat (CARBON-R5-4)
    } else if (k === "t") {
      if (!e.repeat) setGait("trot");
    } else if (k === "enter" && nothingFocused(e.target)) {
      if (!e.repeat) armIfNeutral();
    } else return;
    e.preventDefault();
  });
  window.addEventListener("keyup", (e) => {
    if (typeof e.key === "string" && MODIFIER_KEYS.has(e.key)) {
      dropDrive();
      return;
    }
    applyDriveKeyUp(state.keys, e);
  });
  window.addEventListener("blur", () => {
    state.windowBlurred = true;
    dropDrive();
    state.padKey = null;
  });
  window.addEventListener("focus", () => {
    state.windowBlurred = false;
    state.padKey = null;
  });
  window.addEventListener("gamepaddisconnected", () => {
    state.pad = { ...NO_DRIVE };
    state.padKey = null;
  });
  window.addEventListener("gamepadconnected", () => {
    state.padKey = null;
  });
  document.addEventListener("visibilitychange", () => {
    state.padKey = null;
    if (document.hidden) dropDrive();
  });
  $("connect").addEventListener("click", (e) => { blurOnPointer(e); connect(); });
  $("arm").addEventListener("click", (e) => { blurOnPointer(e); armIfNeutral(); });
  $("disarm").addEventListener("click", (e) => { blurOnPointer(e); disarmNow(); });
  $("clear-fault").addEventListener("click", (e) => {
    blurOnPointer(e);
    if (canClearFault()) state.clearFault = CLEAR_FAULT_CYCLES;
  });
  const gaitEl = $("gait");
  gaitEl.addEventListener("pointerdown", () => { gaitPointer = true; });
  gaitEl.addEventListener("mousedown", () => { gaitPointer = true; });
  gaitEl.addEventListener("keydown", () => { gaitPointer = false; });
  gaitEl.addEventListener("blur", () => { gaitPointer = false; });
  gaitEl.addEventListener("change", (e) => {
    const fromPointer = gaitPointer;
    gaitPointer = false;
    setGait(e.target.value);
    if (fromPointer) e.target?.blur?.();
  });
  $("speed").addEventListener("input", (e) => {
    state.speedFrac = Number(e.target.value);
    $("speed-value").textContent = `${Math.round(state.speedFrac * 100)}%`;
  });
  $("speed-value").textContent = `${Math.round(state.speedFrac * 100)}%`;
}

function pollGamepad() {
  const found = pageUnfocused() ? null : readPad();
  if (found) {
    const pressed = Array.from(found.gp.buttons ?? [], (b) => Boolean(b?.pressed));
    if (state.padKey !== found.key) {
      // First appearance, reconnect after dropout, tab return, or pad switch: latch current buttons
      // and require release-before-press so holding A never triggers a fresh Arm press (OPUS-R21-4).
      state.padKey = found.key;
      state.padPrev = pressed;
    } else {
      const edge = (i) => pressed[i] && !state.padPrev[i];
      if (edge(0)) armIfNeutral();
      if (edge(1)) disarmNow();
      if (edge(2)) setGait("stand");
      if (edge(3)) setGait("trot");
      state.padPrev = pressed;
    }
  } else {
    state.pad = { ...NO_DRIVE };
    state.padKey = null;
  }
  requestAnimationFrame(pollGamepad);
}

// ---- periodic UI ------------------------------------------------------------
function everySecond() {
  state.fps = state.frames - framesAtLastTick;
  framesAtLastTick = state.frames;
  const vs = $("video-status");
  if (state.frames) {
    const stale = state.fps === 0;
    vs.textContent = `${state.frameSize[0]}x${state.frameSize[1]}, ${state.fps} fps, ${state.frames} frames${stale ? " — STALE (video frozen)" : ""}`;
    vs.className = stale ? "warn-text" : "muted";
  } else {
    vs.textContent = state.hello?.video === false ? "no video (camera unavailable)" : "no video";
    vs.className = "muted";
  }
}

function renderDriveReadout() {
  const mode = state.telemetry?.mode;
  const powered = mode === "holding" || mode === "active";
  const modeLabel = mode === "holding" ? "Holding" : "Active";
  const connected = Boolean(state.link?.connected);
  const driver = Boolean(state.link?.driver);
  const c = (connected && driver && !backgroundDisarmBlocked()) ? state.readoutCommand : null;
  const fresh = telemetryFresh();
  const pendingDriverDisarm = driverDisarmPending();
  const armText = arm.state === "off"
    ? (powered && !pendingDriverDisarm ? mode : "disarmed")
    : arm.state;
  let noticeText = state.armNotice;
  if (noticeText && state.telemetry && !fresh && !noticeText.includes("telemetry lost")) {
    noticeText = "robot state unknown: telemetry lost";
  }
  const ownUnconfirmed = hasUnconfirmedOwnArm();
  if (!noticeText) {
    if (!connected && state.unconfirmedPowerRisk) {
      noticeText = powered
        ? `link lost: last robot state ${modeLabel} (may still be powered)`
        : state.priorLinkPowerRisk && !state.telemetry
          ? reconnectPowerNotice()
          : ownUnconfirmed
            ? "link lost: Arm was not confirmed (robot may be powered)"
            : "link lost: robot state unconfirmed (may still be powered)";
    } else if (!driver && state.unconfirmedPowerRisk) {
      noticeText = powered
        ? (fresh
          ? `viewer only: robot ${modeLabel}`
          : `viewer only: telemetry lost (last robot state ${modeLabel})`)
        : (fresh
          ? (ownUnconfirmed
            ? "viewer only: prior Arm unconfirmed (waiting for robot state)"
            : "viewer only: waiting for robot state")
          : state.telemetry
            ? (ownUnconfirmed
              ? "viewer only: telemetry lost (prior Arm unconfirmed)"
              : "viewer only: telemetry lost (waiting for robot state)")
            : state.priorLinkPowerRisk?.label
              ? `viewer only: waiting for robot state (last robot state ${state.priorLinkPowerRisk.label})`
              : ownUnconfirmed
                ? "viewer only: prior Arm unconfirmed (waiting for robot state)"
                : "viewer only: waiting for robot state");
    } else if (pendingDriverDisarm) {
      noticeText = !fresh
        ? (state.telemetry ? "Disarm not confirmed: telemetry lost" : "Disarm not confirmed: waiting for robot state")
        : mode === "holding"
          ? "Disarm not confirmed: robot still Holding"
          : mode === "active"
            ? "Disarm not confirmed: robot still Active"
            : "Disarm not confirmed: waiting for robot state";
    } else if (state.priorLinkPowerRisk) {
      noticeText = reconnectPowerNotice();
    } else if (powered && !fresh) {
      noticeText = "robot state unknown: telemetry lost";
    } else if (arm.state === "on" && mode === "holding" && !state.armConfirm) {
      noticeText = "robot Holding: press Arm to resume";
    }
  }
  const notice = noticeText ? ` — ${noticeText}` : "";
  const staleActive = arm.state === "on" && !fresh;
  const cGait = c ? (staleActive && c.gait === "trot" ? "stand" : c.gait) : "";
  const cVx = c && !staleActive ? c.vx : 0;
  const cVy = c && !staleActive ? c.vy : 0;
  const cWz = c && !staleActive ? c.wz : 0;
  const showPad = state.pad.active && !staleActive;
  $("drive-readout").textContent = c
    ? `${armText}, ${cGait}, vx ${cVx.toFixed(0)} mm/s, vy ${cVy.toFixed(0)} mm/s, wz ${cWz.toFixed(2)} rad/s` +
      (showPad ? " (gamepad)" : "") + notice
    : `${armText}${notice}`;
}

function everyTenth() {
  const now = performance.now();
  expireUnconfirmedArm(now);
  renderTelemetry();
  updateActionButtons(now);
  renderDriveReadout();
}

async function init() {
  state.limits = await (await fetch("./limits.json")).json();
  buildJointSliders();
  const url = new URL(location.href);
  state.token = url.searchParams.get("token") ?? "";
  if (url.searchParams.has("token")) {
    url.searchParams.delete("token");
    history.replaceState(null, "", url.pathname + url.search + url.hash);
  }
  $("robot-url").value = url.searchParams.get("robot") ?? `ws://${location.hostname || "127.0.0.1"}:${state.limits.stream_port}`;
  wireInput();
  connect();
  requestAnimationFrame(pollGamepad);
  setInterval(everySecond, 1000);
  setInterval(everyTenth, 100);
}

init();
