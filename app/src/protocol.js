// dog1 app protocol helpers (decisions D25, D32). Pure functions: no DOM, no sockets.
export const LEGS = ["FL", "FR", "BL", "BR"];
export const JOINTS = ["abad", "a", "b"];
export const JOINT_COUNT = 12;
export const GAITS = ["stand", "trot", "joint"];
export const DEG_PER_RAD = 180 / Math.PI;

const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
const finite = (v) => (Number.isFinite(v) ? v : 0);
const K_DEG_F32 = Math.fround(0.017453292519943295);
const F32_001 = Math.fround(0.001);
const TELEMETRY_HALF_MRAD = 0.0005;

// Leg index 0..3 = FL, FR, BL, BR.
export function legEnd(leg) {
  return leg < 2 ? "front" : "rear";
}

// The JavaScript copy of joint_pose_allowed(q_a, q_b, end) in cad/parameters.py:
// per-joint ranges, the coupled 5-bar limits (D12) and the toward-centre limit
// (D19). q = [abad, a, b] in radians. The firmware guard stays the authority.
export function jointPoseAllowed(limits, end, q) {
  const [ab, qa, qb] = q.map((r) => r * DEG_PER_RAD);
  if (![ab, qa, qb].every(Number.isFinite)) return false;
  if (Math.abs(ab) > limits.abad_range_deg) return false;
  if (Math.abs(qa) > limits.joint_a_range_deg || Math.abs(qb) > limits.joint_b_range_deg) return false;
  const spread = 2 * limits.zero_half_deg + qa - qb;
  const direction = (qa + qb) / 2;
  if (spread < limits.spread_min_deg || spread > limits.spread_max_deg) return false;
  if (Math.abs(direction) > limits.direction_max_deg) return false;
  return end === "front" ? direction >= -limits.toward_centre_max_deg : direction <= limits.toward_centre_max_deg;
}

// Exact IEEE-754 float32 mirror of firmware/src/kinematics.cpp::jointPoseAllowed on D23 int16 mrad values
// (CARBON-R10-1): prevents boundary poses (e.g. +-30.0 deg -> +-524 mrad) from rounding across a facet.
export function mradPoseAllowedF32(limits, end, mAb, mA, mB) {
  if (![mAb, mA, mB].every(Number.isInteger)) return false;
  const ab = Math.fround(Math.fround(mAb * F32_001) / K_DEG_F32);
  const qa = Math.fround(Math.fround(mA * F32_001) / K_DEG_F32);
  const qb = Math.fround(Math.fround(mB * F32_001) / K_DEG_F32);
  const spread = Math.fround(Math.fround(Math.fround(2.0 * Math.fround(limits.zero_half_deg)) + qa) - qb);
  const direction = Math.fround(0.5 * Math.fround(qa + qb));
  if (!(Math.abs(ab) <= Math.fround(limits.abad_range_deg))) return false;
  if (!(Math.abs(qa) <= Math.fround(limits.joint_a_range_deg))) return false;
  if (!(Math.abs(qb) <= Math.fround(limits.joint_b_range_deg))) return false;
  if (!(spread >= Math.fround(limits.spread_min_deg) && spread <= Math.fround(limits.spread_max_deg))) return false;
  if (!(Math.abs(direction) <= Math.fround(limits.direction_max_deg))) return false;
  return end === "front"
    ? direction >= -Math.fround(limits.toward_centre_max_deg)
    : direction <= Math.fround(limits.toward_centre_max_deg);
}

function armFacetFailures(limits, end, q) {
  const s = Math.fround(limits.arm_pose_scale);
  const ab = Math.fround(Math.fround(s * Math.fround(q[0])) / K_DEG_F32);
  const qa = Math.fround(Math.fround(s * Math.fround(q[1])) / K_DEG_F32);
  const qb = Math.fround(Math.fround(s * Math.fround(q[2])) / K_DEG_F32);
  const spread = Math.fround(Math.fround(Math.fround(2.0 * Math.fround(limits.zero_half_deg)) + qa) - qb);
  const direction = Math.fround(0.5 * Math.fround(qa + qb));
  let mask = 0;
  if (!(Math.abs(ab) <= Math.fround(limits.abad_range_deg))) mask |= 1;
  if (!(Math.abs(qa) <= Math.fround(limits.joint_a_range_deg))) mask |= 2;
  if (!(Math.abs(qb) <= Math.fround(limits.joint_b_range_deg))) mask |= 4;
  if (!(spread >= Math.fround(limits.spread_min_deg))) mask |= 8;
  if (!(spread <= Math.fround(limits.spread_max_deg))) mask |= 16;
  if (!(Math.abs(direction) <= Math.fround(limits.direction_max_deg))) mask |= 32;
  const towardOk = end === "front"
    ? direction >= -Math.fround(limits.toward_centre_max_deg)
    : direction <= Math.fround(limits.toward_centre_max_deg);
  if (!towardOk) mask |= 64;
  return mask;
}

// Exact IEEE-754 float32 mirror of firmware/src/joints.cpp::armPoseAllowed (D44, OPUS-R12-1).
// Note: D23 telemetry arrives quantized to integer milliradians (+-0.5 mrad); use armPoseBand()
// when classifying telemetry readings near a dilated facet (R16 M3).
export function armPoseAllowed(limits, end, q) {
  if (!Array.isArray(q) || q.length !== 3 || !q.every(Number.isFinite)) return false;
  return armFacetFailures(limits, end, q) === 0;
}

// Classify a 1 mrad-quantized telemetry reading against firmware armPoseAllowed() across its
// +-0.5 mrad quantization box (R16 M3):
//   "allowed"    - every true pose that rounds to q passes firmware armPoseAllowed
//   "fault"      - at least one single dilated facet fails at every corner (guaranteed Pose fault)
//   "borderline" - the +-0.5 mrad box straddles a dilated D44 facet (arming may fault)
export function armPoseBand(limits, end, q) {
  if (!Array.isArray(q) || q.length !== 3 || !q.every(Number.isFinite)) return "fault";
  const signs = [-1, 1];
  let anyFail = armFacetFailures(limits, end, q);
  let allFailMask = ~0;
  for (const s0 of signs) {
    for (const s1 of signs) {
      for (const s2 of signs) {
        const m = armFacetFailures(limits, end, [
          q[0] + s0 * TELEMETRY_HALF_MRAD,
          q[1] + s1 * TELEMETRY_HALF_MRAD,
          q[2] + s2 * TELEMETRY_HALF_MRAD,
        ]);
        anyFail |= m;
        allFailMask &= m;
      }
    }
  }
  if (anyFail === 0) return "allowed";
  if (allFailMask !== 0) return "fault";
  return "borderline";
}

function projectLegDeg(limits, end, abDeg, qaDeg, qbDeg) {
  const ab = clamp(finite(abDeg), -limits.abad_range_deg, limits.abad_range_deg);
  let qa = finite(qaDeg);
  let qb = finite(qbDeg);
  const dMin = end === "front"
    ? Math.max(-limits.direction_max_deg, -limits.toward_centre_max_deg)
    : -limits.direction_max_deg;
  const dMax = end === "front"
    ? limits.direction_max_deg
    : Math.min(limits.direction_max_deg, limits.toward_centre_max_deg);
  const diffMin = limits.spread_min_deg - 2 * limits.zero_half_deg;
  const diffMax = limits.spread_max_deg - 2 * limits.zero_half_deg;
  for (let iter = 0; iter < 16; iter += 1) {
    const d = 0.5 * (qa + qb);
    if (d < dMin) {
      const delta = dMin - d;
      qa += delta;
      qb += delta;
    } else if (d > dMax) {
      const delta = d - dMax;
      qa -= delta;
      qb -= delta;
    }
    const diff = qa - qb;
    if (diff < diffMin) {
      const delta = 0.5 * (diffMin - diff);
      qa += delta;
      qb -= delta;
    } else if (diff > diffMax) {
      const delta = 0.5 * (diff - diffMax);
      qa -= delta;
      qb += delta;
    }
    qa = clamp(qa, -limits.joint_a_range_deg, limits.joint_a_range_deg);
    qb = clamp(qb, -limits.joint_b_range_deg, limits.joint_b_range_deg);
  }
  return [ab, qa, qb];
}

function nearestAllowedMrad(limits, end, targetRad) {
  const t = targetRad.map((r) => clamp(finite(r) * 1000, -32767, 32767));
  const r0 = Math.round(t[0]);
  const r1 = Math.round(t[1]);
  const r2 = Math.round(t[2]);
  if (mradPoseAllowedF32(limits, end, r0, r1, r2) && jointPoseAllowed(limits, end, [r0 / 1000, r1 / 1000, r2 / 1000])) {
    return [r0 / 1000, r1 / 1000, r2 / 1000];
  }
  for (const radius of [1, 2]) {
    let best = null;
    let bestD2 = Infinity;
    for (let d0 = -radius; d0 <= radius; d0 += 1) {
      const m0 = r0 + d0;
      for (let d1 = -radius; d1 <= radius; d1 += 1) {
        const m1 = r1 + d1;
        for (let d2 = -radius; d2 <= radius; d2 += 1) {
          const m2 = r2 + d2;
          if (
            mradPoseAllowedF32(limits, end, m0, m1, m2) &&
            jointPoseAllowed(limits, end, [m0 / 1000, m1 / 1000, m2 / 1000])
          ) {
            const d2Sum = (m0 - t[0]) ** 2 + (m1 - t[1]) ** 2 + (m2 - t[2]) ** 2;
            if (d2Sum < bestD2) {
              bestD2 = d2Sum;
              best = [m0 / 1000, m1 / 1000, m2 / 1000];
            }
          }
        }
      }
    }
    if (best) return best;
  }
  return null;
}

// Return q unchanged when its Pi int16 milliradian rounding already passes Teensy float32
// jointPoseAllowed() (checking both floor and ceil on exact half-mrad ties for Python's
// round-half-to-even); otherwise quantize inward onto the nearest allowed mrad triple (CARBON-R10-1).
export function quantizeAllowedLegPose(limits, end, q) {
  const t = q.map((r) => clamp(finite(r) * 1000, -32767, 32767));
  const cands = t.map((v) => {
    const lo = Math.floor(v);
    const hi = Math.ceil(v);
    const frac = v - lo;
    if (Math.abs(frac - 0.5) < 1e-6) return lo === hi ? [lo] : [lo, hi];
    return [Math.round(v)];
  });
  let rawSafe = jointPoseAllowed(limits, end, q);
  for (const m0 of cands[0]) {
    for (const m1 of cands[1]) {
      for (const m2 of cands[2]) {
        if (!mradPoseAllowedF32(limits, end, m0, m1, m2)) rawSafe = false;
      }
    }
  }
  if (rawSafe) return [...q];
  return nearestAllowedMrad(limits, end, q) ?? clampLegPoseToAllowed(limits, end, q);
}

// Project any telemetry/input leg pose onto the convex D12/D19 polytope and quantize inward to an
// exact D23 milliradian triple guaranteed to pass Teensy guardTarget() (CARBON-R10-1).
export function clampLegPoseToAllowed(limits, end, q) {
  const projDeg = projectLegDeg(limits, end, q[0] * DEG_PER_RAD, q[1] * DEG_PER_RAD, q[2] * DEG_PER_RAD);
  const projRad = projDeg.map((d) => d / DEG_PER_RAD);
  const exact = nearestAllowedMrad(limits, end, projRad);
  if (exact) return exact;
  // Shrink toward strictly interior [0, 0, 0] as a guaranteed-valid fallback.
  for (let s = 0.99; s >= 0.0; s -= 0.05) {
    const m = projRad.map((r) => Math.trunc(r * s * 1000));
    if (mradPoseAllowedF32(limits, end, m[0], m[1], m[2]) && jointPoseAllowed(limits, end, m.map((v) => v / 1000))) {
      return m.map((v) => v / 1000);
    }
  }
  return [0, 0, 0];
}

// Limit combined planar speed ||(vx, vy)||_2 <= vmax, scaling proportionally when exceeded,
// mirroring firmware/src/gait.cpp so UI readouts match actual trot commands (R16 M1).
function clampPlanarSpeed(vxIn, vyIn, vmax) {
  const vx = finite(vxIn);
  const vy = finite(vyIn);
  if (!(vmax > 0)) return [0, 0];
  const m = Math.max(Math.abs(vx), Math.abs(vy));
  if (m === 0) return [0, 0];
  const sx = vx / m;
  const sy = vy / m;
  const unit = Math.hypot(sx, sy);
  const norm = m * unit;
  if (!(norm <= vmax)) {
    return [(sx / unit) * vmax, (sy / unit) * vmax];
  }
  return [vx, vy];
}

// A /control command message (D25), clamped to the gait limits.
export function buildCommand(limits, c) {
  const vmax = limits.speed_max_mm_s;
  const wmax = limits.yaw_rate_max_rad_s;
  const [vx, vy] = clampPlanarSpeed(c.vx, c.vy, vmax);
  const joints =
    Array.isArray(c.joints) && c.joints.length === JOINT_COUNT ? c.joints.map(finite) : new Array(JOINT_COUNT).fill(0);
  const cmd = {
    type: "command",
    enable: c.enable === true,
    resume: c.resume === true,
    clear_fault: c.clearFault === true,
    gait: GAITS.includes(c.gait) ? c.gait : "stand",
    vx,
    vy,
    wz: clamp(finite(c.wz), -wmax, wmax),
    joints,
  };
  if (Number.isSafeInteger(c.seq) && c.seq > 0) cmd.seq = c.seq;
  return cmd;
}

// Side-effect-free causal barrier message (D23, D25, D32, OPUS-R26-1).
export function buildSync(seq) {
  return { type: "sync", seq };
}

export function parseMessage(text) {
  if (typeof text !== "string") return null;
  try {
    const m = JSON.parse(text);
    return m && typeof m === "object" && typeof m.type === "string" ? m : null;
  } catch {
    return null;
  }
}

// Physical e.code -> canonical drive key, so macOS Option (which mutates e.key on keyup,
// e.g. KeyW -> '∑') still releases the held drive key cleanly (OPUS-R4-3).
export const DRIVE_CODE_MAP = {
  KeyW: "w",
  KeyA: "a",
  KeyS: "s",
  KeyD: "d",
  KeyQ: "q",
  KeyE: "e",
};
const DRIVE_KEYS = new Set(Object.values(DRIVE_CODE_MAP));
export const MODIFIER_KEYS = new Set(["Meta", "Alt", "Control", "OS", "AltGraph"]);

// When e.code is populated (all real browser KeyboardEvents), use physical e.code ONLY
// (never fall back to e.key) so non-QWERTY layouts (e.g. Dvorak Comma 'w' -> '<' under Shift)
// cannot latch a drive key that fails to match on keyup (CARBON-R5-3).
export function driveKeyForEvent(e) {
  if (e && typeof e.code === "string" && e.code.length > 0) {
    return Object.prototype.hasOwnProperty.call(DRIVE_CODE_MAP, e.code) ? DRIVE_CODE_MAP[e.code] : null;
  }
  const k = e && typeof e.key === "string" ? e.key.toLowerCase() : "";
  return DRIVE_KEYS.has(k) ? k : null;
}

export function isModifierEvent(e) {
  return Boolean(
    e && ((typeof e.key === "string" && MODIFIER_KEYS.has(e.key)) || e.ctrlKey || e.metaKey || e.altKey),
  );
}

// Track drive keydown: any modifier key clears held drive keys and returns false so
// browser/OS shortcuts pass through without ever sticking a drive key (macOS suppresses
// keyup while Meta is held and remaps e.key under Option; OPUS-R4-3).
export function applyDriveKeyDown(keys, e) {
  if (isModifierEvent(e)) {
    keys.clear();
    return false;
  }
  const dk = driveKeyForEvent(e);
  if (!dk) return false;
  keys.add(dk);
  return true;
}

export function applyDriveKeyUp(keys, e) {
  if (e && typeof e.key === "string" && MODIFIER_KEYS.has(e.key)) {
    keys.clear();
    return;
  }
  const dk = driveKeyForEvent(e);
  if (dk) keys.delete(dk);
  if ((!e || typeof e.code !== "string" || e.code.length === 0) && e && typeof e.key === "string") {
    keys.delete(e.key.toLowerCase());
  }
}

// Keys (lower case): w/s forward and back, a/d left and right, q/e turn left and right.
export function driveFromKeys(keys, limits, frac) {
  const v = limits.speed_max_mm_s * frac;
  const w = limits.yaw_rate_max_rad_s * frac;
  const k = (name) => (keys.has(name) ? 1 : 0);
  return { vx: v * (k("w") - k("s")), vy: v * (k("a") - k("d")), wz: w * (k("q") - k("e")) };
}

function deadzone(x, dead) {
  x = finite(x);
  return Math.abs(x) < dead ? 0 : (x - Math.sign(x) * dead) / (1 - dead);
}

// Standard gamepad mapping: axes[0], axes[1] left stick (down is +), axes[2] right stick x.
export function driveFromGamepad(axes, limits, frac, dead = 0.12) {
  const v = limits.speed_max_mm_s * frac;
  const w = limits.yaw_rate_max_rad_s * frac;
  return { vx: -v * deadzone(axes[1], dead), vy: -v * deadzone(axes[0], dead), wz: -w * deadzone(axes[2], dead) };
}

export function gamepadActive(axes, dead = 0.12) {
  return Array.from(axes).slice(0, 3).some((a) => Math.abs(finite(a)) >= dead);
}

// Arming from Idle sends `lowCycles` disabled commands, then enabled ones: the rising
// enable edge the firmware supervisor needs to leave Idle (D22). Resuming from Holding
// keeps enable true and emits a rising resume edge (resume: false -> true -> false) so
// closed-loop torque is never dropped to limp Idle (NEON-R5-1).
export class ArmSequencer {
  constructor(lowCycles = 2) {
    this.low = lowCycles;
    this.state = "off";
    this.count = 0;
    this.resumeHigh = 0;
  }
  // mode is the robot's, from telemetry:
  // - While an arm or resume sequence is already in flight, repeated calls are a no-op (CARBON-R5-4).
  // - From Holding (or when reconnecting with state "off" while the robot is still active), keep enable
  //   true and emit a rising resume edge so closed-loop torque is never dropped (NEON-R5-1).
  // - Once armed ("on"), Arm is idempotent: pressing Arm again while waiting for the first "active"
  //   telemetry must NOT drop enable back to false (OPUS-R21-2); call disarm() first for a fresh edge.
  arm(mode) {
    if (mode === "fault" || this.state === "arming" || this.state === "resuming") return;
    if (mode === "holding" || (mode === "active" && this.state === "off")) {
      this.state = "resuming";
      this.count = this.low;
      this.resumeHigh = this.low;
      return;
    }
    if (this.state !== "off") return;
    this.state = "arming";
    this.count = this.low;
    this.resumeHigh = 0;
  }
  disarm() {
    this.state = "off";
    this.count = 0;
    this.resumeHigh = 0;
  }
  // Switch an unstarted "arming" prelude straight into a non-disarming Holding/Active resume
  // (enable:true with rising resume edge) when telemetry reports Active or Holding so closed-loop
  // torque is never dropped, Holding timeouts are resumed, and causal armConfirm stays active
  // (CARBON-R25-2, NEON-R28-2, CARBON-R28-2).
  adoptHolding() {
    if (this.state !== "arming") return;
    this.state = "resuming";
    this.count = this.low;
    this.resumeHigh = this.low;
  }
  // Settle an already-confirmed "resuming" sequence into "on" once causal Active(ack >= armStartSeq)
  // telemetry proves the robot is Active (during Ticks 1-2 or after the Tick-3 resume edge;
  // CARBON-R46-1, CARBON-R47-1, OPUS-R47-2).
  confirm() {
    if (this.state !== "resuming") return;
    this.state = "on";
    this.count = 0;
    this.resumeHigh = 0;
  }
  get armed() {
    return this.state !== "off";
  }
  step() {
    if (this.state === "arming") {
      this.count -= 1;
      if (this.count <= 0) this.state = "on";
      return { enable: false, resume: false };
    }
    if (this.state === "resuming") {
      if (this.count > 0) {
        this.count -= 1;
        return { enable: true, resume: false };
      }
      if (this.resumeHigh > 0) {
        this.resumeHigh -= 1;
        if (this.resumeHigh <= 0) this.state = "on";
        return { enable: true, resume: true };
      }
      this.state = "on";
      return { enable: true, resume: false };
    }
    return { enable: this.state === "on", resume: false };
  }
  next() {
    return this.step().enable;
  }
}
