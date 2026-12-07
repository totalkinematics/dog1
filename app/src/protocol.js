// dog1 app protocol helpers (decisions D25, D32). Pure functions: no DOM, no sockets.
export const LEGS = ["FL", "FR", "BL", "BR"];
export const JOINTS = ["abad", "a", "b"];
export const JOINT_COUNT = 12;
export const GAITS = ["stand", "trot", "joint"];
export const DEG_PER_RAD = 180 / Math.PI;

const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
const finite = (v) => (Number.isFinite(v) ? v : 0);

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

// A /control command message (D25), clamped to the gait limits.
export function buildCommand(limits, c) {
  const vmax = limits.speed_max_mm_s;
  const wmax = limits.yaw_rate_max_rad_s;
  const joints =
    Array.isArray(c.joints) && c.joints.length === JOINT_COUNT ? c.joints.map(finite) : new Array(JOINT_COUNT).fill(0);
  return {
    type: "command",
    enable: c.enable === true,
    resume: c.resume === true,
    clear_fault: c.clearFault === true,
    gait: GAITS.includes(c.gait) ? c.gait : "stand",
    vx: clamp(finite(c.vx), -vmax, vmax),
    vy: clamp(finite(c.vy), -vmax, vmax),
    wz: clamp(finite(c.wz), -wmax, wmax),
    joints,
  };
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
  // mode is the robot's, from telemetry: with it active, pressing Arm again is a no-op, since a new edge
  // would drop enable for two commands and the walking robot to Idle (Neon review 2026-12-02, minor).
  // While an arm or resume sequence is already in flight, repeated calls are also a no-op (CARBON-R5-4).
  arm(mode) {
    if (this.state === "arming" || this.state === "resuming") return;
    if (mode === "active" && this.state !== "off") return;
    if (mode === "holding" || (mode === "active" && this.state === "off")) {
      this.state = "resuming";
      this.count = this.low;
      this.resumeHigh = this.low;
      return;
    }
    this.state = "arming";
    this.count = this.low;
    this.resumeHigh = 0;
  }
  disarm() {
    this.state = "off";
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
