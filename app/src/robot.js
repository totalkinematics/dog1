// Connection to the robot's Pi 4 or to sim/sim_server.py (decisions D25, D31, D32).
// Uses only the WebSocket, EventTarget and CustomEvent globals, so it runs in
// browsers and in Node 22+.
//
// Events: "hello" (detail: hello message), "telemetry" (telemetry message),
// "frame" (ArrayBuffer holding one JPEG), "status" ({control, video, driver}).
import { buildSync, parseMessage } from "./protocol.js";

export function endpointUrl(baseUrl, endpoint, token = "") {
  const url = new URL(baseUrl);
  if (url.protocol !== "ws:" && url.protocol !== "wss:") {
    throw new Error(`expected ws:// or wss:// URL, got ${url.protocol}`);
  }
  const cleanPath = url.pathname.replace(/\/+$/, "").replace(/\/(control|video)$/, "");
  url.pathname = `${cleanPath}/${endpoint}`;
  if (token) url.searchParams.set("token", token);
  return url.toString();
}

export class RobotLink extends EventTarget {
  // commandSource() returns the next command message; it is called every periodMs
  // while this client is the driver, and by sendNow() for a stop from any client. token is the Pi's access token (D41), if any.
  constructor(baseUrl, commandSource, periodMs, token = "") {
    super();
    this.baseUrl = baseUrl;
    this.token = token;
    this.commandSource = commandSource;
    this.periodMs = periodMs;
    this.control = null;
    this.video = null;
    this.timer = null;
    this.driver = false;
    this.sent = 0;
    this.syncSent = 0;
  }

  connect() {
    this.close();
    const controlUrl = endpointUrl(this.baseUrl, "control", this.token);
    const videoUrl = endpointUrl(this.baseUrl, "video", this.token);
    const c = new WebSocket(controlUrl);
    const v = new WebSocket(videoUrl);
    v.binaryType = "arraybuffer";
    this.control = c;
    this.video = v;
    // A replaced connection's sockets close late; their events must not touch the new one (Neon review
    // 2026-12-02, M25: a late close stopped the new link's commands and reported it disconnected).
    const live = () => this.control === c && this.video === v;
    for (const ws of [c, v]) {
      ws.addEventListener("open", () => { if (live()) this.#status(); });
      ws.addEventListener("error", () => { if (live()) this.#status(); });
    }
    c.addEventListener("close", () => {
      if (!live()) return;
      this.#stopSending();
      this.driver = false;
      this.#status();
    });
    v.addEventListener("close", () => { if (live()) this.#status(); });
    c.addEventListener("message", (e) => {
      if (!live()) return;
      const m = parseMessage(e.data);
      if (!m) return;
      if (m.type === "hello") {
        this.driver = m.driver === true;
        this.#emit("hello", m);
        this.#status();
        if (this.driver) this.#startSending();
        else this.#stopSending();  // another client took over with a stop
      } else if (m.type === "telemetry") {
        this.#emit("telemetry", m);
      }
    });
    v.addEventListener("message", (e) => {
      if (live() && e.data instanceof ArrayBuffer) this.#emit("frame", e.data);
    });
  }

  get connected() {
    return this.control !== null && this.control.readyState === WebSocket.OPEN;
  }

  get videoConnected() {
    return this.video !== null && this.video.readyState === WebSocket.OPEN;
  }

  // A client that is not the driver still sends a stop: the bridge forwards it and makes this client the
  // driver (Neon re-check 2026-12-02, dog1-code-4 F1: a second operator's Disarm never left the page).
  // Non-drivers may never emit enable, resume, or clear_fault (CARBON-R15-2); driver status is passed
  // to commandSource so viewer state is not mutated before dropping.
  sendNow() {
    if (!this.connected) return;
    const isDriver = this.driver;
    const cmd = this.commandSource(isDriver);
    if (!cmd || (!isDriver && (cmd.enable || cmd.resume || cmd.clear_fault))) return;
    this.control.send(JSON.stringify(cmd));
    this.sent += 1;
  }

  // Side-effect-free causal barrier probe (D23, D32, OPUS-R26-1): driver-only, does not
  // increment `this.sent` (which counts robot commands) and never touches Teensy actuator state.
  sendSync(seq) {
    if (!this.connected || !this.driver || !Number.isSafeInteger(seq) || seq <= 0) return false;
    this.control.send(JSON.stringify(buildSync(seq)));
    this.syncSent += 1;
    return true;
  }

  close() {
    this.#stopSending();
    for (const ws of [this.control, this.video]) {
      if (ws && ws.readyState <= WebSocket.OPEN) ws.close();
    }
    this.control = null;
    this.video = null;
    this.driver = false;
  }

  #startSending() {
    this.#stopSending();
    this.timer = setInterval(() => {
      if (this.driver) this.sendNow();
    }, this.periodMs);
  }

  #stopSending() {
    if (this.timer !== null) {
      clearInterval(this.timer);
      this.timer = null;
    }
  }

  #emit(type, detail) {
    this.dispatchEvent(new CustomEvent(type, { detail }));
  }

  #status() {
    this.#emit("status", { control: this.connected, video: this.videoConnected, driver: this.driver });
  }
}
