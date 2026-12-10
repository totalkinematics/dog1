// Static file server for the dog1 app (decisions D32). No dependencies.
//   node serve.mjs [--port 8080] [--host 127.0.0.1]
// Then open http://HOST:PORT/?robot=ws://ROBOT:8765 (the robot's Pi 4 or sim/sim_server.py).
import { createServer } from "node:http";
import { readFile } from "node:fs/promises";
import { extname, resolve, sep } from "node:path";
import { fileURLToPath } from "node:url";

const ROOT = resolve(fileURLToPath(new URL("./src/", import.meta.url)));
const LOOPBACK_HOSTS = new Set(["127.0.0.1", "localhost", "::1"]);
const TYPES = {
  ".html": "text/html; charset=utf-8",
  ".js": "text/javascript; charset=utf-8",
  ".css": "text/css; charset=utf-8",
  ".json": "application/json; charset=utf-8",
};
const SECURITY_HEADERS = {
  "x-frame-options": "DENY",
  "content-security-policy":
    "default-src 'self'; connect-src 'self' ws: wss:; img-src 'self' blob:; frame-ancestors 'none'; base-uri 'none'; form-action 'none'",
  "x-content-type-options": "nosniff",
};

function arg(name, dflt) {
  const i = process.argv.indexOf(`--${name}`);
  return i > 0 && i + 1 < process.argv.length ? process.argv[i + 1] : dflt;
}

export function parsePort(raw) {
  const s = String(raw).trim();
  if (!/^\d+$/.test(s)) throw new RangeError(`invalid --port ${JSON.stringify(raw)}: expected integer 0..65535`);
  const n = Number(s);
  if (!Number.isSafeInteger(n) || n < 0 || n > 65535) {
    throw new RangeError(`invalid --port ${JSON.stringify(raw)}: expected integer 0..65535`);
  }
  return n;
}

function isValidTcpPort(port) {
  return /^[1-9]\d{0,4}$/.test(port) && Number(port) <= 65535;
}

export function isAllowedLoopbackHostHeader(header) {
  if (typeof header !== "string" || header.length === 0) return false;
  const h = header.trim().toLowerCase();
  if (h.startsWith("[::1]")) {
    const rest = h.slice(5);
    return rest === "" || (rest.startsWith(":") && isValidTcpPort(rest.slice(1)));
  }
  const colon = h.indexOf(":");
  const name = colon >= 0 ? h.slice(0, colon) : h;
  const port = colon >= 0 ? h.slice(colon + 1) : "";
  if (colon >= 0 && !isValidTcpPort(port)) return false;
  return name === "127.0.0.1" || name === "localhost";
}

export function startServer(port = 8080, host = "127.0.0.1") {
  if (typeof port !== "number" || !Number.isInteger(port) || port < 0 || port > 65535) {
    return Promise.reject(new RangeError(`invalid port ${JSON.stringify(port)}: expected integer 0..65535`));
  }
  const loopbackOnly = LOOPBACK_HOSTS.has(String(host).toLowerCase());
  const server = createServer(async (req, res) => {
    if (req.method !== "GET" && req.method !== "HEAD") {
      res.writeHead(405, { ...SECURITY_HEADERS, allow: "GET, HEAD" }).end();
      return;
    }
    if (loopbackOnly && req.headers.host !== undefined && !isAllowedLoopbackHostHeader(req.headers.host)) {
      res.writeHead(403, SECURITY_HEADERS).end();
      return;
    }
    let path;
    try {
      path = decodeURIComponent(new URL(req.url, "http://localhost").pathname);
    } catch {
      res.writeHead(400, SECURITY_HEADERS).end();
      return;
    }
    const file = resolve(ROOT, "." + (path.endsWith("/") ? path + "index.html" : path));
    if (!file.startsWith(ROOT + sep)) {
      res.writeHead(403, SECURITY_HEADERS).end();
      return;
    }
    try {
      const body = await readFile(file);
      res.writeHead(200, {
        ...SECURITY_HEADERS,
        "content-type": TYPES[extname(file)] ?? "application/octet-stream",
        "cache-control": "no-store",
      });
      res.end(req.method === "HEAD" ? undefined : body);
    } catch {
      res.writeHead(404, { ...SECURITY_HEADERS, "content-type": "text/plain" }).end(
        req.method === "HEAD" ? undefined : "not found",
      );
    }
  });
  return new Promise((ok, fail) => {
    server.once("error", fail);
    server.listen(port, host, () => {
      server.removeListener("error", fail);
      ok(server);
    });
  });
}

if (process.argv[1] && resolve(process.argv[1]) === fileURLToPath(import.meta.url)) {
  const host = arg("host", "127.0.0.1");
  let port;
  try {
    port = parsePort(arg("port", "8080"));
  } catch (err) {
    console.error(err.message);
    process.exit(1);
  }
  try {
    const server = await startServer(port, host);
    console.log(`dog1 app at http://${host}:${server.address().port}/  (add ?robot=ws://HOST:8765 for another robot)`);
  } catch (err) {
    console.error(`failed to start dog1 app server: ${err.message}`);
    process.exit(1);
  }
}
