// Drives a running robot or simulator with the app's connection code.
// Skipped unless DOG1_ROBOT_URL is set, e.g. ws://127.0.0.1:8765 with
// sim/sim_server.py running. Never point it at a robot that is not on a stand.
import test from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { setTimeout as sleep } from "node:timers/promises";

import { ArmSequencer, buildCommand } from "../src/protocol.js";
import { RobotLink } from "../src/robot.js";

const L = JSON.parse(readFileSync(new URL("../src/limits.json", import.meta.url), "utf8"));
const url = process.env.DOG1_ROBOT_URL;

test("connects, streams video, arms and moves a joint", { skip: !url && "set DOG1_ROBOT_URL", timeout: 60000 }, async () => {
  const arm = new ArmSequencer();
  let gait = "stand";
  let joints = new Array(12).fill(0);
  let hello = null;
  let tel = null;
  let frames = 0;
  let tDriver = 0;
  const link = new RobotLink(url, () => buildCommand(L, { enable: arm.next(), gait, joints }), L.command_period_ms);
  link.addEventListener("hello", (e) => {
    hello = e.detail;
    tDriver = Date.now();
  });
  link.addEventListener("telemetry", (e) => { tel = e.detail; });
  link.addEventListener("frame", (e) => { if (e.detail.byteLength > 1000) frames += 1; });
  const until = async (pred, ms, what) => {
    const t0 = Date.now();
    while (!pred()) {
      if (Date.now() - t0 > ms) throw new Error(`timed out waiting for ${what}`);
      await sleep(20);
    }
  };
  link.connect();
  try {
    await until(() => hello && tel, 15000, "hello and telemetry");
    assert.equal(hello.driver, true);
    await until(() => frames >= 3, 15000, "3 video frames");
    assert.equal(tel.mode, "idle");
    arm.arm();
    await until(() => tel.mode === "active", 3000, "active after arming");
    const start = tel.joints.slice();
    joints = start.slice();
    joints[1] += 0.1;  // FL joint A
    gait = "joint";
    await until(() => tel.joints[1] - start[1] > 0.07, 3000, "FL joint A to move 0.1 rad");
    assert.equal(tel.mode, "active");
    // Commands must flow at the app rate from the moment it became the driver.
    const periods = Math.floor((Date.now() - tDriver) / L.command_period_ms);
    const need = Math.max(3, periods - 2);
    assert.ok(link.sent >= need, `sent ${link.sent} commands in ${periods} periods, need ${need}`);
    console.log(`frames ${frames}, commands ${link.sent}, FL A moved ${(tel.joints[1] - start[1]).toFixed(3)} rad`);
  } finally {
    link.close();
  }
});
