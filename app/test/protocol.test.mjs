import test from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";

import {
  ArmSequencer, buildCommand, driveFromGamepad, driveFromKeys, gamepadActive, jointPoseAllowed, parseMessage,
} from "../src/protocol.js";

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
});

test("commands are clamped and complete", () => {
  const c = buildCommand(L, { enable: true, gait: "trot", vx: 1e6, vy: -1e6, wz: NaN, joints: [1, 2] });
  assert.equal(c.type, "command");
  assert.equal(c.enable, true);
  assert.equal(c.clear_fault, false);
  assert.equal(c.gait, "trot");
  assert.equal(c.vx, L.speed_max_mm_s);
  assert.equal(c.vy, -L.speed_max_mm_s);
  assert.equal(c.wz, 0);
  assert.deepEqual(c.joints, new Array(12).fill(0));
  assert.equal(buildCommand(L, { enable: "yes", gait: "fly" }).enable, false);
  assert.equal(buildCommand(L, { gait: "fly" }).gait, "stand");
});

test("arming produces a rising enable edge", () => {
  const a = new ArmSequencer();
  assert.deepEqual([a.next(), a.next()], [false, false]);
  a.arm();
  assert.deepEqual([a.next(), a.next(), a.next(), a.next()], [false, false, true, true]);
  a.arm();  // re-arm from Holding needs a new edge
  assert.deepEqual([a.next(), a.next(), a.next()], [false, false, true]);
  a.disarm();
  assert.equal(a.next(), false);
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

test("messages", () => {
  assert.equal(parseMessage("not json"), null);
  assert.equal(parseMessage("[1, 2]"), null);
  assert.equal(parseMessage('{"type": "hello"}').type, "hello");
});
