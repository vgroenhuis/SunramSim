// Run with: node --test tests/*.test.mjs
import test from 'node:test';
import assert from 'node:assert/strict';
import { createSunram1 } from '../js/robots/sunram1.js';
import { fromRPY, mulMM, mulMV, rotZ, dist, DEG, norm, sub, dot } from '../js/core/la.js';
import { HexapodNeedleRobot } from '../js/robots/hexapodRobot.js';

const robot = createSunram1();

test('home configuration is feasible', () => {
  const ik = robot.ikPlatform(robot.homePlatform, 0);
  assert.ok(ik.ok, JSON.stringify(ik.violations));
  assert.ok(ik.margin > 0.2, `margin ${ik.margin}`);
});

test('FK inverts IK over random poses', () => {
  let tested = 0;
  for (let n = 0; n < 200; n++) {
    const R = mulMM(fromRPY((Math.random() - 0.5) * 20 * DEG, (Math.random() - 0.5) * 20 * DEG, (Math.random() - 0.5) * 30 * DEG), robot.homePlatform.R);
    const p = robot.homePlatform.p.map((v) => v + (Math.random() - 0.5) * 60);
    const ik = robot.ikPlatform({ p, R }, 10);
    if (!ik.ok) continue;
    tested++;
    // Like the app, follow the legs from home in small steps (a hexapod has several platform
    // poses for the same leg lengths; Newton from far away can land on another one).
    const home = robot.homeJoints();
    let guess = robot.homePlatform, fk;
    for (let k = 1; k <= 8; k++) {
      fk = robot.fk(ik.q.map((v, i) => home[i] + (v - home[i]) * k / 8), guess);
      guess = fk.platform;
    }
    assert.ok(fk.ok);
    assert.ok(dist(fk.platform.p, p) < 1e-6);
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) assert.ok(Math.abs(fk.platform.R[i][j] - R[i][j]) < 1e-8);
  }
  assert.ok(tested > 20, `only ${tested} feasible samples`);
});

test('needle planning reaches the target along the requested direction', () => {
  const home = robot.fk(robot.homeJoints());
  // Target ahead of the retracted tip, slightly off the home axis; direction rotated 8° about z.
  const side = [-home.dir[1], home.dir[0], 0];
  const target = home.tip0.map((v, i) => v + 40 * home.dir[i] + 8 * side[i] - (i === 2 ? 5 : 0));
  const dir = mulMV(rotZ(8 * DEG), home.dir).map((v, i) => v - (i === 2 ? 0.05 : 0));
  const plan = robot.planNeedle(target, dir);
  assert.ok(plan.ok, JSON.stringify(plan.violations));
  const fk = robot.fk(plan.q, robot.homePlatform);
  assert.ok(dist(fk.tip, target) < 1e-6);
  assert.ok(dot(fk.dir, plan.dir) > 1 - 1e-9);
  // Quantised joints give a small but non-zero error.
  const fq = robot.fk(robot.quantize(plan.q), plan.platform);
  const err = HexapodNeedleRobot.pointLineDistance(target, fq.tip, fq.dir);
  assert.ok(err < 1, `quantisation error ${err}`);
  assert.ok(norm(sub(fq.tip, target)) < 2);
});
