// Run with: node --test tests/*.test.mjs
import test from 'node:test';
import assert from 'node:assert/strict';
import { createMamri385 } from '../js/robots/mamri385.js';
import { add, dist, dot, normalize, scale, DEG } from '../js/core/la.js';

const robot = createMamri385();
const rand = (j) => j.min + Math.random() * (j.max - j.min);

test('Mamri385: home is all zeros; the ready pose has the needle level along +x', () => {
  assert.deepEqual(robot.homeJoints(), [0, 0, 0, 0, 0, 0, 0]);
  assert.ok(robot.check(robot.readyJoints()).ok);
  const fk = robot.fk(robot.readyJoints());
  assert.ok(dist(fk.dir, [1, 0, 0]) < 1e-9, `dir ${fk.dir}`);
});

test('Mamri385: straight up at zero joints, link lengths add up', () => {
  const fk = robot.fk([0, 0, 0, 0, 0, 0, 0]);
  const c = robot.cfg;
  assert.ok(dist(fk.dir, [0, 0, 1]) < 1e-9);
  // End-effector frame at home: the robot base frame's orientation.
  for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) assert.ok(Math.abs(fk.platform.R[r][c] - (r === c ? 1 : 0)) < 1e-12);
  assert.ok(dist(fk.tip, [0, 0, c.h1 + c.upperArm + c.forearm + c.flange + robot.needle.origin[2]]) < 1e-9);
});

test('Mamri385: tip IK reproduces random poses (position and orientation)', () => {
  for (let n = 0; n < 300; n++) {
    const q = robot.joints.map(rand);
    const fk = robot.fk(q);
    const ik = robot.ikTip(fk.tip, fk.platform.R, q.map((v, i) => (i === 6 ? v : v + (Math.random() - 0.5) * 20)));
    const fk2 = robot.fk(ik.q);
    assert.ok(dist(fk2.tip, fk.tip) < 1e-6, `tip ${fk2.tip} vs ${fk.tip}`);
    for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) assert.ok(Math.abs(fk2.platform.R[r][c] - fk.platform.R[r][c]) < 1e-6);
  }
});

test('Mamri385: planned insertions end at the target along the asked direction', () => {
  let ok = 0;
  for (let n = 0; n < 200; n++) {
    const target = [200 + Math.random() * 120, (Math.random() - 0.5) * 200, 100 + Math.random() * 150];
    const dir = normalize([1, (Math.random() - 0.5) * 0.8, (Math.random() - 0.5) * 0.8]);
    const plan = robot.planNeedle(target, dir, { depth: 40 });
    if (!plan.ok) continue;
    ok++;
    const fk = robot.fk(plan.q);
    assert.ok(dist(fk.tip, target) < 1e-6);
    assert.ok(dot(fk.dir, dir) > 1 - 1e-9);
    const ret = robot.fk(plan.qRetracted);
    assert.ok(dist(add(ret.tip, scale(dir, 40)), target) < 1e-6);
    assert.equal(plan.q[5], robot.readyJoints()[5]);
  }
  assert.ok(ok > 150, `only ${ok} of 200 feasible`);
});

test('Mamri385: the end-effector is removed by default; mounting it moves the tip to the guide', () => {
  const r = createMamri385();
  assert.equal(r.endEffectorMounted, false);
  const bare = r.fk(r.homeJoints()).tip;
  r.setEndEffector(true);
  const mounted = r.fk(r.homeJoints()).tip;
  assert.ok(Math.abs(mounted[2] - bare[2] - 34.5) < 1e-9);
  assert.ok(Math.abs(bare[2] - (50 + 150 + 150 + 36)) < 1e-9); // flange face at home
});
