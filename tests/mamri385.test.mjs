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

test('Mamri385: no end-effector by default; the guide moves the tip along the flange axis', () => {
  const r = createMamri385();
  assert.equal(r.endEffector, null);
  assert.deepEqual(r.endEffectorOptions.map(([k]) => k), ['guide', 'motorized']);
  const bare = r.fk(r.homeJoints()).tip;
  r.setEndEffector('guide');
  const mounted = r.fk(r.homeJoints()).tip;
  assert.ok(Math.abs(mounted[2] - bare[2] - 34.5) < 1e-9);
  assert.ok(Math.abs(bare[2] - (50 + 150 + 150 + 36)) < 1e-9); // flange face at home
  r.setEndEffector(null);
  assert.ok(dist(r.fk(r.homeJoints()).tip, bare) < 1e-9);
});

test('Mamri385: motorized needle: level along +x in its ready pose, IK round trip and planning', () => {
  const r = createMamri385();
  r.setEndEffector('motorized');
  const ready = r.fk(r.readyJoints());
  assert.ok(dot(ready.dir, [1, 0, 0]) > 1 - 1e-9);
  // Insertion moves the tip along the needle by the insertion distance.
  const q = [...r.readyJoints()]; q[6] = 30;
  assert.ok(dist(r.fk(q).tip, add(ready.tip, [30, 0, 0])) < 1e-9);
  // IK round trip: tip and flange orientation.
  const q0 = [10, 25, 60, 15, -80, 20, 10];
  const f = r.fk(q0);
  const s = r.ikTip(f.tip, f.platform.R, r.readyJoints());
  assert.ok(s.ok);
  const g = r.fk(s.q);
  assert.ok(dist(g.tip, f.tip) < 1e-6);
  assert.ok(dot(g.dir, f.dir) > 1 - 1e-9);
  let ok = 0;
  for (let k = 0; k < 200; k++) {
    const target = [200 + 120 * Math.random(), -80 + 160 * Math.random(), 100 + 150 * Math.random()];
    const dir = normalize([1, 0.4 * (Math.random() - 0.5), -0.6 * Math.random()]);
    const plan = r.planNeedle(target, dir);
    if (!plan.ok) continue;
    ok++;
    const fk = r.fk(plan.q);
    assert.ok(dist(fk.tip, target) < 1e-6);
    assert.ok(dot(fk.dir, dir) > 1 - 1e-9);
  }
  assert.ok(ok > 130, `only ${ok} of 200 feasible`);
});

test('Mamri385: IK configurations: up to eight per pose, each one found when preferred', () => {
  const r = createMamri385();
  r.setEndEffector('guide');
  assert.deepEqual(r.branchOf(r.readyJoints()), { shoulderBack: false, elbowDown: false, wristFlip: false });
  let found = 0, tried = 0;
  const seen = new Set();
  for (let k = 0; k < 100; k++) {
    const q0 = [rand(r.joints[0]) * 0.5, 10 + 50 * Math.random(), 20 + 80 * Math.random(), -60 + 120 * Math.random(), 20 + 70 * Math.random(), rand(r.joints[5]) * 0.5, 0];
    const f = r.fk(q0);
    for (const shoulderBack of [false, true]) for (const elbowDown of [false, true]) for (const wristFlip of [false, true]) {
      const want = { shoulderBack, elbowDown, wristFlip };
      r.ikBranch = want;
      const s = r.ikTip(f.tip, f.platform.R, q0);
      tried++;
      if (!s.ok) continue;
      const g = r.fk(s.q);
      assert.ok(dist(g.tip, f.tip) < 1e-6);
      if (JSON.stringify(r.branchOf(s.q)) === JSON.stringify(want)) { found++; seen.add(JSON.stringify(want)); }
    }
    // The default preference gives the configuration of q0 (elbow up, J4 near 0, shoulder facing).
    r.ikBranch = r.branchOf(q0);
    const s = r.ikTip(f.tip, f.platform.R, r.homeJoints());
    assert.deepEqual(r.branchOf(s.q), r.branchOf(q0));
  }
  // Joint limits rule some out (a flipped wrist turns J6 by 180°; reaching back needs a flipped wrist).
  assert.ok(seen.size >= 6, `${seen.size} configurations found`);
  assert.ok(found > tried / 4, `${found} of ${tried}`);
});
