// Run with: node --test tests/*.test.mjs
import test from 'node:test';
import assert from 'node:assert/strict';
import { createMamri457 } from '../js/robots/mamri457.js';
import { add, dist, dot, normalize, scale } from '../js/core/la.js';

test('Mamri457: 457 mm tall at home; the motorized needle is mounted by default', () => {
  const r = createMamri457();
  assert.deepEqual(r.homeJoints(), [0, 0, 0, 0, 0, 0]);
  assert.ok(dist(r.fk(r.homeJoints()).tip, [0, 0, 457]) < 1e-9);
  assert.equal(r.cfg.defaultEndEffector, 'motorized');
  r.setEndEffector('motorized');
  const ready = r.fk(r.readyJoints());
  assert.ok(r.check(r.readyJoints()).ok);
  assert.ok(dot(ready.dir, [1, 0, 0]) > 1 - 1e-9);
});

test('Mamri457: motorized needle: IK round trip of tip and needle direction', () => {
  const r = createMamri457();
  r.setEndEffector('motorized');
  for (let k = 0; k < 200; k++) {
    const q0 = [-60 + 120 * Math.random(), 10 + 50 * Math.random(), 20 + 80 * Math.random(), -70 + 160 * Math.random(), -60 + 120 * Math.random(), 20];
    const f = r.fk(q0);
    r.ikBranch = r.branchOf(q0);
    const seed = r.readyJoints(); seed[5] = q0[5]; // same insertion
    const s = r.ikTip(f.tip, f.platform.R, seed);
    assert.ok(s.ok);
    const g = r.fk(s.q);
    assert.ok(dist(g.tip, f.tip) < 1e-6);
    assert.ok(dot(g.dir, f.dir) > 1 - 1e-9);
    assert.deepEqual(r.branchOf(s.q), r.branchOf(q0));
  }
});

test('Mamri457: planned insertions reach reachable targets along the requested direction', () => {
  const r = createMamri457();
  r.setEndEffector('motorized');
  const rand = (j) => j.min + Math.random() * (j.max - j.min);
  let n = 0;
  while (n < 150) {
    // A needle pose the arm can take: the planner must find it (or another configuration of it).
    const q = r.joints.map(rand);
    q[5] = r.cfg.insertionTravel;
    if (!r.check(q).ok) continue;
    n++;
    const f = r.fk(q);
    const plan = r.planNeedle(f.tip, f.dir);
    assert.ok(plan.ok);
    const fk = r.fk(plan.q);
    assert.ok(dist(fk.tip, f.tip) < 1e-6);
    assert.ok(dot(fk.dir, f.dir) > 1 - 1e-9);
  }
});

test('Mamri457: with the needle along the roll axis the direction is turned into the arm plane', () => {
  const r = createMamri457();
  r.setEndEffector('guide');
  const rand = (j) => j.min + Math.random() * (j.max - j.min);
  let n = 0;
  while (n < 50) {
    const q = r.joints.map(rand);
    q[5] = r.cfg.insertionTravel;
    if (!r.check(q).ok) continue;
    const f = r.fk(q);
    if (Math.hypot(f.tip[0], f.tip[1]) < 20) continue;
    n++;
    // Ask for the same needle tilted sideways: the planner turns it back into the arm's plane.
    const perp = normalize([-f.tip[1], f.tip[0], 0]);
    const plan = r.planNeedle(f.tip, add(f.dir, scale(perp, 0.3)));
    assert.ok(plan.ok);
    const fk = r.fk(plan.q);
    assert.ok(dist(fk.tip, f.tip) < 1e-6);
    assert.ok(dot(fk.dir, f.dir) > 1 - 1e-9);
  }
});
