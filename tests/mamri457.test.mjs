// Run with: node --test tests/*.test.mjs
import test from 'node:test';
import assert from 'node:assert/strict';
import { createMamri457 } from '../js/robots/mamri457.js';
import { dist, dot, normalize } from '../js/core/la.js';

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
    const q0 = [-60 + 120 * Math.random(), 10 + 50 * Math.random(), 20 + 80 * Math.random(), -120 + 100 * Math.random(), -60 + 120 * Math.random(), 20];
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

test('Mamri457: planned insertions reach the target along the requested direction', () => {
  const r = createMamri457();
  r.setEndEffector('motorized');
  let ok = 0;
  for (let k = 0; k < 200; k++) {
    const target = [200 + 120 * Math.random(), -80 + 160 * Math.random(), 150 + 150 * Math.random()];
    const dir = normalize([1, 0.4 * (Math.random() - 0.5), -0.4 * Math.random()]);
    const plan = r.planNeedle(target, dir);
    if (!plan.ok) continue;
    ok++;
    const fk = r.fk(plan.q);
    assert.ok(dist(fk.tip, target) < 1e-6);
    assert.ok(dot(fk.dir, dir) > 1 - 1e-9);
  }
  assert.ok(ok > 120, `only ${ok} of 200 feasible`);
});

test('Mamri457: with the needle along the roll axis the direction is turned into the arm plane', () => {
  const r = createMamri457();
  r.setEndEffector('guide');
  const target = [200, 40, 300];
  const plan = r.planNeedle(target, [1, 0.3, -0.3]);
  assert.ok(plan.ok);
  const fk = r.fk(plan.q);
  assert.ok(dist(fk.tip, target) < 1e-6);
  // The needle line lies in the vertical plane through the yaw axis and the target.
  const perp = normalize([-target[1], target[0], 0]);
  assert.ok(Math.abs(dot(fk.dir, perp)) < 1e-9);
});
