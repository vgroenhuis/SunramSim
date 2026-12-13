// Run with: node --test tests/*.test.mjs
import test from 'node:test';
import assert from 'node:assert/strict';
import { createSunram5 } from '../js/robots/sunram5.js';
import { add, dist, dot, DEG } from '../js/core/la.js';

const robot = createSunram5();

test('Sunram 5: home is feasible with the needle horizontal', () => {
  assert.ok(robot.check(robot.homeJoints()).ok);
  const fk = robot.fk(robot.homeJoints());
  assert.ok(Math.abs(fk.dir[2]) < 1e-9 && Math.abs(fk.dir[1]) < 1e-12);
});

test('Sunram 5: the needle axis of the CAD pose is reproduced', () => {
  // In Sunram5.STEP the cart has swung 1.4182° and the needle runs through the outer base's hole
  // at (x 25, y 39) of the model at zero swing: 25 mm beside the swing axis, 49.2 mm above the floor.
  const fk = robot.fk([1.4182, 0, 0, 0, 0]);
  fk.tip = fk.tip.map((v, i) => v + robot.baseOrigin[i]); // robot base -> CAD frame
  const a = 1.4182 * DEG;
  // Distance of the needle line from the swing axis, and its direction.
  const sideways = -fk.tip[0] * Math.sin(a) + fk.tip[1] * Math.cos(a);
  assert.ok(Math.abs(sideways + 25) < 1e-6, `offset ${sideways}`);
  assert.ok(Math.abs(fk.tip[2] - 49.2) < 1e-6);
  assert.ok(Math.abs(Math.atan2(fk.dir[1], fk.dir[0]) / DEG - 1.4182) < 1e-9);
});

test('Sunram 5: tip IK inverts FK (swing from the heading, slide from the tip)', () => {
  let tested = 0;
  for (let n = 0; n < 200; n++) {
    const q = robot.joints.map((j) => j.min + Math.random() * (j.max - j.min));
    const fk = robot.fk(q);
    const ik = robot.ikTip(fk.tip, robot.orientationForDirection(fk.dir), robot.homeJoints());
    assert.ok(ik.ok, JSON.stringify(ik.violations));
    tested++;
    const back = robot.fk(ik.q);
    assert.ok(dist(back.tip, fk.tip) < 1e-6);
    assert.ok(dot(back.dir, fk.dir) > 1 - 1e-12);
    assert.ok(Math.abs(ik.q[0] - q[0]) < 1e-9 && Math.abs(ik.q[1] - q[1]) < 1e-9, 'swing and slide');
  }
  assert.ok(tested > 100, `only ${tested}`);
});

test('Sunram 5: planning reaches the target with the platform still', () => {
  const home = robot.fk(robot.homeJoints());
  const target = add(home.tip, [20, 3, 6]); // home is the lowest pose: aim higher. The tip is ~60 mm from the swing axis: keep sideways small
  // Level path: with the long needle (tip ~150 mm ahead of the platform) a steep pitch at this
  // height would need the lifter beyond its range.
  const plan = robot.planNeedle(target, [1, 0.25, 0]); // the slide makes the heading free
  assert.ok(plan.ok, JSON.stringify(plan.violations));
  const fk = robot.fk(plan.q);
  assert.ok(dist(fk.tip, target) < 1e-6);
  assert.ok(dot(fk.dir, plan.dir) > 1 - 1e-12);
  assert.deepEqual(plan.qRetracted.slice(0, 4), plan.q.slice(0, 4));
});
