// Run with: node --test tests/*.test.mjs
import test from 'node:test';
import assert from 'node:assert/strict';
import { createSunram4, pitch } from '../js/robots/sunram4.js';
import { add, dist, dot, DEG } from '../js/core/la.js';

const robot = createSunram4();

test('Sunram 4: home is feasible with the needle horizontal', () => {
  const fk = robot.fk(robot.homeJoints());
  assert.ok(robot.check(robot.homeJoints()).ok);
  assert.ok(Math.abs(fk.dir[2]) < 1e-9 && Math.abs(fk.dir[1]) < 1e-12);
  assert.ok(Math.abs(fk.tip[1]) < 1e-9, 'needle centred over the rail');
});

test('Sunram 4: the CAD pose is reproduced by forward kinematics', () => {
  // Joint values of Stormram4.STEP (cart 82 mm, lifter 30.913°, platform 26.268°, counted up) with
  // the needle tip there converted to the robot base frame (x = -z, y = -x, z = y of the model).
  const fk = robot.fk([82, 30.913, 26.2684, 40]);
  assert.ok(dist(fk.tip, [94.61, 59.5, 73.45]) < 0.05, `tip ${fk.tip}`);
  assert.ok(Math.abs(Math.atan2(fk.dir[2], fk.dir[0]) / DEG - 4.645) < 0.01);
});

test('Sunram 4: tip IK inverts FK', () => {
  let tested = 0;
  for (let n = 0; n < 200; n++) {
    const q = robot.joints.map((j) => j.min + Math.random() * (j.max - j.min));
    const fk = robot.fk(q);
    const ik = robot.ikTip(fk.tip, pitch(q[1] - q[2]), robot.homeJoints());
    if (!ik.ok) continue;
    tested++;
    const back = robot.fk(ik.q);
    assert.ok(dist(back.tip, fk.tip) < 1e-6);
    assert.ok(dot(back.dir, fk.dir) > 1 - 1e-12);
  }
  assert.ok(tested > 100, `only ${tested}`);
});

test('Sunram 4: planning inserts along the needle with the platform still', () => {
  const home = robot.fk(robot.homeJoints());
  const target = add(home.tip, [40, 10, 20]); // home is the lowest pose: aim higher
  const dir = [Math.cos(10 * DEG), 0, Math.sin(-10 * DEG)];
  const plan = robot.planNeedle(target, dir);
  assert.ok(plan.ok, JSON.stringify(plan.violations));
  assert.ok(dist(robot.fk(plan.q).tip, target) < 1e-6);
  assert.deepEqual(plan.qRetracted.slice(0, 3), plan.q.slice(0, 3));
  assert.ok(plan.depth > 0);
});
