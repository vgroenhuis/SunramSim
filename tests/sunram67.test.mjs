// Run with: node --test tests/*.test.mjs
import test from 'node:test';
import assert from 'node:assert/strict';
import { createSunram6 } from '../js/robots/sunram6.js';
import { createSunram7 } from '../js/robots/sunram7.js';
import { add, dist, dot, normalize, mulMV, mulMM, rotZ, DEG } from '../js/core/la.js';
import { pitch } from '../js/robots/serialRobot.js';

// Joint values of the CAD poses (from the relative placement of the parts) and the inner needle's
// bevelled tip read from the models' geometry, in the CAD frame (origin on the swing axis). The bevel's point
// lies about 1 mm off the needle axis, where the simulator's tip is. The models show the gun's
// pistons ahead of their cocked places by `cock` mm; the simulator's needle starts cocked.
// (The platform joints count the other way round from the models: positive moves the motor up the rack.)
const cases = [
  ['Sunram 6', createSunram6, [-12.0576, 15.4850, 15.2568, 15.3333, 10.502], [-202.421, 39.476, 56.729], 20],
  ['Sunram 7', createSunram7, [1.9873, -0.9293, 34.3929, 42.1915, -20.727], [-134.997, -19.694, 64.258], 8.79],
];

for (const [name, create, qCad, tipCad, cock] of cases) {
  const robot = create();

  test(`${name}: home is feasible with the needle horizontal`, () => {
    assert.ok(robot.check(robot.homeJoints()).ok);
    const fk = robot.fk(robot.homeJoints());
    assert.ok(Math.abs(fk.dir[2]) < 1e-9);
  });

  test(`${name}: the CAD pose puts the needle tip where the model has it`, () => {
    assert.ok(robot.check(qCad).ok, JSON.stringify(robot.check(qCad).violations));
    const fk = robot.fk(qCad);
    const tip = add(add(fk.tip, robot.baseOrigin), fk.dir.map((v) => v * cock)); // in the CAD frame
    assert.ok(dist(tip, tipCad) < 1.05, `tip ${tip} vs ${tipCad}`);
  });

  test(`${name}: tip IK finds swing and turntable for any heading`, () => {
    let tested = 0;
    for (let n = 0; n < 150; n++) {
      const q = robot.joints.map((j) => j.min + Math.random() * (j.max - j.min));
      const fk = robot.fk(q);
      const R = mulMM(rotZ(Math.atan2(fk.dir[1], fk.dir[0])), pitch(Math.asin(fk.dir[2]) / DEG));
      const ik = robot.ikTip(fk.tip, R, robot.homeJoints());
      if (!ik.ok) continue;
      tested++;
      const back = robot.fk(ik.q);
      assert.ok(dist(back.tip, fk.tip) < 1e-6, `tip ${dist(back.tip, fk.tip)}`);
      assert.ok(dot(back.dir, fk.dir) > 1 - 1e-9);
    }
    assert.ok(tested > 60, `only ${tested}`);
  });

  test(`${name}: planning reaches a target along a sideways heading`, () => {
    const home = robot.fk(robot.homeJoints());
    const target = add(home.tip, [20, 10, 25]); // home is the lowest pose: aim higher
    const dir = normalize(mulMV(rotZ(12 * DEG), [Math.cos(8 * DEG), 0, -Math.sin(8 * DEG)]));
    const plan = robot.planNeedle(target, dir);
    assert.ok(plan.ok, JSON.stringify(plan.violations));
    const fk = robot.fk(plan.q);
    assert.ok(dist(fk.tip, target) < 1e-6);
    assert.ok(dot(fk.dir, dir) > 1 - 1e-9, 'heading and pitch as requested');
  });
}
