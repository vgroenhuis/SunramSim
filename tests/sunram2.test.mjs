// Run with: node --test tests/*.test.mjs
import test from 'node:test';
import assert from 'node:assert/strict';
import { createSunram2 } from '../js/robots/sunram2.js';
import { add, dist, dot, normalize, mulMV, mulMM, rotZ, rotY, DEG } from '../js/core/la.js';

const robot = createSunram2();

test('home pose is feasible, symmetric and satisfies the hinge', () => {
  const ik = robot.ikPlatform(robot.homePlatform);
  assert.ok(ik.ok, JSON.stringify(ik.violations));
  const [L1, L2, L3, L4] = ik.lengths;
  assert.ok(Math.abs(L1 - L4) < 1e-9 && Math.abs(L2 - L3) < 1e-9);
  assert.ok(Math.abs(robot.hingeResidual(robot.homePlatform)) < 1e-9);
});

test('FK inverts IK, with the roll fixed by the hinge', () => {
  const home = robot.needleAt(robot.homePlatform);
  let tested = 0;
  for (let n = 0; n < 100; n++) {
    const tip = add(home.tip0, [(Math.random() - 0.5) * 60, (Math.random() - 0.5) * 50, (Math.random() - 0.5) * 50]);
    const R = mulMM(rotZ((Math.random() - 0.5) * 30 * DEG), mulMM(rotY((Math.random() - 0.5) * 20 * DEG), robot.homePlatform.R));
    const pose = robot.poseForTip(tip, R);
    const ik = robot.ikPlatform(pose);
    if (!ik.ok) continue;
    tested++;
    const fk = robot.fk(ik.q, robot.homePlatform);
    assert.ok(fk.ok, `residual ${fk.residual}`);
    assert.ok(dist(fk.tip, tip) < 1e-6, `tip error ${dist(fk.tip, tip)}`);
    assert.ok(dot(fk.dir, mulMV(R, [1, 0, 0])) > 1 - 1e-9);
  }
  assert.ok(tested > 20, `only ${tested} feasible samples`);
});

test('needle planning gives a straight, reachable insertion path', () => {
  const home = robot.needleAt(robot.homePlatform);
  const target = add(home.tip0, [30, 8, -6]);
  const dir = normalize([1, 0.15, -0.1]);
  const plan = robot.planNeedle(target, dir);
  assert.ok(plan.ok, JSON.stringify(plan.violations));
  assert.ok(plan.depth > 0);
  let guess = robot.homePlatform;
  plan.insertPath.forEach((q, k) => {
    const fk = robot.fk(q, guess);
    guess = fk.platform;
    // Every waypoint keeps the tip on the planned line.
    const v = [fk.tip[0] - target[0], fk.tip[1] - target[1], fk.tip[2] - target[2]];
    const along = dot(v, dir);
    const off = Math.hypot(...v.map((x, i) => x - along * dir[i]));
    assert.ok(off < 1e-6, `waypoint ${k} off-axis ${off}`);
  });
  assert.ok(dist(robot.fk(plan.q, plan.platform).tip, target) < 1e-6);
});
