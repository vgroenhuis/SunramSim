import test from 'node:test';
import assert from 'node:assert/strict';
import { createMamri457 } from '../js/robots/mamri457.js';
import { createSunram5 } from '../js/robots/sunram5.js';
import { nearestReachable } from '../js/core/nearestPose.js';
import { add, dist } from '../js/core/la.js';

for (const [name, create] of [['Mamri457', createMamri457], ['Sunram 5', createSunram5]]) {
  test(`${name}: nearest reachable pose stays within limits and gets closer`, () => {
    const robot = create();
    const q0 = robot.cfg.ready || robot.homeJoints();
    const P0 = robot.fk(q0).platform;
    const tip0 = robot.needleAt(P0, q0).tip;
    // Reachable: a small step is reached exactly.
    const near = { tip: add(tip0, [0, 0, 3]), R: P0.R };
    const a = nearestReachable(robot, near, q0, { platform0: P0 });
    assert.ok(a.posErr < 0.05, `small step: ${a.posErr} mm`);
    // Far outside the workspace: valid joints, closer than where it started.
    const far = { tip: add(tip0, [1000, 0, 0]), R: P0.R };
    const b = nearestReachable(robot, far, q0, { platform0: P0 });
    assert.ok(robot.inverse(b.platform, b.q).ok);
    assert.ok(b.posErr < dist(far.tip, tip0) - 10);
  });
}
