// Robots known to the simulator. Each available entry provides `create()` returning
// { robot, Visual } where robot exposes the kinematic interface used by the app:
//   joints[], legCount, hasInsertionJoint, homeJoints(), fk(q, guess), inverse(pose, q),
//   needleAt(pose, q), needleInBase(pose, d), poseForTip(tip, R, q), retracted(q), insertion(q),
//   planNeedle(target, dir, opts) -> { q, qRetracted, insertPath, ... }, quantize(q),
//   needle {origin, dir, min, max}, homePlatform, stepFrequency, cfg.biopsy, cfg.visual

import { createSunram1 } from './sunram1.js';
import { HexapodVisual } from './hexapodVisual.js';
import { createSunram2 } from './sunram2.js';
import { MeshRobotVisual } from './meshRobotVisual.js';
import { createSunram3 } from './sunram3.js';
import { createSunram4 } from './sunram4.js';
import { createSunram5 } from './sunram5.js';
import { createSunram6 } from './sunram6.js';
import { createSunram7 } from './sunram7.js';
import { createMamri385 } from './mamri385.js';
import { createMamri457 } from './mamri457.js';

export const ROBOTS = [
  { id: 'sunram1', name: 'Sunram 1', kind: 'parallel (hexapod + insertion)', create: () => ({ robot: createSunram1(), Visual: HexapodVisual }) },
  { id: 'sunram2', name: 'Sunram 2', kind: 'parallel (5 racks, hinge)', create: () => ({ robot: createSunram2(), Visual: MeshRobotVisual }) },
  { id: 'sunram3', name: 'Sunram 3', kind: 'parallel (5 racks, universal joints)', create: () => ({ robot: createSunram3(), Visual: MeshRobotVisual }) },
  { id: 'sunram4', name: 'Sunram 4', kind: 'serial (2 linear, 2 revolute)', create: () => ({ robot: createSunram4(), Visual: MeshRobotVisual }) },
  { id: 'sunram5', name: 'Sunram 5', kind: 'serial (curved rail, slide, 2 revolute, insertion)', create: () => ({ robot: createSunram5(), Visual: MeshRobotVisual }) },
  { id: 'sunram6', name: 'Sunram 6', kind: 'serial (curved rail, turntable, 2 revolute, insertion; prototype)', create: () => ({ robot: createSunram6(), Visual: MeshRobotVisual }) },
  { id: 'sunram7', name: 'Sunram 7', kind: 'serial (curved rail, turntable, 2 revolute, insertion)', create: () => ({ robot: createSunram7(), Visual: MeshRobotVisual }) },
  { id: 'mamri385', name: 'Mamri385', kind: 'serial arm (6 revolute, insertion)', create: () => ({ robot: createMamri385(), Visual: MeshRobotVisual }) },
  { id: 'mamri457', name: 'Mamri457', kind: 'serial arm on a turntable (5 revolute, insertion)', create: () => ({ robot: createMamri457(), Visual: MeshRobotVisual }) },
];
