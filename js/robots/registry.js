// Robots known to the simulator. Each available entry provides `create()` returning
// { robot, Visual } where robot exposes the kinematic interface used by the app:
//   joints[], homeJoints(), fk(q, guess), ikPlatform(pose, d), platformFromTip(tip, R, d),
//   planNeedle(target, dir, opts), quantize(q), needle {dir, min, max}, homePlatform, cfg.biopsy

import { createSunram1 } from './sunram1.js';
import { HexapodVisual } from './hexapodVisual.js';

export const ROBOTS = [
  { id: 'sunram1', name: 'Sunram 1', kind: 'parallel (hexapod + insertion)', create: () => ({ robot: createSunram1(), Visual: HexapodVisual }) },
  { id: 'sunram2', name: 'Sunram 2', kind: 'parallel', create: null },
  { id: 'sunram3', name: 'Sunram 3', kind: 'parallel', create: null },
  { id: 'sunram4', name: 'Sunram 4', kind: 'serial', create: null },
  { id: 'sunram5', name: 'Sunram 5', kind: 'serial', create: null },
  { id: 'sunram7', name: 'Sunram 7', kind: 'serial', create: null },
];
