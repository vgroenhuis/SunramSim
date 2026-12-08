// Sunram 2: MRI-compatible 5-DOF breast biopsy robot. Five pneumatic linear stepper motors, each
// housed in a ball that pivots in the base, drive racks to a needle holder:
//   - racks 1 and 4 end in a compound ball joint at the front of the needle holder,
//   - racks 2 and 3 end in a compound ball joint at the rear of the needle holder,
//   - rack 5 ends in a revolute joint (hinge) under the holder, which fixes the needle's roll.
// There is no separate insertion motor: the five racks insert the needle by moving the holder.
//
// Robot base frame (mm): origin on the floor under the middle of the stand, +z up, +x along the
// default needle direction. Geometry from the SolidWorks model (Stormram2.STEP), in which the design
// is symmetric about the x-z plane; joint positions are rounded to the values the model shows.
// PROVISIONAL: stroke limits, ball-joint angle limits, motor step size/frequency, biopsy needle.

import { I3 } from '../core/la.js';
import { FiveRackRobot } from './fiveRackRobot.js';

const RESIN = { color: 0xe8d9a2, opacity: 0.88, roughness: 0.35 };
const STEEL = { color: 0x9aa0a6, metalness: 0.7, roughness: 0.3 };

export const sunram2Config = {
  id: 'sunram2',
  name: 'Sunram 2',
  year: 2017,
  description: '5-DOF parallel robot: five ball-housed linear stepper motors drive a needle holder with two compound ball joints and a hinge.',
  provisional: true,
  provisionalNote: 'Joint positions are from the CAD model; stroke limits, joint angle limits and motor parameters are estimates.',
  links: [
    { label: 'Video: latest Sunram 2', url: 'https://utwente.yuja.com/V/Video?v=714565&node=3442442&a=36043757' },
    { label: 'Video: earlier Sunram 2 (different needle holder)', url: 'https://utwente.yuja.com/V/Video?v=714564&node=3442432&a=89843536' },
  ],
  baseJoints: [
    [22.5, 40, 73.214],
    [-22.5, 40, 73.214],
    [-22.5, -40, 73.214],
    [22.5, -40, 73.214],
    [-59.5, 0, 63.214],
  ],
  // Holder frame: origin at the front ball centre, +x along the needle, +y along the hinge axis.
  holderJoints: { front: [0, 0, 0], rear: [-45, 0, 0], hinge: [-14.5, 0, -10] },
  hingeType: 'perpendicular',
  baseJointType: 'ball',
  legEnds: ['front', 'rear', 'rear', 'front', 'hinge'],
  hingeAxis: [0, 1, 0],
  // Estimated: rings around the compound balls must clear the ball motors; racks must stay engaged.
  legMin: [40, 40, 40, 40, 45],
  legMax: [95, 95, 95, 95, 140],
  // Socket openings of the stand point 45° up towards the holder. The sockets hold the balls from
  // below (bore r = 32.65 mm, 28.4 mm deep), so the rack tail would touch the bore at ~49° of tilt;
  // 45° keeps a margin (estimate).
  baseJointAxes: [
    [0, -Math.SQRT1_2, Math.SQRT1_2],
    [0, -Math.SQRT1_2, Math.SQRT1_2],
    [0, Math.SQRT1_2, Math.SQRT1_2],
    [0, Math.SQRT1_2, Math.SQRT1_2],
    [Math.SQRT1_2, 0, Math.SQRT1_2],
  ],
  baseJointMaxAngle: 45,
  homePlatform: { p: [22.5, 0, 121.5], R: I3() },
  needle: {
    origin: [63, 0, 0],   // needle tip, holder frame
    dir: [1, 0, 0],
    min: 0,
    max: 40,              // longest insertion travel the planner tries (mm)
  },
  motors: { legStep: 0.25, stepFrequency: 8 },
  biopsy: { gauge: '14G', diameter: 2.2, throw: 22, tipLength: 5, notchLength: 18 },
  visual: {
    meshes: 'models/sunram2/',
    // Colours of the real robot: white stand on a green base, grey ball motors (shown grey to set
    // them apart from the stand), white nylon racks, translucent amber resin holder and ball rings.
    parts: [
      { file: 'base', body: 'base', style: { color: 0xf3f0e6, below: { z: 47, color: 0x58c23a } } },
      ...[1, 2, 3, 4, 5].map((k) => ({ file: `motor${k}`, body: `motor${k}`, style: { color: 0x9da2a8, roughness: 0.45 } })),
      ...[1, 2, 3, 4, 5].map((k) => ({ file: `rack${k}`, body: `rack${k}`, style: { color: 0xfbfbf7 } })),
      ...[1, 2, 3, 4].map((k) => ({ file: `ring${k}`, body: `rack${k}`, style: RESIN })),
      { file: 'holder', body: 'holder', style: RESIN },
      { file: 'needle', body: 'needle', style: STEEL },
    ],
    basePlateRadius: 90,   // used to frame the camera
    footHeight: 0,
    basePlateThickness: 0,
  },
};

export function createSunram2() {
  return new FiveRackRobot(sunram2Config);
}
