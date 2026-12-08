// Sunram 3: successor of Sunram 2 with universal joints in the base instead of ball joints.
// Each linear stepper motor (blue block) turns about a second axis in a green carrier, which turns
// about a first axis fixed in the base (along the robot's y). The two front motors share one carrier
// and so do the two rear motors, so each pair of racks lies in a plane through its carrier axis.
// Racks 1 and 4 end in a compound ball joint at the front of the needle holder, racks 2 and 3 at
// the rear; rack 5 ends in a centre joint (a hinge to the holder plus an eye pin parallel to the
// motor's second axis). As the rack cannot twist in its base universal joint, the holder's hinge axis
// must stay in the plane of rack 5 and the base axis, which fixes the needle's roll.
//
// Robot base frame (mm): origin on the floor under the middle of the frame, +z up, +x along the
// needle at home. Geometry from the SolidWorks model (Stormram3_Assembly.STEP); the joint
// positions are rounded to the values the model shows. Home: needle horizontal, front (and rear)
// rack plane vertical.
// PROVISIONAL: stroke limits, universal-joint angle limits, motor step size/frequency, biopsy needle.

import { I3 } from '../core/la.js';
import { FiveRackRobot } from './fiveRackRobot.js';

const RESIN = { color: 0xebe5cf, opacity: 0.8, roughness: 0.3 };
const STEEL = { color: 0x9aa0a6, metalness: 0.7, roughness: 0.3 };

// Estimated universal-joint ranges (deg), centred on the home pose: carriers tilt ±35°, racks
// swing ±25° within their plane.
const lateralAround = (c) => [c - 25, c + 25];

export const sunram3Config = {
  id: 'sunram3',
  name: 'Sunram 3',
  year: 2018,
  description: '5-DOF parallel robot: five linear stepper motors in universal joints drive a needle holder with two compound ball joints and a centre joint.',
  provisional: true,
  provisionalNote: 'Joint positions are from the CAD model; stroke limits, joint angle limits and motor parameters are estimates.',
  baseJoints: [
    [27.5, 40, 60],
    [-27.5, 40, 60],
    [-27.5, -40, 60],
    [27.5, -40, 60],
    [-82.5, 0, 60],
  ],
  baseJointType: 'universal',
  universalAxes: [[0, 1, 0], [0, 1, 0], [0, 1, 0], [0, 1, 0], [0, 1, 0]],
  universalLimits: [
    { tilt: [-35, 35], lateral: lateralAround(-38.7) },
    { tilt: [-35, 35], lateral: lateralAround(-38.7) },
    { tilt: [-35, 35], lateral: lateralAround(38.7) },
    { tilt: [-35, 35], lateral: lateralAround(38.7) },
    { tilt: [67.9 - 30, 67.9 + 25], lateral: [-25, 25] },
  ],
  // Holder frame: origin at the front ball centre, +x along the needle, +y along the hinge axis.
  holderJoints: { front: [0, 0, 0], rear: [-55, 0, 0], hinge: [-19, 0, -13] },
  legEnds: ['front', 'rear', 'rear', 'front', 'hinge'],
  hingeAxis: [0, 1, 0],
  hingeType: 'universal',
  // Estimated from the rack lengths (100 mm for racks 1-4, 181 mm for rack 5).
  legMin: [40, 40, 40, 40, 50],
  legMax: [95, 95, 95, 95, 160],
  homePlatform: { p: [27.5, 0, 110], R: I3() },
  needle: {
    origin: [68.9, 0, 0], // needle tip, holder frame
    dir: [1, 0, 0],
    min: 0,
    max: 40,              // longest insertion travel the planner tries (mm)
  },
  motors: { legStep: 0.25, stepFrequency: 8 },
  biopsy: { gauge: '14G', diameter: 2.1, throw: 22, tipLength: 5, notchLength: 18 },
  // Carriers of the first universal-joint axes (shared by the front pair and by the rear pair).
  middles: [
    { name: 'middleFront', leg: 0, origin: [27.5, 0, 60] },
    { name: 'middleRear', leg: 1, origin: [-27.5, 0, 60] },
    { name: 'middle5', leg: 4, origin: [-82.5, 0, 60] },
  ],
  visual: {
    meshes: 'models/sunram3/',
    basePlateRadius: 110, // used to frame the camera
    footHeight: 0,
    basePlateThickness: 0,
    // Colours of the real robot: metallic grey frame, lime-green carriers, blue motor blocks,
    // white nylon racks, clear resin needle holder, steel needle.
    parts: [
      { file: 'base', body: 'base', style: { color: 0x8d939b, metalness: 0.45, roughness: 0.45 } },
      ...['middleFront', 'middleRear', 'middle5'].map((m) => ({ file: m, body: m, style: { color: 0x8fd13f } })),
      ...[1, 2, 3, 4, 5].map((k) => ({ file: `motor${k}`, body: `motor${k}`, style: { color: 0x2a86d6, roughness: 0.5 } })),
      ...[1, 2, 3, 4, 5].map((k) => ({ file: `rack${k}`, body: `rack${k}`, style: { color: 0xfafaf6 } })),
      ...[1, 2, 3, 4].map((k) => ({ file: `ring${k}`, body: `rack${k}`, style: RESIN })),
      { file: 'centerJoint', body: 'centerJoint', style: RESIN },
      { file: 'holder', body: 'holder', style: RESIN },
      { file: 'needle', body: 'needle', style: STEEL },
    ],
  },
};

export function createSunram3() {
  return new FiveRackRobot(sunram3Config);
}
