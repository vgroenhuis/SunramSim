// Mamri385: a 3D-printed, pneumatically driven six-axis arm (yaw, shoulder, elbow, forearm roll,
// wrist, flange roll) carrying a needle guide, with needle insertion through the guide
// (kinematics in armRobot.js).
//
// Robot base frame (mm): origin on the floor at the centre of the pedestal, +z up, +x the
// direction in which the shoulder and elbow tilt the arm at zero yaw (the needle's direction in the
// ready pose).
// The parts come as STL files with offsets to their link frames (stl_offsets.json), corrected from
// the meshes so that each link frame sits exactly on its joint axes (tools/export_mamri385_meshes.py).
// From the meshes: the shoulder housing rests on the pedestal's step and meets its motor (shoulder
// axis 50 mm above the floor); 150 mm between the pivots of the upper arm and of the forearm; the
// flange ring sits on the wrist housing, its top face (the flange face) flush with the wrist's output
// hub, and the guide rests on the flange face.
// PROVISIONAL: all joint ranges, the needle and its insertion range, the motor parameters.

import { ArmNeedleRobot } from './armRobot.js';
import { NEEDLE_STYLE } from './styles.js';

// Resin links, each a slightly different shade so that neighbours stand apart.
const shade = (color) => ({ color, roughness: 0.45 });
const PURPLE = { color: 0x7a4bc4, roughness: 0.45 };
const STEP = 0.5; // degrees per motor step (provisional)

export const mamri385Config = {
  id: 'mamri385',
  name: 'Mamri385',
  description: '6-DOF articulated arm (yaw, shoulder, elbow, forearm roll, wrist, flange roll) with a needle guide and needle insertion through it.',
  provisional: true,
  provisionalNote: 'Link meshes and the 150 mm upper arm and forearm are from the CAD parts; the placement of the guide, the joint ranges, the needle and the motor parameters are estimates.',
  h1: 50,          // shoulder axis above the floor
  upperArm: 150,   // shoulder axis to elbow axis
  forearm: 150,    // elbow centre to wrist axis
  flange: 36,       // wrist centre to the flange face (top of the J6 ring, flush with the wrist's output hub)
  ringFrame: -14.17, // the J6 ring's mesh frame below the flange face
  // Removable end-effector: the needle guide and needle (removed by default). Without it the tool
  // point is the flange frame's origin, the centre of the flange face.
  endEffector: { bodies: ['guide'] },
  platformName: 'Flange', // the readouts' name for the needle-carrying frame
  needle: {
    origin: [0, 0, 34.5], // needle tip at zero insertion (flange frame), end-effector mounted: the end of the guide's tube
    dir: [0, 0, 1],
    min: 0,
    max: 100,
  },
  joints: [
    { name: 'J1 yaw', unit: '°', min: -170, max: 170, step: STEP },
    { name: 'J2 shoulder', unit: '°', min: -100, max: 100, step: STEP },
    { name: 'J3 elbow', unit: '°', min: -135, max: 135, step: STEP },
    { name: 'J4 forearm roll', unit: '°', min: -170, max: 170, step: STEP },
    { name: 'J5 wrist', unit: '°', min: -120, max: 120, step: STEP },
    { name: 'J6 flange roll', unit: '°', min: -170, max: 170, step: STEP },
    { name: 'Insertion', unit: 'mm', min: 0, max: 100, step: 0.25 },
  ],
  home: [0, 0, 0, 0, 0, 0, 0],    // straight up, as in the CAD model, needle retracted
  ready: [0, 20, 70, 0, 0, 0, 0],  // arm bent forward, needle level along +x: placement and planning
  insertionTravel: 40,
  motors: { stepFrequency: 8 },
  biopsy: { gauge: '14G', diameter: 2.1 }, // needle only: no biopsy gun
  visual: {
    meshes: 'models/mamri385/',
    basePlateRadius: 120,
    footHeight: 0,
    basePlateThickness: 0,
    height: 600,
    parts: [
      { file: 'base', body: 'base', style: shade(0xcdbfae) },
      { file: 'j1', body: 'j1', style: shade(0xf2e4d4) },
      { file: 'j2', body: 'j2', style: shade(0xe3cdb8) },
      { file: 'j3', body: 'j3', style: shade(0xf5ebdf) },
      { file: 'j4', body: 'j4', style: shade(0xe8d2bd) },
      { file: 'j5', body: 'j5', style: shade(0xf0e2d6) },
      { file: 'j6', body: 'j6', style: shade(0xc9c9cf) },
      { file: 'guide', body: 'guide', style: PURPLE },
      { file: 'needle', body: 'needle', style: NEEDLE_STYLE },
    ],
  },
};

export function createMamri385() {
  return new ArmNeedleRobot(mamri385Config);
}
