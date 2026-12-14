// Mamri385: a 3D-printed, pneumatically driven six-axis arm (yaw, shoulder, elbow, forearm roll,
// wrist, flange roll) carrying a needle guide, with needle insertion through the guide
// (kinematics in armRobot.js).
//
// Robot base frame (mm): origin on the floor at the centre of the pedestal, +z up, +x the
// direction in which the shoulder and elbow tilt the arm at zero yaw (the needle's direction at home).
// The parts come as STL files with offsets to their link frames (stl_offsets.json): each link frame
// sits at the centre of its housing, on the joint axes. Upper arm and forearm: 150 mm between their
// pivots (from the meshes).
// PROVISIONAL: the shoulder height (the shoulder housing resting on the pedestal), the flange's
// height above the wrist centre (the flange ring resting on the wrist's output), the guide on top of
// the flange ring, all joint ranges, the needle and its insertion range, the motor parameters.

import { ArmNeedleRobot } from './armRobot.js';
import { NEEDLE_STYLE } from './styles.js';

const RESIN = { color: 0xefe1d2, roughness: 0.45 };
const GREY = { color: 0xcfcfcf, roughness: 0.5 };
const PURPLE = { color: 0x7a4bc4, roughness: 0.45 };
const STEP = 0.5; // degrees per motor step (provisional)

export const mamri385Config = {
  id: 'mamri385',
  name: 'Mamri385',
  description: '6-DOF articulated arm (yaw, shoulder, elbow, forearm roll, wrist, flange roll) with a needle guide and needle insertion through it.',
  provisional: true,
  provisionalNote: 'Link meshes and the 150 mm upper arm and forearm are from the CAD parts; the shoulder and flange heights, the guide, the joint ranges, the needle and the motor parameters are estimates.',
  h1: 150,       // shoulder centre above the floor (shoulder housing resting on the pedestal)
  upperArm: 150, // shoulder axis to elbow axis
  forearm: 150,  // elbow centre to wrist axis
  flange: 56,    // wrist centre to the flange ring's frame (the ring resting on the wrist's output)
  guide: 14,     // flange frame to the needle guide's base (the guide on top of the ring)
  needle: {
    origin: [48.5, 0, 0], // needle tip at zero insertion (platform frame): the end of the guide's tube
    dir: [1, 0, 0],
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
  home: [0, 20, 70, 0, 0, 0, 0], // arm bent forward, needle horizontal along +x, retracted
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
      { file: 'base', body: 'base', style: RESIN },
      { file: 'j1', body: 'j1', style: RESIN },
      { file: 'j2', body: 'j2', style: RESIN },
      { file: 'j3', body: 'j3', style: RESIN },
      { file: 'j4', body: 'j4', style: RESIN },
      { file: 'j5', body: 'j5', style: RESIN },
      { file: 'j6', body: 'j6', style: GREY },
      { file: 'guide', body: 'guide', style: PURPLE },
      { file: 'needle', body: 'needle', style: NEEDLE_STYLE },
    ],
  },
};

export function createMamri385() {
  return new ArmNeedleRobot(mamri385Config);
}
