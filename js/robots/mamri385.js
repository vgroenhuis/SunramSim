// Mamri385: a 3D-printed, pneumatically driven six-axis arm (yaw, shoulder, elbow, forearm roll,
// wrist, flange roll) carrying an exchangeable needle end-effector (a needle guide or a motorized needle on a rack), with needle insertion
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
const MOUNT = { color: 0x8fb08a, roughness: 0.5 };  // motorized end-effector: mount and housing
const GREEN = { color: 0x2f5d34, roughness: 0.5 };  // its rack (the moving part)
const STEP = 0.5; // degrees per motor step (provisional)

export const mamri385Config = {
  id: 'mamri385',
  name: 'Mamri385',
  description: '6-DOF articulated arm (yaw, shoulder, elbow, forearm roll, wrist, flange roll) with exchangeable needle end-effectors (a needle guide, or a motorized needle on a rack) and needle insertion.',
  provisional: true,
  provisionalNote: 'Link meshes and the 150 mm upper arm and forearm are from the CAD parts; the placement of the guide, the rack travel, the joint ranges, the needle and the motor parameters are estimates.',
  h1: 50,          // shoulder axis above the floor
  upperArm: 150,   // shoulder axis to elbow axis
  forearm: 150,    // elbow centre to wrist axis
  flange: 36,       // wrist centre to the flange face (top of the J6 ring, flush with the wrist's output hub)
  ringFrame: -14.17, // the J6 ring's mesh frame below the flange face
  // Exchangeable end-effectors (none mounted by default). Without one the tool point is the flange
  // frame's origin, the centre of the flange face. Each gives the needle line in the flange frame:
  // the tip at zero insertion and the insertion direction; `bodies` are fixed to the flange.
  endEffectors: {
    guide: {
      label: 'Needle guide',
      bodies: ['guide'],
      needle: { origin: [0, 0, 34.5], dir: [0, 0, 1] }, // the end of the guide's tube, along the flange axis
    },
    motorized: {
      // Motorized needle end-effector (STEP): dovetail mount and rack housing as one part on the
      // flange, a rack carrying the needle sliding along the flange's +x.
      // PROVISIONAL: the rack's travel (100 mm, insertion 0 = rear stop), the needle (153 mm, tip at
      // the housing's bore exit when retracted).
      label: 'Motorized needle (rack)',
      bodies: ['eeMount'],
      needle: { origin: [30, 0, 43], dir: [1, 0, 0] }, // bore exit in the housing's front post
      ready: [0, 20, 70, 0, -90, 0, 0], // flange axis along -x, needle level along +x
    },
  },
  // End-effector pose sliders: the whole workspace (reach about 150 + 150 + 36 mm plus the tool
  // from the shoulder axis, 50 mm above the floor); angles from home, as the readouts.
  cartesian: { x: [-550, 550], y: [-550, 550], z: [-450, 650], roll: [-180, 180], pitch: [-90, 90], yaw: [-180, 180], from: 'home' },
  platformName: 'Flange', // the readouts' name for the needle-carrying frame
  needle: {
    origin: [0, 0, 0], // needle line (flange frame): set by the mounted end-effector
    dir: [0, 0, 1],
    min: 0,
    max: 100,
  },
  joints: [
    { name: 'J1 yaw', unit: '°', min: -170, max: 170, step: STEP },
    { name: 'J2 shoulder', unit: '°', min: -100, max: 100, step: STEP },
    { name: 'J3 elbow', unit: '°', min: -135, max: 135, step: STEP },
    { name: 'J4 forearm roll', unit: '°', min: -170, max: 170, step: STEP },
    { name: 'J5 wrist', unit: '°', min: -150, max: 150, step: STEP }, // bare flange clears J4 to ±180°; the motorized mount touches it at ±133°
    { name: 'J6 flange roll', unit: '°', min: -200, max: 200, step: STEP },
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
      { file: 'guide', body: 'guide', style: PURPLE, endEffector: 'guide' },
      { file: 'needle', body: 'needle', style: NEEDLE_STYLE, endEffector: 'guide' },
      { file: 'eeMount', body: 'eeMount', style: MOUNT, endEffector: 'motorized' },
      { file: 'eeRack', body: 'holder', style: GREEN, endEffector: 'motorized' },
      { file: 'eeNeedle', body: 'needle', style: NEEDLE_STYLE, endEffector: 'motorized' },
    ],
  },
};

export function createMamri385() {
  return new ArmNeedleRobot(mamri385Config);
}
