// Mamri457: a 3D-printed, pneumatically driven five-axis arm on a geared turntable (yaw, shoulder,
// elbow, wrist, flange roll) carrying an exchangeable needle end-effector (the Mamri385's needle guide
// or motorized needle, which fit its flange), with needle insertion (kinematics in arm5Robot.js).
//
// Robot base frame (mm): origin on the floor at the turntable's axis, +z up, +x the direction in which
// the shoulder, elbow and wrist tilt the arm at zero yaw; the turntable's motor is on the +y side.
// From the parts (MamriSTL repository and MamriGearedTurntable.STEP, tools/export_mamri457_meshes.py):
// the turntable's disc top is 30 mm above the floor and the arm base's plate (41 mm below the shoulder
// axis) sits on it, so the shoulder axis is 71 mm above the floor; 150 mm between the pivots of link 1
// and of link 2; the flange face is 86 mm above the wrist axis: 71 + 150 + 150 + 86 = 457 mm at home.
// The flange has the Mamri385's 8 holes at r = 25 mm, so its end-effectors fit.
// PROVISIONAL: J1 and J5 ranges and the upper limits of J2 and J3, the needle and its insertion range, the motor parameters.

import { Arm5NeedleRobot } from './arm5Robot.js';
import { NEEDLE_STYLE } from './styles.js';

// Colours: black turntable housing, grey top ring and white disc, white motor on a yellow plate, blue
// arm base and wrist, dark grey link 1, dark blue link 2, white flange.
const mat = (color, roughness = 0.5) => ({ color, roughness });
const BLACK = mat(0x2e2f33), WHITE = mat(0xeeeeea), BLUE = mat(0x2456c8, 0.45), BLUE2 = mat(0x2a62d8, 0.45);
const GRAY = mat(0x9a9ca1), DARKGRAY = mat(0x5f6166), DARKBLUE = mat(0x1b2f6b, 0.45);
const YELLOW = mat(0xf2c21b), PURPLE = mat(0x7a4bc4, 0.45), MOUNT = mat(0x8fb08a), GREEN = mat(0x2f5d34);
const STEP = 0.5; // degrees per motor step (provisional)
const EE = '../mamri385/'; // the end-effectors' meshes (shared with the Mamri385)

export const mamri457Config = {
  id: 'mamri457',
  name: 'Mamri457',
  description: '5-DOF articulated arm on a geared turntable (yaw, shoulder, elbow, wrist, flange roll) with exchangeable needle end-effectors (a needle guide, or a motorized needle on a rack) and needle insertion.',
  provisional: true,
  provisionalNote: 'Link meshes, link lengths and the turntable are from the CAD parts; the joint ranges, the needle and the motor parameters are estimates.',
  h1: 71,          // shoulder axis above the floor
  upperArm: 150,   // shoulder axis to elbow axis
  forearm: 150,    // elbow axis to wrist axis
  flange: 86,      // wrist axis to the flange face
  endEffectors: {
    guide: {
      label: 'Needle guide',
      bodies: ['guide'],
      needle: { origin: [0, 0, 34.5], dir: [0, 0, 1] },
    },
    motorized: {
      label: 'Motorized needle (rack)',
      bodies: ['eeMount'],
      needle: { origin: [30, 0, 43], dir: [1, 0, 0] },
      ready: [0, 10, 60, -70, 0, 0], // flange facing up, needle level along +x
    },
  },
  // With five axes only a needle across the roll axis reaches every needle line: mounted by default.
  defaultEndEffector: 'motorized',
  cartesian: { x: [-550, 550], y: [-550, 550], z: [-450, 650], roll: [-180, 180], pitch: [-90, 90], yaw: [-180, 180], from: 'home' },
  platformName: 'Flange',
  needle: { origin: [0, 0, 0], dir: [0, 0, 1], min: 0, max: 100 },
  joints: [
    { name: 'J1 yaw', unit: '°', min: -170, max: 170, step: STEP },
    { name: 'J2 shoulder', unit: '°', min: 0, max: 100, step: STEP }, // cannot tilt backwards (construction)
    { name: 'J3 elbow', unit: '°', min: -40, max: 135, step: STEP },
    { name: 'J4 wrist', unit: '°', min: -72, max: 95, step: STEP },
    { name: 'J5 flange roll', unit: '°', min: -200, max: 200, step: STEP },
    { name: 'Insertion', unit: 'mm', min: 0, max: 100, step: 0.25 },
  ],
  home: [0, 0, 0, 0, 0, 0],      // straight up, needle retracted
  ready: [0, 20, 70, 0, 0, 0],   // arm bent forward, flange axis level along +x
  insertionTravel: 40,
  motors: { stepFrequency: 8 },
  biopsy: { gauge: '14G', diameter: 2.1 },
  visual: {
    meshes: 'models/mamri457/',
    basePlateRadius: 130,
    footHeight: 0,
    basePlateThickness: 0,
    height: 650,
    parts: [
      { file: 'ttHousing', body: 'base', style: BLACK },
      { file: 'ttRing', body: 'base', style: GRAY },
      { file: 'ttDisc', body: 'turntable', style: WHITE },
      { file: 'ttMotor', body: 'turntable', style: WHITE },
      { file: 'ttGear', body: 'turntable', style: YELLOW },
      { file: 'base', body: 'j1', style: BLUE },
      { file: 'link1', body: 'j2', style: DARKGRAY },
      { file: 'link2', body: 'j3', style: DARKBLUE },
      { file: 'link3', body: 'j4', style: BLUE2 },
      { file: 'flange', body: 'j5', style: WHITE },
      { file: `${EE}guide`, body: 'guide', style: PURPLE, endEffector: 'guide' },
      { file: `${EE}needle`, body: 'needle', style: NEEDLE_STYLE, endEffector: 'guide' },
      { file: `${EE}eeMount`, body: 'eeMount', style: MOUNT, endEffector: 'motorized' },
      { file: `${EE}eeRack`, body: 'holder', style: GREEN, endEffector: 'motorized' },
      { file: `${EE}eeNeedle`, body: 'needle', style: NEEDLE_STYLE, endEffector: 'motorized' },
    ],
  },
};

export function createMamri457() {
  return new Arm5NeedleRobot(mamri457Config);
}
