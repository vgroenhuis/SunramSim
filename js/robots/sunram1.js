// Sunram 1: MRI-compatible 7-DOF breast biopsy robot. A hexapod of six pneumatic linear
// stepper motors (each pivoting in a ball joint on the base, its rack ending in a ball joint under
// the platform) plus a seventh stepper on the platform that drives the biopsy needle forward.
//
// Robot base frame (mm): origin = centre of the top surface of the base plate, +z up, +x along the
// needle at home (as for every Sunram). That is the base plate drawing
// (Delrin_6mm_base_plate_round.cdr) and the STEP frame model turned 180° about z.
//
// Sources:
//   - Base ball joints: the six Ø46 housing holes of the base plate drawing (r = 100 mm, every 60°)
//     and the SolidWorks frame model (Stormram1_frame_step.STEP), which agree exactly. Ball centre
//     height above the plate and the 10° tilted cups are taken from the STEP model.
//   - Leg hardware (rack 130.1 mm, rack end 11.1 mm below the platform ball, motor 34–64 mm from the
//     base ball, R20 / R7.5 balls), the 100 × 150 × 6 mm platform grid and the leg-to-platform
//     connectivity: STEP model.
// PROVISIONAL (to be confirmed): platform ball positions (the STEP mounts are known to be wrong),
// home pose, stroke limits, ball-joint angle limits, needle axis and motor step size/frequency.

import { DEG, rotZ, mulMV, sub, normalize } from '../core/la.js';
import { HexapodNeedleRobot } from './hexapodRobot.js';
import { SUNRAM1_BASE_PLATE } from './sunram1BasePlate.js';
import { SUNRAM1_PLATFORM_PLATE } from './sunram1PlatformPlate.js';

// The drawing / STEP frame -> robot base frame: 180° about z, so that +x points along the needle.
const DRAWING_TO_BASE = 180;
const fromDrawing = ([x, y, ...rest]) => {
  const c = Math.cos(DRAWING_TO_BASE * DEG), s = Math.sin(DRAWING_TO_BASE * DEG);
  return [+(c * x - s * y).toFixed(4), +(s * x + c * y).toFixed(4), ...rest];
};
const BASE_PLATE = {
  ...SUNRAM1_BASE_PLATE,
  outline: SUNRAM1_BASE_PLATE.outline.map(fromDrawing),
  circles: SUNRAM1_BASE_PLATE.circles.map(fromDrawing),
  slots: SUNRAM1_BASE_PLATE.slots.map((poly) => poly.map(fromDrawing)),
};

const BASE_BALL_Z = 1.0; // base ball centres above the plate top (STEP model; plate is 10 mm there)

// Base ball centres, in leg order. Leg i drives motor i + 1 of the physical robot (the STEP model
// numbers the legs differently).
// Motors 1-6 run clockwise seen from above. Drawing angles -150, 150, 90, 30, -30, -90, turned to
// the base frame: 30, -30, -90, -150, 150, 90.
const BASE_JOINTS = [-150, 150, 90, 30, -30, -90].map((a) => a + DRAWING_TO_BASE).map((a) => [
  100 * Math.cos(a * DEG), 100 * Math.sin(a * DEG), BASE_BALL_Z,
]);

// Platform: the three-armed laser-cut plate of "Oct27_Delrin_6mm.cdr" (js/robots/sunram1PlatformPlate.js).
// Frame: origin at the centre of the arms on the plate underside, +x along the stem arm, +z up.
// Each arm carries a pair of ball mounts on its hole grid; from photos of the robot the pair sits
// close together a row in from the arm tip (provisional: which holes exactly is not documented).
const ARM_BALL_R = 120;    // mm from the plate centre along the arm
const ARM_BALL_HALF = 15;  // half the spacing of the pair, across the arm
const PLATFORM_BALL_Z = -16.5;
const armBall = (armDeg, side) => {
  const a = armDeg * DEG, s = side * ARM_BALL_HALF;
  return [ARM_BALL_R * Math.cos(a) - s * Math.sin(a), ARM_BALL_R * Math.sin(a) + s * Math.cos(a), PLATFORM_BALL_Z];
};
// Legs 1-2 go to the stem arm, 3-4 and 5-6 to the wings; each leg takes the nearer ball of its pair.
const PLATFORM_JOINTS = [
  armBall(0, 1), armBall(0, -1), armBall(-120, 1), armBall(-120, -1), armBall(120, 1), armBall(120, -1),
];

// Home: platform level with all six legs at the same length (mid-stroke), each arm above the
// base-ball pair of its legs, the stem arm (and the needle) pointing to +x.
const HOME_YAW = 0;
const LEG_MIN = 75, LEG_MAX = 225;
const HOME_LEG = (LEG_MIN + LEG_MAX) / 2;

const CUP_TILT = 10; // base cups are tilted 10° from vertical (STEP model)

export const sunram1Config = (() => {
  const R = rotZ(HOME_YAW * DEG);
  // The layout is 3-fold symmetric, so with the plate centred and level every leg has the same
  // horizontal run; pick the height that makes them HOME_LEG long.
  const b0 = BASE_JOINTS[0], p0 = mulMV(R, PLATFORM_JOINTS[0]);
  const run = Math.hypot(p0[0] - b0[0], p0[1] - b0[1]);
  const homeP = [0, 0, b0[2] + Math.sqrt(HOME_LEG ** 2 - run ** 2) - PLATFORM_BALL_Z];
  // Tilt each base cup towards its leg's home direction.
  const cupAxes = BASE_JOINTS.map((b, i) => {
    const P = sub([...mulMV(R, PLATFORM_JOINTS[i])].map((v, k) => v + homeP[k]), b);
    const az = Math.atan2(P[1], P[0]);
    const t = CUP_TILT * DEG;
    return normalize([Math.sin(t) * Math.cos(az), Math.sin(t) * Math.sin(az), Math.cos(t)]);
  });
  return {
    id: 'sunram1',
    name: 'Sunram 1',
    year: 2016,
    description: '7-DOF hexapod with needle insertion, actuated by seven pneumatic linear stepper motors.',
    provisional: true,
    provisionalNote: 'Base and platform plates are from the laser-cutting drawings; which platform holes carry the balls, stroke limits and the needle axis are still provisional.',
    hexapod: {
      baseJoints: BASE_JOINTS,
      platformJoints: PLATFORM_JOINTS,
      // LEG_MIN: the platform ball just clears the motor top (motor top at 62.8 mm, rack end
      // 11.1 mm below the ball centre). LEG_MAX: the lower rack end stays 5 mm past the pinion
      // (motor centre) with the lengthened 170 mm rack: 11.1 + 170 + 48.8 - 5 = 225 mm.
      legMin: LEG_MIN,
      legMax: LEG_MAX,
      baseJointAxes: cupAxes,
      platformJointAxes: PLATFORM_JOINTS.map(() => [0, 0, -1]),
      baseJointMaxAngle: 40,
      platformJointMaxAngle: 50,
    },
    homePlatform: { p: homeP, R },
    needle: {
      origin: [150, 0, 72.5], // needle tip at zero insertion, platform frame: 52.5 mm above the rail (back holder STEP)
      dir: [1, 0, 0],
      min: -60,          // retracts 60 mm behind the zero position
      home: 0,
      max: 140,           // insertion travel (mm), doubled from the original 70 mm stage
    },
    motors: {
      legStep: 0.25,          // mm per step (assumed)
      insertionStep: 0.25,
      stepFrequency: 8,       // Hz, limited by ~5 m pneumatic tubes (assumed)
    },
    biopsy: { diameter: 5 }, // needle only (about 5 mm; the hole mount's needle hole is 4.5-5 mm): no biopsy gun (yet)
    visual: {
      basePlate: BASE_PLATE,
      basePlateRadius: 133,
      basePlateThickness: 6,
      footHeight: 120,
      feet: { azimuths: [180, 300, 60], radius: 80, width: 50, thickness: 6, height: 120 },
      platformPlate: SUNRAM1_PLATFORM_PLATE,
      platformThickness: 6,
      baseBallRadius: 20,
      baseCupRadius: 23,
      platformBallRadius: 7.5,
      platformCupRadius: 10.5,
      motorSize: [80, 40, 28], // across, across, along leg
      motorOffset: 48.8,       // motor body centre from base ball centre, along the leg
      motorRackOffset: 20,     // motor body centre outward of the rack, along its long axis (from photos)
      rackLength: 170,         // lengthened from the 130.1 mm STEP rack for more stroke
      rackTopOffset: 11.1,     // rack end below the platform ball centre, along the leg
      rackSection: [4.1, 12.5],
      gunLength: 150,
      gunRadius: 6.4,          // needle handle, 12.8 mm across: fits inside the back holder's socket (18.8 mm outside, 12.8 mm inside)
      // Back holder + biopsy hole mount (STEP), in the needle frame: tools/export_sunram1_needle_parts.py
      needleHolderMesh: 'models/sunram1/needleHolder.stl',
    },
    // Optional CAD meshes (STL/GLB) per body, exported in the CAD assembly frame at the home
    // configuration. `cadToBase` maps CAD assembly coordinates to the robot base frame.
    cad: {
      cadToBase: { p: [0, 0, 0], R: rotZ(DRAWING_TO_BASE * DEG) }, // STEP frame model -> base
      parts: {},
    },
  };
})();

export function createSunram1() {
  return new HexapodNeedleRobot(sunram1Config);
}
