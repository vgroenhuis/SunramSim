// Sunram 5: MRI-compatible 5-DOF serial biopsy robot, the successor of Sunram 4. Its cart motor runs
// on a curved rail around the vertical axis through the breast holder, so the first joint swings the
// robot around the breast; the cart itself slides sideways on that motor:
//   joint 1 (revolute) swing of the cart motor along the curved base rail (about the vertical z axis),
//   joint 2 (linear)   slide of the cart along the cart motor's y (a straight rack on the cart),
//   joint 3 (revolute) lifter, about an axis along the cart's y, driven along a curved rack,
//   joint 4 (revolute) platform, about a parallel axis on the lifter 62 mm further on,
//   joint 5 (linear)   needle holder sliding along the platform: needle insertion.
// With the slide, the needle's horizontal direction is free: the swing sets it and the slide puts
// the needle line through the target.
//
// Joint ranges: each motor may run until its centre reaches the end of its rack (so at least half
// of the motor still engages the rack), unless parts collide first (see README).
//
// Robot base frame (mm): origin on the floor under the cart motor's curved rack (J1, r = 260 mm) at zero
// swing, +z up, axes as in the CAD frame. The CAD frame has its origin on the floor on the swing axis
// (the centre of the breast holder), so the swing axis is at x = +260 in the base frame. CAD frame:
// +z up, +x along the needle at zero swing and pitch. Geometry from the SolidWorks model
// (Sunram5.STEP), in which the lifter and platform are at zero and the cart has swung 1.42°.
// The inner and outer needles are Sunram 7's, seated in the blue pistons (inner and outer base) as in
// Sunram 7's gun.
// PROVISIONAL: motor step sizes and frequency.

import { DEG } from '../core/la.js';
import { SerialNeedleRobot } from './serialRobot.js';
import { NEEDLE_STYLE } from './styles.js';

const CLEAR = { color: 0xdde5e8, roughness: 0.2 };
const FROSTED = { color: 0xf1f3f3, roughness: 0.6 };
const RESIN = { color: 0xebe5cf, roughness: 0.3 };
const BLUE = { color: 0x5ab4e6, roughness: 0.4 };

export const sunram5Config = {
  id: 'sunram5',
  name: 'Sunram 5',
  year: 2019,
  description: '5-DOF serial robot: a cart swinging on a curved rail around the breast and sliding sideways on it, two revolute joints driven along curved racks, and needle insertion.',
  provisional: true,
  provisionalNote: 'Geometry, joint ranges and gun strokes are from the CAD model (needles from Sunram 7); the motor parameters are estimates.',
  joint1: 'azimuth',
  slide: true,
  flip: ['slide', 'platform'], // slide positive to the right, platform positive = its motor moves up the rack
  // Joint axes at zero joint values (lines along y through these x-z points).
  baseOrigin: [-260, 0, 0], // robot base origin in the CAD frame: on the floor under the J1 rack
  axis1: [-292.02, 0, 25.2],
  axis2: [-230.02, 0, 25.2],
  needle: {
    origin: [-114.73, -25, 49.2], // inner needle tip (gun cocked) in the platform frame at zero insertion
    dir: [1, 0, 0],
    min: -37,
    max: 19,
  },
  joints: [
    // Swing: the cart motor's centre reaches the ends of the ±23.0° rack on the base (r = 260 mm).
    { name: 'Swing', unit: '°', min: -23.3, max: 22.8, step: 0.25 / 260 / DEG },
    // Slide (positive to the right): the cart motor's centre reaches the ends of the cart's 68 mm straight rack.
    { name: 'Slide', unit: 'mm', min: -33.5, max: 34.3, step: 0.25 },
    // Lifter: at 0° the lifter's rack meets the cart's rack at the top of the arch; at 57° the
    // lifter motor's centre reaches the end of the cart's curved rack.
    { name: 'Lifter', unit: '°', min: 0, max: 57, step: 0.25 / 62 / DEG },
    // Platform (positive: its motor moves up the lifter's rack, pitching the needle down): it
    // collides with the lifter beyond these angles (its rack would allow -14° to 60°).
    { name: 'Platform', unit: '°', min: 0, max: 43, step: 0.25 / 62 / DEG },
    // Insertion: forwards, the holder's front stop meets the platform at 19 mm (hard contact at
    // 19.2); backwards, the front end of the holder's rack reaches the centre of the platform's motor.
    { name: 'Insertion', unit: 'mm', min: -37, max: 19, step: 0.25 },
  ],
  home: [0, 0, 0, 0, 0], // lowest position: lifter and platform down, needle horizontal
  insertionTravel: 31,
  motors: { stepFrequency: 8 },
  // Two-stage pneumatic gun with Sunram 7's needles, each riding on its blue piston: the inner needle
  // (18 mm sample notch, 6 mm behind its tip) shoots forward by `throw`, then the outer needle
  // advances by `outerThrow`. Each piston has 21 mm between the rear and front walls of its chamber.
  biopsy: { gun: 'two-stage', gauge: '14G', diameter: 2.1, throw: 21, outerThrow: 21, tipLength: 6, notchLength: 18 },
  visual: {
    meshes: 'models/sunram5/',
    basePlateRadius: 300, // used to frame the camera (the robot stands ~260 mm from the swing axis)
    footHeight: 0,
    basePlateThickness: 0,
    // Frosted and clear printed parts, blue needle bases, light needle.
    parts: [
      { file: 'base', body: 'base', style: CLEAR },
      { file: 'cartMotor', body: 'cartMotor', style: RESIN },
      { file: 'cart', body: 'cart', style: RESIN },
      { file: 'lifter', body: 'lifter', style: FROSTED },
      { file: 'platform', body: 'platform', style: RESIN },
      { file: 'holder', body: 'holder', style: RESIN },
      { file: 'innerBase', body: 'needle', style: BLUE },
      { file: 'outerBase', body: 'outerNeedle', style: BLUE },
      { file: 'needle', body: 'needle', style: NEEDLE_STYLE },
      { file: 'outerNeedle', body: 'outerNeedle', style: NEEDLE_STYLE },
    ],
  },
};

export function createSunram5() {
  return new SerialNeedleRobot(sunram5Config);
}
