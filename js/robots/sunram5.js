// Sunram 5: MRI-compatible 4-DOF serial biopsy robot, the successor of Sunram 4. Its cart runs on a
// curved rail around the vertical axis through the breast holder, so the first joint swings the
// robot around the breast instead of sliding it sideways:
//   joint 1 (revolute) swing of the cart along the curved base rail (about the vertical z axis),
//   joint 2 (revolute) lifter, about an axis along the cart's y, driven along a curved rack,
//   joint 3 (revolute) platform, about a parallel axis on the lifter 62 mm further on,
//   joint 4 (linear)   needle holder sliding along the platform: needle insertion.
// The needle runs 25 mm beside the swing axis, so it passes the breast's centre line at that offset.
//
// Robot base frame (mm): origin on the floor on the swing axis (the centre of the breast holder),
// +z up, +x along the needle at zero swing and pitch. Geometry from the SolidWorks model
// (Sunram5.STEP), in which the lifter and platform are at zero and the cart has swung 1.42°.
// The inner and outer needles are Sunram 7's, placed in the outer base as in Sunram 7's gun.
// PROVISIONAL: lifter range, insertion range, gun strokes, motor step sizes and frequency.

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
  description: '4-DOF serial robot: a cart swinging on a curved rail around the breast, two revolute joints driven along curved racks, and needle insertion.',
  provisional: true,
  provisionalNote: 'Geometry, the swing range and the platform range are from the CAD model (needles from Sunram 7); the lifter range, insertion range, gun strokes and motor parameters are estimates.',
  joint1: 'azimuth',
  // Joint axes at zero joint values (lines along y through these x-z points).
  axis1: [-292.02, 0, 25.2],
  axis2: [-230.02, 0, 25.2],
  needle: {
    origin: [-82.29, -25, 49.2], // inner needle tip in the platform frame at zero insertion
    dir: [1, 0, 0],
    min: 0,
    max: 40,
  },
  joints: [
    // Swing: the cart motor reaches the ends of the ±29.7° rail (rack pitch 0.25 mm at r = 260 mm).
    { name: 'Swing', unit: '°', min: -21.6, max: 22.1, step: 0.25 / 260 / DEG },
    { name: 'Lifter', unit: '°', min: 0, max: 45, step: 0.25 / 62 / DEG },
    // Platform: its guide channel reaches the ends of the lifter's curved rack.
    { name: 'Platform', unit: '°', min: -46.4, max: -0.2, step: 0.25 / 62 / DEG },
    { name: 'Insertion', unit: 'mm', min: 0, max: 40, step: 0.25 },
  ],
  home: [0, 22.5, -22.5, 0],
  insertionTravel: 40,
  motors: { stepFrequency: 8 },
  // Two-stage pneumatic gun with Sunram 7's needles: the inner needle (18 mm sample notch, 6 mm
  // behind its tip) shoots forward by `throw`, then the outer needle advances by `outerThrow`.
  biopsy: { gun: 'two-stage', gauge: '14G', diameter: 2.1, throw: 14, outerThrow: 20.8, tipLength: 6, notchLength: 18 },
  visual: {
    meshes: 'models/sunram5/',
    basePlateRadius: 300, // used to frame the camera (the robot stands ~260 mm from the swing axis)
    footHeight: 0,
    basePlateThickness: 0,
    // Frosted and clear printed parts, blue needle bases, light needle.
    parts: [
      { file: 'base', body: 'base', style: CLEAR },
      { file: 'cart', body: 'cart', style: RESIN },
      { file: 'lifter', body: 'lifter', style: FROSTED },
      { file: 'platform', body: 'platform', style: RESIN },
      { file: 'holder', body: 'holder', style: RESIN },
      { file: 'needleBases', body: 'holder', style: BLUE },
      { file: 'needle', body: 'needle', style: NEEDLE_STYLE },
      { file: 'outerNeedle', body: 'outerNeedle', style: NEEDLE_STYLE },
    ],
  },
};

export function createSunram5() {
  return new SerialNeedleRobot(sunram5Config);
}
