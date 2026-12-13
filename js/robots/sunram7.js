// Sunram 7: the most recent 5-DOF serial biopsy robot. Like Sunram 6 it has a turntable (driven
// by a cycloid gear) on top of Sunram 5's swinging cart, so the needle's direction about the vertical
// is free:
//   joint 1 (revolute) swing of the cart along the curved base rail (about the vertical z axis),
//   joint 2 (revolute) turntable on the carrier (about a vertical axis 228 mm from the swing axis),
//   joint 3 (revolute) lifter, about an axis along the turntable's y,
//   joint 4 (revolute) platform, about a parallel axis on the lifter 60 mm further on,
//   joint 5 (linear)   needle holder sliding along the platform: needle insertion.
// The holder carries a pneumatic biopsy gun: the inner needle shoots first, then the outer needle.
//
// Robot base frame (mm): origin on the floor under the carrier's curved rack (J1, r = 264 mm) at zero
// swing, +z up, axes as in the CAD frame. The CAD frame has its origin on the floor on the swing axis
// (the centre of the breast holder), so the swing axis is at x = +264 in the base frame. CAD frame:
// +z up, +x along the needle at zero joints. Geometry from the SolidWorks model (S7_Assembly.STEP); the
// joint axes and the CAD pose's joint values follow from the relative placement of the parts.
// PROVISIONAL: turntable, lifter, platform and insertion ranges, motor parameters.

import { DEG } from '../core/la.js';
import { SerialNeedleRobot } from './serialRobot.js';
import { NEEDLE_STYLE } from './styles.js';

const GREY = { color: 0xc9ced3, roughness: 0.5 };
const RESIN = { color: 0xebe5cf, roughness: 0.3 };
const FROSTED = { color: 0xf1f3f3, roughness: 0.6 };
const BLUE = { color: 0x5ab4e6, roughness: 0.4 };

export const sunram7Config = {
  id: 'sunram7',
  name: 'Sunram 7',
  year: 2021,
  description: '5-DOF serial robot: a cart swinging on a curved rail, a turntable, a lifter and platform on curved racks, and needle insertion with a pneumatic biopsy gun.',
  provisional: true,
  provisionalNote: 'Geometry, the swing range and the needles are from the CAD model; the gun strokes too; the other joint ranges and motor parameters are estimates.',
  joint1: 'azimuth',
  flip: ['platform'], // platform positive = its motor moves up the lifter's rack
  turntable: { axis: [-228, 0] },
  baseOrigin: [-264, 0, 0], // robot base origin in the CAD frame: on the floor under the J1 rack
  axis1: [-298, 0, 30.25],
  axis2: [-238, 0, 30.25],
  needle: { origin: [-114.0, -13.507, 44.736], dir: [1, 0, 0], min: -110, max: 20 }, // inner tip, gun cocked
  joints: [
    // Swing: the carrier's runners reach the ends of the curved rail.
    { name: 'Swing', unit: '°', min: -13.35, max: 13.35, step: 0.25 / 265 / DEG },
    { name: 'Turntable', unit: '°', min: -30, max: 30, step: 0.25 / 110 / DEG },
    { name: 'Lifter', unit: '°', min: 0, max: 60, step: 0.25 / 60 / DEG },
    { name: 'Platform', unit: '°', min: 0, max: 60, step: 0.25 / 60 / DEG },
    // Insertion: on the real robot the holder can move back to -110 mm (80 mm beyond the earlier estimate).
    { name: 'Insertion', unit: 'mm', min: -110, max: 20, step: 0.25 },
  ],
  home: [0, 0, 0, 0, -30], // lowest position: lifter and platform down, needle horizontal
  insertionTravel: 40,
  motors: { stepFrequency: 8 },
  // Two-stage gun: the inner needle (with the 18 mm sample notch, 6 mm behind its tip) shoots
  // forward by `throw`, then the outer needle advances by `outerThrow` to cut the sample. Each needle
  // rides on a blue piston with 21 mm between the rear and front walls of its chamber.
  biopsy: { gun: 'two-stage', gauge: '14G', diameter: 2.1, throw: 21, outerThrow: 21, tipLength: 6, notchLength: 18 },
  visual: {
    meshes: 'models/sunram7/',
    basePlateRadius: 320,
    footHeight: 0,
    basePlateThickness: 0,
    parts: [
      { file: 'base', body: 'base', style: GREY },
      { file: 'cart', body: 'cart', style: RESIN },
      { file: 'turntable', body: 'turntable', style: FROSTED },
      { file: 'lifter', body: 'lifter', style: RESIN },
      { file: 'platform', body: 'platform', style: FROSTED },
      { file: 'holder', body: 'holder', style: RESIN },
      { file: 'gunsRear', body: 'needle', style: BLUE },
      { file: 'guns', body: 'outerNeedle', style: BLUE },
      { file: 'needle', body: 'needle', style: NEEDLE_STYLE },
      { file: 'outerNeedle', body: 'outerNeedle', style: NEEDLE_STYLE },
    ],
  },
};

export function createSunram7() {
  return new SerialNeedleRobot(sunram7Config);
}
