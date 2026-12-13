// Sunram 6: a 5-DOF serial biopsy robot that was only partly built: the optical-fibre position
// sensors in every axis made it too complex to assemble and maintain. Compared with Sunram 5 it adds
// a turntable, so the needle's direction about the vertical is free:
//   joint 1 (revolute) swing of the carrier along the curved base rail (about the vertical z axis),
//   joint 2 (revolute) turntable on the carrier (about a vertical axis 230 mm from the swing axis),
//   joint 3 (revolute) lifter, about an axis along the turntable's y,
//   joint 4 (revolute) platform, about a parallel axis on the lifter 70 mm further on,
//   joint 5 (linear)   needle holder sliding along the platform: needle insertion.
// The holder carries a pneumatic biopsy gun: the inner needle shoots first, then the outer needle.
//
// Robot base frame (mm): origin on the floor under the carrier's curved rack (J1, r = 280 mm) at zero
// swing, +z up, axes as in the CAD frame. The CAD frame has its origin on the floor on the swing axis
// (the centre of the breast holder), so the swing axis is at x = +280 in the base frame. CAD frame:
// +z up, +x along the needle at zero joints. Geometry from the SolidWorks model (Sunram6.STEP); the
// joint axes and the CAD pose's joint values follow from the relative placement of the parts.
// PROVISIONAL: lifter and platform ranges, motor parameters.

import { DEG } from '../core/la.js';
import { SerialNeedleRobot } from './serialRobot.js';
import { NEEDLE_STYLE } from './styles.js';

const GREY = { color: 0xc9ced3, roughness: 0.5 };
const RESIN = { color: 0xebe5cf, roughness: 0.3 };
const FROSTED = { color: 0xf1f3f3, roughness: 0.6 };
const BLUE = { color: 0x5ab4e6, roughness: 0.4 };

export const sunram6Config = {
  id: 'sunram6',
  name: 'Sunram 6',
  year: 2020,
  description: '5-DOF serial robot (partly built prototype): a carrier swinging on a curved rail, a turntable, a lifter and platform on curved racks, and needle insertion with a pneumatic biopsy gun.',
  provisional: true,
  provisionalNote: 'A prototype that was never finished. Geometry, the swing range and the needles are from the CAD model; the turntable and insertion ranges and the gun strokes are from the CAD model; the lifter and platform ranges and motor parameters are estimates.',
  joint1: 'azimuth',
  turntable: { axis: [-230, 0] },
  baseOrigin: [-280, 0, 0], // robot base origin in the CAD frame: on the floor under the J1 rack
  axis1: [-318, 0, 25.2],
  axis2: [-248, 0, 25.2],
  flip: ['platform'], // platform positive = its motor moves up the lifter's rack
  needle: { origin: [-236.1, -9.907, 37.386], dir: [1, 0, 0], min: -13.5, max: 147.5 }, // inner tip, gun cocked
  joints: [
    // Swing: the carrier's runners reach the ends of the curved rail.
    { name: 'Swing', unit: '°', min: -18.3, max: 15.3, step: 0.25 / 265 / DEG },
    // Turntable: beyond ±21.5° it hits the rack on the base.
    { name: 'Turntable', unit: '°', min: -21.5, max: 21.5, step: 0.25 / 110 / DEG },
    { name: 'Lifter', unit: '°', min: 0, max: 45, step: 0.25 / 70 / DEG },
    { name: 'Platform', unit: '°', min: 0, max: 45, step: 0.25 / 70 / DEG },
    // Insertion: the holder's motor runs along the platform's 161 mm rack until its centre reaches an end.
    { name: 'Insertion', unit: 'mm', min: -13.5, max: 147.5, step: 0.25 },
  ],
  home: [0, 0, 0, 0, -10], // lowest position: lifter and platform down, needle horizontal
  insertionTravel: 40,
  motors: { stepFrequency: 8 },
  // Two-stage gun: the inner needle (with the 18 mm sample notch, 6 mm behind its tip) shoots
  // forward by `throw`, then the outer needle advances by `outerThrow` to cut the sample. Each needle
  // rides on a blue piston with 21 mm between the rear and front walls of its chamber.
  biopsy: { gun: 'two-stage', gauge: '14G', diameter: 2.1, throw: 21, outerThrow: 21, tipLength: 6, notchLength: 18 },
  visual: {
    meshes: 'models/sunram6/',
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

export function createSunram6() {
  return new SerialNeedleRobot(sunram6Config);
}
