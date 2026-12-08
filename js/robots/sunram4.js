// Sunram 4: MRI-compatible 4-DOF serial biopsy robot, 3D-printed in clear resin.
//   joint 1 (linear)   a cart slides along the base rail (robot y),
//   joint 2 (revolute) a lifter turns about an axis along y on the cart, driven along a curved rack,
//   joint 3 (revolute) the platform turns about a parallel axis on the lifter, 50 mm further on,
//                      driven along a second curved rack,
//   joint 4 (linear)   the needle holder slides along the platform: needle insertion.
// The needle therefore always stays perpendicular to the rail; joints 2 and 3 set its height and
// elevation (pitch), joint 1 its sideways position.
//
// Robot base frame (mm): origin on the floor under the middle of the rail, +z up, +x along the
// needle at zero pitch, +y along the rail. Angles are pitch-up positive (rotation about -y).
// Geometry from the SolidWorks model (Stormram4.STEP); joint ranges of the two revolute joints are
// where each motor's guide channel reaches the end of its 80° curved rack.
// PROVISIONAL: insertion range, motor step sizes and frequency, biopsy needle dimensions.

import { DEG } from '../core/la.js';
import { SerialNeedleRobot, pitch } from './serialRobot.js';
import { NEEDLE_STYLE } from './styles.js';

export { pitch };

const RESIN = { color: 0xeedc8c, roughness: 0.3 };
const CLEAR = { color: 0xdfeaec, roughness: 0.15 };

export const sunram4Config = {
  id: 'sunram4',
  name: 'Sunram 4',
  year: 2018,
  description: '4-DOF serial robot: a cart on a rail, two revolute joints driven along curved racks, and needle insertion.',
  provisional: true,
  provisionalNote: 'Geometry and the revolute ranges are from the CAD model; the insertion range and motor parameters are estimates.',
  joint1: 'linear',
  // Joint axes at zero joint values (lines along y through these x-z points).
  axis1: [-27.5, 0, 23.2],
  axis2: [22.5, 0, 23.2],
  needle: {
    origin: [63.44, -22.5, 41.27], // needle tip in the platform frame at zero insertion
    dir: [1, 0, 0],
    min: 0,
    max: 75,
  },
  joints: [
    { name: 'Cart', unit: 'mm', min: -84, max: 82, step: 0.25 },
    { name: 'Lifter', unit: '°', min: 0.4, max: 42.9, step: 0.25 / 50 / DEG },
    { name: 'Platform', unit: '°', min: -43.0, max: -0.4, step: 0.25 / 50 / DEG },
    { name: 'Insertion', unit: 'mm', min: 0, max: 75, step: 0.25 },
  ],
  home: [22.5, 21.6, -21.6, 0], // needle centred over the rail and horizontal, both racks mid-range
  insertionTravel: 40,         // longest insertion the planner uses (mm)
  motors: { stepFrequency: 8 },
  biopsy: { gauge: '14G', diameter: 2.1, throw: 22, tipLength: 5, notchLength: 18 },
  visual: {
    meshes: 'models/sunram4/',
    basePlateRadius: 100, // used to frame the camera
    footHeight: 0,
    basePlateThickness: 0,
    // Clear amber resin printed parts, clear acrylic base and racks, steel needle.
    parts: [
      { file: 'basePlate', body: 'base', style: CLEAR },
      { file: 'baseRail', body: 'base', style: CLEAR },
      { file: 'cart', body: 'cart', style: RESIN },
      { file: 'cartRack', body: 'cart', style: CLEAR },
      { file: 'lifter', body: 'lifter', style: RESIN },
      { file: 'lifterRack', body: 'lifter', style: CLEAR },
      { file: 'platform', body: 'platform', style: RESIN },
      { file: 'holderRack', body: 'holder', style: CLEAR },
      { file: 'holder', body: 'holder', style: RESIN },
      { file: 'needle', body: 'needle', style: NEEDLE_STYLE },
    ],
  },
};

export function createSunram4() {
  return new SerialNeedleRobot(sunram4Config);
}
