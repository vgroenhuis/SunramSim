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

import {
  add, sub, scale, normalize, mulMV, mulMM, I3, DEG,
} from '../core/la.js';

/** Pitch-up rotation (about -y) by `deg` degrees. */
export const pitch = (deg) => {
  const a = deg * DEG, c = Math.cos(a), s = Math.sin(a);
  return [[c, 0, -s], [0, 1, 0], [s, 0, c]];
};
const compose = (A, B) => ({ p: add(A.p, mulMV(A.R, B.p)), R: mulMM(A.R, B.R) });
/** Rotation by R about the point `pt`. */
const about = (pt, R) => ({ p: sub(pt, mulMV(R, pt)), R });

const RESIN = { color: 0xeedc8c, opacity: 0.72, roughness: 0.3 };
const CLEAR = { color: 0xe6f1f2, opacity: 0.5, roughness: 0.15 };
const STEEL = { color: 0x9aa0a6, metalness: 0.7, roughness: 0.3 };

export const sunram4Config = {
  id: 'sunram4',
  name: 'Sunram 4',
  year: 2018,
  description: '4-DOF serial robot: a cart on a rail, two revolute joints driven along curved racks, and needle insertion.',
  provisional: true,
  provisionalNote: 'Geometry and the revolute ranges are from the CAD model; the insertion range and motor parameters are estimates.',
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
      { file: 'needle', body: 'needle', style: STEEL },
    ],
  },
};

export class Sunram4Robot {
  constructor(cfg = sunram4Config) {
    this.cfg = cfg;
    this.joints = cfg.joints;
    this.needle = { ...cfg.needle, dir: normalize(cfg.needle.dir) };
    this.stepFrequency = cfg.motors.stepFrequency;
    this.homePlatform = this.platformPose(cfg.home);
  }

  get dof() { return 4; }
  get hasInsertionJoint() { return true; }
  get legCount() { return 4; }
  insertion(q) { return q[3]; }
  retracted(q) { return [q[0], q[1], q[2], this.needle.min]; }
  homeJoints() { return [...this.cfg.home]; }

  // ---- Forward kinematics -----------------------------------------------------------------------
  /** Body poses (base frame); bodies are in their zero-joint frames (see tools/export_sunram4_meshes.py). */
  bodyPoses(platform, q) {
    const c = q ? q[0] : 0;
    const cart = { p: [0, c, 0], R: I3() };
    const lifter = compose(cart, about(this.cfg.axis1, pitch(q ? q[1] : 0)));
    const plat = q ? compose(lifter, about(this.cfg.axis2, pitch(q[2]))) : platform;
    const holder = compose(plat, { p: [q ? q[3] : 0, 0, 0], R: I3() });
    return { cart, lifter, platform: plat, holder };
  }

  platformPose(q) { return this.bodyPoses(null, q).platform; }

  needleInBase(platform, d = 0) {
    const dir = mulMV(platform.R, this.needle.dir);
    const tip0 = add(platform.p, mulMV(platform.R, this.needle.origin));
    return { tip0, tip: add(tip0, scale(dir, d)), dir };
  }

  needleAt(platform, q) { return this.needleInBase(platform, q[3]); }

  fk(q) {
    const platform = this.platformPose(q);
    return { platform, ...this.needleInBase(platform, q[3]), ok: true, residual: 0 };
  }

  // ---- Limits ----------------------------------------------------------------------------------
  check(q, extra = []) {
    const violations = [...extra];
    let margin = Infinity;
    q.forEach((v, i) => {
      const j = this.joints[i];
      if (v < j.min - 1e-6) violations.push({ leg: i, type: 'joint-min', value: v });
      if (v > j.max + 1e-6) violations.push({ leg: i, type: 'joint-max', value: v });
      margin = Math.min(margin, Math.min(v - j.min, j.max - v) / (0.5 * (j.max - j.min)));
    });
    return { q, ok: violations.length === 0, violations, margin };
  }

  // ---- Inverse kinematics ------------------------------------------------------------------------
  /** Joints for a platform pose (only reachable if it is a pure pitch with the axis-2 point on its circle). */
  inverse(platform, q) {
    const R = platform.R;
    const phi = Math.atan2(R[2][0], R[0][0]) / DEG;
    const extra = [];
    if (Math.abs(R[1][1] - 1) > 1e-6) extra.push({ leg: 1, type: 'orientation', value: R[1][1] });
    const B = add(platform.p, mulMV(R, this.cfg.axis2)); // axis-2 point in base coordinates
    const A = this.cfg.axis1;
    const dx = B[0] - A[0], dz = B[2] - A[2];
    if (Math.abs(Math.hypot(dx, dz) - (this.cfg.axis2[0] - A[0])) > 1e-3) extra.push({ leg: 1, type: 'unreachable', value: Math.hypot(dx, dz) });
    const t1 = Math.atan2(dz, dx) / DEG;
    return this.check([B[1] - this.cfg.axis2[1], t1, phi - t1, q[3]], extra);
  }

  /**
   * Joints that put the needle tip at `tip` with the needle along R's x axis. The pitch comes from
   * R (any yaw or roll cannot be reached); joint 1 follows from the tip's y; for the remaining two
   * joints and the insertion there are up to two solutions, of which the reachable one closest to
   * the current joints is used.
   */
  ikTip(tip, R, q) {
    const dir = mulMV(R, [1, 0, 0]);
    const extra = Math.abs(dir[1]) > 1e-6 ? [{ leg: 0, type: 'direction', value: dir[1] }] : [];
    const phi = Math.atan2(dir[2], dir[0]) / DEG;
    const Rp = pitch(phi);
    const A = this.cfg.axis1, B0 = this.cfg.axis2, L = B0[0] - A[0];
    // Platform at pitch phi: tip = B + Rp (origin - B0) + d u, with B on the circle |B - A| = L.
    const u = mulMV(Rp, [1, 0, 0]);
    const off = mulMV(Rp, sub(this.needle.origin, B0));
    const w = sub(sub(tip, off), A); // = (B - A) + d u
    const wu = w[0] * u[0] + w[2] * u[2], ww = w[0] * w[0] + w[2] * w[2];
    const disc = wu * wu - ww + L * L;
    const c = tip[1] - this.needle.origin[1];
    if (disc < 0) return { ...this.check([c, q[1], q[2], q[3]], [...extra, { leg: 1, type: 'unreachable', value: disc }]), platform: this.platformPose(q) };
    const sols = [wu - Math.sqrt(disc), wu + Math.sqrt(disc)].map((d) => {
      const t1 = Math.atan2(w[2] - d * u[2], w[0] - d * u[0]) / DEG;
      return this.check([c, t1, phi - t1, d], extra);
    });
    const dist = (s) => s.q.reduce((a, v, i) => a + Math.abs(v - q[i]) / (this.joints[i].max - this.joints[i].min), 0);
    sols.sort((a, b) => (b.ok - a.ok) || (dist(a) - dist(b)));
    const best = sols[0];
    return { ...best, platform: this.platformPose(best.q) };
  }

  poseForTip(tip, R, q) { return this.ikTip(tip, R, q).platform; }

  orientationForDirection(dir) { return pitch(Math.atan2(dir[2], dir[0]) / DEG); }

  /**
   * Plan an insertion ending with the needle tip at `target` along `dir`. The platform holds still
   * while the insertion joint moves the needle along its axis by up to cfg.insertionTravel mm.
   */
  planNeedle(target, dir, { depth = null } = {}) {
    dir = normalize(dir);
    const R = this.orientationForDirection(dir);
    const fin = this.ikTip(target, R, this.homeJoints());
    const travel = depth ?? this.cfg.insertionTravel;
    const dRet = Math.max(this.needle.min, fin.q[3] - travel);
    const qRetracted = [fin.q[0], fin.q[1], fin.q[2], dRet];
    const ok = fin.ok && Math.abs(dir[1]) < 1e-6;
    return {
      ok, violations: fin.violations, margin: fin.margin, q: fin.q, qRetracted,
      insertPath: [qRetracted, fin.q], platform: fin.platform, depth: fin.q[3] - dRet, roll: 0, dir, target,
    };
  }

  quantize(q, home = this.homeJoints()) {
    return q.map((v, i) => home[i] + Math.round((v - home[i]) / this.joints[i].step) * this.joints[i].step);
  }
}

export function createSunram4() {
  return new Sunram4Robot(sunram4Config);
}

