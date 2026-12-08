// Serial needle robots with the chain   joint 1 -> lifter -> platform -> needle insertion
// (Sunram 4, Sunram 5):
//   joint 1   'linear':  a cart slides along a straight rail (robot y)              (Sunram 4)
//             'azimuth': a cart runs on a curved rail around the vertical z axis   (Sunram 5)
//   joint 2   the lifter turns about an axis along the cart's y, driven along a curved rack,
//   joint 3   the platform turns about a parallel axis on the lifter,
//   joint 4   the needle holder slides along the platform: needle insertion.
// The needle stays perpendicular to the cart's y axis; joints 2 and 3 set its height and pitch.
// Angles are pitch-up positive (rotation about the cart's -y). Body meshes are stored in their
// zero-joint frames (see tools/export_sunram4_meshes.py and tools/export_sunram5_meshes.py).

import { add, sub, scale, normalize, mulMV, mulMM, transpose, I3, DEG } from '../core/la.js';

/** Pitch-up rotation (about -y) by `deg` degrees. */
export const pitch = (deg) => {
  const a = deg * DEG, c = Math.cos(a), s = Math.sin(a);
  return [[c, 0, -s], [0, 1, 0], [s, 0, c]];
};
/** Rotation about +z by `deg` degrees. */
const yaw = (deg) => {
  const a = deg * DEG, c = Math.cos(a), s = Math.sin(a);
  return [[c, -s, 0], [s, c, 0], [0, 0, 1]];
};
const compose = (A, B) => ({ p: add(A.p, mulMV(A.R, B.p)), R: mulMM(A.R, B.R) });
/** Rotation by R about the point `pt`. */
const about = (pt, R) => ({ p: sub(pt, mulMV(R, pt)), R });
const wrap = (deg) => ((deg + 540) % 360) - 180;

export class SerialNeedleRobot {
  constructor(cfg) {
    this.cfg = cfg;
    this.joints = cfg.joints;
    this.azimuth = cfg.joint1 === 'azimuth';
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

  /** Pose of the cart for joint 1. */
  cartPose(j1) {
    return this.azimuth ? { p: [0, 0, 0], R: yaw(j1) } : { p: [0, j1, 0], R: I3() };
  }

  // ---- Forward kinematics -----------------------------------------------------------------------
  bodyPoses(platform, q) {
    q = q || this.cfg.home;
    const cart = this.cartPose(q[0]);
    const lifter = compose(cart, about(this.cfg.axis1, pitch(q[1])));
    const plat = compose(lifter, about(this.cfg.axis2, pitch(q[2])));
    const holder = compose(plat, { p: [q[3], 0, 0], R: I3() });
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
  /** Joints for a platform pose (only reachable if it is a pure pitch, after joint 1, with the axis-2 point on its circle). */
  inverse(platform, q) {
    let { p, R } = platform;
    let j1;
    if (this.azimuth) {
      j1 = Math.atan2(R[1][0], R[0][0]) / DEG;
      const Rz = transpose(yaw(j1));
      p = mulMV(Rz, p);
      R = mulMM(Rz, R);
    }
    const extra = [];
    if (Math.abs(R[1][1] - 1) > 1e-6) extra.push({ leg: 1, type: 'orientation', value: R[1][1] });
    const phi = Math.atan2(R[2][0], R[0][0]) / DEG;
    const B = add(p, mulMV(R, this.cfg.axis2)); // axis-2 point in cart coordinates
    const A = this.cfg.axis1, L = this.cfg.axis2[0] - A[0];
    const dx = B[0] - A[0], dz = B[2] - A[2];
    if (Math.abs(Math.hypot(dx, dz) - L) > 1e-3) extra.push({ leg: 1, type: 'unreachable', value: Math.hypot(dx, dz) });
    const t1 = Math.atan2(dz, dx) / DEG;
    if (!this.azimuth) j1 = B[1] - this.cfg.axis2[1];
    return this.check([j1, t1, phi - t1, q[3]], extra);
  }

  /**
   * Joints that put the needle tip at `tip` with the needle's pitch taken from R's x axis. The
   * needle's direction about the vertical follows from joint 1: for a linear rail it is fixed (a
   * different yaw is reported as unreachable), on a curved rail joint 1 turns the cart until the
   * needle line passes the tip. For joints 2-4 there are up to two solutions; the reachable one
   * closest to the current joints is used.
   */
  ikTip(tip, R, q) {
    const dir = mulMV(R, [1, 0, 0]);
    const phi = Math.atan2(dir[2], Math.hypot(dir[0], dir[1])) / DEG;
    const o = this.needle.origin;
    let j1Options, extra = [];
    if (this.azimuth) {
      // Cart-frame y of the tip must equal the needle's sideways offset o[1].
      const rho = Math.hypot(tip[0], tip[1]), beta = Math.atan2(tip[1], tip[0]) / DEG;
      if (rho < Math.abs(o[1])) return { ...this.check(q, [{ leg: 0, type: 'unreachable', value: rho }]), platform: this.platformPose(q) };
      const a = Math.asin(o[1] / rho) / DEG;
      j1Options = [wrap(beta - a), wrap(beta - 180 + a)];
    } else {
      if (Math.abs(dir[1]) > 1e-6) extra = [{ leg: 0, type: 'direction', value: dir[1] }];
      j1Options = [tip[1] - o[1]];
    }
    const Rp = pitch(phi);
    const A = this.cfg.axis1, B0 = this.cfg.axis2, L = B0[0] - A[0];
    const u = mulMV(Rp, [1, 0, 0]);
    const off = mulMV(Rp, sub(o, B0));
    const sols = [];
    for (const j1 of j1Options) {
      const T = mulMV(transpose(this.cartPose(j1).R), sub(tip, this.cartPose(j1).p)); // tip in cart coordinates
      // Platform at pitch phi: T = B + Rp (o - B0) + d u, with B on the circle |B - A| = L (x-z plane).
      const w = sub(sub(T, off), A);
      const wu = w[0] * u[0] + w[2] * u[2], ww = w[0] * w[0] + w[2] * w[2];
      const disc = wu * wu - ww + L * L;
      if (disc < 0) continue;
      for (const d of [wu - Math.sqrt(disc), wu + Math.sqrt(disc)]) {
        const t1 = Math.atan2(w[2] - d * u[2], w[0] - d * u[0]) / DEG;
        sols.push(this.check([j1, t1, phi - t1, d], extra));
      }
    }
    if (!sols.length) return { ...this.check(q, [...extra, { leg: 1, type: 'unreachable', value: 0 }]), platform: this.platformPose(q) };
    const dist = (s) => s.q.reduce((acc, v, i) => acc + Math.abs(v - q[i]) / (this.joints[i].max - this.joints[i].min), 0);
    sols.sort((a, b) => (b.ok - a.ok) || (dist(a) - dist(b)));
    return { ...sols[0], platform: this.platformPose(sols[0].q) };
  }

  poseForTip(tip, R, q) { return this.ikTip(tip, R, q).platform; }

  orientationForDirection(dir) { return mulMM(yaw(Math.atan2(dir[1], dir[0]) / DEG), pitch(Math.atan2(dir[2], Math.hypot(dir[0], dir[1])) / DEG)); }

  /**
   * Plan an insertion ending with the needle tip at `target`, at the pitch of `dir`. The platform
   * holds still while the insertion joint moves the needle along its axis by up to
   * cfg.insertionTravel mm. On a curved rail the needle's direction about the vertical is set by
   * the robot; the returned `dir` is the needle direction actually used.
   */
  planNeedle(target, dir, { depth = null } = {}) {
    dir = normalize(dir);
    const fin = this.ikTip(target, this.orientationForDirection(dir), this.homeJoints());
    const travel = depth ?? this.cfg.insertionTravel;
    const dRet = Math.max(this.needle.min, fin.q[3] - travel);
    const qRetracted = [fin.q[0], fin.q[1], fin.q[2], dRet];
    return {
      ok: fin.ok, violations: fin.violations, margin: fin.margin, q: fin.q, qRetracted,
      insertPath: [qRetracted, fin.q], platform: fin.platform, depth: fin.q[3] - dRet, roll: 0,
      dir: this.fk(fin.q).dir, target,
    };
  }

  quantize(q, home = this.homeJoints()) {
    return q.map((v, i) => home[i] + Math.round((v - home[i]) / this.joints[i].step) * this.joints[i].step);
  }
}
