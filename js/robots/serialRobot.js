// Serial needle robots with the chain  cart -> [slide] -> [turntable] -> lifter -> platform -> needle insertion
// (Sunram 4-7):
//   cart       'linear':  slides along a straight rail (robot y)                    (Sunram 4)
//              'azimuth': runs on a curved rail around the vertical z axis          (Sunram 5-7)
//   slide      optional (cfg.slide): the cart body slides sideways (along the y of the
//              cart on the rail)                                                    (Sunram 5)
//   turntable  optional (cfg.turntable): turns about a vertical axis on the cart    (Sunram 6, 7)
//   lifter     turns about an axis along the cart's y, driven along a curved rack,
//   platform   turns about a parallel axis on the lifter,
//   insertion  the needle holder slides along the platform.
// Joint vector q = [cart, (slide,) (turntable,) lifter, platform, insertion].
// The needle stays perpendicular to the cart's y axis; joints 2 and 3 set its height and pitch.
// Angles are pitch-up positive (rotation about the cart's -y). cfg.flip lists joints ('slide',
// 'platform') whose displayed value has the opposite sign, so that positive is to the right (slide)
// or moves the platform's motor up its rack (platform). Body meshes are stored in their
// zero-joint frames (see tools/export_sunram4_meshes.py and tools/export_sunram5_meshes.py).
// The geometry (joint axes, meshes) is given in the CAD frame; cfg.baseOrigin (a point in the CAD
// frame, default its origin) is where the robot base frame sits, with the same axes. Every pose the
// robot reports or takes (bodyPoses, platform, needle, IK targets) is in the robot base frame.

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
    this.turntable = cfg.turntable || null;
    this.slide = !!cfg.slide;
    const s = this.slide ? 1 : 0, t = this.turntable ? 1 : 0;
    this.ix = { cart: 0, slide: s ? 1 : -1, turn: t ? 1 + s : -1, lift: 1 + s + t, plat: 2 + s + t, ins: 3 + s + t };
    const flip = new Set(cfg.flip || []);
    this.sgn = { slide: flip.has('slide') ? -1 : 1, plat: flip.has('platform') ? -1 : 1 };
    this.needle = { ...cfg.needle, dir: normalize(cfg.needle.dir) };
    this.baseOrigin = cfg.baseOrigin || [0, 0, 0];
    this.stepFrequency = cfg.motors.stepFrequency;
    this.homePlatform = this.platformPose(cfg.home);
  }

  get dof() { return this.joints.length; }
  get hasInsertionJoint() { return true; }
  get legCount() { return this.joints.length; }
  /** ikTip reaches the tip with the insertion joint too (the robot places a needle line). */
  get tipUsesInsertion() { return true; }
  insertion(q) { return q[this.ix.ins]; }
  retracted(q) { const r = [...q]; r[this.ix.ins] = this.needle.min; return r; }
  homeJoints() { return [...this.cfg.home]; }

  /** Pose of the cart for joint 1. */
  cartPose(j1) {
    return this.azimuth ? { p: [0, 0, 0], R: yaw(j1) } : { p: [0, j1, 0], R: I3() };
  }

  // ---- Forward kinematics -----------------------------------------------------------------------
  /** Pose of the cart body: the cart on the rail, moved by the slide when there is one. */
  slidePose(q) {
    const cart = this.cartPose(q[0]);
    return this.slide ? compose(cart, { p: [0, this.sgn.slide * q[this.ix.slide], 0], R: I3() }) : cart;
  }

  /** Pose of the turntable (or the cart body when there is none). */
  turntablePose(q) {
    const cart = this.slidePose(q);
    if (!this.turntable) return cart;
    const [cx, cy] = this.turntable.axis;
    return compose(cart, about([cx, cy, 0], yaw(q[this.ix.turn])));
  }

  /** Body poses in the robot base frame. */
  bodyPoses(platform, q) {
    const out = {};
    for (const [k, T] of Object.entries(this.cadPoses(q))) out[k] = { p: sub(T.p, this.baseOrigin), R: T.R };
    return out;
  }

  /** Body poses in the CAD frame. */
  cadPoses(q) {
    q = q || this.cfg.home;
    const { lift, plat: ip, ins } = this.ix;
    const turn = this.turntablePose(q);
    const lifter = compose(turn, about(this.cfg.axis1, pitch(q[lift])));
    const plat = compose(lifter, about(this.cfg.axis2, pitch(this.sgn.plat * q[ip])));
    const holder = compose(plat, { p: [q[ins], 0, 0], R: I3() });
    const poses = { cart: this.slidePose(q), lifter, platform: plat, holder };
    if (this.slide) poses.cartMotor = this.cartPose(q[0]);
    if (this.turntable) poses.turntable = turn;
    return poses;
  }

  platformPose(q) { return this.bodyPoses(null, q).platform; }

  needleInBase(platform, d = 0) {
    const dir = mulMV(platform.R, this.needle.dir);
    const tip0 = add(platform.p, mulMV(platform.R, this.needle.origin));
    return { tip0, tip: add(tip0, scale(dir, d)), dir };
  }

  needleAt(platform, q) { return this.needleInBase(platform, q[this.ix.ins]); }

  fk(q) {
    const platform = this.platformPose(q);
    return { platform, ...this.needleInBase(platform, q[this.ix.ins]), ok: true, residual: 0 };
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
    // Platform limit that depends on the lifter angle (parts collide at low lifter angles):
    // cfg.platformMaxByLifter = [[lifter, platformMax], ...], linear in between, flat outside.
    const tab = this.cfg.platformMaxByLifter;
    if (tab) {
      const t = q[this.ix.lift], v = q[this.ix.plat];
      let max = tab[tab.length - 1][1];
      if (t <= tab[0][0]) max = tab[0][1];
      else for (let k = 1; k < tab.length; k++) {
        if (t <= tab[k][0]) { const [a, fa] = tab[k - 1], [b, fb] = tab[k]; max = fa + (fb - fa) * (t - a) / (b - a); break; }
      }
      if (v > max + 1e-6) violations.push({ leg: this.ix.plat, type: 'collision', value: v });
    }
    return { q, ok: violations.length === 0, violations, margin };
  }

  // ---- Inverse kinematics ------------------------------------------------------------------------
  /** Limits report for joints q (the app's platform pose is always computed from q). */
  inverse(platform, q) { return this.check(q); }

  /**
   * Joints that put the needle tip at `tip` with the needle along R's x axis. With a turntable the
   * needle's heading is free: the cart's swing is searched so that the needle line passes the tip,
   * and the turntable takes the rest of the heading. With a slide the heading is free too: the swing
   * sets it and the slide shifts the needle line sideways onto the tip. Otherwise only the pitch is free: on a
   * linear rail the heading is fixed (another heading is reported as unreachable), on a curved rail
   * the swing turns the cart until the needle line passes the tip. For lifter, platform and
   * insertion there are up to two solutions; the reachable one closest to the current joints is used.
   */
  ikTip(tip, R, q) {
    tip = add(tip, this.baseOrigin); // base -> CAD frame, in which the joint geometry is given
    const dir = mulMV(R, [1, 0, 0]);
    const phi = Math.atan2(dir[2], Math.hypot(dir[0], dir[1])) / DEG;
    const heading = Math.atan2(dir[1], dir[0]) / DEG;
    const o = this.needle.origin;
    const { turn, lift, plat, ins } = this.ix;
    // Candidate (cart, turntable) settings: the needle line, which runs at sideways offset o[1] in
    // the turntable frame, must pass the tip.
    const settings = [];
    let extra = [];
    const sideways = (j1, j2) => {
      const T = this.turntablePose(this.withJ12(j1, j2));
      return mulMV(transpose(T.R), sub(tip, T.p))[1] - o[1];
    };
    if (this.slide && this.azimuth) {
      // Cart yaw = heading; the slide is the needle line's sideways offset from the tip.
      const a = wrap(heading);
      settings.push([a, sideways(a, 0)]);
    } else if (this.turntable) {
      // Turntable yaw = heading - swing; scan the swing range for sign changes, then bisect.
      const lo = this.joints[0].min - 5, hi = this.joints[0].max + 5;
      const f = (a) => sideways(a, wrap(heading - a));
      let a0 = lo, f0 = f(lo);
      for (let a1 = lo + 0.5; a1 <= hi + 1e-9; a1 += 0.5) {
        const f1 = f(a1);
        if (f0 === 0 || f0 * f1 < 0) {
          let x0 = a0, x1 = a1, y0 = f0;
          for (let it = 0; it < 60; it++) {
            const m = (x0 + x1) / 2, ym = f(m);
            if (y0 * ym <= 0) x1 = m; else { x0 = m; y0 = ym; }
          }
          const a = (x0 + x1) / 2;
          settings.push([a, wrap(heading - a)]);
        }
        a0 = a1; f0 = f1;
      }
    } else if (this.azimuth) {
      const rho = Math.hypot(tip[0], tip[1]), beta = Math.atan2(tip[1], tip[0]) / DEG;
      if (rho >= Math.abs(o[1])) {
        const a = Math.asin(o[1] / rho) / DEG;
        settings.push([wrap(beta - a)], [wrap(beta - 180 + a)]);
      }
    } else {
      if (Math.abs(dir[1]) > 1e-6) extra = [{ leg: 0, type: 'direction', value: dir[1] }];
      settings.push([tip[1] - o[1]]);
    }
    const Rp = pitch(phi);
    const A = this.cfg.axis1, B0 = this.cfg.axis2, L = B0[0] - A[0];
    const u = mulMV(Rp, [1, 0, 0]);
    const off = mulMV(Rp, sub(o, B0));
    const sols = [];
    for (const [j1, j2] of settings) {
      const Tt = this.turntablePose(this.withJ12(j1, j2));
      const T = mulMV(transpose(Tt.R), sub(tip, Tt.p)); // tip in turntable coordinates
      // Platform at pitch phi: T = B + Rp (o - B0) + d u, with B on the circle |B - A| = L (x-z plane).
      const w = sub(sub(T, off), A);
      const wu = w[0] * u[0] + w[2] * u[2], ww = w[0] * w[0] + w[2] * w[2];
      const disc = wu * wu - ww + L * L;
      if (disc < 0) continue;
      for (const d of [wu - Math.sqrt(disc), wu + Math.sqrt(disc)]) {
        const t1 = Math.atan2(w[2] - d * u[2], w[0] - d * u[0]) / DEG;
        const qs = this.withJ12(j1, j2);
        qs[lift] = t1; qs[plat] = this.sgn.plat * (phi - t1); qs[ins] = d;
        sols.push(this.check(qs, extra));
      }
    }
    if (!sols.length) return { ...this.check(q, [...extra, { leg: lift, type: 'unreachable', value: 0 }]), platform: this.platformPose(q) };
    const dist = (sol) => sol.q.reduce((acc, v, i) => acc + Math.abs(v - q[i]) / (this.joints[i].max - this.joints[i].min), 0);
    sols.sort((a, b) => (b.ok - a.ok) || (dist(a) - dist(b)));
    return { ...sols[0], platform: this.platformPose(sols[0].q) };
  }

  /** A joint vector with the given cart and slide-or-turntable values and zeros elsewhere. */
  withJ12(j1, j2 = 0) {
    const q = this.joints.map(() => 0);
    q[0] = j1;
    if (this.slide) q[this.ix.slide] = this.sgn.slide * j2;
    else if (this.turntable) q[this.ix.turn] = j2;
    return q;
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
    const { ins } = this.ix;
    const dRet = Math.max(this.needle.min, fin.q[ins] - travel);
    const qRetracted = [...fin.q];
    qRetracted[ins] = dRet;
    return {
      ok: fin.ok, violations: fin.violations, margin: fin.margin, q: fin.q, qRetracted,
      insertPath: [qRetracted, fin.q], platform: fin.platform, depth: fin.q[ins] - dRet, roll: 0,
      dir: this.fk(fin.q).dir, target,
    };
  }

  quantize(q, home = this.homeJoints()) {
    return q.map((v, i) => home[i] + Math.round((v - home[i]) / this.joints[i].step) * this.joints[i].step);
  }
}
