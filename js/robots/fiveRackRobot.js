// Five-rack parallel needle robots (Sunram 2, Sunram 3). Five linear stepper motors, mounted in
// the base by ball joints (Sunram 2) or universal joints (Sunram 3), drive racks to a needle holder:
//   - racks 1 and 4 end in a compound ball joint at the front of the holder (holderJoints.front),
//   - racks 2 and 3 end in a compound ball joint at the rear of the holder (holderJoints.rear),
//   - rack 5 ends in a hinge under the holder (holderJoints.hinge), whose condition fixes the roll.
// There is no separate insertion motor: the racks insert the needle by moving the whole holder.
//
// Rack-5 conditions:
//   'perpendicular' (Sunram 2): ball at the base, hinge at the holder, so rack 5 stays
//       perpendicular to the hinge axis b:            u5 · b = 0
//   'universal' (Sunram 3): universal joints at both ends with parallel inner axes, so the hinge
//       axis stays in the plane of rack 5 and the base axis a1:   b · (a1 × u5) = 0

import {
  add, sub, scale, dot, cross, norm, normalize, mulMV, mulMM, rotBetween, axisAngle, expSO3,
  orthonormalize, solve, DEG,
} from '../core/la.js';

const frameFromXZ = (x, z) => {
  const y = cross(z, x);
  return [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]];
};
const perpTo = (v, u) => normalize(sub(v, scale(u, dot(v, u))));

export class FiveRackRobot {
  constructor(cfg) {
    this.cfg = cfg;
    this.b = cfg.baseJoints;
    this.ends = cfg.legEnds.map((k) => cfg.holderJoints[k]);
    this.universal = cfg.baseJointType === 'universal';
    if (this.universal) {
      this.a1 = cfg.universalAxes.map(normalize);
    } else {
      this.baseAxes = cfg.baseJointAxes.map(normalize);
      this.baseMax = cfg.baseJointMaxAngle * DEG;
    }
    this.homePlatform = { p: [...cfg.homePlatform.p], R: cfg.homePlatform.R.map((r) => [...r]) };
    this.needle = { ...cfg.needle, dir: normalize(cfg.needle.dir) };
    this.joints = this.b.map((_, i) => ({
      name: `Rack ${i + 1}`, unit: 'mm', min: cfg.legMin[i], max: cfg.legMax[i], step: cfg.motors.legStep,
    }));
    this.stepFrequency = cfg.motors.stepFrequency;
  }

  get dof() { return this.joints.length; }
  get hasInsertionJoint() { return false; }
  get legCount() { return 5; }
  insertion() { return 0; }
  retracted(q) { return [...q]; }

  // ---- Geometry --------------------------------------------------------------------------------
  holderPoints(pose) { return this.ends.map((e) => add(pose.p, mulMV(pose.R, e))); }

  hingeAxisWorld(pose) { return mulMV(pose.R, this.cfg.hingeAxis); }

  /** The rack-5 condition (zero when satisfied); see the header comment. */
  hingeResidual(pose) {
    const E = add(pose.p, mulMV(pose.R, this.cfg.holderJoints.hinge));
    const v = sub(E, this.b[4]);
    const bw = this.hingeAxisWorld(pose);
    if (this.cfg.hingeType === 'universal') return dot(bw, cross(this.a1[4], normalize(v))) * norm(v);
    return dot(v, bw);
  }

  /**
   * Universal-joint angles of a leg direction u: `tilt` rotates the rack's plane about the first
   * axis a1 (0 = plane vertical), `lateral` is the rack's angle within that plane from it (deg).
   */
  universalAngles(k, u) {
    const a1 = this.a1[k];
    const fwd = normalize(cross(a1, [0, 0, 1]));
    return { tilt: Math.atan2(dot(u, fwd), dot(u, [0, 0, 1])) / DEG, lateral: Math.asin(Math.max(-1, Math.min(1, dot(u, a1)))) / DEG };
  }

  needleInBase(platform, d = 0) {
    const dir = mulMV(platform.R, this.needle.dir);
    const tip0 = add(platform.p, mulMV(platform.R, this.needle.origin));
    return { tip0, tip: add(tip0, scale(dir, d)), dir };
  }

  needleAt(platform) { return this.needleInBase(platform, 0); }

  /** Rack lengths and feasibility for a holder pose. */
  ikPlatform(pose) {
    const P = this.holderPoints(pose);
    const lengths = [], dirs = [], violations = [];
    let margin = Infinity;
    const lim = this.cfg.universalLimits;
    P.forEach((Pi, i) => {
      const v = sub(Pi, this.b[i]);
      const L = norm(v), d = scale(v, 1 / L);
      lengths.push(L);
      dirs.push(d);
      const mn = this.joints[i].min, mx = this.joints[i].max;
      if (L < mn - 1e-6) violations.push({ leg: i, type: 'length-min', value: L });
      if (L > mx + 1e-6) violations.push({ leg: i, type: 'length-max', value: L });
      margin = Math.min(margin, Math.min(L - mn, mx - L) / (0.5 * (mx - mn)));
      if (this.universal) {
        const ang = this.universalAngles(i, d);
        for (const key of ['tilt', 'lateral']) {
          const [lo, hi] = lim[i][key];
          if (ang[key] < lo - 1e-9 || ang[key] > hi + 1e-9) violations.push({ leg: i, type: `base-joint-${key}`, value: ang[key] });
          margin = Math.min(margin, Math.min(ang[key] - lo, hi - ang[key]) / (0.5 * (hi - lo)));
        }
      } else {
        const ang = Math.acos(Math.max(-1, Math.min(1, dot(d, this.baseAxes[i]))));
        if (ang > this.baseMax + 1e-9) violations.push({ leg: i, type: 'base-joint-angle', value: ang / DEG });
        margin = Math.min(margin, 1 - ang / this.baseMax);
      }
    });
    const hinge = this.hingeResidual(pose);
    if (Math.abs(hinge) > 0.05) violations.push({ leg: 4, type: 'hinge', value: hinge });
    return { q: lengths, lengths, dirs, legDirs: dirs, platformJoints: P, ok: violations.length === 0, violations, margin };
  }

  inverse(platform) { return this.ikPlatform(platform); }

  /** Rotate the holder about the needle axis (through the front ball) until the rack-5 condition holds. */
  solveRoll(pose) {
    const axis = mulMV(pose.R, this.needle.dir);
    let psi = 0;
    const at = (a) => ({ p: pose.p, R: mulMM(axisAngle(axis, a), pose.R) });
    for (let it = 0; it < 30; it++) {
      const f = this.hingeResidual(at(psi));
      if (Math.abs(f) < 1e-9) break;
      const h = 1e-6;
      const df = (this.hingeResidual(at(psi + h)) - f) / h;
      if (Math.abs(df) < 1e-12) break;
      psi -= Math.max(-0.3, Math.min(0.3, f / df));
    }
    return at(psi);
  }

  /** Holder pose with the needle tip at `tip` (at virtual insertion d) and the needle along R's x axis. */
  platformFromTip(tip, R, d = 0) {
    const dir = mulMV(R, this.needle.dir);
    const tip0 = sub(tip, scale(dir, d));
    return this.solveRoll({ p: sub(tip0, mulMV(R, this.needle.origin)), R });
  }

  poseForTip(tip, R) { return this.platformFromTip(tip, R, 0); }

  orientationForDirection(dir) {
    const homeDir = mulMV(this.homePlatform.R, this.needle.dir);
    return mulMM(rotBetween(homeDir, dir), this.homePlatform.R);
  }

  homeJoints() { return this.ikPlatform(this.homePlatform).lengths; }

  /** Forward kinematics: holder pose from five rack lengths plus the rack-5 condition (Newton). */
  fk(q, guess = this.homePlatform, { tol = 1e-9, maxIter = 60 } = {}) {
    let p = [...guess.p], R = guess.R.map((r) => [...r]);
    const resid = (pp, RR) => {
      const P = this.holderPoints({ p: pp, R: RR });
      return [...P.map((Pi, i) => norm(sub(Pi, this.b[i])) - q[i]), this.hingeResidual({ p: pp, R: RR })];
    };
    let r = resid(p, R), err = Math.max(...r.map(Math.abs)), it = 0;
    for (; it < maxIter && err > tol; it++) {
      const h = 1e-6, J = [];
      for (let k = 0; k < 6; k++) {
        const dp = [0, 0, 0], dw = [0, 0, 0];
        if (k < 3) dp[k] = h; else dw[k - 3] = h;
        const rk = resid(add(p, dp), mulMM(expSO3(dw), R));
        J.push(rk.map((v, i) => (v - r[i]) / h));
      }
      const Jt = J[0].map((_, i) => J.map((col) => col[i])); // rows = residuals
      const dx = solve(Jt, r.map((v) => -v));
      if (!dx) break;
      const stepNorm = Math.hypot(...dx.slice(0, 3)) + 100 * Math.hypot(...dx.slice(3));
      const k = stepNorm > 15 ? 15 / stepNorm : 1;
      p = add(p, scale(dx.slice(0, 3), k));
      R = orthonormalize(mulMM(expSO3(scale(dx.slice(3), k)), R));
      r = resid(p, R);
      err = Math.max(...r.map(Math.abs));
    }
    const platform = { p, R };
    return { platform, ...this.needleInBase(platform, 0), ok: err < 1e-6, residual: err };
  }

  /**
   * Plan an insertion ending with the needle tip at `target` along `dir` (base frame). The holder
   * travels in a straight line along the needle over the insertion distance, so every pose on that
   * path must be reachable. The longest feasible travel up to needle.max is used unless `depth` is set.
   */
  planNeedle(target, dir, { depth = null } = {}) {
    dir = normalize(dir);
    const R = this.orientationForDirection(dir);
    const depths = depth != null ? [depth] : [];
    if (depth == null) for (let d = this.needle.max; d >= -1e-9; d -= 2) depths.push(Math.max(0, d));
    let best = null;
    for (const D of depths) {
      const n = Math.max(2, Math.ceil(D / 2) + 1);
      const path = [], poses = [];
      let ok = true, margin = Infinity, violations = [];
      for (let k = 0; k < n; k++) {
        const s = k / (n - 1);
        const pose = this.platformFromTip(sub(target, scale(dir, D * (1 - s))), R, 0);
        const ik = this.ikPlatform(pose);
        poses.push(pose);
        path.push(ik.q);
        margin = Math.min(margin, ik.margin);
        if (!ik.ok) { ok = false; violations = ik.violations; }
      }
      const cand = { ok, margin, violations, depth: D, insertPath: path, platform: poses[n - 1], q: path[n - 1], qRetracted: path[0] };
      if (!best || (cand.ok && !best.ok) || (!cand.ok && !best.ok && cand.margin > best.margin)) best = cand;
      if (cand.ok) break; // depths are tried from long to short: the first feasible one is the longest
    }
    const roll = Math.atan2(best.platform.R[2][1], best.platform.R[1][1]);
    return { ...best, roll, dir, target };
  }

  quantize(q, home = this.homeJoints()) {
    return q.map((v, i) => home[i] + Math.round((v - home[i]) / this.joints[i].step) * this.joints[i].step);
  }

  // ---- Body frames for rendering (the mesh export uses the same definitions) -----------------
  /**
   * Orientation of motor/rack k for leg direction u (U: all leg directions): +z along the rack.
   * Universal joints fix the twist (+x = a1 × u, the second joint axis). Ball joints: the two racks
   * of a compound ball joint lie in one plane with their flat faces (local ±x) in it, so +x is that
   * plane's normal (on the side of base +x); rack 5 follows the hinge axis.
   */
  legFrame(k, u, pose, U) {
    if (this.universal) return frameFromXZ(normalize(cross(this.a1[k], u)), u);
    if (k === 4) return frameFromXZ(perpTo(this.hingeAxisWorld(pose), u), u);
    const mate = this.cfg.legEnds.findIndex((e, j) => j !== k && e === this.cfg.legEnds[k]);
    const ref = perpTo([1, 0, 0], u);
    if (mate >= 0 && U) {
      const n = cross(U[k], U[mate]);
      if (norm(n) > 1e-6) {
        const x = normalize(n);
        return frameFromXZ(dot(x, ref) < 0 ? scale(x, -1) : x, u);
      }
    }
    return frameFromXZ(ref, u);
  }

  /** Poses (base frame) of every moving body: motorK, rackK, middle carriers, centre joint. */
  bodyPoses(pose) {
    const P = this.holderPoints(pose);
    const out = { holder: pose };
    const U = P.map((Pk, k) => normalize(sub(Pk, this.b[k])));
    U.forEach((u, k) => {
      const R = this.legFrame(k, u, pose, U);
      out[`motor${k + 1}`] = { p: this.b[k], R };
      out[`rack${k + 1}`] = { p: P[k], R };
    });
    for (const m of this.cfg.middles || []) {
      // A carrier turns about the first axis a1 with the plane of its rack(s): +y = a1, +x = a1 × u.
      const k = m.leg, a1 = this.a1[k];
      const x = normalize(cross(a1, U[k]));
      out[m.name] = { p: m.origin, R: frameFromXZ(x, cross(x, a1)) };
    }
    if (this.cfg.hingeType === 'universal') {
      // Centre joint: turns about the hinge axis b relative to the holder; its eye axis is a1 × u5.
      const b = this.hingeAxisWorld(pose);
      const eye = perpTo(cross(this.a1[4], U[4]), b);
      out.centerJoint = { p: P[4], R: frameFromXZ(b, cross(b, eye)) };
    }
    return out;
  }
}
