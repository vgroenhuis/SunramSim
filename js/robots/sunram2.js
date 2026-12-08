// Sunram 2: MRI-compatible 5-DOF breast biopsy robot. Five pneumatic linear stepper motors, each
// housed in a ball that pivots in the base, drive racks to a needle holder:
//   - racks 1 and 4 end in a compound ball joint at the front of the needle holder,
//   - racks 2 and 3 end in a compound ball joint at the rear of the needle holder,
//   - rack 5 ends in a revolute joint (hinge) under the holder, which fixes the needle's roll.
// There is no separate insertion motor: the five racks insert the needle by moving the holder.
//
// Robot base frame (mm): origin on the floor under the middle of the stand, +z up, +x along the
// default needle direction. Geometry from the SolidWorks model (Stormram2.STEP), in which the design
// is symmetric about the x-z plane; joint positions are rounded to the values the model shows.
// PROVISIONAL: stroke limits, ball-joint angle limits, motor step size/frequency, biopsy needle.

import {
  add, sub, scale, dot, norm, normalize, mulMV, mulMM, rotBetween, axisAngle, expSO3,
  orthonormalize, solve, I3, DEG,
} from '../core/la.js';

export const sunram2Config = {
  id: 'sunram2',
  name: 'Sunram 2',
  year: 2017,
  description: '5-DOF parallel robot: five ball-housed linear stepper motors drive a needle holder with two compound ball joints and a hinge.',
  provisional: true,
  provisionalNote: 'Joint positions are from the CAD model; stroke limits, joint angle limits and motor parameters are estimates.',
  links: [
    { label: 'Video: latest Sunram 2', url: 'https://utwente.yuja.com/V/Video?v=714565&node=3442442&a=36043757' },
    { label: 'Video: earlier Sunram 2 (different needle holder)', url: 'https://utwente.yuja.com/V/Video?v=714564&node=3442432&a=89843536' },
  ],
  baseJoints: [
    [22.5, 40, 73.214],
    [-22.5, 40, 73.214],
    [-22.5, -40, 73.214],
    [22.5, -40, 73.214],
    [-59.5, 0, 63.214],
  ],
  // Holder frame: origin at the front ball centre, +x along the needle, +y along the hinge axis.
  holderJoints: { front: [0, 0, 0], rear: [-45, 0, 0], hinge: [-14.5, 0, -10] },
  legEnds: ['front', 'rear', 'rear', 'front', 'hinge'],
  hingeAxis: [0, 1, 0],
  // Estimated: rings around the compound balls must clear the ball motors; racks must stay engaged.
  legMin: [40, 40, 40, 40, 45],
  legMax: [95, 95, 95, 95, 140],
  // Socket openings of the stand point 45° up towards the holder. The sockets hold the balls from
  // below (bore r = 32.65 mm, 28.4 mm deep), so the rack tail would touch the bore at ~49° of tilt;
  // 45° keeps a margin (estimate).
  baseJointAxes: [
    [0, -Math.SQRT1_2, Math.SQRT1_2],
    [0, -Math.SQRT1_2, Math.SQRT1_2],
    [0, Math.SQRT1_2, Math.SQRT1_2],
    [0, Math.SQRT1_2, Math.SQRT1_2],
    [Math.SQRT1_2, 0, Math.SQRT1_2],
  ],
  baseJointMaxAngle: 45,
  homePlatform: { p: [22.5, 0, 121.5], R: I3() },
  needle: {
    origin: [63, 0, 0],   // needle tip, holder frame
    dir: [1, 0, 0],
    min: 0,
    max: 40,              // longest insertion travel the planner tries (mm)
  },
  motors: { legStep: 0.25, stepFrequency: 8 },
  biopsy: { gauge: '14G', diameter: 2.2, throw: 22, tipLength: 5, notchLength: 18 },
  visual: {
    meshes: 'models/sunram2/',
    basePlateRadius: 90,   // used to frame the camera
    footHeight: 0,
    basePlateThickness: 0,
  },
};

export class Sunram2Robot {
  constructor(cfg = sunram2Config) {
    this.cfg = cfg;
    this.b = cfg.baseJoints;
    this.ends = cfg.legEnds.map((k) => cfg.holderJoints[k]);
    this.baseAxes = cfg.baseJointAxes.map(normalize);
    this.baseMax = cfg.baseJointMaxAngle * DEG;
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

  /** Hinge condition: rack 5 must be perpendicular to the hinge axis (mm, signed). */
  hingeResidual(pose) {
    const E = add(pose.p, mulMV(pose.R, this.cfg.holderJoints.hinge));
    return dot(sub(E, this.b[4]), mulMV(pose.R, this.cfg.hingeAxis));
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
    P.forEach((Pi, i) => {
      const v = sub(Pi, this.b[i]);
      const L = norm(v), d = scale(v, 1 / L);
      lengths.push(L);
      dirs.push(d);
      const mn = this.joints[i].min, mx = this.joints[i].max;
      if (L < mn - 1e-6) violations.push({ leg: i, type: 'length-min', value: L });
      if (L > mx + 1e-6) violations.push({ leg: i, type: 'length-max', value: L });
      const ang = Math.acos(Math.max(-1, Math.min(1, dot(d, this.baseAxes[i]))));
      if (ang > this.baseMax + 1e-9) violations.push({ leg: i, type: 'base-joint-angle', value: ang / DEG });
      margin = Math.min(margin, Math.min(L - mn, mx - L) / (0.5 * (mx - mn)), 1 - ang / this.baseMax);
    });
    const hinge = this.hingeResidual(pose);
    if (Math.abs(hinge) > 0.05) violations.push({ leg: 4, type: 'hinge', value: hinge });
    return { q: lengths, lengths, dirs, legDirs: dirs, platformJoints: P, ok: violations.length === 0, violations, margin };
  }

  inverse(platform) { return this.ikPlatform(platform); }

  /** Rotate the holder about the needle axis (through the front ball) until the hinge condition holds. */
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

  /** Forward kinematics: holder pose from five rack lengths plus the hinge condition (Newton). */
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
        const s = n === 1 ? 1 : k / (n - 1);
        const pose = this.platformFromTip(sub(target, scale(dir, D * (1 - s))), R, 0);
        const ik = this.ikPlatform(pose);
        poses.push(pose);
        path.push(ik.q);
        margin = Math.min(margin, ik.margin);
        if (!ik.ok) { ok = false; violations = ik.violations; }
      }
      const cand = { ok, margin, violations, depth: D, insertPath: path, platform: poses[n - 1], q: path[n - 1], qRetracted: path[0] };
      if (!best || (cand.ok && !best.ok) || (cand.ok === best.ok && !best.ok && cand.margin > best.margin)) best = cand;
      if (cand.ok) break; // depths are tried from long to short: the first feasible one is the longest
    }
    const roll = Math.atan2(best.platform.R[2][1], best.platform.R[1][1]);
    return { ...best, roll, dir, target };
  }

  quantize(q, home = this.homeJoints()) {
    return q.map((v, i) => home[i] + Math.round((v - home[i]) / this.joints[i].step) * this.joints[i].step);
  }
}

export function createSunram2() {
  return new Sunram2Robot(sunram2Config);
}

