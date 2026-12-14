// Six-axis articulated needle arm (Mamri385) with a needle guide on the last joint and needle
// insertion through the guide:
//   joint 1 (revolute) yaw of the shoulder housing about the vertical z axis, at height cfg.h1,
//   joint 2 (revolute) shoulder: upper arm about the shoulder housing's y axis (same origin),
//   joint 3 (revolute) elbow: elbow housing about y, cfg.upperArm further along the upper arm,
//   joint 4 (revolute) forearm roll about the elbow housing's z axis (same origin),
//   joint 5 (revolute) wrist: wrist housing about y, cfg.forearm further along the forearm,
//   joint 6 (revolute) flange roll about the wrist housing's z axis; the flange face is cfg.flange
//                      above the wrist centre,
//   joint 7 (linear)   needle insertion along the flange's z axis, through the guide.
// Positive angles about y tilt the arm towards +x (right-handed about +y). At zero joints the arm
// stands straight up. Axes 4, 5 and 6 meet in the wrist centre (a spherical wrist) and axes 1 and 2
// meet in the shoulder, so the inverse kinematics are in closed form.
//
// The pose the app works with (its "platform") is the flange frame, on the flange face at the J6
// axis: at zero joints it has the robot base frame's orientation. With no end-effector mounted it is
// also the end-effector frame. The needle runs along its z axis, and the needle
// holder slides along that z axis.
// Body meshes (base, j1 ... j6, guide, needle) are stored in their own link frames
// (tools/export_mamri385_meshes.py).

import { add, sub, scale, normalize, mulMV, mulMM, transpose, rotY, rotZ, I3, DEG } from '../core/la.js';

const compose = (A, B) => ({ p: add(A.p, mulMV(A.R, B.p)), R: mulMM(A.R, B.R) });
const up = (d) => ({ p: [0, 0, d], R: I3() });
const wrap = (deg) => ((((deg + 180) % 360) + 360) % 360) - 180;
const RY = (deg) => rotY(deg * DEG);
const RZ = (deg) => rotZ(deg * DEG);

export class ArmNeedleRobot {
  constructor(cfg) {
    this.cfg = cfg;
    this.joints = cfg.joints;
    this.needle = { ...cfg.needle, dir: normalize(cfg.needle.dir) };
    this.baseOrigin = cfg.baseOrigin || [0, 0, 0];
    this.stepFrequency = cfg.motors.stepFrequency;
    this.ins = 6;
    this.setEndEffector(false);
    this.homePlatform = this.platformPose(cfg.home);
    // Ready pose: the working pose with the needle level, from which the app places the robot and
    // the scan and seeds the planner (home is the straight-up zero pose).
    this.readyPlatform = this.platformPose(this.readyJoints());
  }

  /**
   * Mount or remove the end-effector (cfg.endEffector). Without it the needle line starts at the
   * flange face (the flange frame's origin) rather than at the end of the guide's tube.
   */
  setEndEffector(on) {
    const ee = this.cfg.endEffector;
    if (!ee) return;
    this.endEffectorMounted = on;
    this.needle.origin = [0, 0, on ? this.cfg.needle.origin[2] : 0];
  }

  get dof() { return this.joints.length; }
  get hasInsertionJoint() { return true; }
  get legCount() { return this.joints.length; }
  insertion(q) { return q[this.ins]; }
  retracted(q) { const r = [...q]; r[this.ins] = this.needle.min; return r; }
  homeJoints() { return [...this.cfg.home]; }
  readyJoints() { return [...(this.cfg.ready || this.cfg.home)]; }

  // ---- Forward kinematics -----------------------------------------------------------------------
  /** Link frames j1 ... j6 in the robot base frame. */
  linkPoses(q) {
    const c = this.cfg;
    const j1 = { p: [0, 0, c.h1], R: RZ(q[0]) };
    const j2 = compose(j1, { p: [0, 0, 0], R: RY(q[1]) });
    const j3 = compose(j2, { p: [0, 0, c.upperArm], R: RY(q[2]) });
    const j4 = compose(j3, { p: [0, 0, 0], R: RZ(q[3]) });
    const j5 = compose(j4, { p: [0, 0, c.forearm], R: RY(q[4]) });
    const j6 = compose(j5, { p: [0, 0, c.flange], R: RZ(q[5]) });
    return { j1, j2, j3, j4, j5, j6 };
  }

  /** Body poses in the robot base frame. */
  bodyPoses(platform, q) {
    q = q || this.cfg.home;
    const L = this.linkPoses(q);
    // The J6 ring's mesh frame sits cfg.ringFrame along z from the flange face; the end-effector's
    // bodies are stored in the flange frame.
    const ee = Object.fromEntries((this.cfg.endEffector?.bodies || []).map((b) => [b, L.j6]));
    return { ...L, j6: compose(L.j6, up(this.cfg.ringFrame || 0)), ...ee, holder: compose(L.j6, up(q[this.ins])) };
  }

  platformPose(q) {
    return this.linkPoses(q).j6;
  }

  needleInBase(platform, d = 0) {
    const dir = mulMV(platform.R, this.needle.dir);
    const tip0 = add(platform.p, mulMV(platform.R, this.needle.origin));
    return { tip0, tip: add(tip0, scale(dir, d)), dir };
  }

  needleAt(platform, q) { return this.needleInBase(platform, q[this.ins]); }

  fk(q) {
    const platform = this.platformPose(q);
    return { platform, ...this.needleInBase(platform, q[this.ins]), ok: true, residual: 0 };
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

  inverse(platform, q) { return this.check(q); }

  // ---- Inverse kinematics ------------------------------------------------------------------------
  /**
   * Arm solutions (joints 1-3) that put the wrist centre at W: up to four (shoulder in front of or
   * behind the yaw axis, elbow either way).
   */
  armSolutions(W) {
    const { h1, upperArm: a, forearm: b } = this.cfg;
    const z = W[2] - h1, rho = Math.hypot(W[0], W[1]);
    const yaw = rho > 1e-9 ? Math.atan2(W[1], W[0]) / DEG : 0;
    const out = [];
    for (const [q1, r] of [[yaw, rho], [wrap(yaw + 180), -rho]]) {
      const c3 = (r * r + z * z - a * a - b * b) / (2 * a * b);
      if (c3 > 1 + 1e-9 || c3 < -1 - 1e-9) continue;
      for (const sgn of [1, -1]) {
        const q3 = sgn * Math.acos(Math.max(-1, Math.min(1, c3)));
        const s3 = Math.sin(q3), cc3 = Math.cos(q3);
        // Angles measured from the vertical: r = a sin q2 + b sin(q2+q3), z = a cos q2 + b cos(q2+q3).
        const q2 = Math.atan2(r, z) - Math.atan2(b * s3, a + b * cc3);
        out.push([q1, wrap(q2 / DEG), q3 / DEG]);
      }
    }
    return out;
  }

  /**
   * Wrist solutions (joints 4-6) for the flange orientation R6 given joints 1-3, or, with R6 null,
   * for the flange's z axis along `dir` with joint 6 kept at `q6`.
   */
  wristSolutions(arm, R6, dir, q6, q4Now) {
    const R03 = mulMM(RZ(arm[0]), RY(arm[1] + arm[2]));
    const out = [];
    if (R6) {
      const M = mulMM(transpose(R03), R6); // = Rz(q4) Ry(q5) Rz(q6)
      const s5 = Math.hypot(M[0][2], M[1][2]);
      if (s5 < 1e-9) {
        const sum = Math.atan2(M[1][0], M[0][0]) / DEG, q5 = M[2][2] > 0 ? 0 : 180;
        out.push([q4Now, q5, wrap(sum - q4Now)]);
      } else {
        const q4 = Math.atan2(M[1][2], M[0][2]) / DEG, q5 = Math.atan2(s5, M[2][2]) / DEG;
        const q6s = Math.atan2(M[2][1], -M[2][0]) / DEG;
        out.push([wrap(q4), q5, wrap(q6s)], [wrap(q4 + 180), -q5, wrap(q6s + 180)]);
      }
    } else {
      const zd = mulMV(transpose(R03), dir); // = [cos q4 sin q5, sin q4 sin q5, cos q5]
      const s5 = Math.hypot(zd[0], zd[1]);
      if (s5 < 1e-9) out.push([q4Now, zd[2] > 0 ? 0 : 180, q6]);
      else {
        const q4 = Math.atan2(zd[1], zd[0]) / DEG, q5 = Math.atan2(s5, zd[2]) / DEG;
        out.push([wrap(q4), q5, q6], [wrap(q4 + 180), -q5, q6]);
      }
    }
    return out;
  }

  /** Best of all IK solutions for the flange at position P (and orientation R6, or z axis dir). */
  solve(P, R6, dir, d, q) {
    const z6 = R6 ? [R6[0][2], R6[1][2], R6[2][2]] : dir;
    const W = sub(P, scale(z6, this.cfg.flange));
    const sols = [];
    for (const arm of this.armSolutions(W)) {
      for (const wr of this.wristSolutions(arm, R6, dir, q[5], q[3])) {
        // Pick the 360° turn of each joint closest to the current value.
        const qs = [...arm, ...wr].map((v, i) => {
          let best = v;
          for (const k of [-360, 360]) if (Math.abs(v + k - q[i]) < Math.abs(best - q[i])) best = v + k;
          return best;
        });
        sols.push(this.check([...qs, d]));
      }
    }
    if (!sols.length) return { ...this.check(q, [{ leg: 2, type: 'unreachable', value: 0 }]), platform: this.platformPose(q) };
    const dist = (sol) => sol.q.reduce((acc, v, i) => acc + Math.abs(v - q[i]) / (this.joints[i].max - this.joints[i].min), 0);
    sols.sort((a, b) => (b.ok - a.ok) || (dist(a) - dist(b)));
    return { ...sols[0], platform: this.platformPose(sols[0].q) };
  }

  /** Flange position for the needle tip at `tip` along `dir` at insertion d. */
  flangeFor(tip, dir, d) {
    return sub(tip, scale(dir, this.needle.origin[2] + d));
  }

  /**
   * Joints that put the needle tip at `tip` with the flange orientation R (needle along R's z
   * axis), keeping the current insertion.
   */
  ikTip(tip, R, q) {
    const d = q[this.ins];
    const dir = mulMV(R, this.needle.dir);
    return this.solve(this.flangeFor(tip, dir, d), R, null, d, q);
  }

  poseForTip(tip, R, q) { return this.ikTip(tip, R, q).platform; }

  orientationForDirection(dir) {
    dir = normalize(dir);
    return mulMM(RZ(Math.atan2(dir[1], dir[0]) / DEG), RY(Math.atan2(Math.hypot(dir[0], dir[1]), dir[2]) / DEG));
  }

  /**
   * Plan an insertion ending with the needle tip at `target` along `dir`. The arm holds still with
   * the needle retracted to the guide, then the insertion joint pushes it in by `depth` (default
   * cfg.insertionTravel) mm. The flange roll (joint 6) stays at its ready value: it does not move the
   * needle line.
   */
  planNeedle(target, dir, { depth = null } = {}) {
    dir = normalize(dir);
    const travel = Math.min(depth ?? this.cfg.insertionTravel, this.needle.max - this.needle.min);
    const d = this.needle.min + travel;
    const fin = this.solve(this.flangeFor(target, dir, d), null, dir, d, this.readyJoints());
    const qRetracted = [...fin.q];
    qRetracted[this.ins] = this.needle.min;
    return {
      ok: fin.ok, violations: fin.violations, margin: fin.margin, q: fin.q, qRetracted,
      insertPath: [qRetracted, fin.q], platform: fin.platform, depth: d - this.needle.min, roll: 0,
      dir: this.fk(fin.q).dir, target,
    };
  }

  quantize(q, home = this.homeJoints()) {
    return q.map((v, i) => home[i] + Math.round((v - home[i]) / this.joints[i].step) * this.joints[i].step);
  }
}
