// Five-axis articulated needle arm (Mamri457) on a geared turntable, with an exchangeable
// end-effector carrying the needle:
//   joint 1 (revolute) yaw of the turntable about the vertical z axis (the base frame's origin is on
//                      the floor at the turntable's axis),
//   joint 2 (revolute) shoulder: link 1 about the arm base's y axis, cfg.h1 above the floor,
//   joint 3 (revolute) elbow: link 2 about y, cfg.upperArm further along link 1,
//   joint 4 (revolute) wrist: link 3 about y, cfg.forearm further along link 2,
//   joint 5 (revolute) flange roll about link 3's z axis; the flange face is cfg.flange above the
//                      wrist axis,
//   joint 6 (linear)   needle insertion along the end-effector's needle line.
// Positive angles about y tilt the arm towards +x. At zero joints the arm stands straight up.
//
// With five axes the needle line (four numbers) and the tip's place on it can be reached only when
// the needle does not run along the flange's roll axis: the three pitch axes are parallel, so the
// flange's z axis stays in the arm's vertical plane. An end-effector with its needle across the roll
// axis (the motorized needle) reaches any needle line in the workspace; with the needle along the
// roll axis (no end-effector, the guide) the line must lie in a vertical plane through the yaw axis,
// and the planner turns the requested direction into that plane.
//
// Inverse kinematics: for a yaw q1 the needle direction fixes the flange roll (two ways) and the sum
// of the pitch angles; the yaw then follows from the condition that the wrist lies in the arm's plane
// (a 1-D root search), and the shoulder and elbow from the planar two-link solution.

import { ArmNeedleRobot } from './armRobot.js';
import { add, sub, scale, normalize, dot, mulMV, mulMM, transpose, rotY, rotZ, I3, DEG } from '../core/la.js';

const compose = (A, B) => ({ p: add(A.p, mulMV(A.R, B.p)), R: mulMM(A.R, B.R) });
const up = (d) => ({ p: [0, 0, d], R: I3() });
const wrap = (deg) => ((((deg + 180) % 360) + 360) % 360) - 180;
const RY = (deg) => rotY(deg * DEG);
const RZ = (deg) => rotZ(deg * DEG);

export class Arm5NeedleRobot extends ArmNeedleRobot {
  constructor(cfg) {
    super(cfg);
    this.ins = 5;
    this.ikBranch = { shoulderBack: false, elbowDown: false, flangeFlip: false };
  }

  get legCount() { return 5; } // five arm actuators: the pose's roll about the needle follows from them

  // ---- Forward kinematics -----------------------------------------------------------------------
  /** Link frames in the robot base frame: turntable, arm base (j1), links 1-3 (j2-j4), flange ring (j5). */
  linkPoses(q) {
    const c = this.cfg;
    const turntable = { p: [0, 0, 0], R: RZ(q[0]) };
    const j1 = compose(turntable, up(c.h1));
    const j2 = compose(j1, { p: [0, 0, 0], R: RY(q[1]) });
    const j3 = compose(j2, { p: [0, 0, c.upperArm], R: RY(q[2]) });
    const j4 = compose(j3, { p: [0, 0, c.forearm], R: RY(q[3]) });
    const j5 = compose(j4, { p: [0, 0, 0], R: RZ(q[4]) });
    return { turntable, j1, j2, j3, j4, j5, flange: compose(j5, up(c.flange)) };
  }

  bodyPoses(platform, q) {
    q = q || this.cfg.home;
    const { flange, ...L } = this.linkPoses(q);
    const fixed = Object.values(this.cfg.endEffectors || {}).flatMap((e) => e.bodies || []);
    const ee = Object.fromEntries(fixed.map((b) => [b, flange]));
    const holder = compose(flange, { p: scale(this.needle.dir, q[this.ins]), R: I3() });
    return { ...L, ...ee, holder };
  }

  platformPose(q) { return this.linkPoses(q).flange; }

  // ---- IK configurations --------------------------------------------------------------------------
  get ikBranchOptions() {
    return [
      ['shoulderBack', 'Shoulder flipped', 'J1 turned 180° away from the wrist, the arm reaching back over the top'],
      ['elbowDown', 'Elbow down', 'Elbow below the line from shoulder to wrist (unchecked: elbow up)'],
      ['flangeFlip', 'Flange flipped', 'J5 turned beyond ±90°, the wrist bent the other way (unchecked: J5 near 0)'],
    ];
  }

  branchOf(q) {
    const { upperArm: a, forearm: b } = this.cfg;
    const r = a * Math.sin(q[1] * DEG) + b * Math.sin((q[1] + q[2]) * DEG);
    const back = r < -1e-6;
    return { shoulderBack: back, elbowDown: back ? q[2] > 1e-9 : q[2] < -1e-9, flangeFlip: Math.abs(wrap(q[4])) > 90 };
  }

  // ---- Inverse kinematics -------------------------------------------------------------------------
  /** Whether the needle runs along the flange's roll axis (J5). */
  get needleOnAxis() {
    const o = this.needle.origin, n = this.needle.dir;
    return Math.abs(n[2]) > 1 - 1e-9 && Math.hypot(o[0], o[1]) < 1e-9;
  }

  /** Raw joint solutions [q1..q5] (degrees) putting the needle tip at T along d at insertion s. */
  needleSolutions(T, d, s, q5Now) {
    const { h1, upperArm: a, forearm: b, flange: F } = this.cfg;
    const n = this.needle.dir;
    const p = add(add(this.needle.origin, scale(n, s)), [0, 0, F]); // tip in the J5 frame
    const inYaw = (v, q1) => mulMV(transpose(RZ(q1)), v);
    const out = [];
    // Wrist, then shoulder and elbow, for yaw q1, roll q5 and pitch sum phi (degrees).
    const finish = (q1, q5, phi) => {
      const W = sub(inYaw(T, q1), mulMV(mulMM(RY(phi), RZ(q5)), p));
      const r = W[0], z = W[2] - h1;
      const c3 = (r * r + z * z - a * a - b * b) / (2 * a * b);
      if (c3 > 1 + 1e-9 || c3 < -1 - 1e-9) return;
      for (const sgn of [1, -1]) {
        const q3 = sgn * Math.acos(Math.max(-1, Math.min(1, c3)));
        const q2 = Math.atan2(r, z) - Math.atan2(b * Math.sin(q3), a + b * Math.cos(q3));
        const q2d = q2 / DEG, q3d = q3 / DEG;
        out.push([wrap(q1), wrap(q2d), q3d, wrap(phi - q2d - q3d), wrap(q5)]);
      }
    };
    // Pitch sum that turns v (in the arm's plane frame, after the roll) onto d'.
    const pitchFor = (v, dp) => (Math.atan2(dp[0], dp[2]) - Math.atan2(v[0], v[2])) / DEG;

    if (Math.abs(n[2]) > 1 - 1e-9) {
      // Needle along the roll axis: the arm's plane must contain the needle line.
      const h = Math.hypot(d[0], d[1]);
      const yaw0 = h > 1e-9 ? Math.atan2(d[1], d[0]) / DEG : Math.atan2(T[1], T[0]) / DEG;
      for (const q1 of [yaw0, yaw0 + 180]) {
        const v = mulMV(RZ(q5Now), n), dp = inYaw(d, q1);
        const phi = pitchFor(v, dp);
        const res = inYaw(T, q1)[1] - mulMV(RZ(q5Now), p)[1];
        if (Math.abs(res) < 1e-6 && Math.abs(dp[1]) < 1e-9) finish(q1, q5Now, phi);
      }
      return out;
    }
    // Needle across the roll axis: search the yaw on which the wrist lands in the arm's plane.
    const rho = Math.hypot(n[0], n[1]), beta = Math.atan2(n[1], n[0]);
    const at = (q1, k) => {
      const dp = inYaw(d, q1), ratio = dp[1] / rho;
      if (Math.abs(ratio) > 1) return null;
      const asn = Math.asin(ratio);
      const q5 = (k === 0 ? asn - beta : Math.PI - asn - beta) / DEG;
      const phi = pitchFor(mulMV(RZ(q5), n), dp);
      return { q5, phi, f: inYaw(T, q1)[1] - mulMV(RZ(q5), p)[1] };
    };
    for (const k of [0, 1]) {
      let prev = null;
      for (let q1 = -180; q1 <= 180; q1 += 1) {
        const cur = at(q1, k);
        if (prev && cur && Math.sign(prev.v.f) !== Math.sign(cur.f)) {
          let lo = q1 - 1, hi = q1, flo = prev.v.f;
          for (let it = 0; it < 60; it++) {
            const mid = 0.5 * (lo + hi), m = at(mid, k);
            if (!m) break;
            if (Math.sign(m.f) === Math.sign(flo)) { lo = mid; flo = m.f; } else hi = mid;
          }
          const q1r = 0.5 * (lo + hi), r = at(q1r, k);
          if (r && Math.abs(r.f) < 1e-6) finish(q1r, r.q5, r.phi);
        }
        prev = cur ? { v: cur } : null;
      }
    }
    return out;
  }

  /** Best solution (feasible first, then the preferred configuration, then the nearest to q). */
  solveNeedle(T, d, s, q, { strict = false } = {}) {
    const sols = this.needleSolutions(T, normalize(d), s, q[4]).map((raw) => {
      const qs = raw.map((v, i) => {
        let best = v;
        for (const k of [-360, 360]) if (Math.abs(v + k - q[i]) < Math.abs(best - q[i])) best = v + k;
        return best;
      });
      return this.check([...qs, s]);
    });
    const miss = (sol) => { const br = this.branchOf(sol.q); return Object.keys(br).filter((k) => br[k] !== !!this.ikBranch[k]).length; };
    const pool = strict ? sols.filter((sol) => miss(sol) === 0) : sols;
    if (!pool.length) {
      const type = this.needleOnAxis ? 'orientation' : 'unreachable';
      return { ...this.check(q, [{ leg: 0, type, value: 0 }]), platform: this.platformPose(q) };
    }
    const dist = (sol) => sol.q.reduce((acc, v, i) => acc + Math.abs(v - q[i]) / (this.joints[i].max - this.joints[i].min), 0);
    pool.sort((x, y) => (y.ok - x.ok) || (miss(x) - miss(y)) || (dist(x) - dist(y)));
    return { ...pool[0], platform: this.platformPose(pool[0].q) };
  }

  /** Joints for the needle tip at `tip` along the needle direction of flange orientation R; the roll
   *  about the needle follows from the arm. */
  ikTip(tip, R, q, opts) {
    return this.solveNeedle(tip, mulMV(R, this.needle.dir), q[this.ins], q, opts);
  }

  /** Needle direction the arm can take at `target`: with the needle along the roll axis, `dir` turned
   *  into the vertical plane through the yaw axis and the target. */
  reachableDirection(target, dir) {
    dir = normalize(dir);
    if (!this.needleOnAxis) return dir;
    const h = Math.hypot(target[0], target[1]);
    const hd = Math.hypot(dir[0], dir[1]);
    const e = h > 1 ? [target[0] / h, target[1] / h, 0] : hd > 1e-9 ? [dir[0] / hd, dir[1] / hd, 0] : [1, 0, 0];
    const perp = [-e[1], e[0], 0];
    const proj = sub(dir, scale(perp, dot(dir, perp)));
    return Math.hypot(...proj) > 1e-6 ? normalize(proj) : dir;
  }

  planNeedle(target, dir, { depth = null } = {}) {
    dir = this.reachableDirection(target, dir);
    const travel = Math.min(depth ?? this.cfg.insertionTravel, this.needle.max - this.needle.min);
    const d = this.needle.min + travel;
    const fin = this.solveNeedle(target, dir, d, this.readyJoints());
    const qRetracted = [...fin.q];
    qRetracted[this.ins] = this.needle.min;
    return {
      ok: fin.ok, violations: fin.violations, margin: fin.margin, q: fin.q, qRetracted,
      insertPath: [qRetracted, fin.q], platform: fin.platform, depth: d - this.needle.min, roll: 0,
      dir: this.fk(fin.q).dir, target,
    };
  }
}
