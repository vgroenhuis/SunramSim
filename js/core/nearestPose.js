// Nearest reachable needle pose: when a Cartesian setpoint cannot be reached exactly, the robot
// goes as close to it as its joint ranges (and leg/joint checks) allow. Damped least squares in
// joint space, started from the current (reachable) joints, so the robot slides along the edge
// of its workspace towards the setpoint and keeps its IK configuration.

import { sub, scale, cross, norm, normalize, dot, mulMM, transpose, mulMV, solve } from './la.js';

/** Rotation vector (axis * angle, rad) of R. */
export function logSO3(R) {
  const c = Math.max(-1, Math.min(1, (R[0][0] + R[1][1] + R[2][2] - 1) / 2));
  const th = Math.acos(c);
  const v = [R[2][1] - R[1][2], R[0][2] - R[2][0], R[1][0] - R[0][1]];
  if (th < 1e-6) return scale(v, 0.5);
  if (Math.PI - th < 1e-4) {
    // Near a half turn: axis from the diagonal.
    const k = [0, 1, 2].reduce((a, i) => (R[i][i] > R[a][a] ? i : a), 0);
    const a = [0, 0, 0];
    a[k] = Math.sqrt(Math.max(0, (R[k][k] + 1) / 2));
    for (let i = 0; i < 3; i++) if (i !== k) a[i] = (R[i][k] + R[k][i]) / (4 * a[k]);
    return scale(a, th / norm(a));
  }
  return scale(v, th / (2 * Math.sin(th)));
}

/** Joint indices that change the needle insertion (kept fixed: the setpoint is about the needle's pose). */
export function insertionJoints(robot, q) {
  if (Number.isInteger(robot.ins)) return [robot.ins];
  if (!robot.insertion) return [];
  const d0 = robot.insertion(q);
  return q.map((_, i) => i).filter((i) => {
    const t = [...q];
    t[i] += 1;
    return Math.abs(robot.insertion(t) - d0) > 1e-9;
  });
}

/**
 * Pose error between the needle at joints q and the goal {tip, R}: position (mm) and orientation
 * (rad, weighted by `w` mm/rad). With `dirOnly` only the needle direction counts, not the roll
 * about it (robots with fewer than six positioning joints set that roll themselves).
 */
function poseError(robot, fk, q, goal, w, dirOnly) {
  const nb = robot.needleAt(fk.platform, q);
  const ep = sub(goal.tip, nb.tip);
  let eo;
  if (dirOnly) {
    const gd = mulMV(goal.R, robot.needle.dir);
    const c = cross(nb.dir, gd), s = norm(c), ang = Math.atan2(s, dot(nb.dir, gd));
    if (s > 1e-9) eo = scale(c, ang / s);
    else eo = ang < 1 ? [0, 0, 0] : scale(normalize(cross(nb.dir, Math.abs(nb.dir[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0])), Math.PI); // opposite: any perpendicular axis
  } else {
    eo = logSO3(mulMM(goal.R, transpose(fk.platform.R)));
  }
  return [...ep, ...scale(eo, w)];
}

const sq = (e) => e.reduce((a, v) => a + v * v, 0);

/**
 * Joints that bring the needle as close as possible to `goal` ({tip, R} in the base frame), from
 * the reachable joints q0. Returns { q, platform, posErr (mm), angErr (rad), improved }.
 */
export function nearestReachable(robot, goal, q0, { platform0, w = 100, iterations = 60, dirOnly = robot.joints.length < 7 } = {}) {
  const J = robot.joints;
  const fixed = new Set(robot.tipUsesInsertion ? [] : insertionJoints(robot, q0));
  const free = q0.map((_, i) => i).filter((i) => !fixed.has(i));
  const span = J.map((j) => j.max - j.min);
  const valid = (q, guess) => {
    const fk = robot.fk(q, guess);
    if (!fk.ok) return null;
    const ik = robot.inverse(fk.platform, q);
    return ik.ok ? fk : null;
  };
  let q = [...q0];
  let fk = valid(q, platform0) || robot.fk(q, platform0);
  let e = poseError(robot, fk, q, goal, w, dirOnly);
  let cost = sq(e);
  const cost0 = cost;
  let lambda = 1e-2;
  for (let it = 0; it < iterations && cost > 1e-6; it++) {
    // Numerical Jacobian in joint units scaled by each joint's range.
    const cols = free.map((i) => {
      const h = 1e-4 * span[i];
      const t = [...q];
      t[i] = q[i] + h <= J[i].max ? q[i] + h : q[i] - h;
      const f = robot.fk(t, fk.platform);
      if (!f.ok) return e.map(() => 0);
      const et = poseError(robot, f, t, goal, w, dirOnly);
      const s = span[i] / (t[i] - q[i]);
      return et.map((v, k) => -(v - e[k]) * s); // d(pose)/d(scaled joint)
    });
    const n = free.length;
    const JtJ = Array.from({ length: n }, (_, a) => Array.from({ length: n }, (_, b) => cols[a].reduce((s, v, k) => s + v * cols[b][k], 0)));
    const Jte = cols.map((c) => c.reduce((s, v, k) => s + v * e[k], 0));
    const scaleJ = Math.max(1e-9, ...JtJ.map((r, a) => r[a]));
    let accepted = false;
    for (let tries = 0; tries < 8 && !accepted; tries++) {
      // Active set: joints at a limit that the step would push further are held there.
      const held = new Set();
      let dx;
      for (let pass = 0; pass <= n; pass++) {
        const A = JtJ.map((r, a) => r.map((v, b) => (held.has(a) || held.has(b) ? (a === b ? 1 : 0) : v + (a === b ? lambda * scaleJ : 0))));
        dx = solve(A, Jte.map((v, a) => (held.has(a) ? 0 : v)));
        if (!dx) break;
        const out = free.map((i, a) => a).filter((a) => !held.has(a)
          && ((q[free[a]] <= J[free[a]].min + 1e-9 && dx[a] < 0) || (q[free[a]] >= J[free[a]].max - 1e-9 && dx[a] > 0)));
        if (!out.length) break;
        out.forEach((a) => held.add(a));
      }
      if (!dx) { lambda *= 10; continue; }
      const t = [...q];
      free.forEach((i, a) => { t[i] = Math.min(J[i].max, Math.max(J[i].min, q[i] + dx[a] * span[i])); });
      const f = valid(t, fk.platform);
      if (f) {
        const et = poseError(robot, f, t, goal, w, dirOnly);
        const c = sq(et);
        if (c < cost) {
          const gain = cost - c;
          q = t; fk = f; e = et; cost = c;
          lambda = Math.max(1e-6, lambda / 3);
          accepted = true;
          if (gain < 1e-7 * Math.max(1, cost)) it = iterations; // converged
          break;
        }
      }
      lambda *= 4;
    }
    if (!accepted) break;
  }
  return {
    q, platform: fk.platform,
    posErr: norm(e.slice(0, 3)), angErr: norm(e.slice(3)) / w,
    improved: cost < cost0 - 1e-9,
  };
}
