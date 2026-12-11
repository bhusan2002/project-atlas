/**
 * Obstacle-aware route planner for the ATLAS-6R (Level 1).
 *
 * Idea (cylindrical "corridor" search)
 * ------------------------------------
 * The robot base sits at the origin, so positions are described as (r, θ, z):
 *   r = horizontal distance from the base, θ = angle around the base, z = height.
 * Pick and place are at different θ; obstacles usually stand somewhere in between.
 * A transfer route enters a "corridor" (r*, z*) above/beside the pick, rotates the
 * base from θ_pick to θ_place inside that corridor, then exits above the place:
 *
 *   start ─► (r*, θ_pick, z*) ─► (r*, θ_place, z*) ─► goal          ("diagonal" shape)
 *   start ─► (r_s, θ_pick, z*) ─► (r*, θ_pick, z*) ─► (r*, θ_place, z*)
 *         ─► (r_g, θ_place, z*) ─► goal                              ("vertical" shape)
 *
 * Candidate corridor radii and heights are DERIVED FROM env.obstacles every run:
 *   - over:    z* so the carried module's bottom clears an obstacle's top
 *   - inside:  r* just inside an obstacle's nearest edge to the base
 *   - outside: r* just outside an obstacle's farthest edge
 * plus a generic coarse r/z ladder as fallback for layouts the derived values miss.
 *
 * Every candidate is:
 *   1. solved with IK at each waypoint (unreachable / joint-limit candidates are dropped),
 *   2. ranked by estimated joint travel (cheapest first, deterministic tie-break),
 *   3. verified segment-by-segment with the simulator's swept checkCollision, which tests
 *      EVERY robot link (upper arm, forearm, wrist, gripper) and the carried module
 *      against obstacles, platforms, the table, workspace bounds and self-collision.
 * Safety margins are relaxed only if no candidate passes at the larger margin.
 *
 * Nothing here moves the robot. The controller executes the returned joint waypoints.
 * Pure ES module: no Node-only imports, no randomness.
 */

import { DEFAULT_MARGINS, checkSegment, fromCylindrical, toCylindrical } from './motion.js';

const DERIVED_CLEARANCE_R = 0.075; // m: carried-box half-diagonal (~0.05) + gripper radius-ish buffer
const DERIVED_CLEARANCE_Z = 0.045; // m: extra height above an obstacle top for the carried module
const DEFAULT_BRANCHES_PER_WAYPOINT = 2; // IK branches explored per waypoint during verification
const FINAL_SEGMENT_MARGIN = 0.008; // m: margin for the touch-down portion of the final descent (module ends ~12 mm above the platform solid)
const START_SEGMENT_MARGIN = 0.003; // m: margin for the lift-off portion when a route starts at grasp height (module starts ~4 mm above the platform solid)
const NEAR_CONTACT_FRACTION = 0.3;  // fraction of a lift-off / touch-down segment that gets the smaller near-contact margin

/** Linear interpolation between two joint configurations (the simulator's joint-space motion). */
function lerpJoints(a, b, t) {
  return a.map((v, i) => v + (b[i] - v) * t);
}
const LADDER_R = [0.30, 0.38, 0.46, 0.54, 0.62, 0.70];
const LADDER_Z_STEP = 0.08;

// ---------------------------------------------------------------------------
// Obstacle geometry (in the robot's cylindrical frame)
// ---------------------------------------------------------------------------

/** Footprint corners [x, y] of a (possibly yawed) box obstacle. */
function boxCorners(obs) {
  const [cx, cy] = obs.position;
  const [sx, sy] = obs.size || [0.1, 0.1, 0.1];
  const c = Math.cos(obs.yaw || 0);
  const s = Math.sin(obs.yaw || 0);
  return [[1, 1], [1, -1], [-1, -1], [-1, 1]].map(([u, v]) => {
    const lx = (u * sx) / 2;
    const ly = (v * sy) / 2;
    return [cx + c * lx - s * ly, cy + s * lx + c * ly];
  });
}

/** Distance from the origin to segment a-b in 2D. */
function originToSegment(a, b) {
  const dx = b[0] - a[0];
  const dy = b[1] - a[1];
  const len2 = dx * dx + dy * dy;
  const t = len2 > 0 ? Math.max(0, Math.min(1, -(a[0] * dx + a[1] * dy) / len2)) : 0;
  return Math.hypot(a[0] + t * dx, a[1] + t * dy);
}

/**
 * Radial extent and top height of an obstacle as seen from the robot base.
 * @returns {{ id: string, rMin: number, rMax: number, top: number, thetaMin: number, thetaMax: number }}
 */
export function describeObstacle(obs) {
  if (obs.type === 'cylinder') {
    const [cx, cy, cz] = obs.position;
    const d = Math.hypot(cx, cy);
    const half = d > obs.radius ? Math.asin(obs.radius / d) : Math.PI;
    const th = Math.atan2(cy, cx);
    return {
      id: obs.id,
      rMin: Math.max(0, d - obs.radius),
      rMax: d + obs.radius,
      top: cz + obs.height / 2,
      thetaMin: th - half,
      thetaMax: th + half,
    };
  }
  const corners = boxCorners(obs);
  const sizeZ = (obs.size || [0.1, 0.1, 0.1])[2];
  const rMax = Math.max(...corners.map(([x, y]) => Math.hypot(x, y)));
  let rMin = Math.min(...corners.map((p, i) => originToSegment(p, corners[(i + 1) % 4])));
  // Origin inside the footprint -> the obstacle surrounds the base axis.
  const inside = corners.every((p, i) => {
    const q = corners[(i + 1) % 4];
    return (q[0] - p[0]) * (0 - p[1]) - (q[1] - p[1]) * (0 - p[0]) >= 0;
  }) || corners.every((p, i) => {
    const q = corners[(i + 1) % 4];
    return (q[0] - p[0]) * (0 - p[1]) - (q[1] - p[1]) * (0 - p[0]) <= 0;
  });
  if (inside) rMin = 0;
  const thetas = corners.map(([x, y]) => Math.atan2(y, x));
  return {
    id: obs.id,
    rMin,
    rMax,
    top: obs.position[2] + sizeZ / 2,
    thetaMin: Math.min(...thetas),
    thetaMax: Math.max(...thetas),
  };
}

/** Does the obstacle's angular span overlap the base sweep between thetaA and thetaB? */
function overlapsSweep(desc, thetaA, thetaB, pad = 0.35) {
  const lo = Math.min(thetaA, thetaB) - pad;
  const hi = Math.max(thetaA, thetaB) + pad;
  return desc.thetaMax >= lo && desc.thetaMin <= hi;
}

/** Round to 1 mm and deduplicate, keeping a stable sorted order (determinism). */
function uniqueSorted(values) {
  return [...new Set(values.map((v) => Math.round(v * 1000) / 1000))].sort((a, b) => a - b);
}

// ---------------------------------------------------------------------------
// Candidate generation
// ---------------------------------------------------------------------------

/**
 * Build corridor candidates from the live environment.
 * @param {object} p
 * @param {number[]} p.startTcp   current TCP [x,y,z] (module already held, lifted)
 * @param {number[]} p.goalTcp    TCP above the release point
 * @param {object[]} p.obstacles  env.obstacles
 * @param {number}   p.carriedBelowTcp  how far the carried module's bottom hangs below the TCP (m, positive)
 */
export function generateCorridorCandidates({ startTcp, goalTcp, obstacles, carriedBelowTcp, workspace }) {
  const S = toCylindrical(startTcp);
  const G = toCylindrical(goalTcp);
  const relevant = obstacles.map(describeObstacle).filter((d) => overlapsSweep(d, S.theta, G.theta));

  const zFloor = Math.max(S.z, G.z);
  const zCeil = Math.min(0.95, (workspace?.zMax ?? 1.15) - 0.15);

  // Heights: current hover levels, "over each obstacle", and a generic ladder.
  const zDerived = relevant.map((d) => d.top + carriedBelowTcp + DERIVED_CLEARANCE_Z);
  const zLadder = [];
  for (let z = zFloor; z <= zCeil + 1e-9; z += LADDER_Z_STEP) zLadder.push(z);
  const zs = uniqueSorted([S.z, G.z, ...zDerived, ...zLadder]).filter((z) => z >= zFloor - 1e-9 && z <= zCeil);

  // Radii: pick/place radii, "inside" and "outside" each obstacle, and a generic ladder.
  const rDerived = relevant.flatMap((d) => [d.rMin - DERIVED_CLEARANCE_R, d.rMax + DERIVED_CLEARANCE_R]);
  const rs = uniqueSorted([S.r, G.r, ...rDerived, ...LADDER_R]).filter((r) => r >= 0.22 && r <= 0.85);

  const candidates = [];
  for (const z of zs) {
    for (const r of rs) {
      const enter = fromCylindrical(r, S.theta, z);
      const exit = fromCylindrical(r, G.theta, z);
      candidates.push({
        label: `diagonal r=${r.toFixed(3)} z=${z.toFixed(3)}`,
        r, z, shape: 'diagonal',
        waypoints: [enter, exit, goalTcp],
      });
      candidates.push({
        label: `vertical r=${r.toFixed(3)} z=${z.toFixed(3)}`,
        r, z, shape: 'vertical',
        waypoints: [
          fromCylindrical(S.r, S.theta, z),
          enter,
          exit,
          fromCylindrical(G.r, G.theta, z),
          goalTcp,
        ],
      });
    }
  }
  // Direct move is always considered first-class (cheapest when nothing is in the way).
  candidates.unshift({ label: 'direct', r: G.r, z: G.z, shape: 'direct', waypoints: [goalTcp] });
  return { candidates, relevantObstacles: relevant };
}

// ---------------------------------------------------------------------------
// Ranking & verification
// ---------------------------------------------------------------------------

/**
 * Estimated execution time of a joint chain, mirroring the documented motion model
 * (per joint trapezoidal/triangular profile from maxVelocity/maxAcceleration scaled by
 * speedScale; the slowest joint sets the duration; plus the fixed per-command overhead).
 * The final segment uses the final-descent speed when the route ends with a descent.
 */
function estimateChainTime(spec, chain, speeds, hasFinalDescent) {
  let total = 0;
  for (let k = 1; k < chain.length; k++) {
    const s = hasFinalDescent && k === chain.length - 1 ? speeds.final : speeds.transfer;
    let seg = 0;
    for (let i = 0; i < 6; i++) {
      const dq = Math.abs(chain[k][i] - chain[k - 1][i]);
      if (dq < 1e-9) continue;
      const v = spec.joints[i].maxVelocity * s;
      const a = spec.joints[i].maxAcceleration * s;
      const t = dq <= (v * v) / a ? 2 * Math.sqrt(dq / a) : dq / v + v / a;
      seg = Math.max(seg, t);
    }
    total += seg + spec.timing.moveCommandOverhead;
  }
  return total;
}

/** Sum of absolute joint changes along a chain of configurations. */
function chainTravel(chain) {
  let total = 0;
  for (let k = 1; k < chain.length; k++) {
    for (let i = 0; i < 6; i++) total += Math.abs(chain[k][i] - chain[k - 1][i]);
  }
  return total;
}

/**
 * Cheap pre-pass: IK-only (no collision). Returns the nearest-branch joint chain and its
 * joint travel, or null if any waypoint is unreachable / violates joint limits.
 */
function estimateCandidate(tools, startJoints, waypoints, yawFor) {
  const chain = [startJoints];
  for (const p of waypoints) {
    const ik = tools.solveIK({ position: p, yaw: yawFor(p) }, { seedJoints: chain[chain.length - 1] });
    if (!ik.ok) return null;
    chain.push(ik.data.joints);
  }
  return { chain, travel: chainTravel(chain) };
}

/**
 * Verify a waypoint sequence with swept collision checks, exploring the nearest
 * `branches` IK branches at each waypoint (small depth-first search).
 * @returns {{ joints: number[][], minClearance: number } | null}
 */
function verifyCandidate(tools, startJoints, waypoints, yawFor, margin, budget, { nearEndMargin = null, nearStartMargin = null, branches = DEFAULT_BRANCHES_PER_WAYPOINT } = {}) {
  const result = [];
  let minClearance = Infinity;
  const lastIdx = waypoints.length - 1;

  // Segment check with optional "near-contact" portions: only the part of the segment that is
  // physically close to a platform (lift-off at the start, touch-down at the end) gets the
  // smaller margin; the rest keeps the full margin. Exact, because joint motion is linear
  // interpolation, so a sub-segment's swept check is the sub-path of the full move.
  const checkLeg = (k, from, to) => {
    const startNear = k === 0 && nearStartMargin != null ? nearStartMargin : null;
    const endNear = k === lastIdx && nearEndMargin != null ? nearEndMargin : null;
    if (startNear == null && endNear == null) return checkSegment(tools, from, to, margin);
    const tA = startNear != null ? NEAR_CONTACT_FRACTION : 0;
    const tB = endNear != null ? 1 - NEAR_CONTACT_FRACTION : 1;
    const parts = [];
    if (tA > 0) parts.push([0, tA, startNear]);
    if (tB > tA) parts.push([tA, tB, margin]);
    if (tB < 1) parts.push([tB, 1, endNear]);
    let minC = Infinity;
    for (const [a, b, m] of parts) {
      const seg = checkSegment(tools, lerpJoints(from, to, a), lerpJoints(from, to, b), m);
      if (!seg.ok) return seg;
      minC = Math.min(minC, seg.minClearance);
    }
    return { ok: true, minClearance: minC };
  };

  const dfs = (k, fromJoints) => {
    if (k === waypoints.length) return true;
    const ik = tools.solveIK({ position: waypoints[k], yaw: yawFor(waypoints[k]) }, { seedJoints: fromJoints });
    if (!ik.ok) return false;
    for (const sol of ik.data.allSolutions.slice(0, branches)) {
      if (budget.checks-- <= 0) return false;
      const seg = checkLeg(k, fromJoints, sol.joints);
      if (!seg.ok) continue;
      result.push(sol.joints);
      const prevMin = minClearance;
      minClearance = Math.min(minClearance, seg.minClearance);
      if (dfs(k + 1, sol.joints)) return true;
      result.pop();
      minClearance = prevMin;
    }
    return false;
  };

  return dfs(0, startJoints) ? { joints: result, minClearance } : null;
}

/**
 * Plan a collision-free route from the CURRENT robot configuration to `goalTcp`.
 * Used for both the empty-gripper approach and the loaded carry (the simulator includes
 * the held module in collision checks automatically once it is grasped).
 *
 * @returns {{ ok: true, joints: number[][], waypoints: number[][], label: string, margin: number,
 *             rank: number, evaluated: number, ranked: number }
 *          | { ok: false, reason: string, evaluated: number, ranked: number }}
 */
export function planRoute(tools, { goalTcp, finalTcp = null, startsInContact = false, yaw, yawAt = null, obstacles, workspace, carriedBelowTcp, margins = DEFAULT_MARGINS, maxChecks = 6000, branchesPerWaypoint = DEFAULT_BRANCHES_PER_WAYPOINT, speeds = { transfer: 1.0, final: 0.4 }, rankBy = 'travel' }) {
  const startJoints = tools.getJointPositions().data;
  const startTcp = tools.getEndEffectorPose().data.position;
  // Gripper yaw per waypoint: constant by default, or a function (e.g. H2 "yaw follows the base").
  const yawFor = typeof yawAt === "function" ? yawAt : () => yaw;
  const generated = generateCorridorCandidates({
    startTcp, goalTcp, obstacles, carriedBelowTcp, workspace,
  });
  const { relevantObstacles } = generated;
  // Optional final vertical segment (hover -> grasp/release height). Appending it to EVERY
  // candidate means a route is only accepted if the arm configuration it arrives in at the
  // hover point can also descend collision-free (avoids "arrived, but cannot go down").
  const candidates = finalTcp
    ? generated.candidates.map((c) => ({ ...c, waypoints: [...c.waypoints, finalTcp] }))
    : generated.candidates;

  // 1. IK pre-pass + rank by joint travel (default) or estimated execution time (rankBy: time), then
  //    generation order (stable, deterministic). Time uses the documented motion model.
  const spec = tools.getRobotSpec();
  const ranked = [];
  candidates.forEach((c, idx) => {
    const est = estimateCandidate(tools, startJoints, c.waypoints, yawFor);
    if (est) ranked.push({ ...c, travel: est.travel, time: estimateChainTime(spec, est.chain, speeds, Boolean(finalTcp)), idx });
  });
  // H4 measured (Level 2): rankBy 'time' gave -0.8% simTime but +3.3% joint and +3.0% path vs
  // rankBy 'travel', so 'travel' is the default. 'time' stays available as an option.
  ranked.sort(rankBy === 'time'
    ? (a, b) => a.time - b.time || a.travel - b.travel || a.idx - b.idx
    : (a, b) => a.travel - b.travel || a.idx - b.idx);

  // 2. Verify in rank order; largest margin first.
  // Budget is reset per margin pass so a smaller margin always gets a fair chance.
  let evaluated = 0;
  let budgetExhausted = false;
  for (const margin of margins) {
    const budget = { checks: maxChecks };
    const finalMargin = finalTcp ? Math.min(margin, FINAL_SEGMENT_MARGIN) : margin;
    const segOpts = {
      nearEndMargin: finalTcp ? finalMargin : null,
      nearStartMargin: startsInContact ? Math.min(margin, START_SEGMENT_MARGIN) : null,
      branches: branchesPerWaypoint,
    };
    for (const [rankIdx, c] of ranked.entries()) {
      evaluated++;
      const v = verifyCandidate(tools, startJoints, c.waypoints, yawFor, margin, budget, segOpts);
      if (v) {
        // Note: the safety guarantee is `margin` (every segment passed the swept check with all
        // obstacles inflated by it). The engine's minClearance number is NOT reported: for the
        // carried box it comes from the first separating SAT axis, which can underestimate distance.
        return {
          ok: true,
          joints: v.joints,
          waypoints: c.waypoints,
          label: c.label,
          margin,
          finalMargin,
          travel: c.travel,
          estTime: c.time,
          rank: rankIdx + 1, // position in the cost ranking within the successful margin pass
          evaluated,         // total candidates verified across all margin passes
          ranked: ranked.length,
          relevantObstacles: relevantObstacles.map((d) => d.id),
        };
      }
      if (budget.checks <= 0) {
        budgetExhausted = true;
        break; // move on to the next (smaller) margin pass
      }
    }
  }
  const why = budgetExhausted ? ' (collision-check budget exhausted in at least one margin pass)' : '';
  return { ok: false, reason: `no collision-free corridor among ${ranked.length} reachable candidates${why}`, evaluated, ranked: ranked.length };
}
