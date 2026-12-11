/**
 * Dynamic, Deterministic Collision-Free Motion Planner for ATLAS-6R.
 *
 * Pure ES module (no Node-only `fs` imports) so it runs identically in:
 *   - Headless CLI (`npm run sim`, `npm run benchmark`, `npm run validate`)
 *   - Browser 3D Dashboard (`npm run dev`)
 *   - Private evaluator
 */

/**
 * Deterministic 32-bit PRNG (Mulberry32) so planning is 100% repeatable.
 * @param {number} seed
 */
function createRng(seed = 0x9e3779b9) {
  let state = seed >>> 0;
  return () => {
    state = (state + 0x6d2b79f5) >>> 0;
    let t = Math.imul(state ^ (state >>> 15), 1 | state);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/**
 * Euclidean distance in 6-DOF joint space.
 * @param {number[]} a
 * @param {number[]} b
 */
export function jointDistance(a, b) {
  let sum = 0;
  for (let i = 0; i < 6; i++) {
    const d = a[i] - b[i];
    sum += d * d;
  }
  return Math.sqrt(sum);
}

/**
 * Simulated move time (without 0.15s overhead) between two joint states at speedScale=1.0.
 * @param {number[]} a
 * @param {number[]} b
 * @param {number[]} maxSpeeds
 */
export function jointTimeCost(a, b, maxSpeeds) {
  let maxT = 0;
  for (let i = 0; i < 6; i++) {
    const t = Math.abs(a[i] - b[i]) / maxSpeeds[i];
    if (t > maxT) maxT = t;
  }
  return maxT;
}

/**
 * Linearly interpolate between two 6-DOF joint configurations.
 * @param {number[]} a
 * @param {number[]} b
 * @param {number} t
 */
function lerpJoints(a, b, t) {
  const out = new Array(6);
  for (let i = 0; i < 6; i++) {
    out[i] = a[i] + (b[i] - a[i]) * t;
  }
  return out;
}

/**
 * Check whether a static joint configuration is collision-free.
 */
export function isStateFree(tools, joints, safetyMargin = 0) {
  const res = tools.checkCollision(joints, { safetyMargin });
  return Boolean(res.ok && !res.data.colliding);
}

/**
 * Check whether a swept joint-space segment is collision-free.
 */
export function isSegmentFree(tools, fromJoints, toJoints, safetyMargin = 0) {
  const res = tools.checkCollision({ fromJoints, toJoints }, { safetyMargin });
  return Boolean(res.ok && !res.data.colliding);
}

/**
 * Solve IK for a top-down pose and pick the closest collision-free branch.
 *
 * @param {object} tools
 * @param {number[]} position [x, y, z]
 * @param {number} yaw
 * @param {number[]} seedJoints
 * @param {number} safetyMargin
 */
export function selectCollisionFreeIK(tools, position, yaw = 0, seedJoints = null, safetyMargin = 0.002) {
  const pose = tools.createTopDownPose(position, yaw);
  const ik = tools.solveIK(pose, seedJoints ? { seedJoints } : {});
  if (!ik.ok || !ik.data?.allSolutions?.length) {
    return null;
  }

  const maxSpeeds = tools.getRobotSpec().joints.map((j) => j.maxVelocity);
  const sorted = seedJoints
    ? [...ik.data.allSolutions].sort(
        (a, b) => jointTimeCost(seedJoints, a.joints, maxSpeeds) - jointTimeCost(seedJoints, b.joints, maxSpeeds),
      )
    : ik.data.allSolutions;

  for (const sol of sorted) {
    if (isStateFree(tools, sol.joints, safetyMargin)) {
      return sol.joints;
    }
  }

  // Fallback with zero safety margin for tight pick/place clearances
  if (safetyMargin > 0) {
    for (const sol of sorted) {
      if (isStateFree(tools, sol.joints, 0)) {
        return sol.joints;
      }
    }
  }

  return null;
}

/**
 * Greedily shortcut a joint-space path while preserving swept collision-freedom.
 */
export function shortcutPath(tools, path, safetyMargin = 0.002) {
  if (path.length <= 2) return path;

  const result = [path[0]];
  let i = 0;
  while (i < path.length - 1) {
    let next = i + 1;
    for (let j = path.length - 1; j > i + 1; j--) {
      if (isSegmentFree(tools, path[i], path[j], safetyMargin)) {
        next = j;
        break;
      }
    }
    result.push(path[next]);
    i = next;
  }
  return result;
}

/**
 * Fast heuristic Cartesian-guided via-point search for 1-hop or 2-hop detours.
 * Handles overhead barriers, tall pillars, and inner-corridor blocks cleanly.
 */
function tryHeuristicViaPoints(tools, startJoints, goalJoints, env, safetyMargin) {
  const startTcp = tools.computeFK(startJoints).data.tcp.position;
  const goalTcp = tools.computeFK(goalJoints).data.tcp.position;
  const ws = env.workspace;

  const midX = (startTcp[0] + goalTcp[0]) * 0.5;
  const midY = (startTcp[1] + goalTcp[1]) * 0.5;

  const candidatePoints = [];
  const zLevels = [0.58, 0.72, 0.86, 0.44].filter((z) => z <= ws.zMax - 0.05);
  const xBands = [midX, 0.64, 0.72, 0.24, 0.16, 0.36, 0.52].filter(
    (x) => x >= ws.xMin + 0.08 && x <= ws.xMax - 0.08,
  );

  // High overhead and radial detour points along midY and shifted Y
  for (const z of zLevels) {
    for (const x of xBands) {
      candidatePoints.push([x, midY, z]);
    }
    candidatePoints.push([midX, startTcp[1] * 0.5, z]);
    candidatePoints.push([midX, goalTcp[1] * 0.5, z]);
  }

  // Deduplicate and solve collision-free IK
  const viaConfigs = [];
  for (const pt of candidatePoints) {
    const q = selectCollisionFreeIK(tools, pt, 0, startJoints, safetyMargin);
    if (q) viaConfigs.push(q);
  }

  const maxSpeeds = tools.getRobotSpec().joints.map((j) => j.maxVelocity);
  const segmentCost = (a, b) => 0.15 + jointTimeCost(a, b, maxSpeeds);

  // 1-hop check: start -> via -> goal
  let best1 = null;
  let best1Cost = Infinity;
  for (const v of viaConfigs) {
    if (
      isSegmentFree(tools, startJoints, v, safetyMargin) &&
      isSegmentFree(tools, v, goalJoints, safetyMargin)
    ) {
      const cost = segmentCost(startJoints, v) + segmentCost(v, goalJoints);
      if (cost < best1Cost) {
        best1Cost = cost;
        best1 = [startJoints, v, goalJoints];
      }
    }
  }
  if (best1) return best1;

  // 2-hop check: start -> v1 -> v2 -> goal
  const fromStart = viaConfigs.filter((v) => isSegmentFree(tools, startJoints, v, safetyMargin));
  const toGoal = viaConfigs.filter((v) => isSegmentFree(tools, v, goalJoints, safetyMargin));

  let best2 = null;
  let best2Cost = Infinity;
  for (const v1 of fromStart) {
    for (const v2 of toGoal) {
      if (isSegmentFree(tools, v1, v2, safetyMargin)) {
        const cost = segmentCost(startJoints, v1) + segmentCost(v1, v2) + segmentCost(v2, goalJoints);
        if (cost < best2Cost) {
          best2Cost = cost;
          best2 = [startJoints, v1, v2, goalJoints];
        }
      }
    }
  }
  return best2;
}

/**
 * Deterministic Bidirectional RRT-Connect in 6-DOF joint space.
 * Guaranteed fallback for arbitrary obstacle layouts when heuristic detours are blocked.
 */
function planRrtConnect(tools, startJoints, goalJoints, safetyMargin, maxIterations = 600) {
  const spec = tools.getRobotSpec();
  const limits = spec.joints.map((j) => ({ min: j.min, max: j.max }));
  const rng = createRng(133742);
  const stepSize = 0.45;

  const treeA = [{ q: startJoints, parent: -1 }];
  const treeB = [{ q: goalJoints, parent: -1 }];

  function sampleJoints() {
    const q = new Array(6);
    for (let i = 0; i < 6; i++) {
      q[i] = limits[i].min + rng() * (limits[i].max - limits[i].min);
    }
    return q;
  }

  function nearestIndex(tree, target) {
    let bestIdx = 0;
    let bestDist = Infinity;
    for (let i = 0; i < tree.length; i++) {
      const d = jointDistance(tree[i].q, target);
      if (d < bestDist) {
        bestDist = d;
        bestIdx = i;
      }
    }
    return bestIdx;
  }

  function extend(tree, target) {
    const idx = nearestIndex(tree, target);
    const from = tree[idx].q;
    const dist = jointDistance(from, target);
    if (dist < 1e-6) return { status: 'reached', idx };

    const t = Math.min(1, stepSize / dist);
    const next = lerpJoints(from, target, t);
    if (!isStateFree(tools, next, safetyMargin) || !isSegmentFree(tools, from, next, safetyMargin)) {
      return { status: 'trapped', idx };
    }
    tree.push({ q: next, parent: idx });
    const newIdx = tree.length - 1;
    return { status: t >= 1 - 1e-6 ? 'reached' : 'advanced', idx: newIdx };
  }

  function connect(tree, target) {
    let res = extend(tree, target);
    while (res.status === 'advanced') {
      res = extend(tree, target);
    }
    return res;
  }

  function tracePath(tree, idx) {
    const seq = [];
    let cur = idx;
    while (cur !== -1) {
      seq.push(tree[cur].q);
      cur = tree[cur].parent;
    }
    seq.reverse();
    return seq;
  }

  let swap = false;
  for (let iter = 0; iter < maxIterations; iter++) {
    const qRand = iter % 10 === 0 ? (swap ? startJoints : goalJoints) : sampleJoints();
    const tFirst = swap ? treeB : treeA;
    const tSecond = swap ? treeA : treeB;

    const ext = extend(tFirst, qRand);
    if (ext.status !== 'trapped') {
      const conn = connect(tSecond, tFirst[ext.idx].q);
      if (conn.status === 'reached') {
        const pathFirst = tracePath(tFirst, ext.idx);
        const pathSecond = tracePath(tSecond, conn.idx);
        return swap
          ? [...pathSecond, ...pathFirst.slice().reverse().slice(1)]
          : [...pathFirst, ...pathSecond.slice().reverse().slice(1)];
      }
    }
    swap = !swap;
  }

  return null;
}

/**
 * Plan a collision-free joint-space path between `startJoints` and `goalJoints`.
 *
 * @param {object} tools
 * @param {number[]} startJoints
 * @param {number[]} goalJoints
 * @param {object} env Result of `tools.scanEnvironment().data`
 * @param {number} [safetyMargin=0.002]
 * @returns {number[][]} Array of joint-space waypoints starting at `startJoints` and ending at `goalJoints`
 */
export function planJointPath(tools, startJoints, goalJoints, env, safetyMargin = 0.002) {
  if (jointDistance(startJoints, goalJoints) < 1e-5) {
    return [startJoints, goalJoints];
  }

  // 1. Direct swept check
  if (isSegmentFree(tools, startJoints, goalJoints, safetyMargin)) {
    return [startJoints, goalJoints];
  }

  // 2. Heuristic Cartesian-guided via points
  const viaPath = tryHeuristicViaPoints(tools, startJoints, goalJoints, env, safetyMargin);
  if (viaPath) {
    return shortcutPath(tools, viaPath, safetyMargin);
  }

  // 3. Deterministic Bidirectional RRT-Connect fallback
  const rrtPath = planRrtConnect(tools, startJoints, goalJoints, safetyMargin);
  if (rrtPath) {
    return shortcutPath(tools, rrtPath, safetyMargin);
  }

  // 4. Last-resort RRT-Connect with zero safety margin
  if (safetyMargin > 0) {
    const tightRrt = planRrtConnect(tools, startJoints, goalJoints, 0, 800);
    if (tightRrt) {
      return shortcutPath(tools, tightRrt, 0);
    }
  }

  throw new Error('Unable to find a collision-free path between start and goal configurations.');
}

/**
 * Execute a planned joint-space path using `tools.moveJoints`, updating the dashboard preview.
 */
export function executeJointPath(tools, startJoints, goalJoints, env, options = {}) {
  const { speedScale = 0.85, safetyMargin = 0.002 } = options;
  const path = planJointPath(tools, startJoints, goalJoints, env, safetyMargin);

  // Publish 3D TCP waypoints for dashboard visualization
  const tcpWaypoints = path.map((q) => tools.computeFK(q).data.tcp.position);
  tools.setPlannedPath(tcpWaypoints);

  for (let i = 1; i < path.length; i++) {
    const res = tools.moveJoints(path[i], { speedScale });
    if (!res.ok) {
      throw new Error(`moveJoints failed at segment ${i}: ${res.code} — ${res.message}`);
    }
  }
  return path;
}
