/**
 * Motion helpers for the ATLAS-6R mission controller.
 *
 * Core rule: in this simulator a failed move is permanent damage to the score
 * (collisions and IK failures inside moveToPose are counted as violations).
 * So every motion here follows PLAN -> VERIFY -> EXECUTE:
 *   1. solveIK         – list every valid arm configuration for the target
 *   2. checkCollision  – swept check of the whole joint-space path (free, no clock)
 *   3. moveJoints      – only called once a clean path has been found
 *
 * Pure ES module: no Node-only imports, so it runs in the CLI and the browser dashboard.
 */

export const SPEED = Object.freeze({
  transfer: 1.0, // free-space moves (H1: legal max per robot-model maxSpeedScale; REC-02 0.80 cap is false)
  approach: 0.4, // final descents near platforms / the module (kept conservative by design)
});

/** Safety margins tried in order (meters). Larger first, relax only if nothing fits. */
export const DEFAULT_MARGINS = Object.freeze([0.015, 0.008, 0.003]);

// ---------------------------------------------------------------------------
// Small geometry helpers
// ---------------------------------------------------------------------------

/** Wrap an angle to (-PI, PI]. */
export function wrapPi(a) {
  let x = ((a + Math.PI) % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI) - Math.PI;
  if (x <= -Math.PI) x += 2 * Math.PI;
  return x;
}

/** World [x, y, z] -> cylindrical { r, theta, z } around the robot base axis. */
export function toCylindrical([x, y, z]) {
  return { r: Math.hypot(x, y), theta: Math.atan2(y, x), z };
}

/** Cylindrical { r, theta, z } -> world [x, y, z]. */
export function fromCylindrical(r, theta, z) {
  return [r * Math.cos(theta), r * Math.sin(theta), z];
}

/**
 * Gripper yaw for a square-footprint module: the box looks identical every 90°,
 * so reduce its yaw into [-45°, 45°] to keep the wrist twist as small as possible.
 */
export function squareGraspYaw(objectYaw) {
  const q = Math.PI / 2;
  return wrapPi(objectYaw - q * Math.round(objectYaw / q));
}

/** Largest single-joint change between two configurations (rad). */
export function maxJointDelta(a, b) {
  let m = 0;
  for (let i = 0; i < 6; i++) m = Math.max(m, Math.abs(a[i] - b[i]));
  return m;
}

// ---------------------------------------------------------------------------
// Planning (no motion, no sim-clock advance)
// ---------------------------------------------------------------------------

/**
 * Swept collision check of a straight joint-space segment.
 * @returns {{ ok: boolean, minClearance: number, contact?: object, reason?: string }}
 */
export function checkSegment(tools, fromJoints, toJoints, margin = 0) {
  const res = tools.checkCollision({ fromJoints, toJoints }, { safetyMargin: margin });
  if (!res.ok) return { ok: false, minClearance: -Infinity, reason: `${res.code}: ${res.message}` };
  const d = res.data;
  if (d.colliding) {
    const c = d.firstCollision?.contacts?.[0];
    return {
      ok: false,
      minClearance: d.minClearance,
      contact: c,
      reason: c ? `${c.link} vs ${c.obstacle}` : 'colliding',
    };
  }
  return { ok: true, minClearance: d.minClearance };
}

/**
 * Find a joint configuration that puts the TCP at `position` (pointing down, given yaw)
 * AND can be reached from `fromJoints` along a collision-free swept path.
 *
 * IK branches are tried in order of closeness to `fromJoints`, which avoids sudden
 * elbow/wrist flips. Returns the first branch whose path is clean at `margin`.
 */
export function planPoseMove(tools, fromJoints, position, yaw, margin) {
  const ik = tools.solveIK({ position, yaw }, { seedJoints: fromJoints });
  if (!ik.ok) return { ok: false, reason: `IK ${ik.code}` };

  let lastReason = 'no IK branch';
  for (const sol of ik.data.allSolutions) {
    const seg = checkSegment(tools, fromJoints, sol.joints, margin);
    if (seg.ok) {
      return { ok: true, joints: sol.joints, branch: sol.branch, minClearance: seg.minClearance };
    }
    lastReason = seg.reason;
  }
  return { ok: false, reason: lastReason };
}

/**
 * Try `planPoseMove` with progressively smaller safety margins.
 * Deterministic: the margin list and IK branch order are fixed.
 */
export function planPoseMoveWithMargins(tools, fromJoints, position, yaw, margins = DEFAULT_MARGINS) {
  let last = { ok: false, reason: 'not attempted' };
  for (const margin of margins) {
    const plan = planPoseMove(tools, fromJoints, position, yaw, margin);
    if (plan.ok) return { ...plan, margin };
    last = plan;
  }
  return last;
}

// ---------------------------------------------------------------------------
// Execution
// ---------------------------------------------------------------------------

/**
 * Execute an already-verified joint move. Throws if the simulator still rejects it,
 * because continuing after an unexpected failure would only add more violations.
 */
export function executeJoints(tools, joints, speedScale) {
  const res = tools.moveJoints(joints, { speedScale });
  if (!res.ok) throw new Error(`moveJoints rejected a pre-verified path: ${res.code} ${res.message}`);
  return res.data;
}

/**
 * Plan + verify + execute a move of the TCP to `position` (top-down, `yaw`).
 * Throws with a readable reason if no safe path exists — the robot does NOT move in that case.
 */
export function safeMove(tools, position, yaw, { speedScale = SPEED.transfer, margins = DEFAULT_MARGINS, label = 'move' } = {}) {
  const from = tools.getJointPositions().data;
  const plan = planPoseMoveWithMargins(tools, from, position, yaw, margins);
  if (!plan.ok) {
    throw new Error(`[${label}] no safe path to [${position.map((v) => v.toFixed(3)).join(', ')}]: ${plan.reason}`);
  }
  const data = executeJoints(tools, plan.joints, speedScale);
  return { ...data, margin: plan.margin, branch: plan.branch };
}
