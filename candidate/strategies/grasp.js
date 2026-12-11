/**
 * Grasp and placement-correction helpers for the ATLAS-6R mission controller.
 *
 * - graspWithRetry:     closes the gripper, verifies the grasp, and recovers cleanly from
 *                       transient faults (GRIPPER_SLIP_FAULT) by opening, backing off,
 *                       re-perceiving, and re-approaching.
 * - measureGraspOffset: once the module is held, the simulator reports its TRUE pose
 *                       (sensor noise only affects unheld objects). The difference between
 *                       module centre and TCP is how far off-centre we actually gripped.
 * - placementTcpTarget: shifts the TCP release target by that offset so the module
 *                       centre (not the TCP) lands on the destination centre.
 *
 * Pure ES module: no Node-only imports.
 */

import { SPEED, safeMove } from './motion.js';

/** Faults worth retrying: the module is in range, the grasp just did not hold. */
const RETRYABLE_CODES = new Set(['GRIPPER_SLIP_FAULT']);

/**
 * Grasp `targetId` with verification and bounded retries.
 *
 * Preconditions: the TCP is already at the grasp pose above the module, gripper open.
 *
 * On each attempt:
 *   1. closeGripper()
 *   2. inspectGripper() — success ONLY if it reports holding `targetId`
 *      (the return code alone is not trusted)
 *   3. On a retryable fault: openGripper() -> back off to hover -> re-read module pose
 *      -> descend to the (re-measured) grasp pose -> try again.
 *
 * Any other failure (OBJECT_NOT_IN_RANGE, GRASP_ALIGNMENT_ERROR, ...) is not fixed by
 * simply trying again from the same pose, so it aborts with a clear diagnosis.
 *
 * @returns {{ attempts: number, history: Array<{attempt:number, code:string}>, gripper: object }}
 */
export function graspWithRetry(tools, { targetId, yaw, hoverClearance, maxAttempts = 3, note = () => {} }) {
  const history = [];

  for (let attempt = 1; attempt <= maxAttempts; attempt++) {
    const close = tools.closeGripper();
    const gripper = tools.inspectGripper().data;
    history.push({ attempt, code: close.code });

    if (close.ok && gripper.holdingObjectId === targetId) {
      note(`grasp attempt ${attempt}: OK (quality=${gripper.graspQuality})`);
      return { attempts: attempt, history, gripper };
    }

    note(`grasp attempt ${attempt}: ${close.code} (contact=${gripper.contactDetected}, quality=${gripper.graspQuality})`);

    if (!RETRYABLE_CODES.has(close.code)) {
      throw new Error(`Grasp failed with non-retryable ${close.code}: ${close.message ?? ''}`);
    }
    if (attempt === maxAttempts) break;

    // Clean recovery: release the jaws, back off, re-perceive, re-approach.
    const open = tools.openGripper();
    if (!open.ok) throw new Error(`Could not reopen gripper after ${close.code}: ${open.message ?? ''}`);

    const tcp = tools.getEndEffectorPose().data.position;
    safeMove(tools, [tcp[0], tcp[1], tcp[2] + hoverClearance], yaw, { speedScale: SPEED.approach, label: `retry-${attempt}-backoff` });

    const pose = tools.getObjectPose(targetId);
    if (!pose.ok) throw new Error(`Lost track of ${targetId}: ${pose.message}`);
    const p = pose.data.position;
    safeMove(tools, [p[0], p[1], p[2] + hoverClearance], yaw, { speedScale: SPEED.approach, label: `retry-${attempt}-hover` });
    safeMove(tools, [...p], yaw, { speedScale: SPEED.approach, label: `retry-${attempt}-descend` });
  }

  throw new Error(`Grasp failed after ${maxAttempts} attempts: ${history.map((h) => h.code).join(', ')}`);
}

/**
 * World-frame vector from TCP to the held module's centre.
 *
 * Valid while the TCP keeps the same orientation (top-down, same yaw) as at grasp time:
 * the module is rigidly attached, so this vector does not change during the carry.
 */
export function measureGraspOffset(tools, targetId) {
  const obj = tools.getObjectPose(targetId);
  if (!obj.ok || !obj.data.held) throw new Error(`${targetId} is not reported as held; cannot measure grasp offset.`);
  const tcp = tools.getEndEffectorPose().data.position;
  const c = obj.data.position;
  return [c[0] - tcp[0], c[1] - tcp[1], c[2] - tcp[2]];
}

/**
 * TCP position that puts the held module's centre at `dest.position` + `releaseGap` in Z.
 * `dest.position` is where the module centre should rest on the destination platform.
 */
export function placementTcpTarget(dest, offset, releaseGap) {
  return [
    dest.position[0] - offset[0],
    dest.position[1] - offset[1],
    dest.position[2] + releaseGap - offset[2],
  ];
}

/**
 * Predict the placement result from the module's live (held, noise-free) pose
 * BEFORE opening the gripper, so a bad release can be caught instead of committed.
 */
export function predictPlacement(tools, targetId, dest) {
  const c = tools.getObjectPose(targetId).data.position;
  const xyError = Math.hypot(c[0] - dest.position[0], c[1] - dest.position[1]);
  const dropHeight = c[2] - dest.position[2]; // dest.position[2] is the resting centre height
  return { xyError, dropHeight, centre: c };
}
