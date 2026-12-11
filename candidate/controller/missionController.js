/**
 * PROJECT ATLAS — Candidate Mission Controller (Level 1)
 *
 * Pure, deterministic ES module controller for ATLAS-6R.
 * Works identically in headless CLI, browser 3D dashboard, and official evaluator.
 */

import {
  executeJointPath,
  selectCollisionFreeIK,
} from '../strategies/motionPlanner.js';

/**
 * Sample object pose (averages multiple readings when sensor uncertainty is active
 * without introducing artificial XY bias).
 */
function readObjectPose(tools, objectId, samples = 5) {
  const first = tools.getObjectPose(objectId);
  if (!first.ok) {
    throw new Error(`Failed to read pose for "${objectId}": ${first.code} — ${first.message}`);
  }
  const base = first.data;
  if (!base.uncertainty || samples <= 1) {
    return base;
  }

  let sx = base.position[0];
  let sy = base.position[1];
  let sz = base.position[2];
  let count = 1;

  for (let i = 1; i < samples; i++) {
    const r = tools.getObjectPose(objectId);
    if (r.ok) {
      sx += r.data.position[0];
      sy += r.data.position[1];
      sz += r.data.position[2];
      count++;
    }
  }

  return {
    ...base,
    position: [sx / count, sy / count, sz / count],
  };
}

/**
 * Move smoothly in Cartesian linear mode when clear, falling back to joint-space
 * collision-free planning if an obstacle blocks the linear segment.
 */
function moveLinearOrPlan(tools, targetPos, yaw, env, speedScale = 0.65, safetyMargin = 0) {
  const pose = tools.createTopDownPose(targetPos, yaw);
  const currentJoints = tools.getJointPositions().data;
  const targetJoints = selectCollisionFreeIK(tools, targetPos, yaw, currentJoints, safetyMargin);
  if (!targetJoints) {
    throw new Error(`No collision-free IK solution for [${targetPos.map((v) => v.toFixed(3)).join(', ')}]`);
  }

  // Try straight-line Cartesian motion first when segment is short and clear
  const lin = tools.moveToPose(pose, { mode: 'linear', speedScale });
  if (lin.ok) {
    return;
  }

  // Fallback to collision-free joint-space planner
  executeJointPath(tools, tools.getJointPositions().data, targetJoints, env, {
    speedScale,
    safetyMargin,
  });
}

/**
 * @param {ReturnType<import('../../packages/robot-tools/index.js').createRobotTools>} tools
 * @param {{ scenarioId?: string, seed?: number }} [context]
 */
export async function runMission(tools, context = {}) {
  const env = tools.scanEnvironment().data;
  const targetId = env.destination?.targetObjectId || env.objects?.[0]?.id || 'EM-01';
  const dest = env.destination;
  if (!dest) {
    throw new Error('Environment does not specify a destination.');
  }

  let objPose = readObjectPose(tools, targetId, 5);
  const graspYaw = objPose.yaw ?? 0;
  const placeYaw = dest.yaw ?? 0;
  const objHeight = objPose.size?.[2] ?? 0.08;

  // 1. Move to pre-grasp hover above EM-01
  const preGraspPos = [objPose.position[0], objPose.position[1], objPose.position[2] + 0.14];
  const preGraspJoints = selectCollisionFreeIK(
    tools,
    preGraspPos,
    graspYaw,
    tools.getJointPositions().data,
    0.002,
  );
  if (!preGraspJoints) {
    throw new Error('Unable to find collision-free IK for pre-grasp hover.');
  }
  executeJointPath(tools, tools.getJointPositions().data, preGraspJoints, env, {
    speedScale: 0.85,
    safetyMargin: 0.002,
  });

  // 2. Descend to grasp pose
  const graspPos = [objPose.position[0], objPose.position[1], objPose.position[2]];
  moveLinearOrPlan(tools, graspPos, graspYaw, env, 0.6, 0);

  // 3. Close gripper with GRIPPER_SLIP_FAULT recovery
  const maxGraspAttempts = 5;
  let grasped = false;
  for (let attempt = 1; attempt <= maxGraspAttempts; attempt++) {
    const gripRes = tools.closeGripper();
    const insp = tools.inspectGripper().data;

    if (gripRes.ok && insp.holdingObjectId === targetId) {
      grasped = true;
      break;
    }

    // Fault recovery: open jaws cleanly, re-sense object pose, re-align if needed, and retry
    tools.openGripper();
    objPose = readObjectPose(tools, targetId, 5);
    const retryPos = [objPose.position[0], objPose.position[1], objPose.position[2]];
    moveLinearOrPlan(tools, retryPos, objPose.yaw ?? graspYaw, env, 0.5, 0);
  }

  if (!grasped) {
    throw new Error(`Failed to grasp "${targetId}" after ${maxGraspAttempts} attempts.`);
  }

  // 4. Lift straight up to safe clearance
  const liftPos = [objPose.position[0], objPose.position[1], Math.max(objPose.position[2] + 0.16, 0.24)];
  moveLinearOrPlan(tools, liftPos, graspYaw, env, 0.7, 0.002);

  // 5. Transit collision-free to pre-place hover above Processing Station B
  const surfaceZ = dest.surfaceZ ?? 0.04;
  const placeZ = surfaceZ + objHeight / 2 + 0.001; // ~41 mm above surface (<= 45 mm safe drop limit)
  const prePlacePos = [dest.position[0], dest.position[1], Math.max(placeZ + 0.16, 0.24)];

  const prePlaceJoints = selectCollisionFreeIK(
    tools,
    prePlacePos,
    placeYaw,
    tools.getJointPositions().data,
    0.002,
  );
  if (!prePlaceJoints) {
    throw new Error('Unable to find collision-free IK for pre-place hover.');
  }
  executeJointPath(tools, tools.getJointPositions().data, prePlaceJoints, env, {
    speedScale: 0.85,
    safetyMargin: 0.002,
  });

  // 6. Descend to safe release height and open gripper
  const placePos = [dest.position[0], dest.position[1], placeZ];
  moveLinearOrPlan(tools, placePos, placeYaw, env, 0.6, 0);

  const releaseRes = tools.openGripper();
  if (!releaseRes.ok) {
    throw new Error(`openGripper failed: ${releaseRes.code} — ${releaseRes.message}`);
  }

  // 7. Retract cleanly above Station B
  moveLinearOrPlan(tools, prePlacePos, placeYaw, env, 0.7, 0.002);

  const missionStatus = tools.getMissionStatus().data;
  return {
    controller: 'atlas-level1-dynamic',
    scenarioId: env.scenarioId,
    seed: context.seed ?? env.seed,
    missionStatus,
  };
}

export default runMission;
