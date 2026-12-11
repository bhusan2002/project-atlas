/**
 * PROJECT ATLAS — Candidate Mission Controller
 *
 * Dynamic, collision-free, fault-resilient pick-and-place controller
 * for the ATLAS-6R robot arm.
 */

function jointDistance(a, b) {
  let sum = 0;
  for (let i = 0; i < a.length; i += 1) {
    const d = a[i] - b[i];
    sum += d * d;
  }
  return Math.sqrt(sum);
}

function isSegmentClear(tools, fromJoints, toJoints) {
  const res = tools.checkCollision({ fromJoints, toJoints });
  if (!res.ok || !res.data) return { clear: false, clearance: -1 };
  return {
    clear: !res.data.colliding,
    clearance: res.data.minClearance ?? 0,
  };
}

function solveBestIK(tools, position, yaw, seedJoints) {
  const res = tools.solveIK({ position, yaw }, { seedJoints });
  if (!res.ok || !res.data) return null;
  return res.data.joints || null;
}

/**
 * Find a collision-free joint-space path from startJoints to goalJoints
 * using direct check, 1-waypoint search, or 2-waypoint BFS over workspace candidates.
 */
function planJointPath(tools, startJoints, goalJoints) {
  if (isSegmentClear(tools, startJoints, goalJoints).clear) {
    return [goalJoints];
  }

  // Generate candidate intermediate Cartesian poses covering high, outer, inner, and side arcs
  const xs = [0.24, 0.36, 0.48, 0.60, 0.68];
  const ys = [-0.36, -0.18, 0.0, 0.18, 0.36];
  const zs = [0.32, 0.48, 0.62, 0.76];

  const candidates = [];
  for (const z of zs) {
    for (const x of xs) {
      for (const y of ys) {
        const joints = solveBestIK(tools, [x, y, z], 0, startJoints);
        if (joints) {
          candidates.push(joints);
        }
      }
    }
  }

  // 1-waypoint search: pick shortest valid 2-segment path
  let best1 = null;
  let best1Cost = Infinity;
  for (const mid of candidates) {
    if (
      isSegmentClear(tools, startJoints, mid).clear &&
      isSegmentClear(tools, mid, goalJoints).clear
    ) {
      const cost = jointDistance(startJoints, mid) + jointDistance(mid, goalJoints);
      if (cost < best1Cost) {
        best1Cost = cost;
        best1 = [mid, goalJoints];
      }
    }
  }
  if (best1) return best1;

  // 2-waypoint BFS fallback
  const fromStart = [];
  for (let i = 0; i < candidates.length; i += 1) {
    if (isSegmentClear(tools, startJoints, candidates[i]).clear) {
      fromStart.push(i);
    }
  }

  let best2 = null;
  let best2Cost = Infinity;
  for (const i of fromStart) {
    const mid1 = candidates[i];
    for (let j = 0; j < candidates.length; j += 1) {
      if (i === j) continue;
      const mid2 = candidates[j];
      const cost =
        jointDistance(startJoints, mid1) +
        jointDistance(mid1, mid2) +
        jointDistance(mid2, goalJoints);
      if (cost >= best2Cost) continue;
      if (
        isSegmentClear(tools, mid1, mid2).clear &&
        isSegmentClear(tools, mid2, goalJoints).clear
      ) {
        best2Cost = cost;
        best2 = [mid1, mid2, goalJoints];
      }
    }
  }
  if (best2) return best2;

  throw new Error('Failed to find collision-free joint path to goal');
}

function moveAlongPath(tools, path, speedScale = 1.0) {
  for (const joints of path) {
    const res = tools.moveJoints(joints, { speedScale });
    if (!res.ok) {
      throw new Error(`moveJoints failed: ${res.code} - ${res.message}`);
    }
  }
}

export async function runMission(tools, context = {}) {
  const env = tools.scanEnvironment().data;
  const targetObj = env.objects[0];
  if (!targetObj) {
    throw new Error('No target object found in environment');
  }
  const objectId = targetObj.id;
  const dest = env.destination;

  // 1. Read object pose and move to pre-grasp above it
  let objPose = tools.getObjectPose(objectId).data;
  const approachZOffset = 0.08;
  const preGraspPos = [
    objPose.position[0],
    objPose.position[1],
    objPose.position[2] + approachZOffset,
  ];
  const objYaw = objPose.yaw ?? 0;

  let currentJoints = tools.getRobotState().data.joints;
  const preGraspJoints = solveBestIK(tools, preGraspPos, objYaw, currentJoints);
  if (!preGraspJoints) {
    throw new Error('IK failed for pre-grasp pose');
  }
  moveAlongPath(tools, planJointPath(tools, currentJoints, preGraspJoints), 1.0);

  // 2. Grasp with slip-fault retry
  const maxGraspAttempts = 5;
  let grasped = false;
  for (let attempt = 1; attempt <= maxGraspAttempts; attempt += 1) {
    objPose = tools.getObjectPose(objectId).data;
    const graspPos = [objPose.position[0], objPose.position[1], objPose.position[2]];
    const graspYaw = objPose.yaw ?? 0;

    const downRes = tools.moveToPose(
      { position: graspPos, yaw: graspYaw },
      { mode: 'linear', speedScale: 1.0 }
    );
    if (!downRes.ok) {
      throw new Error(`Failed to descend to grasp pose: ${downRes.code} - ${downRes.message}`);
    }

    const closeRes = tools.closeGripper();
    const gripper = tools.inspectGripper().data;
    if (closeRes.ok && gripper.holdingObjectId === objectId) {
      grasped = true;
      break;
    }

    // Recover from GRIPPER_SLIP_FAULT or missed grasp
    tools.openGripper();
    tools.moveToPose(
      { position: [graspPos[0], graspPos[1], graspPos[2] + approachZOffset], yaw: graspYaw },
      { mode: 'linear', speedScale: 1.0 }
    );
  }

  if (!grasped) {
    throw new Error(`Failed to grasp ${objectId} after ${maxGraspAttempts} attempts`);
  }

  // 3. Lift object cleanly
  const liftPos = [
    objPose.position[0],
    objPose.position[1],
    objPose.position[2] + approachZOffset,
  ];
  const liftRes = tools.moveToPose(
    { position: liftPos, yaw: objPose.yaw ?? 0 },
    { mode: 'linear', speedScale: 1.0 }
  );
  if (!liftRes.ok) {
    throw new Error(`Failed to lift object: ${liftRes.code} - ${liftRes.message}`);
  }

  // 4. Plan and execute collision-free transit to pre-place above destination
  currentJoints = tools.getRobotState().data.joints;
  const destYaw = dest.yaw ?? 0;
  const prePlacePos = [
    dest.position[0],
    dest.position[1],
    dest.position[2] + approachZOffset,
  ];
  const prePlaceJoints = solveBestIK(tools, prePlacePos, destYaw, currentJoints);
  if (!prePlaceJoints) {
    throw new Error('IK failed for pre-place pose');
  }
  moveAlongPath(tools, planJointPath(tools, currentJoints, prePlaceJoints), 1.0);

  // 5. Descend to safe release height and open gripper
  const placePos = [dest.position[0], dest.position[1], dest.position[2] + 0.005];
  const placeRes = tools.moveToPose(
    { position: placePos, yaw: destYaw },
    { mode: 'linear', speedScale: 1.0 }
  );
  if (!placeRes.ok) {
    throw new Error(`Failed to descend to place pose: ${placeRes.code} - ${placeRes.message}`);
  }

  const openRes = tools.openGripper();
  if (!openRes.ok) {
    throw new Error(`openGripper failed: ${openRes.code} - ${openRes.message}`);
  }

  return {
    controller: 'atlas-l1-dynamic',
    scenarioId: env.scenarioId,
    seed: context.seed ?? env.seed,
    missionStatus: tools.getMissionStatus().data,
  };
}

export default runMission;
