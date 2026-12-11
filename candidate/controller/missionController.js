/** PROJECT ATLAS — Level 1 dynamic, collision-checked mission controller. */

// MC-412/REC-02 source verification shows 1.0 is the permitted cap.  Planning
// still performs the same swept collision checks before every faster move.
const SPEED = 1.0;
const MARGIN = 0.14;

function fail(message, result = null) {
  const suffix = result ? ` (${result.code}: ${result.message || 'no details'})` : '';
  throw new Error(`${message}${suffix}`);
}

function obstacleBounds(obstacle) {
  if (obstacle.type === 'cylinder') {
    return {
      minX: obstacle.position[0] - obstacle.radius,
      maxX: obstacle.position[0] + obstacle.radius,
      top: obstacle.position[2] + obstacle.height / 2,
    };
  }
  const halfX = (obstacle.size?.[0] || 0) / 2;
  return {
    minX: obstacle.position[0] - halfX,
    maxX: obstacle.position[0] + halfX,
    top: obstacle.position[2] + (obstacle.size?.[2] || 0) / 2,
  };
}

function jointDistance(a, b) {
  return a.reduce((sum, value, i) => sum + Math.abs(value - b[i]), 0);
}

function pose(position, yaw = 0) {
  return { position: [...position], yaw };
}

/** Find a collision-free chain of IK solutions for a Cartesian route. */
function solveRoute(tools, positions, yaw, startJoints) {
  function visit(index, previousJoints, chosen) {
    if (index === positions.length) return chosen;

    const ik = tools.solveIK(pose(positions[index], yaw), { seedJoints: previousJoints });
    if (!ik.ok) return null;
    const solutions = [...ik.data.allSolutions]
      .sort((a, b) => jointDistance(a.joints, previousJoints) - jointDistance(b.joints, previousJoints));

    for (const solution of solutions) {
      const staticCheck = tools.checkCollision(solution.joints, { safetyMargin: 0.006 });
      if (!staticCheck.ok || staticCheck.data.colliding) continue;
      const swept = tools.checkCollision(
        { fromJoints: previousJoints, toJoints: solution.joints },
        { safetyMargin: 0.006 }
      );
      if (!swept.ok || swept.data.colliding) continue;
      const tail = visit(index + 1, solution.joints, [...chosen, solution.joints]);
      if (tail) return tail;
    }
    return null;
  }
  return visit(0, startJoints, []);
}

function executeJointRoute(tools, jointsRoute) {
  for (const joints of jointsRoute) {
    const moved = tools.moveJoints(joints, { speedScale: SPEED });
    if (!moved.ok) fail('A pre-checked motion unexpectedly failed', moved);
  }
}

function planAndMove(tools, routeCandidates, yaw = 0) {
  const start = tools.getJointPositions().data;
  for (const route of routeCandidates) {
    const solved = solveRoute(tools, route, yaw, start);
    if (solved) {
      tools.setPlannedPath(route);
      executeJointRoute(tools, solved);
      return route;
    }
  }
  fail('No collision-free route could be found for the requested motion');
}

function transferCandidates(env, start, end) {
  const bounds = env.obstacles.map(obstacleBounds);
  const tallest = bounds.reduce((height, item) => Math.max(height, item.top), 0);
  const minObstacleX = bounds.reduce((value, item) => Math.min(value, item.minX), Infinity);
  const maxObstacleX = bounds.reduce((value, item) => Math.max(value, item.maxX), -Infinity);
  const heights = [...new Set([
    Math.max(start[2], end[2], 0.34),
    Math.min(0.94, Math.max(0.52, tallest + MARGIN)),
    0.68,
  ])].filter((z) => z <= env.workspace.zMax - 0.08);

  const candidates = [];
  for (const z of heights) {
    const sourceHigh = [start[0], start[1], z];
    const destinationHigh = [end[0], end[1], z];
    candidates.push([sourceHigh, destinationHigh, end]);
    if (bounds.length) {
      const detourXs = [minObstacleX - MARGIN, maxObstacleX + MARGIN];
      for (const x of detourXs) {
        if (x < env.workspace.xMin + 0.08 || x > env.workspace.xMax - 0.08) continue;
        const y1 = start[1] + (end[1] - start[1]) * 0.25;
        const y2 = start[1] + (end[1] - start[1]) * 0.50;
        const y3 = start[1] + (end[1] - start[1]) * 0.75;
        candidates.push([
          sourceHigh,
          [x, start[1], z],
          [x, y1, z],
          [x, y2, z],
          [x, y3, z],
          [x, end[1], z],
          destinationHigh,
          end,
        ]);
      }
    }
  }
  return candidates;
}

export async function runMission(tools, context = {}) {
  const envResult = tools.scanEnvironment();
  if (!envResult.ok) fail('Environment scan failed', envResult);
  const env = envResult.data;
  const targetId = env.destination.targetObjectId;
  const measured = tools.getObjectPose(targetId);
  if (!measured.ok) fail(`Could not sense ${targetId}`, measured);

  const object = measured.data;
  const objectYaw = object.yaw || 0;
  const pick = [...object.position];
  const pickApproach = [pick[0], pick[1], Math.min(env.workspace.zMax - 0.1, pick[2] + 0.24)];
  const currentTcp = tools.getEndEffectorPose().data.position;
  planAndMove(
    tools,
    [[pickApproach], ...transferCandidates(env, currentTcp, pickApproach)],
    objectYaw
  );
  const descend = tools.moveToPose(pose(pick, objectYaw), { mode: 'linear', speedScale: 0.75 });
  if (!descend.ok) fail('Pick descent failed', descend);

  let grasp = tools.closeGripper();
  let grip = tools.inspectGripper().data;
  if (!grasp.ok || grip.holdingObjectId !== targetId) {
    tools.openGripper();
    grasp = tools.closeGripper();
    grip = tools.inspectGripper().data;
  }
  if (!grasp.ok || grip.holdingObjectId !== targetId) fail('Unable to secure the energy module', grasp);

  const destination = [...env.destination.position];
  const lift = [pick[0], pick[1], Math.max(pickApproach[2], 0.36)];
  const destinationApproach = [destination[0], destination[1], Math.max(destination[2] + 0.24, 0.32)];
  const liftMove = tools.moveToPose(pose(lift, objectYaw), { mode: 'linear', speedScale: 0.75 });
  if (!liftMove.ok) fail('Lift after grasp failed', liftMove);

  planAndMove(tools, transferCandidates(env, lift, destinationApproach), objectYaw);
  const placeMove = tools.moveToPose(pose(destination, objectYaw), { mode: 'linear', speedScale: 0.65 });
  if (!placeMove.ok) fail('Placement descent failed', placeMove);
  const release = tools.openGripper();
  if (!release.ok) fail('Safe release failed', release);

  const missionStatus = tools.getMissionStatus().data;
  if (!missionStatus.success) fail(`Mission did not satisfy the evaluator: ${missionStatus.reason}`);
  return {
    controller: 'level-1-dynamic-route-planner',
    scenarioId: env.scenarioId,
    seed: context.seed ?? env.seed,
    missionStatus,
  };
}

export default runMission;
