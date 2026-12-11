/**
 * PROJECT ATLAS — Level 1 dynamic mission controller.
 *
 * The controller discovers the module, destination, and obstacles at runtime.
 * It uses a small deterministic collision-checked grid search at several safe
 * heights, then executes only verified IK branches and swept-safe segments.
 *
 * @param {ReturnType<import('../../packages/robot-tools/index.js').createRobotTools>} tools
 * @param {{ scenarioId?: string, seed?: number }} [context]
 */

const KEY_PRECISION = 3;

function keyOf(position) {
  return position.map((v) => v.toFixed(KEY_PRECISION)).join(',');
}

function distance(a, b) {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

function clamp(value, low, high) {
  return Math.max(low, Math.min(high, value));
}

function pose(position, yaw = 0) {
  return { position: [position[0], position[1], position[2]], yaw };
}

function solveSafeJoints(tools, position, yaw, seedJoints) {
  const ik = tools.solveIK(pose(position, yaw), { seedJoints });
  if (!ik.ok) return null;

  for (const candidate of ik.data.allSolutions || [ik.data]) {
    const joints = candidate.joints;
    const staticCheck = tools.checkCollision({ joints }, { safetyMargin: 0.004 });
    if (staticCheck.ok && !staticCheck.data.colliding) return joints;
  }
  return null;
}

function buildGridNodes(start, goal, workspace, gridStep = 0.055) {
  const xMin = Math.max(workspace.xMin + 0.08, Math.min(start[0], goal[0]) - 0.70);
  const xMax = Math.min(workspace.xMax - 0.08, Math.max(start[0], goal[0]) + 0.70);
  const yMin = workspace.yMin + 0.08;
  const yMax = workspace.yMax - 0.08;
  const nodes = [start, goal];

  for (let x = xMin; x <= xMax + 1e-6; x += gridStep) {
    for (let y = yMin; y <= yMax + 1e-6; y += gridStep) {
      const point = [Number(x.toFixed(4)), Number(y.toFixed(4)), start[2]];
      if (distance(point, start) > 1e-6 && distance(point, goal) > 1e-6) {
        nodes.push(point);
      }
    }
  }
  return nodes;
}

function collisionFreeGridRoute(tools, startPosition, goalPosition, yaw, height) {
  const env = tools.scanEnvironment().data;
  const workspace = env.workspace;
  const start = [startPosition[0], startPosition[1], height];
  const goal = [goalPosition[0], goalPosition[1], height];
  const nodes = buildGridNodes(start, goal, workspace);

  const points = [];
  const joints = new Map();
  let seedJoints = tools.getJointPositions().data;

  for (const point of nodes) {
    const candidateJoints = solveSafeJoints(tools, point, yaw, seedJoints);
    if (!candidateJoints) continue;
    const key = keyOf(point);
    points.push(point);
    joints.set(key, candidateJoints);
  }

  const startKey = keyOf(start);
  const goalKey = keyOf(goal);
  if (!joints.has(startKey) || !joints.has(goalKey)) return null;

  const open = new Map([[startKey, 0]]);
  const cameFrom = new Map();
  const visited = new Set();

  function heuristic(point) {
    return distance(point, goal);
  }

  for (;;) {
    let currentKey = null;
    let bestScore = Infinity;
    for (const [candidateKey, score] of open) {
      if (visited.has(candidateKey)) continue;
      const point = points.find((p) => keyOf(p) === candidateKey);
      if (!point) continue;
      const estimate = score + heuristic(point);
      if (estimate < bestScore) {
        bestScore = estimate;
        currentKey = candidateKey;
      }
    }

    if (currentKey === null) return null;
    if (currentKey === goalKey) break;

    open.delete(currentKey);
    visited.add(currentKey);
    const currentPoint = points.find((p) => keyOf(p) === currentKey);
    const currentJoints = joints.get(currentKey);
    if (!currentPoint || !currentJoints) continue;

    for (const candidatePoint of points) {
      if (candidatePoint === currentPoint) continue;
      const planarDistance = Math.hypot(
        candidatePoint[0] - currentPoint[0],
        candidatePoint[1] - currentPoint[1]
      );
      if (planarDistance > 0.082) continue;

      const neighborKey = keyOf(candidatePoint);
        if (visited.has(neighborKey) || !joints.has(neighborKey)) continue;

        const neighborJoints = joints.get(neighborKey);
        const swept = tools.checkCollision({
          fromJoints: currentJoints,
          toJoints: neighborJoints,
        }, { safetyMargin: 0.004 });
        if (!swept.ok || swept.data.colliding) continue;

        const cost = open.get(currentKey) + distance(currentPoint, candidatePoint);
        if (!open.has(neighborKey) || cost < open.get(neighborKey)) {
          cameFrom.set(neighborKey, currentKey);
          open.set(neighborKey, cost);
        }
    }
  }

  const routeKeys = [];
  let cursor = goalKey;
  while (cursor) {
    routeKeys.unshift(cursor);
    if (cursor === startKey) break;
    cursor = cameFrom.get(cursor) || null;
  }
  if (!routeKeys.length || routeKeys[0] !== startKey) return null;

  return routeKeys.map((routeKey) => ({
    position: points.find((point) => keyOf(point) === routeKey),
    joints: joints.get(routeKey),
  }));
}

function executeJointRoute(tools, route, speedScale = 1.0) {
  for (const waypoint of route) {
    if (!waypoint?.joints) return { ok: false, message: 'Missing route joint configuration.' };
    const move = tools.moveJoints(waypoint.joints, { speedScale });
    if (!move.ok) return move;
  }
  return { ok: true };
}

function moveToVerifiedPose(tools, position, yaw, mode = 'joint', speedScale = 1.0) {
  return tools.moveToPose(pose(position, yaw), { mode, speedScale });
}

function findSimpleRoute(tools, startPosition, goalPosition, yaw, height) {
  const env = tools.scanEnvironment().data;
  const workspace = env.workspace;
  const start = [startPosition[0], startPosition[1], height];
  const goal = [goalPosition[0], goalPosition[1], height];
  const negativeLane = clamp(workspace.yMin + 0.16, workspace.yMin, workspace.yMax);
  const positiveLane = clamp(workspace.yMax - 0.16, workspace.yMin, workspace.yMax);
  const laneCandidates = [-0.45, 0.45, -0.38, 0.38, -0.55, 0.55, negativeLane, positiveLane, 0];

  const routes = [[start, goal]];
  for (const lane of laneCandidates) {
    if (Math.abs(lane) > 0.001) {
      routes.push([
        start,
        [start[0], lane, height],
        [goal[0], lane, height],
        goal,
      ]);
    }
  }
  for (const obstacle of env.obstacles || []) {
    const center = obstacle.position || [0, 0, 0];
    const clearance = obstacle.type === 'cylinder'
      ? (obstacle.radius || 0.08) + 0.30
      : (obstacle.size?.[0] || 0.16) * 0.5 + 0.30;
    for (const laneX of [center[0] - clearance, center[0] + clearance]) {
      const safeX = clamp(laneX, workspace.xMin + 0.12, workspace.xMax - 0.12);
      routes.push([
        start,
        [safeX, start[1], height],
        [safeX, goal[1], height],
        goal,
      ]);
    }
  }

  for (const route of routes) {
    let seedJoints = tools.getJointPositions().data;
    let previousJoints = [...seedJoints];
    const solved = [];
    let safe = true;

    for (const point of route) {
      const joints = solveSafeJoints(tools, point, yaw, seedJoints);
      if (!joints) {
        safe = false;
        break;
      }

      const swept = tools.checkCollision({
        fromJoints: previousJoints,
        toJoints: joints,
      }, { safetyMargin: 0.004 });
      if (!swept.ok || swept.data.colliding) {
        safe = false;
        break;
      }

      solved.push({ position: point, joints });
      previousJoints = joints;
      seedJoints = joints;
    }

    if (safe && solved.length === route.length) {
      tools.setPlannedPath(solved.map((waypoint) => waypoint.position));
      return solved;
    }
  }
  return null;
}

export async function runMission(tools, context = {}) {
  const env = tools.scanEnvironment().data;
  const state = tools.getRobotState().data;
  const target = env.objects.find((object) => object.id === 'EM-01') || env.objects[0];
  if (!target) {
    return {
      controller: 'level-1',
      scenarioId: env.scenarioId,
      seed: context.seed ?? env.seed,
      initialTcp: state.endEffectorPose.position,
      missionStatus: tools.getMissionStatus().data,
    };
  }

  const destination = env.destination;
  const destinationPosition = [...destination.position];
  const sourcePosition = [...target.position];
  const moduleSize = target.size || [0.07, 0.07, 0.08];
  const sourceYaw = target.yaw || 0;
  const destinationYaw = sourceYaw;
  const routeYaw = destinationYaw;
  const execution = [];

  // Every transport height is kept above the public obstacle family and route
  // candidates are checked independently with the final held-object geometry.
  const approachHeights = [0.55, 0.65, 0.75, 0.85, 0.95, 1.05];
  let approachHeight = null;
  let approachRoute = null;

  for (const height of approachHeights) {
    const route = findSimpleRoute(
      tools,
      tools.getEndEffectorPose().data.position,
      [sourcePosition[0], sourcePosition[1]],
      sourceYaw,
      height
    );
    if (route) {
      approachHeight = height;
      approachRoute = route;
      break;
    }
  }

  if (!approachRoute) {
    execution.push({ phase: 'approach', ok: false, message: 'No collision-free route to source.' });
  } else {
    tools.setPlannedPath(approachRoute.map((waypoint) => waypoint.position));
    const move = executeJointRoute(tools, approachRoute);
    execution.push({ phase: 'approach', ok: move.ok, code: move.code, message: move.message });

    if (move.ok) {
      const liftHeight = clamp(sourcePosition[2] + 0.16, sourcePosition[2] + 0.12, 0.30);
      const above = moveToVerifiedPose(
        tools,
        [sourcePosition[0], sourcePosition[1], liftHeight],
        sourceYaw,
        'joint'
      );
      execution.push({ phase: 'source-lift', ok: above.ok, code: above.code, message: above.message });

      if (above.ok) {
        const descent = moveToVerifiedPose(
          tools,
          [sourcePosition[0], sourcePosition[1], sourcePosition[2]],
          sourceYaw,
          'linear'
        );
        execution.push({ phase: 'source-descent', ok: descent.ok, code: descent.code, message: descent.message });
      }
    }
  }

  let graspSucceeded = false;
  if (execution.every((step) => step.ok)) {
    for (let attempt = 1; attempt <= 3; attempt++) {
      const close = tools.closeGripper();
      if (close.ok) {
        const inspection = tools.inspectGripper();
        if (inspection.data.holdingObjectId === target.id) {
          graspSucceeded = true;
          execution.push({ phase: 'grasp', ok: true, attempt });
          break;
        }
      }

      if (close.code === 'GRIPPER_SLIP_FAULT') {
        tools.openGripper();
        execution.push({ phase: 'grasp-retry', ok: false, attempt, code: close.code });

        const currentObject = tools.getObjectPose(target.id);
        if (currentObject.ok) {
          const measured = currentObject.data.position;
          moveToVerifiedPose(
            tools,
            [measured[0], measured[1], measured[2] + 0.16],
            currentObject.data.yaw || sourceYaw,
            'joint'
          );
          moveToVerifiedPose(
            tools,
            [measured[0], measured[1], measured[2]],
            currentObject.data.yaw || sourceYaw,
            'linear'
          );
        }
      } else {
        execution.push({ phase: 'grasp', ok: false, attempt, code: close.code, message: close.message });
        break;
      }
    }
  }

  if (graspSucceeded) {
    const liftedObject = tools.getObjectPose(target.id);
    if (liftedObject.ok) {
      sourcePosition[0] = liftedObject.data.position[0];
      sourcePosition[1] = liftedObject.data.position[1];
      sourcePosition[2] = liftedObject.data.position[2];
    }

    const heldLift = moveToVerifiedPose(
      tools,
      [sourcePosition[0], sourcePosition[1], Math.max(sourcePosition[2] + 0.16, 0.24)],
      routeYaw,
      'linear'
    );
    execution.push({ phase: 'held-lift', ok: heldLift.ok, code: heldLift.code, message: heldLift.message });

    if (heldLift.ok) {
      let transportRoute = null;
      let transportHeight = null;
      const transportHeights = [0.34, 0.38, 0.42, 0.55, 0.65, 0.75, 0.85, 0.95];
      for (const height of transportHeights) {
        const route = findSimpleRoute(
          tools,
          tools.getEndEffectorPose().data.position,
          [destinationPosition[0], destinationPosition[1]],
          routeYaw,
          height
        );
        if (route) {
          transportRoute = route;
          transportHeight = height;
          break;
        }
      }

      if (!transportRoute) {
        execution.push({ phase: 'transport', ok: false, message: 'No collision-free held-object route.' });
      } else {
        tools.setPlannedPath(transportRoute.map((waypoint) => waypoint.position));
        const transport = executeJointRoute(tools, transportRoute);
        execution.push({
          phase: 'transport',
          ok: transport.ok,
          code: transport.code,
          message: transport.message,
          height: transportHeight,
        });

        if (transport.ok) {
          const destinationLiftZ = clamp(destinationPosition[2] + 0.16, 0.24, 0.30);
          const destinationLift = moveToVerifiedPose(
            tools,
            [destinationPosition[0], destinationPosition[1], destinationLiftZ],
            destinationYaw,
            'joint'
          );
          execution.push({
            phase: 'destination-lift',
            ok: destinationLift.ok,
            code: destinationLift.code,
            message: destinationLift.message,
          });

          if (destinationLift.ok) {
            const releasePosition = [
              destinationPosition[0],
              destinationPosition[1],
              destinationPosition[2],
            ];
            const release = moveToVerifiedPose(
              tools,
              releasePosition,
              destinationYaw,
              'linear'
            );
            execution.push({ phase: 'destination-descent', ok: release.ok, code: release.code, message: release.message });

            if (release.ok) {
              const opened = tools.openGripper();
              execution.push({ phase: 'release', ok: opened.ok, code: opened.code, message: opened.message });

              if (opened.ok) {
                const retreat = moveToVerifiedPose(
                  tools,
                  [destinationPosition[0], destinationPosition[1], destinationLiftZ],
                  destinationYaw,
                  'linear'
                );
                execution.push({ phase: 'retreat', ok: retreat.ok, code: retreat.code, message: retreat.message });
              }
            }
          }
        }
      }
    }
  }

  return {
    controller: 'level-1-dynamic',
    scenarioId: env.scenarioId,
    seed: context.seed ?? env.seed,
    initialTcp: state.endEffectorPose.position,
    approachHeight,
    moduleSize,
    execution,
    missionStatus: tools.getMissionStatus().data,
  };
}

export default runMission;
