/**
 * PROJECT ATLAS — ATLAS-6R Mission Controller (Level 1)
 *
 * Sequence: perceive -> approach -> descend -> grasp (with fault retry) -> measure grasp offset
 *           -> lift -> carry -> lower -> verify predicted placement -> release -> retreat.
 * Every motion is planned and collision-verified before it is executed (see strategies/motion.js).
 *
 * Carry routing: strategies/routePlanner.js (corridor search over / inside / outside obstacles).
 *
 * @param {ReturnType<import('../../packages/robot-tools/index.js').createRobotTools>} tools
 * @param {{ scenarioId?: string, seed?: number }} [context]
 */
import { SPEED, executeJoints, planPoseMoveWithMargins, safeMove, squareGraspYaw } from '../strategies/motion.js';
import { graspWithRetry, measureGraspOffset, placementTcpTarget, predictPlacement } from '../strategies/grasp.js';
import { planRoute } from '../strategies/routePlanner.js';

const HOVER_CLEARANCE = 0.10;  // m above grasp/release height for approach & lift
const RELEASE_GAP = 0.008;     // m the module's bottom is held above the platform when released
const MAX_GRASP_ATTEMPTS = 3;  // bounded retries for transient gripper faults
const MAX_SAFE_DROP = 0.030;   // m — refuse to release above this (simulator hard limit is 0.045)

export async function runMission(tools, context = {}) {
  const log = [];
  const note = (msg) => {
    log.push(msg);
    console.log(`[atlas] ${msg}`);
  };

  // 1. PERCEIVE — everything comes from the live scan, nothing is hardcoded.
  const env = tools.scanEnvironment().data;
  const dest = env.destination;
  const target = env.objects.find((o) => o.id === dest.targetObjectId);
  if (!target) throw new Error(`Target object ${dest.targetObjectId} not found in scan.`);
  note(`scenario=${env.scenarioId} target=${target.id} @ [${target.position.map((v) => v.toFixed(3))}] obstacles=${env.obstacles.length}`);

  const yaw = squareGraspYaw(target.yaw);
  const grasp = [...target.position];                 // TCP at module centre
  const pickHover = [grasp[0], grasp[1], grasp[2] + HOVER_CLEARANCE];

  /**
   * Plan an obstacle-aware route from the current pose to `hoverTcp` and then straight down to
   * `finalTcp`, and execute it. The descent is planned together with the route, so the arm
   * never arrives at the hover point in a configuration that cannot go down.
   * Every segment was swept-checked (all links + any held module) during planning.
   */
  const followRoute = (label, hoverTcp, finalTcp, carriedBelowTcp) => {
    const route = planRoute(tools, { goalTcp: hoverTcp, finalTcp, yaw, obstacles: env.obstacles, workspace: env.workspace, carriedBelowTcp });
    if (!route.ok) throw new Error(`[${label}] ${route.reason} (verified ${route.evaluated})`);
    note(`${label} route: ${route.label} | verified at margin=${(route.margin * 1000).toFixed(0)}mm (descent ${(route.finalMargin * 1000).toFixed(0)}mm) | rank ${route.rank}/${route.ranked} (verified ${route.evaluated}) | obstacles in sweep: [${route.relevantObstacles.join(', ')}]`);
    tools.setPlannedPath([tools.getEndEffectorPose().data.position, ...route.waypoints]);
    const last = route.joints.length - 1;
    route.joints.forEach((q, k) => executeJoints(tools, q, k === last ? SPEED.approach : SPEED.transfer));
    return route;
  };

  // 2-3. APPROACH + DESCEND — route to above the module, then slowly down to grasp height
  //      (aim at the measured centre; no extra bias for noise).
  const approachRoute = followRoute('approach', pickHover, grasp, 0);
  note('at grasp pose');

  // 4. GRASP — verified via inspectGripper, retried cleanly on GRIPPER_SLIP_FAULT.
  const graspResult = graspWithRetry(tools, {
    targetId: target.id,
    yaw,
    hoverClearance: HOVER_CLEARANCE,
    maxAttempts: MAX_GRASP_ATTEMPTS,
    note,
  });

  // 5. MEASURE — the held module's pose is now noise-free; how far off-centre did we grip?
  const offset = measureGraspOffset(tools, target.id);
  note(`grasp offset (module - TCP) = [${offset.map((v) => (v * 1000).toFixed(1)).join(', ')}] mm`);

  // Release target for the TCP, shifted so the MODULE centre lands on the destination centre.
  const place = placementTcpTarget(dest, offset, RELEASE_GAP);
  const placeHover = [place[0], place[1], place[2] + HOVER_CLEARANCE];

  // 6. LIFT — straight up with the module (carried box is now part of every collision check).
  const tcpNow = tools.getEndEffectorPose().data.position;
  safeMove(tools, [tcpNow[0], tcpNow[1], tcpNow[2] + HOVER_CLEARANCE], yaw, { speedScale: SPEED.approach, label: 'lift' });

  // 7. CARRY — obstacle-aware corridor route (planned with the carried module attached),
  //    then executed waypoint by waypoint. Every segment was swept-checked during planning.
  // 8. LOWER — the last segment of the carry route: slowly down to release height.
  const carryRoute = followRoute('carry', placeHover, place, target.size[2] / 2 - offset[2]);
  note('at release pose');

  // 9. VERIFY — predict the result from the live held pose BEFORE letting go.
  const pred = predictPlacement(tools, target.id, dest);
  note(`predicted placement: dXY=${(pred.xyError * 1000).toFixed(1)}mm drop=${(pred.dropHeight * 1000).toFixed(1)}mm`);
  if (pred.xyError > dest.tolerance * 0.5 || pred.dropHeight > MAX_SAFE_DROP || pred.dropHeight < 0) {
    throw new Error(`Refusing release: predicted dXY=${(pred.xyError * 1000).toFixed(1)}mm, drop=${(pred.dropHeight * 1000).toFixed(1)}mm.`);
  }

  // 10. RELEASE — open, then confirm the gripper really is empty.
  const open = tools.openGripper();
  const gripAfter = tools.inspectGripper().data;
  if (!open.ok || gripAfter.holdingObjectId !== null) {
    throw new Error(`Release failed: ${open.code} ${open.message ?? ''}`);
  }
  note(`released at [${open.data.position.map((v) => v.toFixed(3))}] drop=${(open.data.dropHeight * 1000).toFixed(1)}mm`);

  // 11. RETREAT — best-effort: back up clear of the module. Not required for mission success,
  //     so if no verified path exists the robot simply stays where it is (never an unsafe move).
  const retreatPlan = planPoseMoveWithMargins(tools, tools.getJointPositions().data, placeHover, yaw);
  if (retreatPlan.ok) executeJoints(tools, retreatPlan.joints, SPEED.approach);
  else note(`retreat skipped (no verified path: ${retreatPlan.reason})`);

  const status = tools.getMissionStatus().data;
  note(`mission: ${status.success ? 'SUCCESS' : status.reason} dXY=${(status.placementError.xy * 1000).toFixed(1)}mm`);

  return {
    controller: 'atlas-l1-js',
    scenarioId: env.scenarioId,
    seed: context.seed ?? env.seed,
    graspAttempts: graspResult.attempts,
    graspOffset: offset,
    routes: { approach: approachRoute.label, carry: carryRoute.label },
    log,
    missionStatus: status,
  };
}

export default runMission;
