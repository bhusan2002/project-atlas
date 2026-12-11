/**
 * PROJECT ATLAS — ATLAS-6R Mission Controller (Level 1)
 *
 * Sequence: perceive -> approach -> descend -> grasp (with fault retry) -> measure grasp offset
 *           -> lift -> carry -> lower -> verify predicted placement -> release -> retreat.
 * Every motion is planned and collision-verified before it is executed (see strategies/motion.js).
 *
 * Carry routing: strategies/routePlanner.js (corridor search over / inside / outside obstacles).
 *
 * @param {ReturnType<import('../../../packages/robot-tools/index.js').createRobotTools>} tools
 * @param {{ scenarioId?: string, seed?: number }} [context]
 */
import { SPEED, executeJoints, planPoseMoveWithMargins, safeMove, squareGraspYaw, wrapPi } from '../strategies/motion.js';
import { graspWithRetry, measureGraspOffset, placementTcpTarget, predictPlacement } from '../strategies/grasp.js';
import { planRoute } from '../strategies/routePlanner.js';

const HOVER_CLEARANCE = 0.10;  // m above grasp/release height for approach & lift
const RELEASE_GAP = 0.008;     // m the module's bottom is held above the platform when released
const MAX_GRASP_ATTEMPTS = 3;  // bounded retries for transient gripper faults
const MAX_SAFE_DROP = 0.030;   // m — refuse to release above this (simulator hard limit is 0.045)

/** Angle of a point around the robot base axis (rad). */
const baseAngle = (p) => Math.atan2(p[1], p[0]);

/** Rotate a world vector about +Z by `a` radians (z unchanged). */
const rotateZ = ([x, y, z], a) => [x * Math.cos(a) - y * Math.sin(a), x * Math.sin(a) + y * Math.cos(a), z];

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
  const planLeg = (hoverTcp, finalTcp, carriedBelowTcp, yawAt = null, startsInContact = false) =>
    planRoute(tools, {
      goalTcp: hoverTcp, finalTcp, startsInContact, yaw, yawAt,
      obstacles: env.obstacles, workspace: env.workspace, carriedBelowTcp,
      speeds: { transfer: SPEED.transfer, final: SPEED.approach }, // H4 time estimate uses the real execution speeds
    });

  const executeLeg = (label, route) => {
    if (!route.ok) throw new Error(`[${label}] ${route.reason} (verified ${route.evaluated})`);
    note(`${label} route: ${route.label} | verified at margin=${(route.margin * 1000).toFixed(0)}mm (descent ${(route.finalMargin * 1000).toFixed(0)}mm) | rank ${route.rank}/${route.ranked} (verified ${route.evaluated}) | obstacles in sweep: [${route.relevantObstacles.join(', ')}]`);
    tools.setPlannedPath([tools.getEndEffectorPose().data.position, ...route.waypoints]);
    const last = route.joints.length - 1;
    route.joints.forEach((q, k) => executeJoints(tools, q, k === last ? SPEED.approach : SPEED.transfer));
    return route;
  };

  const followRoute = (label, hoverTcp, finalTcp, carriedBelowTcp, yawAt = null) =>
    executeLeg(label, planLeg(hoverTcp, finalTcp, carriedBelowTcp, yawAt));

  /** Actual joint travel of a verified route, starting from the current configuration. */
  const routeTravel = (route) => {
    let prev = tools.getJointPositions().data;
    let total = 0;
    for (const q of route.joints) {
      for (let i = 0; i < 6; i++) total += Math.abs(q[i] - prev[i]);
      prev = q;
    }
    return total;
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

  const tcpGrasp = tools.getEndEffectorPose().data.position;
  const theta0 = baseAngle(tcpGrasp);
  const carriedBelowTcp = target.size[2] / 2 - offset[2];

  // 6-8. LIFT + CARRY + LOWER — two yaw strategies are planned (planning has no side effects) and the
  // verified route with the smaller actual joint travel is executed:
  //   'fixed'  — gripper holds its world yaw (J6 counter-rotates as J1 turns).
  //   'follow' — H2: gripper yaw tracks the base angle, removing that J6 counter-rotation. The
  //              module is rigidly held, so its TCP offset rotates by the same angle; the release
  //              target uses the ROTATED offset (iterated: the target's angle depends on it).
  // Benchmarks showed 'follow' wins on direct/inside routes but loses on some outside routes,
  // so the choice is made per mission from the verified routes, not assumed.
  const yawFollow = (p) => wrapPi(yaw + wrapPi(baseAngle(p) - theta0));
  const placeFor = (rotates) => {
    let p = placementTcpTarget(dest, offset, RELEASE_GAP);
    if (rotates) {
      for (let i = 0; i < 4; i++) p = placementTcpTarget(dest, rotateZ(offset, wrapPi(baseAngle(p) - theta0)), RELEASE_GAP);
    }
    return p;
  };
  // H3 — the lift is folded into the carry route: the route starts at grasp height, and only the
  // lift-off portion of its first segment uses the small near-contact margin (planner handles it).
  // Fallback: if no route exists from grasp height, do the old separate verified lift and re-plan.
  const planCarryOptions = (startsInContact) => [
    { mode: 'fixed', yawAt: null, place: placeFor(false) },
    { mode: 'follow', yawAt: yawFollow, place: placeFor(true) },
  ].map((o) => {
    const hover = [o.place[0], o.place[1], o.place[2] + HOVER_CLEARANCE];
    const route = planLeg(hover, o.place, carriedBelowTcp, o.yawAt, startsInContact);
    return { ...o, hover, route, travel: route.ok ? routeTravel(route) : Infinity };
  });
  let options = planCarryOptions(true);
  if (options.every((o) => !o.route.ok)) {
    note('no carry route from grasp height; falling back to a separate verified lift');
    safeMove(tools, [tcpGrasp[0], tcpGrasp[1], tcpGrasp[2] + HOVER_CLEARANCE], yaw, { speedScale: SPEED.approach, label: 'lift' });
    options = planCarryOptions(false);
  }
  const chosen = options.reduce((best, o) => (o.travel < best.travel ? o : best)); // tie -> 'fixed'
  note(`carry yaw strategy: ${chosen.mode} (joint travel fixed=${options[0].travel.toFixed(3)} follow=${options[1].travel.toFixed(3)} rad)`);
  const carryRoute = executeLeg('carry', chosen.route);
  const place = chosen.place;
  const placeHover = chosen.hover;
  const placeYaw = chosen.yawAt ? chosen.yawAt(place) : yaw;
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
  const retreatPlan = planPoseMoveWithMargins(tools, tools.getJointPositions().data, placeHover, placeYaw);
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
