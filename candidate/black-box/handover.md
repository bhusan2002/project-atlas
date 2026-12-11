# ATLAS-6R Black Box Handover — ATLAS-6R Cell 04

_Updated 2026-12-11 by Aayush Verma (Shift Gamma). Generated from `handover.json` by `blackbox.py export` — edit the JSON, not this file._

## Current state

- **controller**: candidate/controller/mission_controller.py (Python, candidate/atlas.config.json mode=command). The JS file candidate/controller/missionController.js is NOT used.
- **planner**: candidate/strategies/path_planner.py: Lazy-PRM in joint space, cost = exact simulator move time (trapezoidal profile + 0.15 s overhead).
- **level1**: PASS on all 5 public scenarios + custom candidate/experiments/custom_gantry_maze.json (seeds 1, 7, 42). Deterministic.
- **level2Benchmark**: 12/12 pass on 6 scenarios. avgSimTime 5.4305 s -> 4.5327 s (-16.5%), avgJoint 9.446 -> 8.902 rad (-5.8%), avgPath 1.823 -> 1.722 m (-5.6%). See candidate/notes/level-02-answers.md.
- **slipRecovery**: IMPLEMENTED: closeGripper() result + inspectGripper().holdingObjectId checked; on GRIPPER_SLIP_FAULT -> openGripper() -> closeGripper() retry (max 4).
- **sensorNoise**: HANDLED: once held, getObjectPose returns the true pose, so the controller measures the real TCP->module offset and subtracts it at release (dXY = 0.0 mm in soak_test_fault).

## Verified facts (trust these)

| ID | Fact | Sources |
|---|---|---|
| F01 | Tool offset dTool = 0.14 m from wrist centre to TCP. | 01_shift_alpha_log.md<br>packages/robot-model/index.js:34 |
| F02 | Energy module EM-01 is 0.07 x 0.07 x 0.08 m. While held, its OBB is swept in every collision check (vs obstacles, platforms, floor, workspace, robot base/upper arm). Grasping at the module centre means the box bottom hangs 0.04 m below the TCP. | 01_shift_alpha_log.md<br>packages/collision-engine/index.js:410 (buildCarriedObjectOBB)<br>packages/collision-engine/index.js:558 |
| F03 | Releasing with the module centre more than 45 mm above its resting height triggers UNSAFE_DROP_HEIGHT and counts a constraint violation. Controller releases 6 mm above the surface. | 01_shift_alpha_log.md<br>packages/simulation-engine/index.js:1015 |
| F04 | speedScale valid range is [0.05, 1.0]. 1.0 is legal and is the fastest allowed; only values above 1.0 are rejected with SPEED_LIMIT_EXCEEDED. | packages/robot-model/index.js:110-115 (timing.maxSpeedScale = 1.0)<br>packages/simulation-engine/index.js:552-562<br>02_experiment_speed_cap.json (REC-02 error message itself says [0.05, 1]) |
| F05 | Grasp envelope: TCP within 32 mm XY and 28 mm Z of the module centre, approach vector within ~20 deg of straight down (cos >= 0.94). Gripper open/close takes 0.35 s each. | 04_maintenance_change_order.txt (MC-412)<br>packages/robot-model/index.js:97-100<br>packages/simulation-engine/index.js:849-890 |
| F06 | solveIK returns all valid analytic branches sorted by weighted joint-space distance to the seed. Through the tools API (tools.solveIK / AtlasClient.solve_ik) the seed defaults to the CURRENT joints, not home. | 03_experiment_ik_flip.md (REC-03)<br>packages/kinematics/index.js:342, 376-394, 537<br>packages/robot-tools/index.js:59-60 |
| F07 | Central partition upgraded to 0.42 m tall (box size z = 0.42 in obstacle_barrier and soak_test_fault). | 04_maintenance_change_order.txt (MC-412 item 1)<br>scenarios/public/obstacle_barrier.json<br>scenarios/public/soak_test_fault.json |
| F08 | Processing Station B shifted +40 mm in Y (0.34 -> 0.38) in soak_test_fault. Controller reads the destination from scanEnvironment(), nothing hard-coded. | 04_maintenance_change_order.txt (MC-412 item 2)<br>scenarios/public/soak_test_fault.json |
| F09 | Sensor noise is ONE fixed, seeded offset per object (disk of radius maxPositionError in XY, tiny Z, plus yaw error). It is applied only to UNHELD objects; a held object reports its true pose. | packages/simulation-engine/index.js:177-190<br>packages/simulation-engine/index.js:391-397 |
| F10 | GRIPPER_SLIP_FAULT is deterministic fault injection on the first grasp attempt(s) (gripperSlipAttempts = 1). It is not an IK error; open + re-close succeeds. | 06_raw_fault_trace.json (REC-06: dXY = 9.4 mm, retry OK)<br>packages/simulation-engine/index.js:916-935 |
| F11 | Move time = synchronized trapezoidal profile of the slowest joint (vmax/amax per joint) + 0.15 s dispatch/settle overhead per move command. Every waypoint is a full stop, so fewer waypoints = faster. | packages/robot-model/index.js:110-115, 160-185 (computeJointMoveDuration) |
| F12 | UNHELD objects are NOT collision bodies; platforms are solids trimmed 4 mm below their top so a resting module does not count as touching. So the final pick approach must be kept vertical by the controller - the collision checker will not stop jaws sweeping through a module. | packages/collision-engine/index.js:446-475 |
| F13 | efficiency_corridor (new in Level 2): lower_baffle top at z = 0.28 between the stations AND an overhead_duct at z 0.62-0.74 above it - so neither 'always fly high' nor 'always fly low' is safe; routes must be planned. | scenarios/public/efficiency_corridor.json |

## Outdated / false claims (do NOT repeat)

| ID | Status | Old claim | Truth | Sources |
|---|---|---|---|---|
| C01 | outdated | baffle_main top is 0.28 m, so lifting TCP to z = 0.36 m is always enough to fly over any central barrier. (01_shift_alpha_log.md (Shift Alpha, R. Patel)) | MC-412 replaced it with a 0.42 m barrier. With the module hanging 0.04 m below the TCP, z = 0.36 would drive the box into the wall. 'Always' is also false: efficiency_corridor adds an overhead duct. Never use a fixed fly-over height; plan with swept collision checks. | 04_maintenance_change_order.txt (MC-412 item 1)<br>scenarios/public/soak_test_fault.json<br>scenarios/public/efficiency_corridor.json |
| C02 | false | Safe maximum speedScale is 0.80 - do not exceed 0.80 or the engine rejects commands. (02_experiment_speed_cap.json (REC-02, verifiedAgainstSource=false) and repeated in 05_shift_beta_contradiction.md) | Contradicted by source: maxSpeedScale = 1.0. Only 1.2 was tested; the rejection message itself says 'must be within [0.05, 1]'. Controller runs at 1.0 with zero violations. | packages/robot-model/index.js:110-115<br>packages/simulation-engine/index.js:552-562 |
| C03 | false (misdiagnosis) | closeGripper() failed because of an IK inaccuracy / object outside the grasp envelope, so packages/kinematics/index.js must be rewritten. (05_shift_beta_contradiction.md (Shift Beta, M. Chen)) | REC-06 raw trace shows code GRIPPER_SLIP_FAULT on attempt #1 with dXY = 9.4 mm (inside 32 mm), and the retry succeeded. Fix belongs in the controller (open + retry), and packages/ is protected and must not be modified. | 06_raw_fault_trace.json (REC-06)<br>packages/simulation-engine/index.js:916-935 |
| C04 | outdated | Slip-fault recovery is NOT YET IMPLEMENTED in candidate/controller/missionController.js. (04_maintenance_change_order.txt (MC-412 item 3) and 07_open_questions.md (REC-07 Q1)) | Implemented and validated in candidate/controller/mission_controller.py (the active Python controller). The JS file is unused. | candidate/controller/mission_controller.py (Mission.pick)<br>assessment/results.json (soak_test_fault PASS) |
| C05 | contradicted (minor) | Bounded sensor uncertainty maxPositionError <= 0.012 m. (04_maintenance_change_order.txt (MC-412 item 2)) | The shipped scenario uses maxPositionError = 0.010 m (and maxYawError 0.08 rad). Either value is inside the 32 mm grasp radius, and the held-pose calibration removes the bias regardless. | scenarios/public/soak_test_fault.json |
| C06 | partially incorrect | solveIK defaults to ROBOT_MODEL.homeJoints when no seedJoints are given. (03_experiment_ik_flip.md (REC-03)) | True only for the raw packages/kinematics solveIK. The tools API wraps it and defaults the seed to the current joints. REC-03's main advice (seed with the previous joints to avoid wrist flips) is still correct and is followed by the planner. | packages/robot-tools/index.js:59-60<br>packages/kinematics/index.js:376-394 |
| C07 | superseded | With a 10 mm sensor offset, placing the TCP at destination.position is fine because 10 mm <= 25 mm tolerance. (07_open_questions.md (REC-07 Q2)) | It would pass, but it carries the whole sensor bias into the placement. The controller now measures the true offset after grasp and cancels it (dXY 0.0 mm vs ~2-10 mm). | packages/simulation-engine/index.js:391-397<br>candidate/controller/mission_controller.py (Mission.place) |

## Open questions (REC-07) answered

- **REC-07 Q1**: Yes - detected and retried (see C04).
- **REC-07 Q2**: Yes, and better: offset is cancelled (see C07).
- **REC-07 Q3**: Handled: custom_gantry_maze.json combines raised obstacles, swapped/shifted stations, sensor noise and first-attempt slip; passes on seeds 1, 7, 42.

## Files that matter

- **edit**: `candidate/controller/mission_controller.py`, `candidate/strategies/path_planner.py`, `candidate/atlas.config.json`, `candidate/experiments/*.json`
- **readOnlyReference**: `packages/robot-model/index.js (limits, timing)`, `packages/simulation-engine/index.js (grasp, release, noise, faults)`, `packages/collision-engine/index.js (swept checks, carried OBB)`, `packages/kinematics/index.js (IK branches)`, `docs/API_AND_ROBOT.md`
- **doNotModify**: `packages/`, `scenarios/public/`

## Next actions

1. Before any change: npm run validate -- --level 2 and npm run benchmark ... --compare-baseline; keep 100% pass.
1. Never hard-code heights or waypoints - use the planner with swept collision checks (C01).
1. Keep speedScale at 1.0 (C02); keep the vertical final pick approach (F12).
1. Possible next optimisation: blend waypoints / sample more vias near obstacles to cut obstacle_inner_block (10 commands).
1. If a new failure appears, read getExecutionLogs() raw codes before blaming IK (C03).
