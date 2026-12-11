# ATLAS-6R Shift Handover (Black Box)

_Generated from `candidate/black-box/data.json` (updated 2026-12-11T07:11:22.061Z). Every claim was checked against the simulator source in `packages/` or reproduced with `npm run sim`._

## Verified facts and limits
Confirmed against source code or test runs. Safe to rely on.

- **BB-001**: Tool offset dTool = 0.14 m from wrist centre to TCP.
  - Confirmed. ROBOT_MODEL.dimensions.dTool = 0.14 (d1 = 0.32, L2 = 0.42, L3 = 0.38). Max wrist reach from the shoulder is L2 + L3 = 0.80 m.
  - Sources: `01_shift_alpha_log.md`, `packages/robot-model/index.js`
- **BB-002**: The carried EM-01 (0.07 x 0.07 x 0.08 m) is part of collision checks, so the module, not just the gripper, must clear obstacles.
  - Confirmed. Once held, checkConfigurationCollision builds an OBB for the module (buildCarriedObjectOBB) and tests it against obstacles, platforms, floor, workspace, base and upper arm. All links (upper arm, forearm, wrist, gripper) are swept capsules. In Level 1 it was the forearm and upper arm, not the gripper, that hit the barrier, pillar and rack.
  - Sources: `01_shift_alpha_log.md`, `packages/collision-engine/index.js`
- **BB-003**: Releasing EM-01 more than 45 mm above the surface triggers UNSAFE_DROP_HEIGHT.
  - Confirmed. openGripper() computes dropHeight = module centre z - resting centre z and fails if dropHeight > 0.045 (counts as a constraint violation). The controller releases at 8 mm and refuses to open above 30 mm.
  - Sources: `01_shift_alpha_log.md`, `packages/simulation-engine/index.js`
- **BB-006**: Passing seedJoints keeps IK on a continuous branch; solveIK sorts branches by jointSpaceDistance to the seed.
  - Confirmed, with a correction. packages/kinematics solveIK sorts branches by weighted jointSpaceDistance and defaults its seed to homeJoints. But the candidate-facing tool wrapper (tools.solveIK) defaults seedJoints to the robot's CURRENT joints, not homeJoints. So the flip risk in REC-03 applies to planning future waypoints without a seed. The '~1.1 rad' saving is unverified. The controller always seeds with the previous waypoint and tries branches nearest-first.
  - Sources: `03_experiment_ik_flip.md`, `REC-03`, `packages/kinematics/index.js`, `packages/robot-tools/index.js`
- **BB-008**: graspRadiusXY = 0.032 m, so a 12 mm sensor offset is still graspable if the controller adds no extra XY error.
  - Confirmed. closeGripper succeeds within 32 mm XY and 28 mm Z of the module centre with the gripper pointing down (approach cos >= 0.94). The controller aims at the measured centre with no added bias.
  - Sources: `04_maintenance_change_order.txt`, `MC-412`, `packages/robot-model/index.js`
- **BB-012**: REC-06: slip occurs on the first attempt; open jaws and retry succeeds without changing kinematics.
  - Confirmed by source and by our runs (soak_test_fault seed 77: attempt 1 GRIPPER_SLIP_FAULT, attempt 2 OK). Note: REC-06 names scenario 'soak_test_station_a', which does not exist; the public equivalent is soak_test_fault.
  - Sources: `06_raw_fault_trace.json`, `REC-06`
- **BB-013**: Any failed move permanently fails the mission.
  - Confirmed. A colliding moveJoints/moveToPose increments collisionCount; a moveToPose with failed IK (or a bad speedScale) increments constraintViolationCount; success requires both to be 0. A failed closeGripper does NOT count. Hence the controller plans with solveIK + swept checkCollision first and only then calls moveJoints, and never uses moveToPose.
  - Sources: `packages/simulation-engine/index.js`
- **BB-014**: checkCollision's minClearance can underestimate real clearance for the carried module.
  - Confirmed while debugging Level 1. The yes/no collision result is exact, but for the carried box vs box obstacles the reported clearance comes from the first separating SAT axis (against margin-inflated boxes), which can underestimate real distance. Trust the margin a path was verified at, not this number.
  - Sources: `packages/collision-engine/index.js`
- **BB-015**: REC-07 open questions: (1) is slip detected/retried? (2) does a 10 mm grasp offset still land in 25 mm tolerance? (3) can the controller handle raised obstacles + shifted stations + noise + slip together?
  - All answered. (1) Yes, grasp.js. (2) Better than 'yes': the controller measures the true held-module offset after grasp and shifts the release target, giving 0.00 mm placement error across 10 seeds (offsets up to 9.8 mm). (3) soak_test_fault combines all four and passes; nothing is hardcoded (routes come from env.obstacles).
  - Sources: `07_open_questions.md`
- **BB-018**: Experiment: what does speedScale actually change? (follow-up to REC-02)
  - Measured against candidate/experiments/baseline_metrics.json over all 6 scenarios x 2 seeds: transfers 1.0 + descents 0.4 cut avg simTime 8.8851 -> 8.1034 s (-8.8%); everything 1.0 gave 7.1372 s (-19.7%). Joint movement, path length, command count and collisions were IDENTICAL in every variant, confirming speed changes time only. Adopted: transfers 1.0, final descents/lowering kept at 0.4 because the simulator has no impact/settling model to evidence that fast placement is safe on real hardware.
  - Sources: `REC-02`, `02_experiment_speed_cap.json`, `packages/robot-model/index.js`, `candidate/strategies/motion.js`
- **BB-019**: Level 2 optimization results vs the saved Level 1 baseline (6 scenarios x 2 seeds, 0 collisions).
  - avg simTime 8.8851 -> 7.4571 s (-16.07%), joint 12.2269 -> 11.7168 rad (-4.17%), path 2.1000 -> 2.0774 m (-1.08%), commands 11.5 -> 10.5 (-8.7%); 12/12 pass, soak_test_fault 10/10 seeds. Adopted: H1 transfers at speedScale 1.0 (descents 0.4); H2 per-mission choice between fixed yaw and yaw-follows-base (rotated grasp offset); H3 lift folded into the carry route (only the lift-off 30% of that segment uses the 3 mm near-contact margin). Measured and NOT adopted as default: H4 time-ranked routes (-0.8% time but +3.3% joint, +3.0% path).
  - Sources: `candidate/experiments/baseline_metrics.json`, `candidate/experiments/OPTIMIZATION_NOTES.md`, `candidate/strategies/routePlanner.js`, `candidate/controller/missionController.js`

## Outdated claims (do not reuse)
Were true once, or describe work since completed.

- **BB-004**: Central barrier 'baffle_main' is 0.28 m tall, so lifting the TCP to z = 0.36 m is always enough to fly over any central barrier.
  - OUTDATED. MC-412 replaced it with a 0.42 m barrier (obstacle_barrier and soak_test_fault use size z = 0.42). z = 0.36 would drive the carried module (bottom about 0.04 m below the TCP) into it. 'Always enough' was never safe: heights must be derived from env.obstacles at runtime.
  - Sources: `01_shift_alpha_log.md`, `04_maintenance_change_order.txt`, `MC-412`
- **BB-010**: GRIPPER_SLIP_FAULT recovery is NOT YET IMPLEMENTED in the controller (MC-412 status line).
  - OUTDATED. Implemented in Level 1: candidate/strategies/grasp.js graspWithRetry closes, confirms with inspectGripper().holdingObjectId, and on GRIPPER_SLIP_FAULT opens, backs off, re-perceives and retries (max 3). soak_test_fault passed 10/10 seeds and the official Level 1 validation.
  - Sources: `04_maintenance_change_order.txt`, `MC-412`, `07_open_questions.md`

## False / contradicted claims (do not repeat)
Contradicted by the source code or the raw fault trace.

- **BB-005**: Maximum safe speedScale is 0.80; above 0.80 the engine rejects commands.
  - FALSE (contradicted by source). ROBOT_MODEL.timing.maxSpeedScale = 1.0, and moveJoints/moveToPose reject only speedScale outside [0.05, 1.0]. REC-02 tested 1.2, which fails because 1.2 > 1.0, then wrongly extrapolated a 0.80 cap without checking source (the record itself says verifiedAgainstSource: false). The engine's collision check depends only on the joint path, not speed, so speed changes time but not collision outcomes in simulation.
  - Sources: `02_experiment_speed_cap.json`, `REC-02`, `05_shift_beta_contradiction.md`, `packages/robot-model/index.js`
- **BB-009**: The grasp only works if the controller does not 'skip yaw alignment' (MC-412 note).
  - NOT SUPPORTED by source (incorrect as a grasp requirement). closeGripper never checks yaw: only XY distance, Z distance and downward alignment. Aligning the jaws to the module faces is good practice, but grasp success does not depend on it. Yaw does matter for wrist joint travel (J6) and IK branch availability.
  - Sources: `04_maintenance_change_order.txt`, `MC-412`, `packages/simulation-engine/index.js`
- **BB-011**: Station A closeGripper failure was an IK inaccuracy / object outside the envelope; rewrite the IK solver in packages/kinematics/index.js.
  - FALSE (misdiagnosis). REC-06 raw trace: the TCP was at dXY = 9.4 mm (well within 32 mm), attempt #1 returned GRIPPER_SLIP_FAULT, then openGripper -> closeGripper succeeded (quality 0.853). This matches the engine's deterministic fault injection (fault while graspAttempts <= faultInjection.gripperSlipAttempts). No IK change needed, and packages/ must not be modified.
  - Sources: `05_shift_beta_contradiction.md`, `06_raw_fault_trace.json`, `REC-06`, `packages/simulation-engine/index.js`

## What changed in the workcell


- **BB-007**: MC-412 workcell changes: 0.42 m barrier, Station B shifted +40 mm in Y, bounded sensor noise on unheld objects.
  - Confirmed in soak_test_fault: Station B at y = 0.38 (was 0.34), sensorNoise.enabled = true, maxPositionError = 0.010 m (within MC-412's <= 0.012 m). The engine applies noise ONLY to unheld objects (getObjectPose), so a held module reports its true pose.
  - Sources: `04_maintenance_change_order.txt`, `MC-412`, `packages/simulation-engine/index.js`

## Key files and next actions


- **BB-016**: Which code matters.
  - Controller: candidate/controller/missionController.js (sequence). Helpers: candidate/strategies/motion.js (plan-verify-execute moves, speeds), grasp.js (slip retry, offset correction, pre-release check), routePlanner.js (corridor search over/inside/outside obstacles). Protected, read-only: packages/ (simulation-engine, collision-engine, kinematics, robot-model, robot-tools). Benchmarks: candidate/experiments/baseline_metrics.json.
  - Sources: `packages/simulation-engine/index.js`, `packages/collision-engine/index.js`
- **BB-017**: What the next engineer should do.
  - 1) Read this handover first; do not re-litigate BB-004/005/009/010/011. 2) Run npm run validate -- --level 2 before and after any change. 3) Compare against candidate/experiments/baseline_metrics.json with --compare-baseline; never overwrite it. 4) Keep speedScale <= 1.0 and every move pre-verified. 5) Known limit: 2 of 40 perturbed tight inner-rack layouts were feasible but unsolved by the corridor set (wider yaw/IK search is the likely fix).
  - Sources: `07_open_questions.md`
- **BB-020**: Deliberate choices the next engineer should not undo without evidence.
  - 1) The final retreat is KEPT on purpose (about 0.76 s and 1 command per run): it clears the gripper from the placed module and leaves the arm at a known hover pose for the next cycle. 2) Final descent/lowering stays at speedScale 0.4: the simulator has no impact model, so faster placement is not evidenced as safe. 3) Do not overwrite candidate/experiments/baseline_metrics.json; always use --compare-baseline. 4) Possible next gains: everything at 1.0 measured -19.7% time (not adopted), and wider IK/yaw search for the 2 unsolved tight inner-rack layouts.
  - Sources: `candidate/experiments/OPTIMIZATION_NOTES.md`, `candidate/strategies/motion.js`
