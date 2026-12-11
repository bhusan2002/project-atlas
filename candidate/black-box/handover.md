# ATLAS-6R Cell 04 — Engineering Black Box Handover

This handover distills `assessment/level-02/shift-records/` and verifies every claim against `packages/` so a new session can start immediately without re-reading raw logs.

## Verified Facts (Confirmed Against Source & Traces)

1. **Kinematics & Grasp Limits** (`packages/robot-model/index.js`, `01_shift_alpha_log.md`, `MC-412`):
   - `dTool = 0.14 m`, `EM-01` size `0.07 × 0.07 × 0.08 m` (half-height `0.04 m`).
   - `graspRadiusXY = 0.032 m` (`32 mm`), `graspToleranceZ = 0.028 m` (`28 mm`), `moveCommandOverhead = 0.15 s`.
2. **Swept Collision & Drop Height** (`packages/collision-engine/index.js`, `packages/simulation-engine/index.js`, `01_shift_alpha_log.md`):
   - Swept checks include all arm links, gripper, and carried module OBB.
   - Releasing `> 45 mm` above destination `surfaceZ` triggers `UNSAFE_DROP_HEIGHT`.
3. **Speed Scale Envelope** (`packages/robot-model/index.js`, `REC-02`):
   - Legal `speedScale` range is `[0.05, 1.0]` (`maxSpeedScale = 1.0`).
4. **IK Branch Continuity** (`packages/kinematics/index.js`, `03_experiment_ik_flip.md`):
   - Passing `{ seedJoints: prevJoints }` to `solveIK` prevents ~180° wrist/shoulder flips.
5. **Workcell Changes & Noise** (`04_maintenance_change_order.txt` / `MC-412`):
   - Central barrier upgraded to `0.42 m`; Station B shifted `+40 mm Y` in `soak_test_fault`.
   - Bounded sensor noise (`<= 10–12 mm` XY) fits inside `32 mm` grasp radius and `25 mm` destination tolerance when the controller adds no extra XY bias.
6. **True Grasp Fault Cause** (`06_raw_fault_trace.json` / `REC-06`, `MC-412`):
   - Failure on Station A was transient `GRIPPER_SLIP_FAULT` on attempt #1 (`dXY = 9.4 mm`); `openGripper()` + retry `closeGripper()` succeeds (`quality = 0.853`).

## Outdated, Contradicted, or False Claims (Do Not Repeat)

- **OUTDATED (`01_shift_alpha_log.md`):** *"baffle_main is 0.28 m tall, so z = 0.36 m clears any central barrier."*
  - **Truth (`MC-412`):** Barrier was upgraded to `0.42 m`, and `obstacle_pillar_shifted` has a `0.88 m` pillar. Always plan dynamically using `env.obstacles`.
- **CONTRADICTED (`REC-02`, `05_shift_beta_contradiction.md`):** *"Never exceed `speedScale = 0.80`."*
  - **Truth (`packages/robot-model/index.js`, `REC-02`):** `REC-02` only failed at `1.2`; the true valid range is `[0.05, 1.0]`.
- **FALSE (`05_shift_beta_contradiction.md`):** *"Grasp failure was an IK bug; rewrite `packages/kinematics/index.js`."*
  - **Truth (`REC-06`):** IK was accurate (`dXY = 9.4 mm <= 32 mm`); the real fault was `GRIPPER_SLIP_FAULT`. Do not touch `packages/`.

## Active Controller & Next Actions

- Controller: `candidate/controller/missionController.js` + `candidate/strategies/motionPlanner.js` (dynamic IK + swept collision + RRT-Connect fallback + `GRIPPER_SLIP_FAULT` retry + `speedScale = 1.0`).
- Keep `candidate/experiments/baseline_metrics.json` as the pre-optimization reference and verify all 6 scenarios pass with `npm run validate -- --level 2`.

