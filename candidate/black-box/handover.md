# ATLAS-6R Level 2 Engineering Handover

## Verified facts

- The central partition is now **0.42 m tall**. Shift Alpha's 0.28 m barrier and 0.36 m clearance advice are obsolete. Citation: `04_maintenance_change_order.txt` / `MC-412`.
- Processing Station B is shifted +40 mm in Y. Citation: `04_maintenance_change_order.txt`.
- The gripper grasp envelope is 32 mm XY and 28 mm Z. Citations: `packages/robot-model/index.js`, `04_maintenance_change_order.txt`.
- `speedScale` is valid only in `[0.05, 1.0]`. `1.2` is rejected. Citation: `02_experiment_speed_cap.json` / `REC-02`.
- The held Energy Module is included in swept collision checks. Citation: `packages/collision-engine/index.js`.
- Passing the previous joints as `seedJoints` to IK prevents unnecessary branch changes and reduces joint movement. Citation: `03_experiment_ik_flip.md` / `REC-03`.
- A first-attempt close failure can be `GRIPPER_SLIP_FAULT`; the fault retry is open jaws, inspect/re-read pose, then close again. Citation: `06_raw_fault_trace.json` / `REC-06`.

## Outdated or false claims

- **FALSE:** the object or grasp failure proves IK is inaccurate. REC-06 measured 9.4 mm XY offset, which is inside the 32 mm grasp radius.
- **OUTDATED:** 0.28 m barrier; MC-412 upgrades it to 0.42 m.
- **OUTDATED:** 0.80 speed maximum; the real source limit is 1.0.
- **FALSE:** opening and closing requires rewriting `packages/kinematics/index.js`; the logged symptom is a transient gripper fault.

## Current code map

- [missionController.js](/project-atlas/candidate/controller/missionController.js): dynamic route generation and mission execution.
- [simulation-engine/index.js](/project-atlas/packages/simulation-engine/index.js): mission criteria, fault injection, release rules.
- [robot-model/index.js](/project-atlas/packages/robot-model/index.js): physical limits.
- [kinematics/index.js](/project-atlas/packages/kinematics/index.js): analytical IK and seed-based branch selection.
- [collision-engine/index.js](/project-atlas/packages/collision-engine/index.js): swept robot and held-object collision checks.

## Safety and next actions

1. Use live object/destination poses; never hardcode coordinates.
2. Use collision-safe candidate routes for both empty and held-object states.
3. Pass the current joints as the IK seed.
4. Keep `speedScale <= 1.0`.
5. Use the measured source pose under bounded noise and do not add an extra bias.
6. On slip, open, inspect/re-read, and retry.
7. Do not optimize by weakening collision checks or changing protected core files.
8. Compare every change against `candidate/experiments/baseline_metrics.json`.
