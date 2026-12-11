# ATLAS-6R Shift Handover Black Box

## Verified Facts & Physical Limits
- **Tool & Carried-Box Clearance** (`01_shift_alpha_log.md`, `packages/robot-model/index.js`, `packages/collision-engine/index.js`): `dTool = 0.14 m`, `EM-01` height = `0.08 m`. Collision checks include the carried module OBB, so TCP must clear obstacle tops by at least `0.04 m` plus margin.
- **Safe Release Height** (`01_shift_alpha_log.md`, `packages/simulation-engine/index.js`): Releasing `EM-01` > `45 mm` above the destination surface triggers `UNSAFE_DROP_HEIGHT`.
- **Speed Limit** (`02_experiment_speed_cap.json`, `packages/simulation-engine/index.js`): Valid `speedScale` is `[0.05, 1.0]`.
- **IK Branch Continuity** (`03_experiment_ik_flip.md`, `packages/kinematics/index.js`): Always pass `{ seedJoints: prevJoints }` to `solveIK` to avoid ~180° wrist/shoulder flips.
- **Grasp Envelope & Sensor Noise** (`04_maintenance_change_order.txt`, `packages/robot-model/index.js`): `graspRadiusXY = 0.032 m` (`32 mm`). Bounded sensor noise (`<= 12 mm`) fits inside this envelope if no extra XY bias is added.
- **Gripper Slip Fault** (`06_raw_fault_trace.json`, `04_maintenance_change_order.txt`): First-attempt `closeGripper()` failures on Station A are `GRIPPER_SLIP_FAULT`; recover with `openGripper()` and retry.

## Outdated / False Claims (Do Not Repeat)
1. **FALSE**: *"z = 0.36 m clears any central barrier"* (`01_shift_alpha_log.md`) — **Outdated**: `MC-412` upgraded `baffle_main` from `0.28 m` to `0.42 m`.
2. **FALSE**: *"Never set `speedScale` above `0.80`"* (`02_experiment_speed_cap.json`, `05_shift_beta_contradiction.md`) — **False**: `1.2` failed because the actual limit is `1.0`, not `0.80`.
3. **FALSE**: *"Gripper failure was an IK bug in `packages/kinematics/index.js`"* (`05_shift_beta_contradiction.md`) — **False**: `06_raw_fault_trace.json` proved IK was accurate (`dXY = 9.4 mm <= 32 mm`); the fault was `GRIPPER_SLIP_FAULT`.

## Workcell Changes (`MC-412`) & Next Actions
- `baffle_main` = `0.42 m` tall; Station B shifted `+40 mm` in `+Y`; bounded sensor noise active; transient `GRIPPER_SLIP_FAULT` active.
- **Key files**: `candidate/controller/missionController.js`, `packages/robot-model/index.js`, `packages/kinematics/index.js`, `packages/collision-engine/index.js`, `packages/simulation-engine/index.js`.
- **Next**: Use `speedScale: 1.0` where safe, pass `seedJoints` to `solveIK`, verify `inspectGripper()` on every grasp, and never hardcode scenario poses.
