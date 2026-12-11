# Level 2 Engineering Answers

1. **Black Box Design**:
   I created `candidate/black-box/handover.json` (structured, machine-readable JSON) paired with `candidate/black-box/handover.md` (concise human/LLM summary). Separating `verifiedFacts`, `outdatedOrFalseClaims`, `workcellChanges`, and `nextActions` with explicit citations (`MC-412`, `REC-01`–`REC-07`, and `packages/*`) lets a fresh chat or teammate immediately see what is true vs. debunked without re-reading raw logs.

2. **Contradictions Caught**:
   - **Debunked `speedScale <= 0.80` cap** (`02_experiment_speed_cap.json`, `05_shift_beta_contradiction.md`): The log only tested `1.2`, which returned `SPEED_LIMIT_EXCEEDED: must be within [0.05, 1]`, confirming `1.0` is the true maximum.
   - **Debunked IK rewrite blame** (`05_shift_beta_contradiction.md` vs. `06_raw_fault_trace.json`): The raw trace showed `dXY = 9.4 mm` (well within `graspRadiusXY = 32 mm`) and proved the failure was `GRIPPER_SLIP_FAULT`, not an IK bug.
   - **Outdated `z = 0.36 m` barrier clearance** (`01_shift_alpha_log.md` vs. `MC-412`): `baffle_main` was upgraded from `0.28 m` to `0.42 m`.

3. **Optimization Hypothesis & Result**:
   - **Hypothesis**: Our Level 1 baseline used conservative `speedScale` values (`0.70–0.85`) on linear moves, a large `0.14 m` approach Z-offset, and an unnecessary post-release retract move. Setting `speedScale: 1.0`, reducing `approachZOffset` to `0.08 m`, and removing the post-release retract should cut `simTime`, `endEffectorPathLength`, and `commandCount` without hurting reliability.
   - **Before -> After (12 runs across 6 scenarios)**:
     - `avgTime`: `6.1911s` -> `5.1531s` (**+16.77%**)
     - `avgJoint`: `9.4744rad` -> `8.8426rad` (**+6.67%**)
     - `avgPath`: `1.9666m` -> `1.7668m` (**+10.16%**)
     - `avgCmds`: `9.67` -> `8.67` (**+10.34%**)
     - Reliability: `12/12` pass, `0` collisions.

4. **Trade-Offs & Continuity**:
   Reducing `approachZOffset` from `0.14 m` to `0.08 m` and running linear moves at `speedScale: 1.0` leaves less vertical margin above the platform/module during approach and omits the final retract, which is safe here because the mission ends upon release. With `handover.md` and `handover.json`, a fresh reader can immediately see all physical limits, debunked assumptions, and next actions.
