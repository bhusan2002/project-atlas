# Level 2 Engineering Questionnaire Answers

1. **Black Box Design**:
   I implemented a three-part persistent handover under `candidate/black-box/`: structured JSON (`handover.json`), a human/LLM-readable summary (`handover.md`), and the active `store.js` module (`BLACK_BOX_STATUS.implemented = true`, `saveEntry`, `listEntries`, `queryEntries`, `exportHandover`). This gives both automated tools and fresh engineering/AI sessions instant, zero-context access to verified facts, debunked claims, citations, and next actions.

2. **Contradictions Caught**:
   - **False `0.80` speed cap (`REC-02`, `05_shift_beta_contradiction.md`):** Shift Beta assumed `0.80` was the maximum `speedScale` after `1.2` failed, whereas `packages/robot-model/index.js` (`maxSpeedScale: 1.0`) and `REC-02`'s own error message prove `[0.05, 1.0]` is valid.
   - **Misdiagnosed IK failure (`05_shift_beta_contradiction.md`) & obsolete barrier height (`01_shift_alpha_log.md`):** `06_raw_fault_trace.json` (`REC-06`) proved IK accuracy was `dXY = 9.4 mm` (inside `32 mm`) and the real failure was `GRIPPER_SLIP_FAULT`; meanwhile `04_maintenance_change_order.txt` (`MC-412`) showed the barrier was upgraded from `0.28 m` to `0.42 m`, making `z = 0.36 m` obsolete.

3. **Optimization Hypothesis & Result**:
   The baseline bottlenecks were artificial `speedScale` caps (`0.5–0.85` instead of `1.0`), `0.15 s` per-command overhead on high hover/retract clearances, and Euclidean-distance IK/via-point scoring instead of joint-time cost (`ROBOT_MODEL.joints[i].maxVelocity`). Raising `speedScale` to `1.0`, tightening hover/lift clearances (`+0.07–0.09 m`), removing the post-release retract, and scoring by `jointTimeCost` improved the 6-scenario benchmark from `6.7925s` to `5.132s` (`+24.45%` faster, `12/12` pass, `0` collisions; validator `5.1328s` = `24.43%` faster).

4. **Trade-Offs & Continuity**:
   Tightening hover/lift clearances and stopping immediately after `openGripper()` at Station B reduces vertical margin around the stations, which we mitigate by keeping full swept `checkCollision` with a `0.002 m` safety margin on every transit segment. A fresh session reading only `candidate/black-box/handover.md` or `exportHandover()` immediately learns the exact robot limits, debunked assumptions, active controller files, and recovery logic without re-reading the 7 raw logs.

