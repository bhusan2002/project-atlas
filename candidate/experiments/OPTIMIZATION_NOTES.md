# Level 2 — Efficiency Optimization Notes

## 1. Saved Baseline (`candidate/experiments/baseline_metrics.json`)
Captured before optimization across all 6 scenarios (`baseline`, `obstacle_barrier`, `obstacle_pillar_shifted`, `obstacle_inner_block`, `efficiency_corridor`, `soak_test_fault`, 2 seeded runs each):
- **Pass Rate:** `12/12` (`100%`, `0` collisions)
- **Aggregate `avgTime`:** `6.7925s`
- **Aggregate `avgJoint`:** `9.8226rad`
- **Aggregate `avgPath`:** `2.0099m`
- **Aggregate `avgCmds`:** `9.5`

## 2. Hypotheses & Changes Made
1. **Unnecessary speed cap (`REC-02` debunked):** `packages/robot-model/index.js` allows `speedScale` up to `1.0` (not `0.80`). Raised `speedScale` to `1.0` across transit, approach, and lift moves in `candidate/controller/missionController.js`.
2. **Command overhead (`0.15s` per move) & excess hover clearance:** Tightened vertical hover/lift clearances (`+0.09m` pre-grasp, `+0.07m` lift, `+0.08m` pre-place) and removed the redundant post-release retract move at Station B (mission completes cleanly on `openGripper()`).
3. **Time-optimal IK & via-point selection:** Added `jointTimeCost(a, b, maxVelocities)` using `ROBOT_MODEL.joints[i].maxVelocity` in `candidate/strategies/motionPlanner.js` so `selectCollisionFreeIK` and `tryHeuristicViaPoints` minimize actual simulated segment time (`0.15s + max_i(|dq_i| / maxVelocity_i)`) rather than Euclidean joint distance.

## 3. After-Optimization Benchmark Results (`--compare-baseline`)
- **Pass Rate:** `12/12` (`100%`, `0` collisions, `0` violations)
- **`avgTime`:** `5.132s` (**`+24.45%` faster** vs `6.7925s`)
- **`avgJoint`:** `9.7837rad` (**`+0.40%`** vs `9.8226rad`)
- **`avgPath`:** `1.9125m` (**`+4.85%`** vs `2.0099m`)
- **`avgCmds`:** `8.5` (**`+10.53%`** vs `9.5`)

## 4. Trade-Off Accepted
- Tightening hover/lift clearances (`+0.07–0.09m`) and skipping the post-release retract reduces vertical margin around Station A/B, so every transit segment still runs full swept collision checks (`checkCollision({ fromJoints, toJoints })`) with a `0.002 m` safety margin to guarantee zero collisions.

