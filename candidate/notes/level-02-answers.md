# Level 2 — Engineering Answers

## Optimisation log (before / after)

Baseline saved first with
`npm run benchmark -- --scenario baseline,obstacle_barrier,obstacle_pillar_shifted,obstacle_inner_block,efficiency_corridor,soak_test_fault --runs 2 --save-baseline`
→ `candidate/experiments/baseline_metrics.json`.

| Scenario | Level 1 time | Level 2 time | Level 1 cmds | Level 2 cmds | Level 1 joint (rad) | Level 2 joint (rad) |
|---|---|---|---|---|---|---|
| baseline | 4.4105 s | 3.7439 s | 7 | 6 | 6.650 | 6.319 |
| obstacle_barrier | 4.9426 s | 3.8225 s | 8 | 6 | 9.308 | 9.542 |
| obstacle_pillar_shifted | 5.4868 s | 4.6554 s | 9 | 7 | 10.163 | 10.014 |
| obstacle_inner_block | 6.2299 s | 6.1780 s | 10 | 10 | 10.002 | 10.192 |
| efficiency_corridor | 5.8563 s | 4.2464 s | 9 | 7 | 11.031 | 7.586 |
| soak_test_fault | 5.6567 s | 4.5501 s | 10 | 8 | 9.524 | 9.758 |
| **Average** | **5.4305 s** | **4.5327 s (−16.5%)** | 8.83 | 7.33 | **9.446** | **8.902 (−5.8%)** |

Average TCP path: 1.823 m → 1.722 m (−5.6%). Reliability: 12/12 passes, 0 collisions, 0 violations,
dXY = 0.0 mm everywhere.

Iterations:
1. **Hypothesis:** each move command costs 0.15 s overhead plus a full accel/decel stop, so
   the separate `lift` and `descend-to-place` commands were wasted. **Change:** plan straight
   from the grasp pose to the release pose; hovers are only *optional* roadmap nodes. The
   planner cost was also switched to the simulator's exact trapezoidal move time. Result:
   5.43 → 4.52 s, but joint travel rose 4.7% (obstacle_inner_block went 10.0 → 14.0 rad).
2. **Hypothesis:** routes with equal time differed wildly in joint travel, and the via grid
   was too coarse to find short detours. **Change:** added a 0.03 s/rad joint-travel tie-breaker
   and densified vias (4 radii × 6 heights × 24 angles). The pre-grasp hover was lowered to
   0.06 m. Result: 4.53 s (−16.5%) with joint −5.8% and path −5.6%. That's the version
   kept, because it improves all three metrics at once.

## 1. Black Box design
`candidate/black-box/handover.json` is the single source of truth. It holds the current
state, 13 verified facts, 7 debunked claims (status `outdated` / `false` / `partially
incorrect` / `superseded`), answers to REC-07, files that matter, and next actions. Every
entry cites a shift record and/or a source file and line. `blackbox.py` (stdlib Python) is
the interface: `summary`, `facts`, `claims`, `search <word>`, `note "<text>"` (persists a
dated note with an atomic write), `export` (regenerates `handover.md`). JSON is easy for
both scripts and LLMs to read, it diffs well in Git, and the Markdown export is for people.
Nothing needs installing.

## 2. Contradictions caught
- **REC-02 / Shift Beta: "never exceed speedScale 0.80".** This is false. `packages/robot-model/index.js`
  sets `timing.maxSpeedScale = 1.0` and `simulation-engine/index.js:552-562` only rejects values
  above that. The REC-02 error message itself says `[0.05, 1]`, and the record says
  `verifiedAgainstSource: false`. The controller runs at 1.0 with zero violations.
- **Shift Beta: "grasp failed from IK inaccuracy, rewrite kinematics".** This is a
  misdiagnosis. The REC-06 raw trace shows `GRIPPER_SLIP_FAULT` on attempt #1 with dXY = 9.4 mm
  (inside the 32 mm radius), and the retry succeeded. The fault is injected in
  `simulation-engine/index.js:916-935`. The fix belongs in the controller, and `packages/` is
  protected anyway.
- Also: Shift Alpha's 0.28 m barrier and z = 0.36 m fly-over height are outdated (MC-412 → 0.42 m;
  the box hangs 0.04 m below the TCP), and MC-412's "slip recovery not implemented" is now
  outdated.

## 3. Optimisation hypothesis & result
Bottleneck: the command count. Each move costs a fixed 0.15 s plus an accel/decel stop, and
Level 1 used 7–10 commands with explicit lift/descend hops. Change: grasp → release in one
planned route, an exact time cost model, and a joint-travel tie-breaker. Before → after:
avgSimTime **5.4305 → 4.5327 s (−16.5%)**, avgJoint 9.446 → 8.902 rad (−5.8%), avgPath
1.823 → 1.722 m (−5.6%), avg commands 8.83 → 7.33. 12/12 pass.

## 4. Trade-offs & continuity
Trade-off: leaving the source and arriving at Station B are no longer purely vertical. The
box may travel diagonally once its swept OBB is proven clear of the platforms, which are
modelled with only a 4 mm trim. When no route exists at the 8 mm planning margin, the
planner falls back to a 0 mm margin, which is exactly what execution checks but leaves less
real-world slack. I deliberately did **not** remove the vertical pre-grasp approach: unheld
modules are not collision bodies (`collision-engine/index.js:446-475`), so the checker could
not stop the jaws sweeping through the module.
Continuity: `python candidate/black-box/blackbox.py summary` fits on one screen. Pasted into a
fresh AI chat, it should be enough to answer what the speed limit is, why the first grasp
fails, and which controller file is active, without reading the raw logs.
