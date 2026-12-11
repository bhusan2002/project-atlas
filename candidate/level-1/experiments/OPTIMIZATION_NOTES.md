# Level 2 — Optimization Notes

**Baseline:** `candidate/experiments/baseline_metrics.json`, saved with `--save-baseline` **before any change** (Level 1 controller, all 6 scenarios × 2 seeds, start seed 100).
**Measurement:** every step below was run with
`npm run benchmark -- --scenario baseline,obstacle_barrier,obstacle_pillar_shifted,obstacle_inner_block,efficiency_corridor,soak_test_fault --runs 2 --compare-baseline`.
Every run reported here was 12/12 passing with 0 collisions and 0 violations.

## Results by step (aggregate averages)

| Step | avg simTime (s) | avg joint (rad) | avg path (m) | avg cmds | vs baseline (time / joint / path / cmds) | Decision |
|---|---|---|---|---|---|---|
| Baseline (Level 1) | 8.8851 | 12.2269 | 2.1000 | 11.5 | — | — |
| H1-A: transfers 1.0, descents 0.4 | 8.1034 | 12.2269 | 2.0999 | 11.5 | −8.8% / 0 / 0 / 0 | ✅ adopted |
| H1-B: everything 1.0 | 7.1372 | 12.2269 | 2.0999 | 11.5 | −19.7% / 0 / 0 / 0 | ❌ not adopted (see trade-offs) |
| H2 always on (yaw follows base) | 8.1027 | 12.6611 | 2.1005 | 11.5 | −8.8% / **+3.6%** / 0 / 0 | ❌ regression, reworked |
| H2 per-mission choice (fixed vs follow) | 8.1034 | 11.8125 | 2.0999 | 11.5 | −8.8% / −3.4% / 0 / 0 | ✅ adopted |
| H3: lift folded into carry route | **7.4571** | **11.7168** | **2.0774** | **10.5** | **−16.1% / −4.2% / −1.1% / −8.7%** | ✅ adopted |
| H4: rank routes by estimated time | 7.3965 | 12.0984 | 2.1399 | 10.5 | −16.8% / −1.1% / **+1.9%** / −8.7% | ❌ kept as option, not default |
| **Final (H1-A + H2 choice + H3)** | **7.4571** | **11.7168** | **2.0774** | **10.5** | **−16.07% / −4.17% / −1.08% / −8.7%** | |

## Per-scenario before → after (seed 100)

| Scenario | simTime (s) | joint (rad) | path (m) | cmds |
|---|---|---|---|---|
| baseline | 6.2714 → 5.0805 | 7.0264 → 5.7529 | 1.7035 → 1.6134 | 8 → 7 |
| obstacle_barrier | 8.1915 → 6.8025 | 14.2048 → 14.1421 | 2.1712 → 2.1727 | 10 → 9 |
| obstacle_pillar_shifted | 9.6968 → 8.1311 | 9.8545 → 8.3477 | 2.0358 → 1.9939 | 12 → 11 |
| obstacle_inner_block | 9.8650 → 8.2459 | 14.5100 → 14.4473 | 2.2968 → 2.2982 | 12 → 11 |
| efficiency_corridor | 8.6926 → 7.2873 | 12.6503 → 12.5578 | 1.9956 → 1.9873 | 12 → 11 |
| soak_test_fault | 10.5931 → 9.1951 | 15.1154 → 15.0529 | 2.3972 → 2.3987 | 15 → 14 |

Reliability after the final change: `soak_test_fault` passed 10/10 seeds, `custom_twin_columns` and `step2_noise_slip_clear` pass, and `npm test` passes 11/11.

## Hypotheses

**H1 — speedScale (follow-up to REC-02).** REC-02 claimed a 0.80 cap. The source (`packages/robot-model/index.js` `maxSpeedScale: 1.0`, plus the range check in `simulation-engine`) shows 1.0 is legal. The collision check depends only on the joint path, so speed should change time and nothing else. **Confirmed:** joint, path, commands and collisions were identical across variants, and only time changed.

**H2 — wrist counter-rotation.** Holding a fixed world yaw makes J6 cancel every radian J1 turns (about half the carry's joint travel in `baseline`). Letting yaw follow the base removes that, and the grasp offset is rotated by the same angle for the release target (placement stayed at 0.00 mm). **Partly confirmed:** it helped direct and inside routes (baseline −1.27 rad, pillar −1.21 rad) but hurt outside routes by about 1.2–1.3 rad. **Fix:** plan both strategies (planning has no side effects) and execute the verified route with less actual joint travel.

**H3 — command overhead.** Each move costs 0.15 s overhead plus its own acceleration ramp. The separate lift was a full extra command. **Confirmed:** folding it into the carry's first segment removed 1 command per mission and gave the largest time gain. Safety is kept by splitting that segment's check: the first 30% (lift-off, module about 4 mm above the platform solid) is checked at 3 mm, and the remaining 70% at the full margin (15/8/3 mm ladder). Joint motion is linear interpolation, so the split check is exact. The final descent now uses the same split, which is *stricter* than the previous whole-segment 8 mm cap.

**H4 — route ranking.** Ranking candidates by estimated time (the documented trapezoidal model + 0.15 s per move) instead of joint travel. **Not worth it:** −0.8% time for +3.3% joint and +3.0% path, with path ending up worse than the baseline. It stays available as `rankBy: 'time'`.

## Trade-offs accepted

- **Lower margin during lift-off.** The first 30% of the lift-off segment is verified at 3 mm instead of 15 mm, because the module physically starts 4 mm from the platform. The rest of the segment keeps the full margin.
- **Speed.** Transfers now run at the legal maximum (1.0). That's fine in simulation, but on real hardware it means higher dynamic loads, and stopping distance isn't modelled.
- **Not taken:** final descent and lowering stay at 0.4. That leaves about 11% more time on the table (H1-B), but the simulator has no impact or settling model to show fast placement is safe.
- **Retreat kept (H5).** The final retreat costs about 0.76 s and 1 command per mission, and is not needed for success. It's kept deliberately: it clears the gripper from the placed module and leaves the arm at a known hover pose for the next cycle.
- **Planning cost.** The carry is planned twice (fixed and follow yaw). That costs wall-clock time, but no simulated time.
