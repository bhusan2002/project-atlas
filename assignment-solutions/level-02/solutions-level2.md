# Level 2 — Step-by-Step Solution Plan & Implementation Log

**Goal:**
1. **Part A — The Black Box:** Distill the 7 shift records in `assessment/level-02/shift-records/` into a persistent handover under `candidate/black-box/` separating verified facts from outdated/contradicted claims with citations.
2. **Part B — Efficiency Optimization:** Improve `simTime`, `totalJointMovement`, `endEffectorPathLength`, and `commandCount` across all 6 scenarios (`baseline`, `obstacle_barrier`, `obstacle_pillar_shifted`, `obstacle_inner_block`, `efficiency_corridor`, `soak_test_fault`) compared to `candidate/experiments/baseline_metrics.json`.

---

## Baseline (Pre-Optimization)
Captured via `npm run benchmark -- --scenario baseline,obstacle_barrier,obstacle_pillar_shifted,obstacle_inner_block,efficiency_corridor,soak_test_fault --runs 2 --save-baseline`:
- `avgTime = 6.7925s`
- `avgJoint = 9.8226rad`
- `avgPath = 2.0099m`
- `avgCmds = 9.5`
- `pass = 12/12` (100%, 0 collisions)

---

## Step-by-Step Plan

### Step 1 — Save Pre-Optimization Baseline
- **What:** Capture Level 1 metrics across all 6 scenarios in `candidate/experiments/baseline_metrics.json`.
- **Status:** Done

### Step 2 — Optimize Movement & Efficiency (Part B)
- **What:** Optimize `candidate/strategies/motionPlanner.js` and `candidate/controller/missionController.js`:
  - Use `speedScale: 1.0` (legal maximum) for transit and calibrated high-speed approach/retract.
  - Minimize `commandCount` (each move adds `0.15s` dispatch/settle overhead) by trimming unnecessary hover/retract height and eliminating redundant intermediate moves when `checkCollision` confirms direct segments are clear.
  - Score IK branches and path candidates by **actual segment motion time** (`max_i(|dq_i| / v_max_i)`) rather than only Euclidean joint distance.
- **Files Updated:** `candidate/strategies/motionPlanner.js`, `candidate/controller/missionController.js`
- **Status:** In Progress

### Step 3 — Build Persistent Black Box Handover (Part A)
- **What:** Read all 7 files in `assessment/level-02/shift-records/` and cross-check against `packages/` source code, then build `candidate/black-box/store.js` + persisted handover data.
- **Status:** Pending

### Step 4 — Validate Level 2 & Complete Questionnaire
- **What:** Run `npm run validate -- --level 2` and save `candidate/notes/level-02-answers.md`.
- **Status:** Pending

