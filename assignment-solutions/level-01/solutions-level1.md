# Level 1 — Step-by-Step Solution Plan & Implementation Log

**Language:** JavaScript (`"mode": "js-module"` in `candidate/atlas.config.json`)  
**Goal:** Build a dynamic, deterministic, collision-free, fault-resilient pick-and-place controller for **ATLAS-6R** that passes all 5 Level 1 public scenarios, passes a custom obstacle scenario, and unlocks Level 2.

---

## Step-by-Step Plan (What, How, and Which Files)

### Step 1 — Verify Baseline Environment & Tests
- **What:** Confirm the simulator, unit tests, and diagnostic demo run cleanly before making changes.
- **How:** Run `npm run test` and `npm run diagnostic` from `project-atlas/`.
- **Files Created / Updated:** None (verification only).
- **Status:** Pending

---

### Step 2 — Build Dynamic Collision-Free Path Planner & IK Selector
- **What:** Create a reusable, pure ES-module planning helper so the robot dynamically routes around arbitrary 3D obstacles (low walls, tall pillars, inner racks) without hardcoded waypoints.
- **How:**
  - Read workspace bounds and obstacles dynamically via `scanEnvironment()`.
  - Implement **IK branch selection** using `solveIK(pose, { seedJoints })`: inspect `allSolutions`, filter out colliding configurations with `checkCollision`, and pick the valid branch with minimum joint distance from the current joints.
  - Implement **deterministic joint-space path planning**:
    1. Try a direct swept-collision-checked segment (`checkCollision({ fromJoints, toJoints })`) first.
    2. If blocked, run a deterministic PRM / RRT-style joint-space graph search (using a fixed-seed PRNG so runs are 100% repeatable across clean resets) over valid collision-free joint configurations.
    3. Apply deterministic path shortcutting (`checkCollision` between non-adjacent waypoints) to remove unnecessary detours and reduce `simTime` and `totalJointMovement`.
  - Keep the module pure JS (no Node `fs` imports) so it works in both headless CLI and the browser 3D dashboard (`npm run dev`).
- **Files Created / Updated:**
  - **Create:** `candidate/strategies/motionPlanner.js`
- **Status:** Pending

---

### Step 3 — Implement the Fault-Resilient Mission Controller
- **What:** Replace the starter stub in `missionController.js` with the full dynamic pick-and-place and fault-recovery mission sequence.
- **How:**
  1. **Sense environment:** Call `scanEnvironment()` and `getObjectPose('EM-01')` to get dynamic `EM-01` position/yaw, `destination` position/`surfaceZ`/`tolerance`, and `platforms`.
  2. **Pick sequence (`EM-01`):**
     - Compute a collision-free path to a **pre-grasp hover** pose above `EM-01` (matching `EM-01` yaw, pointing straight down).
     - Descend cleanly to the grasp pose (`<= 32 mm` XY, `<= 28 mm` Z from `EM-01` center).
     - **Gripper slip recovery loop:** Call `closeGripper()`, then verify with `inspectGripper()`. If `GRIPPER_SLIP_FAULT` occurs or `holdingObjectId !== 'EM-01'`, call `openGripper()`, re-read `getObjectPose('EM-01')`, re-align if needed, and retry.
  3. **Transit & Place sequence (Processing Station B):**
     - Lift vertically to a safe clearance height above Source Station A.
     - Plan and execute a collision-free joint-space path from lift pose to a **pre-place hover** pose above `destination.position` (using `checkCollision` so the carried `0.07 × 0.07 × 0.08 m` box never hits obstacles).
     - Descend to the safe release height (`<= 25 mm` XY of Station B center, `<= 45 mm` above `destination.surfaceZ` so `UNSAFE_DROP_HEIGHT` is never triggered).
     - Call `openGripper()`, retract upward safely, and verify `getMissionStatus().data.success === true`.
  4. **Sensor noise resilience:** Avoid introducing any artificial XY offset under `±10 mm` bounded sensor noise; optionally sample/verify pose cleanly within grasp tolerance.
- **Files Created / Updated:**
  - **Update:** `candidate/controller/missionController.js`
- **Status:** Pending

---

### Step 4 — Test All 5 Public Level 1 Scenarios
- **What:** Verify the controller passes every Level 1 scenario with zero collisions and deterministic repeatability.
- **How:** Run:
  - `npm run sim -- --scenario baseline --seed 42` (twice to check determinism)
  - `npm run sim -- --scenario obstacle_barrier --seed 42`
  - `npm run sim -- --scenario obstacle_pillar_shifted --seed 42`
  - `npm run sim -- --scenario obstacle_inner_block --seed 42`
  - `npm run sim -- --scenario soak_test_fault --seed 77`
- **Files Created / Updated:** None (simulation testing; fix any edge cases in `candidate/strategies/motionPlanner.js` or `candidate/controller/missionController.js` if found).
- **Status:** Pending

---

### Step 5 — Create & Verify a Custom Obstacle Scenario
- **What:** Add at least one custom obstacle scenario JSON under `candidate/experiments/` and verify the controller passes it.
- **How:** Copy a public scenario template (e.g., `baseline.json`), add a challenging custom obstacle layout (e.g., staggered barrier + pillar or overhead bridge), save it under `candidate/experiments/`, and run `npm run sim -- --scenario <path-or-name> --seed 42`.
- **Files Created / Updated:**
  - **Create:** `candidate/experiments/custom_obstacles.json`
- **Status:** Pending

---

### Step 6 — Run Official Level 1 Validation & Complete Questionnaire
- **What:** Generate the official Level 1 pass record (unlocking Level 2) and write the engineering questionnaire answers.
- **How:**
  - Run `npm run validate -- --level 1` (writes `assessment/results.json` and unpacks `assessment/level-02/TASK.md`).
  - Write concise 2–4 sentence answers to the 4 questions in `assessment/level-01/QUESTIONNAIRE.md`.
- **Files Created / Updated:**
  - **Generated:** `assessment/results.json` (and unlocked `assessment/level-02/TASK.md`)
  - **Create:** `candidate/notes/level-01-answers.md`
- **Status:** Pending

