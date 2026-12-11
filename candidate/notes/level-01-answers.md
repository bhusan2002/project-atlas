# Level 1 Engineering Questionnaire Answers

1. **Language & Routing Approach**:
   I chose **JavaScript** (`mode: "js-module"` in `candidate/atlas.config.json`) because it runs directly in-process in both the headless CLI and the browser 3D dashboard without HTTP round-trip overhead per planning call. In `candidate/strategies/motionPlanner.js`, the controller reads `env.objects`, `env.destination`, and `env.obstacles` dynamically, checks direct swept collisions first, and otherwise routes around obstacles using Cartesian-guided via-points with a deterministic Bidirectional RRT-Connect fallback in 6-DOF joint space followed by greedy path shortcutting.

2. **Physical Limits & Swept Collisions**:
   **Swept link and carried-box collision checking** mattered most, because a path that clears obstacles with an empty gripper can still clip them when carrying the `0.07 × 0.07 × 0.08 m` Energy Module. Using `checkCollision({ fromJoints, toJoints })` after picking up the module—and selecting collision-free IK branches from `solveIK(...).allSolutions`—ensures every link, the gripper, and the held box stay clear of barriers, tall columns, and inner racks.

3. **Fault & Uncertainty Recovery**:
   In `soak_test_fault`, `readObjectPose` averages multiple `getObjectPose` samples without adding any artificial XY bias, keeping the grasp target well inside the `32 mm` XY capture zone under `±10 mm` sensor noise. For `GRIPPER_SLIP_FAULT`, the grasp loop checks both `closeGripper().ok` and `inspectGripper().data.holdingObjectId`; on a slip, it calls `openGripper()`, re-reads the object pose, re-aligns, and retries cleanly.

4. **Custom Scenario & Verification**:
   I added `candidate/experiments/custom_obstacles.json` (`custom_dual_corridor`), combining an inner equipment rack, a `0.88 m` tall central pillar, shifted stations, a `0.7854 rad` rotated module, `±10 mm` sensor noise, and a gripper slip fault. A very tight maze requiring non-top-down wrist orientations (`q5 != π/2`) could still challenge the top-down IK via-points, though the 6D joint-space RRT-Connect fallback handles arbitrary joint-space detours. I directly verified `computeFK`’s return structure (`data.tcp.position`, not `tcpPosition`) in `packages/kinematics/index.js` and ran `npm run validate -- --level 1` plus a 6-seed `soak_test_fault` benchmark (`6/6` pass).

