# Level 1 Engineering Answers

1. **Language & Routing Approach**:
   I chose JavaScript (`mode: "js-module"`) in `candidate/controller/missionController.js`. The controller reads object, destination, and obstacle poses dynamically via `scanEnvironment()` and `getObjectPose()`, then plans collision-free joint-space paths using `solveIK` and `checkCollision`: it first checks a direct segment, then searches a 3D grid of candidate intermediate poses for the shortest 1-waypoint detour, and falls back to a 2-waypoint BFS if needed.

2. **Physical Limits & Swept Collisions**:
   Swept collision checking (which includes all arm links, the gripper, and the carried `0.07 × 0.07 × 0.08 m` box) mattered most, because a path that clears an obstacle with the TCP alone can still clip the carried box or elbow link. Using `checkCollision({ fromJoints, toJoints })` before executing `moveJoints` ensures every transit segment is verified collision-free.

3. **Fault & Uncertainty Recovery**:
   In `soak_test_fault`, `closeGripper()` can fail with `GRIPPER_SLIP_FAULT` on the first attempt, so the controller checks both `closeRes.ok` and `inspectGripper().data.holdingObjectId === objectId`. On a slip, it calls `openGripper()`, retracts to the approach height, re-reads `getObjectPose('EM-01')` (whose `±10 mm` bounded noise is within the `32 mm` XY grasp envelope), and retries cleanly.

4. **Custom Scenario & Verification**:
   I added `candidate/experiments/custom_dual_obstacles.json`, combining a `0.50 m` mid-workspace wall with a `0.60 m` inner rack at `x = 0.26`, and verified it with `npm run sim`. An obstacle layout that forms a narrow maze requiring 3+ waypoints or non-zero intermediate yaw could still break the 2-waypoint planner; I also verified the actual `solveIK` and `getRobotState` return shapes (`res.data.joints`) directly against the validator.
