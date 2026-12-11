# Level 1 — Engineering Answers

**1. Language & routing approach.**
Python (`candidate/controller/mission_controller.py`, `"mode": "command"`), with a planner in
`candidate/strategies/path_planner.py`. Every leg first tries the direct joint-space segment. If
`checkCollision` reports a hit, the planner builds a lazy roadmap (Lazy-PRM): it samples via
waypoints on a cylindrical grid around the base (3 radii × 5 heights × 16 angles), keeps the
collision-free IK solutions as nodes, and runs Dijkstra with the edge cost set to estimated
move time (slowest joint / max speed + 0.15 s overhead). Only edges on the current best path get
collision-checked; any blocked edge is removed and the search runs again. Nothing is hard-coded:
object, destination, platforms and obstacles all come from `scanEnvironment()` and `getObjectPose()`.

**2. Most important simulator rule.**
The swept collision check covering the carried box. A route that is clear for the empty arm can
hit the barrier once the 0.07 × 0.07 × 0.08 m box hangs below the gripper. So the controller
clears its collision cache after grasping, plans the place leg with the box attached, and
executes exactly the joint segments it checked (`moveJoints`, not a re-solved `moveToPose`).
The second most important rule was the 45 mm safe release height: the box is released 6 mm
above the platform surface.

**3. Fault & uncertainty recovery.**
After every `closeGripper()` the controller calls `inspectGripper()` and confirms
`holdingObjectId`. On `GRIPPER_SLIP_FAULT` it calls `openGripper()` and closes again in place,
with up to 4 attempts. On `OBJECT_NOT_IN_RANGE` it re-reads the object and re-approaches.
For sensor noise: the ±10 mm error is well inside the 32 mm grasp envelope, so the grasp still
succeeds. Once the box is held, `getObjectPose` reports its true pose, so the controller measures
the real TCP→box offset and subtracts it when placing. That cancels the sensor bias, and
`soak_test_fault` places with dXY = 0.0 mm instead of carrying the ~2 mm reading error.

**4. Custom scenario & verification.**
`candidate/experiments/custom_gantry_maze.json` swaps the stations to opposite sides (source
at +Y, destination at −Y, closer to the base). It adds a tall column on the direct line, a
low wall in front of the destination and an inner rack near the base, and turns on noise and
a slip fault. It passes on seeds 1, 7 and 42 with a 4-waypoint route. What could still break
the controller: an obstacle that blocks the upper arm's line to a station. My first version
of the custom scenario did exactly that, with the rack at (0.22, 0.05). The IK only returned
elbow-up solutions, and every one of them hit the rack, so no controller could have solved
it. Narrow gaps finer than the sampling grid would also cause failures.
Verified myself: I confirmed in `packages/simulation-engine/index.js` (`reset`,
`getObjectPose`) that sensor noise is a fixed offset per object for each seed and is not
applied while the object is held. That is the assumption the offset calibration depends on.
