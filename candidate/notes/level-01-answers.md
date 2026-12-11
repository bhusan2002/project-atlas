# Level 1 Engineering Answers

1. **Language & Routing Approach:** I used JavaScript so the same controller runs in both the dashboard and headless validator. The controller reads the sensed object, destination, workspace, and obstacle geometry; builds direct, overhead, and dynamically offset detour candidates; then tests IK branches and full swept segments before executing a route.

2. **Physical Limits & Swept Collisions:** Swept collision checking mattered most because a valid endpoint is not sufficient: an arm link or the carried module can strike an obstacle between endpoints. I therefore validate both each IK configuration and every complete joint-space segment, including a safety margin, before sending a motion command.

3. **Fault & Uncertainty Recovery:** After closing, the controller checks both the command result and `inspectGripper()` for the expected object. A failed or slipped grasp is opened and retried cleanly, while bounded sensor uncertainty is handled by using the reported pose directly without adding bias; the error remains within the gripper capture envelope.

4. **Custom Scenario & Verification:** I added `custom_offset_guard.json`, with shifted stations, a rotated module, and a guard offset from the public barrier layout. A very narrow maze with no reachable top-down IK corridor could still defeat this finite candidate-route planner. I personally verified the custom simulation and the complete Level 1 validator results rather than assuming the generated route was collision-free.
