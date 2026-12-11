# Level 1 Engineering Answers

1. I implemented the mission in JavaScript and added a Python implementation. Both controllers discover the target, destination, workspace, and obstacles from the environment and build direct, lateral-Y, and obstacle-derived lateral-X route candidates at several clearance heights.

2. Swept collision checking with the held energy-module box mattered most. It prevented motion that looked safe at the TCP or gripper level but would collide through the carried box or an arm link.

3. The controller uses the measured source pose without adding an XY correction under bounded sensor uncertainty. After `GRIPPER_SLIP_FAULT`, it opens the gripper, re-reads the object pose, returns to a safe point, descends, and retries.

4. I added `candidate/experiments/pillar_lane_candidate.json`, with shifted stations and a wide vertical pillar. A layout with no reachable lateral route could still break the solution. I independently checked each public scenario and the custom scenario with `npm run sim`.
