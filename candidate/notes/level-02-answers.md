# Level 2 Engineering Answers

1. **Black Box Design:** I implemented a JavaScript store plus a readable Markdown handover. `store.js` contains grounded verified and rejected records, supports query/export, and persists new entries to JSON; `handover.md` lets a fresh teammate understand the critical state without running code.

2. **Contradictions Caught:** Shift Alpha's 0.28 m barrier and universal 0.36 m clearance are obsolete because MC-412 installed a 0.42 m barrier. REC-02's 0.80 speed cap is also false: it only tested 1.2, while `packages/robot-model/index.js` and the engine permit up to 1.0. REC-06 additionally proves the Station A failure was `GRIPPER_SLIP_FAULT`, not IK error.

3. **Optimization Hypothesis & Result:** I expected unused safe velocity headroom and the initial approach planner to be the main bottlenecks. Raising prechecked motion speeds within the verified 1.0 cap and adding dynamic approach-route fallback changed the benchmark from 10/12 passes at 7.0970 s average to 12/12 at 6.9943 s; baseline alone improved from 7.3843 s to 5.5767 s.

4. **Trade-Offs & Continuity:** I retained the 6 mm planning margin and every swept-collision check, accepting 16 commands and a 2.5133 m path in the tight efficiency corridor instead of taking a brittle shortcut. A fresh reader can use only the Black Box to identify MC-412 changes, verified limits, debunked claims, affected files, required fault recovery, and the next validation action.
