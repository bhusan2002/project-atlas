# Level 2 Engineering Answers

1. I used a Markdown handover for human readability, a JSON handover for structured facts, and `store.js` with disk persistence for process-restaring lookup and export.

2. The 0.28 m barrier and 0.36 m clearance advice are outdated because MC-412 upgrades the barrier to 0.42 m. The assumed 0.80 speed maximum is false because source code and REC-02 verify the actual maximum is 1.0.

3. I targeted the controller's 0.55 m transport route and 0.70 default speed. Across 12 baseline runs versus 30 optimized runs, average sim time improved from 10.5664 s to 8.3544 s, joint movement from 15.2974 rad to 12.9538 rad, and TCP path from 3.1432 m to 2.7009 m.

4. Lower corridor candidates reduce travel but accept less clearance, so they remain valid only after static and swept held-object collision checks. The Black Box separates verified facts, outdated claims, source citations, and next actions for a fresh reader.
