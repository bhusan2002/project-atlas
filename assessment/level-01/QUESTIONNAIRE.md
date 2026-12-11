# Level 1 Engineering Questionnaire (~3 minutes)

Save your brief answers to `candidate/notes/level-01-answers.md` and commit them with your Level 1 code and `assessment/results.json`. Two to four sentences per question is plenty.

1. **Language & Routing Approach**: Which language did you choose, and how does your controller dynamically plan collision-free 3D paths across `baseline`, `obstacle_barrier`, `obstacle_pillar_shifted`, and `obstacle_inner_block`?
2. **Physical Limits & Swept Collisions**: Which simulator rule (3D coordinates, swept link/carried-box collision, IK branch selection, grasp range, or safe release height) mattered most when designing your controller?
3. **Fault & Uncertainty Recovery**: How did you diagnose and handle `GRIPPER_SLIP_FAULT` and bounded sensor uncertainty in `soak_test_fault`?
4. **Custom Scenario & Verification**: What custom scenario did you add under `candidate/experiments/`, what obstacle layout could still break your solution, and name one detail you verified yourself instead of trusting an AI assistant on faith.

<!-- Answers are given in`candidate/notes/level-01-answers.md` folder  -->   