# Level 1: ATLAS-6R Pick-and-Place

This folder only indexes Level 1. The code stays at the paths the task and validator require (`assessment/level-01/TASK.md`). Do not move it.

| File | Purpose |
|---|---|
| [../atlas.config.json](../atlas.config.json) | runner config (`js-module`, entry `candidate/controller/missionController.js`) |
| [../controller/missionController.js](../controller/missionController.js) | mission controller: plan → verify → execute, grasp with slip retry, placement check |
| [../strategies/motion.js](../strategies/motion.js) | speeds, safety margins, verified joint moves |
| [../strategies/grasp.js](../strategies/grasp.js) | grasp retry, grasp-offset measurement, placement prediction |
| [../strategies/routePlanner.js](../strategies/routePlanner.js) | obstacle-aware corridor route planner |
| [../experiments/custom_twin_columns.json](../experiments/custom_twin_columns.json) | custom obstacle scenario |
| [../experiments/step2_noise_slip_clear.json](../experiments/step2_noise_slip_clear.json) | noise and slip soak scenario |
| [../notes/level-01-answers.md](../notes/level-01-answers.md) | questionnaire answers |

```bash
npm run validate -- --level 1
npm run sim -- --scenario obstacle_barrier --seed 42
```
