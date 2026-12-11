# Level 1: ATLAS-6R Pick-and-Place

All Level 1 code lives in this folder. The old paths `candidate/controller`, `candidate/strategies`, `candidate/experiments` and `candidate/notes/level-01-answers.md` are symlinks to these folders, because the provided tools (`cli/`, the dashboard, `atlas.config.json`) and the task spec use those paths. Do not delete the symlinks.

| File | Purpose |
|---|---|
| [../atlas.config.json](../atlas.config.json) | runner config (`js-module`, entry `candidate/controller/missionController.js`) |
| [../controller/missionController.js](controller/missionController.js) | mission controller: plan → verify → execute, grasp with slip retry, placement check |
| [../strategies/motion.js](strategies/motion.js) | speeds, safety margins, verified joint moves |
| [../strategies/grasp.js](strategies/grasp.js) | grasp retry, grasp-offset measurement, placement prediction |
| [../strategies/routePlanner.js](strategies/routePlanner.js) | obstacle-aware corridor route planner |
| [../experiments/custom_twin_columns.json](experiments/custom_twin_columns.json) | custom obstacle scenario |
| [../experiments/step2_noise_slip_clear.json](experiments/step2_noise_slip_clear.json) | noise and slip soak scenario |
| [../notes/level-01-answers.md](level-01-answers.md) | questionnaire answers |

```bash
npm run validate -- --level 1
npm run sim -- --scenario obstacle_barrier --seed 42
```
