# Level 2: Shift Handover Black Box and Efficiency

This folder only indexes Level 2. The code stays at the paths the task and validator require (`assessment/level-02/TASK.md`): the validator checks `candidate/black-box/` and `candidate/experiments/baseline_metrics.json`. Do not move it.

| File | Purpose |
|---|---|
| [../black-box/store.js](../black-box/store.js) | persistent Black Box store (save / list / query / export) |
| [../black-box/cli.js](../black-box/cli.js) | CLI: `handover`, `export`, `list`, `query`, `add` |
| [../black-box/data.json](../black-box/data.json) | 20 verified / outdated / false claims with citations |
| [../black-box/handover.md](../black-box/handover.md) | generated shift handover |
| [../black-box/README.md](../black-box/README.md) | Black Box documentation |
| [../experiments/baseline_metrics.json](../experiments/baseline_metrics.json) | baseline metrics saved before optimizing |
| [../experiments/OPTIMIZATION_NOTES.md](../experiments/OPTIMIZATION_NOTES.md) | hypotheses, before/after results, trade-offs |
| [../controller/missionController.js](../controller/missionController.js), [../strategies/](../strategies/) | optimized controller (shared with Level 1) |
| [../notes/level-02-answers.md](../notes/level-02-answers.md) | questionnaire answers |

```bash
npm run validate -- --level 2
node candidate/black-box/cli.js handover
```
