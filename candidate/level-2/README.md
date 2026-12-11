# Level 2: Shift Handover Black Box and Efficiency

All Level 2 code lives in this folder. `candidate/black-box` and `candidate/notes/level-02-answers.md` are symlinks to it, because the Level 2 validator (`cli/validate.js`) and the dashboard read those paths. The Level 2 optimizations live in the shared controller in [../level-1/](../level-1/), and the baseline metrics and optimization notes are in [../level-1/experiments/](../level-1/experiments/), the folder the tools read as `candidate/experiments/`.

| File | Purpose |
|---|---|
| [../black-box/store.js](black-box/store.js) | persistent Black Box store (save / list / query / export) |
| [../black-box/cli.js](black-box/cli.js) | CLI: `handover`, `export`, `list`, `query`, `add` |
| [../black-box/data.json](black-box/data.json) | 20 verified / outdated / false claims with citations |
| [../black-box/handover.md](black-box/handover.md) | generated shift handover |
| [../black-box/README.md](black-box/README.md) | Black Box documentation |
| [../experiments/baseline_metrics.json](../level-1/experiments/baseline_metrics.json) | baseline metrics saved before optimizing |
| [../experiments/OPTIMIZATION_NOTES.md](../level-1/experiments/OPTIMIZATION_NOTES.md) | hypotheses, before/after results, trade-offs |
| [../controller/missionController.js](../level-1/controller/missionController.js), [../strategies/](../level-1/strategies/) | optimized controller (shared with Level 1) |
| [../notes/level-02-answers.md](level-02-answers.md) | questionnaire answers |

```bash
npm run validate -- --level 2
node candidate/black-box/cli.js handover
```
