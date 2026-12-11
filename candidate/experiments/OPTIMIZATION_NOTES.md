# Level 2 Optimization Notes

## Hypothesis

The efficiency corridor is slowest because the controller first chooses 0.55 m for held-object transport. The 0.28 m lower baffle and overhead duct create a usable mid-height corridor around 0.34–0.38 m.

## Change

- Add 0.34 m, 0.38 m, and 0.42 m as held-transport height candidates before 0.55 m.
- Raise verified joint and Cartesian moves to `speedScale = 1.0`, the documented maximum.
- Preserve static IK, swept collision, held-object collision, slip retry, and destination placement checks.
- Keep route candidates dynamic and reject unsafe layouts.

## Trade-off

Lower transport reduces vertical and path distance but reduces obstacle clearance. This change is accepted only because every candidate remains checked by swept collision with the held Energy Module and is rejected if any collision or IK failure occurs.

## Verification

Before optimization: saved in `candidate/experiments/baseline_metrics.json`.

- 12 runs, 100% success.
- Average sim time: `10.5664 s`.
- Average joint movement: `15.2974 rad`.
- Average TCP path: `3.1432 m`.
- Average commands: `13.67`.
- Efficiency corridor: `13.5118 s`, `23.0605 rad`, `4.0925 m`, `16 commands`.

After optimization: 30 runs across all six scenarios, 100% success.

- Average sim time: `8.3544 s` (`20.93%` improvement in the five-run benchmark).
- Average joint movement: `12.9538 rad` (`15.32%` improvement).
- Average TCP path: `2.7009 m` (`14.07%` improvement).
- Average commands: `14.33` (`-4.83%` relative change).
- Efficiency corridor: `8.3669 s`, `12.4198 rad`, `2.6335 m`, `14 commands`.
- Zero collisions and zero constraint violations.

The Level 2 validator compared the suite against the saved baseline and reported `21.22%` average sim-time improvement and `16.63%` joint-movement improvement.
