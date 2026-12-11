# Level 2 Optimization Notes

## Baseline

Command: `npm run benchmark -- --scenario baseline,obstacle_barrier,obstacle_pillar_shifted,obstacle_inner_block,efficiency_corridor,soak_test_fault --runs 2 --save-baseline`

The Level 1 controller passed 10/12 runs. Its aggregate averages were 7.0970 s simulated time, 10.6664 rad joint movement, 1.7863 m TCP path, and 8.67 commands. The new `efficiency_corridor` exposed a reliability gap: the initial home-to-pick segment did not consider a route around the overhead duct, so both runs stopped before executing a command.

## Hypothesis and changes

1. REC-02 incorrectly inferred a 0.80 speed cap from a failed 1.2 test. Source inspection confirms 1.0 is valid, so collision-prechecked joint moves now use 1.0 and vertical pick/place moves use 0.65–0.75.
2. Reuse the dynamic obstacle-derived route generator as a fallback for the initial approach. This adds waypoints only when the direct home-to-pick route is unsafe, preserving the shorter direct plan elsewhere.

No collision checks, safety margins, grasp verification, slip recovery, or placement descent were removed.

## Measured result

The comparison benchmark passed 12/12 runs with zero collisions. Aggregate averages were 6.9943 s, 12.6474 rad, 2.2051 m, and 11.33 commands. Despite including two newly successful corridor runs instead of two zero-duration failures, average time improved by 1.45%; reliability improved from 83.3% to 100%.

For the five scenarios that already passed, simulated time improved without changing their joint route: baseline 7.3843→5.5767 s, barrier 7.9442→5.9798 s, pillar 10.6697→8.5350 s, inner block 7.9664→5.9878 s, and soak fault 8.6171→6.6640 s. The trade-off is that the efficiency corridor uses 16 commands and a 2.5133 m path to maintain a conservative route around both the baffle and overhead duct.
