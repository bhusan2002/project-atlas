# ATLAS-6R Engineering Handover

## Current verified state

- Level 1 is validated. The controller dynamically reads scene geometry, checks all IK configurations and swept paths, accounts for the carried module, and recovers from `GRIPPER_SLIP_FAULT`.
- The valid speed range is `0.05–1.0`; `1.0` is permitted by `packages/robot-model/index.js` and enforced by `packages/simulation-engine/index.js`. REC-02 only proved that `1.2` is invalid.
- Maintenance order **MC-412** replaced the old 0.28 m baffle with a 0.42 m barrier, shifted Station B +40 mm Y, enabled bounded sensing uncertainty, and recorded intermittent first-attempt slip.
- **REC-06** proves the Station A incident was `GRIPPER_SLIP_FAULT`, not IK error: positioning was within 9.4 mm and open/retry succeeded.

## Outdated or false claims

- **Outdated:** Shift Alpha's claim that `z=0.36 m` always clears central barriers. MC-412 raised the barrier; derive routes from live obstacle dimensions.
- **False:** Shift Beta's claim that the safe speed cap is 0.80. The code permits 1.0.
- **False diagnosis:** Rewriting `packages/kinematics/index.js` is not the remedy for the Station A slip. REC-06 identifies the injected gripper fault explicitly.

## Continuity instructions

Do not modify `packages/` or public scenarios. Preserve collision checking, destination descent, gripper inspection/retry, and `seedJoints` continuity. Run the six-scenario benchmark and validator after every controller change. `store.js` exposes persistent list/query/save/export functions for future chats and teammates.
