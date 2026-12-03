# Prototype speed-ups without slower motion (2026-12-03, no hardware)

User decision after the project review: cut waiting time, not motion speed. Baseline is the 2026-11-26 15:59 run (`field_20261126/sway_analysis_1557/coord_log.txt`, about 92 s per object).

| # | Change | Where | Evidence it targets | Expected per object (estimate) |
|---|---|---|---|---|
| 1 | `release_settle_s: 0.8` (prototype only, 0.5 .. `vacuum_settle_s`); the grasp keeps `grasp_settle_s` 1.2 | `task_config.py`, `gateways/gripper.py`, `config/prototype/coordinator.yaml` | `RELEASE_B 2.60 s (vacuum 2.00)` | about 2.4 s (release in B and in C) |
| 2 | An env query skips its image wait when the previous query already had an image `settle_s + SCENE_LAG_S` after the last move or suction step and nothing moved since (`SceneActivity`, prototype only; every task start counts as a change) | `gateways/env_scene.py`, `coordinator_node.py` | `CHECK_ZONES` then `QUERY_TARGET`, each `camera_wait` about 1.0 s with no move between | about 2 s |
| 4 | Auto resume stops when the same fault (numbers ignored) comes back with no C slot filled since | `workflow/transfer.py` | 11-26: three resumes for the same 10-11 mm B offset, `RESUME` about 2.2 s each plus the repeated steps | only when that fault occurs |

Risk of 1: lifting before the cup vents dragged a cap in B on 2026-11-17. 0.8 s is not measured; if a cap moves on lift, raise `release_settle_s` (up to 2.0) or remove the line.

## Checks (WSL2 Ubuntu 24.04, ROS 2 Jazzy)

| Check | Result |
|---|---|
| New tests failed before the change (missing `SceneActivity`; resume tests) | FAIL as expected |
| Coordinator unit tests after `colcon build --packages-select dual_arm_coordinator` | PASS 520 (508 before, 12 new) |
| HMI unit tests | PASS 323 |

The existing `test_resumes_are_limited` repeated one fault with no progress, which now stops after one resume; it uses two different faults instead.

NOT_RUN: Mock Serial (driver unchanged), any ROS run with the env camera, field runs. On site compare the `TIMING SUMMARY` with the 11-26 run: `vacuum` per release about 0.8 s, `camera_wait` near 0 on the second of two queries in a row.
