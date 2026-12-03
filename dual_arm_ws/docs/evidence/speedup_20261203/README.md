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

## Second round: B pick correction and fast lift (2026-12-03, no hardware)

User decision after the second review: S1 (arm 2 picks at the observed B object) and F1 (faster lifts). F3 (camera wait of lag only after a move) was dropped: the `still` time in the log is the wait before a move, nothing proves the arm still after one, so `settle_s` in the camera wait is still needed.

| Change | Where | Evidence it targets | Expected |
|---|---|---|---|
| `b_pick_correction: true` (prototype only, needs `b_teach`): arm 2's taught B 'above' and 'contact' poses are moved sideways to the object the env camera sees, keeping each pose's height and tool axis (`solve_line_holding_tool`); `b_pick_tolerance_m` still stops a farther object; the gateway logs the shift in mm | `motion.py` `b_pose`/`move_b`, `arm2_workflow.py`, `ports.py`, `task_config.py` | 11-26: 8 measurements 10-11 mm from arm 2's taught point; cup radius 9 mm on a 12.5 mm cap seals only within about 3.5 mm, and with `auto_confirm` and no vacuum sensor a leaking grasp is not detected | arm 2 grasps centred on the cap; no time change |
| `lift_slow_m: 0.008` (prototype only, 0.002..0.03): a contact move that ends higher than it starts runs at contact speed while the tool is less than 8 mm above its start, then up to transport speed; acceleration unchanged (`profile_times`) | `motion_math.py`, `motion.py` `_lift_limits`, `task_config.py` | `LIFT_A` move 3.70-3.85 s, `LIFT_B` 3.06 s at contact speed (0.1 rad/s) | model, arm 1 B lift 38 mm: 3.00 s -> 2.15 s (the log had 3.06 s); 33 mm: 2.60 -> 2.00 s. About 0.6-0.9 s per lift, 4 lifts per object: about 3 s per object. The earlier 8-10 s guess ignored the acceleration limit |

Risks: if the env camera, not the object, is off in B, the correction makes arm 2 miss (11-17 the camera saw the object 3 mm from the taught point and arm 2 picked it, so the camera looked right there; judgement). Set `b_pick_correction: false` to go back. A faster lift could shake off a held cap or drag a released one: raise `lift_slow_m` or remove it.

| Check | Result |
|---|---|
| New tests before the change (`profile_times` import, gateway lift and B shift, `b_pick_correction` setting) | FAIL as expected (config tests were written first but only run after) |
| Coordinator unit tests after `colcon build --packages-select dual_arm_coordinator` | PASS 551 (520 before) |
| HMI unit tests | PASS 323 |

NOT_RUN: Mock Serial, any ROS run, field runs. On site check the log line `arm2 B ...: moved by (dx, dy) mm to the observed object` against where the cup lands on the cap, and `LIFT_*` move times in the `TIMING SUMMARY`.

## Third round: missed pick retry, shorter transit still check, 4 mm waypoints (2026-12-03, no hardware)

Timing baseline: 11-19 13:44 run (`diag_20261119/sway_analysis_1344/coord_log.txt`), the last log with complete arm 2 cycles, about 80 s per object. Also seen there: `arm2:CHECK_ZONES` (zone + grid) waited 2.0 s and `VERIFY_C` 4.1-4.2 s for camera images; round one's query skip covers those, so its saving is probably 4-5 s per object rather than 2 s (inference).

| Change | Where | Evidence | Expected per object |
|---|---|---|---|
| `a_pick_retries: 2` (prototype, 1..3): zone B clear but empty after arm 1's release and HOME raises `MissedPick`; the cycle gives B back, removes the planning-scene B object (`PICK_RETRY` in the timing log) and starts again; the env camera tries objects within 20 mm of a missed target last; more misses fault as before | `workflow/ports.py`, `arm1_workflow.py`, `transfer.py`, `gateways/env_scene.py` (`MISSED_RADIUS_M`), `task_config.py` | a miss faulted at `VERIFY_B` and cost a RESUME; with round one's rule the same miss twice in a row ended the run | only on a miss: no fault, no resume |
| `transit_settle_s: 0.3` (prototype, 0.1..`settle_s`): the still check before a non-contact move uses two 0.3 s windows, the threshold scaled to keep 1 count per 0.5 s; contact moves keep `settle_s` | `gateways/motion.py` `_plan_and_move`, `_wait_still`, `task_config.py` | `still 1.00-1.01` before `APPROACH_B`, `APPROACH_C` and both `HOME_EMPTY` | about 1.6 s (0.4 s x 4) |
| `motion.waypoint_step_m` 0.002 -> 0.004 (prototype file) | `config/prototype/coordinator.yaml` | `other` 0.7-0.9 s in arm 1 `DESCEND_A`, `LIFT_A`, `LIFT_B` | about 1 s, inference (see below) |

Found while testing: with a 0.3 s window and the old fixed 1-count threshold, a 3 counts/s sag passed as still (`test_a_sag_still_holds_the_shorter_window` failed); the threshold now scales with the window. A 3-4 Hz, 2-count hunting joint still passes within 1 s.

4 mm waypoints: model drift of the joint path from the straight line is at most 0.04 mm (zone A descents on a 4 x 4 grid, the tilted B lift), against 0.01 mm with 2 mm. On WSL the IK of an 18-point line takes 0.05-0.07 s, yet the Orin log shows 0.7-0.9 s `other` in those steps; the cause is not measured (judgement: slower CPU or a low power mode; check `sudo nvpmodel -q` on the Orin). If `other` is not IK, the 4 mm step saves less.

| Check | Result |
|---|---|
| New tests before the change (`MissedPick`, env avoid order, `a_pick_retries` / `transit_settle_s` settings, transit window) | FAIL as expected |
| Coordinator unit tests after `colcon build --packages-select dual_arm_coordinator` | PASS 572 (551 before) |
| HMI unit tests | PASS 323 |

NOT_RUN: ROS and field runs. On site: `PICK_RETRY` lines and that the second pick goes to another cap; `still` before transits about 0.6 s; `other` in `DESCEND_A`, `LIFT_A`, `LIFT_B`.
