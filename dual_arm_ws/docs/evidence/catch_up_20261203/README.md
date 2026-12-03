# Moving Speed catch-up only when behind (2026-12-03, no hardware)

## Change

`moving_speed()` in `src/cm530_hardware/src/scheduler.cpp` was `max(gain*|v|, |error|/catch_up)`. When gravity pulled a joint ahead of its reference (leaving HOME, diag_20261119 section 4) the error grew and the catch-up term raised Moving Speed, so the servo snapped back and overshot again (about 4 Hz lift sway).

Now the commanded velocity is signed in raw counts (`system_interface.cpp` multiplies by the joint's calibration `direction`). When the error (target minus present) points against the motion, the motor is ahead and the catch-up term is 0; only the velocity lead applies, floored at `speed_min`. Behind the motion or at rest nothing changes. The prototype launch keeps `speed_catch_up_ms` at 250 (the 600 ms trial in 4ecedfa is dropped), so moves are not slower.

## Checks (WSL2 Ubuntu 24.04, ROS 2 Jazzy)

| Check | Command | Result |
|---|---|---|
| New gtest before the change | `cmake <src/cm530_hardware> -DBUILD_TESTING=ON`, `ctest` | FAIL as expected: `MovingSpeed.CatchesUpOnlyWhenBehindTheMotion` got 89 where 53 was expected |
| gtest after the change | same | PASS, 5/5 |
| ASan + UBSan | `-DCM530_SANITIZE=address,undefined`, `ctest` | PASS, 5/5 |
| TSan | `-DCM530_SANITIZE=thread`, `setarch -R ctest` | PASS, 5/5. Without `setarch -R` every binary dies at start on this WSL kernel (6.6.87.2); environment, not code |
| Mock Serial integration | `colcon build --packages-select cm530_hardware dual_arm_description dual_arm_bringup`, `CM530_MOCK_EVIDENCE=docs/evidence/catch_up_20261203/mock_integration python3 scripts/test_cm530_mock.py` | PASS, 7/7 ([mock_integration/cm530_mock_integration.json](mock_integration/cm530_mock_integration.json)); the first attempt failed only because the evidence directory did not exist |

NOT_RUN: field run. On the Orin: `git pull`, `colcon build`, then record HOME->A and HOME->B bags and compare lift ripple with `sway.py` against the 12-03 13:39 bag (p2p about 20 counts).
