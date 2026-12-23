# Servo bridge: disabled build, full suite and gait replay (Cloud, 2026-12-23)

**Validated:** branch `spiderx/m10-servo-bridge` at `03d2f569951bf6af1bc4a7a97ca8202c1eabf964`, clean worktree, fresh colcon bases.
**VIRTUAL servos only.** No hardware, no simulator, no gait dispatched through a controller. The
bench tests move one virtual joint at a time in the real ros2_control stack.

**Result: PASS.**

| Suite | Result |
|---|---|
| `colcon test` | **2114 tests, 0 errors, 0 failures, 0 skipped**: 2057 test cases + 57 CTest entries; collection check PASS |
| `src/spiderx_scripts/test` | 2 passed |
| `scripts/s2` | 48 tests OK (skipped=3) |
| `scripts/s3` | 86 tests OK |
| `scripts/s4` | 378 tests OK |
| `scripts/m7` | 6 passed |

The 3 skips in `scripts/s2` are the known ones that need an `S2_BAG`.

**Checks of the fresh installation** (`checks/phase0_checks.txt`): the three dispatch gates are
`False`, both M6 `--live` commands refuse with exit 3, and the phase library and `library.json`
have the digests recorded in S2.

**Gait replay** (`checks/servo_gait_report.json`): 12 full gait cycles per row, tolerance
0.05 rad. The virtual servos carry no load, so this says nothing about torque.

| Assumed servo | Largest lag | Commands cut / slowed | Within tolerance |
|---|---|---|---|
| bench default | 0.0108 rad | 0 / 0 | yes |
| coarse steps (1024 per turn) | 0.0130 rad | 0 / 0 | yes |
| response 0.10 s | 0.0219 rad | 0 / 0 | yes |
| response 0.15 s | 0.0327 rad | 0 / 0 | yes |
| response 0.20 s | 0.0432 rad | 0 / 0 | yes |
| response 0.30 s | 0.0633 rad | 0 / 0 | **no** |
| top speed 0.30 rad/s | 0.0108 rad | 0 / 0 | yes |
| top speed 0.20 rad/s | 0.0213 rad | 0 / 0 | yes |

The replay ran in the fresh installation of run 3 below, which is the same commit.

## Three earlier full runs failed

Their logs are not kept here. This is a complete new run, not a patchwork of passing parts.

**Run 1, at `68f2bd3` (never pushed): one failure, a fault in a new test.**
`test_after_a_fault_the_old_motion_does_not_resume` timed out because the controller spawner got no
answer from the controller manager. The test itself was polling the same service with short-lived
clients while the spawner worked. In a repeat measurement the spawner went unanswered in 2 of 34
bench starts with that polling and in 0 of 66 without it. The test now waits for the spawner first;
50 of 50 further starts worked. No bridge code changed. The samples are too small to exclude a rarer
middleware problem.

**Runs 2 and 3, at `03d2f56` (the commit validated here): existing tests failed because of how and
where they ran.** All of them passed in run 1, and this branch does not change them or the package
they test.
- **Time limit.** `test_m61_gait_replay` (both runs), `test_eval_runner` and `test_eval_records`
  (run 3) were stopped at the default 60 s limit; no assertion failed. Run directly, without the
  limit, all three passed. The machine is slower than on 2026-12-16: with only these two running,
  `test_eval_runner` took 56 s (34 s then) and `test_m61_gait_replay` 59 s (32 s then). This run
  used a 240 s limit for the tests that have the default one.
- **Process scan** (run 2). `test_m61_restore_script` looks for leftover simulator processes and
  matched the text of an unrelated shell command. No other work ran on the machine during this run.

## Method

`tools/split_build_test.sh` runs the steps of
`docs/evidence/m55/s4e_h11_validation_20261214T080611Z/tools/fresh_build_test.sh`, but up to two
tests of a package at a time. All `spiderx_controller` tests that start ROS hold one lock, so they run
one at a time. The suites that colcon does not collect ran in a second lane, followed by the checks.
The lock and the 240 s limit are set in the generated build files, not in the repository. No test was
skipped or retried.
