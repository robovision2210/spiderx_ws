# M7–M9 simulation runs: preserved evidence

Cloud Gazebo Fortress, `spiderx_fortress.sdf`. **Simulation only.** The live runs ran from local
enabling branches that were never pushed; after each one the clone was restored to the disabled
state and verified (`scripts/m61_restore_and_verify_disabled.sh`). The results are summarized in
[`docs/M7_M9_SIMULATION_RESULTS.md`](../../M7_M9_SIMULATION_RESULTS.md).

| Folder | What ran | Result |
|---|---|---|
| [`rehearsal_shadow_20261214T090347Z/`](rehearsal_shadow_20261214T090347Z/README.md) | M8 session, disabled build (shadow), short plan | complete, exit 0, nothing dispatched |
| [`run_a_m8_live_20261216T094809Z/`](run_a_m8_live_20261216T094809Z/README.md) | Run A: M7 odometry + M8 SLAM, 8 walking and 6 turning cycles | complete, exit 0; map saved; restored and verified |
| [`run_b_m9_attempt1_20261216T100637Z/`](run_b_m9_attempt1_20261216T100637Z/README.md) | Run B, attempt 1: M9 Nav2 | aborted at the driver's argument parsing, no motion; restored and verified |
| [`run_b_m9_live_20261216T100834Z/`](run_b_m9_live_20261216T100834Z/README.md) | Run B: M8 AMCL + M9 Nav2 on run A's map, two goals 0.25 m apart | complete, exit 0; Nav2 SUCCEEDED on both goals (ground truth 7.6 cm and 9.1 cm from them, tolerance 8 cm); restored and verified |
| [`merge_validation_20261216T103111Z/`](merge_validation_20261216T103111Z/README.md) | No simulation: fresh disabled build and full suite of the branch after merging `main` (`d94dd34`) | PASS: 2085 colcon tests (0 errors, 0 failures, 0 skipped); direct suites 2, 48 (the 3 known `S2_BAG` skips), 86 and 378 OK; gates `False`; both `--live` refused (exit 3); library fingerprints unchanged |
| [`run_c_steering_attempt1_20261224T182458Z/`](run_c_steering_attempt1_20261224T182458Z/README.md) | Run C, attempt 1: steering | arm refused (the run script asked too early), no motion; restored and verified |
| [`run_c_steering_attempt2_20261224T183312Z/`](run_c_steering_attempt2_20261224T183312Z/README.md) | Run C, attempt 2: steering | run script error after arming, no motion; restored and verified |
| [`run_c_steering_live_20261224T184327Z/`](run_c_steering_live_20261224T184327Z/README.md) | Run C: steering while walking, an S of 9 cycles on 4 curves | complete, exit 0; within 1.3 mm and 0.0098 rad of the plan; restored and verified |
| [`run_d_nav2_steering_live_20261224T190825Z/`](run_d_nav2_steering_live_20261224T190825Z/README.md) | Run D: Nav2 with steering on run A's map, three goals | complete, exit 0; Nav2 SUCCEEDED on all three (ground truth 7.9, 8.9 and 6.4 cm from them, tolerance 8 cm); restored and verified |
| [`steering_validation_20261224T200123Z/`](steering_validation_20261224T200123Z/README.md) | No simulation: fresh disabled build and full suite of the steering branch (`7c9f998`) | PASS: 2199 colcon tests (0 errors, 0 failures, 0 skipped); direct suites 2, 48 (the 3 known `S2_BAG` skips), 86, 378 and 15 OK; gates `False`; both `--live` refused (exit 3); walking library unchanged. A first run failed on a race in a servo bridge test, now fixed |

Each folder's `SHA256SUMS` covers its files. `run/` folders are the output of
`scripts/m7/collect_evidence.sh`; the gzipped streams are JSON Lines, one record per message,
and `scripts/m7/score_m7.py` reads them directly.
