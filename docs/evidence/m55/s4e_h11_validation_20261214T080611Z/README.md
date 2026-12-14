# S4e H11 change: fresh disabled build and full suite (Cloud, 2026-12-14)

**What was validated.** Branch `spiderx/s4e-h11-run-install-gates` at
`37cd6ecd2720b494093b74660700d86bc257f36b`. That is `main` at `5756d20` plus one commit, which
makes the S4e harness record the run installation's gates after a successful restore (H11). The
worktree was clean (0 status entries). All three dispatch gates were `False`: this was a
**disabled** build. Nothing was enabled, launched or moved.

**Result: PASS.**

| Suite | Result |
|---|---|
| `colcon test` (fresh bases) | 2005 tests, 0 errors, 0 failures, 0 skipped: 1955 xunit testcases + 50 CTest entries. Collection check **PASS** (every registered target fresh and passed) |
| `src/spiderx_scripts/test` (pytest) | 2 passed |
| `scripts/s2` (unittest) | 48 tests OK (3 skipped, as in every earlier run: they need an `S2_BAG`) |
| `scripts/s3` (unittest) | 86 tests OK |
| `scripts/s4` (unittest) | 378 tests OK. That is the 367 of the S4e offline validation (2026-11-19) plus the 11 tests this change adds |

**Method.** The script is `tools/fresh_build_test.sh`, adapted from
`../s4e_offline_20261119T063214Z/validation/tools/fresh_build_test.sh`. Only paths changed:
- the workspace is the primary checkout;
- the refusal pattern names the in-tree `build/` and `install/`;
- the collection checker is the committed copy in the S4e offline evidence.

Every step ran in a fresh shell (`env -i`):
- sources: the toolchain, then the r2 overlay `local_setup.bash`, then (tests only) the fresh
  installation;
- the colcon bases `/root/spiderx_baseline_20261214T080611Z/{build,install,log}` were new;
- `PYTHONPATH=/opt/mm/st59site` was set for the build only;
- tests ran with `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`;
- `env_build.txt` and `env_test.txt` record the environments: no in-tree or older SpiderX
  installation is in them.

**Toolchain (a new Cloud container; recorded, not identical to the S4e record).**
- RoboStack Humble under `/opt/mm`, installed by `scripts/env/cloud_env_setup.sh` (`main`, sha256
  `57cc33f8…`).
- The pinned packages have the recorded versions (`toolchain/micromamba_list.txt`): Python
  3.11.17, `libignition-gazebo6` 6.16.0, `ros-humble-gz-ros2-control` 0.7.15, `rclpy` 3.3.16,
  `controller-manager` 2.51.0, `joint-trajectory-controller` 2.48.0.
- The r2 overlay was **rebuilt** from the same sources: upstream `bfc5845` and the two committed
  patches (`14238400…`, `520e73cc…`); `toolchain/OVERLAY_PROVENANCE.txt` records it.
- The compiler build differs: conda-forge gcc 15.3.0 build `-8`, against `-7` in the S4e record.
- The two plugin libraries therefore have different hashes from the S4e
  `toolchain_checks.txt` record:

  | Library | This rebuild | S4e record |
  |---|---|---|
  | `libgz_ros2_control-system.so` | `0d5a8736…` | `3a8f2044…` |
  | `libgz_hardware_plugins.so` | `bd32aac8…` | `06777e14…` |

  The cause of the difference was not investigated beyond the compiler-build difference. No live
  run used this overlay for this validation (no simulation ran).

**Not shown here.** No live or home-PC run. No human operation. S4e itself still needs a person
at the keyboard (`docs/S4E_OPERATOR_PACKAGE.md`).

`SHA256SUMS.txt` covers every file in this directory except this README.
