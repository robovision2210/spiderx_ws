# M7–M9 branch after merging main: fresh disabled build and full suite (Cloud, 2026-12-16)

**What was validated.** Branch `spiderx/m7-turning-odometry` at
`d94dd34230c5f1916cc32adcd7230088eee21ddc`:
- the M7–M9 work (`eb78338` … `0311a60`);
- merged with `main` at `fb096e3` (PR #29), in merge commit `d94dd34`.

The worktree was clean (0 status entries). All three dispatch gates were `False`, so this was a
**disabled** build. Nothing was enabled, launched or moved during this validation.

**Result: PASS.**

| Suite | Result |
|---|---|
| `colcon test` (fresh bases) | **2085 tests, 0 errors, 0 failures, 0 skipped**: 2031 xunit testcases + 54 CTest entries. Collection check **PASS** (every registered target fresh and passed) |
| `src/spiderx_scripts/test` (pytest) | 2 passed |
| `scripts/s2` (unittest) | 48 tests OK. The 3 skips are the known ones, which need an `S2_BAG` |
| `scripts/s3` (unittest) | 86 tests OK |
| `scripts/s4` (unittest) | 378 tests OK (`scripts/s4` is unchanged from `fb096e3`) |
| `scripts/m7` (pytest; not in the script) | 6 passed (`checks/m7_scorer_tests.txt`) |

**Compared with `main`.** `main`'s last record is for the H11 change: `37cd6ec`, merged in PR #29
as `fb096e3`, in `docs/evidence/m55/s4e_h11_validation_20261214T080611Z/`. It had 2005 colcon
tests (1955 + 50). The 80 more here (76 xunit testcases + 4 CTest entries) come from this
branch: 4 new test files and additions to 2 existing ones in `src/spiderx_controller/test/`. The
direct suites have the same counts as that record.

**Checks of the fresh installation** (`checks/phase0_checks.txt`, by `tools/phase0_checks.sh`,
after the suite):
- `ros2 pkg prefix spiderx_controller` is the fresh installation.
- **Gates.** The three dispatch gates, imported from the fresh installation, are all `False`:
  - `m55_contract.M55_LOCOMOTION_DISPATCH_ENABLED`;
  - `m61_live_contract.M61_LIVE_DISPATCH_ENABLED`;
  - `m6_live_contract.LIVE_DISPATCH_ENABLED`.

  It is a symlink installation, so the modules resolve to this branch's sources.
- **`--live` refusals.** `ros2 run spiderx_controller m6_gait_replay.py --live` and
  `ros2 run spiderx_controller m6_live_playback --live` both refused with exit 3 ("…
  HARD-DISABLED in this build … Nothing was sent.").
- **Phase library.** The phase library
  (`docs/evidence/m55/s2_fixed_base_20261029T100210Z/tools/library_fingerprint.py`) has 54
  goals. Its fingerprints SHA-256 is
  `62f8a10075e90571bfc42afb4635eddd235d8681f589f027734fa5ca2c03e732`, the value recorded in S2,
  and the gate module was not imported.
- **`library.json`.** As the node writes it, its SHA-256 is
  `917fc4d796efe2344d0edcf038a1f7186d053622df250d9b389690a87d485d8e`, also the value recorded in
  S2.

**Method.**
- **The script.** It is `main`'s
  `docs/evidence/m55/s4e_h11_validation_20261214T080611Z/tools/fresh_build_test.sh`, unchanged,
  with this branch's worktree as the workspace argument. Its output is `fresh_build_test.out`, and
  its files are in `fresh/`.
- **Fresh shells.** Every step ran in a fresh shell (`env -i`).
  - Sources: the toolchain, then the r2 overlay `local_setup.bash`, then (tests only) the fresh
    installation.
  - The colcon bases `/root/spiderx_m7_fresh_20261216T103111Z/{build,install,log}` were new.
  - `PYTHONPATH=/opt/mm/st59site` was set for the build only, and tests ran with
    `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`.
  - `fresh/env_build.txt` and `fresh/env_test.txt` record the environments. No in-tree or older
    SpiderX installation is in them.
- **Build output.** The build's stderr is the same CMake deprecation notice in the same 7
  packages as `main`'s record. The test step's stderr is the same `spiderx_scripts` "Ran 0
  tests" notice.

**Toolchain** (`toolchain/micromamba_list.txt`; the container of the live runs):
- RoboStack Humble under `/opt/mm`;
- Python 3.11.17, `libignition-gazebo6` 6.16.0, `ros-humble-gz-ros2-control` 0.7.15 and `rclpy`
  3.3.16;
- `ros-humble-robot-localization` 3.5.3, `ros-humble-slam-toolbox` 2.6.10 and
  `ros-humble-navigation2` 1.1.18 (`nav2-amcl` 1.1.18).

The r2 overlay's plugin libraries have the hashes recorded in `main`'s validation (`0d5a8736…`,
`bd32aac8…`).

**After this commit.** The commit that adds this folder changes documentation only: no file
under `src/` or `scripts/`. No test reads the changed documents.

**Not shown here.** No live run, no hardware, no human operation (S4e needs a person at a physical
keyboard on the owner's PC).

`SHA256SUMS` covers every file in this directory except itself.
