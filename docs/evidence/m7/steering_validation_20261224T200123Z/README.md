# Steering branch: fresh disabled build and full suite (Cloud, 2026-12-24)

**What was validated.** Branch `spiderx/m55-steering` at `7c9f998013be16d2c052881f31064ae125c34126`, on
top of `main` at `fb07d7b`, in a clean detached worktree. All three dispatch gates were `False`, so this
was a **disabled** build. Nothing was enabled, launched in a simulator or moved.

**Result: PASS.**

| Suite | Result |
|---|---|
| `colcon test` (fresh bases) | **2199 tests, 0 errors, 0 failures, 0 skipped**: 2140 xunit testcases + 59 CTest entries. Collection check **PASS** |
| `src/spiderx_scripts/test` (pytest) | 2 passed |
| `scripts/s2` (unittest) | 48 tests OK. The 3 skips are the known ones, which need an `S2_BAG` |
| `scripts/s3` (unittest) | 86 tests OK |
| `scripts/s4` (unittest) | 378 tests OK |
| `scripts/m7` (pytest) | 15 passed |

**Checks of the fresh installation** (`checks/phase0_checks.txt`):
- The three dispatch gates, imported from the fresh installation, are all `False`.
- `m6_gait_replay.py --live` and `m6_live_playback --live` both refused with exit 3.
- The walking library is unchanged: 54 goals, fingerprints SHA-256 `62f8a100…`, and `library.json`
  `917fc4d7…5d8e`, the values recorded in S2.

## The first run failed
The same suite on `22b70c2` had one failing test (`failed_first_run_20261224T194808Z/`; colcon counts it
twice): `test_servo_bench.py::test_after_a_fault_the_old_motion_does_not_resume`, in the servo bridge
package, which the steering work does not touch.
- **Cause: a race in the test.** The servo system logged the fault correctly. The line passes through
  `ros2 launch` before it reaches the log file, and the test read the file once, just before it arrived.
- **Fix** (`7c9f998`). The test waits for the line. With the log delayed by 0.5 s on purpose, the old
  test fails with the same error and the new one passes.
- The complete suite then ran again from new bases; that run is the result above.

## Method
`split_build_test.sh` and `phase0_checks.sh`, unchanged from
[`docs/evidence/m10/servo_bridge_20261223T101917Z/tools/`](../../m10/servo_bridge_20261223T101917Z/tools/):
fresh `env -i` shells and new colcon bases. The output is `split_build_test.out`, the files are in
`fresh/`. The container and toolchain are those of runs C and D.

**After this commit.** The commit that adds this folder changes documentation only. No test reads the
changed documents.

**Not shown here.** No live run, no hardware, no human operation.

`SHA256SUMS` covers every file in this directory except itself.
