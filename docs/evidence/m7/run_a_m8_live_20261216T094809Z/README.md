# Run A: M7 odometry and M8 SLAM, live, 2026-12-16 (Cloud simulation, dispatch enabled on a local branch)

**Result: complete, driver exit 0, for the simulation scope only.** SpiderX walked and turned in
Gazebo Fortress under the M5.5 locomotion node, the leg odometry and the EKF tracked it, and
slam_toolbox built and saved a map of `spiderx_fortress.sdf`. The reference is Gazebo's ground
truth. This is not hardware, not human operation and not autonomous navigation (run B is the Nav2
run).

## Revision, enabling and build (`enabled/`, `restore/`)
- **Disabled base.** `a2ef5d8fbd414bad81599747779479f623985235` on `spiderx/m7-turning-odometry`.
  Every input of this run is unchanged at the branch head `01eeb73`: the launches, `ekf.yaml`,
  `slam_toolbox_sim.yaml`, `m55_locomotion.yaml` (`ab0dccd4…`), `m55_turning.yaml`
  (`13c6d05f…`), the gait, the leg odometry, the driver and the session script have the same
  SHA-256 at both commits. The commits in between change the Nav2 settings, the scorer, the
  evidence collector, the xacro's line endings (the expanded descriptions are identical) and the
  Cloud setup script.
- **Enabling commit.** `0f13b21997245522e2272c6747f8b68e4d067c14` on
  `local/m55-m7-20261214T090627Z`, a local clone. It changes only the M5.5 gate and its test pin
  (`False` to `True`, one line each; `enabled/enabling_commit.patch`, src diff SHA-256
  `757f07d2…`). The branch was **never pushed**.
- **Build.** Incremental `--symlink-install` build of the clone (`PYTHONPATH=/opt/mm/st59site
  colcon build --symlink-install`; 8 packages, 22.7 s; `enabled/enabling_build.log.gz`).
  This is not a clean build.
- **Gates during the run** (`enabled/enabling_gates.txt`): M5.5 `True`, M6.1 `False`,
  M6.0-D `False`, imported from the clone's installation. The node's `library.json` is
  `917fc4d7…5d8e`, the frozen walking library.
- **Restoration.** After the run, `scripts/m61_restore_and_verify_disabled.sh` (full restore with
  the same incremental build command; the enabling branch kept, not deleted) gave
  **DISABLED AND VERIFIED** (`restore/restore_verify_20261216T100426Z.txt`).

## Command
From the clone, with ROS 2, the Gazebo overlay and the clone's installation sourced in an
`env -i` shell:

```
scripts/m7/run_sim.sh --run RUN --launch fortress_m8_slam.launch.py \
    --launch-arg evidence_dir:=RUN/node -- --mode drive --save-map --wall-cap-s 5400
```

The default plan, at the fastest levels: walk 3 cycles, turn left 3, walk 3, turn right 3,
walk 2 (60 mm per walking cycle; 0.3 rad per turning cycle, designed).

## Timeline (`run/driver/events.jsonl`, `run/logs/run_sim.log`)
- Launch 09:48:09Z. The driver saw the levels at 111.9 s of wall time, the body settled
  (height range 2.5 mm), and the arm request was accepted at boundary 0 (posture error 0.0000 rad).
- All five segments ran. The robot stopped READY at boundary 0 and was disarmed. The map was
  saved (`map_saver_cli --free 0.196`) and the driver finished with exit 0 at 891 s.
- Shutdown: SIGINT to the launch group, which was gone in 2 s; every process, the simulator
  included, "finished cleanly" (`run/logs/launch.log.gz`). Gazebo ran at a real-time factor of
  about 0.48 while walking.
- Counters: 7419 commands accepted, **no rejection, no fault**. After the arm the tilt stayed
  ≤ 0.0070 rad and the body height within 0.05444–0.05517 m.

## Results (`score/score.json`, `scripts/m7/score_m7.py` at `01eeb73`)
**Per cycle (ground truth at the status counters' cycle boundaries):**

| Cycle | n | Ground truth | Leg odometry | EKF |
|---|---|---|---|---|
| walk, 60 mm stride | 8 | +59.9 mm, yaw −0.0008 to −0.0014 rad | +59.8 mm, yaw 0.0000 | +59.7 to +59.8 mm |
| turn left, 0.3 rad | 3 | +0.2977 rad each | +0.2990 rad | +0.2974 to +0.2976 rad |
| turn right, 0.3 rad | 3 | −0.2974 to −0.2975 rad | −0.2990 rad | −0.2969 to −0.2983 rad |

Each turn pivots about the centroid of the neutral foot tips: `dummy_link` moved on a 21.5 mm
chord per cycle, as the geometry predicts. Lateral motion per walking cycle was ≤ 0.1 mm.

**Drift against ground truth, aligned at the arm time** (`drift`): the body's net displacement
was 0.436 m and it turned 1.83 rad in total. `path_length_m` (1.727 m) includes the body-shift
sway of every phase, so the per-path-length numbers understate the error per metre travelled.

| Estimate | Final position error | Max position error | Final yaw error | Max yaw error |
|---|---|---|---|---|
| leg odometry (joint angles only) | 2.5 mm | 3.1 mm | +0.0086 rad | 0.0119 rad |
| EKF (leg odometry + IMU yaw rate) | 2.4 mm | 3.7 mm | −0.0007 rad | 0.0039 rad |
| SLAM (`map → base_footprint`) | 8.6 mm | 15.0 mm | −0.0042 rad | 0.0067 rad |

The leg odometry over-counts each turn by about 0.4 % and does not see the small yaw of each
walking cycle. The IMU's yaw rate removes most of that in the EKF.

**Map** (`run/driver/map.yaml`, `map.pgm`; `score/map.png`): 0.05 m cells, trinary, saved with
`free 0.196`, so map_server reloads unknown cells as unknown. 529 occupied, 12 200 free and
3 525 unknown cells. Distance from each occupied cell's centre to the nearest wall or obstacle
surface of `spiderx_fortress.sdf`: median 0.026 m, 95th percentile 0.036 m, maximum 0.31 m;
96.4 % within one cell and 99.4 % within two. The map frame is the start pose of `dummy_link`,
which is the world origin here (the alignment at the arm time is the identity within 0.0004 rad).

`media/gazebo_gui_end_of_run.png` is a screenshot of the Gazebo GUI on the virtual display,
taken during the post-run hold.

## Environment
Cloud VM, 4 cores. RoboStack ROS 2 Humble under `/opt/mm`, Python 3.11, Gazebo Fortress
(`libignition-gazebo6` 6.16.0), `ros-humble-robot-localization` 3.5.3,
`ros-humble-slam-toolbox` 2.6.10, `ros-humble-navigation2` 1.1.18
(`scripts/env/cloud_env_setup.sh`). Virtual display Xvfb `:77`, `ROS_LOCALHOST_ONLY=1`.

## Limitations
- Simulation only, with the idealized position servo of S2 (gain 1.0,
  `docs/S2_SIM_ACTUATOR_MODEL_DESIGN.md`), flat ground and Gazebo contacts.
- One run. The turning gait's status stays *provisional* (`m55_turning.yaml`).
- The simulated IMU has white noise and **no bias**; a real IMU's bias and drift are not
  represented.
- The ground truth is Gazebo's; it is never an input to the odometry, the EKF or SLAM.
- The run was driven by a script (`scripts/m7/m7_run.py`), not by a person.

## Files
`run/` is the output of `scripts/m7/collect_evidence.sh` (streams gzipped with `gzip -n`; its own
`SHA256SUMS`). `SHA256SUMS` here covers every file of this folder except itself.
