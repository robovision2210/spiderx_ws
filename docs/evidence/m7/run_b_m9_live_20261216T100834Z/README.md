# Run B: M8 AMCL and M9 Nav2, live, 2026-12-16 (Cloud simulation, dispatch enabled on a local branch)

**Result: complete, driver exit 0; Nav2 reported both goals SUCCEEDED. This holds for the
simulation scope only.**
- **What ran.** AMCL localized SpiderX on run A's SLAM map. Nav2 (Regulated Pure Pursuit, through
  the M7 command adapter) drove the M5.5 locomotion node in Gazebo Fortress to two goal positions:
  - goal 1, 0.25 m straight ahead;
  - goal 2, 0.25 m to the left of goal 1.
- **The reference** is Gazebo's ground truth.
- **By ground truth,** the robot's `base_footprint` was **7.6 cm** from goal 1 and **9.1 cm** from
  goal 2 when Nav2 reported success, against a goal tolerance of 8 cm. Goal 2 is therefore
  reached only by Nav2's own estimate (see *Results*).
- **Not claimed.** This is not hardware and not human operation.

The run's first attempt stopped at the driver's argument parsing before anything moved
([`../run_b_m9_attempt1_20261216T100637Z/`](../run_b_m9_attempt1_20261216T100637Z/README.md)).
This folder is the second attempt.

## Revision, enabling and build (`enabled/`, `restore/`)
- **Disabled base.** `01eeb732fc6de7f2d5bc278a63dc88a40ce6a46c`, the pushed head of
  `spiderx/m7-turning-odometry` at the time.
- **Enabling commit.** `41bc870af95dc9370908ec947895b5b865b58c58` on
  `local/m55-m7-20261216T100821Z`, in the same local clone as run A. It holds the same two-line
  change: the M5.5 gate and its test pin, each `False` to `True`
  (`enabled/enabling_commit.patch`; src diff SHA-256 `757f07d2…`, identical to run A's). The
  branch was **never pushed**.
- **Build.** An incremental `--symlink-install` build (`PYTHONPATH=/opt/mm/st59site colcon build
  --symlink-install`; 8 packages, 2.2 s; `enabled/enabling_build.log.gz`). This is not a clean
  build.
- **Gates during the run** (`enabled/enabling_gates.txt`): M5.5 `True`, M6.1 `False`,
  M6.0-D `False`, imported from the clone's installation.
- **Libraries.** The node's walking library `library.json` is `917fc4d7…5d8e`, the frozen walking
  library, as in run A. Its turning library `turn_library.json` is `e407bee1…96b4`
  (`run/logs/node_evidence.tar.gz`).
- **Restoration.** `scripts/m61_restore_and_verify_disabled.sh` ran after the run: a full restore
  with the same incremental build command, keeping the enabling branch. It gave
  **DISABLED AND VERIFIED** (`restore/restore_verify_20261216T102119Z.txt`).

## Command
The command ran from the clone, in an `env -i` shell with ROS 2, the Gazebo overlay and the clone's
installation sourced. RUN_A is run A's folder:

```
scripts/m7/run_sim.sh --run RUN --launch fortress_m9_navigation.launch.py \
    --launch-arg map:=RUN_A/driver/map.yaml --launch-arg evidence_dir:=RUN/node -- \
    --mode nav --goal=0.051,0.198,1.5708 --goal=-0.199,0.198,3.1416 --wall-cap-s 5400
```

**Map frame.** Goals are given in the map frame. It is run A's start pose of `dummy_link`, the
world origin, with x to the robot's right and y to its front. The robot's `base_footprint`
started at (0.051, −0.052). The goals' headings are not enforced: the goal checker's yaw
tolerance is 6.3 rad.

**Navigation stack.**
- **AMCL** with `spiderx_localization` `config/amcl_sim.yaml`, starting at the footprint's start
  pose.
- **Nav2** with `spiderx_navigation` `config/nav2_sim.yaml`:
  - NavFn planner and Regulated Pure Pursuit;
  - 0.00234375 m/s forward and 0.012876 rad/s rotation (the gait's fastest levels);
  - rotate to heading above 0.35 rad;
  - goal tolerance 0.08 m;
  - replanning at 0.5 Hz, clearing of the costmaps, no spin or back-up.
- **The M7 command adapter** turns Nav2's `cmd_vel` into the gait's levels:
  - it walks when the command is mostly forward and turns in place when it is mostly rotation;
  - while walking, it drops the angular part, because the gait cannot steer while it walks.

## Timeline (`run/driver/events.jsonl`, `run/logs/run_sim.log`)
- **Start-up.** Launch at 10:08:34Z. At 135.8 s of wall time the driver saw the levels. The body
  had settled, Nav2 was active, and the arm request was accepted at boundary 0 (posture error
  0.0000 rad).
- **Goal 1** was sent at simulation time 16.5 s. The robot walked 2.6 cycles straight ahead, and
  Nav2 reported **SUCCEEDED** at 83.5 s (173 s of wall time).
- **Goal 2** was sent at once.
  - **The walking cycle in progress was finished first.** The gait changes between walking and
    turning only at boundary 0, so the robot stopped, resumed and completed its walking cycle up
    to 94.9 s. That moved `base_footprint` 9.6 mm, mostly body shift.
  - **The turn.** The robot turned left in place for 4 cycles (94.9–190.0 s) and walked 2.6
    cycles. Nav2 reported **SUCCEEDED** at 256.8 s (426 s of wall time).
- **Shutdown.**
  - The node stopped READY and was disarmed at 257.7 s, and the driver finished with exit 0 at
    748 s of wall time.
  - SIGINT went to the launch group, which was gone in 2 s. All 19 processes, the simulator
    included, "finished cleanly" (`run/logs/launch.log.gz`), and no process was left over.
  - Gazebo ran at a real-time factor of about 0.40, with the GUI being recorded.
- **Counters.**
  - 6165 commands accepted, **no rejection, no fault**.
  - After the arm, the tilt stayed ≤ 0.0069 rad and the body height within 0.05445–0.05517 m.
  - The adapter published 6171 commands: 3332 walking, 2660 turning and 179 stop.
  - Of the stops, 147 came after goal 2's result, when Nav2 stopped publishing and the adapter's
    1 s timeout took over (137 of them were counted as stale).

## Results (`score/score.json`, `scripts/m7/score_m7.py --map-alignment` run A's `score.json`)

**Goals.** Positions are those of `base_footprint` at Nav2's result. The map's alignment to the
world comes from run A (identity within 0.0004 rad).

| Goal (map frame) | Nav2 result | Recorded `map → base_footprint` (AMCL) | Ground truth | Distance to the goal: AMCL / ground truth |
|---|---|---|---|---|
| 1: (0.051, 0.198), 0.25 m ahead | SUCCEEDED (status 4) | (0.042, 0.120) | (0.043, 0.122) | 7.9 cm / **7.6 cm** |
| 2: (−0.199, 0.198), 0.25 m left of goal 1 | SUCCEEDED (status 4) | (−0.118, 0.206) | (−0.109, 0.186) | 8.2 cm / **9.1 cm** |

- **The goal check.** Nav2 checks a goal against its own pose estimate, so the recorded transform
  can lie slightly past the 8 cm tolerance when the result arrives. The body sways within a phase,
  and the recorded sample is the nearest one, within 0.5 s.
- **Why goal 2 ended 9.1 cm away.** Two effects:
  - **The heading was quantized.** Four 0.3 rad turning cycles turned +1.1907 rad. That left the
    robot 0.11 rad off the bearing to goal 2, below RPP's 0.35 rad threshold for rotating first.
    The gait cannot steer while it walks, so the adapter dropped the small angular commands. The
    robot walked the last 0.17 m in a straight line at that heading.
  - **AMCL's error** was 2.2 cm at that moment.

**Localization against ground truth, aligned at the arm time** (`drift`). Over the run the
robot's net displacement was 0.290 m and it turned 1.221 rad. The path length of 1.196 m
includes the body-shift sway of every phase.

| Estimate | Final position error | Max position error | Final yaw error | Max yaw error |
|---|---|---|---|---|
| leg odometry (joint angles only) | 2.1 mm | 2.6 mm | +0.0117 rad | 0.0120 rad |
| EKF (leg odometry + IMU yaw rate) | 0.7 mm | 2.5 mm | −0.0016 rad | 0.0045 rad |
| AMCL (`map → base_footprint`, on run A's map) | 22.5 mm | 30.8 mm | −0.0077 rad | 0.0082 rad |

AMCL stayed within 4.5 mm while the robot walked to goal 1. Its error grew to 31 mm during the
in-place turn and was 22 mm at the end (median 4.8 mm, 95th percentile 29 mm over 1426 samples).
The cause was not investigated. AMCL published 72 pose estimates; it updates only after the
robot has moved or turned enough.

**Per cycle** (ground truth at the status counters' cycle boundaries; 9 completed cycles):

| Cycle | n | Ground truth | Leg odometry | EKF |
|---|---|---|---|---|
| walk, 60 mm stride | 5 | +59.9 mm, yaw −0.0011 to −0.0014 rad | +59.8 mm | +59.7 mm |
| turn left, 0.3 rad | 4 | +0.2976 to +0.2977 rad | +0.2990 rad | +0.2970 to +0.2981 rad |

The four turning cycles moved `base_footprint` 1.0 mm in total: the turns pivot about the foot
centroid, as in run A. Run A's per-cycle numbers are reproduced to 0.1 mm and 0.0001 rad.

**Map** (`score/map.png`): run A's map with this run's ground-truth path (orange), the estimate
and the goals.

## Media (`media/`)
- **Screenshots.** `media/gazebo_gui_start.png` and `media/gazebo_gui_end_of_run.png` are
  screenshots of the Gazebo GUI on the virtual display. They were taken just before recording
  started and at the disarm.
- **Video.** The recording of the same window is published as a timelapse in
  [`media/m9_nav2/`](../../../../media/m9_nav2/). It was recorded with ffmpeg `x11grab` at 2
  frames/s and sped up 15 times. The only edits are a crop, captions and a 3 s hold of the last
  frame.
- **Mouse pointer.** The small arrow over the robot is the X server's idle mouse pointer, which
  the recorder captured.
- **The recording log** is `media/record.log`.

## Environment
- **Machine.** Cloud VM, 4 cores, no GPU.
- **Software.**
  - RoboStack ROS 2 Humble under `/opt/mm`, Python 3.11;
  - Gazebo Fortress (`libignition-gazebo6` 6.16.0);
  - `ros-humble-robot-localization` 3.5.3, `ros-humble-slam-toolbox` 2.6.10 and
    `ros-humble-navigation2` 1.1.18 (`scripts/env/cloud_env_setup.sh`).
- **Display and network.** Virtual display Xvfb `:77`, `ROS_LOCALHOST_ONLY=1`.
- **Launch log** (`run/logs/launch.log.gz`):
  - **One ROS error:** `gz_ros2_control` waited once for `robot_state_publisher` at start-up,
    then loaded the controllers.
  - **ROS warnings:** 135 "Behavior Tree tick rate 100.00 was exceeded", from CPU load on this
    VM. Also the two known warnings of run A, and Nav2's notice that it uses the only loaded goal
    checker.
  - **GUI messages:** the Gazebo GUI's QML messages (3 errors, 120 warnings) are the same as run
    A's.

## Limitations
- **Simulation only.** The idealized position servo of S2 (gain 1.0), flat ground and Gazebo
  contacts. The simulated IMU has no bias.
- **One run.** Two goals 0.25 m apart in a 6 m room, with no dynamic obstacles. Goal 2 is
  outside the 8 cm tolerance by ground truth.
- **The gait cannot steer while walking.** Headings are reached only by whole 0.3 rad turning
  cycles in place.
- **The ground truth** is Gazebo's. It is never an input to AMCL, the EKF or Nav2.
- **Who operated.** A script drove the run (`scripts/m7/m7_run.py`); no person operated it.

## Files
- **`run/`** is the output of `scripts/m7/collect_evidence.sh`: the streams are gzipped with
  `gzip -n`, and the folder has its own `SHA256SUMS`.
- **`SHA256SUMS`** here covers every file of this folder except itself.
