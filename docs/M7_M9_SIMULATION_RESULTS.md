# M7–M9 in simulation: turning, odometry, SLAM, AMCL, Nav2 and steering

**SIMULATION ONLY.** Everything here ran in Cloud Gazebo Fortress (`spiderx_fortress.sdf`) on a
4-core VM without a GPU. It used the idealized position-servo model of S2 (gain 1.0,
[S2 actuator model](S2_SIM_ACTUATOR_MODEL_DESIGN.md)), and Gazebo's ground truth was the
reference. The M5.5 dispatch gate (`M55_LOCOMOTION_DISPATCH_ENABLED`) is `False` on every pushed
commit. The live runs below ran from local enabling branches that were never pushed, and the clone
was restored to the disabled state and verified after each run.

Nothing here is hardware evidence, human operation or a demonstration of unrestricted walking. The
gait walks at 2.3 mm/s at most and turns at 0.013 rad/s, so every run lasts minutes of simulated
time. Evidence: [`docs/evidence/m7/`](evidence/m7/README.md).

## 1. What is shown

| Milestone | Shown in simulation | Evidence |
|---|---|---|
| M5.5 turning | In-place turning at 0.3 rad per cycle: +0.2976 to +0.2977 rad (left) and −0.2974 to −0.2975 rad (right) per cycle in physics, pivoting about the foot centroid | runs A and B |
| M7 odometry | Leg odometry `/spiderx/leg_odometry`; the EKF fuses it with the simulated IMU and publishes `odom → dummy_link`; drift measured against ground truth; the REP-103 frame `base_footprint` | run A |
| M8 SLAM | slam_toolbox built a map of `spiderx_fortress.sdf` while the robot walked and turned | run A |
| M8 AMCL | AMCL localized on that map: within 4.5 mm while the robot walked to goal 1, up to 31 mm after its turn in place | run B |
| M9 Nav2 | Nav2 drove the robot to two goal positions on that map and reported both SUCCEEDED. By ground truth the robot was 7.6 cm and 9.1 cm from them, against an 8 cm tolerance | run B |
| M5.5 steering (2026-12-24) | Walking along curves of 0.6 m and 0.3 m radius, to both sides; an S of nine cycles within 1.3 mm and 0.0098 rad of the plan; Nav2 steering to three goals | runs C and D (§6) |

**Run B in brief.** Nav2 drove SpiderX to goal 1, 0.25 m straight ahead. It then turned the
robot 1.19 rad left in place and walked it to goal 2, 0.25 m to the left of goal 1. Nav2
reported both goals SUCCEEDED. By ground truth the robot ended 7.6 cm and 9.1 cm from them,
against an 8 cm tolerance, so goal 2 counts as reached only by Nav2's own estimate. A timelapse
of the run is in [`media/m9_nav2/`](../media/m9_nav2/README.md).

## 2. What was added (branch `spiderx/m7-turning-odometry`)
This section describes runs A and B. §6 describes steering, which came later.

Every addition is opt-in. The default launches, the expanded default descriptions (byte-identical;
provenance `915125…`), the frozen walking library (54 goals, `library.json` `917fc4d7…`) and the
keyboard teleop are unchanged.

- **Turning gait** (`m55_crawl.py`, `m55_locomotion.py`, `m55_command.py`,
  `config/m55_turning.yaml`; node flag `--turning`, launch `turning:=true`).
  - In-place counter-clockwise turning about the centroid of the neutral foot tips, with the
    crawl's phase sequence, sway rule and validation (IK, joint speed, static margin, spline).
    Clockwise turning is the same template reversed.
  - Three levels: 0.1, 0.2 and 0.3 rad per cycle (0.0050, 0.0093 and 0.0129 rad/s). At 0.3 rad
    the cycle is 21.5 s plus nine 0.2 s lead-ins, the minimum static margin is 19.8 mm and the
    peak joint speed is 0.224 rad/s, all offline.
  - `/cmd_vel` `angular.z` alone selects a turning level. `linear.x` together with `angular.z` is
    rejected. The gait family changes only at the neutral stance (boundary 0), so a turn
    requested mid-cycle starts after the current cycle ends.
  - The keyboard teleop still rejects its turning keys.
- **Navigation frames and IMU** (`spiderx.urdf.xacro`, `spiderx_fortress.gazebo.xacro`,
  `navigation:=true`).
  - `base_footprint`, a REP-103 frame (x forward, y left), sits at the foot-tip centroid, the
    turning pivot. `base_link` stays as it is (+x right, +y front).
  - `imu_link` and a simulated 100 Hz IMU (white noise, no bias) bridged to `/imu/data`.
- **Leg odometry** (`m7_leg_odometry.py`, node `m7_leg_odometry_node`). It computes the foot tips
  from the measured joint angles by forward kinematics, treats the feet within 0.5 mm of the
  lowest as stance, and fits a planar rigid motion to the stance feet between samples. It
  publishes `/spiderx/leg_odometry` and no TF.
- **EKF** (`spiderx_localization/config/ekf.yaml`, robot_localization). It fuses the leg
  odometry's vx, vy and yaw rate with the IMU's yaw rate in 2D mode and publishes
  `odom → dummy_link`. Ground truth is never an input.
- **SLAM** (`spiderx_mapping/config/slam_toolbox_sim.yaml`,
  `spiderx_bringup/launch/fortress_m8_slam.launch.py`). slam_toolbox in synchronous mapping
  mode, 0.05 m cells, publishing `map → odom`.
- **AMCL and Nav2** (`spiderx_localization/config/amcl_sim.yaml`,
  `spiderx_navigation/config/nav2_sim.yaml`,
  `spiderx_navigation/behavior_tree/spiderx_sim_navigate.xml`,
  `spiderx_bringup/launch/fortress_m9_navigation.launch.py`).
  - map_server and AMCL, with the initial pose at the spawn pose.
  - NavFn planning and Regulated Pure Pursuit control at the gait's speeds. The behaviour tree
    replans at 0.5 Hz, clears the costmaps on failure and has no spin or back-up recovery.
  - The goal checker uses an xy tolerance of 0.08 m and **does not check heading** (yaw
    tolerance 6.3 rad), because the robot turns in 0.3 rad steps of about 23 s each.
- **Command adapter** (`m7_cmd_adapter.py`, node `m7_nav_cmd_adapter`). Nav2 commands
  forward speed and turning together; the node accepts one or the other. The adapter turns in
  place when Nav2 asks for a yaw rate above a threshold together with almost no forward speed
  or a curvature |ω/v| above 20 m⁻¹. Otherwise it walks and drops the yaw rate. It clamps to
  the node's levels and republishes at 10 Hz, so the 0.5 s lease stays fresh.
- **Run tooling** (`scripts/m7/`).
  - `run_sim.sh`: virtual display, one launch, the driver, owned shutdown.
  - `m7_run.py`: settle, arm, a walking and turning plan or Nav2 goals, live stops, recording.
  - `score_m7.py`: drift and per-cycle values against ground truth, the map against the world's
    geometry, and a map image.
  - `collect_evidence.sh`: the evidence folder.
- **Launches** (`spiderx_bringup`): `fortress_m7_odometry.launch.py` (walking bench + turning +
  IMU + leg odometry + EKF), `fortress_m8_slam.launch.py` (+ slam_toolbox),
  `fortress_m9_navigation.launch.py map:=<yaml>` (+ map_server, AMCL, Nav2, adapter).

## 3. How to run
Each launch starts the locomotion node in shadow mode unless the build's gate is enabled, which
needs a local enabling change and the owner's approval, as for S2–S4. Shadow sessions are safe to
run at any time.

```
# M8 mapping session (disabled build: shadow; nothing moves)
scripts/m7/run_sim.sh --run RUN --launch fortress_m8_slam.launch.py \
    --launch-arg evidence_dir:=RUN/node -- --mode drive --save-map
# M9 Nav2 session on a saved map; pass goals as --goal=X,Y[,YAW] (map frame)
scripts/m7/run_sim.sh --run RUN --launch fortress_m9_navigation.launch.py \
    --launch-arg map:=MAP.yaml --launch-arg evidence_dir:=RUN/node -- \
    --mode nav --goal=0.051,0.198,1.5708 --goal=-0.199,0.198,3.1416
python3 scripts/m7/score_m7.py RUN/driver --png map.png --out score.json
scripts/m7/collect_evidence.sh RUN EVIDENCE_DIR
```

Write goals as `--goal=…`: argparse would read `--goal -0.199,…` as an option. The map frame
of a run-A-style map is the robot's start pose, which here is the world origin with x to the
robot's right and y to its front. The run driver's live stops are FAULTED, a tilt or height
limit seen twice, 1 m of travel, a command rejection (drive mode), status older than 5 s and the
wall-time cap.

## 4. Run A: odometry and mapping (2026-12-16)
[Evidence](evidence/m7/run_a_m8_live_20261216T094809Z/README.md).
- **What ran.** The plan walk ×3, turn left ×3, walk ×3, turn right ×3, walk ×2, all at the
  fastest levels.
- **Outcome.** Complete: exit 0, no rejection, no fault. Tilt stayed ≤ 0.0070 rad and the body
  height within 0.7 mm. Every process exited cleanly.
- **Gait in physics.** Every walking cycle moved +59.9 mm, with yaw −0.0008 to −0.0014 rad.
  Every turning cycle turned +0.2977 rad (left) or −0.2974 to −0.2975 rad (right) about the foot
  centroid.
- **Drift against ground truth** over 0.436 m net and 1.83 rad turned:

  | Estimate | Final position error | Final yaw error |
  |---|---|---|
  | leg odometry alone | 2.5 mm | 0.0086 rad |
  | EKF with the IMU | 2.4 mm | 0.0007 rad |
  | SLAM | 8.6 mm (15 mm max) | 0.0042 rad |

- **Map.** It shows the room's walls, the cylinder and both boxes. 96 % of the occupied cells
  lie within one cell (5 cm) of a real surface, median 2.6 cm.

## 5. Run B: AMCL and Nav2 (2026-12-16)
[Evidence](evidence/m7/run_b_m9_live_20261216T100834Z/README.md);
[timelapse video](../media/m9_nav2/README.md).
- **What ran.** AMCL (`amcl_sim.yaml`) on run A's map and Nav2 (`nav2_sim.yaml`: NavFn and
  Regulated Pure Pursuit) through the M7 command adapter.
  - **Goals** in the map frame: goal 1 at (0.051, 0.198), 0.25 m straight ahead of the start;
    goal 2 at (−0.199, 0.198), 0.25 m to the left of goal 1.
  - **The first attempt** stopped at the driver's argument parsing (`--goal -0.199,…`) before
    anything moved, and was restored and verified
    ([attempt 1](evidence/m7/run_b_m9_attempt1_20261216T100637Z/README.md)).
- **Outcome.** Complete: exit 0, no rejection, no fault. Tilt stayed ≤ 0.0069 rad and the body
  height within 0.7 mm. Every process exited cleanly. Gazebo ran at a real-time factor of
  about 0.40 while its GUI was recorded.
- **Goals.** Distances of `base_footprint` from each goal when Nav2 reported the result:

  | Goal | Nav2 | Distance by AMCL | Distance by ground truth |
  |---|---|---|---|
  | 1, 0.25 m ahead | SUCCEEDED after 67 s (simulated) | 7.9 cm | 7.6 cm |
  | 2, 0.25 m left of goal 1 | SUCCEEDED after 173 s (simulated) | 8.2 cm | **9.1 cm**, outside the 8 cm tolerance |

- **How the robot got there.**
  - **After goal 1,** the gait first completed its walking cycle: it changes between walking and
    turning only at boundary 0.
  - **The turn.** Four turning cycles turned +1.1907 rad and moved `base_footprint` only 1.0 mm.
  - **The last 0.17 m was a straight line.** The remaining 0.11 rad heading error was below RPP's
    0.35 rad threshold for rotating first, and the gait could not steer while it walked (§6 adds that).
  - **Why goal 2 ended 9.1 cm away.** That straight line, combined with AMCL's 2.2 cm error at
    that moment, explains the ground-truth distance.
- **Localization against ground truth** over 0.290 m net and 1.22 rad turned:

  | Estimate | Final position error | Max position error | Final yaw error |
  |---|---|---|---|
  | leg odometry alone | 2.1 mm | 2.6 mm | 0.0117 rad |
  | EKF with the IMU | 0.7 mm | 2.5 mm | 0.0016 rad |
  | AMCL on run A's map | 22.5 mm | 30.8 mm | 0.0077 rad |

  AMCL stayed within 4.5 mm while the robot walked to goal 1. Its error grew to 31 mm during the
  turn in place; the cause was not investigated.
- **Gait in physics,** again: walking cycles +59.9 mm and turning cycles +0.2976 to +0.2977 rad,
  matching run A.

## 6. Steering while walking: runs C and D (2026-12-24)
Branch `spiderx/m55-steering`. Opt-in: node flag `--steering` (needs `--turning`), launch argument
`steering:=true` on the walking, odometry, SLAM and navigation launches. Without it, everything in §2
behaves as before; the walking and turning libraries are unchanged (`917fc4d7…`, `e407bee1…`).

**What was added.**
- **Curved walking** (`m55_crawl.py`, `config/m55_steering.yaml`). The crawl's phase sequence, sway
  rule and validation, with the body moving along an arc about a point beside the robot.
  - Four curves of 60 mm per cycle: 0.1 rad (radius 0.6 m) and 0.2 rad (0.3 m), left and right. Walking
    backwards along a curve is the same template reversed.
  - Speeds are 2.26 mm/s with 0.0038 rad/s, and 2.1 to 2.2 mm/s with 0.0070 to 0.0073 rad/s. Offline, the
    minimum static margin is 19.4 mm and the peak joint speed 0.225 rad/s.
- **Commands** (`m55_command.py`). `linear.x` together with `angular.z` selects the curve that bends that
  way and is no faster than asked in either; if none fits, the robot stops. Without steering the
  combination is still rejected.
- **Changes** between curves, straight walking and turning happen at the end of a cycle, without a stop.
- **Nav2** (`m7_cmd_adapter.py`). The adapter sends the curve or straight walk whose curvature is nearest
  to Nav2's command. Before, it dropped the angular part.
- **Tools.** `m7_run.py` plans with curves (`l`, `r`, `L`, `R`), `score_m7.py` scores them against the
  plan, and `plot_path.py` draws the path.

**Run C: an S under a script**
([evidence](evidence/m7/run_c_steering_live_20261224T184327Z/README.md)). Gentle left ×1, tight
left ×2, tight right ×3, gentle right ×1, straight ×1, and backwards along the gentle left curve ×1.
- **Outcome.** Exit 0, no rejection, no fault. Tilt stayed ≤ 0.0101 rad.
- **Each curve cycle** moved 59.1 to 59.9 mm and turned within 0.0030 rad of the planned 0.1 or 0.2 rad.
- **The whole path** stayed within 1.3 mm and 0.0098 rad of the plan, without feedback.
- **EKF** at the end: 1.4 mm and 0.0011 rad from ground truth.
- **Two attempts failed first**, both in the run script and both before any motion
  ([1](evidence/m7/run_c_steering_attempt1_20261224T182458Z/README.md),
  [2](evidence/m7/run_c_steering_attempt2_20261224T183312Z/README.md)).

**Run D: Nav2 with steering**
([evidence](evidence/m7/run_d_nav2_steering_live_20261224T190825Z/README.md)). Run B's stack, map and
two goals, plus a third goal that needs a change of direction.
- **Outcome.** Exit 0, no rejection, no fault. Nav2 reported all three goals SUCCEEDED.
- **Distances** of `base_footprint` from each goal when Nav2 reported the result:

  | Goal | By AMCL | By ground truth | Run B, without steering |
  |---|---|---|---|
  | 1, 0.25 m ahead | 8.0 cm | 7.9 cm | 7.6 cm |
  | 2, 0.25 m left of goal 1 | 8.1 cm | **8.9 cm**, outside the 8 cm tolerance | 9.1 cm |
  | 3, 0.26 m further, needs a curve | 7.9 cm | 6.4 cm | – |

- **Steering worked.** After the turn in place, six of seven walking cycles followed a curve. The robot
  changed its heading by 0.66 rad between goals 2 and 3 without stopping to turn.
- **It did not bring goal 2 inside the tolerance.** Nav2 ends a goal when its own estimate comes within
  8 cm, and AMCL was 1.8 cm off there. Ending closer needs a smaller tolerance or a better estimate.

Timelapses and path pictures: [`media/m55_steering/`](../media/m55_steering/README.md).

## 7. Limitations and non-claims
- **Simulation only.** Idealized servos, flat ground and Gazebo contacts. The IMU has no bias.
  The walking stack's development monitor reads ground truth, but none of the estimators use it.
- **One run each.** The turning and curved gaits' status stays *provisional* (`m55_turning.yaml`,
  `m55_steering.yaml`).
- **Nav2 scope.**
  - **Goal check.** Goal positions within 0.08 m by Nav2's own estimate, with heading not
    enforced. By ground truth, goal 2 was 9.1 cm away in run B and 8.9 cm in run D.
  - **The test.** Two goals (run B) or three (run D), about 0.25 m apart, on a map of a 6 m room, with
    no dynamic obstacles.
  - **Recovery.** No recovery behaviours beyond replanning and clearing the costmaps.
- **Steering** is opt-in. Four curves exist, in whole cycles of 0.1 or 0.2 rad per 60 mm. Tighter turns
  still need turning in place, and the keyboard teleop still rejects its turning keys. Without
  steering, heading corrections happen only as whole turning cycles in place.
- **Speed.** 2.3 mm/s walking and 0.013 rad/s turning. Nav2's velocity settings are the gait's
  designed levels, which run A's measurements match in simulation. Hardware values belong to
  M10.
- **Who operated.** Scripts drove every run. No person operated SpiderX, and S4e, human
  keyboard operation on the owner's PC, is still pending.
- **Builds.** The live builds were incremental `--symlink-install` builds, not clean builds.

## 8. Roadmap
M7, M8 and M9 are done **in simulation**; see
[the roadmap](SPIDERX_DEVELOPMENT_ROADMAP.md). M10 (hardware) and S4e (human keyboard operation)
are not started here.
