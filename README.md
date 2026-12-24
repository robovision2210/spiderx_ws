# 🕷️ SpiderX — 12-DOF Quadruped Robot (ROS 2 Humble + Gazebo Fortress)

[![ROS2](https://img.shields.io/badge/ROS2-Humble-blue?logo=ros)](https://docs.ros.org/en/humble/)
[![Gazebo](https://img.shields.io/badge/Gazebo-Fortress%20(Ignition%206)-orange)](https://gazebosim.org/docs/fortress)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu)](https://releases.ubuntu.com/22.04/)
[![Status](https://img.shields.io/badge/Locomotion%20%26%20Nav2-simulation%20only-yellow)](STATUS.md)
[![License](https://img.shields.io/badge/License-Apache--2.0-green)](src/spiderx_description/package.xml)
[![GitHub](https://img.shields.io/badge/GitHub-robovision2210-black?logo=github)](https://github.com/robovision2210/spiderx_ws)

> SpiderX is a 12-DOF quadruped robot (4 legs × hip / thigh / knee) built from a Fusion 360 CAD
> model. It is organised as a professional multi-package ROS 2 workspace. The audited CAD model
> runs in **Gazebo Fortress** with a simulated 360° lidar on `/scan`, real joint states and a
> complete TF tree, and has been verified on Ubuntu 22.04.
>
> In **simulation only** (Cloud Gazebo), a statically stable crawl gait walks and turns in place.
> Leg odometry with an EKF tracks it, slam_toolbox has mapped the test world, and Nav2 drove the
> robot to two goals 0.25 m apart (2026-12-16;
> [M7–M9 results](docs/M7_M9_SIMULATION_RESULTS.md)). **Nothing has run on hardware, no person has
> operated the robot, and there is no balance controller.** The locomotion dispatch gate is off in
> every pushed build. What is finished and what is open: [STATUS.md](STATUS.md#at-a-glance-2026-12-23).

---

## 📸 Screenshots

| Gazebo Fortress on Ubuntu 22.04 (local test) | Lidar rays + collision view (local test) |
|---|---|
| ![SpiderX in Gazebo Fortress](media/local_validation/gazebo_fortress_ubuntu.png) | ![Lidar rays and collisions](media/local_validation/gazebo_lidar_rays_collisions.png) |

| RViz: robot model, TF, `/scan` (cloud validation) | Close-up (cloud validation, software rendering) |
|---|---|
| ![RViz](media/cloud_validation/rviz_scan_tf.png) | ![Gazebo close-up](media/cloud_validation/gazebo_fortress_gui.png) |

| S2 Phase C fixed-base crawl attempt, before the first goal (cloud, 2026-10-30). Attempt verdict: **FAIL** |
|---|
| ![SpiderX welded above the floor on the fixed-base rig, before the first goal](media/s2_phase_c/20261030T062140Z/s2_phase_c_before_first_goal.png) |

*Simulation-only fixed-base crawl trajectory validation. The body is welded above the ground; this does not demonstrate walking, ground contact or balance.*
The script completed (59 goals and 1 scripted cancel), but the frozen scorer rated P4 FAIL and P2 UNMEASURED. S2 fixed-base validation accepted retrospectively under criteria revision r1. Not walking, contact or balance validation. See [media/README.md](media/README.md).

**S3 bounded free-base crawl (cloud, 2026-11-01).** S3 bounded level-0 free-base crawl accepted retrospectively under criteria revision S3-r1.
- **What ran.** One authorized run, six scripted level-0 forward cycles, moved the body about 0.1201 m: 20.015–20.029 mm per cycle, tilt ≤ 0.0026 rad.
- **Original verdict, preserved.** The frozen scorer rated the run INCONCLUSIVE, with A3 UNMEASURED. See the [run evidence](docs/evidence/m55/s3_free_base_20261101T115002Z/README.md) and the [adoption record](docs/evidence/m55/s3_free_base_20261101T115002Z_adoption_s3r1/README.md), which lists the limitations.
- **Not shown.** This is simulation only, with an idealized actuator model. It is not interactive keyboard walking (S4), reverse or faster motion on contact, hardware or navigation.

**S4a reverse and return (cloud, 2026-11-01).** S4a level-0 reverse-and-return validation passed in simulation using automated input through the keyboard-teleop path.
- **What ran.** One authorized run on the S3 plant:
  - one reverse cycle, −19.992 mm along body +y;
  - one forward return cycle, +20.024 mm;
  - each stopped at its boundary;
  - then a planned estop with goal 19 in flight, and a measured 10 s hold.
- **Result.** 19 goals and 1 cancel. The committed scorer rated A1–A8 PASS; goal 19 tracking is N/A under its pre-specified estop exception. See the [run evidence](docs/evidence/m55/s4a_live_20261101T153411Z/README.md).
- **How keys reached the robot.** A driver script wrote them into the real `m55_teleop_keyboard` through a pseudo-terminal. No human operated a keyboard.
- **Shutdown.** The simulator server exited 0, with no forced termination, and the restore verified the disabled state.
- **Not shown.** Human keyboard operation and the rest of S4: operator input, faster levels and the 0.3 m run. Also hardware and navigation.

**S4b operator input (cloud, 2026-11-02).** S4b level-0 release, boundary reversal, home and lease-loss validation passed in simulation using automated keyboard-path input.
- **What ran.** One authorized run on the same plant, at level 0:
  - a key release mid-phase, without space, then READY at the boundary;
  - a reversal at a phase boundary (5→6, then the same phase back);
  - `home` from boundary 5 to boundary 0;
  - a teleop SIGKILL during goal 12: lease loss, then DISARMED.
- **Result.** 12 successful goals and zero cancels. The committed scorer rated B1–B11 PASS, with tracking feedback for every goal. After the lease loss the robot stayed DISARMED, and its stillness was measured over 10 s of sim. See the [run evidence](docs/evidence/m55/s4b_live_20261102T092327Z/README.md).
- **How keys reached the robot.** As in S4a: a driver script wrote them into the real `m55_teleop_keyboard` through a pseudo-terminal.
- **Not shown.** Human operation, faster-level validation, full S4 completion (S4c–S4e), hardware or navigation.

**S4c internal level 1 (cloud, 2026-11-02).** S4c internal level 1 (40 mm stride, teleop label 2/3) passed one free-base forward/reverse simulation test: 18 goals succeeded, zero cancels, C1–C11 PASS. The run used incremental enabled and restore builds; a subsequent fresh disabled build and verification passed. Internal level 2 and S4d remain not authorized.
- **What ran.** One authorized run on the same plant, with automated keyboard-path input as in S4a and S4b:
  - level 1 selected with one `+` while disarmed (teleop label 2/3);
  - one forward cycle (+40.052 mm) and one reverse return cycle (−39.967 mm), each stopped at its boundary;
  - the normal teleop close, then DISARMED stillness measured over 10 s of sim.
- **Result.** Tracking feedback for every goal, with a maximum error of 0.00225 rad. An exact return is not assumed: the net error, recorded only, was +0.085 mm forward and 0.661 mm lateral.
- **Evidence.** The [run evidence](docs/evidence/m55/s4c_l1_live_20261102T182303Z/README.md) and the [restoration follow-up](docs/evidence/m55/s4c_l1_live_20261102T182303Z_restore_followup_20261102T185957Z/README.md).
- **Not shown.** Human operation, internal level 2, the 0.3 m run (S4d), full S4 completion, a clean enabled build, unrestricted walking, hardware or navigation.

**S4c internal level 2 and the S4c result (cloud, 2026-11-03).** S4c passed its separately authorized internal-level-1 and internal-level-2 free-base simulation tests, using automated input through the keyboard-teleop path. Each test completed one forward and one reverse cycle: 18 successful goals, zero cancels, and C1–C11 PASS. This does not complete full S4 acceptance or demonstrate human keyboard operation, hardware operation or unrestricted walking. On 2026-11-03, S4d remained unimplemented and not authorized (S4d-M since: below).
- **What ran at level 2.** One separately authorized run on the same plant, after its shadow rehearsal:
  - level 2 selected with two `+` while disarmed (teleop label 3/3, 60 mm stride);
  - one forward cycle (+60.015 mm) and one reverse return cycle (−59.959 mm), each stopped at its boundary;
  - the normal teleop close, then DISARMED stillness measured over 10 s of sim.
- **Result.** Tracking feedback for all 18 goals, with a maximum error of 0.00225 rad. An exact return is not assumed: the net error, recorded only, was +0.056 mm forward and −0.011 mm lateral.
- **Builds.** Before the attempt, the owner authorized the established incremental enabled and restore builds. This is not a clean enabled build. The level-1 build caveat and its fresh disabled follow-up, above, are unchanged.
- **Evidence.** The level-2 [shadow rehearsal](docs/evidence/m55/s4c_l2_shadow_20261103T094244Z/README.md) and [live run](docs/evidence/m55/s4c_l2_live_20261103T111733Z/README.md); level 1 is linked above.
- **Not shown.** Human operation, the 0.3 m run (S4d), S4e, full S4 completion, a clean enabled build, unrestricted walking, hardware or navigation.

**S4d-M at internal level 2 (cloud, 2026-11-11).** S4d-M passed one free-base simulation acceptance attempt at internal level 2, using automated input through the keyboard-teleop path. It was one attempt of 111 goals with zero cancels, and the committed scorer rated M1–M16 PASS. It followed its own owner authorizations: the offline implementation, a fresh disabled build and full suite, and a shadow rehearsal (2026-11-10).
- **What ran.** One authorized attempt on the same plant:
  - level 1 selected while disarmed, then level 2 adopted while walking, at a cycle boundary;
  - five continuous level-2 forward cycles, stopped at a boundary, then five continuous reverse cycles back;
  - a release, a reversal at a phase boundary and a four-phase `home`;
  - a close while moving (DISARMED by `lease_expired`), stillness measured over 10 s of sim, and a reconnect probe with no arm and no goal.
- **Result.** Approximately 0.3 m forward and back, measured from the bag: +0.30006 m and −0.29985 m. The frozen band is 0.300 m ± 0.015 m per leg, so the claim is never "at least 0.3 m". Tracking feedback for all 111 goals, with a maximum error of 0.00225 rad. Cumulative drift at every stop point was at most 0.56 mm lateral and 0.0068 rad heading.
- **Shutdown and restoration.** The shutdown was not graceful. After the script and the recording had ended, the simulator server did not exit after SIGINT, and the `ign gazebo` launcher killed it with SIGKILL after its 5 s grace period ([postmortem](docs/evidence/m55/s4d_live_20261111T052817Z_shutdown_postmortem_20261111T101720Z/README.md)). The full restoration then verified the disabled state.
- **Evidence.** The [shadow rehearsal](docs/evidence/m55/s4d_shadow_20261110T072920Z/README.md) and the [live attempt](docs/evidence/m55/s4d_live_20261111T052817Z/README.md).
- **Not shown.** S4d-E (the level-2 estop), human operation at a physical keyboard (S4e), full S4 completion, unrestricted walking, hardware or navigation.

**S4d-E, the level-2 estop (cloud, 2026-11-11).** Later the same day, S4d-E passed one live simulation attempt under its frozen contract ([`docs/S4D_E_CONTRACT.md`](docs/S4D_E_CONTRACT.md)), using automated input through the keyboard-teleop path. The committed scorer rated E1–E12 PASS. It followed its own authorizations: the offline preparation, a fresh disabled build and full suite, and a shadow rehearsal.
- **What ran.**
  - `+ +` while disarmed, selecting internal level 2, then `a`.
  - ONE level-2 0→1 shift goal, which the real controller accepted.
  - `x`, sent after one real feedback sample attributed to that goal.
  - ONE cancel, a hold measured over 10 s of sim, then `q`.
- **Result.**
  - The node reached FAULTED (`estop`) on the request's own node-clock instant. The limit is 50 ms.
  - The controller accepted the cancel and reported the goal CANCELED.
  - Over 10 s of sim, the controller's reference stayed unchanged and the body held.
  - `q` gave exactly the two documented reset-required disarm refusals.
  - There was no reset, re-arm, home or second goal.
- **Qualification.** The cancel came about 0.04 s of sim after the goal started, before any measurable motion (≤ 1.2e-10 rad).
  - The run shows the estop, cancel and hold path with a real active goal. It does not show a moving body being stopped.
  - Tracking rests on one feedback sample (error 0.0 rad).
- **Shutdown and restoration.** The simulator server exited 0 on SIGINT. The full restoration then verified the disabled state.
- **Evidence.** The [shadow rehearsal](docs/evidence/m55/s4d_e_shadow_20261111T104429Z/README.md) and the [live attempt](docs/evidence/m55/s4d_e_live_20261111T113831Z/README.md).
- **Not shown.** Human operation at a physical keyboard (S4e), full S4 completion, unrestricted walking, hardware or navigation.

**S4e, human keyboard operation (offline preparation only, cloud, 2026-11-19).** Nothing was run, and no session is authorized to run.
- **The contract.** A frozen contract ([`docs/S4E_CONTRACT.md`](docs/S4E_CONTRACT.md)) defines one bounded, human-operated session at internal level 0 on the owner's PC, with criteria H1–H12. Scripted input can never satisfy a human-input criterion.
- **The tools,** tested offline with stubs and in-memory benches only:
  - a terminal preflight;
  - an observer that relays and records the person's keys and never sends one;
  - a scorer;
  - a run-local harness template.
- **The human step** ([operator package](docs/S4E_OPERATOR_PACKAGE.md)) needs the owner's own PC: a cloud session cannot carry real keystrokes.
- **Not shown.** Human keyboard operation (no person has operated SpiderX through these tools), full S4 completion, unrestricted walking, hardware or navigation. Home-PC validation is pending.

**Steering while walking (simulation only, cloud, 2026-12-24).** SpiderX now walks along curves of
0.6 m and 0.3 m radius, to both sides, without stopping to turn. It is opt-in (`steering:=true`), and
the live runs ran from local, never-pushed enabling branches with the disabled state restored and
verified after each ([results](docs/M7_M9_SIMULATION_RESULTS.md), [evidence](docs/evidence/m7/README.md)).
- **Run C.** A script walked an S of nine cycles. The robot stayed within 1.3 mm and 0.0098 rad of the
  plan, without feedback.
- **Run D.** Nav2 drove the robot to three goals and steered while walking. It reported all three
  SUCCEEDED; by ground truth the robot was 7.9, 8.9 and 6.4 cm from them, against an 8 cm tolerance.
- **Not shown.** Hardware, human operation and dynamic obstacles.

| Run D: Nav2 drives SpiderX to three goals and steers while walking (simulation-only timelapse, 68× wall clock) |
|---|
| ![SpiderX steering to three Nav2 goals in Gazebo Fortress, simulation-only timelapse](media/m55_steering/spiderx_nav2_steering_timelapse.gif) |

**M7–M9: turning, odometry, SLAM, AMCL and Nav2 (simulation only, cloud, 2026-12-16).** The live
runs (A, B and an aborted first attempt at B) ran from local enabling branches that were never
pushed. The clone was restored to the disabled state and verified after each ([results](docs/M7_M9_SIMULATION_RESULTS.md),
[evidence](docs/evidence/m7/README.md)).
- **Run A: turning, odometry and SLAM.** The robot walked 8 cycles (60 mm each) and turned 6 cycles
  in place (+0.2977 rad left, −0.2974 to −0.2975 rad right).
  - **Odometry.** The EKF (leg odometry + simulated IMU) ended 2.4 mm and 0.0007 rad from ground
    truth.
  - **Map.** slam_toolbox mapped the world; 96 % of the occupied cells lie within 5 cm of a real
    surface.
- **Run B: AMCL and Nav2.** On run A's map, Nav2 drove the robot 0.25 m ahead to goal 1, turned it
  1.19 rad left in place and walked it to goal 2. Nav2 reported both goals SUCCEEDED.
  - **By ground truth** the robot was 7.6 cm and 9.1 cm from them, against an 8 cm tolerance, so
    goal 2 counts as reached only by Nav2's estimate.
  - **AMCL** stayed within 31 mm.
- **Not shown.** Hardware, human operation and speeds above 2.3 mm/s. Steering while walking came
  later (above).

| M9 run B: Nav2 drives SpiderX to two goals (simulation-only timelapse, 30× wall clock) |
|---|
| ![SpiderX walking to two Nav2 goals in Gazebo Fortress, simulation-only timelapse](media/m9_nav2/spiderx_nav2_two_goals_timelapse.gif) |

Software-rendered on a cloud VM with no GPU ([details](media/m9_nav2/README.md)). Showcase media of
standing and walking will be captured on a GPU machine, and on hardware once it exists
([media/README.md](media/README.md)).

---

## ✅ Feature Status

| Feature | Status |
|---|---|
| Gazebo Fortress simulation | ✅ Verified (Ubuntu 22.04, locally) |
| URDF / TF (audited CAD model) | ✅ Verified |
| Simulated lidar → `/scan` (`lidar_link`) | ✅ Verified |
| Joint states (`/joint_states`, 12 joints) | ✅ Verified |
| Leg/joint groups, soft limits, config checker | ✅ Verified against the URDF |
| Joint position control (`gz_ros2_control`, 12 joints) | ✅ Verified in simulation, locally and in the cloud (M1): one joint and all-joint neutral-pose trajectory |
| CAD neutral posture hold (simulation only) | ✅ Simulation posture hold verified, locally and in the cloud (M2): 10 s hold, body height, roll and pitch within the documented simulation thresholds. **Not** balance, walking or hardware validation |
| Balance / standing controller | ⚪ Not implemented. M1 and M2 hold joint angles only, with no balance feedback |
| Single-leg FK/IK (front-left, simulation only) | ✅ Verified locally and in the cloud (M3): FK matches the URDF, TF and Gazebo; IK reaches 5 small lifted targets and refuses unreachable or out-of-limit targets. **Not** walking, a gait or hardware validation |
| All-leg FK/IK and static pose hold (simulation only) | ✅ Verified locally and in the cloud (M4): 3 static four-leg poses via IK held in Gazebo. **Not** walking, gait or hardware validation |
| Offline gait configuration and trajectory validation (M4.5) | ✅ Verified offline (cloud + local, M4.5): 6 YAML gaits checked against the URDF-derived IK, joint limits and a static-stability **approximation**. **Not** walking or hardware validation |
| Protected one-cycle trot replay on a fixed base (M6.1 / M6.1-A) | 🟡 Implemented and verified offline/mock/isolated (Cloud): welded-base model, clearance analysis, read-only observer; **live dispatch disabled**; the one authorized Cloud attempt (2026-10-12) was refused before dispatch, with 0 goals ([Cloud report §11](docs/M61A_CLOUD_VERIFICATION.md)); readiness fixed at `61f3ffc` (§12); a second authorized cycle sent 1 goal, which was cancelled by a client tracking-reference defect, so not passed (§13); that defect is fixed at `b0d8e75` and rehearsed read-only without a goal (§14); a third authorized cycle **PASSED** in Cloud on the welded body: 1 goal, 0 cancels, 0.0085 rad, E1–E11 (§15). Not walking |
| Continuous free-base crawl, locomotion state machine and keyboard teleop (M5.5) | 🟡 Implemented; **dispatch hard-disabled in every pushed build**. S2 (fixed base) and S3 (free base, level 0, forward, scripted keys) each ran once in Cloud Gazebo from a local, never-pushed enabling branch, and were accepted retrospectively under criteria revisions r1 and S3-r1 ([S3 adoption](docs/evidence/m55/s3_free_base_20261101T115002Z_adoption_s3r1/README.md)). S4a level-0 reverse-and-return validation passed in simulation using automated input through the keyboard-teleop path ([S4a evidence](docs/evidence/m55/s4a_live_20261101T153411Z/README.md)). S4b level-0 release, boundary reversal, home and lease-loss validation passed in simulation using automated keyboard-path input ([S4b evidence](docs/evidence/m55/s4b_live_20261102T092327Z/README.md)). S4c internal level 1 (40 mm stride, teleop label 2/3) passed one free-base forward/reverse simulation test, with incremental enabled and restore builds and a later fresh disabled build verified ([S4c evidence](docs/evidence/m55/s4c_l1_live_20261102T182303Z/README.md), [restoration follow-up](docs/evidence/m55/s4c_l1_live_20261102T182303Z_restore_followup_20261102T185957Z/README.md)). S4c internal level 2 (60 mm stride, teleop label 3/3) passed one free-base forward/reverse simulation test, with incremental enabled and restore builds that the owner authorized before the attempt ([level-2 shadow](docs/evidence/m55/s4c_l2_shadow_20261103T094244Z/README.md), [level-2 evidence](docs/evidence/m55/s4c_l2_live_20261103T111733Z/README.md)). S4d-M at internal level 2 (the 0.3 m run) passed one free-base simulation acceptance attempt on 2026-11-11, using automated keyboard-path input: 111 goals, zero cancels, M1–M16 PASS ([S4d-M evidence](docs/evidence/m55/s4d_live_20261111T052817Z/README.md)). S4d-E (the level-2 estop) passed one live simulation attempt on 2026-11-11, with E1–E12 PASS; the cancel came before measurable motion ([S4d-E evidence](docs/evidence/m55/s4d_e_live_20261111T113831Z/README.md)). S4e and human keyboard operation are **not validated**; the S4e offline tooling was prepared on 2026-11-19 and nothing was run ([M5.5](docs/M55_KEYBOARD_WALKING.md), [S4 plan](docs/S4_KEYBOARD_TELEOP_PLAN.md), [S4d plan](docs/S4D_ACCEPTANCE_PLAN.md)) |
| Walking demonstrated in simulation | 🟡 Bounded crawl only: S3 bounded level-0 free-base crawl accepted retrospectively under criteria revision S3-r1 (six scripted cycles, ≈ 0.1201 m; frozen verdict INCONCLUSIVE preserved). S4a level-0 reverse-and-return validation passed in simulation using automated input through the keyboard-teleop path (−19.992 mm, +20.024 mm). S4b level-0 release, boundary reversal, home and lease-loss validation passed in simulation using automated keyboard-path input (12 goals, zero cancels). S4c internal level 1 (40 mm stride) passed one free-base forward/reverse simulation test (+40.052 mm, −39.967 mm; 18 goals, zero cancels; incremental enabled and restore builds). S4c internal level 2 (60 mm stride) passed one free-base forward/reverse simulation test (+60.015 mm, −59.959 mm; 18 goals, zero cancels; authorized incremental enabled and restore builds). S4d-M at internal level 2 passed one free-base simulation acceptance attempt: approximately 0.3 m forward and back (+0.30006 m and −0.29985 m measured), 111 goals, zero cancels, M1–M16 PASS (2026-11-11). S4d-E, the level-2 estop, passed one simulation attempt on 2026-11-11: one goal was canceled before measurable motion and the body held (E1–E12 PASS). M7–M9 runs A and B (2026-12-16): 13 walking and 10 in-place turning cycles under a script and under Nav2. Full S4 (S4e) and human keyboard operation are not validated |
| Odometry (leg odometry + EKF) | ✅ Verified **in simulation only** (M7, cloud, 2026-12-16): the EKF ended 2.4 mm and 0.0007 rad from ground truth after 0.436 m and 1.83 rad of turning |
| SLAM / AMCL / Nav2 | ✅ **Simulation only** (M8/M9, cloud, 2026-12-16): SLAM map of the test world; AMCL on it; Nav2 reported two goals SUCCEEDED (ground truth 7.6 cm and 9.1 cm from them, tolerance 8 cm). The hardware configs are placeholders (M10) |
| Steering while walking | ✅ **Simulation only**, opt-in (`steering:=true`), cloud, 2026-12-24: four curves (0.3 m and 0.6 m radius, both sides); an S-shaped walk within 1.3 mm of the plan |
| Autonomous navigation | 🟡 **Simulation only**: short Nav2 goals, two without steering (run B) and three with it (run D). Not on hardware; no dynamic obstacles |
| Real hardware | 🟡 Lidar launch configured; servo bridge tested with **virtual servos only**. No servo driver, knee rod, IMU or onboard computer yet |

Full breakdown with evidence: **[STATUS.md](STATUS.md)**

---

## 🏗️ Architecture

```
                 spiderx_description/urdf/spiderx.urdf.xacro   (single source of truth)
                               │
       ┌───────────────────────┴───────────────────────┐
  sim_backend:=fortress                            sim_backend:=none
       │                                               │
 spiderx_bringup/fortress.launch.py               spiderx_bringup/real_robot.launch.py
       │                                               │
 ┌─────┴────────────────────────┐                 ┌────┴───────────────────────────┐
 │ Gazebo Fortress (ros_gz_sim) │                 │ robot_state_publisher          │
 │ robot_state_publisher        │                 │ spiderx_firmware/lidar.launch  │
 │ ros_gz_bridge                │                 │   (RPLidar A1 → /scan)         │
 └─────┬────────────────────────┘                 └────────────────────────────────┘
       │ /scan  /joint_states  /clock  /tf
       ▼
 spiderx_scripts (diagnostics) · RViz (optional)

 Simulation only, started by the M5.5 and M7–M9 launches (dispatch gate off in every pushed build):
 /cmd_vel → locomotion node (gait + IK) → leg_trajectory_controller (ros2_control) → joints
 /joint_states + simulated IMU → leg odometry → EKF → odom → dummy_link
 slam_toolbox or AMCL → map → odom · Nav2 → command adapter → /cmd_vel
```

Details: [docs/SPIDERX_SYSTEM_ARCHITECTURE.md](docs/SPIDERX_SYSTEM_ARCHITECTURE.md)

---

## 🦿 Robot Specifications

| Parameter | Value |
|---|---|
| Type | Quadruped, 12 revolute joints (per leg: hip abduction, thigh flexion, knee) |
| Size (CAD pose) | ≈ 0.19 m × 0.36 m × 0.17 m |
| CAD mass | 7.29 kg. **Fusion 360 default steel**, not the real robot ([inertia audit](docs/URDF_INERTIA_AUDIT.md)) |
| Joint ranges (URDF) | Hip span 1.31 rad, thigh span 1.40 rad, knee span 1.13 rad. Signs differ per joint, see [audit §5](docs/SPIDERX_URDF_AUDIT.md) |
| Frames | `dummy_link` (root) → `base_link` (**+y = front**, CAD convention) → legs, `lidar_link` |

### Sensors

| Sensor | Simulation | Topic / frame | Rate |
|---|---|---|---|
| 2D lidar (RPLidar A1-class) | Fortress `gpu_lidar`, 360 × 1°, 0.15–12 m, σ = 1 cm | `/scan` / `lidar_link` | 10 Hz (sim time) |
| IMU (`navigation:=true` only) | Fortress `imu`, white noise, no bias | `/imu/data` / `imu_link` | 100 Hz (sim time) |

---

## 📦 Package Structure

```
spiderx_ws/
├── README.md · STATUS.md
├── docs/                    # architecture, roadmap, hardware, sim-vs-hw, testing, URDF/inertia audits
├── media/                   # local + cloud validation captures, capture list
├── scripts/validate_fortress.sh   # static + runtime validation
└── src/
    ├── spiderx_description/   # CAD URDF/xacro, meshes, Fortress world, bridge config, Classic legacy
    ├── spiderx_bringup/       # fortress.launch.py (simulation) · real_robot.launch.py (hardware) · RViz
    ├── spiderx_controller/    # leg/joint groups, neutral pose, soft limits, ros2_control scaffold, checker
    ├── spiderx_localization/  # EKF + AMCL (simulation configs run in M7–M9; hardware blocked)
    ├── spiderx_mapping/       # SLAM Toolbox (simulation config ran in M8; hardware blocked)
    ├── spiderx_navigation/    # Nav2 configs + BTs (simulation ran in M9; hardware blocked)
    ├── spiderx_firmware/      # RPLidar launch, servo bridge (virtual servos only), IMU template (hardware only)
    └── spiderx_scripts/       # read_lidar, read_joint_states
```

The structure follows [mechaprime_ws](https://github.com/robovision2210/mechaprime_ws), adapted for
a legged robot: [docs/MECHAPRIME_TO_SPIDERX_ARCHITECTURE_PLAN.md](docs/MECHAPRIME_TO_SPIDERX_ARCHITECTURE_PLAN.md).

---

## 🔧 Requirements

- Ubuntu 22.04
- ROS 2 Humble (desktop)
- Gazebo Fortress, via `ros-humble-ros-gz-*`
- A GPU with a working OpenGL driver is recommended

## 🚀 Installation

```bash
git clone https://github.com/robovision2210/spiderx_ws.git ~/spiderx_ws
cd ~/spiderx_ws
sudo apt update && sudo apt install ros-humble-ros-gz-sim ros-humble-ros-gz-bridge ros-humble-ros-gz-interfaces
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y --skip-keys gazebo_ros2_control
colcon build --symlink-install
source install/setup.bash
```

`--skip-keys gazebo_ros2_control` skips the legacy Gazebo Classic dependency.

---

## ▶️ Running the Simulation

```bash
# Terminal 1 — Gazebo Fortress + SpiderX + lidar + bridge
ros2 launch spiderx_bringup fortress.launch.py

# optional: with RViz
ros2 launch spiderx_bringup fortress.launch.py rviz:=true

# M1: the same simulation with gz_ros2_control joint position control
ros2 launch spiderx_bringup fortress_control.launch.py

# M2: M1 plus the Gazebo ground-truth body pose for the simulation-only posture-hold test
ros2 launch spiderx_bringup fortress_posture_hold.launch.py
```

## 🦾 Joint Position Control (M1)

```bash
# Terminal 2, with fortress_control.launch.py running
ros2 control list_controllers        # joint_state_broadcaster + leg_trajectory_controller: active
ros2 run spiderx_controller test_one_joint.py --joint lf_hip --target 0.2 --return-to-initial
ros2 run spiderx_controller test_neutral_pose.py      # all 12 joints -> cad_neutral
./scripts/validate_m1_control.sh --runtime            # automated M1 checks
```

This is joint-position control only. It is **not** standing or walking. See the
[M1 guide](docs/M1_JOINT_POSITION_CONTROL_GUIDE.md) and the [M1 results](docs/M1_TEST_RESULTS.md).
![M1: joints held at cad_neutral by position control (cloud capture)](media/cloud_validation/m1_joints_held_cad_neutral.png)

## 🧍 Simulation-Only Posture Hold (M2)

```text
Simulation-only posture hold. Not dynamic balance control. Not walking or gait control.
Not inverse kinematics. Not hardware validation. Not real-servo torque validation.
Not battery/current validation. Not proof of real-world stability.
```

```bash
# Terminal 2, with fortress_posture_hold.launch.py running
ros2 run spiderx_controller run_posture_hold_test.py   # CAD neutral pose, 10 s hold, JSON report
./scripts/validate_m2_posture.sh --runtime             # automated M2 checks
```

The test commands the existing `cad_neutral` pose, holds it for 10 s of simulation time, and measures:
- joint tracking;
- controller states;
- body height, roll and pitch, from Gazebo ground truth.

It then prints either "Simulation posture hold verified." or "Simulation posture hold not verified."

The results are idealised by the placeholder 100 N·m actuator limits and other simulation
assumptions. Foot contact is not measured. See the [M2 guide](docs/M2_SIMULATION_POSTURE_GUIDE.md),
the [M2 results](docs/M2_TEST_RESULTS.md) and the [M2 limitations](docs/M2_SIMULATION_LIMITATIONS.md).

![SpiderX CAD neutral posture hold in Gazebo Fortress — simulation only; not balance or walking.](media/cloud_validation/m2_cad_neutral_posture_hold.png)

*SpiderX CAD neutral posture hold in Gazebo Fortress — simulation only; not balance or walking.*

## 🦵 Single-Leg Kinematics (M3, simulation only)

```text
Single-leg simulation kinematics validation. Not walking, a gait, balance, locomotion,
real-world leg control or hardware validation.
```

```bash
# Terminal 1: M1 controllers + Gazebo ground-truth pose bridge
ros2 launch spiderx_bringup fortress_posture_hold.launch.py
# Terminal 2
ros2 run spiderx_controller validate_leg_kinematics     # FK vs TF/Gazebo, IK targets, JSON report
./scripts/validate_m3_kinematics.sh --runtime           # automated M3 checks
```

`spiderx_controller/leg_kinematics.py` computes the front-left leg's forward and inverse kinematics
from the **URDF itself**. The foot tip is a derived point, the lowest point of the foot collision
mesh. See the [FK guide](docs/M3_FORWARD_KINEMATICS_GUIDE.md), the
[IK guide](docs/M3_INVERSE_KINEMATICS_GUIDE.md), the [frame conventions](docs/M3_FRAME_CONVENTIONS.md),
the [results](docs/M3_TEST_RESULTS.md) and the [limitations](docs/M3_SIMULATION_LIMITATIONS.md).

## 🐾 All-Leg Kinematics and Static Pose Hold (M4, simulation only)

```text
Four-leg static poses in simulation only. Not walking, a gait, balance control, locomotion or
hardware validation.
```

```bash
ros2 launch spiderx_bringup fortress_posture_hold.launch.py      # terminal 1
ros2 run spiderx_controller m4_pose_validation                   # terminal 2: 3 poses, JSON report
./scripts/validate_m4_all_leg_ik.sh --runtime                    # automated M4 checks
```

M4 extends the M3 kinematics to all four legs. This is opt-in; the M3 default is unchanged. It holds three
static poses from `config/m4_pose_targets.yaml` in Gazebo:
- `neutral_stance`;
- `crouch_10mm`: all feet 10 mm up, so the body lowers;
- `lift_lf_15mm`: the front-left foot is lifted and the robot stands on three feet.

See the [M4 plan](docs/M4_PLAN.md) and the [M4 results](docs/M4_TEST_RESULTS.md).

## 📈 Offline Gait Analysis (M4.5, no simulator)

```text
OFFLINE kinematic analysis only. No Gazebo gait playback, no walking, no hardware.
```

```bash
ros2 run spiderx_controller m4_5_gait_analysis --check-only   # validate config/m4_5_gaits.yaml
ros2 run spiderx_controller m4_5_gait_analysis                # 6 gaits -> log/m4_5_gait_analysis/
```

Each gait in `config/m4_5_gaits.yaml` (wave, tripod_crawl, ripple, amble, pace, trot) is sampled
over one cycle and checked against:
- the unchanged M3/M4 IK, joint limits and singularity margins;
- a quasi-static stability **approximation**;
- the joint-speed **placeholder**.

**Output.** Each gait gets a PASS/FAIL verdict naming the exact failed checks, plus CSV, JSON and
PNG files and a cross-gait comparison. Energy figures are heuristic **proxies**.

**Reported result.** wave and tripod_crawl fail static stability, because the URDF COM is
≈ 5.8 mm behind the foot centre.

See the [M4.5 results](docs/M4_5_TEST_RESULTS.md) and the
[gait framework guide](docs/SPIDERX_GAIT_FRAMEWORK.md).

## 🔍 Verification

```bash
# Terminal 2 (source ROS 2 and the workspace first)
ros2 topic list                                   # /clock /joint_states /scan /tf /tf_static ...
ros2 topic echo /scan --once | grep -E "frame_id|range_min|range_max"   # lidar_link, 0.15, 12.0
ros2 run tf2_ros tf2_echo base_link lidar_link    # [0.051, -0.045, 0.141]
ros2 run spiderx_scripts read_lidar               # front / left / rear / right distances
ros2 run spiderx_scripts read_joint_states        # 12 joint angles grouped by leg
ros2 run spiderx_controller validate_controller_config
./scripts/validate_fortress.sh                    # static checks
./scripts/validate_fortress.sh --runtime          # launches the sim and checks live topics
```

Step-by-step beginner guide: [docs/SPIDERX_FORTRESS_UBUNTU_TEST_GUIDE.md](docs/SPIDERX_FORTRESS_UBUNTU_TEST_GUIDE.md) ·
all test layers: [docs/SPIDERX_TESTING_GUIDE.md](docs/SPIDERX_TESTING_GUIDE.md)

## 🔌 Real Robot (hardware only)

```bash
ros2 launch spiderx_bringup real_robot.launch.py serial_port:=/dev/ttyUSB0   # RPLidar A1 + TF
```

Never run this for simulation. The servo bridge works with virtual servos only, and the IMU is a
template: [docs/SPIDERX_SERVO_BRIDGE.md](docs/SPIDERX_SERVO_BRIDGE.md),
[docs/SPIDERX_HARDWARE_INTERFACE.md](docs/SPIDERX_HARDWARE_INTERFACE.md).

---

## 📡 Key ROS 2 Topics

| Topic | Type | Source | Status |
|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | Gazebo lidar / RPLidar | ✅ |
| `/joint_states` | `sensor_msgs/JointState` | Gazebo `JointStatePublisher` | ✅ (sim) |
| `/clock` | `rosgraph_msgs/Clock` | Gazebo | ✅ (sim) |
| `/tf`, `/tf_static`, `/robot_description` | — | `robot_state_publisher` | ✅ |
| `/spiderx/sim/world_poses` | `tf2_msgs/TFMessage` | Gazebo ground truth (M2 test only; **not** `/tf`, not odometry) | ✅ (sim, `fortress_posture_hold.launch.py`) |
| `/cmd_vel` | `geometry_msgs/Twist` | Keyboard teleop (M5.5); Nav2 through the command adapter (M9) | 🟡 (sim) used by the M5.5 locomotion node; its dispatch gate is off in every pushed build |
| `/spiderx/leg_odometry`, `/odometry/filtered` | `nav_msgs/Odometry` | leg odometry node; EKF | ✅ (sim, M7–M9 launches) |
| `/imu/data` | `sensor_msgs/Imu` | simulated IMU | ✅ (sim, M7–M9 launches); no real IMU |

---

## ⚠️ Known Limitations

- **No balance.** `fortress.launch.py` is passive, so the legs fold under gravity. `fortress_control.launch.py` (M1) holds the joint angles with stiff placeholder limits, and M2 only verifies that this simulated hold of the CAD neutral pose stays within thresholds. There is no balance or standing controller, and nothing here is validated on hardware.
- **Locomotion is simulation-only and gated.** The M5.5 node acts on `/cmd_vel` only when its dispatch gate is enabled, which no pushed build does. SLAM, AMCL and Nav2 have run only in simulation, from local enabling branches (M7–M9), and the default launches never start them. Steering while walking is opt-in and has also run only in simulation.
- **Frame convention.** `base_link` faces **+y** (CAD convention, not REP-103). `navigation:=true` adds the REP-103 frame `base_footprint` (M7), which the simulation Nav2 stack uses.
- **Mass properties.** CAD masses use the default steel density; the servo effort/velocity limits in the URDF are placeholders.
- **Speed.** The real-time factor was about 21–25 % on the first local test PC. Check the GPU driver.
- **Headless mode.** `headless:=true` (EGL) has not been tested yet.

## 🗺️ Roadmap

**joint control ✅ (M1) → simulation posture hold ✅ (M2, sim only) → single-leg FK/IK ✅ (M3, sim only, front-left) → all-leg IK + static pose hold ✅ (M4, sim only) → offline gait analysis ✅ (M4.5, offline) → gait playback in simulation → `/cmd_vel` bridge →
odometry ✅ (M7, sim only) → SLAM ✅ (M8, sim only) → Nav2 ✅ (M9, sim only) → real-hardware validation**

Nav2 comes last because it only decides where to go. It needs a robot that executes `/cmd_vel` and
reports `/odom`. Milestones and acceptance tests:
[docs/SPIDERX_DEVELOPMENT_ROADMAP.md](docs/SPIDERX_DEVELOPMENT_ROADMAP.md)

---

## 🎬 Media to Capture

These are listed in [media/README.md](media/README.md):

- Gazebo Fortress overview
- SpiderX close-up
- `/scan` in RViz
- TF tree (`ros2 run tf2_tools view_frames`)
- Done: a simulation-only Nav2 timelapse ([media/m9_nav2/](media/m9_nav2/README.md))
- Future: GPU-rendered and hardware clips of standing and walking

---

## 📚 Documentation

| Document | Content |
|---|---|
| [STATUS.md](STATUS.md) | Verified / configured but blocked / future work |
| [docs/SPIDERX_SYSTEM_ARCHITECTURE.md](docs/SPIDERX_SYSTEM_ARCHITECTURE.md) | Packages, data flow, TF, topics |
| [docs/SPIDERX_DEVELOPMENT_ROADMAP.md](docs/SPIDERX_DEVELOPMENT_ROADMAP.md) | Milestones M0–M10 with acceptance tests |
| [docs/SPIDERX_HARDWARE_INTERFACE.md](docs/SPIDERX_HARDWARE_INTERFACE.md) | Lidar, actuators, IMU, embedded computer |
| [docs/SPIDERX_SERVO_BRIDGE.md](docs/SPIDERX_SERVO_BRIDGE.md) | Servo bridge: behaviour, limits, steps to the real robot (virtual servos only) |
| [docs/SPIDERX_SIMULATION_VS_HARDWARE.md](docs/SPIDERX_SIMULATION_VS_HARDWARE.md) | What differs, and the rules |
| [docs/SPIDERX_TESTING_GUIDE.md](docs/SPIDERX_TESTING_GUIDE.md) | All test layers |
| [docs/SPIDERX_GAIT_FRAMEWORK.md](docs/SPIDERX_GAIT_FRAMEWORK.md) | M4.5 offline gait framework: data flow, design, debugging, exercises |
| [docs/SPIDERX_URDF_AUDIT.md](docs/SPIDERX_URDF_AUDIT.md), [docs/URDF_INERTIA_AUDIT.md](docs/URDF_INERTIA_AUDIT.md) | Model audits |
| [docs/MIGRATION_FORTRESS.md](docs/MIGRATION_FORTRESS.md) | Gazebo Classic → Fortress migration (Classic kept as legacy) |
| [docs/MECHAPRIME_TO_SPIDERX_ARCHITECTURE_PLAN.md](docs/MECHAPRIME_TO_SPIDERX_ARCHITECTURE_PLAN.md) | How the Mechaprime layout was adapted |

---

## 🙏 Acknowledgements

- **ROS 2 Humble**: [ROS 2](https://docs.ros.org/en/humble/), `robot_state_publisher`, `xacro`, `rviz2`
- **Gazebo Fortress** and `ros_gz` (`ros_gz_sim`, `ros_gz_bridge`): [gazebosim.org](https://gazebosim.org/)
- **Nav2**, **SLAM Toolbox** and **robot_localization**, used by the navigation stack (simulation only so far)
- **Slamtec `rplidar_ros`**: RPLidar A1 driver (BSD license), used as a binary dependency (`ros-humble-rplidar-ros`)
- **fusion2urdf**: CAD → URDF export of the SpiderX model
- Workspace layout adapted from [mechaprime_ws](https://github.com/robovision2210/mechaprime_ws)

## 👨‍💻 Author

**Sesha Sai Jagadeswar Patnala**
Robotics & Mechatronics Engineer
[![GitHub](https://img.shields.io/badge/GitHub-robovision2210-black?logo=github)](https://github.com/robovision2210)

## 📄 License

Apache-2.0, as declared in each package's `package.xml`.
