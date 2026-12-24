# SpiderX Development Roadmap

A legged robot has to be built bottom-up. Each milestone depends on the one before it and has a
test that proves it works. Do not start Nav2 or SLAM work until M7 is done: they need a robot that
moves when commanded (`/cmd_vel`) and reports its motion (`/odom`).

```
M0 model + sim  ─►  M1 joint control  ─►  M2 sim posture hold  ─►  M3 single-leg FK/IK  ─►  M4 all-leg IK + static poses  ─►  M4.5 offline gait analysis  ─►  M5 offline evaluation study  ─►  M6.0 playback safety layers  ─►  (future: gait playback)
                                                                          │
      M10 hardware ◄─ M9 Nav2 ◄─ M8 SLAM/AMCL ◄─ M7 odometry + state estimation ◄─ M5.5 command-velocity bridge
```

**Milestone numbering (owner decision, 2026-10-02).** M6 is **Gait playback safety** (M6.0, the
safety implementation; M6.1, future protected replay, not implemented). The former future
"M6 – Odometry" is now **M7 – Odometry and state estimation (future work)**, and the later future
milestones move down by one: SLAM/localization M7 → **M8**, Nav2 M8 → **M9**, real hardware
M9 → **M10**. Older documents keep their original numbers as historical records: there, "M6
odometry" means M7, "M7" SLAM means M8, "M8" Nav2 means M9 and "M9" hardware means M10.

## M0 – Model and simulation ✅ done

- [x] CAD URDF audited (`SPIDERX_URDF_AUDIT.md`)
- [x] Gazebo Fortress world, spawn, lidar `/scan`, `/joint_states`, `/clock`, TF
- [x] Leg and joint groups validated against the URDF (`spiderx_controller`)
- [x] Validated locally on Ubuntu 22.04

## M1 – Joint position control in simulation ✅ done (cloud + local)

See [`M1_JOINT_POSITION_CONTROL_GUIDE.md`](M1_JOINT_POSITION_CONTROL_GUIDE.md) and [`M1_TEST_RESULTS.md`](M1_TEST_RESULTS.md).

1. Add a Fortress `<ros2_control>` block to `spiderx_fortress.gazebo.xacro`, using the `gz_ros2_control/GazeboSimSystem` hardware plugin and the `gz_ros2_control-system` Gazebo plugin.
2. Load `spiderx_controller/config/spiderx_ros2_controllers.yaml` (`joint_state_broadcaster` and `leg_trajectory_controller`).
3. Replace the URDF effort/velocity placeholders (100 N·m, 100 rad/s) with servo datasheet values, and add joint damping.

- [x] `ros2 control list_controllers` shows both controllers active (cloud)
- [x] A 0.2 rad step on one joint is tracked; steady-state error recorded: 0.0000 rad, idealised by the placeholder effort limit (cloud)
- [x] All 12 joints follow one trajectory to `cad_neutral` (cloud)
- [x] The same checks on the owner's Ubuntu PC
- [ ] With the robot lifted (fixed base), every joint reaches both soft limits
- [ ] Servo datasheet effort/velocity limits and joint damping (moved to M10, formerly M9: hardware evidence needed)

## M2 – Simulation-only CAD neutral posture hold ✅ verified (cloud + local)

Simulation only. This is not balance control, walking, IK or hardware validation. See
[`M2_SIMULATION_POSTURE_GUIDE.md`](M2_SIMULATION_POSTURE_GUIDE.md),
[`M2_TEST_RESULTS.md`](M2_TEST_RESULTS.md) and
[`M2_SIMULATION_LIMITATIONS.md`](M2_SIMULATION_LIMITATIONS.md).

- [x] One canonical posture config (`m2_simulation_postures.yaml`), validated before sending: 12 joints, URDF limits −/+ 0.05 rad, equal to `cad_neutral`
- [x] One slow 12-joint trajectory at ≤ `max_joint_velocity_rad_s`
- [x] 10 s hold (simulation time): joint error, controller states, body height, roll and pitch within the documented thresholds; JSON report (cloud)
- [x] Negative tests: invalid configs refused before sending; failed measured conditions report "not verified"
- [x] The same checks on the owner's Ubuntu PC
- [ ] Longer holds, disturbance tests and a tuned stand height: **not M2**. Only after real actuator limits exist (M10, formerly M9), and only as new, separately tested poses

Balance / standing control (body feedback) is not scheduled yet; it needs an IMU and real actuator data.

## M3 – Single-leg forward and inverse kinematics ✅ front-left verified (cloud + local)

Simulation only. This is not walking, a gait, balance, locomotion or hardware validation. See the
[plan](M3_LEG_KINEMATICS_PLAN.md), [frames](M3_FRAME_CONVENTIONS.md),
[FK guide](M3_FORWARD_KINEMATICS_GUIDE.md), [IK guide](M3_INVERSE_KINEMATICS_GUIDE.md),
[results](M3_TEST_RESULTS.md) and [limitations](M3_SIMULATION_LIMITATIONS.md).

- [x] Front-left geometry extracted from the URDF (no typed link lengths); derived foot tip from the collision mesh
- [x] FK matches an independent URDF walk (unit), and TF + Gazebo `lf_foot_1` at 6 configurations (runtime, ≤ 5.4e-11 m)
- [x] Analytic IK round-trips FK over 500 random joint-safe configurations; out-of-limit and unreachable targets refused, not clamped
- [x] 5 lifted safe targets reached in simulation and returned; the 2 negative targets were not commanded
- [x] Per-joint sign table for LF (`lf_foot_joint` +x) validated
- [x] The same checks on the owner's Ubuntu PC
- [x] RF, LR and RR legs (including `lr_foot_joint` −x); a 4-leg kinematics API for the gait → done in **M4** below

## M4 – All-leg kinematics and static pose hold via IK ✅ verified (cloud + local)

Simulation only. This is not walking, a gait, balance control or hardware validation. See the
[plan](M4_PLAN.md) and [results](M4_TEST_RESULTS.md).

- [x] All four leg chains audited from the URDF: per-leg axis signs, with LR's knee parallel to its thigh
- [x] Opt-in all-leg FK/IK (M3 default unchanged); unit tests against an independent URDF walk
- [x] Three static poses validated before sending (atomic 12-joint commands, no clamping)
- [x] Gazebo: FK vs TF and Gazebo on all four legs; 3 poses reached and held for 5 s; body height and tilt within the thresholds (cloud)
- [x] The same checks on the owner's Ubuntu PC (`fd777fe`; all passed)
- [x] Fix the intermittent M1 controller start-up race → done in **M4.1** below (cloud + local verified)

## M4.1 – Controller start-up robustness ✅ verified (cloud + local)

Simulation only. This covers start-up ordering and failure handling of the M1 controllers. There
is no gait, walking or hardware work. See the [plan](M4_1_PLAN.md) and
[results](M4_1_TEST_RESULTS.md).

- [x] `leg_trajectory_controller` starts only after the `joint_state_broadcaster` spawner exited with code 0; nothing starts during Ctrl+C
- [x] A failed broadcaster spawner logs one clear error and the trajectory controller is not started; the launch is not shut down automatically, so Ctrl+C stays the shutdown path
- [x] Simulation-only spawner options `--switch-timeout 60` and `--service-call-timeout 75`
- [x] The M1/M2 validators report a controller as active only if it is exactly `active`
- [x] Launch tests with a mutation check; a forced broadcaster failure; Ctrl+C during start-up; the M0–M4 runtime regressions (cloud)
- [x] The same checks on the owner's Ubuntu PC (`35b83b5`; all passed)

## M4.5 – Offline multi-gait configuration and trajectory validation ✅ implemented (offline), verified (cloud + local) — paper-evaluation pending

OFFLINE kinematic analysis only. There is no Gazebo gait playback, no walking and no hardware. See the
[plan](M4_5_PLAN.md), [results](M4_5_TEST_RESULTS.md) and [framework guide](SPIDERX_GAIT_FRAMEWORK.md).

- [x] Six YAML gait configurations: wave, tripod_crawl, ripple, amble, pace, trot. Duty factor, phase offsets, swing order, stroke, step height, stance offsets and speed/period are all checked by a strict loader
- [x] Clock-driven foot trajectories: cycloid swing, velocity-continuous transitions
- [x] Sampled IK feasibility through the unchanged M3/M4 IK, plus joint-limit, singularity and continuity margins
- [x] Static-stability margin (an approximation), joint speed against the placeholder, energy proxies (heuristic)
- [x] Per-gait PASS/FAIL with the exact failed checks; deterministic CSV, JSON and PNG; cross-gait comparison (cloud)
- [x] Reported result: wave and tripod_crawl FAIL static stability (the COM is ≈ 5.8 mm behind the foot centre); the other four pass their kinematic checks
- [x] The same checks on the owner's Ubuntu PC (`4a6553c`; all passed, 40 byte-identical artifacts, same verdicts)
- [x] Owner decisions: keep the YAML gait names (terminology mapping in the framework guide); matplotlib approved, with `--no-plots` kept
- [ ] Paper evaluation: better mass data and comparison against published gait results; body sway stays future work only

## M5 – Offline evaluation study — cloud + local offline verification passed

OFFLINE model analysis only: a staged, reproducible evaluation of gait configuration classes on the
SpiderX URDF model, using the unchanged M4.5 evaluator. There is no Gazebo, no gait playback, no
walking and no hardware. See the [plan](M5_EVALUATION_PLAN.md) and its owner-decision addendum (§16).

- [x] Phase 0: read-only audit and evaluation protocol (`4c1bd1d`), approved by the owner in principle; decisions D1–D5 recorded
- [x] Phase 1: study specification, runner with Stage 0/1 gate, provenance-rich records, derived tables, regression pins (cloud; 700 tests)
- [x] Study run (cloud): two complete, byte-identical runs; gate passed; H1–H3 supported (model predictions) — [results](M5_TEST_RESULTS.md)
- [x] The same checks on the owner's Ubuntu PC: offline only; two full local runs exit 0 and byte-identical with each other; 700 tests passing
- [ ] Citations-only review step: original-source-verified candidate references for owner approval (not started)

## M6.0 – Gazebo gait-playback safety layers — cloud + local offline/mock verified; M6.0-B graph-mode read-only preflight passed locally; M6.0-D implementation cloud + local verified in offline/mock/isolated-domain testing; live dispatch hard-disabled; local live playback pending separate approval

A trajectory-execution and observability check only. It replays **one** bounded neutral →
`crouch_10mm` → neutral trajectory, after approval. It is not gait playback and not walking. See
the [plan](M6_GAIT_PLAYBACK_SAFETY_PLAN.md) (§14 owner decisions D1–D7 and option (i)), the
[results](M6_TEST_RESULTS.md) and the [guide](SPIDERX_M6_PLAYBACK_GUIDE.md).

**Naming.** M6 is Gait playback safety: M6.0 is the safety implementation and M6.1 is future
protected replay (not implemented). Odometry is now M7 (see the numbering note at the top).

- [x] Phase 0: read-only audit and safety plan (`cc6974d`); decisions D1–D7 (`3536575`); crouch envelope option (i), 0.1223 rad for M6.0-D only (`bef3c25`)
- [x] M6.0-A: offline conversion and preflight (`0a9d2db`)
- [x] M6.0-C: single-goal action client, mock-only safety and mutation tests (`d6ebaad`)
- [x] M6.0-B tool: live read-only preflight, mock-tested; cloud ran `--interface-only` only (`e9b1565`)
- [x] Cloud validation: 912 tests, then 932 after the provenance portability fix (`fd7a9de`); 0 failures; M1–M4 static validators pass
- [x] Local offline/mock verification on the owner's Ubuntu PC (`f49a6e0`): 932 tests, 0 failures; same `trajectory_id` as the cloud; byte-identical outputs; M1–M4 static validators pass
- [x] M6.0-B: live GUI graph-mode read-only preflight against the running stack on the owner's PC (`b64217d`): READY, five evidence tiers passed, classification `warning`, clean shutdown; observation only, no goal or command ([plan](M6_GRAPH_PREFLIGHT_PLAN.md), [results](M6_GRAPH_PREFLIGHT_RESULTS.md))
- [x] M6.0-D plan adopted with owner decisions D1–D17 (`311a849`, [plan](M6D_LIVE_PLAYBACK_PLAN.md))
- [x] M6.0-D implementation (`28b72a4`, `e87c81a`, `d7fb6a2`, `7fd0152`): goal fingerprint, readiness classification, single-goal live state machine, rclpy transport, CLI (`--dry-run`, `--mock`); cloud-verified in offline/mock/isolated-domain tests only (1116 tests, 0 failures); **live dispatch hard-disabled**
- [x] M6.0-D local offline/mock/isolated-domain verification on the owner's Ubuntu PC (`412eb45`): 1116 tests, 0 failures; 180 M6.0-D tests; identical fingerprint; dry-run/mock reports byte-identical to the cloud; `--live` exit 3 ([results §12](M6D_LIVE_PLAYBACK_RESULTS.md)) ([results](M6D_LIVE_PLAYBACK_RESULTS.md), [guide](SPIDERX_M6D_LIVE_PLAYBACK_GUIDE.md))
- [x] M6.0-D live-enabling design: gated `--live` wiring, gate still `False`; the exact two-line enabling commit and the manual checklist are documented ([live-enabling design](M6D_LIVE_ENABLING_DESIGN.md))
- [x] PR #16 review corrections (offline/mock/isolated-domain only): evidence persistence and exception safety, send-time freshness, interruptible confirmation, isolated end-to-end success path, identity pins ([design §8](M6D_LIVE_ENABLING_DESIGN.md))
- [ ] M6.0-D enabling commit (two lines; separate owner approval after a final audit)
- [ ] M6.0-D local live playback: one valid neutral → `crouch_10mm` → neutral goal on the owner's PC (needs a separate owner approval, an enabling change and the manual runtime checklist; no goal has been sent)
- [x] M6.1: protected replay of ONE offline-validated trot cycle — design `7b8798c`, implementation `6a7f1f0` (offline/mock/isolated-domain verified; live dispatch hard-disabled) — [notes](M61_IMPLEMENTATION_NOTES.md)
- [x] M6.1-A: fixed-base simulation and body-pose observability — Approach B weld via a wrapper xacro and a dedicated launch, provisional 0.125 m mount from a guaranteed clearance bound, composed body pose, attachment gate G8, read-only observer; Cloud offline/mock/isolated verified ([implementation](M61A_FIXED_BASE_IMPLEMENTATION.md))
- [ ] M6.1-A phase 1: launch-only fixed-base observation on the owner's PC (confirms the height, tolerances and pose gaps)
- [x] M6.1 phase 2: one approved fixed-base trot cycle (separate approval and enabling change), **PASSED in Cloud simulation** on 2026-10-12 at the third authorization ([Cloud report §15](M61A_CLOUD_VERIFICATION.md)): 1 goal, 0 cancels, E1–E11. Welded body; not walking. It was attempted once in Cloud on 2026-10-12 and refused before dispatch, with 0 goals ([Cloud report §11](M61A_CLOUD_VERIFICATION.md)); the readiness refusal was fixed at `61f3ffc` (§12). A second authorized attempt sent 1 goal, which was cancelled by a client tracking-reference defect: FAIL, not passed (§13). The defect is fixed at `b0d8e75` and rehearsed read-only (§14); another attempt needs a new authorization

## Future — Gait playback and walking in simulation (unscheduled; formerly the M4.5 goal)

By the owner's decision, this stays an unscheduled future item. It is not part of M4.5.

- [ ] Static walk (3 feet down), then trot, with the stance COM kept inside the support polygon — the static walk is now the M5.5 crawl with body shift (validated offline, shadow mode; see [M5.5](M55_KEYBOARD_WALKING.md)); a free-base trot is not shown to be stable
- [ ] Walks forward 1 m in simulation without falling (a video is required before claiming it)

## M5.5 – Command-velocity bridge and keyboard walking

Renamed from "M5 – `/cmd_vel` → gait bridge" by owner decision D1 (see [M5 plan §16](M5_EVALUATION_PLAN.md#16-owner-decision-addendum)). Implemented in **shadow mode** on `claude/spiderx-m55-keyboard-walking` (PR deferred until M6.1-A is reviewed); see [M5.5](M55_KEYBOARD_WALKING.md). Continuous dispatch is hard-disabled (`M55_LOCOMOTION_DISPATCH_ENABLED = False`).

- [x] Statically stable free-base crawl with body shift: 3 validated speed levels (20/40/60 mm strides, ≥ 19.4 mm quasi-static margin), offline (Cloud)
- [x] Locomotion state machine with lease, controlled stop, emergency stop, homing and graph ownership checks; Cloud offline/mock/isolated verified
- [x] `/cmd_vel` forward/reverse within validated levels; lateral and yaw rejected explicitly
- [x] A timeout (0.5 s lease) stops the robot and disarms it (tested against the fake plant)
- [x] Keyboard teleop `m55_teleop_keyboard` (Cloud: logic and isolated domain; not yet on a real terminal)
- [ ] Phase 1: shadow keyboard session on the owner's PC (no motion)
- [ ] Phases 2–4: fixed-base crawl, bounded free-base crawl, keyboard walking (separate enabling change and approval)
- [x] Turning (ωz), simulation only: an opt-in in-place turning gait (`--turning`), 0.1/0.2/0.3 rad per cycle; in Cloud Gazebo +0.2976 to +0.2977 rad (left) and −0.2974 to −0.2975 rad (right) per 0.3 rad cycle ([M7–M9 results](M7_M9_SIMULATION_RESULTS.md), run A). The keyboard teleop still rejects turning keys
- [ ] Sideways motion (vy): needs a validated sideways gait

## M7 – Odometry and state estimation ✅ simulation only (Cloud, 2026-12-16)

Formerly "M6 – Odometry". Done in Cloud Gazebo only, from a local enabling branch ([results](M7_M9_SIMULATION_RESULTS.md), run A); no hardware.

- [x] Leg odometry publishes `/spiderx/leg_odometry` (joint angles and forward kinematics only)
- [x] The EKF (`spiderx_localization` `ekf.yaml`) fuses it with the simulated IMU (no bias) and publishes `odom → dummy_link`
- [x] Drift is measured against Gazebo ground truth: EKF 2.4 mm and 0.0007 rad at the end of 0.436 m and 1.83 rad of turning (leg odometry alone: 2.5 mm, 0.0086 rad)
- [x] Add a REP-103 base frame (x forward) for Nav2: `base_footprint` at the foot-tip centroid (`navigation:=true`; the default description is unchanged)

## M8 – SLAM and localization (formerly M7) ✅ simulation only (Cloud, 2026-12-16)

Done in Cloud Gazebo only, from local enabling branches ([results](M7_M9_SIMULATION_RESULTS.md),
runs A and B); no hardware. The hardware launches (`spiderx_mapping slam.launch.py`,
`spiderx_localization global_localization.launch.py`) stay placeholders for M10.

- [x] A map of `spiderx_fortress.sdf`. slam_toolbox built it while the robot walked and turned
  (run A), through the simulation launch `spiderx_bringup fortress_m8_slam.launch.py`. 96 % of
  the occupied cells lie within one cell (5 cm) of a real surface
- [x] AMCL localizes on that map (`amcl_sim.yaml`, run B): within 4.5 mm while the robot walked,
  and up to 31 mm after a turn in place

## M9 – Nav2 (formerly M8) ✅ simulation only (Cloud, 2026-12-16)

- [x] Velocity limits from the gait, for simulation. `nav2_sim.yaml` uses the gait's levels
  (2.34 mm/s, 0.0129 rad/s), which runs A and B measured in physics. The hardware placeholders
  (`spiderx_navigation config/controller_server.yaml` and the others) stay for M10
- [x] Reach a goal in simulation (run B; position tolerance 0.08 m, heading not enforced).
  Goal 1, 0.25 m ahead: Nav2 reported SUCCEEDED, and ground truth puts the robot 7.6 cm away.
  Goal 2, after a 1.19 rad turn in place: Nav2 reported SUCCEEDED, but ground truth puts the
  robot 9.1 cm away ([timelapse](../media/m9_nav2/README.md))
- [x] Steering while walking, simulation only (Cloud, 2026-12-24): opt-in curves (`steering:=true`) of
  0.6 m and 0.3 m radius, to both sides ([results](M7_M9_SIMULATION_RESULTS.md) §6, runs C and D;
  [timelapse](../media/m55_steering/README.md)). Nav2 reported three goals SUCCEEDED; ground truth
  puts the robot 7.9, 8.9 and 6.4 cm from them
- [ ] End closer to the goals than Nav2's 8 cm tolerance: a smaller tolerance, a better position
  estimate after turns in place

## M10 – Real hardware (formerly M9)

- [x] Preparation: servo bridge with safety limits, tested with **virtual** servos only
  ([SPIDERX_SERVO_BRIDGE.md](SPIDERX_SERVO_BRIDGE.md))
- [ ] Knee drive: the CAD places the knee servo 113 mm from the knee, with no rod between them. The rod
  and its conversion in the bridge are missing. No servo at the knee itself (owner decision,
  2026-12-23; [details](SPIDERX_SERVO_BRIDGE.md#the-knee-drive-is-open))
- [ ] Physical servo driver and measured calibration. Blocked: servo model, controller board and
  onboard computer are not recorded
- [ ] Actuator interface on the robot (`SPIDERX_HARDWARE_INTERFACE.md`), then repeat M1–M9 there
- [ ] Real masses (weighed parts) replace the steel-density CAD values
