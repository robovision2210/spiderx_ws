# SpiderX Feature Status

## At a glance (2026-12-24)

The scope the owner chose, a simulated robot that navigates with Nav2, is done. One human step is open.

| Part | State |
|---|---|
| Walking, turning in place, odometry, mapping, localization and Nav2 goals (M5.5, M7–M9) | ✅ Shown in Cloud Gazebo, **simulation only**, driven by scripts and by Nav2 |
| Steering while walking (M5.5 extension, opt-in) | ✅ Shown in Cloud Gazebo, **simulation only**: an S-shaped walk under a script, and three Nav2 goals |
| Servo bridge: limits and fault handling for real servos (M10 preparation) | ✅ Tested with **virtual servos only** |
| A person driving SpiderX with the keyboard (S4e) | ⚪ **Open, needs the owner at a PC.** First the P1 keyboard check, then three steps that each need the owner's go-ahead ([contract](docs/S4E_CONTRACT.md)) |
| Real robot (M10) | ⚪ **Not started.** Missing: the knee rod, servos and their driver, an IMU, an onboard computer and real masses. No servo at the knee itself (owner decision, 2026-12-23) |

Known limit in simulation: Nav2 goal 2 counts as reached only by Nav2's own estimate (8.9 cm away by
ground truth with steering, 9.1 cm without, against an 8 cm tolerance). The tolerance and the position
estimate set that distance, not the steering.

## History and details

Last updated on branch `spiderx/m55-steering` (2026-12-24: steering while walking, **in simulation only**). Before that, on branch `spiderx/m10-servo-bridge` (2026-12-23: servo bridge, tested with virtual servos only). Before that, on branch `spiderx/m7-turning-odometry` (2026-12-16: M7 odometry, M8 SLAM and AMCL, and M9 Nav2 done **in simulation only**; see the section below). Before that, on branch `spiderx/s4e-human-keyboard` (2026-11-19: S4e offline preparation only: a frozen contract ([`docs/S4E_CONTRACT.md`](docs/S4E_CONTRACT.md)), a terminal preflight, an observer that relays and records a person's keys without ever sending one, a scorer and a harness template, tested offline with stubs and in-memory benches; nothing was launched and no person has operated SpiderX through them; human keyboard operation is not validated and home-PC validation is pending; 2026-11-11: S4d-E, the level-2 estop, passed one live simulation attempt, E1–E12 PASS, with the cancel before measurable motion; earlier that day, S4d-M at internal level 2 passed one free-base simulation acceptance attempt, M1–M16 PASS; 2026-11-03: S4c internal level 2 passed one free-base forward/reverse simulation test, so S4c passed at both authorized levels; 2026-11-02: S4c internal level 1 passed one free-base forward/reverse simulation test; earlier that day, S4b level-0 release, boundary reversal, home and lease-loss validation passed; 2026-11-01: S4a level-0 reverse-and-return validation passed; earlier that day, S3 was accepted retrospectively under criteria revision S3-r1, and the S4 plan was written). The M5.5 entries below were first written on branch `claude/spiderx-m55-keyboard-walking` (M5.5 keyboard walking, stacked on the M6.1-A branch `claude/stoic-shannon-ur2mes` @ `41fc10f` (draft PR #17, with the focused-review corrections), on the unmerged M6.1 branch `claude/spiderx-m61-trot-replay` @ `6a7f1f0`, from `main` @ `77fd171`). The M5.5 pull request is deferred until M6.1-A is reviewed. Preserved reports: [`docs/evidence/`](docs/evidence/README.md).

**Steering while walking (Cloud, 2026-12-24; opt-in `steering:=true`). SIMULATION ONLY: no hardware, no human operation. The M5.5 gate stays `False` on every pushed commit; runs C and D and two aborted attempts ran from local enabling branches that were never pushed, and the clone was restored to the disabled state and verified after each.** Results: [`docs/M7_M9_SIMULATION_RESULTS.md`](docs/M7_M9_SIMULATION_RESULTS.md) §6; evidence: [`docs/evidence/m7/`](docs/evidence/m7/README.md); video: [`media/m55_steering/`](media/m55_steering/README.md).
- **Run C.** SpiderX walked an S of nine cycles along curves of 0.6 m and 0.3 m radius, to both sides
  and once backwards. It stayed within 1.3 mm and 0.0098 rad of the plan, without feedback.
- **Run D.** Nav2 drove it to three goals and steered while walking. All three were reported
  SUCCEEDED; by ground truth the robot was 7.9, 8.9 and 6.4 cm from them (tolerance 8 cm).
- **Aborted attempts.** The run script failed twice before the first step; both faults are fixed and
  tested offline.
- **Limits.** Four curves at 2.1–2.3 mm/s, one run each. The keyboard teleop still rejects turning keys.

**M7–M9 in simulation (Cloud, 2026-12-16): turning, odometry, SLAM, AMCL and Nav2. SIMULATION ONLY: no hardware, no human operation. The M5.5 gate stays `False` on every pushed commit; the live runs (A, B and an aborted first attempt at B) ran from local enabling branches that were never pushed, and the clone was restored to the disabled state and verified after each.** Results: [`docs/M7_M9_SIMULATION_RESULTS.md`](docs/M7_M9_SIMULATION_RESULTS.md); evidence: [`docs/evidence/m7/`](docs/evidence/m7/README.md); video: [`media/m9_nav2/`](media/m9_nav2/README.md).
- **Turning (M5.5 extension, opt-in `--turning`).** In-place turning about the foot centroid at
  0.1/0.2/0.3 rad per cycle. In physics, each 0.3 rad cycle turned +0.2976 to +0.2977 rad (left)
  or −0.2974 to −0.2975 rad (right), over 10 cycles in two runs. The keyboard teleop still rejects turning keys.
- **M7 odometry (run A).** The leg odometry (forward kinematics of the measured joint angles)
  and an EKF fusing it with the simulated IMU's yaw rate track ground truth. After 0.436 m and
  1.83 rad of turning, the EKF's final error was 2.4 mm and 0.0007 rad. `base_footprint` is a
  REP-103 frame (`navigation:=true` only).
- **M8 SLAM and AMCL.**
  - **SLAM (run A).** slam_toolbox mapped `spiderx_fortress.sdf` while the robot walked and turned;
    96 % of the occupied cells lie within 5 cm of a real surface.
  - **AMCL (run B)** localized on that map: within 4.5 mm while walking, and up to 31 mm after a
    turn in place.
- **M9 Nav2 (run B).** Nav2 (NavFn + Regulated Pure Pursuit at the gait's speeds, through a
  command adapter) drove the robot to two goals 0.25 m apart and reported both **SUCCEEDED**.
  - **The tolerance** is 0.08 m, and heading is not enforced.
  - **By ground truth** the robot was 7.6 cm from goal 1 and 9.1 cm from goal 2. Goal 2 counts as
    reached only by Nav2's own estimate.
- **Limits.**
  - **Speed.** 2.3 mm/s walking and 0.013 rad/s turning.
  - **Steering.** In these runs the gait could not steer while it walked (added on 2026-12-24, above).
  - **Simulation.** The IMU has no bias, and the servos are idealized.
  - **Runs.** One run each.
  - **Builds.** The live builds were incremental.

**M5.5 keyboard walking: implemented; SHADOW mode in every pushed build; Cloud-verified offline, with mocks, on isolated domains and in the authorized S2/S3/S4a/S4b/S4c Gazebo runs below; the new gate `M55_LOCOMOTION_DISPATCH_ENABLED` is `False`; the phase-1 shadow session ran in Cloud on 2026-10-13: nothing was sent; 10 of 13 checks passed as written, 1.7 failed on a wall-time bound; S0b fixed both findings (windowed rate rule; 1.7 in sim time, re-scored PASS); S2 fixed-base validation accepted retrospectively under criteria revision r1. S3 bounded level-0 free-base crawl accepted retrospectively under criteria revision S3-r1: six scripted level-0 forward cycles, about 0.1201 m, on 2026-11-01, with the frozen verdict INCONCLUSIVE (A3 UNMEASURED) preserved. S4a level-0 reverse-and-return validation passed in simulation using automated input through the keyboard-teleop path: one reverse cycle (−19.992 mm) and one return cycle (+20.024 mm), then a planned estop. 19 goals and 1 cancel; scorer A1–A8 PASS; 2026-11-01. S4b level-0 release, boundary reversal, home and lease-loss validation passed in simulation using automated keyboard-path input. 12 successful goals and zero cancels, with post-lease DISARMED stillness measured over 10 s of sim; scorer B1–B11 PASS; 2026-11-02. S4c internal level 1 (40 mm stride, teleop label 2/3) passed one free-base forward/reverse simulation test: 18 goals succeeded, zero cancels, C1–C11 PASS. The run used incremental enabled and restore builds; a subsequent fresh disabled build and verification passed. Internal level 2 and S4d remain not authorized. The S4c level-1 run, and that statement, date from 2026-11-02. S4c internal level 2 (60 mm stride, teleop label 3/3) followed on 2026-11-03, separately authorized: forward +60.015 mm, reverse −59.959 mm; tracking feedback for all 18 goals, maximum error 0.00225 rad; the owner authorized its incremental enabled and restore builds before the attempt. S4c passed its separately authorized internal-level-1 and internal-level-2 free-base simulation tests, using automated input through the keyboard-teleop path. Each test completed one forward and one reverse cycle: 18 successful goals, zero cancels, and C1–C11 PASS. This does not complete full S4 acceptance or demonstrate human keyboard operation, hardware operation or unrestricted walking. On 2026-11-03, S4d remained unimplemented and not authorized. S4d-M at internal level 2 followed on 2026-11-11, after its own authorizations (the offline implementation, a fresh disabled build and full suite, and a shadow rehearsal on 2026-11-10): one free-base simulation acceptance attempt using automated keyboard-path input, 111 goals and zero cancels, M1–M16 PASS. It measured approximately 0.3 m forward and back (+0.30006 m and −0.29985 m; each leg's frozen band is 0.300 m ± 0.015 m), with tracking feedback for all 111 goals (maximum error 0.00225 rad). After the script and the recording had ended, the simulator server did not exit after SIGINT and was killed by SIGKILL from the `ign gazebo` launcher's escalation, so the shutdown was not graceful; the full restoration then verified the disabled state. S4d-E, the level-2 estop, followed the same day after its own authorizations: the offline preparation, a fresh disabled build and full suite, and a shadow rehearsal. It was one live simulation attempt. ONE goal was accepted by the real controller, and `x` followed one attributed real feedback sample. There was ONE cancel: response 0, result CANCELED. The node reached FAULTED on the request's node-clock instant. The controller reference stayed unchanged and the body held over 10 s of sim. `q` gave exactly the two reset-required disarm refusals. E1–E12 PASS. The cancel came about 0.04 s of sim after the goal started, before measurable motion (≤ 1.2e-10 rad). So the attempt shows the estop, cancel and hold path, not a moving body being stopped. Tracking rests on one feedback sample. The simulator server exited 0 on SIGINT, and the full restoration verified the disabled state. All eight live runs (S2, S3, S4a, S4b, S4c at levels 1 and 2, S4d-M and S4d-E) ran from local, never-pushed enabling branches; the gate is `False` on every pushed commit. Human keyboard operation, the rest of S4 (S4e; full S4 completion), a clean enabled build for the S4c runs, unrestricted walking, hardware and autonomous navigation remain unvalidated** ([M5.5](docs/M55_KEYBOARD_WALKING.md), [path to simulated walking](docs/PATH_TO_SIM_WALKING.md), [S4a evidence](docs/evidence/m55/s4a_live_20261101T153411Z/README.md), [S4b evidence](docs/evidence/m55/s4b_live_20261102T092327Z/README.md), [S4c level-1 evidence](docs/evidence/m55/s4c_l1_live_20261102T182303Z/README.md), [S4c restoration follow-up](docs/evidence/m55/s4c_l1_live_20261102T182303Z_restore_followup_20261102T185957Z/README.md), [S4c level-2 shadow](docs/evidence/m55/s4c_l2_shadow_20261103T094244Z/README.md), [S4c level-2 evidence](docs/evidence/m55/s4c_l2_live_20261103T111733Z/README.md), [S4d-M shadow](docs/evidence/m55/s4d_shadow_20261110T072920Z/README.md), [S4d-M evidence](docs/evidence/m55/s4d_live_20261111T052817Z/README.md), [S4d-M shutdown postmortem](docs/evidence/m55/s4d_live_20261111T052817Z_shutdown_postmortem_20261111T101720Z/README.md), [S4d-E shadow](docs/evidence/m55/s4d_e_shadow_20261111T104429Z/README.md), [S4d-E evidence](docs/evidence/m55/s4d_e_live_20261111T113831Z/README.md)).
- **Gait.** A statically stable free-base crawl with body shift (not a trot: two-foot support has no static margin, and nothing here shows dynamic stability):
  - 3 validated speed levels: 20/40/60 mm strides, 1.06/1.90/2.34 mm/s;
  - a quasi-static margin of at least 19.4 mm (the requirement is 15 mm);
  - joint speeds of at most 0.225 rad/s (development bound 0.25).
- **Locomotion.**
  - **Dispatch:** one validated phase per goal, fingerprinted, with continuity checks and a lead-in.
  - **States:** DISARMED, READY, STARTING, WALKING, STOPPING and FAULTED.
  - **Safety behaviour:**
    - a 0.5 s command lease (stop, then disarm; never a silent re-arm);
    - a controlled stop with a stop latch;
    - an emergency stop that cancels once and holds;
    - a fresh `reset` + `arm` after any fault;
    - graph checks for a single command owner.
- **Operator.** `/cmd_vel` forward/reverse only (lateral and yaw are rejected explicitly) and the keyboard teleop `m55_teleop_keyboard`.
- **Bench.** The free-base launch `fortress_m55_walking.launch.py` (posture-hold bench + node, shadow).
- **Focused Cloud review** ([§16](docs/M55_KEYBOARD_WALKING.md#16-focused-cloud-review-after-2857d50-findings-corrections-timing)). Corrected:
  - the phase watchdog now runs on **sim** time; it used wall time, which would have faulted
    every long phase at the owner's real-time factor of about 0.2;
  - post-result feedback must be newer by its stamp, not just received later;
  - clock anomalies;
  - re-arm now refuses ambiguous or unverified mid-cycle postures;
  - fresh graph snapshots at arm;
  - M6.1 readiness now refuses a visible competing commander.

  The section also has a stop-timing table (wall versus sim time). The reports are preserved in
  `docs/evidence/`.
- **Pending (local, each needs approval):**
  - phase 1, the shadow keyboard session;
  - phases 2–4, a fixed-base crawl, a bounded free-base crawl and keyboard walking, which need a separate enabling change.

**M6.1 protected trot replay and M6.1-A fixed base: implemented; Cloud-verified offline, with mocks, on isolated domains and in launch-only Cloud Gazebo observations; both live gates `False` on every pushed commit. The one authorized Cloud attempt at the fixed-base cycle (2026-10-12) was refused before dispatch: 0 goals ([Cloud report §11](docs/M61A_CLOUD_VERIFICATION.md)). The refusal was reproduced read-only and fixed at `61f3ffc` (bounded action-server discovery before readiness); the read-only rehearsal on the disabled build was READY in 8 of 8 trials (§12). A second authorized cycle (§13) sent 1 goal: it was accepted and then cancelled by the client's tracking check (TRACKING_FAILED, 1 cancel). The cause is a client reference-timing defect, since the joints tracked within 0.0108 rad from acceptance; the cycle is not passed. The defect is fixed on the M6.1 side at `b0d8e75`: the reference is timed from goal acceptance, a `time_from_start = 0` fallback is recorded, and no threshold changed. A read-only probe on the disabled build drove the live streams through the tracking path with no goal: PASS (§14). A third authorized cycle then PASSED (§15): 1 goal, 0 cancels, `SUCCEEDED`, max in-flight error 0.0085 rad, E1–E11 all PASS. The body was welded, so this shows trajectory execution and tracking on a fixed base, not walking. Cleanup ended DISABLED AND VERIFIED; the gates stay `False`.**
- **M6.1** (`6a7f1f0`, [notes](docs/M61_IMPLEMENTATION_NOTES.md)):
  - the one approved trot cycle: 2 cm step, 6 mm lift, 4.0 s;
  - `content_sha256 94a492c4…`, `trajectory_id 241760e7dfd5ef12`, fingerprint `9dba1a17…`;
  - gates G1–G7 plus pose freshness, a mock CLI and a hard-disabled `--live`.
- **M6.1-A** ([implementation](docs/M61A_FIXED_BASE_IMPLEMENTATION.md), [design](docs/M61A_FIXED_BASE_POSE_OBSERVABILITY_DESIGN.md)):
  - a fixed-base wrapper (Approach B: a world → `dummy_link` weld at a **provisional 0.125 m**, with an identity spawn) and a dedicated launch `fortress_m61a_fixed_base.launch.py`;
  - full frame composition `T_world_body = T_world_model · T_model_body`, checked against sdformat output;
  - an offline collision clearance analysis: every reachable configuration stays ≥ 15.9 mm above the ground (guaranteed bound); 0.075 m was rejected (−34 mm);
  - pose, frame, spawn and attachment checks, plus a new gate **G8 (attachment)**;
  - a read-only observer/preflight `m61a_observe_fixed_base`;
  - M6.1 readiness requires the verified fixed base.
- **Unchanged:** both trajectory identities (M6.0-D `44f0a7ad52e5c330`, M6.1 `241760e7dfd5ef12`), the free-base model and every existing launch.
- **Pending (local, each needs approval):**
  - phase 1, the launch-only fixed-base observation, which decides the provisional tolerances and height;
  - phase 2, one fixed-base cycle. It was attempted once in Cloud on 2026-10-12 and refused before dispatch (`action_server_missing`, most likely a discovery false negative). The readiness fix is in (`61f3ffc`). The second authorized cycle (§13) failed on a client tracking-reference defect: 1 goal, 1 cancel. A reference fix and a new authorization are needed.

  Free-base walking and keyboard teleoperation are **not** demonstrated.


**M6.0-D implementation cloud + local verified in offline/mock/isolated-domain testing; live dispatch remains hard-disabled and local live playback remains pending separate approval.** Merged into `main` (`e65c213`).
- **Local verification passed** on the owner's Ubuntu PC at `412eb45`, in offline/mock/isolated-domain modes only:
  - clean build, then 1116 tests with 0 failures and 180 M6.0-D tests passing;
  - the same trajectory ID and goal fingerprint as the cloud;
  - dry-run and six mock reports byte-identical to the cloud SHA-256 values;
  - `--live` refused with exit 3;
  - the M1–M4 and Fortress static validators pass;
  - no live graph, goal or Gazebo was used. See [results §12](docs/M6D_LIVE_PLAYBACK_RESULTS.md#12-local-verification-passed-owners-ubuntu-pc-local-result).
- **What it is.** The code path that would send exactly **one** approved goal, neutral → `crouch_10mm` → neutral (3 points at 3/6/9 s, ≤ 0.1223 rad, 0.05 rad tolerances, goal velocity tolerance 0.05 rad/s), with a goal fingerprint, same-process readiness (≤ 10 s, `compatible`/`warning`/`incompatible`), a typed confirmation word, one cancel then hold, and no retry, no automatic return and no second goal.
- **Cloud results.** 1116 tests, 0 failures, 0 skipped; 180 M6.0-D tests, including the fingerprint and state-machine mutation suites and rclpy tests against an in-process action test double on an isolated, non-default, localhost-only ROS domain; dry-run and six mock reports byte-identical across two runs; M1–M4 and Fortress static validators pass.
- **Live dispatch is hard-disabled** (`LIVE_DISPATCH_ENABLED = False`; `--live` exits 3 before importing `rclpy`). No trajectory goal was sent to a live controller; no Gazebo playback, movement, contact, balance, walking, navigation or hardware operation occurred. A separate owner approval and enabling change are required before any local live goal.
- See the [M6.0-D results](docs/M6D_LIVE_PLAYBACK_RESULTS.md), [guide](docs/SPIDERX_M6D_LIVE_PLAYBACK_GUIDE.md) and [plan](docs/M6D_LIVE_PLAYBACK_PLAN.md).
- **Live-enabling design (draft PR #16, dispatch still disabled).**
  - The gated `--live` wiring is implemented behind `m6_live_contract.LIVE_DISPATCH_ENABLED`, which is still `False`.
  - It is tested offline, with mocks and on an isolated test domain only.
  - Corrective batches from the PR #16 read-only review cover:
    - live evidence reserved before ROS and never overwritten;
    - failure-safe single cancel and truthful dispatch uncertainty;
    - freshness re-checked at the send;
    - a Ctrl+C-responsive confirmation prompt;
    - an isolated end-to-end success path against a fake controller stack.
  - Controller hold after a cancel is intended (D15), not proven by any test. One goal is enforced per session and process, not across processes.
  - The later enabling commit is exactly two lines and needs a separate owner approval. Local live playback remains pending.
  - No live goal has been sent. See the [live-enabling design](docs/M6D_LIVE_ENABLING_DESIGN.md) §8.

**M6.0-B is merged into `main` (`9885057`).** The notes below describe the M6.0/M6.0-B state.


**M6.0-B graph-mode read-only preflight passed locally; M6.0-D local live playback remains pending.** M6.0 was already cloud + local offline/mock verified and is merged into `main` (`f5a7252`).
- **M6.0-B (local GUI, owner's Ubuntu PC, `b64217d`).**
  - **Result:** verdict READY, `failure_codes: []`; all five zero-command evidence tiers passed; manual installed-stack classification `warning`, because 8 local packages are newer than the cloud references; clean Ctrl+C shutdown with no leftovers and no retry.
  - **Observed:** the controller manager, both controllers active, one FollowJointTrajectory action server, and one fresh 12-joint `/joint_states` publisher.
  - **Observation only:** no goal, cancel, command, controller switch or parameter change was sent by the preflight. It does **not** show goal acceptance, tracking, motion, contact, stability or locomotion.
  - See the [M6.0-B results](docs/M6_GRAPH_PREFLIGHT_RESULTS.md).
- **Local offline/mock verification passed** on the owner's Ubuntu PC at `f49a6e0`: clean build (8 packages), 932 tests with 0 failures, `trajectory_id 44f0a7ad52e5c330` identical to the cloud (portable provenance, `fd7a9de`), byte-identical offline outputs matching the cloud SHA-256 values, all 8 refusal cases exit 2, `--interface-only` with no node, and the M1–M4 static validators pass. (The installed stack was later classified `warning` by M6.0-B.)
- **What it is.** Safety layers for replaying **one** bounded trajectory, neutral → `crouch_10mm` → neutral, through the existing controller stack. It is a trajectory-execution and observability check only.
- **Implemented (cloud + local, 932 tests, 0 failures):**
  - an offline conversion and preflight with 32 machine-readable refusal codes (M6.0-A);
  - a single-goal action client tested only against a deterministic mock, including mutation tests (M6.0-C);
  - a live **read-only** preflight tool (M6.0-B). It is mock-tested; the cloud ran only its no-node `--interface-only` mode.
- **Three separate quantities:**
  - a 0.1223 rad maximum commanded displacement, for M6.0-D only (owner option (i));
  - a 0.05 rad tracking tolerance;
  - a 0.05 rad joint-limit soft margin.
- **Not done.** No valid or invalid trajectory was sent to a live controller. No Gazebo playback, contact, locomotion, walking, navigation or hardware operation. The owner-approved M6.0-D valid playback is pending (the M6.0-B graph-mode preflight was observation only). M6.1 is deferred.
- See the [M6 plan](docs/M6_GAIT_PLAYBACK_SAFETY_PLAN.md) §14, the [M6 results](docs/M6_TEST_RESULTS.md) and the [M6 playback guide](docs/SPIDERX_M6_PLAYBACK_GUIDE.md).
- **Naming (owner decision).** M6 is Gait playback safety: M6.0 is the safety implementation and M6.1 is future protected replay, not implemented. The former future "M6 – Odometry" is now **M7 – Odometry and state estimation (future work)**; SLAM, Nav2 and hardware move to M8, M9 and M10. See the [roadmap](docs/SPIDERX_DEVELOPMENT_ROADMAP.md).

**M5 is merged into `main` (`99c835a`).** The notes below describe its branch-time state.

**Cloud + local offline verification passed for the M5 offline evaluation study.** It is a draft PR and not merged. The local check ran two full studies on the owner's Ubuntu PC (exit 0, byte-identical between those two runs; not compared with the cloud outputs), with 700 tests passing. Offline model results only: no Gazebo or contact-dynamics, runtime, real-time or hardware validation.
- **What it is.** An offline, staged evaluation of gait configuration classes with the unchanged M4.5 evaluator. No Gazebo, no gait playback, no walking, no hardware.
- **Cloud results.**
  - 700 tests, 0 failures;
  - the Stage 0/1 gate passed (all 7 checks);
  - the full study (293 stage evaluations, 270 unique, plus 6 speed checks) ran twice with byte-identical artifacts;
  - the six M4.5 baselines and the negative controls (wave, tripod_crawl) were reproduced;
  - pace/trot static support is N/A (never zero);
  - pre-registered hypotheses H1–H3 are supported (model predictions only);
  - the M1–M4 static validators pass.
- **Finding fixed in M4.5.** The gate found a floating-point phase-boundary round-off in `gait_phase`, which made wave's support fractions 0.6 + 1/n. The owner approved fixing it (`ece1e23`); every M4.5 pin is unchanged. See the erratum in [M4.5 results](docs/M4_5_TEST_RESULTS.md).
- **Limits.** Offline model metrics only. Static support is an approximation, K is a model-derived joint-rate-per-distance indicator, 0.5 rad/s is a provisional screening flag, and the motion proxies are not energy.
- **Naming.** The former "M5 `/cmd_vel` bridge" is now **M5.5: Command-velocity bridge**. It is future work: not implemented and not scheduled.
- See the [M5 evaluation plan](docs/M5_EVALUATION_PLAN.md).

**M4.5 (offline multi-gait configuration and trajectory validation) was verified in the cloud and locally** by the owner on Ubuntu (`4a6553c`). M4.5 is merged into main at merge commit `3db1aec` and is cloud + locally verified.
- **What it is.** OFFLINE kinematic analysis: no Gazebo gait playback, no walking, no hardware.
- **Six YAML gaits** are evaluated through the unchanged M3/M4 IK: wave, tripod_crawl, ripple, amble, pace and trot.
- **Checks.** IK feasibility, joint-limit, singularity and continuity margins, a quasi-static stability **approximation**, joint speed against the 0.5 rad/s **placeholder**, and heuristic energy **proxies**.
- **Output.** Deterministic CSV, JSON and PNG under `log/m4_5_gait_analysis/`.
- **Reported results.** All six gaits are kinematically feasible.
  - wave and tripod_crawl **FAIL** static stability, because the URDF COM is ≈ 5.8 mm behind the foot centre.
  - wave also exceeds the joint-speed placeholder (0.541 rad/s).
  - ripple, amble, pace and trot PASS their kinematic checks. That is **not** a stability or walking claim.
- **Cloud test results.** 556 tests, 0 failures; the M1–M4 static validators pass; no URDF, launch, controller or simulation file changed.
- **Local test results.**
  - build: 8 packages in 11.2 s, no warnings;
  - 556 tests, 0 errors, 0 failures, 0 skipped;
  - two full analysis runs, each exit 0, gave 40 byte-identical files with the same verdicts and metrics as the cloud;
  - the M1–M4 static validators passed;
  - no Gazebo was started and no hardware was touched.
- **Limits.** Offline only. Stability is a quasi-static approximation, energy values are heuristic proxies and the joint-speed reference is a placeholder. Masses are CAD placeholders.
- See the [M4.5 results](docs/M4_5_TEST_RESULTS.md) and the [gait framework guide](docs/SPIDERX_GAIT_FRAMEWORK.md).

**M4.1 (controller start-up robustness) was verified in the cloud and locally** by the owner on Ubuntu (`35b83b5`) and merged into `main` (`c4a993c`).
- **Ordering.** `leg_trajectory_controller` now starts only after the `joint_state_broadcaster` spawner exited with code 0.
- **Failure.** A failed broadcaster spawner logs one error line (`joint_state_broadcaster startup failed; leg_trajectory_controller was not started; press Ctrl+C and relaunch.`) and nothing else is started.
- **Shutdown.** Nothing is started during Ctrl+C.
- **Cloud results.**
  - 385 tests, 0 failures;
  - a forced broadcaster failure never loaded the trajectory controller;
  - Ctrl+C during start-up left nothing behind;
  - the M4, M3, M2, M1 and Fortress runtime regressions passed.
- **Local results.**
  - clean build of 8 packages in 9.45 s;
  - 385 tests, 0 errors, 0 failures, 0 skipped;
  - the trajectory spawner started 4 ms after the broadcaster spawner exited 0, and the broadcaster activated in 0.59 s;
  - a forced broadcaster failure logged exactly one error line and never loaded the trajectory controller;
  - Ctrl+C during start-up left no orphaned Gazebo server or GUI;
  - the M4, M3, M2, M1 and Fortress validators all passed;
  - no environment hangs and no leftover processes.

  See the [M4.1 results](docs/M4_1_TEST_RESULTS.md). This fixes start-up ordering and robustness only; it adds no gait or walking.

**M4 was verified locally** by the owner on Ubuntu (`fd777fe`): clean build (8 packages), 311 tests with 0 failures, and `validate_m4_all_leg_ik.sh` static and `--runtime` passed. All three M4 outcome lines were verified. The M3, M2, M1 and Fortress runtime regressions passed. At that time the controller-spawner start-up race was unfixed; it did not occur in 5 local launches. M4.1 (above) addresses it.

**M3 was verified locally** by the owner on Ubuntu: build (8 packages), 172 tests with 0 failures, and `validate_m3_kinematics.sh` static and `--runtime` all passed. FK matched TF (≤ 5.4e-11 m) and Gazebo (≤ 6.2e-12 m); all 5 IK targets were reached and returned; both negative targets were rejected with 0 goals sent. The M2, M1 and Fortress regressions passed.

**M2 was verified locally** by the owner on Ubuntu 22.04: every step of the M2 test sequence passed, including `run_posture_hold_test.py`, `validate_m2_posture.sh --runtime` and the M1 and passive runtime regressions.

**M1 was verified locally** by the owner on Ubuntu 22.04: all 26 steps of the M1 test sequence passed, including `validate_m1_control.sh --runtime` and `validate_fortress.sh --runtime`.

The architecture branch was verified **locally** by the owner: 8 packages built, `validate_fortress.sh` and `--runtime` passed, 6 `colcon test` results, `read_lidar` and `read_joint_states` working.

| Status | Meaning |
|---|---|
| ✅ **Verified** | Implemented and tested. "Local" means on the owner's Ubuntu 22.04 PC; "cloud" means on Fortress 6.16 in a headless cloud VM |
| 🟡 **Configured but blocked** | Configuration and launch files exist and load in the real ROS nodes, but the feature cannot work until a missing prerequisite exists |
| ⚪ **Future work** | Not implemented |

## Simulation and description

| Feature | Status | Evidence / blocker |
|---|---|---|
| Build (`colcon build --symlink-install`), 8 packages | ✅ Verified (local + cloud) | 8 packages; locally on the owner's Ubuntu 22.04 PC (M1 and M2 branches) |
| Gazebo Fortress simulation (`spiderx_bringup fortress.launch.py`) | ✅ Verified (local + cloud) | Robot spawns in `spiderx_fortress.sdf` |
| URDF / xacro, audited CAD model | ✅ Verified | `docs/SPIDERX_URDF_AUDIT.md`, `check_urdf`, sdformat |
| TF (`/tf`, `/tf_static`, `robot_state_publisher`) | ✅ Verified (local + cloud) | `base_link → lidar_link` = (0.051, −0.045, 0.141) |
| Simulated 2D lidar → `/scan` (`lidar_link`) | ✅ Verified (local + cloud) | Wall ranges within ±8 mm of the world geometry |
| `/joint_states` from Gazebo (12 joints) | ✅ Verified (local + cloud) | `validate_fortress.sh --runtime` |
| `/clock` | ✅ Verified (local + cloud) | |
| RViz view (`rviz:=true`) | ✅ Verified (cloud) | Global Status OK |
| `validate_fortress.sh` static checks | ✅ Verified (local: previous version; cloud: current version) | |
| `validate_fortress.sh --runtime` | ✅ Verified (local + cloud) | Passive-path regression during M1 |
| `spiderx_scripts read_lidar`, `read_joint_states` | ✅ Verified (cloud, against the live simulation) | |
| Controller config vs URDF (`validate_controller_config`) | ✅ Verified (cloud) | Plus 3 unit tests |
| Passive physics (legs fold to their joint limits, stable rest) | ✅ Verified (local + cloud) | Expected: no actuation |
| Real-time factor on the owner's PC ≈ 21–25 % | ⚠️ Open question | Check the GPU renderer (`glxinfo -B`) |
| `headless:=true` (EGL) | ⚪ Untested | The cloud ogre-next build lacks EGL |

## Control and locomotion

| Feature | Status | Evidence / blocker |
|---|---|---|
| Leg / joint groups, chain order, soft limits | ✅ Verified against the URDF | `spiderx_controller/config/spiderx_legs.yaml` |
| Named pose `cad_neutral` | ✅ Reached by joint position control (local + cloud) | 12-joint trajectory, max error 0.0000 rad (`test_neutral_pose.py`). **Not** a standing controller |
| M2 CAD neutral posture hold (simulation only) | ✅ **Simulation posture hold verified** (local + cloud) | `run_posture_hold_test.py`: 10 s hold (simulation time); 3 runs; body height min 0.05448 m; \|roll\|, \|pitch\| ≤ 0.00022 rad; max joint error ≤ 0.00028 rad. Idealised by the 100 N·m placeholder effort; foot contact **not measured**. [M2 results](docs/M2_TEST_RESULTS.md), [limitations](docs/M2_SIMULATION_LIMITATIONS.md). **Not** balance, walking, IK or hardware validation |
| ros2_control controllers (`joint_state_broadcaster`, `leg_trajectory_controller`) | ✅ Verified active (local + cloud) | `fortress_control.launch.py`; [M1 results](docs/M1_TEST_RESULTS.md) |
| Controller start-up order and failure handling (M4.1, simulation only) | ✅ Verified (cloud + local) | `controller.launch.py`: the trajectory spawner starts only after the broadcaster spawner exits 0; one error line on failure; nothing starts during Ctrl+C; `--switch-timeout 60`, `--service-call-timeout 75`. A forced broadcaster failure (0.001 s switch timeout) never loaded the trajectory controller. [M4.1 results](docs/M4_1_TEST_RESULTS.md) |
| Joint position control in Fortress (`gz_ros2_control` 0.7.x, 12 joints) | ✅ Verified (local + cloud) | `lf_hip` → +0.2 rad and back, error 0.0000; invalid joints and out-of-limit targets refused. Tracking is idealised by the 100 N·m placeholder effort limit |
| Balance / standing controller (body feedback) | ⚪ Future work | Not scheduled. M1/M2 only hold joint angles; there is no balance feedback, IMU or disturbance test |
| Single-leg forward kinematics (front-left, simulation only) | ✅ **Single-leg FK verified against the current URDF/TF/Gazebo model** (local + cloud) | `leg_kinematics.py` (URDF-derived chain; derived foot tip). FK vs TF ≤ 5.4e-11 m / 3.5e-10 rad and vs Gazebo ≤ 3.0e-11 m / 1.0e-10 rad, at CAD neutral and 5 IK configurations. [M3 results](docs/M3_TEST_RESULTS.md) |
| Single-leg inverse kinematics (front-left, simulation only) | ✅ **Single-leg IK verified for documented reachable, joint-safe simulation targets** (local + cloud) | Analytic IK. 5 lifted targets reached within ≤ 1.1e-10 m and returned; unreachable and out-of-limit targets refused with 0 goals sent. Idealised by the 100 N·m placeholder joints. **Not** walking, balance or hardware validation. [Limitations](docs/M3_SIMULATION_LIMITATIONS.md) |
| All-leg forward kinematics (simulation only) | ✅ **All-leg forward kinematics verified for the current URDF/TF/Gazebo model** (cloud + local) | Opt-in `allow_all_legs` in `leg_kinematics.py` (M3 default unchanged). FK vs TF ≤ 3.4e-11 m and vs Gazebo ≤ 1.2e-7 m on all four feet. [M4 results](docs/M4_TEST_RESULTS.md) |
| All-leg inverse kinematics (simulation only) | ✅ **All-leg inverse kinematics verified for documented, joint-safe, simulation-only static poses** (cloud + local) | 3 poses: `neutral_stance`, `crouch_10mm`, `lift_lf_15mm`. Foot tips ≤ 1.2e-10 m from target; negative poses refused and never commanded |
| Static multi-leg pose hold via IK (simulation only) | ✅ **Static multi-leg pose hold via IK validated in Gazebo** (cloud + local) | 5 s holds; \|roll\|, \|pitch\| ≤ 2.8e-5 rad; body height within 0.05 mm of the geometric expectation. **Not** walking, gait, balance or hardware validation; contact not measured |
| Offline gait configuration and trajectory validation (M4.5) | ✅ Verified (offline; cloud + local) | `m4_5_gait_analysis`: 6 YAML gaits checked against the URDF-derived IK, joint limits, a static-stability **approximation** and the joint-speed **placeholder**. wave and tripod_crawl FAIL static stability (reported, not tuned). [M4.5 results](docs/M4_5_TEST_RESULTS.md). **Not** walking, not a validated gait, not hardware |
| M6.0 gait-playback safety layers (one bounded crouch trajectory) | 🟡 Implemented; cloud + local offline/mock verified; M6.0-B graph-mode read-only preflight passed locally; M6.0-D valid playback pending | `m6_offline_preflight` (offline conversion + preflight), `m6_action_client` (single goal, mock-tested only), `m6_live_preflight` (read-only; sends no goal). No goal has been sent to a live controller; M6.0-D needs owner approval. [M6 results](docs/M6_TEST_RESULTS.md), [guide](docs/SPIDERX_M6_PLAYBACK_GUIDE.md). **Not** gait playback or walking |
| M6.1 protected one-cycle trot replay (fixed base) | 🟡 Implemented; Cloud offline/mock/isolated verified; live hard-disabled | `m6_gait_replay.py --dry-run / --mock`; [notes](docs/M61_IMPLEMENTATION_NOTES.md). No goal has been sent. The one authorized Cloud attempt (2026-10-12) was refused before dispatch ([Cloud report §11](docs/M61A_CLOUD_VERIFICATION.md)); readiness fixed at `61f3ffc` and rehearsed without motion (§12) |
| M6.1-A fixed-base simulation + body-pose observability | 🟡 Implemented; Cloud offline/mock/isolated verified; launch-only Cloud Gazebo observations ([Cloud report](docs/M61A_CLOUD_VERIFICATION.md)); **not run on the owner PC** | `fortress_m61a_fixed_base.launch.py`, `m61a_observe_fixed_base`, `m61a_clearance`; provisional mount 0.125 m; [implementation](docs/M61A_FIXED_BASE_IMPLEMENTATION.md) |
| Gait playback / walking in simulation | 🟡 Bounded crawl only | S3 bounded level-0 free-base crawl accepted retrospectively under criteria revision S3-r1: six scripted cycles, ≈ 0.1201 m, 2026-11-01 ([adoption record](docs/evidence/m55/s3_free_base_20261101T115002Z_adoption_s3r1/README.md); frozen verdict INCONCLUSIVE in the [run evidence](docs/evidence/m55/s3_free_base_20261101T115002Z/README.md)). Simulation only; idealized actuator model. S4a level-0 reverse-and-return validation passed in simulation using automated input through the keyboard-teleop path (reverse −19.992 mm, return +20.024 mm; [evidence](docs/evidence/m55/s4a_live_20261101T153411Z/README.md)). S4b level-0 release, boundary reversal, home and lease-loss validation passed in simulation using automated keyboard-path input (12 goals, zero cancels; [evidence](docs/evidence/m55/s4b_live_20261102T092327Z/README.md)). S4c internal level 1 (40 mm stride, teleop label 2/3) passed one free-base forward/reverse simulation test (18 goals, zero cancels, C1–C11 PASS; incremental enabled and restore builds; [evidence](docs/evidence/m55/s4c_l1_live_20261102T182303Z/README.md), [restoration follow-up](docs/evidence/m55/s4c_l1_live_20261102T182303Z_restore_followup_20261102T185957Z/README.md)). S4c internal level 2 (60 mm stride, teleop label 3/3) passed one free-base forward/reverse simulation test (+60.015 mm, −59.959 mm; 18 goals, zero cancels, C1–C11 PASS; tracking feedback for all 18 goals, maximum error 0.00225 rad; owner-authorized incremental enabled and restore builds; [shadow rehearsal](docs/evidence/m55/s4c_l2_shadow_20261103T094244Z/README.md), [evidence](docs/evidence/m55/s4c_l2_live_20261103T111733Z/README.md)). S4d-M at internal level 2 passed one free-base simulation acceptance attempt using automated keyboard-path input (approximately 0.3 m forward and back: +0.30006 m, −0.29985 m; 111 goals, zero cancels; M1–M16 PASS; 2026-11-11; [evidence](docs/evidence/m55/s4d_live_20261111T052817Z/README.md)). S4d-E, the level-2 estop, passed one live simulation attempt on 2026-11-11 (E1–E12 PASS; the cancel came before measurable motion; [evidence](docs/evidence/m55/s4d_e_live_20261111T113831Z/README.md)). Full S4 (S4e) and human keyboard operation are not validated ([S4 plan](docs/S4_KEYBOARD_TELEOP_PLAN.md), [S4d plan](docs/S4D_ACCEPTANCE_PLAN.md)) |
| Offline evaluation study (M5) | ✅ Cloud + local offline verification passed | `m5_offline_evaluation`: staged study, Stage 0/1 gate, deterministic provenance-rich records. [M5 results](docs/M5_TEST_RESULTS.md), [guide](docs/SPIDERX_M5_EVALUATION_GUIDE.md). Offline model analysis only; **not** walking, dynamic stability, energy or hardware |
| Free-base crawl, locomotion state machine and `/cmd_vel` bridge (M5.5) | 🟡 Implemented; **dispatch hard-disabled in every pushed build**; S2 (fixed base) and S3 (free base, level 0, forward, scripted keys) each ran once in Cloud Gazebo from a local, never-pushed enabling branch; accepted retrospectively (r1, S3-r1); S4a (level 0, reverse and return, automated keys through the teleop path) ran once and passed; S4b (level 0, release, boundary reversal, home and lease loss, automated keyboard-path input) ran once and passed; S4c internal level 1 (40 mm stride, automated keyboard-path input) ran once and passed, with incremental enabled and restore builds; S4c internal level 2 (60 mm stride, automated keyboard-path input) ran once and passed, with owner-authorized incremental enabled and restore builds; S4d-M (internal level 2, about 0.3 m forward and back, automated keyboard-path input) ran once and passed on 2026-11-11, from a fresh enabled build in new bases; S4d-E (internal level 2, the estop: one goal, one cancel, then held) ran once and passed on 2026-11-11, from a fresh enabled build in new bases; S4e not run (offline tooling prepared 2026-11-19; nothing run) | `spiderx_locomotion` node (`m55_locomotion_node`), `m55_teleop_keyboard`, `m55_gait_feasibility`, `fortress_m55_walking.launch.py`; forward/reverse only, lateral/yaw rejected. [M5.5](docs/M55_KEYBOARD_WALKING.md) |
| Odometry (`/spiderx/leg_odometry`, EKF `odom → dummy_link`) | ✅ Verified **in simulation only** (Cloud, M7, 2026-12-16) | `m7_leg_odometry_node` + robot_localization `ekf.yaml` (leg odometry + simulated IMU yaw rate). Run A: EKF final error 2.4 mm and 0.0007 rad after 0.436 m and 1.83 rad; run B: 0.7 mm and 0.0016 rad. Ground truth is never an input. The IMU has no bias. [Results](docs/M7_M9_SIMULATION_RESULTS.md) |
| In-place turning (M5.5 extension, opt-in) | ✅ Verified **in simulation only** (Cloud, 2026-12-16), *provisional* | `--turning` / `turning:=true`: 0.1/0.2/0.3 rad per cycle; 10 cycles of 0.3 rad in two runs: +0.2976 to +0.2977 rad (left) and −0.2974 to −0.2975 rad (right) by ground truth. The keyboard teleop still rejects turning keys |

## Mapping, localization, navigation

| Feature | Status | Evidence / blocker |
|---|---|---|
| SLAM in simulation (`spiderx_bringup fortress_m8_slam.launch.py`, `slam_toolbox_sim.yaml`) | ✅ Verified **in simulation only** (Cloud, M8 run A, 2026-12-16) | Mapped `spiderx_fortress.sdf` while walking and turning: 96 % of occupied cells within 5 cm of a real surface; SLAM pose error 8.6 mm at the end |
| AMCL in simulation (`fortress_m9_navigation.launch.py`, `amcl_sim.yaml`) | ✅ Verified **in simulation only** (Cloud, M8 run B, 2026-12-16) | On run A's map: within 4.5 mm while walking, up to 31 mm after a turn in place, 22.5 mm at the end |
| Nav2 in simulation (`fortress_m9_navigation.launch.py`, `nav2_sim.yaml`, command adapter) | ✅ **Simulation only** (Cloud, M9 run B, 2026-12-16) | Two goals 0.25 m apart, both SUCCEEDED by Nav2 (tolerance 0.08 m, heading not enforced); by ground truth 7.6 cm and 9.1 cm from them. [Video](media/m9_nav2/README.md) |
| SLAM Toolbox for hardware (`spiderx_mapping slam.launch.py`) | 🟡 Configured; hardware placeholder (M10) | Nodes start and parameters load (cloud). Simulation uses the launch above |
| EKF (`spiderx_localization local_localization.launch.py`) | 🟡 Configured for hardware (M10) | The simulation launches run the same `ekf.yaml`; on hardware the IMU and actuator feedback do not exist yet |
| AMCL + map server for hardware (`global_localization.launch.py`) | 🟡 Configured; hardware placeholder (M10) | Configures and activates with a test map (cloud) |
| Nav2 for hardware (`spiderx_navigation navigation.launch.py`) | 🟡 Configured; hardware placeholder (M10) | Hardware velocity limits are placeholders; simulation uses `nav2_sim.yaml` |
| Autonomous navigation | 🟡 **Simulation only**: short Nav2 goals, two without steering (M9 run B) and three with it (run D) | Not on hardware; no dynamic obstacles; goal 2 outside the 8 cm tolerance by ground truth in both runs |

## Hardware

| Feature | Status | Evidence / blocker |
|---|---|---|
| RPLidar A1 launch (`spiderx_firmware lidar.launch.py`, `real_robot.launch.py`) | 🟡 Configured | Parses; the driver fails without a device, as expected. Not yet run with the real sensor |
| Servo bridge (`spiderx_firmware/ServoSystem`) | 🟡 **Virtual servos only** | Limits, faults and restart rule tested in the real ros2_control stack without a robot or simulator ([guide](docs/SPIDERX_SERVO_BRIDGE.md), [evidence](docs/evidence/m10/README.md)). Never run on hardware |
| Knee drive | ⚪ Open | The CAD places the knee servo 113 mm from the knee with no rod between them ([details](docs/SPIDERX_SERVO_BRIDGE.md#the-knee-drive-is-open)). The simulation turns the knee joint directly |
| Physical servo driver and calibration | ⚪ Future work | Blocked: servo model, controller board and onboard computer unknown. Template: `spiderx_firmware/config/actuator_interface_template.yaml` |
| IMU | ⚪ Future work | Template only. No `imu_link` in the URDF |
| Embedded computer setup | ⚪ Future work | `docs/SPIDERX_HARDWARE_INTERFACE.md` |
| Microcontroller firmware | ⚪ Future work | None exists in this repository |
