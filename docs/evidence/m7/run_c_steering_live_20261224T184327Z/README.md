# Run C: steering while walking, live, 2026-12-24 (Cloud simulation, dispatch enabled on a local branch)

**Result: complete, driver exit 0. SpiderX walked along curves in Gazebo Fortress. This holds for
the simulation scope only.**
- **What ran.** An S-shaped plan of nine gait cycles, commanded on `/cmd_vel` by a script: gentle
  left ×1, tight left ×2, tight right ×3, gentle right ×1, straight ×1, and one cycle backwards
  along the gentle left curve.
- **Every curve cycle** moved the robot 59.1 to 59.9 mm and turned it within 0.0030 rad of the
  planned 0.1 or 0.2 rad, by Gazebo's ground truth.
- **The whole path** was walked open loop. After each cycle, `base_footprint` was within
  **1.3 mm** and **0.0098 rad** of the plan made at the start.
- **Not claimed.** This is not hardware, not human operation, and not Nav2 (that is run D).

Two attempts came before this one. Both stopped before the first step, because of faults in the
run script: [attempt 1](../run_c_steering_attempt1_20261224T182458Z/README.md),
[attempt 2](../run_c_steering_attempt2_20261224T183312Z/README.md).

## Revision, enabling and build (`enabled/`, `restore/`)
- **Disabled base.** `d124bf060db6f7288e60fe92e0fea8500336a968`, the pushed head of
  `spiderx/m55-steering` at the time.
- **Enabling commit.** `3958e9b756baaac7759fe56a21e1f8a2e38ebc10` on
  `local/m55-steer-20261224T184314Z`, in the same local clone as runs A and B. It holds the same
  two-line change: the M5.5 gate and its test pin, each `False` to `True` (src diff SHA-256
  `757f07d2…`, identical to runs A and B). The branch was **never pushed**.
- **Build.** An incremental `--symlink-install` build (8 packages; `enabled/enabling_build.log.gz`).
  This is not a clean build.
- **Gates during the run** (`enabled/enabling_gates.txt`): M5.5 `True`, M6.1 `False`,
  M6.0-D `False`.
- **Libraries** (`run/logs/node_evidence.tar.gz`). The walking library `library.json` is
  `917fc4d7…5d8e` and the turning library is `e407bee1…96b4`, both as in runs A and B. The new
  curve library `arc_library.json` is `c0ec7caf…1b94`.
- **Restoration.** `scripts/m61_restore_and_verify_disabled.sh` ran after the run, keeping the
  enabling branch: **DISABLED AND VERIFIED** (`restore/restore_verify_20261224T190655Z.txt`).

## Command
The command ran in an `env -i` shell with ROS 2, the Gazebo overlay and the clone's installation
sourced:

```
scripts/m7/run_sim.sh --run RUN --launch fortress_m7_odometry.launch.py \
    --launch-arg steering:=true --launch-arg evidence_dir:=RUN/node -- \
    --mode drive --plan l1,L2,R3,r1,w1,l-1 --wall-cap-s 3600
```

`l`/`r` are the gentle curves (0.1 rad per 60 mm, radius 0.6 m) and `L`/`R` the tight ones (0.2 rad
per 60 mm, radius 0.3 m). A negative count walks backwards.

## Timeline (`run/driver/events.jsonl`, `run/logs/run_sim.log`)
- **Start-up.** Launch at 18:43:27Z. The node validates its ten gait templates before it reports,
  which took 403 s of wall time on this VM. The driver then waited until the node saw the
  controller, settled, and armed at boundary 0 (posture error 0.0000 rad) at simulation time 47.8 s.
- **Walk.** 47.9 s to 297.1 s of simulation time. Changes between two curves happen at the end of a
  cycle without a stop, and so do the changes between curve and straight walking.
- **End.** The node stopped READY at boundary 0 and was disarmed. The driver finished with exit 0
  at 1400 s of wall time, and the launch group was gone 2 s after SIGINT with no process left.
- **Counters.** 81 goals sent, 81 accepted, 81 succeeded; 8542 commands accepted, **no rejection, no
  fault**. After the arm, the tilt stayed ≤ 0.0101 rad and the body height within
  0.05438–0.05518 m.
- Gazebo ran at a real-time factor of about 0.29, with the GUI being recorded.

## Results (`score/score.json`, `scripts/m7/score_m7.py`; `score/path.png`, `scripts/m7/plot_path.py`)

**Per cycle**, in the frame of `base_footprint` at the start of the cycle, by ground truth. The
planned values are 59.9 mm / ±3.0 mm / ±0.1 rad (gentle) and 59.6 mm / ±6.0 mm / ±0.2 rad (tight).

| # | Cycle | Forward | Left | Turned | EKF: turned |
|---|---|---|---|---|---|
| 1 | gentle left | +59.9 mm | +2.9 mm | +0.1005 rad | +0.1003 rad |
| 2 | tight left | +59.2 mm | +5.5 mm | +0.1991 rad | +0.1990 rad |
| 3 | tight left | +59.1 mm | +5.7 mm | +0.1978 rad | +0.1988 rad |
| 4 | tight right | +59.8 mm | −5.4 mm | −0.2002 rad | −0.2005 rad |
| 5 | tight right | +59.7 mm | −5.6 mm | −0.2007 rad | −0.2001 rad |
| 6 | tight right | +59.6 mm | −5.3 mm | −0.2030 rad | −0.2031 rad |
| 7 | gentle right | +59.8 mm | −2.9 mm | −0.1021 rad | −0.1019 rad |
| 8 | straight | +59.9 mm | +0.1 mm | −0.0012 rad | −0.0013 rad |
| 9 | gentle left, backwards | −59.6 mm | +2.9 mm | −0.0984 rad | −0.0983 rad |

**Localization against ground truth**, aligned at the arm time (0.412 m net, 1.33 rad turned):

| Estimate | Final position error | Max position error | Final yaw error | Max yaw error |
|---|---|---|---|---|
| leg odometry (joint angles only) | 0.6 mm | 1.4 mm | 0.0093 rad | 0.0108 rad |
| EKF (leg odometry + IMU yaw rate) | 1.4 mm | 2.7 mm | 0.0011 rad | 0.0042 rad |

## Media (`media/`)
`gazebo_gui_start.png` and `gazebo_gui_end_of_run.png` are screenshots of the Gazebo GUI on the
virtual display. The recording of the same window is published as a timelapse in
[`media/m55_steering/`](../../../../media/m55_steering/README.md). `record.log` is the recording's
log.

## Limitations
- **Simulation only.** The idealized position servo of S2 (gain 1.0), flat ground, Gazebo contacts
  and a simulated IMU without bias.
- **One run**, nine cycles, on four curves (radius 0.3 m and 0.6 m, both sides).
- **Speed.** 2.1 to 2.3 mm/s, as for straight walking.
- **The ground truth** is Gazebo's. It is never an input to the odometry or the EKF.
- **Who operated.** A script drove the run (`scripts/m7/m7_run.py`); no person operated it. The
  keyboard teleop still rejects its turning keys.

## Files
`run/` is the output of `scripts/m7/collect_evidence.sh`, with its own `SHA256SUMS`. `SHA256SUMS`
here covers every file of this folder except itself.
