# Run D: Nav2 with steering, live, 2026-12-24 (Cloud simulation, dispatch enabled on a local branch)

**Result: complete, driver exit 0; Nav2 reported all three goals SUCCEEDED, and it steered SpiderX
while it walked. This holds for the simulation scope only.**
- **What ran.** The same stack, map and first two goals as [run B](../run_b_m9_live_20261216T100834Z/README.md),
  now with `steering:=true`, and a third goal that needs a change of direction.
- **Steering was used.** Six of the seven walking cycles after the turn in place followed a curve.
  From goal 2 to goal 3 the robot changed its heading by 0.66 rad (38°) without stopping to turn.
- **By ground truth,** `base_footprint` was **7.9 cm**, **8.9 cm** and **6.4 cm** from goals 1, 2 and 3
  when Nav2 reported success, against a goal tolerance of 8 cm.
- **Steering did not bring goal 2 inside the tolerance** (run B: 9.1 cm). Goal 2 is again reached
  only by Nav2's own estimate; the reason is below.
- **Not claimed.** This is not hardware and not human operation.

## Revision, enabling and build (`enabled/`, `restore/`)
- **Disabled base.** `d124bf060db6f7288e60fe92e0fea8500336a968`, as for
  [run C](../run_c_steering_live_20261224T184327Z/README.md).
- **Enabling commit.** `fff161f82e32f2a9a7e5716cf704ab06ea66677e` on
  `local/m55-steer-20261224T190809Z`, enabled afresh from the state restored after run C: the same
  two-line change as in runs A to C (src diff SHA-256 `757f07d2…`). **Never pushed.**
- **Build.** An incremental `--symlink-install` build, not a clean one.
- **Gates during the run**: M5.5 `True`, M6.1 `False`, M6.0-D `False`.
- **Libraries.** Walking `917fc4d7…`, turning `e407bee1…` and curves `c0ec7caf…`, as in run C.
- **Restoration.** `scripts/m61_restore_and_verify_disabled.sh`: **DISABLED AND VERIFIED**
  (`restore/restore_verify_20261224T194546Z.txt`).

## Command
In an `env -i` shell with ROS 2, the Gazebo overlay and the clone's installation sourced. RUN_A is
run A's folder:

```
scripts/m7/run_sim.sh --run RUN --launch fortress_m9_navigation.launch.py \
    --launch-arg map:=RUN_A/driver/map.yaml --launch-arg steering:=true \
    --launch-arg evidence_dir:=RUN/node -- --mode nav --goal=0.051,0.198,1.5708 \
    --goal=-0.199,0.198,3.1416 --goal=-0.449,0.118,3.1416 --wall-cap-s 5400
```

`nav2_sim.yaml` and `amcl_sim.yaml` are unchanged from run B. The only difference is the command
adapter: with steering, it sends the walking level or curve whose curvature is nearest to Nav2's
command, instead of dropping the angular part.

## Timeline (`run/driver/events.jsonl`; simulation time)
| Time | What happened |
|---|---|
| 48.8 s | Armed at boundary 0; goal 1 sent |
| 115.2 s | Goal 1 **SUCCEEDED**; goal 2 sent. The walking cycle in progress was finished first |
| 126.6–221.0 s | Turned left in place, 4 cycles of 0.3 rad |
| 221.1–274.9 s | Gentle left curve, 2 cycles |
| 274.9–300.8 s | Straight, 1 cycle. Goal 2 **SUCCEEDED** at 289.6 s, during this cycle; goal 3 sent |
| 300.8–425.3 s | Gentle left ×1, tight left ×2, gentle left ×1 and the start of another. Goal 3 **SUCCEEDED** at 423.9 s |
| 425.3 s | READY and disarmed |

- **Counters.** 17417 commands accepted, **no rejection, no fault**; 131 phases completed. After the
  arm, the tilt stayed ≤ 0.0101 rad and the body height within 0.05443–0.05518 m.
- **Adapter.** 8624 curve commands, 3128 straight, 4244 turning and 1409 stop.
- **Shutdown.** The launch group was gone 2 s after SIGINT; all 19 processes "finished cleanly".
- Gazebo ran at a real-time factor of about 0.23 with the GUI being recorded. The launch log has
  982 "Behavior Tree tick rate 100.00 was exceeded" warnings from CPU load on this VM, and no error.

## Results (`score/score.json`, `scripts/m7/score_m7.py --map-alignment` run A's `score.json`)

**Goals.** `base_footprint` at Nav2's result:

| Goal (map frame) | Nav2 result | Distance by AMCL | Distance by ground truth | Run B, without steering |
|---|---|---|---|---|
| 1: (0.051, 0.198), 0.25 m ahead | SUCCEEDED | 8.0 cm | **7.9 cm** | 7.6 cm |
| 2: (−0.199, 0.198), 0.25 m left of goal 1 | SUCCEEDED | 8.1 cm | **8.9 cm** | 9.1 cm |
| 3: (−0.449, 0.118), 0.26 m further, needs a curve | SUCCEEDED | 7.9 cm | **6.4 cm** | – |

- **Why goal 2 is still 8.9 cm away.** Nav2 ends a goal as soon as its own estimate comes within
  8 cm. That happens at the near edge of the circle, however well the robot is aimed. AMCL's estimate
  was 1.8 cm off at that moment, so the robot was still just outside.
- **The path itself was good.** Walking on to goal 3, the robot passed close to goal 2's centre:
  it was 2.5 cm away at the end of the next cycle.
- **Getting closer needs a smaller tolerance or a better position estimate**, not better steering.
  Neither was tried here.

**Per cycle** (ground truth, 14 completed cycles):

| Cycle | n | Forward | Turned | Planned |
|---|---|---|---|---|
| straight | 4 | +59.9 to +60.0 mm | −0.0012 to −0.0014 rad | 60 mm, 0 |
| turn in place, left | 4 | – | +0.2976 to +0.2977 rad | 0.3 rad |
| gentle left curve | 4 | +59.6 to +59.7 mm | +0.0981 to +0.0994 rad | 59.9 mm, 0.1 rad |
| tight left curve | 2 | +59.1 to +59.2 mm | +0.1967 to +0.1991 rad | 59.6 mm, 0.2 rad |

**Localization against ground truth**, aligned at the arm time (0.482 m net, 2.12 rad turned):

| Estimate | Final position error | Max position error | Final yaw error | Max yaw error |
|---|---|---|---|---|
| leg odometry (joint angles only) | 7.0 mm | 7.7 mm | 0.0176 rad | 0.0187 rad |
| EKF (leg odometry + IMU yaw rate) | 1.9 mm | 3.2 mm | 0.0015 rad | 0.0027 rad |
| AMCL (`map → base_footprint`, on run A's map) | 27.1 mm | 27.4 mm | −0.0038 rad | 0.0089 rad |

AMCL stayed within a few millimetres until the turn in place and was 1 to 3 cm off after it, as in
run B. The cause was not investigated.

**Path** (`score/path.png`, `scripts/m7/plot_path.py`): the walked path, the planned steps added up,
and the goals with their tolerance.

## Media (`media/`)
Screenshots of the Gazebo GUI at the start and the end, and the recording's log. The recording is
published as a timelapse in [`media/m55_steering/`](../../../../media/m55_steering/README.md).

## Limitations
- **Simulation only.** The idealized position servo of S2 (gain 1.0), flat ground, Gazebo contacts
  and a simulated IMU without bias.
- **One run.** Three goals about 0.25 m apart in a 6 m room, with no dynamic obstacles. Only left
  curves were needed; right curves were walked in run C.
- **Goal headings are not enforced** (yaw tolerance 6.3 rad).
- **Large changes of direction** still start with a turn in place (Regulated Pure Pursuit rotates
  first above 0.35 rad).
- **Who operated.** A script sent the goals and Nav2 drove; no person operated the robot.

## Files
`run/` is the output of `scripts/m7/collect_evidence.sh`, with its own `SHA256SUMS`. `SHA256SUMS`
here covers every file of this folder except itself.
