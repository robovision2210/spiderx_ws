# Steering while walking (Cloud Gazebo, 2026-12-24): simulation only

## Run C: an S along curves, under a script

![SpiderX walking an S along curves in Gazebo Fortress (simulation-only timelapse)](spiderx_steering_timelapse.gif)

One gentle left cycle, two tight lefts, three tight rights, one gentle right, one straight, then one
cycle backwards along the gentle left curve. The gentle curves have a radius of 0.6 m, the tight ones
0.3 m. By Gazebo's ground truth the robot stayed within 1.3 mm of the plan
([evidence](../../docs/evidence/m7/run_c_steering_live_20261224T184327Z/README.md)).

![The S from above: planned steps and walked path](spiderx_steering_path.png)

## Run D: Nav2 steers to three goals

![Nav2 driving SpiderX to three goals with steering (simulation-only timelapse)](spiderx_nav2_steering_timelapse.gif)

Nav2 walks SpiderX to goal 1, turns it left in place, then steers along curves to goals 2 and 3. It
reported all three SUCCEEDED. By ground truth the robot was 7.9, 8.9 and 6.4 cm from them, against an
8 cm tolerance, so goal 2 counts as reached only by Nav2's own estimate
([evidence](../../docs/evidence/m7/run_d_nav2_steering_live_20261224T190825Z/README.md)).

![Run D from above: walked path and goals](spiderx_nav2_steering_path.png)

## Files

| File | What it is |
|---|---|
| `spiderx_steering_timelapse.mp4` | Run C, 800 px, H.264, 32 s: 30× wall clock, about 9× simulated time |
| `spiderx_steering_timelapse.gif` | The same, 640 px, 21 s: 45× wall clock |
| `spiderx_nav2_steering_timelapse.mp4` | Run D, 800 px, H.264, 39 s: 45× wall clock, about 11× simulated time |
| `spiderx_nav2_steering_timelapse.gif` | The same, 640 px, 26 s: 68× wall clock |
| `spiderx_steering_path.png`, `spiderx_nav2_steering_path.png` | Top views from ground truth (`scripts/m7/plot_path.py`) |

The captions in the GIFs give the MP4s' speed; the GIFs are 1.5 times faster.

*Not hardware, not human operation and not real-time speed.*

**How they were made.** As [run B's timelapse](../m9_nav2/README.md): the Gazebo GUI on a virtual display
(Mesa software rendering, no GPU), recorded at 2 frames/s from a fixed camera, then cropped, captioned
and sped up, with a 3 s hold of the last frame. The small arrow is the display's idle mouse pointer. The
dispatch gate was enabled only on local branches that were never pushed, and the clone was restored to
the disabled state and verified after each run.
