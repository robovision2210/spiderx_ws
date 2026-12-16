# M9: Nav2 drives SpiderX to two goals (Cloud Gazebo, 2026-12-16): simulation only

![SpiderX walking to two Nav2 goals in Gazebo Fortress (simulation-only timelapse)](spiderx_nav2_two_goals_timelapse.gif)

| File | What it is |
|---|---|
| `spiderx_nav2_two_goals_timelapse.gif` | 640 px, 23 s: 30× wall clock, about 12× simulated time, 8 frames/s |
| `spiderx_nav2_two_goals_timelapse.mp4` | 800 px, H.264, 43 s: 15× wall clock, about 6× simulated time |

*Simulation-only timelapse of run B. Nav2 and AMCL drive the M5.5 crawl gait on a SLAM map. This
is not hardware, not human operation and not real-time speed.*

**What happens.**
1. Nav2 sends SpiderX to goal 1, 0.25 m straight ahead. The robot walks there with the crawl gait
   (60 mm per cycle).
2. Nav2 reports goal 1 SUCCEEDED. Goal 2 is 0.25 m to the left. The gait finishes its walking
   cycle, because it changes between walking and turning only at boundary 0.
3. The robot turns left in place: 4 cycles of 0.3 rad.
4. It walks to goal 2. Nav2 reports SUCCEEDED, and the robot stops and is disarmed.

**How far from the goals.** By Gazebo's ground truth, the robot's `base_footprint` was 7.6 cm
from goal 1 and 9.1 cm from goal 2 when Nav2 reported success, against an 8 cm tolerance. Goal 2
counts as reached only by Nav2's own estimate. Results:
[`docs/M7_M9_SIMULATION_RESULTS.md`](../../docs/M7_M9_SIMULATION_RESULTS.md) §5. Evidence:
[`docs/evidence/m7/run_b_m9_live_20261216T100834Z/`](../../docs/evidence/m7/run_b_m9_live_20261216T100834Z/README.md).

**How it was made.**
- **Recording.** The Gazebo GUI ran on a virtual display (Xvfb, Mesa software rendering, no GPU)
  on a 4-core Cloud VM. ffmpeg's `x11grab` recorded it at 2 frames/s from a fixed camera.
  Gazebo ran at a real-time factor of about 0.40.
- **Edits.** The recording was cropped to the scene and sped up, then the captions and a 3 s hold
  of the last frame were added. There were no other edits.
- **The mouse pointer.** The small arrow over the robot is the X server's idle mouse pointer,
  which the recorder captured. It is not part of the simulation.
- **Status.** The locomotion dispatch gate was enabled only on a local branch that was never
  pushed. The clone was restored to the disabled state and verified after the run.
