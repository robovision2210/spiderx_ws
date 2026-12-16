# Shadow rehearsal of the M8 session, 2026-12-14 (Cloud simulation, dispatch disabled)

**Result: complete, driver exit 0, nothing dispatched.** The disabled build (the M5.5 gate
`False`, node mode `shadow`) ran the whole M8 session end to end with a short plan, so the session
script, the driver's phases and segment switching, the map save, the scorer and the shutdown
could be checked before any enabled run. The robot did not move: in shadow mode the locomotion
node plans each phase and sends nothing to the controller.

- **Revision.** The branch's working tree on 2026-12-14 at 09:03Z: `d75b517` plus the run driver
  and session script that were committed as `69277f9` two minutes later (the build is a
  `--symlink-install` of the working tree; the exact file contents at the time were not
  recorded separately).
- **Command.** `scripts/m7/run_sim.sh --run RUN --launch fortress_m8_slam.launch.py --
  --mode drive --plan w1,t1,w1,t-1,w1 --save-map --wall-cap-s 1500`.
- **Outcome.** Settled, armed at boundary 0 (shadow), five segments, READY at boundary 0,
  disarmed, map saved, exit 0. No rejection, no fault. The launch group was gone 1 s after
  SIGINT, and nothing was left running.
- **Score** (`score/score.json`, `score/map.png`). With a static body the leg odometry stayed at
  zero, and the EKF and SLAM poses moved by at most 0.09 mm and 0.0012 rad: the random walk of
  the simulated IMU's white noise. The map, from one standing position, is sparse (25 occupied
  cells), because slam_toolbox marks a cell only after two passes. It was saved with
  map_saver's default `free 0.25`, so map_server would reload its unknown cells as free; the
  session now saves with `free 0.196` (`a2ef5d8`).
- **Rehearsal 1** (09:01Z, not preserved here) was stopped by its operator with SIGINT, driver exit
  4: the Gazebo pose bridge leaves the per-pose stamps at zero, so the driver's settle check never
  completed. The driver now stamps ground truth from `/clock`.

`run/` is the output of `scripts/m7/collect_evidence.sh`, with its own `SHA256SUMS`.
