# Run B, attempt 1: aborted at the driver's argument parsing, 2026-12-16 (no motion)

**Result: aborted before the driver started; nothing was commanded.** The launch started from the
enabled build, but the run driver exited with code 2 at argument parsing, before it created any
ROS node. No arm request, goal or `/cmd_vel` was sent, so the locomotion node stayed DISARMED and
the robot did not walk.

- **Revision and enabling.** Base `01eeb732fc6de7f2d5bc278a63dc88a40ce6a46c`. Enabling commit
  `80772b80f5a2261fb06410ecbee0b9a1d4cbac7e` on `local/m55-m7-20261216T100513Z`, a local clone,
  never pushed: the same two-line gate change as run A's (`enabled/enabling_commit.patch`).
  Incremental `--symlink-install` build, exit 0; gates M5.5 `True`, M6.1 `False`, M6.0-D `False`
  (observed in the session; the build log and gates file of this step were overwritten by
  attempt 2's identical step and are kept with attempt 2).
- **Cause.** `--goal -0.199,0.198,3.1416`: argparse reads a value that starts with `-` and is not
  a plain number as an option, so it reported `argument --goal: expected one argument`
  (`logs/driver.log`). Attempt 2 passes the goals as `--goal=X,Y,YAW`.
- **Shutdown.** `run_sim.sh` sent SIGINT to the launch group in the same second the launch
  started (10:06:37Z, `logs/run_sim.log`). The launch was still starting and did not stop; the
  script's escalation sent SIGTERM after 60 s, and the group was gone at 10:07:52Z. The Gazebo
  server (pid 4861) runs in its own process group, so it outlived the group: it was stopped by
  the operator with SIGINT and exited within 3 s, before the restoration. Nothing else remained.
- **Restoration.** `scripts/m61_restore_and_verify_disabled.sh` (full restore, the incremental
  build command, the enabling branch kept): **DISABLED AND VERIFIED**
  (`restore/restore_verify_20261216T100813Z.txt`). Attempt 2 was enabled afresh from this
  disabled state.

**Finding for the session script.** A driver that fails at once sends SIGINT while `ros2 launch`
is still starting, and the simulator server, outside the launch's process group, can survive the
escalation. In this attempt the operator stopped it by its pid, and the restoration's process
check confirmed that nothing was left. Run A shut down normally (every process "finished
cleanly").
