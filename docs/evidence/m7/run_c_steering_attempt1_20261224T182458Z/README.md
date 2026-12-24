# Run C, attempt 1: the arm was refused, 2026-12-24 (no motion)

**Result: stopped before any motion, driver exit 3 (`arm_refused`).** The locomotion node refused to
arm with `action_server_unavailable`. It stayed DISARMED; no goal and no `/cmd_vel` command was
sent.

- **Cause: the run script asked too early.** With steering, the node validates ten gait templates
  before it starts, which took 424 s of wall time here. The robot had already settled in that time,
  so the driver sent the arm request 0.1 s after the node's first status, before the node's first
  look at the ROS graph. The node's refusal was correct.
- **Fix** (`58f4fe6`). The driver now waits until the node reports the controller's action server,
  joint states and body pose, and settles after that (`node_ready` in `scripts/m7/m7_run.py`, tested
  in `test_m7_run.py`).
- **Revision and enabling.** Base `fb4e11f5b246902b38861d292765ecde69a76f0a`. Enabling commit
  `4542d3f6b4c18926f29b95ae17fd1eead3671850` on `local/m55-steer-20261224T182416Z`, a local clone,
  never pushed: the same two-line gate change as run A's. Incremental `--symlink-install` build.
- **Shutdown.** SIGINT to the launch group; every process finished cleanly.
- **Restoration.** `scripts/m61_restore_and_verify_disabled.sh`: **DISABLED AND VERIFIED**
  (`restore/restore_verify_20261224T183217Z.txt`).

Next: [attempt 2](../run_c_steering_attempt2_20261224T183312Z/README.md). `SHA256SUMS` covers every
file of this folder except itself.
