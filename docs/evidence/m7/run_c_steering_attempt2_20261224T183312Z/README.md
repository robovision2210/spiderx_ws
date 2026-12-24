# Run C, attempt 2: the run script failed after arming, 2026-12-24 (no motion)

**Result: stopped before any motion, driver exit 3 (`driver_error`).** The locomotion node armed at
boundary 0. The driver then failed with a Python error 0.4 s later, before its first walking
command. It had published four `/cmd_vel` messages, all zero (`run/driver/cmd_vel.jsonl.gz`). The
node sent no goal and completed no phase.

- **Cause: a name clash in the run script.** The first `segment_start` event passed a field named
  `kind`, which is also the event function's own argument: `TypeError: Driver.event() got multiple
  values for argument 'kind'` (`run/driver/events.jsonl`). That part of the script had not been
  tested offline.
- **Fix** (`d124bf0`). The field is now `segment`. `scripts/m7/test_m7_run_session.py` runs the
  driver's whole drive sequence, from waiting to disarming, against the real locomotion session with
  synthetic gait templates. It fails on the old script with this error and passes on the fixed one.
- **Revision and enabling.** Base `58f4fe61e97a19b4740ddfc2796d9f4c7f567d12`. Enabling commit
  `6fd50d36a2bb20b354a332b57ed9248d9d4deab5` on `local/m55-steer-20261224T183253Z`, a local clone,
  never pushed: the same two-line gate change as run A's. Incremental `--symlink-install` build.
- **Shutdown.** SIGINT to the launch group; every process finished cleanly.
- **Restoration.** `scripts/m61_restore_and_verify_disabled.sh`: **DISABLED AND VERIFIED**
  (`restore/restore_verify_20261224T184209Z.txt`).

Next: [run C](../run_c_steering_live_20261224T184327Z/README.md), which completed. `SHA256SUMS`
covers every file of this folder except itself.
