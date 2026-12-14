#!/usr/bin/env bash
# SpiderX M7/M8/M9 simulation session (SIMULATION ONLY): a virtual display, one launch in its own
# process group, the run driver (m7_run.py), then the shutdown of everything this script started.
#
#   run_sim.sh --run DIR --launch FILE.launch.py [--launch-arg k:=v ...] -- <m7_run.py args>
#
# ROS 2, the Gazebo overlay and the workspace install must already be sourced. The launch's pid
# (= its process group) and the display's pid are written to DIR/launch.pid and DIR/xvfb.pid for
# scripts/m61_restore_and_verify_disabled.sh. Exit: the driver's exit code (m7_run.py).
set -u
RUN= LAUNCH= LARGS=()
while [[ $# -gt 0 ]]; do
  case $1 in
    --run) RUN=$2; shift 2 ;;
    --launch) LAUNCH=$2; shift 2 ;;
    --launch-arg) LARGS+=("$2"); shift 2 ;;
    --) shift; break ;;
    *) echo "run_sim.sh: unknown argument $1" >&2; exit 3 ;;
  esac
done
[[ -n "$RUN" && -n "$LAUNCH" ]] || { echo "run_sim.sh: --run and --launch are required" >&2; exit 3; }
HERE=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$RUN"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} ROS_LOCALHOST_ONLY=1 DISPLAY=${M7_DISPLAY:-:77}
say() { echo "[run_sim $(date -u +%H:%M:%S)] $*" | tee -a "$RUN/run_sim.log"; }

Xvfb "$DISPLAY" -screen 0 1280x1024x24 -nolisten tcp > "$RUN/xvfb.log" 2>&1 &
echo $! > "$RUN/xvfb.pid"
sleep 2
setsid ros2 launch spiderx_bringup "$LAUNCH" "${LARGS[@]}" > "$RUN/launch.log" 2>&1 &
LPID=$!
echo "$LPID" > "$RUN/launch.pid"
say "display $DISPLAY pid $(cat "$RUN/xvfb.pid"); launch $LAUNCH ${LARGS[*]} pid/pgid $LPID"

python3 "$HERE/m7_run.py" --out "$RUN/driver" "$@" > "$RUN/driver.log" 2>&1
CODE=$?
say "driver exit $CODE"

alive() { kill -0 -- "-$LPID" 2>/dev/null; }
kill -INT -- "-$LPID" 2>/dev/null && say "SIGINT to the launch process group"
for _ in $(seq 60); do alive || break; sleep 1; done
if alive; then kill -TERM -- "-$LPID" 2>/dev/null; say "SIGTERM to the launch process group"; sleep 15; fi
if alive; then kill -KILL -- "-$LPID" 2>/dev/null; say "SIGKILL to the launch process group"; sleep 2; fi
alive && say "launch process group still present" || say "launch process group gone"
XP=$(cat "$RUN/xvfb.pid")
kill -TERM "$XP" 2>/dev/null && say "SIGTERM to Xvfb $XP"
exit $CODE
