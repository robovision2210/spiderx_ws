#!/usr/bin/env bash
# Post-suite checks of the FRESH disabled installation (no simulator, no node, no goal):
# the three gates imported from the fresh install, the two documented --live refusals (exit 3),
# the M5.5 phase-library digest and library.json exactly as the node writes them.
#   phase0_checks.sh <fresh base dir> <workspace>
F=$1; WS=$2
env -i HOME="$HOME" USER="${USER:-root}" PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
  F="$F" WS="$WS" bash --noprofile --norc -c '
source /opt/mm/activate.sh >/dev/null 2>&1
source /root/spiderx_gz_overlay_ws_r2/install/local_setup.bash
source "$F/install/setup.bash"
cd "$WS"
echo "== checks $(date -u +%FT%TZ) at $(git rev-parse HEAD); fresh installation $F/install"
echo "-- ros2 pkg prefix spiderx_controller: $(ros2 pkg prefix spiderx_controller)"
echo "-- gates (fresh import):"
python3 - <<EOF
import importlib, os
ok = True
for mod, name in (("spiderx_controller.m55_contract", "M55_LOCOMOTION_DISPATCH_ENABLED"),
                  ("spiderx_controller.m61_live_contract", "M61_LIVE_DISPATCH_ENABLED"),
                  ("spiderx_controller.m6_live_contract", "LIVE_DISPATCH_ENABLED")):
    m = importlib.import_module(mod)
    v = getattr(m, name)
    real = os.path.realpath(m.__file__)
    print(f"{mod}.{name} = {v}  imported from {m.__file__}  (resolves to {real})")
    ok = ok and v is False and m.__file__.startswith(os.environ["F"] + "/")
print("gates:", "ALL FALSE, imported from the fresh installation" if ok else "CHECK FAILED")
EOF
echo "-- m6_gait_replay.py --live:"
ros2 run spiderx_controller m6_gait_replay.py --live --domain-id 231 < /dev/null 2>&1 | tail -2
echo "exit ${PIPESTATUS[0]}"
echo "-- m6_live_playback --live:"
ros2 run spiderx_controller m6_live_playback --live --domain-id 231 < /dev/null 2>&1 | tail -2
echo "exit ${PIPESTATUS[0]}"
echo "-- phase library (docs/evidence/m55/s2_fixed_base_20261029T100210Z/tools/library_fingerprint.py):"
python3 docs/evidence/m55/s2_fixed_base_20261029T100210Z/tools/library_fingerprint.py
echo "-- library.json as the node writes it (m55_rclpy: config, library, non_claims; indent 1, sorted):"
python3 - <<EOF
import hashlib, json
from spiderx_controller import m55_contract as c55
from spiderx_controller import m55_locomotion as loc
cfg = loc.load_config()
lib = loc.build_library(cfg)
text = json.dumps({"config": cfg.to_dict(), "library": lib.describe(),
                   "non_claims": list(c55.NON_CLAIMS)}, indent=1, sort_keys=True)
print("library.json sha256", hashlib.sha256(text.encode()).hexdigest())
EOF
'
