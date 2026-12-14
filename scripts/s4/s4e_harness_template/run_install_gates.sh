#!/usr/bin/env bash
# S4e harness template: the RUN installation's gates, recorded after the restore (contract H11).
# Ported from the tested S4d-E tool (docs/evidence/m55/s4d_e_live_20261111T113831Z/tools/
# run_install_gates.sh); the toolchain and the optional overlay are parameters (env.sh) instead of
# the Cloud paths, so the same script serves the owner's PC (/opt/ros/humble) and Cloud (/opt/mm).
# In a fresh environment (env -i): the toolchain, the optional overlay, then ONLY the run
# installation's setup.bash; the three gate modules are imported from /. Writes
#   run_install_gates.json    the file score_s4e.py --run-install-gates reads:
#                             {"install_base": ..., "gates": {"spiderx_controller.<module>.<GATE>": false, ...}}
#   run_install_modules.json  where each gate module was imported from
# Read-only otherwise.
# Usage: run_install_gates.sh <install prefix> <out dir>
# Exit 0 only if all three gates are False and every gate module came from that installation;
# 1 if not; 2 if the toolchain, the overlay or the installation cannot be sourced.
P=$1; O=$2; H=$(dirname "$(realpath "$0")"); source "$H/env.sh"
[ -n "$P" ] && [ -n "$O" ] || { echo "usage: run_install_gates.sh <install prefix> <out dir>"; exit 2; }
P=$(realpath -m "$P"); mkdir -p "$O"
env -i HOME="$HOME" PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
  P="$P" O="$O" ROS_SETUP="$ROS_SETUP" OVERLAY_SETUP="$OVERLAY_SETUP" \
  bash --noprofile --norc -c '
[ -f "$ROS_SETUP" ] || { echo "cannot source the toolchain: $ROS_SETUP"; exit 2; }
source "$ROS_SETUP" >/dev/null 2>&1
if [ -n "$OVERLAY_SETUP" ]; then
  [ -f "$OVERLAY_SETUP" ] || { echo "cannot source the overlay: $OVERLAY_SETUP"; exit 2; }
  source "$OVERLAY_SETUP"
fi
[ -f "$P/setup.bash" ] || { echo "cannot source the run installation: $P/setup.bash"; exit 2; }
source "$P/setup.bash"
cd / && PYTHONDONTWRITEBYTECODE=1 python3 - "$P" "$O" <<"PYEOF"
import importlib, json, os, sys
p, o = os.path.abspath(sys.argv[1]), sys.argv[2]
gates, mods = {}, {}
for mod, name in (("m61_live_contract", "M61_LIVE_DISPATCH_ENABLED"),
                  ("m6_live_contract", "LIVE_DISPATCH_ENABLED"),
                  ("m55_contract", "M55_LOCOMOTION_DISPATCH_ENABLED")):
    m = importlib.import_module("spiderx_controller." + mod)
    gates["spiderx_controller.%s.%s" % (mod, name)] = getattr(m, name)
    mods[mod] = {"imported_as": m.__file__, "resolves_to": os.path.realpath(m.__file__),
                 "imported_from_this_installation": os.path.abspath(m.__file__).startswith(p + os.sep)}
with open(os.path.join(o, "run_install_gates.json"), "w") as f:
    json.dump({"install_base": p, "gates": gates}, f, indent=1, sort_keys=True)
inside = all(x["imported_from_this_installation"] for x in mods.values())
with open(os.path.join(o, "run_install_modules.json"), "w") as f:
    json.dump({"install_base": p, "modules": mods, "all_from_this_installation": inside,
               "AMENT_PREFIX_PATH": os.environ.get("AMENT_PREFIX_PATH"),
               "PYTHONPATH": os.environ.get("PYTHONPATH")}, f, indent=1, sort_keys=True)
ok = inside and all(v is False for v in gates.values())
for k, v in sorted(gates.items()):
    print(k, v)
for k, v in sorted(mods.items()):
    print(k, v["imported_as"], "->", v["resolves_to"])
print("RUN INSTALLATION GATES:", "PASS: all three False, imported from " + p if ok else "FAIL")
sys.exit(0 if ok else 1)
PYEOF'
