#!/usr/bin/env bash
# Fresh DISABLED build and full suite of a checkout at its committed HEAD, split to finish sooner.
# Same steps, bases, environment rules and collection check as
# docs/evidence/m55/s4e_h11_validation_20261214T080611Z/tools/fresh_build_test.sh. Differences:
#   - tests of one package run up to 2 at a time (ctest -j2). Every spiderx_controller test that
#     starts ROS holds one lock, so these run one at a time and never meet on a ROS domain;
#   - spiderx_controller tests with the default 60 s limit get 240 s. The limit only stops hung
#     tests; on this machine some need 56-59 s even with nothing else running (32-34 s on 2026-12-16);
#   - the suites that colcon does not collect run at the same time in their own lane, followed by
#     the gate checks (phase0_checks.sh).
# Lock and limit are set in the generated CTestTestfile.cmake of the fresh build base, not in the
# repository.
# Leave the machine alone meanwhile: test_m61_restore_script scans the process list.
# Every test still runs once, and none is skipped or retried.
#   split_build_test.sh <evidence dir> <new base dir> <workspace>
FU=$1; F=$2; WS=$3; D=$FU/fresh
COLLCHK=$WS/docs/evidence/m55/s4e_offline_20261119T063214Z/validation/tools/collection_check.py
OLD='/home/user/spiderx_ws/install|/home/user/spiderx_ws/build|/root/spiderx_s4e_|/root/spiderx_m10_dev'
[ -e "$F" ] && { echo "REFUSED: $F exists (bases must be new)"; exit 2; }
mkdir -p "$F" "$D"
fresh() { env -i HOME="$HOME" USER="${USER:-root}" PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
  F="$F" WS="$WS" D="$D" OLD="$OLD" COLLCHK="$COLLCHK" PYTHONDONTWRITEBYTECODE=1 bash --noprofile --norc -c "source /opt/mm/activate.sh >/dev/null 2>&1; source /root/spiderx_gz_overlay_ws_r2/install/local_setup.bash; $1"; }
envdump='for v in AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH PATH; do echo "$v=${!v}"; done'
cd "$WS"
echo "start $(date -u +%FT%TZ) branch $(git rev-parse --abbrev-ref HEAD) head $(git rev-parse HEAD) worktree $(git status --porcelain | wc -l)"
echo "bases: build $F/build install $F/install log $F/log (created now; previously nonexistent)"
date +%s > $D/t0.txt
fresh "$envdump > \$D/env_build.txt
  if grep -q -E \"\$OLD\" \$D/env_build.txt; then echo 'REFUSED: another SpiderX installation is in the build environment'; exit 2; fi
  cd \$WS && PYTHONPATH=/opt/mm/st59site colcon --log-base \$F/log build --build-base \$F/build --install-base \$F/install --symlink-install > \$D/build.log 2>&1; e=\$?; echo \"build exit=\$e\"; exit \$e" || exit 2
LOCKED=$(cd "$WS/src/spiderx_controller/test" && grep -lE "rclpy\.init|m6d_isolated|ros2', *'(run|launch)|ros2 (run|launch)" test_*.py | sed 's/\.py$//' | tr '\n' ' ')
echo "one at a time: $LOCKED"
echo "set_tests_properties($LOCKED PROPERTIES RESOURCE_LOCK ros)" >> "$F/build/spiderx_controller/CTestTestfile.cmake"
sed -i 's/TIMEOUT "60"/TIMEOUT "240"/' "$F/build/spiderx_controller/CTestTestfile.cmake"
echo "limit 240 s instead of 60 s: $(grep -c 'TIMEOUT "240"' "$F/build/spiderx_controller/CTestTestfile.cmake") tests"
fresh "source \$F/install/setup.bash; $envdump > \$D/env_test.txt
  if grep -q -E \"\$OLD\" \$D/env_test.txt; then echo 'REFUSED: another SpiderX installation is in the test environment'; exit 2; fi
  cd \$WS && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 colcon --log-base \$F/log test --build-base \$F/build --install-base \$F/install --test-result-base \$F/build --event-handlers console_direct- --ctest-args -j2 > \$D/test.log 2>&1; echo \"test exit=\$?\"
  colcon --log-base \$F/log test-result --test-result-base \$F/build --verbose > \$D/colcon_test_result.txt 2>&1; echo \"result exit=\$?\"
  tail -1 \$D/colcon_test_result.txt
  python3 \$COLLCHK \$F \$(cat \$D/t0.txt) \$D/colcon_test_result.txt > \$D/collection_check.txt 2>&1
  tail -2 \$D/collection_check.txt" > $D/colcon_lane.txt 2>&1 &
A=$!
( fresh "source \$F/install/setup.bash; cd \$WS; export SPIDERX_REPO=\$WS
  echo \"== direct tests (not collected by colcon) at \$(git rev-parse HEAD), fresh installation \$F/install sourced; S2_BAG=\${S2_BAG:-<unset>}\"
  echo '-- src/spiderx_scripts/test (pytest)'; (cd src/spiderx_scripts && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 timeout 600 python3 -m pytest -q -p no:cacheprovider test > \$D/direct_spiderx_scripts.log 2>&1; tail -1 \$D/direct_spiderx_scripts.log)
  for d in s2 s3 s4; do echo \"-- scripts/\$d (unittest)\"; (cd scripts/\$d && timeout 900 python3 -m unittest discover -v -s . -p 'test_*.py' > \$D/direct_\$d.log 2>&1; tail -3 \$D/direct_\$d.log); done
  echo '-- scripts/m7 (pytest)'; (cd scripts/m7 && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 timeout 300 python3 -m pytest -q -p no:cacheprovider . > \$D/direct_m7.log 2>&1; tail -1 \$D/direct_m7.log)" > $D/direct_tests.txt 2>&1
  mkdir -p $FU/checks
  bash "$(dirname "$0")/phase0_checks.sh" "$F" "$WS" > $FU/checks/phase0_checks.txt 2>&1
) &
B=$!
wait $A; wait $B
cat $D/colcon_lane.txt $D/direct_tests.txt
echo "end $(date -u +%FT%TZ)"
