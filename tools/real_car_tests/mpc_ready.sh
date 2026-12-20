#!/usr/bin/env bash
# mpc_ready.sh (16 Dec; 20 Dec: SESSION_PP_IMPL / SESSION_PP_HZ, INFEASIBLE line, several maps a day): one command on the Jetson before the MPC car tests (MPC_CAR_TESTS.md). Read-only: starts no
# driver, moves nothing. Prints READY / NOT READY with the reason for each check.
#   tools/real_car_tests/mpc_ready.sh            code checks (branch, self-tests, speed, map / path)
#   tools/real_car_tests/mpc_ready.sh --live     + the topics the MPC needs (run it after `session.sh race ...`
#                                                has started the stack, before `session.sh run`)
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
EVID="${SESSION_EVIDENCE:-$HOME/f1tenth_hw_evidence}"
cd "$REPO" || exit 2
fail=0
ok()  { printf '  \033[32mOK\033[0m    %s\n' "$*"; }
bad() { printf '  \033[31mFAIL\033[0m  %s\n' "$*"; fail=1; }
echo "MPC readiness ($(date '+%F %T'), $(hostname))"

b=$(git rev-parse --abbrev-ref HEAD 2>/dev/null)
[ "$b" = zaid/mpc-controller ] && ok "branch $b ($(git rev-parse --short HEAD))" \
    || bad "branch '$b': git fetch origin && git checkout zaid/mpc-controller"
git diff --quiet -- tools/real_car_tests 2>/dev/null && ok "no local edits in tools/real_car_tests" \
    || bad "local edits in tools/real_car_tests (git status): the run would not be the tested code"

out=$(python3 tools/real_car_tests/pure_pursuit_driver.py --self-test 2>&1)
echo "$out" | grep -q '^PASS 16 Dec controller mpc' && echo "$out" | grep -q '^PASS: pure_pursuit_driver' \
    && ok "pure_pursuit_driver self-test (PP unchanged + MPC)" || { bad "pure_pursuit_driver self-test:"; echo "$out" | tail -5; }
python3 tools/real_car_tests/mpc_analyze.py --self-test >/dev/null 2>&1 && ok "mpc_analyze self-test" \
    || bad "mpc_analyze self-test (python3 tools/real_car_tests/mpc_analyze.py --self-test)"
bl=$(python3 tools/real_car_tests/mpc_analyze.py --bench 2>&1 | tail -1)
case "$bl" in *PASS*) ok "speed: ${bl%% ->*}" ;; *) bad "speed: $bl" ;; esac

# 20 Dec: since 17 Dec (P5) session.sh can start the C++ PP port, which has no MPC; the MPC's horizon is in ticks of
# publish_hz, tuned and benched at 20 Hz
case "${SESSION_PP_IMPL:-python}" in python) ok "SESSION_PP_IMPL=python (the MPC is in the Python driver)" ;;
    *) bad "SESSION_PP_IMPL=${SESSION_PP_IMPL}: the MPC runs only in the Python driver (unset it or set python)" ;; esac
case "${SESSION_PP_HZ:-}" in ''|20) ok "PP tick 20 Hz (MPC dt 0.05 s, as tested)" ;;
    *) bad "SESSION_PP_HZ=$SESSION_PP_HZ: the MPC was tuned and benched at 20 Hz (unset SESSION_PP_HZ)" ;; esac

md=$(ls -d "$EVID"/maps_*/final 2>/dev/null | sort | tail -1)
if [ -n "$md" ] && [ -f "$md/clean/map_clean.yaml" ] && ls "$md"/path/path_*.csv >/dev/null 2>&1; then
    p=$(ls "$md"/path/path_*.csv | tail -1)
    ok "map + path: $md ($(basename "$p"), $(($(wc -l < "$p") - 1)) points)"
    echo "        is this the track that is standing today? If not: mapping lap + new path first"
    ls "$md"/path/INFEASIBLE_path_*.csv >/dev/null 2>&1 && bad "this map also has an INFEASIBLE line: check which path session.sh race takes"
    n=$(ls -d "$EVID"/maps_"$(basename "$(dirname "$md")" | sed 's/^maps_\([0-9]\{8\}\).*/\1/')"*/final 2>/dev/null | wc -l)
    [ "$n" -le 1 ] || echo "        $n map folders from that day: pass the map folder to session.sh race (17 Dec K)"
else
    bad "no $EVID/maps_*/final with clean/map_clean.yaml + path/path_*.csv"
fi

if [ "${1:-}" = --live ]; then
    # 20 Dec: the same ROS environment as session.sh (env_up): without it, a fresh SSH terminal is on another DDS
    # domain and sees none of the stack's topics
    set +u
    source /opt/ros/humble/setup.bash && source install/setup.bash \
        && { [ "${SESSION_NO_ENV:-0}" = 1 ] || source tools/real_car_tests/local_env.sh; }
    set -u
    for t in /ekf_shadow/in/imu /odom_vesc_observe /scan /control/status; do
        r=$(timeout 6 ros2 topic hz "$t" 2>/dev/null | awk '/average rate/ {print $3}' | tail -1)
        if [ -n "$r" ]; then ok "$t ${r} Hz"; else bad "$t: no messages in 6 s (is the stack up? session.sh race ...)"; fi
    done
    ros2 topic list 2>/dev/null | grep -q '^/amcl_shadow/pose$' && ok "/amcl_shadow/pose advertised" \
        || bad "/amcl_shadow/pose not advertised (AMCL not running?)"
fi

if [ $fail = 0 ]; then
    printf '\033[1;32mREADY\033[0m  next: MPC_CAR_TESTS.md section 2 (PP-1, then MPC-1 shadow)\n'
else
    printf '\033[1;31mNOT READY\033[0m  fix the FAIL lines above\n'
fi
exit $fail
