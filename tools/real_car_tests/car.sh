#!/bin/bash
# car.sh (27 Dec 2026): short commands for the car. The settings we always use are written here ONCE; the command
# carries only what changes. Set below for every run: SESSION_R1=toggle, SESSION_AUTO_RESUME=1 (mapping: session.sh
# always uses 0), SESSION_LINE=ga, SESSION_GUARD_LENGTH=brake_table, SESSION_GUARD_PATH=arc.
# MPC --profile (session.sh): accel 1.5 / a_accel 1.5 / a_lat 2.0.
#
#   car.sh mpc <speed>        T1: MPC alone (pure_pursuit driver, controller mpc, gains 1.055 / 1.24)
#   car.sh planner <speed>    T1: planner + MPC (Ahmad's box settings of 26 Dec + patch AC's two options)
#   car.sh map                T1: mapping lap, wall follower on the inner hose, 0.5 m/s
#   car.sh run "note"         T2 (start check 0.6 m / 20 deg)
#   car.sh end                after q + BAG CHECK PASS: stop, judge, step time of a planner run
#
# Change something only when needed, by putting it in front:
#   X='-p a_lat_mps2:=1.5' car.sh mpc 3.0        extra driver settings (added last: they win)
#   MAP=~/f1tenth_hw_evidence/maps_<date>_ga/final car.sh planner 2.0     another map (default below)
#   AC=0 car.sh planner 2.0                      planner without patch AC's options
#   DRY=1 car.sh planner 3.0                     print the commands only, start nothing
# Any SESSION_* variable still works as before (e.g. SESSION_AUTO_RESUME=0 car.sh mpc 3.0).
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
S="$HERE/session.sh"
MAP="${MAP:-$HOME/f1tenth_hw_evidence/maps_20261226b_ga/final}"
X="${X:-}"
AC="${AC:-1}"
# Every run's session settings, set here so car.sh does not depend on session.sh defaults (a value put in front still wins):
export SESSION_R1="${SESSION_R1:-toggle}" SESSION_AUTO_RESUME="${SESSION_AUTO_RESUME:-1}" SESSION_LINE="${SESSION_LINE:-ga}" \
       SESSION_GUARD_LENGTH="${SESSION_GUARD_LENGTH:-brake_table}" SESSION_GUARD_PATH="${SESSION_GUARD_PATH:-arc}"
MPC_ARGS="-p controller:=mpc -p mpc_steer_gain:=1.055 -p mpc_steer_gain_right:=1.24 -p max_xte_m:=0.6 -p max_heading_err_deg:=45.0"
PLANNER_ARGS="-p steer_fraction:=0.90 -p max_xte_m:=0.6 -p max_heading_err_deg:=45.0 -p box_detector:=map -p room_check:=path -p box_wall_tol_m:=0.20 -p box_align:=true -p blocked_extra_m:=0.05 -p pose_fit:=boxes -p free_line:=race -p box_clear_scans:=3 -p controller:=mpc -p mpc_box:=anchor -p mpc_steer_gain:=1.055 -p mpc_steer_gain_right:=1.24 -p box_on_line:=around -p box_speed_mode:=space -p a_lat_mps2:=2.0 -p accel_up_mps2:=1.5 -p a_accel_mps2:=1.5 -p accel_mps2:=1.5"
MAP_ARGS="-p follow:=left -p lookahead_m:=0.71 -p wall_distance_m:=0.55 -p side_wall_max_angle_deg:=85.0 -p fit_x_max_m:=1.5 -p side_min_deg:=35.0 -p guard_search_rad:=0.10"
die() { echo "car.sh: $*" >&2; exit 2; }
go() {   # phase args... : run session.sh (or print with DRY=1); the session.sh line is shown first
    if [ "${DRY:-0}" = 1 ]; then set -- print "$@"; fi
    echo -e "\033[1m[car.sh] R1=$SESSION_R1 AUTO_RESUME=$SESSION_AUTO_RESUME LINE=$SESSION_LINE GUARD=$SESSION_GUARD_LENGTH/$SESSION_GUARD_PATH MAP=$MAP\033[0m"
    echo -e "\033[1m[car.sh] SESSION_PP_ARGS='${SESSION_PP_ARGS:-}' SESSION_BEHAVIOR_ARGS='${SESSION_BEHAVIOR_ARGS:-}' SESSION_DRIVER_ARGS='${SESSION_DRIVER_ARGS:-}' $S $*\033[0m"
    exec "$S" "$@"
}
prof() { case "$1" in 2.0|2.5|3.0) echo --profile ;; esac; }   # session.sh: 2.0 / 2.5 / 3.0 only with --profile
cmd="${1:-}"; shift || true
case "$cmd" in
    mpc)
        v="${1:?usage: car.sh mpc <speed>}"
        export SESSION_PP_ARGS="$MPC_ARGS${X:+ $X}"
        go race "$v" "$MAP" $(prof "$v") ;;
    planner)
        v="${1:?usage: car.sh planner <speed>}"
        a=""
        if [ "$AC" = 1 ]; then
            grep -q guard_keep_unknown "$HERE/behavior_driver.py" || die "patch AC is not applied (behavior_driver.py has no guard_keep_unknown): apply it, or run with AC=0"
            case "$v" in 2.0|2.5|3.0) ba=15.0 ;; *) ba=5.0 ;; esac            # = the mux's guard brake current (session.sh auto_brake_a)
            a=" -p guard_brake_a:=$ba -p guard_keep_unknown:=true"
        fi
        export SESSION_RACE_DRIVER=behavior SESSION_BEHAVIOR_ARGS="$PLANNER_ARGS$a${X:+ $X}"
        go race "$v" "$MAP" --profile ;;
    map)
        export SESSION_DRIVER_ARGS="$MAP_ARGS${X:+ $X}"
        go map 0.5 ;;
    run)
        note="${1:?usage: car.sh run \"note\"}"
        export SESSION_ARM_SCAN_CHECK_M="${SESSION_ARM_SCAN_CHECK_M:-0.6}" SESSION_ARM_SCAN_CHECK_DEG="${SESSION_ARM_SCAN_CHECK_DEG:-20}"
        exec "$S" run "$note" ;;
    end)
        "$S" stop && "$S" judge
        R=$(ls -td "$HOME"/f1tenth_hw_evidence/real_car_tests/*_armed 2>/dev/null | head -1)
        echo "last run: $R"
        case "$R" in
            *_auto_behavior_*) cd "$HERE/../.." && python3 -c "import sys;sys.path.insert(0,'tools/real_car_tests/behavior');import check_run as c,numpy as np;t=[r['tick_ms'] for r in c.rows(sys.argv[1])[2] if r.get('tick_ms')];print('planner step time ms: median %.0f, p95 %.0f'%(np.median(t),np.percentile(t,95)))" "$R" ;;
        esac ;;
    *) sed -n '2,22p' "$0"; exit 2 ;;
esac
