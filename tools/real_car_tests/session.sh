#!/usr/bin/env bash
# session.sh (10 Dec 2026): one command per test phase on the Jetson. It sources ROS, the workspace and local_env.sh
# itself, starts every component of the phase with the exact 6 Dec command lines (printed in full, so each can be
# run by hand) and keeps every component's log visible:
#   tmux on the machine  -> tmux session "car", one window per component (attach: tmux attach -t car), each pane
#                           also logged to $LOGDIR/<name>.log
#   no tmux              -> each component in the background, output in $LOGDIR/<name>.log; session.sh logs
# The supervisor / runner stays a separate interactive terminal: session.sh run "<note>" (prints the command, then
# runs it). Target: terminal 1 = session.sh <phase> + session.sh logs, terminal 2 = session.sh run.
#
#   21 Dec (F2): clean / map / race / brake / ftg-shadow / run / stop start or stop ROS processes: refused unless the
#   hostname is the car (ftenth-desktop) or SESSION_ALLOW_HOST=1 (20 Dec: session.sh stop on the laptop killed laptop
#   processes). print <phase> (dry run), status, judge, logs and --self-test run anywhere.
#   session.sh clean                       leftover cleanup (pkill list, sleep 3, ros2 daemon stop) + preflight clean
#   session.sh map <speed>                 mapping lap (mapping speed 0.5 m/s, 17 Dec): launch (odom_source ekf, live SLAM) + joy_node + odom monitor;
#                                          terminal 2: session.sh run -> auto_supervisor --driver reactive (records)
#                                          + the 6 Dec wall driver (started by this command after the preflight)
#   session.sh race <speed> [map_dir] [--profile]   (2.0: --profile required, 13 Dec; 2.5 / 3.0 the same, 17 Dec)
#                                          launch WITHOUT live SLAM (slam:=false) + map_republisher (the saved map
#                                          on /map every 2 s, for the mux's 8 s map gate) + joy_node + odom monitor +
#                                          AMCL (tuned_20261205, seed 0,0,0, std 0.10 m / 5 deg, recorded) + Pure
#                                          Pursuit on the newest map/path (~/f1tenth_hw_evidence/maps_*/final; 17 Dec:
#                                          refused if the newest date has 2+ map folders; map / path / length printed; or
#                                          map_dir = a .../final folder). Refused unless the Jetson is in 25 W with
#                                          jetson_clocks (read-only check; prints the fix). --profile: PP speed
#                                          profile (v_max = speed, a_lat 1.5), its minimum speed printed
#   session.sh ftg-shadow <speed> [run]    next to a running phase: reactive_driver mode ftg as node ftg_shadow,
#                                          output remapped to /drive_shadow (never /exploration/drive) + its bag
#                                          <run>/ftg_shadow (run = the newest AUTO run folder, <= 15 min old)
#   session.sh brake <speed> <current> [ramp]   PS4 brake-test stack (BRAKE_TABLE_TEST_PLAN.md files); terminal 2:
#                                          session.sh run -> run_test.py --test teleop_ps4 (ramp: P4, see below)
#   session.sh judge [current]             post-run checks on the newest run, PASS / FAIL summary; 17 Dec: refused while
#                                          the supervisor / runner, a bag recorder or the phase still runs (stop first)
#   session.sh logs [name]                 follow the component logs
#   session.sh status                      what runs (phase, components, PP / AMCL status once)
#   session.sh stop                        Ctrl-C every component, then clean
#   session.sh print <phase> <args>        print the commands only, start nothing (also: SESSION_DRY_RUN=1)
#   session.sh --self-test                 the generated launch lines vs the 6 Dec ones (no ROS)
# Speeds: AUTO 0.3 / 0.5 / 0.7 / 1.0, race also 1.5 (12 Dec: the 1.5 brake gate passed; map / ftg-shadow stay at
# 1.0 max, nothing above 1.5); the per-speed values are the 6 Dec ones and nothing else: 1.0 vesc_t3_erpm9250 and
# (race only) 1.5 vesc_t3_erpm13880, both with guard_speed_dependent true; 0.7 / 6480, 0.5 / 4630,
# 0.3 / 2780 with guard false. Steering 0.349 / 0.315, converter t1b + t1b_converter_teleop_t3_2dec.yaml, brake 5 A,
# low-visibility waiver at the run speed.
# 13 Dec (Moatasem): race 2.0 ONLY as `race 2.0 --profile` (flat 2.0 in the 1.06 1/m corner = 4.2 m/s^2 sideways):
# vesc_t3_erpm18510.yaml (brake_max 15), t1b_converter_teleop_t3_2dec_brake15A.yaml (brake_table [0, 15] = 15 A at
# every stop; brake_current_a:=5.0 stays on the line), guard speed-dependent with guard_decel_mps2:=2.2 (from the 12 Dec
# 15 A stops: smallest decel 2.64 / 1.2). Every other AUTO speed: 5 A and the files above, unchanged. Nothing above 2.0.
# 17 Dec (Moatasem, approved): race 2.5 / 3.0 exactly like 2.0 (`race 2.5 --profile`, `race 3.0 --profile` only): 15 A
# converter file, guard speed-dependent with guard_decel_mps2:=2.2, VESC vesc_t3_erpm23140.yaml / vesc_t3_erpm27750.yaml
# (= vesc_t3_erpm18510.yaml except the ERPM limit). Each behind the auto_supervisor 15 A floor brake gate at that speed
# (2.5: 12 Dec stops; 3.0: needs `session.sh brake 3.0 15` + judge first). Nothing above 3.0; map / ftg-shadow unchanged.
# 13 Dec: every phase that starts the stack (map, race, brake) and ftg-shadow refuses unless 25 W + jetson_clocks
# (all 6 CPU cores scaling_min_freq = scaling_max_freq; jetson_clocks resets at every boot, a battery change is a
# boot; 12 Dec without it: 44 ms per driver decision instead of 11). Fix: sudo nvpmodel -m 1 && sudo jetson_clocks.
# ftg-shadow runs with compute_on_scan false under nice -n 10. stop also checks the run's ftg_shadow / ekf_inputs bags.
# Nothing here changes a safety check: the mux, guard, supervisor, brake gate and KILL buttons are the launch's own.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
EVID="${SESSION_EVIDENCE:-$HOME/f1tenth_hw_evidence}"
STATE_DIR="$EVID/session"
STATE="$STATE_DIR/current.env"
TMUX_SESSION=car
CFG="$REPO/config/real_car"
PREFIX="cd $REPO && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh"
DRY="${SESSION_DRY_RUN:-0}"
# 22 Dec (C): every SESSION_* variable set in the environment, taken before any default below (RUNNING banner);
# SESSION_MANAGER is the desktop's X session manager, not ours
SESSION_ENV_SET="$(env | grep -E '^SESSION_[A-Za-z0-9_]*=' | grep -v '^SESSION_MANAGER=' | sort)"

say() { printf '\033[1m%s\033[0m\n' "$*"; }
CAR_HOST=ftenth-desktop
host_guard() {   # 21 Dec (F2): command -> 0 when it may run here; refused (exit 2) on another host unless SESSION_ALLOW_HOST=1
    local h="${SESSION_HOSTNAME:-$(hostname 2>/dev/null)}"
    case "$1" in clean|map|race|brake|ftg-shadow|run|stop) ;; *) return 0 ;; esac
    [ "$DRY" = 1 ] && return 0
    [ "$h" = "$CAR_HOST" ] && return 0
    if [ "${SESSION_ALLOW_HOST:-0}" = 1 ]; then
        printf '\033[31mHOST %s IS NOT THE CAR (%s): session.sh %s runs anyway (SESSION_ALLOW_HOST=1)\033[0m\n' "$h" "$CAR_HOST" "$1" >&2
        return 0
    fi
    printf '\033[31mREFUSED: session.sh %s starts / stops ROS processes and this host is %s, not the car (%s). Run it on the Jetson (ssh ftenth@10.119.56.86), or session.sh print %s for a dry run; SESSION_ALLOW_HOST=1 only if you mean this machine.\033[0m\n' "$1" "$h" "$CAR_HOST" "$1" >&2
    exit 2
}
die() { printf '\033[31mREFUSED: %s\033[0m\n' "$*" >&2; exit 2; }

# ------------------------------------------------------------------ per-speed values (6 Dec, unchanged)
auto_vesc() {   # speed [race|race_profile] -> VESC yaml (AUTO); 12 Dec: 1.5 only with race; 13 Dec: 2.0 only race --profile;
                # 17 Dec: 2.5 / 3.0 only race --profile, as 2.0
    case "$1" in
        0.3) echo vesc_t3_erpm2780.yaml ;; 0.5) echo vesc_t3_erpm4630.yaml ;;
        0.7) echo vesc_t3_erpm6480.yaml ;; 1.0) echo vesc_t3_erpm9250.yaml ;;
        1.5) case "${2:-}" in race|race_profile) echo vesc_t3_erpm13880.yaml ;; *) return 1 ;; esac ;;
        2.0) [ "${2:-}" = race_profile ] || return 1; echo vesc_t3_erpm18510.yaml ;;
        2.5) [ "${2:-}" = race_profile ] || return 1; echo vesc_t3_erpm23140.yaml ;;
        3.0) [ "${2:-}" = race_profile ] || return 1; echo vesc_t3_erpm27750.yaml ;;
        *) return 1 ;;
    esac
}
auto_guard() { case "$1" in 1.0|1.5|2.0|2.5|3.0) echo true ;; *) echo false ;; esac; }
auto_conv() {   # speed -> converter params file; 13 Dec: 2.0 = the 15 A brake_table file (17 Dec: 2.5 / 3.0 too), every other speed 5 A
    case "$1" in 2.0|2.5|3.0) echo t1b_converter_teleop_t3_2dec_brake15A.yaml ;; *) echo t1b_converter_teleop_t3_2dec.yaml ;; esac
}
auto_brake_a() { case "$1" in 2.0|2.5|3.0) echo 15 ;; *) echo 5 ;; esac; }
GUARD_DECEL_2_0=2.2   # 13 Dec (2d): 12 Dec 15 A stops 120345 / 121109, largest of wheels / ttr / RF2O / EKF per stop,
                      # decel v^2 / (2 (d - 0.10 v)), smallest 2.64 m/s^2 / 1.2 = 2.20, rounded down to 0.1
auto_guard_decel() { case "$1" in 2.0|2.5|3.0) echo "$GUARD_DECEL_2_0" ;; *) return 1 ;; esac; }   # race 2.0 / 2.5 / 3.0 only
AUTO_SPEEDS="only 0.3 / 0.5 / 0.7 / 1.0 (1.5: session.sh race only; 2.0 / 2.5 / 3.0: session.sh race <v> --profile only; nothing above 3.0)"

auto_launch_cmd() {   # speed [noslam [profile]] -> the 6 Dec AUTO launch line (11 Dec: noslam -> + slam:=false, race
                      # phase; 12 Dec: 1.5 only with noslam = the race phase; 13 Dec: 2.0 only with noslam + profile:
                      # vesc_t3_erpm18510, the 15 A converter file, + guard_decel_mps2:=2.2)
    local v="$1" vesc guard ctx="" dec
    [ "${2:-}" = noslam ] && ctx=race && [ -n "${3:-}" ] && ctx=race_profile
    vesc=$(auto_vesc "$v" "$ctx") || die "AUTO speed $v: $AUTO_SPEEDS"
    guard=$(auto_guard "$v")
    dec=$(auto_guard_decel "$v") && dec=" guard_decel_mps2:=$dec" || dec=""
    echo "ros2 launch $REPO/tools/real_car_tests/real_car_test.launch.py enable_real_actuation:=true enable_autonomous_actuation:=true safety_mode:=autonomy max_speed_mps:=$v auto_low_visibility_test:=true auto_low_visibility_max_speed_mps:=$v max_steer_left_rad:=0.349 max_steer_right_rad:=0.315 vesc_yaml:=$CFG/$vesc converter:=t1b stop_method:=brake brake_current_a:=5.0 converter_params_file:=$CFG/$(auto_conv "$v") odom_source:=ekf guard_speed_dependent:=$guard${2:+$( [ "$2" = noslam ] && echo ' slam:=false')}$dec"
}

brake_files() {   # speed current -> "VESC CONVERTER" (BRAKE_TABLE_TEST_PLAN.md + the 6 Dec 2.0 / 2.5 files; 17 Dec 3.0 at 15 A only)
    local v="$1" a="$2" vesc conv
    case "$a" in
        5) conv=t1b_converter_teleop_t3_2dec.yaml ;;
        8|10|12|15) conv=t1b_converter_teleop_t3_2dec_brake${a}A.yaml ;;
        *) return 1 ;;
    esac
    case "$v:$a" in
        1.0:5|1.0:8|1.0:10) vesc=vesc_teleop_erpm12620.yaml ;;
        1.5:5|1.5:8|1.5:10) vesc=vesc_teleop_erpm13880.yaml ;;
        1.0:12|1.0:15|1.5:12|1.5:15) vesc=vesc_teleop_erpm13880_brake15.yaml ;;
        2.0:*) vesc=vesc_teleop_erpm18510_brake15.yaml ;;
        2.5:*) vesc=vesc_teleop_erpm23140_brake15.yaml ;;
        3.0:15) vesc=vesc_teleop_erpm27750_brake15.yaml ;;
        *) return 1 ;;
    esac
    echo "$vesc $conv"
}

brake_launch_cmd() {   # speed current -> the 6 Dec PS4 brake-test launch line (11 Dec: + odom_source:=ekf, so the
                       # EKF runs and the teleop bag's /ekf/odom gives teleop_onset.py a third stop measure)
    local f
    f=$(brake_files "$1" "$2") || die "brake test: speed 1.0 / 1.5 / 2.0 / 2.5 and current 5 / 8 / 10 / 12 / 15 A, or 3.0 at 15 A, only"
    set -- "$1" "$2" $f
    echo "ros2 launch $REPO/tools/real_car_tests/real_car_test.launch.py enable_real_actuation:=true safety_mode:=teleop max_speed_mps:=$1 max_steer_rad:=0.28 vesc_yaml:=$CFG/$3 converter:=t1b stop_method:=brake brake_current_a:=5.0 converter_params_file:=$CFG/$4 odom_source:=ekf"
}

# 14 Dec: opt-in implementation switches of the launch, chosen by environment variables; the defaults are today's
# behaviour. ekf_inputs always printed on the launch line. Validated before anything starts (check_switches).
SESSION_EKF_INPUTS="${SESSION_EKF_INPUTS:-python}"     # python (ekf_shadow_inputs.py) | cpp (f1tenth_ekf_inputs)
SESSION_PS4_LINK="${SESSION_PS4_LINK:-python}"         # python (LinkWatch thread) | cpp (ps4_link_node heartbeat)
# 14 Dec (B / D): printed on the launch line only when not the default (the default lines stay as they were)
SESSION_IMU_IMPL="${SESSION_IMU_IMPL:-python}"         # python (f1tenth_imu bmi160_node) | cpp (f1tenth_imu_cpp)
SESSION_GUARD_IMPL="${SESSION_GUARD_IMPL:-python}"     # python (numpy guard) | cpp (f1tenth_guard_cpp, mux refuses w/o it)
SESSION_MUX_FORWARD="${SESSION_MUX_FORWARD:-0}"        # 0 (20 Hz mux timer) | 1 (mux ticks on each driver command, <= 50/s)
# 17 Dec (G6): mux guard length / path (G1 / G2). brake_table: the brake-table length (config/real_car/brake_table.yaml)
# at the phase's brake current (auto_brake_a: 15 A for race 2.0 / 2.5 / 3.0, else 5 A); plan: race (Pure Pursuit) only,
# the map phase's wall follower / FTG publish no plan (arc). Printed by every AUTO phase.
# 22 Dec: default SESSION_GUARD_LENGTH brake_table (was fixed; the car ran brake_table since 17 Dec only through the
# Jetson's ~/.bashrc export). SESSION_GUARD_LENGTH=fixed = the mux's fixed 0.80 m / speed-dependent guard (nothing passed).
SESSION_GUARD_LENGTH="${SESSION_GUARD_LENGTH:-brake_table}"   # brake_table (default, 22 Dec) | fixed (0.80 m / speed-dependent)
# 23 Dec (Moatasem): default plan (the race line); it applies only in race with Pure Pursuit / MPC (the only driver
# that publishes /pure_pursuit/plan), every other phase / driver stays arc. arc = the commanded-steer arc (22 Dec).
SESSION_GUARD_PATH_USER="${SESSION_GUARD_PATH:-}"
SESSION_GUARD_PATH="${SESSION_GUARD_PATH:-arc}"         # arc (default again 23 Dec 17:10, Moatasem: G3f clean) | plan (zone moved by the commanded steer: false stops, off until fixed)
guard_switches() {   # speed phase(map|race) -> the launch arguments of SESSION_GUARD_LENGTH / SESSION_GUARD_PATH
    local sw=""
    [ "$SESSION_GUARD_LENGTH" = brake_table ] || { echo ""; return 0; }
    sw=" guard_length_mode:=brake_table guard_brake_current_a:=$(auto_brake_a "$1")"
    [ "$SESSION_GUARD_PATH" = plan ] && [ "${2:-}" = race ] && [ "${SESSION_RACE_DRIVER:-pure_pursuit}" = pure_pursuit ] && sw+=" guard_path_source:=plan"
    echo "$sw"
}
guard_say() {   # speed phase -> one printed line
    say "[guard] SESSION_GUARD_LENGTH=$SESSION_GUARD_LENGTH SESSION_GUARD_PATH=$SESSION_GUARD_PATH -> mux:$(guard_switches "$1" "$2")$( [ "$SESSION_GUARD_LENGTH" = fixed ] && echo ' (none: fixed 0.80 m / speed-dependent, arc = today)')$( [ "$SESSION_GUARD_PATH" = plan ] && { [ "$2" != race ] || [ "${SESSION_RACE_DRIVER:-pure_pursuit}" != pure_pursuit ]; } && echo ' (no PP plan here: arc)')"
}
# 22 Dec (C): RUNNING banner, one bold line right before the stack starts (map / race / brake), then "set: SESSION_X=..."
# for every SESSION_* of the environment. The guard length comes from the mux's own functions (physical_path_guard:
# brake_table_length on config/real_car/brake_table.yaml, or the fixed / speed-dependent travel with the phase's decel).
guard_len() {   # speed -> the AUTO guard length at that speed, metres (2 decimals, * = extrapolated), "?" if unreadable
    local v="$1" dec
    dec=$(auto_guard_decel "$v") || dec=1.0
    python3 - "$SESSION_GUARD_LENGTH" "$v" "$(auto_brake_a "$v")" "$(auto_guard "$v")" "$dec" \
        "$HERE/../../config/real_car/brake_table.yaml" "$HERE/../../src/f1tenth_bringup/scripts" <<'PY' 2>/dev/null || echo "?"
import sys
mode, v, a, sd, dec, yml, scripts = sys.argv[1:]
sys.path.insert(0, scripts)
import physical_path_guard as pg
v = float(v)
if mode == 'brake_table':
    L = pg.brake_table_length(pg.load_brake_table(yml), float(a), v, v)
    print('%.2f%s' % (L['length_m'], '*' if L['extrapolated'] else ''))
elif sd == 'true':
    print('%.2f' % pg.speed_dependent_travel(v, decel_mps2=float(dec)))
else:
    print('%.2f' % pg.LOOKAHEAD_TRAVEL_M)
PY
}
last_param() {   # name "args" default -> the value of the last "name:=value" in args (later -p wins), else default
    local v
    v=$(printf '%s\n' "$2" | grep -oE "(^|[[:space:]])$1:=[^[:space:]]+" | tail -1 | sed "s/.*$1:=//")
    echo "${v:-$3}"
}
running_banner() {   # phase speed [profile] [map_dir] [path_csv] -> the RUNNING line + the set: lines
    local ph="$1" v="$2" prof="${3:-}" md="${4:-}" path="${5:-}" drv steer guard mapl="-" line="-" m rd=pure_pursuit
    # SESSION_RACE_DRIVER only where this session.sh has the behaviour driver (ahmad/behavior*: behavior_cmd); on a
    # branch without it a leftover export must not print "behavior" while Pure Pursuit runs
    declare -F behavior_cmd >/dev/null && rd="${SESSION_RACE_DRIVER:-pure_pursuit}"
    case "$ph" in
        map) m=$(last_param mode "-p mode:=wall ${SESSION_DRIVER_ARGS:-}" wall)
             case "$m" in wall) drv="wall follower" ;; ftg) drv=FTG ;; *) drv="reactive mode $m" ;; esac
             steer="-" ;;
        race) drv="$rd"
              if [ "$drv" = pure_pursuit ]; then
                  [ "$SESSION_PP_IMPL" = cpp ] && drv="pure_pursuit (C++)"
                  case "$(last_param controller "${SESSION_PP_ARGS:-}" pp)" in
                      mpc) steer=MPC ;; mpc_shadow) steer="PP (MPC in shadow)" ;; *) steer=PP ;; esac
              else
                  steer="$drv (own)"
              fi
              mapl="${md%/}"; [ "$(basename "$mapl")" = final ] && mapl="$(basename "$(dirname "$mapl")")/final" || mapl=$(basename "$mapl")
              line=$(basename "${path:--}") ;;
        brake) drv="PS4 teleop (run_test.py teleop_ps4)"; steer="-" ;;
    esac
    if [ "$ph" = brake ]; then
        guard="- (teleop brake test: the mux front gates only WARN)"
    else
        local src="$SESSION_GUARD_PATH"
        [ "$src" = plan ] && { [ "$ph" != race ] || [ "$rd" != pure_pursuit ]; } && src="arc (plan: Pure Pursuit race only)"
        [ "$SESSION_GUARD_LENGTH" = fixed ] && src="arc"
        guard="$SESSION_GUARD_LENGTH / $src ($v m/s -> $(guard_len "$v") m)"
    fi
    say "RUNNING: $ph $v${prof:+ --profile} | driver $drv | steering $steer | guard $guard | map $mapl | line $line | host ${SESSION_HOSTNAME:-$(hostname 2>/dev/null)}"
    if [ -n "$SESSION_ENV_SET" ]; then printf '%s\n' "$SESSION_ENV_SET" | sed 's/^/set: /'; else echo "set: (no SESSION_* in the environment: every default)"; fi
}
check_switches() {   # -> refuse (exit 2) on a value outside the allowed set
    case "$SESSION_EKF_INPUTS" in python|cpp) ;; *) die "SESSION_EKF_INPUTS must be python or cpp, got '$SESSION_EKF_INPUTS'" ;; esac
    case "$SESSION_PS4_LINK" in python|cpp) ;; *) die "SESSION_PS4_LINK must be python or cpp, got '$SESSION_PS4_LINK'" ;; esac
    case "$SESSION_IMU_IMPL" in python|cpp) ;; *) die "SESSION_IMU_IMPL must be python or cpp, got '$SESSION_IMU_IMPL'" ;; esac
    case "$SESSION_GUARD_IMPL" in python|cpp) ;; *) die "SESSION_GUARD_IMPL must be python or cpp, got '$SESSION_GUARD_IMPL'" ;; esac
    case "$SESSION_MUX_FORWARD" in 0|1) ;; *) die "SESSION_MUX_FORWARD must be 0 or 1, got '$SESSION_MUX_FORWARD'" ;; esac
    case "$SESSION_GUARD_LENGTH" in fixed|brake_table) ;; *) die "SESSION_GUARD_LENGTH must be fixed or brake_table, got '$SESSION_GUARD_LENGTH'" ;; esac
    case "$SESSION_GUARD_PATH" in arc|plan) ;; *) die "SESSION_GUARD_PATH must be arc or plan, got '$SESSION_GUARD_PATH'" ;; esac
    case "$SESSION_PP_IMPL" in python|cpp) ;; *) die "SESSION_PP_IMPL must be python or cpp, got '$SESSION_PP_IMPL'" ;; esac
    case "$SESSION_PP_HZ" in '') ;; *[!0-9]*) die "SESSION_PP_HZ must be an integer 20..50 Hz (or empty), got '$SESSION_PP_HZ'" ;;
        *) [ "$SESSION_PP_HZ" -ge 20 ] && [ "$SESSION_PP_HZ" -le 50 ] || die "SESSION_PP_HZ must be 20..50 Hz, got '$SESSION_PP_HZ'" ;; esac
    [ "$SESSION_GUARD_PATH_USER" != plan ] || [ "$SESSION_GUARD_LENGTH" = brake_table ] || die "SESSION_GUARD_PATH=plan needs SESSION_GUARD_LENGTH=brake_table"
    case "$SESSION_R1" in toggle|hold) ;; *) die "SESSION_R1 must be toggle or hold, got '$SESSION_R1'" ;; esac
    case "$SESSION_AUTO_RESUME" in 0|1) ;; *) die "SESSION_AUTO_RESUME must be 0 or 1, got '$SESSION_AUTO_RESUME'" ;; esac
    case "$SESSION_LINE" in ga|centre) ;; *) die "SESSION_LINE must be ga or centre, got '$SESSION_LINE'" ;; esac
    case "$SESSION_START" in ''|auto) ;; *) die "SESSION_START must be empty or auto, got '$SESSION_START'" ;; esac
    [ -z "$SESSION_START" ] || [ -z "$SESSION_START_S$SESSION_START_POSE" ] || die "SESSION_START=auto with SESSION_START_S / SESSION_START_POSE: pick one"
    # 20 Dec: the MPC (controller:=mpc / mpc_shadow) lives only in the Python driver; the C++ port has no such parameter
    case "${SESSION_PP_ARGS:-}" in *controller:=mpc*) [ "$SESSION_PP_IMPL" = python ] || die "controller:=mpc / mpc_shadow needs SESSION_PP_IMPL=python (the C++ port has no MPC)" ;; esac
    # 21 Dec: the reactive box speed (box_speed:=shadow / on) lives only in the Python driver too
    case "${SESSION_PP_ARGS:-}" in *box_speed:=*) [ "$SESSION_PP_IMPL" = python ] || die "box_speed needs SESSION_PP_IMPL=python (the C++ port has no box speed)" ;; esac
    # 23 Dec: the fuzzy speed supervisor (fuzzy_speed:=shadow / on, AI project) lives only in the Python driver too
    case "${SESSION_PP_ARGS:-}" in *fuzzy_speed:=*) [ "$SESSION_PP_IMPL" = python ] || die "fuzzy_speed needs SESSION_PP_IMPL=python (the C++ port has no fuzzy speed)" ;; esac
    case "$SESSION_JOY_COALESCE_MS" in ''|*[!0-9]*) die "SESSION_JOY_COALESCE_MS must be an integer 1..20 ms, got '$SESSION_JOY_COALESCE_MS'" ;; esac
    [ "$SESSION_JOY_COALESCE_MS" -ge 1 ] && [ "$SESSION_JOY_COALESCE_MS" -le 20 ] || die "SESSION_JOY_COALESCE_MS must be 1..20 ms (autorepeat 50 Hz = 20 ms), got '$SESSION_JOY_COALESCE_MS'"
}
stack_switches() {   # -> the launch arguments of the switches (appended to every stack launch line)
    local sw=" ekf_inputs:=$SESSION_EKF_INPUTS"
    [ "$SESSION_IMU_IMPL" = python ] || sw+=" imu_impl:=$SESSION_IMU_IMPL"
    [ "$SESSION_GUARD_IMPL" = python ] || sw+=" guard_impl:=$SESSION_GUARD_IMPL"
    [ "$SESSION_MUX_FORWARD" = 0 ] || sw+=" mux_forward_on_arrival:=true"
    echo "$sw"
}

# 14 Dec (G2): ps4_link_node (C++ hidraw heartbeat, /ps4/hidraw_link) next to joy_node in every phase that starts
# joy_node, on the controller's hidraw node found by the controller check's own discovery (run_test.py
# --ps4-hidraw-path); no controller / no hidraw = the phase is refused before anything starts. Read-only; the
# supervisor / runner uses it with SESSION_PS4_LINK=cpp (saved with the phase), LinkWatch otherwise.
PS4_HIDRAW=""
find_ps4_hidraw() {   # -> sets PS4_HIDRAW or refuses (exit 2)
    if [ "$DRY" = 1 ]; then PS4_HIDRAW="<hidraw of the DS4: run_test.py --ps4-hidraw-path>"; return 0; fi
    say "[ps4] python3 tools/real_car_tests/run_test.py --ps4-hidraw-path"
    PS4_HIDRAW=$(cd "$REPO" && python3 tools/real_car_tests/run_test.py --ps4-hidraw-path) || die "PS4 controller: no hidraw node (see the line above): pair / connect the controller, then the same session.sh command"
    echo "  controller hidraw: $PS4_HIDRAW"
}
ps4_link_cmd() { echo "ros2 run f1tenth_ps4_link ps4_link_node --ros-args -p hidraw_path:=$1"; }

# 14 Dec (C2): joy_node coalesce_interval_ms from SESSION_JOY_COALESCE_MS (default 20, Moatasem agreed; 1 = joy_node's
# own default = the old line's behaviour). Buttons / hats are published at once in joy 3.3.0 (not coalesced).
# NOTE (C1, joy 3.3.0 source + 13 Dec bag): the axis path publishes in the same loop pass that sets publish_soon_,
# so the interval is not enforced (41.7 % of /ps4/joy intervals < 1 ms with the default 1): E4 measures the real
# rate on the Jetson. autorepeat 50 Hz keeps the gap <= 20 ms (joy_ttl_s 0.20, check_max_gap_s 0.10).
SESSION_JOY_COALESCE_MS="${SESSION_JOY_COALESCE_MS:-20}"
JOY_CMD="ros2 run joy joy_node --ros-args -r joy:=/ps4/joy -p device_id:=0 -p autorepeat_rate:=50.0 -p deadzone:=0.0 -p sticky_buttons:=false -p coalesce_interval_ms:=$SESSION_JOY_COALESCE_MS"
odom_monitor_cmd() { echo "mkdir -p $EVID/odom_consistency && python3 tools/real_car_tests/odom_consistency_monitor.py --log $EVID/odom_consistency/\$(date +%Y%m%d).jsonl"; }
wall_driver_cmd() {   # speed -> the 6 Dec wall driver (153820 / 154502 driver_params)
    echo "python3 tools/real_car_tests/reactive_driver.py --ros-args -p mode:=wall -p speed_mps:=$1 -p lookahead_m:=0.8 -p lane_width_m:=1.7 -p wall_distance_m:=1.0 -p side_wall_max_angle_deg:=75.0${SESSION_DRIVER_ARGS:+ $SESSION_DRIVER_ARGS}"
}
amcl_cmd() {   # map_yaml [x y yaw_rad] -> AMCL shadow (tuned, seed 0,0,0 = the tape, std 0.10 m / 5 deg, recorded);
               # 23 Dec: with a start pose (SESSION_START_S / SESSION_START_POSE) the seed is that pose, std 0.15 m / 8 deg
    if [ -n "${2:-}" ]; then
        echo "ros2 launch $REPO/tools/real_car_tests/amcl_shadow.launch.py config:=tuned_20261205 map_yaml:=$1 init_x:=$2 init_y:=$3 init_yaw:=$4 init_xy_std:=0.15 init_yaw_std_deg:=8.0 record:=$EVID/real_car_tests/\$(date +%Y%m%d_%H%M%S)_amcl_shadow"
        return 0
    fi
    echo "ros2 launch $REPO/tools/real_car_tests/amcl_shadow.launch.py config:=tuned_20261205 map_yaml:=$1 init_x:=0.0 init_y:=0.0 init_yaw:=0.0 init_xy_std:=0.10 init_yaw_std_deg:=5.0 record:=$EVID/real_car_tests/\$(date +%Y%m%d_%H%M%S)_amcl_shadow"
}
start_pose() {   # path_csv -> "x y yaw_rad" of SESSION_START_S (on the line, interpolated) or SESSION_START_POSE; empty =
                 # the tape (23 Dec). Exit 1 + text on a bad value.
    [ -n "$SESSION_START_S" ] && [ -n "$SESSION_START_POSE" ] && { echo "set SESSION_START_S or SESSION_START_POSE, not both" >&2; return 1; }
    [ -n "$SESSION_START_S$SESSION_START_POSE" ] || return 0
    python3 - "$1" "$SESSION_START_S" "$SESSION_START_POSE" <<'PY'
import csv, math, sys
p, s_txt, pose = sys.argv[1:]
if pose:
    try:
        x, y, yd = (float(v) for v in pose.replace(',', ' ').split())
    except ValueError:
        sys.exit('SESSION_START_POSE must be "x y yaw_deg", got %r' % pose)
    print('%.4f %.4f %.5f' % (x, y, math.radians(yd)))
    sys.exit(0)
try:
    s0 = float(s_txt)
except ValueError:
    sys.exit('SESSION_START_S must be metres along the line, got %r' % s_txt)
r = [(float(a['x']), float(a['y'])) for a in csv.DictReader(open(p))]
S = [0.0]
for i in range(1, len(r)):
    S.append(S[-1] + math.hypot(r[i][0] - r[i - 1][0], r[i][1] - r[i - 1][1]))
L = S[-1] + math.hypot(r[0][0] - r[-1][0], r[0][1] - r[-1][1])      # closed line
if not 0.0 <= s0 < L:
    sys.exit('SESSION_START_S %.2f outside the line 0 .. %.2f m' % (s0, L))
pts = r + [r[0]]
S.append(L)
i = max(k for k in range(len(S) - 1) if S[k] <= s0)
f = (s0 - S[i]) / max(S[i + 1] - S[i], 1e-9)
x = pts[i][0] + f * (pts[i + 1][0] - pts[i][0])
y = pts[i][1] + f * (pts[i + 1][1] - pts[i][1])
print('%.4f %.4f %.5f' % (x, y, math.atan2(pts[i + 1][1] - pts[i][1], pts[i + 1][0] - pts[i][0])))
PY
}
PP_RACE_DEFAULTS="-p lookahead_gain_s:=0.8 -p lookahead_max_m:=2.2"   # 14 Dec (F3): Moatasem 13 Dec, every race
PP_RACE_PROFILE_DEFAULTS="-p accel_mps2:=1.5 -p a_accel_mps2:=1.5 -p a_lat_mps2:=2.0"   # 23 Dec 17:10 (Moatasem): Pure Pursuit / MPC race --profile = the G3f / 22 Dec settings (start ramp 1.5, profile accel 1.5, a_lat 2.0); SESSION_PP_ARGS after them wins
# 17 Dec (P5): SESSION_PP_IMPL python (default: pure_pursuit_driver.py, the line exactly as before) | cpp
# (f1tenth_pure_pursuit_cpp pure_pursuit_driver: same node name / parameters / topics, proven equal: P2);
# SESSION_PP_HZ empty (default: python 20 Hz = its own default, nothing passed; cpp PP_CPP_HZ_DEFAULT) | 20..50 =
# publish_hz. Printed by the race phase ([pp]); SESSION_PP_ARGS still comes last (later -p wins).
SESSION_PP_IMPL="${SESSION_PP_IMPL:-python}"
SESSION_PP_HZ="${SESSION_PP_HZ:-}"
PP_CPP_HZ_DEFAULT=20   # P4 (17 Dec, laptop i5-10210U, 183038 inputs replayed): C++ 6.8 / 8.3 / 13.4 % of a core at
                       # 20 / 40 / 50 Hz (Python ~43 % at any rate, mostly its TF listener); a Jetson core ~2x slower ->
                       # ~14 % at 20 Hz, ~17 % at 40 Hz: 20 Hz keeps it under 15 %. SESSION_PP_HZ=40 after a Jetson measure.
pp_hz() {   # -> the publish_hz to pass ("" = the driver's own 20 Hz)
    if [ -n "$SESSION_PP_HZ" ]; then echo "$SESSION_PP_HZ"; elif [ "$SESSION_PP_IMPL" = cpp ]; then echo "$PP_CPP_HZ_DEFAULT"; fi
}
pp_cmd() {   # path_csv speed [profile] -> Pure Pursuit (no max_amcl_age_s override: 10 Dec start fix); 11 Dec
             # profile: speed_profile:=true v_max_mps:=<speed>, a_lat_mps2 the driver's own (1.5); 14 Dec: the race
             # lookahead defaults, then SESSION_PP_ARGS (later -p wins, so it can override them)
    local exe="python3 tools/real_car_tests/pure_pursuit_driver.py" hz
    [ "$SESSION_PP_IMPL" = cpp ] && exe="ros2 run f1tenth_pure_pursuit_cpp pure_pursuit_driver"
    hz=$(pp_hz)
    echo "$exe --ros-args -p path_csv:=$1 -p speed_mps:=$2${3:+ -p speed_profile:=true -p v_max_mps:=$2 $PP_RACE_PROFILE_DEFAULTS} $PP_RACE_DEFAULTS${hz:+ -p publish_hz:=$hz.0}${SESSION_PP_ARGS:+ $SESSION_PP_ARGS}"
}
pp_say() { say "[pp] SESSION_PP_IMPL=$SESSION_PP_IMPL SESSION_PP_HZ=${SESSION_PP_HZ:-<unset>} -> $( [ "$SESSION_PP_IMPL" = cpp ] && echo 'C++ f1tenth_pure_pursuit_cpp' || echo 'Python pure_pursuit_driver.py') at $(h=$(pp_hz); echo "${h:-20} Hz${h:+ (publish_hz passed)}")"; }
map_pub_cmd() {   # map_yaml -> the saved map on /map every 2 s (race without live SLAM; the mux's MAP_TTL is 8 s)
    echo "python3 tools/real_car_tests/map_republisher.py --ros-args -p map_yaml:=$1"
}
ftg_cap() {   # speed -> ftg_unknown_speed_mps: 0.2 at 0.3 m/s; from 0.5 m/s = the speed (no extra cap)
    case "$1" in 0.3) echo 0.2 ;; 0.5|0.7|1.0) echo "$1" ;; *) return 1 ;; esac
}
# 16 Dec (Ahmad): opt-in race driver. SESSION_RACE_DRIVER=behavior runs behavior_driver.py (planner on the race path
# + FTG fallback + behaviour FSM; boxes; moving objects only with SESSION_BEHAVIOR_ARGS="-p moving:=true") instead of
# Pure Pursuit, at 0.3 / 0.5 / 0.7 / 1.0 m/s only (no --profile). Default pure_pursuit = today's race line unchanged.
SESSION_RACE_DRIVER="${SESSION_RACE_DRIVER:-pure_pursuit}"   # pure_pursuit | behavior
# 23 Dec (Moatasem), set on the phase line (terminal 1), saved with the phase, passed to the supervisor by `run`:
SESSION_R1="${SESSION_R1:-toggle}"                 # toggle (default: press R1 = drive, press again = brake) | hold
SESSION_AUTO_RESUME="${SESSION_AUTO_RESUME:-1}"    # 1 (default, 23 Dec 13:45 Moatasem) = drive on after a guard stop once the line is clear | 0
SESSION_LINE="${SESSION_LINE:-ga}"                 # ga (default: a path_*_ga.csv / maps_<date>*_ga folder when there is
                                                   # one) | centre (the centre line, as before)
SESSION_START_S="${SESSION_START_S:-}"             # empty (default: the tape, map origin) | metres along the race line
SESSION_START_POSE="${SESSION_START_POSE:-}"       # empty | "x y yaw_deg" in the map frame (AMCL seed)
SESSION_START="${SESSION_START:-}"                 # empty | auto = the supervisor finds the car on the line (in a bend):
                                                   # options = search + seed AMCL, options again = arm (Pure Pursuit)
behavior_cmd() {   # path_csv map_yaml speed [profile] -> the behaviour driver (v_avoid 0.3 at most; FTG crawl = ftg_cap)
    local cap
    if [ -n "${4:-}" ]; then
        # 22 Dec (Ahmad): race speed with boxes. Speed profile up to <speed> (<= 3.0), the box cap (brakes to v_avoid
        # 0.5 m/s 1.0 m before a box on the line: 2.0 m/s^2 with the 15 A brake at 2.0 / 2.5 / 3.0, 1.0 at 5 A), goes
        # around, back up at 0.5 m/s^2; FTG never drives (fallback_action stop); look-ahead = the PP race defaults
        local a=1.0
        [ "$(auto_brake_a "$3")" = 15 ] && a=2.0
        echo "python3 tools/real_car_tests/behavior_driver.py --ros-args -p path_csv:=$1 -p map_yaml:=$2 -p speed_mps:=$3 -p speed_profile:=true -p v_avoid_mps:=0.5 -p box_a_brake_mps2:=$a -p box_d_res_m:=1.0 -p accel_up_mps2:=0.5 -p fallback_action:=stop -p ftg_unknown_speed_mps:=0.5 -p blocked_action:=stop $PP_RACE_DEFAULTS${SESSION_BEHAVIOR_ARGS:+ $SESSION_BEHAVIOR_ARGS}"
        return 0
    fi
    cap=$(ftg_cap "$3") || return 1
    echo "python3 tools/real_car_tests/behavior_driver.py --ros-args -p path_csv:=$1 -p map_yaml:=$2 -p speed_mps:=$3 -p v_avoid_mps:=0.3 -p ftg_unknown_speed_mps:=$cap -p blocked_action:=stop${SESSION_BEHAVIOR_ARGS:+ $SESSION_BEHAVIOR_ARGS}"
}
ftg_cmd() {   # speed -> Ahmad's ftg in SHADOW: own node name, output and status remapped away from the AUTO topics
    local cap
    cap=$(ftg_cap "$1") || die "ftg-shadow speed $1: only 0.3 / 0.5 / 0.7 / 1.0 (1.5: session.sh race only)"
    # 13 Dec: compute_on_scan false (timer only) and nice -n 10, so the shadow never competes with the AUTO stack
    echo "nice -n 10 python3 tools/real_car_tests/reactive_driver.py --ros-args -p mode:=ftg -p speed_mps:=$1 -p ftg_unknown_speed_mps:=$cap -p compute_on_scan:=false -r __node:=ftg_shadow -r /exploration/drive:=/drive_shadow -r /reactive_driver/status:=/ftg_shadow/status"
}
ftg_bag_cmd() { echo "ros2 bag record -o $1/ftg_shadow /drive_shadow /ftg_shadow/status"; }
ftg_info_problem() {   # `ros2 node info /ftg_shadow` text on stdin -> nothing (ok) or the first foreign entry
    awk '
        /^  Subscribers:/ {sec="sub"; next} /^  Publishers:/ {sec="pub"; next}
        /^  Service Servers:/ {sec="srv"; next} /^  Service Clients:/ {sec="cli"; next}
        /^  Action Servers:/ {sec="asrv"; next} /^  Action Clients:/ {sec="acli"; next}
        /^    \// { t=$1; sub(/:$/, "", t)
            ok = (sec=="sub" && (t=="/scan" || t=="/control/status" || t=="/parameter_events")) ||
                 (sec=="pub" && (t=="/drive_shadow" || t=="/ftg_shadow/status" || t=="/parameter_events" || t=="/rosout")) ||
                 (sec=="srv" && index(t, "/ftg_shadow/")==1)
            if (!ok) { print sec " " t; exit } }'
}

profile_report() {   # path_csv speed -> the PP speed profile: minimum speed and where (offline, no ROS)
    python3 - "$1" "$2" <<'PY'
import sys
sys.path.insert(0, 'tools/real_car_tests')
import numpy as np
import pure_pursuit_driver as pp
d = pp.DEFAULTS
path = pp.load_path(sys.argv[1])
v, inf = pp.speed_profile(path, float(sys.argv[2]), d['a_lat_mps2'], d['a_accel_mps2'], d['a_brake_mps2'])
vm = float(sys.argv[2])
i = int(np.argmin(v))
if v[i] < vm - 1e-6:
    where = 'minimum %.2f m/s at s %.2f m of %.2f (x %.2f, y %.2f, |curvature| %.3f 1/m); %d %% of the lap below v_max' % (
        v[i], path['s'][i], path['length'], path['x'][i], path['y'][i], abs(path['kappa'][i]),
        round(100.0 * np.mean(v < vm - 1e-6)))
else:
    j = int(np.argmax(np.abs(path['kappa'])))
    where = ('minimum %.2f m/s (flat: the tightest point, |curvature| %.3f 1/m at s %.2f m of %.2f (x %.2f, y %.2f), '
             'allows sqrt(a_lat / |k|) = %.2f >= v_max)' % (v[i], abs(path['kappa'][j]), path['s'][j], path['length'],
                                                            path['x'][j], path['y'][j],
                                                            (d['a_lat_mps2'] / max(abs(path['kappa'][j]), 1e-4)) ** 0.5))
print('speed profile v_max %.2f, a_lat %.2f m/s^2: %s; max %.2f m/s; lap %.1f s' % (vm, d['a_lat_mps2'], where, float(v.max()),
                                                                           inf['lap_time_s']))
PY
}

POWER_FIX="sudo nvpmodel -m 1 && sudo jetson_clocks"
POWER_CORES="${SESSION_CPU_CORES:-6}"   # Orin: 6 cores, each must be pinned (min = max)
power_check() {   # 11 Dec, read-only: nvpmodel 25 W and jetson_clocks applied (no sudo). Prints the fix; 1 = not ready
                  # 13 Dec: jetson_clocks = ALL 6 cores with scaling_min_freq == scaling_max_freq (fewer found = not on)
    local nvp="${SESSION_NVPMODEL:-nvpmodel}" root="${SESSION_SYSFS_ROOT:-}" conf="${SESSION_NVPMODEL_CONF:-/etc/nvpmodel.conf}"
    local out mode ok=0 c mn mx g n=0 id
    out=$($nvp -q 2>/dev/null) || out=""
    mode=$(printf '%s\n' "$out" | sed -n 's/^NV Power Mode: *//p' | head -1)
    if [ "$mode" = 25W ] || [ "$mode" = MODE_25W ]; then echo "  power mode: $mode (ok)"; else echo "  power mode: '${mode:-nvpmodel -q failed}' (want 25W)"; ok=1; fi
    for c in "$root"/sys/devices/system/cpu/cpu[0-9]*/cpufreq; do
        [ -r "$c/scaling_min_freq" ] || continue
        n=$((n + 1)); mn=$(cat "$c/scaling_min_freq"); mx=$(cat "$c/scaling_max_freq")
        [ "$mn" = "$mx" ] || { echo "  jetson_clocks: $(basename "$(dirname "$c")") min $mn != max $mx kHz (not applied)"; ok=1; break; }
    done
    [ "$n" -gt 0 ] || { echo "  jetson_clocks: no cpufreq in $root/sys/devices/system/cpu (not a Jetson?)"; ok=1; }
    [ $ok = 1 ] || [ "$n" = "$POWER_CORES" ] || { echo "  jetson_clocks: $n CPU cores with cpufreq, want all $POWER_CORES pinned (a core offline?)"; ok=1; }
    for g in "$root"/sys/class/devfreq/*gpu* "$root"/sys/class/devfreq/*ga10b*; do
        [ -r "$g/min_freq" ] || continue
        [ "$(cat "$g/min_freq")" = "$(cat "$g/max_freq")" ] || { echo "  jetson_clocks: GPU $(basename "$g") min $(cat "$g/min_freq") != max $(cat "$g/max_freq") (not applied)"; ok=1; }
    done
    [ $ok = 0 ] && { echo "  jetson_clocks: $n CPU cores at min = max (ok)"; return 0; }
    id=$(sed -n 's/.*POWER_MODEL ID=\([0-9]*\) NAME=25W.*/\1/p' "$conf" 2>/dev/null | head -1)
    echo "  FIX (then the same session.sh command again): $POWER_FIX"
    [ -n "$id" ] && [ "$id" != 1 ] && echo "  NOTE: $conf names 25W as ID $id, not 1: check before running the fix"
    return 1
}

power_gate() {   # phase -> 13 Dec: refuse unless 25 W + jetson_clocks (map, race, brake, ftg-shadow; no bypass)
    say "[power] 25 W + jetson_clocks (read-only: nvpmodel -q, all $POWER_CORES CPU cores scaling_min_freq = scaling_max_freq, GPU devfreq min = max)"
    if [ "$DRY" = 1 ]; then echo "  (print only: not checked)"; return 0; fi
    power_check || die "$1 needs 25 W and jetson_clocks (reset at every boot; a battery change is a boot): $POWER_FIX"
}

# ------------------------------------------------------------------ 14 Dec (F1): clock policy
# 13 Dec 150706 t = 51.8 s: the wall clock stepped +0.433 s (systemd-timesyncd steps offsets > 0.4 s at its first
# sync) and every ROS stamp jumped. Synchronized: leave NTP on (later corrections are small and slewed). Not
# synchronized with NTP on: turn NTP off for the session (sudo asks, like nvpmodel), marker file; session.sh stop
# turns it back on only if that marker exists. The policy is written to $STATE_DIR/clock.json (run_info.json clock).
TIMEDATECTL="${SESSION_TIMEDATECTL:-timedatectl}"
SUDO="${SESSION_SUDO:-sudo}"
clock_policy() {
    local sync ntp pol marker="$STATE_DIR/ntp_disabled_by_session"
    say "[clock] $TIMEDATECTL show -p NTPSynchronized --value; $TIMEDATECTL show -p NTP --value"
    if [ "$DRY" = 1 ]; then echo "  (print only: not checked; synchronized -> NTP left on; not synchronized + NTP on -> sudo timedatectl set-ntp false, back on at session.sh stop)"; return 0; fi
    sync=$($TIMEDATECTL show -p NTPSynchronized --value 2>/dev/null)
    ntp=$($TIMEDATECTL show -p NTP --value 2>/dev/null)
    if [ "$sync" = yes ]; then
        pol=ntp_on_synchronized_slewing; echo "clock: NTP synchronized, slewing only"
    elif [ "$ntp" = yes ]; then
        echo "clock: NOT synchronized and NTP on: a first sync could step the clock mid-run (13 Dec: +0.433 s, every ROS stamp jumped)."
        echo "  -> NTP off for this session: $SUDO timedatectl set-ntp false (session.sh stop turns it back on)"
        if $SUDO $TIMEDATECTL set-ntp false; then
            : > "$marker"; pol=ntp_off_by_session
        else
            echo "  set-ntp false FAILED (continuing): run it by hand: sudo timedatectl set-ntp false"; pol=ntp_on_unsynchronized_set_ntp_failed
        fi
    else
        pol=ntp_off_unsynchronized_left; echo "clock: not synchronized, NTP already off (no sync can step it); left as is"
    fi
    printf '{"ntp_synchronized": "%s", "ntp_on": "%s", "policy": "%s", "set_at": "%s"}\n' "${sync:-unknown}" "${ntp:-unknown}" "$pol" "$(date +%Y%m%d_%H%M%S)" > "$STATE_DIR/clock.json"
}
clock_restore() {   # session.sh stop: NTP back on only if this session turned it off
    local marker="$STATE_DIR/ntp_disabled_by_session"
    [ -f "$marker" ] || return 0
    say "[clock] $SUDO timedatectl set-ntp true   (turned off by session.sh at the phase start)"
    [ "$DRY" = 1 ] && return 0
    if $SUDO $TIMEDATECTL set-ntp true; then rm -f "$marker"; else echo "  set-ntp true FAILED: run it by hand: sudo timedatectl set-ntp true"; fi
}

# ------------------------------------------------------------------ 14 Dec (F2): CPU priorities
# After the phase's components are up: nice -5 for the control / estimation chain, +10 for recorders and monitors.
# Every thread of a process (renice -p acts on one thread on Linux). Negative nice needs sudo (asks); without it the
# exact command is printed and the phase goes on. Never chrt / real-time. SESSION_RENICE=0: off.
SESSION_RENICE="${SESSION_RENICE:-1}"
RENICE_HIGH=('physical_drive_mux\.py' 'vesc_driver_node' 'robot_localization/ekf_node' 'ekf_inputs_node' 'ekf_shadow_inputs\.py' 'rf2o_laser_odometry_node' 'nav2_amcl/amcl' 'bmi160_node' 'ps4_link_node' 'pure_pursuit_driver\.py' 'f1tenth_pure_pursuit_cpp/pure_pursuit_driver' 'behavior_driver\.py')
RENICE_LOW=('ros2 bag record' 'odom_consistency_monitor\.py' 'map_republisher\.py' '__node:=ftg_shadow')
pids_for() {   # pgrep -f pattern -> pids, without shells / tmux / sudo wrappers whose command line only names it
    local p c
    for p in $(pgrep -f -- "$1" 2>/dev/null); do
        [ "$p" = "$$" ] && continue
        c=$(ps -o comm= -p "$p" 2>/dev/null) || continue
        case "$c" in bash|sh|dash|tmux*|timeout|sudo|pgrep|ps|nice|setsid) continue ;; esac
        echo "$p"
    done
}
renice_one() {   # nice pattern...
    local n="$1" pat p tids cmd; shift
    for pat in "$@"; do
        for p in $(pids_for "$pat"); do
            tids=$(ls /proc/"$p"/task 2>/dev/null | tr '\n' ' ')
            [ -n "$tids" ] || continue
            if [ "$n" -lt 0 ]; then cmd="$SUDO renice -n $n -p $tids"; else cmd="renice -n $n -p $tids"; fi
            if $cmd >/dev/null 2>&1; then
                echo "  nice $(ps -o ni= -p "$p" | tr -d ' ') pid $p ($pat): $(ps -o args= -p "$p" | cut -c1-90)"
            else
                echo "  NOT reniced pid $p ($pat): run by hand: sudo renice -n $n -p $tids"
            fi
        done
    done
}
renice_stack() {   # [low] -> renice the running components (low = only the +10 list: recorders started later)
    [ "$SESSION_RENICE" = 0 ] && { echo "[renice] off (SESSION_RENICE=0)"; return 0; }
    say "[renice] -5: ${RENICE_HIGH[*]} | +10: ${RENICE_LOW[*]}  (all threads; sudo for -5; never chrt)"
    [ "$DRY" = 1 ] && return 0
    [ "${1:-}" = low ] || renice_one -5 "${RENICE_HIGH[@]}"
    renice_one 10 "${RENICE_LOW[@]}"
}
topic_tool_warning() {   # 14 Dec: ros2 topic hz / echo cost CPU on the Jetson during a race
    local p
    p=$(pgrep -f -- 'ros2 topic (hz|echo)' 2>/dev/null | while read -r x; do [ "$x" = "$$" ] || ps -o pid=,args= -p "$x"; done)
    [ -n "$p" ] && printf '\033[33mWARNING: ros2 topic hz / echo running (CPU on the Jetson; quit them before the race):\n%s\033[0m\n' "$p"
    return 0
}

newest_map_dir() {   # -> the .../maps_<date>*/final of the newest date that holds clean/map_clean.yaml and
                     # path/path_*.csv. 17 Dec (K): more than one usable map folder of that date -> refuse (exit 1) and
                     # list them on stderr (16 Dec 182002: `race 1.0` took maps_20261216 instead of maps_20261216c: the
                     # locale sort ignores the '/'). Byte order (LC_ALL=C), dates from the folder names.
    local d date newest="" usable=() all=()
    for d in $(ls -d "$EVID"/maps_* 2>/dev/null | LC_ALL=C sort); do
        date=$(basename "$d" | sed -n 's/^maps_\([0-9]\{8\}\).*/\1/p')
        [ -n "$date" ] || continue
        [ -f "$d/final/clean/map_clean.yaml" ] && ls "$d"/final/path/path_*.csv >/dev/null 2>&1 || continue
        [ -z "$newest" ] || [ "$date" \> "$newest" ] && newest="$date"
    done
    [ -n "$newest" ] || return 1
    for d in $(ls -d "$EVID"/maps_"$newest"* 2>/dev/null | LC_ALL=C sort); do
        all+=("$d")
        [ -f "$d/final/clean/map_clean.yaml" ] && ls "$d"/final/path/path_*.csv >/dev/null 2>&1 && usable+=("$d/final")
    done
    if [ "${#usable[@]}" -gt 1 ]; then          # 23 Dec: SESSION_LINE picks the one _ga folder (ga) or the one other (centre)
        local pick=()
        for d in "${usable[@]}"; do
            if [ "$SESSION_LINE" = ga ]; then ls "$d"/path/path_*_ga.csv >/dev/null 2>&1 && pick+=("$d")
            else ls "$d"/path/path_*_ga.csv >/dev/null 2>&1 || pick+=("$d"); fi
        done
        [ "${#pick[@]}" = 1 ] && { echo "${pick[0]}"; return 0; }
        { echo "more than one map folder of the newest date $newest (give the one to race on: session.sh race <speed> <.../final> [--profile]):"
          for d in "${all[@]}"; do echo "  $d$( [ -f "$d/final/clean/map_clean.yaml" ] && ls "$d"/final/path/path_*.csv >/dev/null 2>&1 && echo "/final   $(ls "$d"/final/path/path_*.csv | head -1 | xargs basename)" || echo '   (no usable map + path)')"; done; } >&2
        return 1
    fi
    echo "${usable[0]}"
}

pick_line() {   # final dir -> the path CSV to race on (23 Dec): SESSION_LINE ga = the newest path_*_ga.csv if there is one,
                # else the newest path_*.csv; centre = the newest path_*.csv that is not *_ga.csv
    local g
    if [ "$SESSION_LINE" = ga ]; then
        g=$(ls -t "$1"/path/path_*_ga.csv 2>/dev/null | head -1)
        [ -n "$g" ] && { echo "$g"; return 0; }
        ls -t "$1"/path/path_*.csv 2>/dev/null | head -1
    else
        ls -t "$1"/path/path_*.csv 2>/dev/null | grep -v '_ga\.csv$' | head -1
    fi
}
map_report() {   # final dir path_csv -> 17 Dec (K): the chosen map folder, path CSV, length and creation times
    local md="$1" p="$2" len
    len=$(python3 - "$p" <<'PY' 2>/dev/null
import csv, math, sys
r = [(float(a['x']), float(a['y'])) for a in csv.DictReader(open(sys.argv[1]))]
print('%.2f m, %d points' % (sum(math.hypot(r[i][0] - r[i - 1][0], r[i][1] - r[i - 1][1]) for i in range(len(r))), len(r)))
PY
)
    say "[map] $md"
    echo "  map  $md/clean/map_clean.yaml   (written $(date -r "$md/clean/map_clean.yaml" '+%Y-%m-%d %H:%M:%S' 2>/dev/null))"
    echo "  path $p   (written $(date -r "$p" '+%Y-%m-%d %H:%M:%S' 2>/dev/null)), length ${len:-?}"
}

# ------------------------------------------------------------------ process control
LOGDIR=""
use_tmux() { [ "${SESSION_NO_TMUX:-0}" != 1 ] && command -v tmux >/dev/null 2>&1; }

start() {   # name command (run after PREFIX)
    local name="$1" cmd="$2"
    say "[$name] $PREFIX && $cmd"
    [ "$DRY" = 1 ] && return 0
    if use_tmux; then
        if tmux has-session -t "$TMUX_SESSION" 2>/dev/null; then
            tmux new-window -d -t "$TMUX_SESSION" -n "$name" "bash -c '$PREFIX && $cmd; echo \"[$name exited \$?]\"; exec bash'"
        else
            tmux new-session -d -s "$TMUX_SESSION" -n "$name" "bash -c '$PREFIX && $cmd; echo \"[$name exited \$?]\"; exec bash'"
        fi
        tmux pipe-pane -o -t "$TMUX_SESSION:$name" "cat >> $LOGDIR/$name.log"
    else
        setsid bash -c "$PREFIX && $cmd" > "$LOGDIR/$name.log" 2>&1 < /dev/null &
        echo "$name $!" >> "$STATE_DIR/pids"
    fi
}

wait_status() {   # wait for /control/status from the launch (max 90 s)
    [ "$DRY" = 1 ] && return 0
    local i
    for i in $(seq 1 45); do
        if timeout 3 ros2 topic echo --once /control/status >/dev/null 2>&1; then echo "launch up (/control/status) after ~$((i * 2)) s"; return 0; fi
        sleep 2
    done
    echo "no /control/status after 90 s: read $LOGDIR/launch.log (session.sh logs launch)"; return 1
}

save_state() {   # key=value lines
    [ "$DRY" = 1 ] && return 0
    printf '%s\n' "$@" > "$STATE"
}

begin_phase() {   # phase -> clean, set up LOGDIR, source the environment
    [ "$DRY" = 1 ] && { LOGDIR=/tmp/session_dry; return 0; }
    if use_tmux && tmux has-session -t "$TMUX_SESSION" 2>/dev/null; then die "tmux session '$TMUX_SESSION' still runs: session.sh stop first"; fi
    [ -s "$STATE_DIR/pids" ] && die "components of the last phase may still run ($STATE_DIR/pids): session.sh stop first"
    do_clean || die "preflight clean failed: see above (a supervisor / runner still running? quit it with q)"
    LOGDIR="$EVID/session/logs/$(date +%Y%m%d_%H%M%S)_$1"
    mkdir -p "$LOGDIR"
    echo "logs: $LOGDIR   (tmux: $(use_tmux && echo "yes, tmux attach -t $TMUX_SESSION" || echo 'no, session.sh logs'))"
}

env_up() {
    cd "$REPO" || exit 1
    set +u
    source /opt/ros/humble/setup.bash
    source install/setup.bash
    # SESSION_NO_ENV=1: offline use on the laptop (judge on copied runs): keep the caller's isolated ROS env
    [ "${SESSION_NO_ENV:-0}" = 1 ] || source tools/real_car_tests/local_env.sh
    set -u
}

PKILL_LIST="joy_node pure_pursuit amcl t1b_stop_converter bmi160 static_transform_publisher vesc_driver vesc_to_odom rf2o slam_toolbox physical_drive_mux richbeam real_car_test.launch ekf_node ekf_shadow_inputs ekf_inputs_node ps4_link_node reactive_driver odom_consistency_monitor map_republisher behavior_driver"

finish_run() {   # 25 Dec: a supervisor / runner that still runs is asked to finish (one SIGTERM = the same end as q: STOP,
                 # bag closed, events + summary written) and waited for, BEFORE Ctrl-C / pkill. 23 Dec 154451 and 163135:
                 # no supervisor_events.csv / status.jsonl (pkill -f pure_pursuit also matches "--driver pure_pursuit")
    local n="${SESSION_FINISH_S:-30}" i pids   # 23 Dec: 39 runs closed in 1.7-6.2 s
    pids=$(pids_for 'auto_supervisor\.py --driver'; pids_for 'run_test\.py --test')
    [ -n "$pids" ] || return 0
    pids=$(echo $pids)
    printf '\033[31mTHE RUN IS STILL OPEN (pid %s): closing it first, as q does (max %s s). Do not press anything.\033[0m\n' "$pids" "$n"
    # shellcheck disable=SC2086
    kill -TERM $pids 2>/dev/null
    for i in $(seq 1 "$n"); do
        # shellcheck disable=SC2086
        kill -0 $pids 2>/dev/null || { echo "  run closed after ~$i s"; return 0; }
        sleep 1
    done
    echo "  the run did not close in $n s: killed, check its bag"
    # shellcheck disable=SC2086
    kill -KILL $pids 2>/dev/null   # it ignores SIGTERM while it closes, so pkill below would not end a hung one
    return 1
}

battery_note() {   # 25 Dec: Jetson battery reminder from the uptime. 23 Dec: 4 power losses at 94 / 105 / 97 / 103 min
                   # after boot, each cut the running bag. SESSION_BATTERY_MIN (default 75, 0 = off). Prints only.
    local lim="${SESSION_BATTERY_MIN:-75}" up
    [[ "$lim" =~ ^[0-9]+$ ]] || lim=75
    [ "$lim" = 0 ] && return 0
    up=$(cut -d. -f1 "${SESSION_UPTIME_FILE:-/proc/uptime}" 2>/dev/null); [[ "$up" =~ ^[0-9]+$ ]] || return 0
    up=$((up / 60))
    if [ "$up" -ge "$lim" ]; then
        printf '\a\033[31mJETSON BATTERY: %s min since boot (limit %s). SWAP IT BEFORE THIS RUN: on 23 Dec it died at 94-105 min.\033[0m\n' "$up" "$lim"
    else
        echo "[battery] Jetson up $up min; swap its battery at $lim min"
    fi
}

do_clean() {
    say "clean: pkill -f each of: $PKILL_LIST; sleep 3; ros2 daemon stop; preflight.sh clean"
    [ "$DRY" = 1 ] && return 0
    local p
    finish_run
    for p in $PKILL_LIST; do pkill -f "$p" 2>/dev/null && echo "  killed: $p"; done
    sleep 3
    ros2 daemon stop >/dev/null 2>&1
    "$HERE/preflight.sh" clean
}

do_stop() {
    finish_run
    if use_tmux && tmux has-session -t "$TMUX_SESSION" 2>/dev/null; then
        local w
        for w in $(tmux list-windows -t "$TMUX_SESSION" -F '#W'); do tmux send-keys -t "$TMUX_SESSION:$w" C-c; done
        echo "Ctrl-C sent to every window; waiting 8 s (AMCL / bag recordings close)"
        sleep 8
        tmux kill-session -t "$TMUX_SESSION" 2>/dev/null
    fi
    if [ -s "$STATE_DIR/pids" ]; then
        local name pid
        while read -r name pid; do kill -INT -- "-$pid" 2>/dev/null && echo "  SIGINT $name (pgid $pid)"; done < "$STATE_DIR/pids"
        sleep 8
        while read -r name pid; do kill -TERM -- "-$pid" 2>/dev/null; done < "$STATE_DIR/pids"
        : > "$STATE_DIR/pids"
    fi
    check_side_bags
    do_clean
    clock_restore
}

check_side_bags() {   # 13 Dec: the ftg_shadow (and ekf_inputs) bags of this phase's runs, now that their recorders stop
    local fs
    [ -f "$STATE" ] || return 0
    for fs in $(sed -n 's/^FTG_SHADOW=//p' "$STATE" | sort -u); do
        say "[bags] python3 tools/real_car_tests/auto_supervisor.py --check-bags $(dirname "$fs")"
        [ "$DRY" = 1 ] || python3 "$HERE/auto_supervisor.py" --check-bags "$(dirname "$fs")" || echo "  BAG CHECK FAILED for $(dirname "$fs") (see above)"
    done
}

after_launch() {   # preflight stack t1b once the launch is up; FAIL stops the phase before any driver starts
    wait_status || return 1
    say "[preflight] $HERE/preflight.sh stack t1b"
    [ "$DRY" = 1 ] && return 0
    "$HERE/preflight.sh" stack t1b
}

# ------------------------------------------------------------------ phases
phase_map() {
    local v="${1:-}"
    [ -n "$v" ] || die "usage: session.sh map <speed>"
    auto_vesc "$v" >/dev/null || die "map speed $v: only 0.3 / 0.5 / 0.7 / 1.0 (1.5: session.sh race only)"
    check_switches
    power_gate map
    find_ps4_hidraw
    clock_policy
    begin_phase "map_v$v"
    say "MAP phase $v m/s: car ON THE TAPED FOOTPRINT before this (the map origin = the footprint). Car still 3 s after the launch."
    say "mapping speed 0.5 m/s (17 Dec M: 16 Dec map at 1.0 drifted, SLAM lap-end 1.47 m; at 0.5 it closed in 0.08 m; build_map.sh refuses a lap-end error > 0.30 m)$( [ "$v" = 0.5 ] || echo ": THIS RUN IS AT $v m/s")"
    guard_say "$v" map
    running_banner map "$v"
    start launch "$(auto_launch_cmd "$v")$(guard_switches "$v" map)$(stack_switches)"
    after_launch || { echo "preflight FAILED: no driver started. Fix, then session.sh stop / session.sh map $v"; return 1; }
    start joy "$JOY_CMD"
    start ps4_link "$(ps4_link_cmd "$PS4_HIDRAW")"
    start odom_monitor "$(odom_monitor_cmd)"
    start wall_driver "$(wall_driver_cmd "$v")"
    save_state "PHASE=map" "SPEED=$v" "DRIVER=reactive" "LOGDIR=$LOGDIR" "PS4_LINK=$SESSION_PS4_LINK" "R1=$SESSION_R1" "AUTO_RESUME=0"
    renice_stack
    say "terminal 2: session.sh run \"<note>\"   (= auto_supervisor.py --driver reactive; it records the bag build_map.sh needs)"
    echo "After the lap: q in terminal 2, then session.sh stop. Laptop: tools/real_car_tests/build_map.sh <run folder name>"
}

phase_race() {
    local v="" md="" prof="" a map path n
    for a in "$@"; do
        case "$a" in
            --profile) prof=1 ;;
            -*) die "race: unknown option $a (usage: session.sh race <speed> [map_dir] [--profile])" ;;
            *) if [ -z "$v" ]; then v="$a"; elif [ -z "$md" ]; then md="$a"; else die "race: too many arguments"; fi ;;
        esac
    done
    [ -n "$v" ] || die "usage: session.sh race <speed> [map_dir] [--profile]"
    if [ "$v" = 2.0 ] || [ "$v" = 2.5 ] || [ "$v" = 3.0 ]; then
        [ -n "$prof" ] || die "race speed $v needs --profile (13 Dec: flat 2.0 in the 1.06 1/m corner = 4.2 m/s^2 sideways; 17 Dec: 2.5 / 3.0 the same): session.sh race $v --profile"
    fi
    auto_vesc "$v" "race${prof:+_profile}" >/dev/null || die "race speed $v: only 0.3 / 0.5 / 0.7 / 1.0 / 1.5, and 2.0 / 2.5 / 3.0 with --profile (nothing above 3.0)"
    case "$SESSION_RACE_DRIVER" in
        pure_pursuit) ;;
        behavior) [ -n "$prof" ] || ftg_cap "$v" >/dev/null || die "SESSION_RACE_DRIVER=behavior: race 0.3 / 0.5 / 0.7 / 1.0, or any race speed with --profile (22 Dec: race speed + box speed)" ;;
        *) die "SESSION_RACE_DRIVER must be pure_pursuit or behavior, got $SESSION_RACE_DRIVER" ;;
    esac
    if [ -z "$md" ]; then md=$(newest_map_dir) || die "no single newest $EVID/maps_<date>*/final with clean/map_clean.yaml + path/path_*.csv (see above): give the map folder"; fi
    md="${md%/}"
    map="$md/clean/map_clean.yaml"
    path=$(pick_line "$md")
    [ -f "$map" ] && [ -n "$path" ] || die "$md: needs clean/map_clean.yaml and path/path_*.csv"
    map_report "$md" "$path"
    check_switches
    local sp
    sp=$(start_pose "$path") || die "start pose: see the line above"
    say "[line] SESSION_LINE=$SESSION_LINE -> $(basename "$path")$( [ "$SESSION_LINE" = ga ] && [[ "$path" != *_ga.csv ]] && echo ' (no _ga line in this map folder: the centre line)')"
    [ "$SESSION_START" != auto ] || [ "$SESSION_RACE_DRIVER" = pure_pursuit ] || die "SESSION_START=auto needs SESSION_RACE_DRIVER=pure_pursuit (AMCL)"
    say "[start] $( [ "$SESSION_START" = auto ] && echo "AUTO: put the car ON THE LINE IN A BEND, pointing along it; options = find it + seed AMCL, options again = arm (straights: refused)" || { [ -n "$sp" ] && echo "SESSION_START_S=${SESSION_START_S:--} SESSION_START_POSE=${SESSION_START_POSE:--} -> AMCL seed x y yaw = $sp (std 0.15 m / 8 deg): car ON THE LINE AT THAT POINT, pointing along it" || echo "the tape (map origin), as before"; })"
    say "[supervisor] SESSION_R1=$SESSION_R1 SESSION_AUTO_RESUME=$SESSION_AUTO_RESUME (saved; session.sh run passes them)"
    topic_tool_warning
    power_gate race
    find_ps4_hidraw
    clock_policy
    [ -n "$prof" ] && { say "[profile] $path"; profile_report "$path" "$v" || die "speed profile failed on $path"; }
    say "[race $v] VESC $(auto_vesc "$v" "race${prof:+_profile}") | converter $(auto_conv "$v") | brake $(auto_brake_a "$v") A at every AUTO stop$( [ "$(auto_brake_a "$v")" = 15 ] && echo ' (converter brake_table [0, 15]; brake_current_a:=5.0 on the line)') | guard speed-dependent $(auto_guard "$v")$(auto_guard_decel "$v" >/dev/null && echo ", guard_decel_mps2 $(auto_guard_decel "$v")" || echo ', guard_decel_mps2 default (1.0)')"
    begin_phase "race_v$v"
    say "RACE phase $v m/s on $map, path $path. Car $( [ "$SESSION_START" = auto ] && echo "ON THE LINE IN A BEND (automatic start)" || { [ -n "$sp" ] && echo "ON THE LINE AT THE START POINT ($sp)" || echo "ON THE TAPED FOOTPRINT (= map origin)"; }) before this; never carry it after."
    echo "No live SLAM in the race (slam:=false): /map = the saved map from map_republisher, AMCL on the same file."
    guard_say "$v" race
    pp_say
    running_banner race "$v" "$prof" "$md" "$path"
    start launch "$(auto_launch_cmd "$v" noslam $prof)$(guard_switches "$v" race)$(stack_switches)"
    after_launch || { echo "preflight FAILED: no AMCL / PP started. Fix, then session.sh stop / session.sh race $v"; return 1; }
    start map_pub "$(map_pub_cmd "$map")"
    if [ "$DRY" != 1 ]; then
        sleep 4
        n=$(ros2 topic info /map 2>/dev/null | sed -n 's/^Publisher count: *//p')
        [ "$n" = 1 ] || { echo "/map publishers: ${n:-none} (want exactly 1, map_republisher): no AMCL / PP started. session.sh logs map_pub; session.sh stop"; return 1; }
        echo "/map: 1 publisher (map_republisher)"
    fi
    start joy "$JOY_CMD"
    start ps4_link "$(ps4_link_cmd "$PS4_HIDRAW")"
    start odom_monitor "$(odom_monitor_cmd)"
    # shellcheck disable=SC2086
    start amcl "$(amcl_cmd "$map" $sp)"
    if [ "$SESSION_RACE_DRIVER" = behavior ]; then
        start behavior "$(behavior_cmd "$path" "$map" "$v" $prof)"
    else
        start pp "$(pp_cmd "$path" "$v" $prof)"
    fi
    save_state "PHASE=race" "SPEED=$v" "DRIVER=$SESSION_RACE_DRIVER" "LOGDIR=$LOGDIR" "MAP_DIR=$md" "PATH_CSV=$path" "PROFILE=${prof:-0}" "PS4_LINK=$SESSION_PS4_LINK" "PP_IMPL=$SESSION_PP_IMPL" "PP_HZ=$(pp_hz)" "R1=$SESSION_R1" "AUTO_RESUME=$SESSION_AUTO_RESUME" "START=$( [ "$SESSION_START" = auto ] && echo auto || echo "${sp:-tape}" )"
    renice_stack
    if [ "$DRY" != 1 ]; then
        sleep 6
        if [ "$SESSION_RACE_DRIVER" = behavior ]; then
            echo "== behaviour driver status before arming (want state FOLLOW, pose_ok true, pose_source amcl+odom, n_boxes 0):"
            timeout 4 ros2 topic echo --once --full-length /behavior_driver/status --field data 2>/dev/null | head -c 700; echo
        else
            echo "== PP status before arming (want source amcl+odom, std_xy <= 0.10, reason null):"
            timeout 4 ros2 topic echo --once --full-length /pure_pursuit/status --field data 2>/dev/null | head -c 600; echo
        fi
    fi
    say "terminal 2: session.sh run \"<note>\"   (= auto_supervisor.py --driver $SESSION_RACE_DRIVER)"
}

phase_ftg_shadow() {   # speed [run dir]: Ahmad's ftg in shadow next to a running phase (records, never drives)
    local v="${1:-}" run="${2:-}" before after info bad
    [ -n "$v" ] || die "usage: session.sh ftg-shadow <speed> [run folder]"
    ftg_cap "$v" >/dev/null || die "ftg-shadow speed $v: only 0.3 / 0.5 / 0.7 / 1.0 (1.5: session.sh race only)"
    power_gate ftg-shadow
    [ "$DRY" = 1 ] && { LOGDIR=/tmp/session_dry; run="${run:-<run>}"; }
    if [ "$DRY" != 1 ]; then
        [ -f "$STATE" ] || die "ftg-shadow runs next to a phase: session.sh map|race first, then session.sh run"
        # shellcheck disable=SC1090
        . "$STATE"
        if [ -z "$run" ]; then
            run=$(find "$EVID/real_car_tests" -maxdepth 1 -name '*_auto_*_armed' -mmin -15 2>/dev/null | sort | tail -1)
            [ -n "$run" ] || die "no AUTO run folder younger than 15 min in $EVID/real_car_tests: start session.sh run first, or give the folder"
        fi
        [ -d "$run" ] || die "$run: no such run folder"
        [ -e "$run/ftg_shadow" ] && die "$run/ftg_shadow exists already"
        timeout 5 ros2 node list 2>/dev/null | grep -qx /ftg_shadow && die "/ftg_shadow already runs"
        before=$(ros2 topic info /exploration/drive 2>/dev/null | sed -n 's/^Publisher count: *//p')
    fi
    say "FTG SHADOW $v m/s (ftg_unknown_speed_mps $(ftg_cap "$v")): output /drive_shadow, status /ftg_shadow/status, bag $run/ftg_shadow. Nothing reaches the mux."
    start ftg_shadow "$(ftg_cmd "$v")"
    if [ "$DRY" != 1 ]; then
        sleep 5
        after=$(ros2 topic info /exploration/drive 2>/dev/null | sed -n 's/^Publisher count: *//p')
        info=$(timeout 8 ros2 node info /ftg_shadow 2>/dev/null)
        bad=$(printf '%s\n' "$info" | ftg_info_problem)
        if [ "${after:-0}" != "${before:-0}" ] || [ -z "$info" ] || [ -n "$bad" ]; then
            echo "REFUSED: /exploration/drive publishers ${before:-0} -> ${after:-0}; /ftg_shadow ${info:+lists }${bad:-${info:+nothing foreign}}${info:-not found}"
            if use_tmux; then tmux send-keys -t "$TMUX_SESSION:ftg_shadow" C-c 2>/dev/null; sleep 2; tmux kill-window -t "$TMUX_SESSION:ftg_shadow" 2>/dev/null; fi
            pkill -INT -f "__node:=ftg_shadow" 2>/dev/null
            die "ftg shadow stopped"
        fi
        echo "/ftg_shadow: only its own topics; /exploration/drive publishers ${after:-0} (unchanged)"
    fi
    start ftg_shadow_bag "$(ftg_bag_cmd "$run")"
    [ "$DRY" = 1 ] || echo "FTG_SHADOW=$run/ftg_shadow" >> "$STATE"
    echo "Stops with session.sh stop (Ctrl-C to every window; the bag closes)."
}

phase_brake() {
    local v="${1:-}" a="${2:-}" ramp="${3:-}"
    [ -n "$a" ] || die "usage: session.sh brake <speed> <current A> [ramp m/s^2]"
    brake_files "$v" "$a" >/dev/null || die "brake test: speed 1.0 / 1.5 / 2.0 / 2.5, current 5 / 8 / 10 / 12 / 15 A; 3.0 at 15 A only"
    check_switches
    power_gate brake
    find_ps4_hidraw
    clock_policy
    begin_phase "brake_v${v}_${a}A"
    running_banner brake "$v"
    start launch "$(brake_launch_cmd "$v" "$a")$(stack_switches)"
    after_launch || { echo "preflight FAILED. Fix, then session.sh stop / session.sh brake $v $a"; return 1; }
    if [ "$DRY" != 1 ]; then
        echo "== converter / VESC parameters (brake_table must be [0.0, $a.0] above 5 A; brake_max 15.0 for 12 / 15 A and 2.0 / 2.5 / 3.0 m/s)"
        ros2 param get /t1b_stop_converter brake_table; ros2 param get /vesc_driver brake_max; true
    fi
    start joy "$JOY_CMD"
    start ps4_link "$(ps4_link_cmd "$PS4_HIDRAW")"
    start odom_monitor "$(odom_monitor_cmd)"
    save_state "PHASE=brake" "SPEED=$v" "CURRENT=$a" "RAMP=$ramp" "LOGDIR=$LOGDIR" "PS4_LINK=$SESSION_PS4_LINK"
    renice_stack
    say "terminal 2: session.sh run   (= run_test.py --test teleop_ps4 --speed $v --fast${ramp:+ --ramp-accel $ramp})"
}

run_cmd() {   # the interactive command of the current phase
    local note="${1:-}"
    # shellcheck disable=SC1090
    . "$STATE"
    case "$PHASE" in
        map|race) echo "python3 tools/real_car_tests/auto_supervisor.py --driver $DRIVER --ps4-link-source ${PS4_LINK:-python} --note \"${note:-$(date +%d) $PHASE $DRIVER $SPEED}\" --r1-mode ${R1:-toggle} --auto-resume ${AUTO_RESUME:-0}$( [ "${START:-}" = auto ] && echo " --start-locate $PATH_CSV" )" ;;
        brake) echo "python3 tools/real_car_tests/run_test.py --test teleop_ps4 --speed $SPEED --fast${RAMP:+ --ramp-accel $RAMP} --ps4-link-source ${PS4_LINK:-python}" ;;
    esac
}

newest() { ls -td "$EVID"/real_car_tests/$1 2>/dev/null | head -1; }
stamp_s() { local b; b=$(basename "$1"); date -d "${b:0:8} ${b:9:2}:${b:11:2}:${b:13:2}" +%s 2>/dev/null; }

amcl_for_run() {   # run dir -> the AMCL record that ran with it: newest *_amcl_shadow started before the run, <= 30 min
    local run="$1" rs a as
    rs=$(stamp_s "$run") || return 1
    for a in $(ls -d "$EVID"/real_car_tests/*_amcl_shadow 2>/dev/null | sort -r); do
        as=$(stamp_s "$a") || continue
        if [ "$as" -le "$rs" ]; then
            [ $((rs - as)) -le 1800 ] && { echo "$a"; return 0; }
            return 1
        fi
    done
    return 1
}

wait_bag() {   # bag dir [max s] -> 0 once metadata.yaml exists and no `ros2 bag record -o <dir>` runs (11 Dec: the
               # 154530 replay read a bag still being closed: "No storage could be initialized")
    local d="${1%/}" n="${2:-${SESSION_BAG_WAIT_S:-90}}" i
    for i in $(seq 1 "$n"); do
        if [ -f "$d/metadata.yaml" ] && ! pgrep -f -- "bag record -o $d( |\$)" >/dev/null 2>&1; then
            [ "$i" -gt 1 ] && echo "  $d: closed after ~$i s"
            return 0
        fi
        [ "$i" = 1 ] && echo "  waiting for $d: metadata.yaml + recorder exit (max $n s)"
        sleep 1
    done
    echo "  $d: $([ -f "$d/metadata.yaml" ] && echo 'recorder still running' || echo 'no metadata.yaml') after $n s"
    return 1
}

steer_judge_line() {   # run json -> "steering: drive->servo X ms, servo->yaw Td Y s tau Z s" (14 Dec I3, info only)
    python3 tools/real_car_tests/steer_delay.py "$1" --stages --json "$2" 2> "$2.log" | sed -n 's/^  \(steering: .*\)$/\1/p' | tail -1
}

judge_busy() {   # 17 Dec (J): -> 0 (and a list) when the run's supervisor / runner, a bag recorder or the phase still
                 # run (16 Dec 183038: judged before stop: supervisor_events.csv missing, AMCL record open -> skipped)
    local p busy=1 pat
    for pat in 'auto_supervisor\.py' 'run_test\.py --test' 'bag record'; do
        for p in $(pids_for "$pat"); do echo "  still running: pid $p $(ps -o args= -p "$p" 2>/dev/null | cut -c1-100)"; busy=0; done
    done
    if use_tmux && tmux has-session -t "$TMUX_SESSION" 2>/dev/null; then echo "  tmux session '$TMUX_SESSION' (the phase) still runs"; busy=0; fi
    [ -s "$STATE_DIR/pids" ] && { echo "  phase components listed in $STATE_DIR/pids"; busy=0; }
    return $busy
}

phase_judge() {
    local cur="${1:-}" run amcl verdicts=() out s busy
    if busy=$(judge_busy); then
        printf '%s\n' "$busy"
        die "judge: run session.sh stop first (quit the supervisor / runner with q, then session.sh stop, then session.sh judge)"
    fi
    run=$(ls -d "$EVID"/real_car_tests/*_armed 2>/dev/null | sort | tail -1)
    [ -n "$run" ] || die "no run in $EVID/real_car_tests"
    say "judge: newest run $(basename "$run")"
    case "$run" in
    *_auto_pp_*|*_auto_reactive_*)
        amcl=$(amcl_for_run "$run")
        [ -n "$amcl" ] || echo "no AMCL record started within 30 min before this run: AMCL / PP replay skipped"
        if [ -n "$amcl" ] && ! wait_bag "$amcl"; then
            verdicts+=("AMCL $(basename "$amcl"): SKIPPED (record not closed: session.sh stop first, then judge again)")
            amcl=""
        fi
        if [ -n "$amcl" ]; then
            # 11 Dec: placement vs the taped start (standing AMCL poses), drift vs EKF anchored at motion start, RF2O
            # info only; no live SLAM in the judgement
            say "[amcl] python3 tools/real_car_tests/amcl_compare.py $amcl --same-mark"
            python3 tools/real_car_tests/amcl_compare.py "$amcl" --same-mark 2>/dev/null | tail -6 | head -5 | sed 's/^/  /'
            s=$(python3 -c "import json,sys; j=json.load(open(sys.argv[1])); print(j.get('judgement','?'))" "${amcl}_compare/amcl_compare.json" 2>/dev/null)
            verdicts+=("AMCL $(basename "$amcl"): ${s:-no amcl_compare.json}")
        fi
        if [[ "$run" == *_auto_pp_* ]] && [ -n "$amcl" ] && ! wait_bag "$run/bag"; then
            verdicts+=("PP replay: SKIPPED (run bag not closed: quit the supervisor with q, then judge again)")
        elif [[ "$run" == *_auto_pp_* ]] && [ -n "$amcl" ]; then
            . "$STATE" 2>/dev/null
            local p="${PATH_CSV:-$(ls -t "$(newest_map_dir)"/path/path_*.csv 2>/dev/null | head -1)}"
            out="$EVID/session/pp_replay/$(basename "$run")"
            mkdir -p "$out"
            say "[pp] python3 tools/real_car_tests/pure_pursuit_driver.py --replay $run --amcl $amcl --path $p --out $out"
            python3 tools/real_car_tests/pure_pursuit_driver.py --replay "$run" --amcl "$amcl" --path "$p" --out "$out" > "$out.log" 2>&1
            s=$(python3 -c "
import json,sys
j=json.load(open(sys.argv[1]))
m=j.get('not_published_while_moving',{}); x=j.get('xte_moving')
ok=not m and x is not None and x['xte_max']<=0.15
mv='XTE max %.3f m / RMS %.3f at speed (from %.1f s, v >= 0.9 x %.2f)' % (x['xte_max'], x['xte_rms'], x['from_s'], x['target_mps']) if x else 'never reached 0.9 x target speed'
print('%s: %s (clean lap <= 0.15); whole run incl. the standing start: max %.3f / RMS %.3f; not published while moving %s; steering corr %s' % ('PASS' if ok else 'FAIL', mv, j['xte_max'], j['xte_rms'], m or 'none', j['steer_corr']))" "$out/pp_replay.json" 2>&1 | tail -1)
            verdicts+=("PP replay: $s")
        fi
        if [[ "$run" == *_auto_pp_* ]] && wait_bag "$run/bag" >/dev/null 2>&1; then
            # 14 Dec I3: steering stages of the run (info, no verdict): PP command -> servo, servo -> yaw dead time + lag
            local sdj="$EVID/session/steer_delay/$(basename "$run").json"
            mkdir -p "$(dirname "$sdj")"
            say "[steer] python3 tools/real_car_tests/steer_delay.py $run --stages --json $sdj"
            s=$(steer_judge_line "$run" "$sdj")
            verdicts+=("${s:-steering: steer_delay.py --stages gave no result (see $sdj.log)}")
        fi
        s=$(python3 -c "
import csv,sys
ev=[r for r in csv.DictReader(open(sys.argv[1]))]
st=[r['detail'].split(' | ')[0] for r in ev if r['event']=='MUX_STOP']; k=[r['event'] for r in ev if r['event'] in ('KILL','CONTROLLER_LOST')]
ar=sum(r['event']=='AUTO_RESUME' for r in ev)
print('%s: %d mux stops %s, %d KILL / link lost%s' % ('PASS' if not st and not k else 'CHECK', len(st), sorted(set(st)), len(k), ', %d auto-resume' % ar if ar else ''))" "$run/supervisor_events.csv" 2>&1 | tail -1)
        verdicts+=("Supervisor events: $s")
        # 23 Dec: guard path actually used while AUTO_ACTIVE (plan = the race line; arc_fallback:* = PP plan missing /
        # stale / short that tick -> the arc; arc = SESSION_GUARD_PATH arc or a driver without a plan)
        if [ -f "$run/status.jsonl" ]; then
            s=$(python3 -c "
import json,sys,collections
c=collections.Counter(); why=collections.Counter()
for l in open(sys.argv[1]):
    try: d=json.loads(l)['status']
    except Exception: continue
    if d.get('mode')!='AUTO_ACTIVE': continue
    src=str((d.get('swept_path') or {}).get('path_source') or 'none')
    if src.startswith('arc_fallback'): c['arc_fallback']+=1; why[src.split(':',1)[-1].split('(')[0]]+=1
    else: c[src]+=1
n=sum(c.values())
if not n: print('no AUTO_ACTIVE ticks'); sys.exit()
fb=c['arc_fallback']
print('%s: plan %.1f %%, arc %.1f %%, arc_fallback %.1f %% (%d of %d ticks)%s' % ('CHECK' if fb > 0.02*n else 'OK', 100.*c['plan']/n, 100.*c['arc']/n, 100.*fb/n, fb, n, ' [' + ', '.join('%s %d' % kv for kv in why.most_common()) + ']' if fb else ''))
" "$run/status.jsonl" 2>&1 | tail -1)
            verdicts+=("Guard path while AUTO_ACTIVE: $s")
        fi
        [[ "$run" == *_auto_reactive_* ]] && verdicts+=("Mapping lap? laptop: tools/real_car_tests/build_map.sh $(basename "$run")")
        ;;
    *_teleop_ps4_*)
        . "$STATE" 2>/dev/null
        cur="${cur:-${CURRENT:-}}"
        local dest="$EVID/brake_table_$(date +%Y%m%d)/$(basename "$run")_${cur:-unknown}A"
        if [ "$cur" = 5 ]; then
            say "[brake 5 A] python3 tools/real_car_tests/teleop_onset.py $run   (into the run folder: feeds the AUTO gate)"
            python3 tools/real_car_tests/teleop_onset.py "$run" | tail -6
        else
            echo "current ${cur:-unknown} A: NOT written into the run folder (only 5 A runs feed the AUTO gate)"
        fi
        say "[brake] python3 tools/real_car_tests/teleop_onset.py $run --brake-detail --out $dest"
        python3 tools/real_car_tests/teleop_onset.py "$run" --brake-detail --out "$dest" > /dev/null 2>&1
        cat "$dest/teleop_brake.md" 2>/dev/null | head -20
        s=$(python3 - "$dest/teleop_brake.md" <<'PY'
import sys
rows = [l.split('|')[1:-1] for l in open(sys.argv[1]) if l.startswith('| ') and l[2:3].isdigit()]
lock = [r for r in rows if r[7].strip() != 'no']
print('%s: %d L1 stops, wheel lock in %d, brake->rest %s m' % ('FAIL (lock: abort the series)' if lock else 'PASS',
      len(rows), len(lock), ', '.join(r[1].strip() for r in rows)))
PY
)
        verdicts+=("Brake ${cur:-?} A: ${s:-no teleop_brake.md}")
        ;;
    esac
    say "== judge summary ($(basename "$run"))"
    printf '  %s\n' "${verdicts[@]}"
}

phase_status() {
    [ -f "$STATE" ] && cat "$STATE" || echo "no phase state"
    use_tmux && tmux list-windows -t "$TMUX_SESSION" -F '  tmux window #W' 2>/dev/null
    [ -s "$STATE_DIR/pids" ] && while read -r n p; do kill -0 "$p" 2>/dev/null && echo "  $n running (pid $p)" || echo "  $n EXITED"; done < "$STATE_DIR/pids"
    timeout 3 ros2 topic echo --once --full-length /pure_pursuit/status --field data 2>/dev/null | head -c 500; echo
}

self_test() {
    local REPO_LOCAL="$REPO"
    local REPO=/home/ftenth/f1tenth_uj CFG=/home/ftenth/f1tenth_uj/config/real_car fail=0 got want out
    local SESSION_RACE_DRIVER=pure_pursuit SESSION_BEHAVIOR_ARGS=     # 16 Dec: the checks below are the default lines
    # the 6 Dec 1.0 m/s AUTO line (OVERNIGHT_REPORT_2026-12-06.md, Task 5), with the launch file path spelled out
    want="ros2 launch /home/ftenth/f1tenth_uj/tools/real_car_tests/real_car_test.launch.py enable_real_actuation:=true enable_autonomous_actuation:=true safety_mode:=autonomy max_speed_mps:=1.0 auto_low_visibility_test:=true auto_low_visibility_max_speed_mps:=1.0 max_steer_left_rad:=0.349 max_steer_right_rad:=0.315 vesc_yaml:=/home/ftenth/f1tenth_uj/config/real_car/vesc_t3_erpm9250.yaml converter:=t1b stop_method:=brake brake_current_a:=5.0 converter_params_file:=/home/ftenth/f1tenth_uj/config/real_car/t1b_converter_teleop_t3_2dec.yaml odom_source:=ekf guard_speed_dependent:=true"
    got=$(auto_launch_cmd 1.0); [ "$got" = "$want" ] || { echo "FAIL 1.0 launch:"; echo " got  $got"; echo " want $want"; fail=1; }
    # the 6 Dec 0.5 step (SESSION_PLAN_2026-12-06.md step 4)
    want="ros2 launch /home/ftenth/f1tenth_uj/tools/real_car_tests/real_car_test.launch.py enable_real_actuation:=true enable_autonomous_actuation:=true safety_mode:=autonomy max_speed_mps:=0.5 auto_low_visibility_test:=true auto_low_visibility_max_speed_mps:=0.5 max_steer_left_rad:=0.349 max_steer_right_rad:=0.315 vesc_yaml:=/home/ftenth/f1tenth_uj/config/real_car/vesc_t3_erpm4630.yaml converter:=t1b stop_method:=brake brake_current_a:=5.0 converter_params_file:=/home/ftenth/f1tenth_uj/config/real_car/t1b_converter_teleop_t3_2dec.yaml odom_source:=ekf guard_speed_dependent:=false"
    got=$(auto_launch_cmd 0.5); [ "$got" = "$want" ] || { echo "FAIL 0.5 launch"; fail=1; }
    # 22 Dec: the guard defaults (brake_table / arc) for every check below, whatever the shell exports (the Jetson's
    # ~/.bashrc exports SESSION_GUARD_LENGTH); the default itself is checked in a fresh process (22 Dec B, below)
    local SESSION_GUARD_LENGTH=brake_table SESSION_GUARD_PATH=arc
    got=$(auto_launch_cmd 0.7); [[ "$got" == *vesc_t3_erpm6480.yaml*guard_speed_dependent:=false ]] || { echo "FAIL 0.7"; fail=1; }
    # 12 Dec: 1.5 for the race only (1.5 brake gate passed 12 Dec): vesc_t3_erpm13880 + guard speed-dependent, no SLAM
    want="ros2 launch /home/ftenth/f1tenth_uj/tools/real_car_tests/real_car_test.launch.py enable_real_actuation:=true enable_autonomous_actuation:=true safety_mode:=autonomy max_speed_mps:=1.5 auto_low_visibility_test:=true auto_low_visibility_max_speed_mps:=1.5 max_steer_left_rad:=0.349 max_steer_right_rad:=0.315 vesc_yaml:=/home/ftenth/f1tenth_uj/config/real_car/vesc_t3_erpm13880.yaml converter:=t1b stop_method:=brake brake_current_a:=5.0 converter_params_file:=/home/ftenth/f1tenth_uj/config/real_car/t1b_converter_teleop_t3_2dec.yaml odom_source:=ekf guard_speed_dependent:=true slam:=false"
    got=$(auto_launch_cmd 1.5 noslam); [ "$got" = "$want" ] || { echo "FAIL race 1.5 launch:"; echo " got  $got"; echo " want $want"; fail=1; }
    ( auto_launch_cmd 1.5 ) >/dev/null 2>&1 && { echo "FAIL 1.5 AUTO accepted with live SLAM (map line)"; fail=1; }
    ( auto_launch_cmd 2.0 noslam ) >/dev/null 2>&1 && { echo "FAIL race 2.0 launch accepted"; fail=1; }
    # the phases themselves (print only, refused before anything is printed or started): map / ftg-shadow 1.5 and
    # race 2.0 / 1.6 refused with exit 2, race 1.5 passes the speed check (then stops at the missing map dir)
    local ph
    for ph in "phase_map 1.5" "phase_ftg_shadow 1.5" "phase_race 2.0" "phase_race 1.6 /nonexistent" "phase_map 2.0"; do
        out=$( DRY=1; EVID=/nonexistent; $ph 2>&1 ); [ $? = 2 ] && [[ "$out" == *"REFUSED"*"speed"* ]] || { echo "FAIL $ph not refused: $out"; fail=1; }
    done
    out=$( DRY=1; EVID=/nonexistent; phase_race 1.5 /nonexistent 2>&1 ); [[ "$out" == *"/nonexistent: needs clean/map_clean.yaml"* ]] || { echo "FAIL race 1.5 refused on speed: $out"; fail=1; }
    # 13 Dec: race 2.0 only with --profile: vesc_t3_erpm18510, the 15 A converter file, guard_decel_mps2 2.2; 1.5 / 1.0
    # lines unchanged with --profile; 2.0 refused without --profile and everywhere else; nothing above 2.0
    want="ros2 launch /home/ftenth/f1tenth_uj/tools/real_car_tests/real_car_test.launch.py enable_real_actuation:=true enable_autonomous_actuation:=true safety_mode:=autonomy max_speed_mps:=2.0 auto_low_visibility_test:=true auto_low_visibility_max_speed_mps:=2.0 max_steer_left_rad:=0.349 max_steer_right_rad:=0.315 vesc_yaml:=/home/ftenth/f1tenth_uj/config/real_car/vesc_t3_erpm18510.yaml converter:=t1b stop_method:=brake brake_current_a:=5.0 converter_params_file:=/home/ftenth/f1tenth_uj/config/real_car/t1b_converter_teleop_t3_2dec_brake15A.yaml odom_source:=ekf guard_speed_dependent:=true slam:=false guard_decel_mps2:=2.2"
    got=$(auto_launch_cmd 2.0 noslam 1); [ "$got" = "$want" ] || { echo "FAIL race 2.0 --profile launch:"; echo " got  $got"; echo " want $want"; fail=1; }
    [ "$(auto_launch_cmd 1.5 noslam 1)" = "$(auto_launch_cmd 1.5 noslam)" ] || { echo "FAIL race 1.5 --profile line changed"; fail=1; }
    [ "$(auto_launch_cmd 1.0 noslam 1)" = "$(auto_launch_cmd 1.0 noslam)" ] || { echo "FAIL race 1.0 --profile line changed"; fail=1; }
    for v in 0.3 0.5 0.7 1.0; do [[ "$(auto_launch_cmd $v)" == *"t1b_converter_teleop_t3_2dec.yaml odom_source"* && "$(auto_launch_cmd $v)" != *guard_decel* ]] || { echo "FAIL map $v 5 A line"; fail=1; }; done
    ( auto_launch_cmd 2.0 ) >/dev/null 2>&1 && { echo "FAIL 2.0 map line accepted"; fail=1; }
    # 17 Dec: race 2.5 / 3.0 --profile = the 2.0 line with max_speed / low-visibility cap / VESC file of the speed
    for v in 2.5 3.0; do
        local e; e=$( [ $v = 2.5 ] && echo 23140 || echo 27750 )
        want="ros2 launch /home/ftenth/f1tenth_uj/tools/real_car_tests/real_car_test.launch.py enable_real_actuation:=true enable_autonomous_actuation:=true safety_mode:=autonomy max_speed_mps:=$v auto_low_visibility_test:=true auto_low_visibility_max_speed_mps:=$v max_steer_left_rad:=0.349 max_steer_right_rad:=0.315 vesc_yaml:=/home/ftenth/f1tenth_uj/config/real_car/vesc_t3_erpm$e.yaml converter:=t1b stop_method:=brake brake_current_a:=5.0 converter_params_file:=/home/ftenth/f1tenth_uj/config/real_car/t1b_converter_teleop_t3_2dec_brake15A.yaml odom_source:=ekf guard_speed_dependent:=true slam:=false guard_decel_mps2:=2.2"
        got=$(auto_launch_cmd $v noslam 1); [ "$got" = "$want" ] || { echo "FAIL race $v --profile launch:"; echo " got  $got"; echo " want $want"; fail=1; }
        [ "$got" = "$(auto_launch_cmd 2.0 noslam 1 | sed "s/:=2\.0 /:=$v /g; s/erpm18510/erpm$e/")" ] || { echo "FAIL race $v != the 2.0 line"; fail=1; }
        ( auto_launch_cmd $v noslam ) >/dev/null 2>&1 && { echo "FAIL race $v without --profile accepted"; fail=1; }
        ( auto_launch_cmd $v ) >/dev/null 2>&1 && { echo "FAIL $v map line accepted"; fail=1; }
        [ "$(auto_brake_a $v)" = 15 ] && [ "$(auto_guard_decel $v)" = 2.2 ] && [ "$(auto_guard $v)" = true ] || { echo "FAIL $v per-speed values"; fail=1; }
    done
    ( auto_launch_cmd 3.5 noslam 1 ) >/dev/null 2>&1 && { echo "FAIL race 3.5 --profile accepted"; fail=1; }
    for ph in "phase_race 2.0 --profile /nonexistent" "phase_race 2.0 /nonexistent --profile" "phase_race 2.5 --profile /nonexistent" "phase_race 3.0 --profile /nonexistent"; do
        out=$( DRY=1; EVID=/nonexistent; $ph 2>&1 ); [[ "$out" == *"/nonexistent: needs clean/map_clean.yaml"* ]] || { echo "FAIL $ph refused on speed: $out"; fail=1; }
    done
    for ph in "phase_race 2.0 /nonexistent" "phase_race 2.5 /nonexistent" "phase_race 3.0 /nonexistent" "phase_race 3.5 --profile /nonexistent" "phase_race 2.1 --profile /nonexistent" "phase_ftg_shadow 2.0" "phase_ftg_shadow 2.5" "phase_map 3.0"; do
        out=$( DRY=1; EVID=/nonexistent; $ph 2>&1 ); [ $? = 2 ] && [[ "$out" == *"REFUSED"*"speed"* ]] || { echo "FAIL $ph not refused: $out"; fail=1; }
    done
    out=$( DRY=1; EVID=/nonexistent; phase_race 2.0 /nonexistent 2>&1 ); [[ "$out" == *"needs --profile"* ]] || { echo "FAIL race 2.0 refusal text: $out"; fail=1; }
    out=$( DRY=1; EVID=/nonexistent; phase_race 3.0 /nonexistent 2>&1 ); [[ "$out" == *"race speed 3.0 needs --profile"* ]] || { echo "FAIL race 3.0 refusal text: $out"; fail=1; }
    [ "$(auto_conv 1.5)" = t1b_converter_teleop_t3_2dec.yaml ] && [ "$(auto_brake_a 1.5)" = 5 ] && [ "$(auto_brake_a 2.0)" = 15 ] || { echo "FAIL conv / brake per speed"; fail=1; }
    auto_guard_decel 1.5 >/dev/null && { echo "FAIL guard decel outside 2.0 / 2.5 / 3.0"; fail=1; }
    ( auto_launch_cmd 1.2 ) >/dev/null 2>&1 && { echo "FAIL 1.2 AUTO accepted"; fail=1; }
    # the 6 Dec brake example (SESSION_PLAN step 1: 1.0 m/s, 12 A); 11 Dec: + odom_source:=ekf (EKF in brake tests)
    want="ros2 launch /home/ftenth/f1tenth_uj/tools/real_car_tests/real_car_test.launch.py enable_real_actuation:=true safety_mode:=teleop max_speed_mps:=1.0 max_steer_rad:=0.28 vesc_yaml:=/home/ftenth/f1tenth_uj/config/real_car/vesc_teleop_erpm13880_brake15.yaml converter:=t1b stop_method:=brake brake_current_a:=5.0 converter_params_file:=/home/ftenth/f1tenth_uj/config/real_car/t1b_converter_teleop_t3_2dec_brake12A.yaml odom_source:=ekf"
    got=$(brake_launch_cmd 1.0 12); [ "$got" = "$want" ] || { echo "FAIL brake 1.0/12"; echo " got  $got"; fail=1; }
    [ "$(brake_files 1.5 5)" = "vesc_teleop_erpm13880.yaml t1b_converter_teleop_t3_2dec.yaml" ] || { echo "FAIL brake 1.5/5"; fail=1; }
    [ "$(brake_files 2.0 5)" = "vesc_teleop_erpm18510_brake15.yaml t1b_converter_teleop_t3_2dec.yaml" ] || { echo "FAIL brake 2.0/5"; fail=1; }
    [ "$(brake_files 2.5 15)" = "vesc_teleop_erpm23140_brake15.yaml t1b_converter_teleop_t3_2dec_brake15A.yaml" ] || { echo "FAIL brake 2.5/15"; fail=1; }
    brake_files 1.0 20 >/dev/null && { echo "FAIL 20 A accepted"; fail=1; }
    brake_files 3.0 5 >/dev/null && { echo "FAIL 3.0 m/s at 5 A accepted"; fail=1; }
    [ "$(brake_files 3.0 15)" = "vesc_teleop_erpm27750_brake15.yaml t1b_converter_teleop_t3_2dec_brake15A.yaml" ] || { echo "FAIL brake 3.0/15"; fail=1; }
    want="ros2 launch /home/ftenth/f1tenth_uj/tools/real_car_tests/real_car_test.launch.py enable_real_actuation:=true safety_mode:=teleop max_speed_mps:=3.0 max_steer_rad:=0.28 vesc_yaml:=/home/ftenth/f1tenth_uj/config/real_car/vesc_teleop_erpm27750_brake15.yaml converter:=t1b stop_method:=brake brake_current_a:=5.0 converter_params_file:=/home/ftenth/f1tenth_uj/config/real_car/t1b_converter_teleop_t3_2dec_brake15A.yaml odom_source:=ekf"
    got=$(brake_launch_cmd 3.0 15); [ "$got" = "$want" ] || { echo "FAIL brake 3.0/15"; echo " got  $got"; fail=1; }
    brake_files 3.5 15 >/dev/null && { echo "FAIL 3.5 m/s accepted"; fail=1; }
    # every referenced config file exists in this checkout
    local f d="$(cd "$HERE/../.." && pwd)/config/real_car"
    for f in vesc_t3_erpm2780.yaml vesc_t3_erpm4630.yaml vesc_t3_erpm6480.yaml vesc_t3_erpm9250.yaml vesc_t3_erpm13880.yaml vesc_t3_erpm18510.yaml vesc_t3_erpm23140.yaml vesc_t3_erpm27750.yaml vesc_teleop_erpm27750_brake15.yaml vesc_teleop_erpm12620.yaml vesc_teleop_erpm13880.yaml vesc_teleop_erpm13880_brake15.yaml vesc_teleop_erpm18510_brake15.yaml vesc_teleop_erpm23140_brake15.yaml t1b_converter_teleop_t3_2dec.yaml t1b_converter_teleop_t3_2dec_brake8A.yaml t1b_converter_teleop_t3_2dec_brake10A.yaml t1b_converter_teleop_t3_2dec_brake12A.yaml t1b_converter_teleop_t3_2dec_brake15A.yaml amcl_tuned_20261205.yaml; do
        [ -f "$d/$f" ] || { echo "FAIL missing config/real_car/$f"; fail=1; }
    done
    [[ "$(pp_cmd /x.csv 0.7)" != *max_amcl_age_s* ]] || { echo "FAIL PP age override"; fail=1; }
    [[ "$JOY_CMD" == *"deadzone:=0.0"* ]] || { echo "FAIL joy deadzone"; fail=1; }
    # 11 Dec: race without live SLAM (the 6 Dec line + slam:=false), map republisher, PP profile, ftg shadow, power
    want="$(auto_launch_cmd 1.0) slam:=false"
    [ "$(auto_launch_cmd 1.0 noslam)" = "$want" ] || { echo "FAIL race launch noslam"; fail=1; }
    [ "$(map_pub_cmd /m/map_clean.yaml)" = "python3 tools/real_car_tests/map_republisher.py --ros-args -p map_yaml:=/m/map_clean.yaml" ] || { echo "FAIL map_pub_cmd"; fail=1; }
    # 16 Dec: opt-in behaviour race driver (default pure_pursuit unchanged)
    [ "$(behavior_cmd /x.csv /m.yaml 0.5)" = "python3 tools/real_car_tests/behavior_driver.py --ros-args -p path_csv:=/x.csv -p map_yaml:=/m.yaml -p speed_mps:=0.5 -p v_avoid_mps:=0.3 -p ftg_unknown_speed_mps:=0.5 -p blocked_action:=stop" ] || { echo "FAIL behavior_cmd: $(behavior_cmd /x.csv /m.yaml 0.5)"; fail=1; }
    [[ "$(behavior_cmd /x.csv /m.yaml 0.3)" == *"ftg_unknown_speed_mps:=0.2 "* ]] || { echo "FAIL behavior_cmd 0.3 crawl"; fail=1; }
    behavior_cmd /x.csv /m.yaml 1.5 >/dev/null 2>&1 && { echo "FAIL behavior_cmd 1.5 accepted"; fail=1; }
    for a in "1.5 /nonexistent"; do      # 22 Dec: above 1.0 only with --profile
        out=$( DRY=1; EVID=/nonexistent; SESSION_RACE_DRIVER=behavior; phase_race $a 2>&1 ); [[ "$out" == *"SESSION_RACE_DRIVER=behavior: race 0.3 / 0.5 / 0.7 / 1.0, or any race speed with --profile"* ]] || { echo "FAIL behaviour race $a not refused: $out"; fail=1; }
    done
    for a in "1.5 /nonexistent --profile" "3.0 --profile /nonexistent"; do      # 22 Dec: allowed, fails on the map only
        out=$( DRY=1; EVID=/nonexistent; SESSION_RACE_DRIVER=behavior; phase_race $a 2>&1 ); [[ "$out" == *"/nonexistent: needs clean/map_clean.yaml"* ]] || { echo "FAIL behaviour race $a (profile) refused on speed: $out"; fail=1; }
    done
    [ "$(behavior_cmd /x.csv /m.yaml 3.0 1)" = "python3 tools/real_car_tests/behavior_driver.py --ros-args -p path_csv:=/x.csv -p map_yaml:=/m.yaml -p speed_mps:=3.0 -p speed_profile:=true -p v_avoid_mps:=0.5 -p box_a_brake_mps2:=2.0 -p box_d_res_m:=1.0 -p accel_up_mps2:=0.5 -p fallback_action:=stop -p ftg_unknown_speed_mps:=0.5 -p blocked_action:=stop $PP_RACE_DEFAULTS" ] || { echo "FAIL behavior_cmd 3.0 profile: $(behavior_cmd /x.csv /m.yaml 3.0 1)"; fail=1; }
    [[ "$(behavior_cmd /x.csv /m.yaml 1.5 1)" == *"box_a_brake_mps2:=1.0 "* ]] || { echo "FAIL behavior_cmd 1.5 profile brake 1.0"; fail=1; }
    out=$( DRY=1; EVID=/nonexistent; SESSION_RACE_DRIVER=behavior; phase_race 0.5 /nonexistent 2>&1 ); [[ "$out" == *"/nonexistent: needs clean/map_clean.yaml"* ]] || { echo "FAIL behaviour race 0.5 refused on speed: $out"; fail=1; }
    out=$( DRY=1; EVID=/nonexistent; SESSION_RACE_DRIVER=wall; phase_race 0.5 /nonexistent 2>&1 ); [[ "$out" == *"must be pure_pursuit or behavior"* ]] || { echo "FAIL unknown race driver accepted: $out"; fail=1; }
    [[ "$(SESSION_BEHAVIOR_ARGS='-p moving:=true'; behavior_cmd /x.csv /m.yaml 0.5)" == *"blocked_action:=stop -p moving:=true" ]] || { echo "FAIL SESSION_BEHAVIOR_ARGS"; fail=1; }
    [ "$(pp_cmd /x.csv 0.7)" = "python3 tools/real_car_tests/pure_pursuit_driver.py --ros-args -p path_csv:=/x.csv -p speed_mps:=0.7 -p lookahead_gain_s:=0.8 -p lookahead_max_m:=2.2" ] || { echo "FAIL pp_cmd plain: $(pp_cmd /x.csv 0.7)"; fail=1; }
    [ "$(pp_cmd /x.csv 1.0 1)" = "python3 tools/real_car_tests/pure_pursuit_driver.py --ros-args -p path_csv:=/x.csv -p speed_mps:=1.0 -p speed_profile:=true -p v_max_mps:=1.0 -p accel_mps2:=1.5 -p a_accel_mps2:=1.5 -p a_lat_mps2:=2.0 -p lookahead_gain_s:=0.8 -p lookahead_max_m:=2.2" ] || { echo "FAIL pp_cmd profile"; fail=1; }
    [ "$(SESSION_PP_ARGS='-p lookahead_gain_s:=0.65'; pp_cmd /x.csv 2.0 1)" = "python3 tools/real_car_tests/pure_pursuit_driver.py --ros-args -p path_csv:=/x.csv -p speed_mps:=2.0 -p speed_profile:=true -p v_max_mps:=2.0 -p accel_mps2:=1.5 -p a_accel_mps2:=1.5 -p a_lat_mps2:=2.0 -p lookahead_gain_s:=0.8 -p lookahead_max_m:=2.2 -p lookahead_gain_s:=0.65" ] || { echo "FAIL pp_cmd SESSION_PP_ARGS after the defaults"; fail=1; }
    want="nice -n 10 python3 tools/real_car_tests/reactive_driver.py --ros-args -p mode:=ftg -p speed_mps:=0.3 -p ftg_unknown_speed_mps:=0.2 -p compute_on_scan:=false -r __node:=ftg_shadow -r /exploration/drive:=/drive_shadow -r /reactive_driver/status:=/ftg_shadow/status"
    [ "$(ftg_cmd 0.3)" = "$want" ] || { echo "FAIL ftg_cmd 0.3"; echo " got  $(ftg_cmd 0.3)"; fail=1; }
    [[ "$(ftg_cmd 0.5)" == *"-p speed_mps:=0.5 -p ftg_unknown_speed_mps:=0.5 "* ]] || { echo "FAIL ftg 0.5 cap"; fail=1; }
    [[ "$(ftg_cmd 1.0)" == *"ftg_unknown_speed_mps:=1.0 "* ]] || { echo "FAIL ftg 1.0 cap"; fail=1; }
    ftg_cap 1.5 >/dev/null && { echo "FAIL ftg 1.5 accepted"; fail=1; }
    [ "$(ftg_bag_cmd /r)" = "ros2 bag record -o /r/ftg_shadow /drive_shadow /ftg_shadow/status" ] || { echo "FAIL ftg bag"; fail=1; }
    local info_ok="/ftg_shadow
  Subscribers:
    /control/status: std_msgs/msg/String
    /scan: sensor_msgs/msg/LaserScan
  Publishers:
    /drive_shadow: ackermann_msgs/msg/AckermannDriveStamped
    /ftg_shadow/status: std_msgs/msg/String
    /parameter_events: rcl_interfaces/msg/ParameterEvent
    /rosout: rcl_interfaces/msg/Log
  Service Servers:
    /ftg_shadow/describe_parameters: rcl_interfaces/srv/DescribeParameters
    /ftg_shadow/set_parameters: rcl_interfaces/srv/SetParameters
  Service Clients:

  Action Servers:

  Action Clients:
"
    [ -z "$(printf '%s' "$info_ok" | ftg_info_problem)" ] || { echo "FAIL ftg info ok flagged: $(printf '%s' "$info_ok" | ftg_info_problem)"; fail=1; }
    [ "$(printf '%s' "${info_ok/\/drive_shadow:/\/exploration\/drive:}" | ftg_info_problem)" = "pub /exploration/drive" ] || { echo "FAIL ftg info /exploration/drive not flagged"; fail=1; }
    [ "$(printf '%s' "${info_ok/\/scan:/\/odom:}" | ftg_info_problem)" = "sub /odom" ] || { echo "FAIL ftg info sub not flagged"; fail=1; }
    [ "$(printf '%s' "${info_ok/  Service Clients:/  Service Clients:
    /x/get: a/srv/B}" | ftg_info_problem)" = "cli /x/get" ] || { echo "FAIL ftg info client not flagged"; fail=1; }
    [[ " $PKILL_LIST " == *" behavior_driver "* && " $PKILL_LIST " == *" map_republisher "* ]] || { echo "FAIL PKILL_LIST"; fail=1; }
    # power check on a fake sysfs + nvpmodel: 25 W + min = max passes; 15 W / one core not pinned fails with the fix
    local t; t=$(mktemp -d)
    local k; mkdir -p "$t/sys/class/devfreq/17000000.gpu"
    for k in 0 1 2 3 4 5; do   # 13 Dec: the Orin's 6 cores
        mkdir -p "$t/sys/devices/system/cpu/cpu$k/cpufreq"
        echo 1510400 > "$t/sys/devices/system/cpu/cpu$k/cpufreq/scaling_min_freq"; echo 1510400 > "$t/sys/devices/system/cpu/cpu$k/cpufreq/scaling_max_freq"
    done
    echo 918000000 > "$t/sys/class/devfreq/17000000.gpu/min_freq"; echo 918000000 > "$t/sys/class/devfreq/17000000.gpu/max_freq"
    printf '#!/bin/sh\necho "NV Power Mode: $(cat %s/mode)"\necho 1\n' "$t" > "$t/nvpmodel"; chmod +x "$t/nvpmodel"; echo 25W > "$t/mode"
    printf '< POWER_MODEL ID=0 NAME=15W >\n< POWER_MODEL ID=1 NAME=25W >\n< POWER_MODEL ID=2 NAME=MAXN_SUPER >\n' > "$t/nvpmodel.conf"
    local pc="SESSION_NVPMODEL=$t/nvpmodel SESSION_SYSFS_ROOT=$t SESSION_NVPMODEL_CONF=$t/nvpmodel.conf"
    ( eval "export $pc"; power_check ) >/dev/null || { echo "FAIL power check 25 W + clocks refused"; fail=1; }
    echo 15W > "$t/mode"
    out=$( eval "export $pc"; power_check ); [ $? = 1 ] && [[ "$out" == *"sudo nvpmodel -m 1 && sudo jetson_clocks"* ]] || { echo "FAIL power check 15 W: $out"; fail=1; }
    # 13 Dec: every phase that starts the stack + ftg-shadow refuses (exit 2, exact fix) before anything starts;
    # begin_phase / start are replaced by tripwires so a missed gate cannot clean or launch anything
    local md="$t/maps_x/final"; mkdir -p "$md/clean" "$md/path"; touch "$md/clean/map_clean.yaml" "$md/path/path_x.csv"
    for ph in "phase_map 0.3" "phase_race 1.0 $md" "phase_brake 1.0 5" "phase_ftg_shadow 0.3"; do
        out=$( eval "export $pc"; DRY=0; begin_phase() { echo TRIPWIRE; exit 3; }; start() { echo TRIPWIRE; exit 3; }; $ph 2>&1 ); rc=$?
        [ $rc = 2 ] && [[ "$out" == *"REFUSED"*"25 W and jetson_clocks"*"sudo nvpmodel -m 1 && sudo jetson_clocks"* && "$out" != *TRIPWIRE* ]] || { echo "FAIL $ph not refused on 15 W (rc $rc): $out"; fail=1; }
    done
    out=$( eval "export $pc"; DRY=1; phase_map 0.3 2>&1 ); [[ "$out" == *"[power]"*"(print only: not checked)"* ]] || { echo "FAIL map dry run power line: $out"; fail=1; }
    echo 25W > "$t/mode"; echo 729600 > "$t/sys/devices/system/cpu/cpu1/cpufreq/scaling_min_freq"
    out=$( eval "export $pc"; power_check ); [ $? = 1 ] && [[ "$out" == *"cpu1 min 729600"* ]] || { echo "FAIL power check clocks: $out"; fail=1; }
    echo 1510400 > "$t/sys/devices/system/cpu/cpu1/cpufreq/scaling_min_freq"; mv "$t/sys/devices/system/cpu/cpu5" "$t/cpu5_off"
    out=$( eval "export $pc"; power_check ); [ $? = 1 ] && [[ "$out" == *"5 CPU cores with cpufreq, want all 6"* ]] || { echo "FAIL power check 5 of 6 cores: $out"; fail=1; }
    mv "$t/cpu5_off" "$t/sys/devices/system/cpu/cpu5"
    ( eval "export $pc"; power_check ) >/dev/null || { echo "FAIL power check 6 pinned cores refused"; fail=1; }
    echo 1510400 > "$t/sys/devices/system/cpu/cpu1/cpufreq/scaling_min_freq"; echo 306000000 > "$t/sys/class/devfreq/17000000.gpu/min_freq"
    ( eval "export $pc"; power_check ) >/dev/null && { echo "FAIL power check GPU not pinned accepted"; fail=1; }
    out=$( export SESSION_NVPMODEL=/nonexistent SESSION_SYSFS_ROOT="$t/none"; power_check ); [ $? = 1 ] || { echo "FAIL power check without nvpmodel accepted"; fail=1; }
    # PP speed profile report: circle R 0.5 (|k| 2) at v_max 1.0 -> minimum sqrt(1.5 / 2) = 0.87; R 1.0 -> flat
    python3 -c "
import math, sys
for name, R in (('c05', 0.5), ('c10', 1.0)):
    with open(sys.argv[1] + '/' + name + '.csv', 'w') as f:
        f.write('x,y,yaw,s,curvature\n')
        n = int(2 * math.pi * R / 0.05)
        for i in range(n):
            a = 2 * math.pi * i / n
            f.write('%.4f,%.4f,%.4f,%.4f,%.4f\n' % (R * math.sin(a), R - R * math.cos(a), a, R * a, 1 / R))
" "$t"
    out=$(cd "$REPO_LOCAL" && profile_report "$t/c05.csv" 1.0 2>&1); [[ "$out" == *"minimum 0.87 m/s"* ]] || { echo "FAIL profile R 0.5: $out"; fail=1; }
    out=$(cd "$REPO_LOCAL" && profile_report "$t/c10.csv" 1.0 2>&1); [[ "$out" == *"minimum 1.00 m/s"*"(flat"* ]] || { echo "FAIL profile R 1.0: $out"; fail=1; }
    # wait_bag: no metadata -> wait fails; metadata + a recorder still writing that dir -> fails; recorder gone -> ok;
    # a recorder of ANOTHER dir (<run>/ftg_shadow vs <run>/bag) does not block
    mkdir -p "$t/run/bag"
    wait_bag "$t/run/bag" 1 >/dev/null && { echo "FAIL wait_bag without metadata.yaml"; fail=1; }
    touch "$t/run/bag/metadata.yaml"
    bash -c "exec -a 'ros2 bag record -o $t/run/bag' sleep 30" & local rp=$!
    bash -c "exec -a 'ros2 bag record -o $t/run/ftg_shadow' sleep 30" & local rp2=$!
    sleep 0.3
    wait_bag "$t/run/bag" 2 >/dev/null && { echo "FAIL wait_bag with the recorder running"; fail=1; }
    kill $rp; wait $rp 2>/dev/null
    wait_bag "$t/run/bag" 2 >/dev/null || { echo "FAIL wait_bag after the recorder exited"; fail=1; }
    kill $rp2; wait $rp2 2>/dev/null
    # 14 Dec: implementation switches: defaults = today (python), printed on the launch line; bad values refused
    [ "$(SESSION_EKF_INPUTS=python; stack_switches)" = " ekf_inputs:=python" ] || { echo "FAIL default switches: $(stack_switches)"; fail=1; }
    [[ "$(SESSION_EKF_INPUTS=cpp; stack_switches)" == *" ekf_inputs:=cpp"* ]] || { echo "FAIL ekf_inputs cpp"; fail=1; }
    out=$( SESSION_EKF_INPUTS=rust; check_switches 2>&1 ); [ $? = 2 ] && [[ "$out" == *"SESSION_EKF_INPUTS must be python or cpp"* ]] || { echo "FAIL SESSION_EKF_INPUTS rust accepted: $out"; fail=1; }
    out=$( SESSION_EKF_INPUTS=cpp; DRY=1; EVID="$t"; phase_race 1.0 "$md" 2>&1 ); [[ "$out" == *"[launch]"*"slam:=false guard_length_mode:=brake_table guard_brake_current_a:=5 ekf_inputs:=cpp"* ]] || { echo "FAIL race dry run ekf_inputs: $out"; fail=1; }   # 22 Dec: brake_table default
    out=$( SESSION_EKF_INPUTS=bad; DRY=1; EVID="$t"; phase_map 0.3 2>&1 ); [ $? = 2 ] || { echo "FAIL map with a bad switch not refused"; fail=1; }
    [[ " $PKILL_LIST " == *" ekf_inputs_node "* ]] || { echo "FAIL PKILL_LIST ekf_inputs_node"; fail=1; }
    # 14 Dec I3: the judge's steering line comes from steer_delay.py --stages (stubbed here: no bag)
    out=$( python3() { printf 'steer delay: x\n  steering: drive->servo 31 ms, servo->yaw Td 0.08 s tau 0.15 s\n'; }; steer_judge_line /x "$t/sd.json" )
    [ "$out" = "steering: drive->servo 31 ms, servo->yaw Td 0.08 s tau 0.15 s" ] || { echo "FAIL steer_judge_line: $out"; fail=1; }
    # 14 Dec B / D: imu_impl / guard_impl / mux_forward_on_arrival only when switched on; bad values refused
    [ "$(SESSION_IMU_IMPL=cpp SESSION_GUARD_IMPL=cpp SESSION_MUX_FORWARD=1 SESSION_EKF_INPUTS=cpp; stack_switches)" = " ekf_inputs:=cpp imu_impl:=cpp guard_impl:=cpp mux_forward_on_arrival:=true" ] || { echo "FAIL B/D switches: $(SESSION_IMU_IMPL=cpp SESSION_GUARD_IMPL=cpp SESSION_MUX_FORWARD=1; stack_switches)"; fail=1; }
    for bad in "SESSION_IMU_IMPL=c" "SESSION_GUARD_IMPL=numpy" "SESSION_MUX_FORWARD=yes"; do
        out=$( eval "$bad"; check_switches 2>&1 ); [ $? = 2 ] && [[ "$out" == *"${bad%%=*} must be"* ]] || { echo "FAIL $bad accepted: $out"; fail=1; }
    done
    out=$( SESSION_IMU_IMPL=cpp SESSION_GUARD_IMPL=cpp SESSION_MUX_FORWARD=1; DRY=1; EVID="$t"; phase_race 1.0 "$md" 2>&1 ); [[ "$out" == *"[launch]"*"ekf_inputs:=python imu_impl:=cpp guard_impl:=cpp mux_forward_on_arrival:=true"* ]] || { echo "FAIL race dry run B/D switches"; fail=1; }
    [[ " $PKILL_LIST " == *" bmi160 "* ]] && [[ "bmi160_node_cpp" =~ ${RENICE_HIGH[7]} ]] || { echo "FAIL bmi160_node_cpp not in PKILL_LIST / RENICE_HIGH"; fail=1; }
    # 14 Dec (G2): ps4_link_node next to joy_node in map / race / brake (print only: placeholder path); run lines
    out=$( DRY=1; EVID="$t"; phase_race 1.0 "$md" 2>&1 ); [[ "$out" == *"[joy]"*"[ps4_link]"*"ps4_link_node --ros-args -p hidraw_path:=<hidraw"* ]] || { echo "FAIL race ps4_link line: $out"; fail=1; }
    out=$( DRY=1; EVID="$t"; phase_map 0.3 2>&1 ); [[ "$out" == *"[ps4_link]"* ]] || { echo "FAIL map ps4_link"; fail=1; }
    out=$( DRY=1; EVID="$t"; phase_map 0.5 2>&1 ); [[ "$out" == *"mapping speed 0.5 m/s"* && "$out" != *"THIS RUN IS AT"* ]] || { echo "FAIL map 0.5 text"; fail=1; }
    out=$( DRY=1; EVID="$t"; phase_map 1.0 2>&1 ); [[ "$out" == *"THIS RUN IS AT 1.0 m/s"* ]] || { echo "FAIL map 1.0 text"; fail=1; }
    out=$( DRY=1; EVID="$t"; phase_brake 1.0 5 2>&1 ); [[ "$out" == *"[ps4_link]"* ]] || { echo "FAIL brake ps4_link"; fail=1; }
    printf 'PHASE=race\nSPEED=2.0\nDRIVER=pure_pursuit\nPS4_LINK=cpp\n' > "$t/state.env"
    out=$( STATE="$t/state.env"; run_cmd "x" ); [[ "$out" == *"auto_supervisor.py --driver pure_pursuit --ps4-link-source cpp --note"* ]] || { echo "FAIL run_cmd cpp: $out"; fail=1; }
    printf 'PHASE=brake\nSPEED=1.0\n' > "$t/state.env"
    out=$( STATE="$t/state.env"; run_cmd ); [[ "$out" == *"teleop_ps4 --speed 1.0 --fast --ps4-link-source python" ]] || { echo "FAIL run_cmd brake default: $out"; fail=1; }
    out=$( SESSION_PS4_LINK=rust; check_switches 2>&1 ); [ $? = 2 ] || { echo "FAIL SESSION_PS4_LINK rust accepted"; fail=1; }
    out=$( DRY=0; power_gate() { :; }; find_ps4_hidraw() { echo "REFUSED: PS4 controller: no hidraw node" >&2; exit 2; }; begin_phase() { echo TRIPWIRE; exit 3; }; start() { echo TRIPWIRE; exit 3; }; phase_race 1.0 "$md" 2>&1 ); rc=$?
    [ $rc = 2 ] && [[ "$out" != *TRIPWIRE* ]] || { echo "FAIL race without a controller not refused before start (rc $rc): $out"; fail=1; }
    [[ " $PKILL_LIST " == *" ps4_link_node "* ]] || { echo "FAIL PKILL_LIST ps4_link_node"; fail=1; }
    # C2: joy_node coalesce_interval_ms (default 20, printed on the joy line); 0 / 21 / x refused
    [[ "$JOY_CMD" == *"-p sticky_buttons:=false -p coalesce_interval_ms:=20" ]] || { echo "FAIL joy coalesce default: $JOY_CMD"; fail=1; }
    out=$( DRY=1; EVID="$t"; phase_race 1.0 "$md" 2>&1 ); [[ "$out" == *"[joy]"*"coalesce_interval_ms:=20"* ]] || { echo "FAIL race joy line"; fail=1; }
    for c in 0 21 x ""; do out=$( SESSION_JOY_COALESCE_MS="$c"; check_switches 2>&1 ); [ $? = 2 ] || { echo "FAIL SESSION_JOY_COALESCE_MS '$c' accepted"; fail=1; }; done
    ( SESSION_JOY_COALESCE_MS=1; check_switches ) || { echo "FAIL SESSION_JOY_COALESCE_MS 1 refused"; fail=1; }
    # F1 clock: fake timedatectl / sudo; synchronized -> left on; not synchronized + NTP on -> set-ntp false + marker,
    # stop restores; NTP already off -> left; clock.json written
    printf '#!/bin/sh\ncase "$*" in *NTPSynchronized*) cat %s/sync ;; *"-p NTP "*) cat %s/ntp ;; *set-ntp*) echo "$*" >> %s/setntp.log ;; esac\n' "$t" "$t" "$t" > "$t/tdc"; chmod +x "$t/tdc"
    printf '#!/bin/sh\necho "sudo $*" >> %s/sudo.log\n"$@"\n' "$t" > "$t/fsudo"; chmod +x "$t/fsudo"
    echo yes > "$t/sync"; echo yes > "$t/ntp"
    out=$( DRY=0; STATE_DIR="$t"; TIMEDATECTL="$t/tdc"; SUDO="$t/fsudo"; clock_policy 2>&1 ); [[ "$out" == *"clock: NTP synchronized, slewing only"* && ! -f "$t/ntp_disabled_by_session" && ! -f "$t/sudo.log" ]] || { echo "FAIL clock synchronized: $out"; fail=1; }
    grep -q '"policy": "ntp_on_synchronized_slewing"' "$t/clock.json" || { echo "FAIL clock.json synchronized: $(cat "$t/clock.json")"; fail=1; }
    echo no > "$t/sync"
    out=$( DRY=0; STATE_DIR="$t"; TIMEDATECTL="$t/tdc"; SUDO="$t/fsudo"; clock_policy 2>&1 ); [[ "$out" == *"NOT synchronized and NTP on"*"set-ntp false"* && -f "$t/ntp_disabled_by_session" ]] || { echo "FAIL clock not synchronized: $out"; fail=1; }
    grep -q "set-ntp false" "$t/setntp.log" && grep -q '"policy": "ntp_off_by_session"' "$t/clock.json" || { echo "FAIL set-ntp false / clock.json"; fail=1; }
    out=$( DRY=0; STATE_DIR="$t"; TIMEDATECTL="$t/tdc"; SUDO="$t/fsudo"; clock_restore 2>&1 ); grep -q "set-ntp true" "$t/setntp.log" && [ ! -f "$t/ntp_disabled_by_session" ] || { echo "FAIL clock restore: $out"; fail=1; }
    : > "$t/setntp.log"; out=$( DRY=0; STATE_DIR="$t"; TIMEDATECTL="$t/tdc"; SUDO="$t/fsudo"; clock_restore 2>&1 ); [ ! -s "$t/setntp.log" ] || { echo "FAIL clock restore without marker touched NTP"; fail=1; }
    echo no > "$t/ntp"; rm -f "$t/sudo.log"
    out=$( DRY=0; STATE_DIR="$t"; TIMEDATECTL="$t/tdc"; SUDO="$t/fsudo"; clock_policy 2>&1 ); [[ "$out" == *"NTP already off"* && ! -f "$t/sudo.log" ]] || { echo "FAIL clock NTP off: $out"; fail=1; }
    out=$( DRY=1; EVID="$t"; phase_race 1.0 "$md" 2>&1 ); [[ "$out" == *"[clock]"*"(print only: not checked"* && "$out" == *"[renice]"* && "$out" == *"lookahead_gain_s:=0.8 -p lookahead_max_m:=2.2"* ]] || { echo "FAIL race dry run clock / renice / PP defaults: $out"; fail=1; }
    # F2 renice: fake processes by name; +10 applied without sudo; -5 with a failing sudo -> exact command printed
    bash -c "exec -a 'python3 -u tools/real_car_tests/map_republisher.py --ros-args' sleep 30" & local fp1=$!
    bash -c "exec -a 'python3 -u /x/physical_drive_mux.py --ros-args' sleep 30" & local fp2=$!
    sleep 0.3
    printf '#!/bin/sh\nexit 1\n' > "$t/nosudo"; chmod +x "$t/nosudo"
    out=$( DRY=0; SUDO="$t/nosudo"; renice_stack 2>&1 )
    [[ "$out" == *"nice 10 pid $fp1"* && "$out" == *"NOT reniced pid $fp2 (physical_drive_mux\.py): run by hand: sudo renice -n -5 -p $fp2"* ]] || { echo "FAIL renice: $out"; fail=1; }
    [ "$(ps -o ni= -p $fp1 | tr -d ' ')" = 10 ] && [ "$(ps -o ni= -p $fp2 | tr -d ' ')" = 0 ] || { echo "FAIL renice values"; fail=1; }
    out=$( SESSION_RENICE=0; renice_stack 2>&1 ); [[ "$out" == *"off (SESSION_RENICE=0)"* ]] || { echo "FAIL renice off"; fail=1; }
    bash -c "exec -a 'ros2 topic hz /scan' sleep 30" & local fp3=$!
    sleep 0.2; out=$( topic_tool_warning 2>&1 ); [[ "$out" == *"WARNING: ros2 topic hz / echo running"*"$fp3"* ]] || { echo "FAIL topic tool warning: $out"; fail=1; }
    kill $fp1 $fp2 $fp3; wait $fp1 $fp2 $fp3 2>/dev/null
    # 17 Dec G6: guard switches: brake_table at the phase current; plan in race only; 22 Dec: default brake_table, fixed
    # passes nothing
    [ "$(guard_switches 1.0 race)" = " guard_length_mode:=brake_table guard_brake_current_a:=5" ] || { echo "FAIL default guard switches (22 Dec brake_table): $(guard_switches 1.0 race)"; fail=1; }
    [ -z "$(SESSION_GUARD_LENGTH=fixed; guard_switches 1.0 race)" ] || { echo "FAIL fixed guard switches"; fail=1; }
    [ "$(SESSION_GUARD_LENGTH=brake_table; guard_switches 2.0 race)" = " guard_length_mode:=brake_table guard_brake_current_a:=15" ] || { echo "FAIL guard brake_table 2.0"; fail=1; }
    [ "$(SESSION_GUARD_LENGTH=brake_table SESSION_GUARD_PATH=plan; guard_switches 1.0 race)" = " guard_length_mode:=brake_table guard_brake_current_a:=5 guard_path_source:=plan" ] || { echo "FAIL guard plan race"; fail=1; }
    [ "$(SESSION_GUARD_LENGTH=brake_table SESSION_GUARD_PATH=plan; guard_switches 0.5 map)" = " guard_length_mode:=brake_table guard_brake_current_a:=5" ] || { echo "FAIL guard plan map"; fail=1; }
    for bad in "SESSION_GUARD_LENGTH=long" "SESSION_GUARD_PATH=map" "SESSION_GUARD_LENGTH=fixed SESSION_GUARD_PATH=plan SESSION_GUARD_PATH_USER=plan" \
               "SESSION_R1=press" "SESSION_AUTO_RESUME=yes" "SESSION_LINE=fast"; do
        out=$( eval "$bad"; check_switches 2>&1 ); [ $? = 2 ] || { echo "FAIL $bad accepted"; fail=1; }
    done
    out=$( SESSION_GUARD_LENGTH=brake_table SESSION_GUARD_PATH=plan; DRY=1; EVID="$t"; phase_race 1.0 "$md" 2>&1 ); [[ "$out" == *"[guard] SESSION_GUARD_LENGTH=brake_table SESSION_GUARD_PATH=plan"* && "$out" == *"[launch]"*"slam:=false guard_length_mode:=brake_table guard_brake_current_a:=5 guard_path_source:=plan ekf_inputs"* ]] || { echo "FAIL race dry run guard switches: $out"; fail=1; }
    out=$( DRY=1; EVID="$t"; phase_race 1.0 "$md" 2>&1 ); [[ "$out" == *"[guard] SESSION_GUARD_LENGTH=brake_table SESSION_GUARD_PATH=arc -> mux: guard_length_mode:=brake_table guard_brake_current_a:=5"* && "$out" == *"[launch]"*"slam:=false guard_length_mode:=brake_table guard_brake_current_a:=5 ekf_inputs"* && "$out" != *guard_path_source* ]] || { echo "FAIL race dry run guard default (22 Dec brake_table): $out"; fail=1; }
    out=$( SESSION_GUARD_LENGTH=fixed; DRY=1; EVID="$t"; phase_race 1.0 "$md" 2>&1 ); [[ "$out" == *"[guard] SESSION_GUARD_LENGTH=fixed"*"(none: fixed"* && "$out" != *guard_length_mode* ]] || { echo "FAIL race dry run guard fixed"; fail=1; }
    # 22 Dec B: the default in a fresh process with no SESSION_GUARD_* in the environment (map 0.5 dry run)
    out=$( env -u SESSION_GUARD_LENGTH -u SESSION_GUARD_PATH SESSION_DRY_RUN=1 SESSION_EVIDENCE="$t" bash "$HERE/session.sh" map 0.5 2>&1 ); [[ "$out" == *"[guard] SESSION_GUARD_LENGTH=brake_table SESSION_GUARD_PATH=arc"* && "$out" == *"[launch]"*"guard_speed_dependent:=false guard_length_mode:=brake_table guard_brake_current_a:=5 ekf_inputs:=python"* && "$out" != *guard_path_source* ]] || { echo "FAIL 22 Dec default guard brake_table (fresh process): $out"; fail=1; }
    # 23 Dec 17:10: fresh process, race with Pure Pursuit -> the arc by default (no guard_path_source); plan only when set
    out=$( env -u SESSION_GUARD_LENGTH -u SESSION_GUARD_PATH SESSION_DRY_RUN=1 SESSION_EVIDENCE="$t" bash "$HERE/session.sh" race 1.0 "$md" 2>&1 ); [[ "$out" == *"[launch]"*"guard_length_mode:=brake_table guard_brake_current_a:=5 ekf_inputs"* && "$out" != *guard_path_source* && "$out" == *"guard brake_table / arc (1.0 m/s -> 0.50 m)"* ]] || { echo "FAIL 23 Dec 17:10 default guard arc in race (fresh process): $out"; fail=1; }
    if declare -F behavior_cmd >/dev/null; then
        out=$( env -u SESSION_GUARD_LENGTH -u SESSION_GUARD_PATH SESSION_RACE_DRIVER=behavior SESSION_DRY_RUN=1 SESSION_EVIDENCE="$t" bash "$HERE/session.sh" race 0.5 "$md" 2>&1 ); [[ "$out" == *"[launch]"*"guard_brake_current_a:=5 ekf_inputs"* && "$out" != *guard_path_source* ]] || { echo "FAIL 23 Dec behavior race keeps arc: $out"; fail=1; }
    fi
    out=$( env -u SESSION_GUARD_PATH SESSION_GUARD_LENGTH=fixed SESSION_DRY_RUN=1 SESSION_EVIDENCE="$t" bash "$HERE/session.sh" race 1.0 "$md" 2>&1 ); [[ "$out" == *"[launch]"* && "$out" != *guard_path_source* && "$out" != *guard_length_mode* ]] || { echo "FAIL 23 Dec fixed + default path refused or plan passed: $out"; fail=1; }
    # 22 Dec (C): the RUNNING banner of the three B3 dry runs (no SESSION_* in the environment), bold, right before
    # [launch]; with SESSION_* set: MPC / FTG / plan / fixed and one "set:" line per variable
    local cf=0 rb=$'\033[1mRUNNING: '
    out=$( SESSION_ENV_SET=; SESSION_HOSTNAME=ftenth-desktop; DRY=1; EVID="$t"; phase_race 1.0 "$md" 2>&1 )
    [[ "$out" == *"${rb}race 1.0 | driver pure_pursuit | steering PP | guard brake_table / arc (1.0 m/s -> 0.50 m) | map maps_x/final | line path_x.csv | host ftenth-desktop"$'\033[0m\n'"set: (no SESSION_* in the environment: every default)"$'\n\033[1m[launch]'* ]] || { echo "FAIL C banner race 1.0: $out"; cf=1; }
    out=$( SESSION_ENV_SET=; SESSION_HOSTNAME=ftenth-desktop; DRY=1; EVID="$t"; profile_report() { :; }; phase_race 3.0 "$md" --profile 2>&1 )
    [[ "$out" == *"${rb}race 3.0 --profile | driver pure_pursuit | steering PP | guard brake_table / arc (3.0 m/s -> 1.50 m) | map maps_x/final | line path_x.csv | host ftenth-desktop"* ]] || { echo "FAIL C banner race 3.0: $out"; cf=1; }
    out=$( SESSION_ENV_SET=; SESSION_HOSTNAME=ftenth-desktop; DRY=1; EVID="$t"; phase_map 0.5 2>&1 )
    [[ "$out" == *"${rb}map 0.5 | driver wall follower | steering - | guard brake_table / arc (0.5 m/s -> 0.20 m) | map - | line - | host ftenth-desktop"$'\033[0m\n'"set: (no SESSION_* in the environment: every default)"$'\n\033[1m[launch]'* ]] || { echo "FAIL C banner map 0.5: $out"; cf=1; }
    out=$( SESSION_ENV_SET=$'SESSION_GUARD_PATH=plan\nSESSION_PP_ARGS=-p controller:=mpc'; SESSION_GUARD_PATH=plan SESSION_PP_ARGS='-p controller:=mpc'; SESSION_HOSTNAME=x; DRY=1; EVID="$t"; profile_report() { :; }; phase_race 2.0 "$md" --profile 2>&1 )
    [[ "$out" == *"${rb}race 2.0 --profile | driver pure_pursuit | steering MPC | guard brake_table / plan (2.0 m/s -> 0.85 m) |"*$'\n'"set: SESSION_GUARD_PATH=plan"$'\n'"set: SESSION_PP_ARGS=-p controller:=mpc"$'\n\033[1m[launch]'* ]] || { echo "FAIL C banner MPC / plan / set lines: $out"; cf=1; }
    out=$( SESSION_ENV_SET=x; SESSION_GUARD_LENGTH=fixed SESSION_DRIVER_ARGS='-p mode:=ftg'; DRY=1; EVID="$t"; phase_map 1.0 2>&1 )
    [[ "$out" == *"${rb}map 1.0 | driver FTG | steering - | guard fixed / arc (1.0 m/s -> 0.80 m) |"* ]] || { echo "FAIL C banner FTG / fixed: $out"; cf=1; }
    [ "$(SESSION_GUARD_LENGTH=fixed; guard_len 2.0)" = 1.26 ] && [ "$(SESSION_GUARD_LENGTH=fixed; guard_len 1.5)" = 1.42 ] && [ "$(guard_len 2.5)" = 1.10 ] || { echo "FAIL C guard_len"; cf=1; }
    [ "$(last_param controller '-p controller:=mpc -p x:=1 -p controller:=mpc_shadow' pp)" = mpc_shadow ] && [ "$(last_param controller '-p xcontroller:=mpc' pp)" = pp ] || { echo "FAIL C last_param"; cf=1; }
    out=$( SESSION_ENV_SET=x; DRY=1; EVID="$t"; phase_brake 1.0 5 2>&1 ); [[ "$out" == *"${rb}brake 1.0 | driver PS4 teleop"*"| guard - (teleop"* ]] || { echo "FAIL C banner brake: $out"; cf=1; }
    out=$( SESSION_RACE_DRIVER=behavior; behavior_cmd() { :; }; running_banner race 0.5 "" "$md" "$md/path/path_x.csv" 2>&1 ); [[ "$out" == *"driver behavior | steering behavior (own)"* ]] || { echo "FAIL C banner behavior: $out"; cf=1; }
    out=$( SESSION_RACE_DRIVER=behavior; unset -f behavior_cmd; running_banner race 0.5 "" "$md" "$md/path/path_x.csv" 2>&1 ); [[ "$out" == *"driver pure_pursuit | steering PP"* ]] || { echo "FAIL C banner leftover SESSION_RACE_DRIVER without the behaviour driver: $out"; cf=1; }
    [ $cf = 0 ] && echo "PASS: session.sh 22 Dec (C): RUNNING banner (bold, right before [launch]) for race 1.0 / race 3.0 --profile / map 0.5 with no SESSION_* set (guard brake_table / arc 0.50 / 1.50 / 0.20 m), MPC + plan + one set: line per variable, FTG + fixed (0.80 m), brake (teleop), behavior only where session.sh has it (a leftover SESSION_RACE_DRIVER elsewhere prints pure_pursuit); guard_len = physical_path_guard (fixed 1.5: 1.42 (1.425), 2.0: 1.26; brake_table 2.5: 1.10)."
    [ $cf = 0 ] || fail=1
    # 17 Dec (J): judge refuses while a supervisor / runner / bag recorder / the phase runs; passes when none does
    bash -c "exec -a 'python3 tools/real_car_tests/auto_supervisor.py --driver pure_pursuit' sleep 30" & local jp=$!
    sleep 0.3
    out=$( STATE_DIR="$t"; SESSION_NO_TMUX=1; phase_judge 2>&1 ); rc=$?
    [ $rc = 2 ] && [[ "$out" == *"still running: pid $jp"*"REFUSED: judge: run session.sh stop first"* ]] || { echo "FAIL judge with a supervisor running (rc $rc): $out"; fail=1; }
    kill $jp; wait $jp 2>/dev/null
    bash -c "exec -a 'ros2 bag record -o /x/20261216_183020_amcl_shadow /amcl_shadow/pose' sleep 30" & jp=$!
    sleep 0.3
    out=$( STATE_DIR="$t"; SESSION_NO_TMUX=1; phase_judge 2>&1 ); [ $? = 2 ] && [[ "$out" == *"bag record -o /x/20261216_183020_amcl_shadow"* ]] || { echo "FAIL judge with a recorder running: $out"; fail=1; }
    kill $jp; wait $jp 2>/dev/null
    echo "launch 12345" > "$t/pids"
    out=$( STATE_DIR="$t"; SESSION_NO_TMUX=1; phase_judge 2>&1 ); [ $? = 2 ] && [[ "$out" == *"phase components listed"* ]] || { echo "FAIL judge with phase pids: $out"; fail=1; }
    rm -f "$t/pids"
    out=$( STATE_DIR="$t"; SESSION_NO_TMUX=1; EVID="$t/none"; phase_judge 2>&1 ); [[ "$out" != *"stop first"* && "$out" == *"no run in"* ]] || { echo "FAIL judge refused with nothing running: $out"; fail=1; }
    # 17 Dec (K): two usable maps of the newest date -> refused with both listed; one -> chosen and reported; an older
    # date never wins over a newer one; a folder without a path does not count
    local ke="$t/kev"
    for d in maps_20261213b maps_20261216 maps_20261216c; do mkdir -p "$ke/$d/final/clean" "$ke/$d/final/path"; touch "$ke/$d/final/clean/map_clean.yaml"; printf 'x,y,yaw,s,curvature\n0,0,0,0,0\n1,0,0,1,0\n' > "$ke/$d/final/path/path_${d#maps_}.csv"; done
    mkdir -p "$ke/maps_20261216b/final/clean"; touch "$ke/maps_20261216b/final/clean/map_clean.yaml"
    out=$( EVID="$ke"; newest_map_dir 2>&1 ); rc=$?
    [ $rc = 1 ] && [[ "$out" == *"more than one map folder of the newest date 20261216"*"maps_20261216/final"*"maps_20261216b   (no usable"*"maps_20261216c/final"* ]] || { echo "FAIL K two maps not refused (rc $rc): $out"; fail=1; }
    out=$( DRY=1; EVID="$ke"; phase_race 1.0 2>&1 ); [ $? = 2 ] && [[ "$out" == *"REFUSED: no single newest"* ]] || { echo "FAIL K race without map not refused: $out"; fail=1; }
    rm -rf "$ke/maps_20261216"
    out=$( EVID="$ke"; newest_map_dir 2>&1 ); [ "$out" = "$ke/maps_20261216c/final" ] || { echo "FAIL K single map: $out"; fail=1; }
    out=$( DRY=1; EVID="$ke"; phase_race 1.0 2>&1 ); [[ "$out" == *"[map] $ke/maps_20261216c/final"*"path_20261216c.csv"*"length 2.00 m, 2 points"* ]] || { echo "FAIL K map report: $out"; fail=1; }
    local sw_fail=$fail
    # 17 Dec (P5): SESSION_PP_IMPL / SESSION_PP_HZ
    [ "$(SESSION_PP_IMPL=cpp; pp_cmd /x.csv 2.0 1)" = "ros2 run f1tenth_pure_pursuit_cpp pure_pursuit_driver --ros-args -p path_csv:=/x.csv -p speed_mps:=2.0 -p speed_profile:=true -p v_max_mps:=2.0 -p accel_mps2:=1.5 -p a_accel_mps2:=1.5 -p a_lat_mps2:=2.0 -p lookahead_gain_s:=0.8 -p lookahead_max_m:=2.2 -p publish_hz:=$PP_CPP_HZ_DEFAULT.0" ] || { echo "FAIL pp_cmd cpp: $(SESSION_PP_IMPL=cpp; pp_cmd /x.csv 2.0 1)"; sw_fail=1; }
    [ "$(SESSION_PP_IMPL=cpp SESSION_PP_HZ=20 SESSION_PP_ARGS='-p publish_hz:=30.0'; pp_cmd /x.csv 0.7)" = "ros2 run f1tenth_pure_pursuit_cpp pure_pursuit_driver --ros-args -p path_csv:=/x.csv -p speed_mps:=0.7 -p lookahead_gain_s:=0.8 -p lookahead_max_m:=2.2 -p publish_hz:=20.0 -p publish_hz:=30.0" ] || { echo "FAIL pp_cmd cpp hz / args order"; sw_fail=1; }
    [ "$(SESSION_PP_HZ=40; pp_cmd /x.csv 0.7)" = "python3 tools/real_car_tests/pure_pursuit_driver.py --ros-args -p path_csv:=/x.csv -p speed_mps:=0.7 -p lookahead_gain_s:=0.8 -p lookahead_max_m:=2.2 -p publish_hz:=40.0" ] || { echo "FAIL pp_cmd python hz"; sw_fail=1; }
    for bad in "SESSION_PP_IMPL=rust" "SESSION_PP_HZ=19" "SESSION_PP_HZ=51" "SESSION_PP_HZ=4x"; do
        out=$( eval "$bad"; check_switches 2>&1 ); [ $? = 2 ] && [[ "$out" == *"SESSION_PP_"* ]] || { echo "FAIL $bad accepted: $out"; sw_fail=1; }
    done
    out=$( SESSION_PP_IMPL=cpp SESSION_PP_HZ=50; check_switches 2>&1 ) || { echo "FAIL cpp / 50 refused: $out"; sw_fail=1; }
    out=$( SESSION_PP_IMPL=cpp SESSION_PP_ARGS='-p controller:=mpc'; check_switches 2>&1 ); [ $? = 2 ] && [[ "$out" == *"needs SESSION_PP_IMPL=python"* ]] || { echo "FAIL MPC with the C++ PP accepted: $out"; sw_fail=1; }
    out=$( SESSION_PP_ARGS='-p controller:=mpc_shadow'; check_switches 2>&1 ) || { echo "FAIL MPC shadow with the Python PP refused: $out"; sw_fail=1; }
    [[ "$(SESSION_PP_IMPL=cpp; pp_say)" == *"C++ f1tenth_pure_pursuit_cpp at $PP_CPP_HZ_DEFAULT Hz (publish_hz passed)"* ]] && [[ "$(pp_say)" == *"Python pure_pursuit_driver.py at 20 Hz"* ]] || { echo "FAIL pp_say"; sw_fail=1; }
    [[ "/home/ftenth/f1tenth_uj/install/f1tenth_pure_pursuit_cpp/lib/f1tenth_pure_pursuit_cpp/pure_pursuit_driver --ros-args" =~ ${RENICE_HIGH[10]} ]] && [[ " $PKILL_LIST " == *" pure_pursuit "* ]] || { echo "FAIL C++ PP renice / pkill pattern"; sw_fail=1; }
    [ $sw_fail = 0 ] && echo "PASS: 14 Dec switches: SESSION_EKF_INPUTS python (default) / cpp -> ekf_inputs:= on every stack launch line (printed); other values refused before anything starts; PKILL_LIST + ekf_inputs_node. G2: ps4_link_node next to joy_node in map / race / brake, no controller hidraw = refused before anything starts; SESSION_PS4_LINK python (default) / cpp saved with the phase -> --ps4-link-source on the supervisor / runner line. C2: joy_node -p coalesce_interval_ms:=\$SESSION_JOY_COALESCE_MS (default 20, 1..20). F1: clock synchronized -> NTP left on; not synchronized + NTP on -> sudo set-ntp false + marker, stop restores only with the marker; NTP off -> left; clock.json. F2: renice +10 / -5 by exact pattern on every thread, no sudo -> exact command printed, SESSION_RENICE=0 off; ros2 topic hz / echo warning. F3: race PP lookahead_gain_s 0.8 / lookahead_max_m 2.2, SESSION_PP_ARGS after them. B / D: SESSION_IMU_IMPL / SESSION_GUARD_IMPL / SESSION_MUX_FORWARD -> imu_impl:= / guard_impl:= / mux_forward_on_arrival:= only when switched on; bad values refused. I3: judge steering line from steer_delay.py --stages for PP runs. 17 Dec G6: SESSION_GUARD_LENGTH brake_table (22 Dec default, checked in a fresh process; + the phase brake current) / fixed (nothing passed) and SESSION_GUARD_PATH arc / plan (race only; needs brake_table), printed as [guard]; bad values refused. 17 Dec J: judge refused (exit 2, \"run session.sh stop first\") while a supervisor / runner, a bag recorder or the phase runs. 17 Dec K: race without a map argument refused when the newest date has more than one usable maps_<date>* folder (listed); the chosen map folder, path CSV, length and file times printed before anything starts. 17 Dec P5: SESSION_PP_IMPL python (default, line unchanged) / cpp (ros2 run f1tenth_pure_pursuit_cpp pure_pursuit_driver, publish_hz $PP_CPP_HZ_DEFAULT unless SESSION_PP_HZ), SESSION_PP_HZ 20..50 for both (SESSION_PP_ARGS still last), bad values refused, printed as [pp]; renice / pkill patterns cover the C++ binary."
    # 21 Dec (F2): host guard (function only: the test never reaches a phase)
    local hc hf=0
    for hc in clean map race brake ftg-shadow run stop; do
        out=$( DRY=0; SESSION_ALLOW_HOST=0; SESSION_HOSTNAME=laptop host_guard "$hc" 2>&1 ); [ $? = 2 ] && [[ "$out" == *"REFUSED: session.sh $hc starts / stops ROS processes and this host is laptop, not the car (ftenth-desktop)"* ]] || { echo "FAIL host guard $hc: $out"; hf=1; }
        ( DRY=0; SESSION_ALLOW_HOST=0; SESSION_HOSTNAME=ftenth-desktop host_guard "$hc" ) >/dev/null 2>&1 || { echo "FAIL host guard on the car: $hc"; hf=1; }
        out=$( DRY=0; SESSION_ALLOW_HOST=1; SESSION_HOSTNAME=laptop host_guard "$hc" 2>&1 ); [ $? = 0 ] && [[ "$out" == *"IS NOT THE CAR"*"SESSION_ALLOW_HOST=1"* ]] || { echo "FAIL host guard override $hc: $out"; hf=1; }
        ( DRY=1; SESSION_ALLOW_HOST=0; SESSION_HOSTNAME=laptop host_guard "$hc" ) >/dev/null 2>&1 || { echo "FAIL host guard dry run $hc"; hf=1; }
    done
    for hc in status judge logs print "" --self-test; do
        ( DRY=0; SESSION_ALLOW_HOST=0; SESSION_HOSTNAME=laptop host_guard "$hc" ) >/dev/null 2>&1 || { echo "FAIL host guard blocks $hc"; hf=1; }
    done
    [ $hf = 0 ] && echo "PASS: session.sh 21 Dec (F2): clean / map / race / brake / ftg-shadow / run / stop refused (exit 2, text) on a host other than ftenth-desktop; SESSION_ALLOW_HOST=1 runs with a red warning; dry run (print), status, judge, logs, --self-test run anywhere."
    [ $hf = 0 ] || fail=1
    # 23 Dec: SESSION_LINE (ga default / centre), SESSION_START_S / SESSION_START_POSE, R1 / auto-resume on the run line
    local f23=0 lt="$t/l23" p
    mkdir -p "$lt"/maps_20991231/final/{clean,path} "$lt"/maps_20991231_ga/final/{clean,path}
    touch "$lt"/maps_20991231/final/clean/map_clean.yaml "$lt"/maps_20991231_ga/final/clean/map_clean.yaml
    printf 'x,y,yaw,s\n0,0,0,0\n1,0,0,1\n1,1,1.57,2\n0,1,3.14,3\n' > "$lt"/maps_20991231/final/path/path_20991231.csv
    cp "$lt"/maps_20991231/final/path/path_20991231.csv "$lt"/maps_20991231_ga/final/path/path_20991231_ga.csv
    [ "$( EVID="$lt"; SESSION_LINE=ga; newest_map_dir 2>/dev/null )" = "$lt/maps_20991231_ga/final" ] || { echo "FAIL 23 Dec SESSION_LINE ga folder"; f23=1; }
    [ "$( EVID="$lt"; SESSION_LINE=centre; newest_map_dir 2>/dev/null )" = "$lt/maps_20991231/final" ] || { echo "FAIL 23 Dec SESSION_LINE centre folder"; f23=1; }
    cp "$lt"/maps_20991231/final/path/path_20991231.csv "$lt"/maps_20991231_ga/final/path/path_20991231.csv
    touch -d '2099-01-01' "$lt"/maps_20991231_ga/final/path/path_20991231_ga.csv
    [ "$( SESSION_LINE=ga; pick_line "$lt/maps_20991231_ga/final" )" = "$lt/maps_20991231_ga/final/path/path_20991231_ga.csv" ] || { echo "FAIL 23 Dec pick_line ga (older _ga file still chosen)"; f23=1; }
    [ "$( SESSION_LINE=centre; pick_line "$lt/maps_20991231_ga/final" )" = "$lt/maps_20991231_ga/final/path/path_20991231.csv" ] || { echo "FAIL 23 Dec pick_line centre"; f23=1; }
    [ "$( SESSION_LINE=ga; pick_line "$lt/maps_20991231/final" )" = "$lt/maps_20991231/final/path/path_20991231.csv" ] || { echo "FAIL 23 Dec pick_line ga without a _ga file"; f23=1; }
    p="$lt/maps_20991231/final/path/path_20991231.csv"
    [ -z "$( SESSION_START_S=; SESSION_START_POSE=; start_pose "$p" )" ] || { echo "FAIL 23 Dec start_pose default (tape)"; f23=1; }
    [ "$( SESSION_START_S=1.5; SESSION_START_POSE=; start_pose "$p" )" = "1.0000 0.5000 1.57080" ] || { echo "FAIL 23 Dec start_pose s 1.5: $( SESSION_START_S=1.5; start_pose "$p" )"; f23=1; }
    [ "$( SESSION_START_S=3.5; SESSION_START_POSE=; start_pose "$p" )" = "0.0000 0.5000 -1.57080" ] || { echo "FAIL 23 Dec start_pose s 3.5 (closing segment)"; f23=1; }
    [ "$( SESSION_START_S=; SESSION_START_POSE='2 -1 90'; start_pose "$p" )" = "2.0000 -1.0000 1.57080" ] || { echo "FAIL 23 Dec start_pose pose"; f23=1; }
    for bad in "SESSION_START_S=4.5" "SESSION_START_S=x" "SESSION_START_POSE='1 2'" "SESSION_START_S=1 SESSION_START_POSE='1 2 3'"; do
        ( SESSION_START_S=; SESSION_START_POSE=; eval "$bad"; start_pose "$p" ) >/dev/null 2>&1 && { echo "FAIL 23 Dec start_pose accepted $bad"; f23=1; }
    done
    [[ "$(amcl_cmd /m.yaml 1.0 0.5 1.5708)" == *"map_yaml:=/m.yaml init_x:=1.0 init_y:=0.5 init_yaw:=1.5708 init_xy_std:=0.15 init_yaw_std_deg:=8.0 record:="* ]] || { echo "FAIL 23 Dec amcl_cmd pose"; f23=1; }
    [[ "$(amcl_cmd /m.yaml)" == *"init_x:=0.0 init_y:=0.0 init_yaw:=0.0 init_xy_std:=0.10 init_yaw_std_deg:=5.0 record:="* ]] || { echo "FAIL 23 Dec amcl_cmd tape unchanged"; f23=1; }
    printf 'PHASE=race\nDRIVER=pure_pursuit\nSPEED=3.0\nPS4_LINK=python\nR1=toggle\nAUTO_RESUME=1\n' > "$lt/state.env"
    [[ "$( STATE="$lt/state.env"; run_cmd "n" )" == *'--note "n" --r1-mode toggle --auto-resume 1' ]] || { echo "FAIL 23 Dec run_cmd R1 / auto-resume: $( STATE="$lt/state.env"; run_cmd n )"; f23=1; }
    printf 'PHASE=race\nDRIVER=pure_pursuit\nSPEED=1.0\n' > "$lt/state.env"
    [[ "$( STATE="$lt/state.env"; run_cmd "n" )" == *'--r1-mode toggle --auto-resume 0' ]] || { echo "FAIL 23 Dec run_cmd defaults (old state file)"; f23=1; }
    out=$( SESSION_START_S=1.5; DRY=1; EVID="$lt"; SESSION_HOSTNAME=x; phase_race 1.0 "$lt/maps_20991231_ga/final" 2>&1 ); [[ "$out" == *"[line] SESSION_LINE=ga -> path_20991231_ga.csv"* && "$out" == *"init_x:=1.0000 init_y:=0.5000 init_yaw:=1.57080 init_xy_std:=0.15"* && "$out" == *"ON THE LINE AT THE START POINT"* ]] || { echo "FAIL 23 Dec race dry run line / start: $out"; f23=1; }
    printf 'PHASE=race\nDRIVER=pure_pursuit\nSPEED=1.0\nSTART=auto\nPATH_CSV=/p/path_x_ga.csv\n' > "$lt/state.env"
    [[ "$( STATE="$lt/state.env"; run_cmd "n" )" == *'--auto-resume 0 --start-locate /p/path_x_ga.csv' ]] || { echo "FAIL 23 Dec run_cmd automatic start: $( STATE="$lt/state.env"; run_cmd n )"; f23=1; }
    out=$( SESSION_START=auto; DRY=1; EVID="$lt"; SESSION_HOSTNAME=x; phase_race 1.0 "$lt/maps_20991231_ga/final" 2>&1 ); [[ "$out" == *"[start] AUTO: put the car ON THE LINE IN A BEND"* && "$out" == *"init_x:=0.0 init_y:=0.0"* ]] || { echo "FAIL 23 Dec race dry run SESSION_START=auto: $out"; f23=1; }
    ( SESSION_START=auto; SESSION_START_S=1.0; check_switches ) >/dev/null 2>&1 && { echo "FAIL 23 Dec SESSION_START=auto + SESSION_START_S accepted"; f23=1; }
    ( SESSION_START=yes; check_switches ) >/dev/null 2>&1 && { echo "FAIL 23 Dec SESSION_START=yes accepted"; f23=1; }
    [ $f23 = 0 ] && echo "PASS: session.sh 23 Dec: SESSION_LINE ga (default) takes the one maps_<date>*_ga folder of the newest date and the path_*_ga.csv of a folder (else its centre line), centre the other; SESSION_START_S (metres along the closed line, interpolated, heading of the segment) / SESSION_START_POSE (x y yaw_deg) -> AMCL seed with std 0.15 m / 8 deg (tape: unchanged), bad / out-of-range / both refused; SESSION_START=auto (AMCL seeded at the tape, run passes --start-locate <the race line>; with START_S / POSE or another value refused); the race phase saves SESSION_R1 (toggle default) / SESSION_AUTO_RESUME (0 default) and run passes --r1-mode / --auto-resume (old state files: toggle / 0); bad values refused; guard plan default in race with Pure Pursuit only (behavior / map: arc; fixed: none)."
    [ $f23 = 0 ] || fail=1
    # 25 Dec: battery reminder, finish_run (a fake runner that needs 2 s to close is waited for)
    local f25=0 fk="$t/f25"; mkdir -p "$fk"
    echo "4440.5 1.0" > "$fk/up"; [[ "$(SESSION_BATTERY_MIN=75 SESSION_UPTIME_FILE="$fk/up" battery_note)" == "[battery] Jetson up 74 min"* ]] || { echo "FAIL 25 Dec battery 74 min"; f25=1; }
    echo "4500.0 1.0" > "$fk/up"; [[ "$(SESSION_BATTERY_MIN=75 SESSION_UPTIME_FILE="$fk/up" battery_note)" == *"SWAP IT BEFORE THIS RUN"* ]] || { echo "FAIL 25 Dec battery 75 min"; f25=1; }
    [ -z "$(SESSION_BATTERY_MIN=0 SESSION_UPTIME_FILE="$fk/up" battery_note)" ] || { echo "FAIL 25 Dec battery off"; f25=1; }
    printf 'import signal, sys, time\ndef h(*a):\n    time.sleep(2)\n    open(sys.argv[1], "a").write("closed\\n")\n    sys.exit(0)\nsignal.signal(signal.SIGTERM, h)\nopen(sys.argv[1] + ".up", "w").close()\ntime.sleep(60)\n' > "$fk/fake.py"
    local fp fo
    python3 "$fk/fake.py" "$fk/log" & fp=$!
    for _ in $(seq 1 50); do [ -e "$fk/log.up" ] && break; sleep 0.1; done
    fo=$( pids_for() { case "$1" in auto*) kill -0 "$fp" 2>/dev/null && echo "$fp" ;; esac; }; SESSION_FINISH_S=10 finish_run ); wait "$fp" 2>/dev/null
    [[ "$fo" == *"run closed after"* ]] && [ "$(cat "$fk/log" 2>/dev/null)" = closed ] || { echo "FAIL 25 Dec finish_run: $fo"; f25=1; }
    python3 -c 'import signal, time, sys; signal.signal(signal.SIGTERM, signal.SIG_IGN); open(sys.argv[1], "w").close(); time.sleep(60)' "$fk/hung.up" & fp=$!
    for _ in $(seq 1 50); do [ -e "$fk/hung.up" ] && break; sleep 0.1; done
    fo=$( pids_for() { case "$1" in auto*) echo "$fp" ;; esac; }; SESSION_FINISH_S=2 finish_run ); wait "$fp" 2>/dev/null
    [[ "$fo" == *"did not close in 2 s: killed"* ]] && ! kill -0 "$fp" 2>/dev/null || { echo "FAIL 25 Dec finish_run on a hung run: $fo"; f25=1; }
    [ -z "$( pids_for() { :; }; finish_run )" ] || { echo "FAIL 25 Dec finish_run with no run"; f25=1; }
    [ $f25 = 0 ] && echo "PASS: session.sh 25 Dec: Jetson battery reminder from the uptime (75 min default, 0 = off); stop / clean ask an open run to close as q does and wait for it before Ctrl-C / pkill (nothing printed when no run is open)."
    [ $f25 = 0 ] || fail=1
    rm -rf "$t"
    [ $fail = 0 ] && echo "PASS: session.sh: AUTO launch lines = the 6 Dec ones (1.0 / 0.5 exact, 0.7), 1.2 AUTO refused; 12 Dec: race 1.5 line exact (vesc_t3_erpm13880, guard true, slam false), map / ftg-shadow 1.5 and race 2.0 / 1.6 refused; brake lines (+ odom_source:=ekf) and files (1.0 / 12 A exact, 1.5, 2.0, 2.5; 17 Dec 3.0 / 15 A exact), 20 A / 3.0 m/s at 5 A / 3.5 refused; every config file present; PP without the age override; joy deadzone 0.0. 11 Dec: race = the 6 Dec line + slam:=false and map_republisher; PP --profile (speed_profile, v_max = speed; profile minimum reported: R 0.5 -> 0.87, R 1.0 flat); ftg shadow line exact (0.2 cap at 0.3, = speed from 0.5), node info check flags /exploration/drive, foreign subscriptions and clients; PKILL_LIST + map_republisher / behavior_driver; 25 W + jetson_clocks check (25 W pinned passes; 15 W, an unpinned core / GPU, no nvpmodel refused with sudo nvpmodel -m <25W ID> + sudo jetson_clocks); judge waits for metadata.yaml + recorder exit before any replay (another dir's recorder does not block). 13 Dec: power gate (25 W + all 6 cores pinned; 5 of 6 refused) on map / race / brake / ftg-shadow, refused with exit 2 and the exact fix before anything starts; ftg shadow under nice -n 10 with compute_on_scan false. 13 Dec: race 2.0 only with --profile (line exact: vesc_t3_erpm18510, 15 A converter file, guard_decel_mps2:=2.2), 2.0 refused without --profile, in map / ftg-shadow and above 2.0; every other AUTO line unchanged (5 A). 17 Dec: race 2.5 / 3.0 --profile = the 2.0 line with the speed's VESC file (vesc_t3_erpm23140 / 27750), 15 A, guard_decel 2.2; refused without --profile, in map / ftg-shadow and above 3.0. No ROS."
    return $fail
}

# ------------------------------------------------------------------ main
cmd="${1:-}"; shift || true
mkdir -p "$STATE_DIR" 2>/dev/null
case "$cmd" in
    --self-test) self_test; exit $? ;;
    print) DRY=1; cmd="${1:-}"; shift || true ;;
esac
[ "$DRY" = 1 ] && echo "(print only: nothing is started)"
host_guard "$cmd"
case "$cmd" in map|race|brake|ftg-shadow|run) [ "$DRY" = 1 ] || battery_note ;; esac   # 25 Dec
case "$cmd" in
    clean) env_up; do_clean ;;
    map) [ "$DRY" = 1 ] || env_up; phase_map "$@" ;;
    race) [ "$DRY" = 1 ] || env_up; phase_race "$@" ;;
    brake) [ "$DRY" = 1 ] || env_up; phase_brake "$@" ;;
    ftg-shadow) [ "$DRY" = 1 ] || env_up; phase_ftg_shadow "$@" ;;
    run) env_up; [ -f "$STATE" ] || die "no phase running (session.sh map|race|brake first)"
         c=$(run_cmd "${1:-}"); say "$PREFIX && $c"
         topic_tool_warning
         [ "$DRY" = 1 ] || { ( sleep 8; renice_stack low ) > "$STATE_DIR/renice_run.log" 2>&1 & }   # the run's ros2 bag record (log: renice_run.log)
         [ "$DRY" = 1 ] || eval "$c" ;;
    judge) env_up; phase_judge "$@" ;;
    logs) . "$STATE" 2>/dev/null; [ -n "${LOGDIR:-}" ] || die "no phase state"; tail -n 20 -F "$LOGDIR"/${1:-*}.log ;;
    status) env_up; phase_status ;;
    stop) env_up; do_stop ;;
    *) sed -n '2,39p' "$0"; exit 2 ;;
esac
