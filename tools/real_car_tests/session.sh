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
#   session.sh clean                       leftover cleanup (pkill list, sleep 3, ros2 daemon stop) + preflight clean
#   session.sh map <speed>                 mapping lap: launch (odom_source ekf, live SLAM) + joy_node + odom monitor;
#                                          terminal 2: session.sh run -> auto_supervisor --driver reactive (records)
#                                          + the 6 Dec wall driver (started by this command after the preflight)
#   session.sh race <speed> [map_dir]      launch + joy_node + odom monitor + AMCL (tuned_20261205, seed 0,0,0,
#                                          std 0.10 m / 5 deg, recorded) + Pure Pursuit on the newest map/path
#                                          (~/f1tenth_hw_evidence/maps_*/final, or map_dir = a .../final folder)
#   session.sh brake <speed> <current> [ramp]   PS4 brake-test stack (BRAKE_TABLE_TEST_PLAN.md files); terminal 2:
#                                          session.sh run -> run_test.py --test teleop_ps4 (ramp: P4, see below)
#   session.sh judge [current]             post-run checks on the newest run, PASS / FAIL summary
#   session.sh logs [name]                 follow the component logs
#   session.sh status                      what runs (phase, components, PP / AMCL status once)
#   session.sh stop                        Ctrl-C every component, then clean
#   session.sh print <phase> <args>        print the commands only, start nothing (also: SESSION_DRY_RUN=1)
#   session.sh --self-test                 the generated launch lines vs the 6 Dec ones (no ROS)
# Speeds: AUTO 0.3 / 0.5 / 0.7 / 1.0 only (AUTO max 1.0 m/s until the 1.5 gate passes); the per-speed values are the
# 6 Dec ones and nothing else: 1.0 vesc_t3_erpm9250 + guard_speed_dependent true; 0.7 / 6480, 0.5 / 4630,
# 0.3 / 2780 with guard false. Steering 0.349 / 0.315, converter t1b + t1b_converter_teleop_t3_2dec.yaml, brake 5 A,
# low-visibility waiver at the run speed.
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

say() { printf '\033[1m%s\033[0m\n' "$*"; }
die() { printf '\033[31mREFUSED: %s\033[0m\n' "$*" >&2; exit 2; }

# ------------------------------------------------------------------ per-speed values (6 Dec, unchanged)
auto_vesc() {   # speed -> VESC yaml (AUTO)
    case "$1" in
        0.3) echo vesc_t3_erpm2780.yaml ;; 0.5) echo vesc_t3_erpm4630.yaml ;;
        0.7) echo vesc_t3_erpm6480.yaml ;; 1.0) echo vesc_t3_erpm9250.yaml ;;
        *) return 1 ;;
    esac
}
auto_guard() { [ "$1" = 1.0 ] && echo true || echo false; }

auto_launch_cmd() {   # speed -> the 6 Dec AUTO launch line
    local v="$1" vesc guard
    vesc=$(auto_vesc "$v") || die "AUTO speed $v: only 0.3 / 0.5 / 0.7 / 1.0 (AUTO max 1.0 until the 1.5 gate passes)"
    guard=$(auto_guard "$v")
    echo "ros2 launch $REPO/tools/real_car_tests/real_car_test.launch.py enable_real_actuation:=true enable_autonomous_actuation:=true safety_mode:=autonomy max_speed_mps:=$v auto_low_visibility_test:=true auto_low_visibility_max_speed_mps:=$v max_steer_left_rad:=0.349 max_steer_right_rad:=0.315 vesc_yaml:=$CFG/$vesc converter:=t1b stop_method:=brake brake_current_a:=5.0 converter_params_file:=$CFG/t1b_converter_teleop_t3_2dec.yaml odom_source:=ekf guard_speed_dependent:=$guard"
}

brake_files() {   # speed current -> "VESC CONVERTER" (BRAKE_TABLE_TEST_PLAN.md + the 6 Dec 2.0 / 2.5 files)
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
        *) return 1 ;;
    esac
    echo "$vesc $conv"
}

brake_launch_cmd() {   # speed current -> the 6 Dec PS4 brake-test launch line (11 Dec: + odom_source:=ekf, so the
                       # EKF runs and the teleop bag's /ekf/odom gives teleop_onset.py a third stop measure)
    local f
    f=$(brake_files "$1" "$2") || die "brake test: speed 1.0 / 1.5 / 2.0 / 2.5 and current 5 / 8 / 10 / 12 / 15 A only"
    set -- "$1" "$2" $f
    echo "ros2 launch $REPO/tools/real_car_tests/real_car_test.launch.py enable_real_actuation:=true safety_mode:=teleop max_speed_mps:=$1 max_steer_rad:=0.28 vesc_yaml:=$CFG/$3 converter:=t1b stop_method:=brake brake_current_a:=5.0 converter_params_file:=$CFG/$4 odom_source:=ekf"
}

JOY_CMD="ros2 run joy joy_node --ros-args -r joy:=/ps4/joy -p device_id:=0 -p autorepeat_rate:=50.0 -p deadzone:=0.0 -p sticky_buttons:=false"
odom_monitor_cmd() { echo "mkdir -p $EVID/odom_consistency && python3 tools/real_car_tests/odom_consistency_monitor.py --log $EVID/odom_consistency/\$(date +%Y%m%d).jsonl"; }
wall_driver_cmd() {   # speed -> the 6 Dec wall driver (153820 / 154502 driver_params)
    echo "python3 tools/real_car_tests/reactive_driver.py --ros-args -p mode:=wall -p speed_mps:=$1 -p lookahead_m:=0.8 -p lane_width_m:=1.7 -p wall_distance_m:=1.0 -p side_wall_max_angle_deg:=75.0${SESSION_DRIVER_ARGS:+ $SESSION_DRIVER_ARGS}"
}
amcl_cmd() {   # map_yaml -> AMCL shadow (tuned, seed 0,0,0, std 0.10 m / 5 deg, recorded)
    echo "ros2 launch $REPO/tools/real_car_tests/amcl_shadow.launch.py config:=tuned_20261205 map_yaml:=$1 init_x:=0.0 init_y:=0.0 init_yaw:=0.0 init_xy_std:=0.10 init_yaw_std_deg:=5.0 record:=$EVID/real_car_tests/\$(date +%Y%m%d_%H%M%S)_amcl_shadow"
}
pp_cmd() {   # path_csv speed -> Pure Pursuit (no max_amcl_age_s override: 10 Dec start fix)
    echo "python3 tools/real_car_tests/pure_pursuit_driver.py --ros-args -p path_csv:=$1 -p speed_mps:=$2${SESSION_PP_ARGS:+ $SESSION_PP_ARGS}"
}

newest_map_dir() {   # -> newest .../maps_*/final that holds clean/map_clean.yaml and path/path_*.csv
    local d
    for d in $(ls -d "$EVID"/maps_*/final 2>/dev/null | sort -r); do
        [ -f "$d/clean/map_clean.yaml" ] && ls "$d"/path/path_*.csv >/dev/null 2>&1 && { echo "$d"; return 0; }
    done
    return 1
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

PKILL_LIST="joy_node pure_pursuit amcl t1b_stop_converter bmi160 static_transform_publisher vesc_driver vesc_to_odom rf2o slam_toolbox physical_drive_mux richbeam real_car_test.launch ekf_node ekf_shadow_inputs reactive_driver odom_consistency_monitor"

do_clean() {
    say "clean: pkill -f each of: $PKILL_LIST; sleep 3; ros2 daemon stop; preflight.sh clean"
    [ "$DRY" = 1 ] && return 0
    local p
    for p in $PKILL_LIST; do pkill -f "$p" 2>/dev/null && echo "  killed: $p"; done
    sleep 3
    ros2 daemon stop >/dev/null 2>&1
    "$HERE/preflight.sh" clean
}

do_stop() {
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
    do_clean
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
    auto_vesc "$v" >/dev/null || die "AUTO speed $v: only 0.3 / 0.5 / 0.7 / 1.0"
    begin_phase "map_v$v"
    say "MAP phase $v m/s: car ON THE TAPED FOOTPRINT before this (the map origin = the footprint). Car still 3 s after the launch."
    start launch "$(auto_launch_cmd "$v")"
    after_launch || { echo "preflight FAILED: no driver started. Fix, then session.sh stop / session.sh map $v"; return 1; }
    start joy "$JOY_CMD"
    start odom_monitor "$(odom_monitor_cmd)"
    start wall_driver "$(wall_driver_cmd "$v")"
    save_state "PHASE=map" "SPEED=$v" "DRIVER=reactive" "LOGDIR=$LOGDIR"
    say "terminal 2: session.sh run \"<note>\"   (= auto_supervisor.py --driver reactive; it records the bag build_map.sh needs)"
    echo "After the lap: q in terminal 2, then session.sh stop. Laptop: tools/real_car_tests/build_map.sh <run folder name>"
}

phase_race() {
    local v="${1:-}" md="${2:-}" map path
    [ -n "$v" ] || die "usage: session.sh race <speed> [map_dir]"
    auto_vesc "$v" >/dev/null || die "AUTO speed $v: only 0.3 / 0.5 / 0.7 / 1.0"
    if [ -z "$md" ]; then md=$(newest_map_dir) || die "no $EVID/maps_*/final with clean/map_clean.yaml + path/path_*.csv"; fi
    map="$md/clean/map_clean.yaml"
    path=$(ls -t "$md"/path/path_*.csv 2>/dev/null | head -1)
    [ -f "$map" ] && [ -n "$path" ] || die "$md: needs clean/map_clean.yaml and path/path_*.csv"
    begin_phase "race_v$v"
    say "RACE phase $v m/s on $map, path $path. Car ON THE TAPED FOOTPRINT (= map origin) before this; never carry it after."
    start launch "$(auto_launch_cmd "$v")"
    after_launch || { echo "preflight FAILED: no AMCL / PP started. Fix, then session.sh stop / session.sh race $v"; return 1; }
    start joy "$JOY_CMD"
    start odom_monitor "$(odom_monitor_cmd)"
    start amcl "$(amcl_cmd "$map")"
    start pp "$(pp_cmd "$path" "$v")"
    save_state "PHASE=race" "SPEED=$v" "DRIVER=pure_pursuit" "LOGDIR=$LOGDIR" "MAP_DIR=$md" "PATH_CSV=$path"
    if [ "$DRY" != 1 ]; then
        sleep 6
        echo "== PP status before arming (want source amcl+odom, std_xy <= 0.10, reason null):"
        timeout 4 ros2 topic echo --once --full-length /pure_pursuit/status --field data 2>/dev/null | head -c 600; echo
    fi
    say "terminal 2: session.sh run \"<note>\"   (= auto_supervisor.py --driver pure_pursuit)"
}

phase_brake() {
    local v="${1:-}" a="${2:-}" ramp="${3:-}"
    [ -n "$a" ] || die "usage: session.sh brake <speed> <current A> [ramp m/s^2]"
    brake_files "$v" "$a" >/dev/null || die "brake test: speed 1.0 / 1.5 / 2.0 / 2.5, current 5 / 8 / 10 / 12 / 15 A"
    begin_phase "brake_v${v}_${a}A"
    start launch "$(brake_launch_cmd "$v" "$a")"
    after_launch || { echo "preflight FAILED. Fix, then session.sh stop / session.sh brake $v $a"; return 1; }
    if [ "$DRY" != 1 ]; then
        echo "== converter / VESC parameters (brake_table must be [0.0, $a.0] above 5 A; brake_max 15.0 for 12 / 15 A and 2.0 / 2.5 m/s)"
        ros2 param get /t1b_stop_converter brake_table; ros2 param get /vesc_driver brake_max; true
    fi
    start joy "$JOY_CMD"
    start odom_monitor "$(odom_monitor_cmd)"
    save_state "PHASE=brake" "SPEED=$v" "CURRENT=$a" "RAMP=$ramp" "LOGDIR=$LOGDIR"
    say "terminal 2: session.sh run   (= run_test.py --test teleop_ps4 --speed $v --fast${ramp:+ --ramp-accel $ramp})"
}

run_cmd() {   # the interactive command of the current phase
    local note="${1:-}"
    # shellcheck disable=SC1090
    . "$STATE"
    case "$PHASE" in
        map|race) echo "python3 tools/real_car_tests/auto_supervisor.py --driver $DRIVER --note \"${note:-$(date +%d) $PHASE $DRIVER $SPEED}\"" ;;
        brake) echo "python3 tools/real_car_tests/run_test.py --test teleop_ps4 --speed $SPEED --fast${RAMP:+ --ramp-accel $RAMP}" ;;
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

phase_judge() {
    local cur="${1:-}" run amcl verdicts=() out s
    run=$(ls -d "$EVID"/real_car_tests/*_armed 2>/dev/null | sort | tail -1)
    [ -n "$run" ] || die "no run in $EVID/real_car_tests"
    say "judge: newest run $(basename "$run")"
    case "$run" in
    *_auto_pp_*|*_auto_reactive_*)
        amcl=$(amcl_for_run "$run")
        [ -n "$amcl" ] || echo "no AMCL record started within 30 min before this run: AMCL / PP replay skipped"
        if [ -n "$amcl" ]; then
            say "[amcl] python3 tools/real_car_tests/amcl_compare.py $amcl --same-mark"
            python3 tools/real_car_tests/amcl_compare.py "$amcl" --same-mark | tail -8
            s=$(python3 -c "import json,sys; j=json.load(open(sys.argv[1])); print(j.get('judgement','?'))" "${amcl}_compare/amcl_compare.json" 2>/dev/null)
            verdicts+=("AMCL $(basename "$amcl"): ${s:-no amcl_compare.json}")
        fi
        if [[ "$run" == *_auto_pp_* ]] && [ -n "$amcl" ]; then
            . "$STATE" 2>/dev/null
            local p="${PATH_CSV:-$(ls -t "$(newest_map_dir)"/path/path_*.csv 2>/dev/null | head -1)}"
            out="$EVID/session/pp_replay/$(basename "$run")"
            mkdir -p "$out"
            say "[pp] python3 tools/real_car_tests/pure_pursuit_driver.py --replay $run --amcl $amcl --path $p --out $out"
            python3 tools/real_car_tests/pure_pursuit_driver.py --replay "$run" --amcl "$amcl" --path "$p" --out "$out" > "$out.log" 2>&1
            s=$(python3 -c "
import json,sys
j=json.load(open(sys.argv[1]))
m=j.get('not_published_while_moving',{}); ok=not m and j['xte_max']<=0.15
print('%s: XTE max %.3f m (clean lap <= 0.15), RMS %.3f; not published while moving %s; steering corr %s' % ('PASS' if ok else 'FAIL', j['xte_max'], j['xte_rms'], m or 'none', j['steer_corr']))" "$out/pp_replay.json" 2>&1 | tail -1)
            verdicts+=("PP replay: $s")
        fi
        s=$(python3 -c "
import csv,sys
ev=[r for r in csv.DictReader(open(sys.argv[1]))]
st=[r['detail'] for r in ev if r['event']=='MUX_STOP']; k=[r['event'] for r in ev if r['event'] in ('KILL','CONTROLLER_LOST')]
print('%s: %d mux stops %s, %d KILL / link lost' % ('PASS' if not st and not k else 'CHECK', len(st), sorted(set(st)), len(k)))" "$run/supervisor_events.csv" 2>&1 | tail -1)
        verdicts+=("Supervisor events: $s")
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
    local REPO=/home/ftenth/f1tenth_uj CFG=/home/ftenth/f1tenth_uj/config/real_car fail=0 got want
    # the 6 Dec 1.0 m/s AUTO line (OVERNIGHT_REPORT_2026-12-06.md, Task 5), with the launch file path spelled out
    want="ros2 launch /home/ftenth/f1tenth_uj/tools/real_car_tests/real_car_test.launch.py enable_real_actuation:=true enable_autonomous_actuation:=true safety_mode:=autonomy max_speed_mps:=1.0 auto_low_visibility_test:=true auto_low_visibility_max_speed_mps:=1.0 max_steer_left_rad:=0.349 max_steer_right_rad:=0.315 vesc_yaml:=/home/ftenth/f1tenth_uj/config/real_car/vesc_t3_erpm9250.yaml converter:=t1b stop_method:=brake brake_current_a:=5.0 converter_params_file:=/home/ftenth/f1tenth_uj/config/real_car/t1b_converter_teleop_t3_2dec.yaml odom_source:=ekf guard_speed_dependent:=true"
    got=$(auto_launch_cmd 1.0); [ "$got" = "$want" ] || { echo "FAIL 1.0 launch:"; echo " got  $got"; echo " want $want"; fail=1; }
    # the 6 Dec 0.5 step (SESSION_PLAN_2026-12-06.md step 4)
    want="ros2 launch /home/ftenth/f1tenth_uj/tools/real_car_tests/real_car_test.launch.py enable_real_actuation:=true enable_autonomous_actuation:=true safety_mode:=autonomy max_speed_mps:=0.5 auto_low_visibility_test:=true auto_low_visibility_max_speed_mps:=0.5 max_steer_left_rad:=0.349 max_steer_right_rad:=0.315 vesc_yaml:=/home/ftenth/f1tenth_uj/config/real_car/vesc_t3_erpm4630.yaml converter:=t1b stop_method:=brake brake_current_a:=5.0 converter_params_file:=/home/ftenth/f1tenth_uj/config/real_car/t1b_converter_teleop_t3_2dec.yaml odom_source:=ekf guard_speed_dependent:=false"
    got=$(auto_launch_cmd 0.5); [ "$got" = "$want" ] || { echo "FAIL 0.5 launch"; fail=1; }
    got=$(auto_launch_cmd 0.7); [[ "$got" == *vesc_t3_erpm6480.yaml*guard_speed_dependent:=false ]] || { echo "FAIL 0.7"; fail=1; }
    ( auto_launch_cmd 1.5 ) >/dev/null 2>&1 && { echo "FAIL 1.5 AUTO accepted"; fail=1; }
    ( auto_launch_cmd 1.2 ) >/dev/null 2>&1 && { echo "FAIL 1.2 AUTO accepted"; fail=1; }
    # the 6 Dec brake example (SESSION_PLAN step 1: 1.0 m/s, 12 A); 11 Dec: + odom_source:=ekf (EKF in brake tests)
    want="ros2 launch /home/ftenth/f1tenth_uj/tools/real_car_tests/real_car_test.launch.py enable_real_actuation:=true safety_mode:=teleop max_speed_mps:=1.0 max_steer_rad:=0.28 vesc_yaml:=/home/ftenth/f1tenth_uj/config/real_car/vesc_teleop_erpm13880_brake15.yaml converter:=t1b stop_method:=brake brake_current_a:=5.0 converter_params_file:=/home/ftenth/f1tenth_uj/config/real_car/t1b_converter_teleop_t3_2dec_brake12A.yaml odom_source:=ekf"
    got=$(brake_launch_cmd 1.0 12); [ "$got" = "$want" ] || { echo "FAIL brake 1.0/12"; echo " got  $got"; fail=1; }
    [ "$(brake_files 1.5 5)" = "vesc_teleop_erpm13880.yaml t1b_converter_teleop_t3_2dec.yaml" ] || { echo "FAIL brake 1.5/5"; fail=1; }
    [ "$(brake_files 2.0 5)" = "vesc_teleop_erpm18510_brake15.yaml t1b_converter_teleop_t3_2dec.yaml" ] || { echo "FAIL brake 2.0/5"; fail=1; }
    [ "$(brake_files 2.5 15)" = "vesc_teleop_erpm23140_brake15.yaml t1b_converter_teleop_t3_2dec_brake15A.yaml" ] || { echo "FAIL brake 2.5/15"; fail=1; }
    brake_files 1.0 20 >/dev/null && { echo "FAIL 20 A accepted"; fail=1; }
    brake_files 3.0 5 >/dev/null && { echo "FAIL 3.0 m/s accepted"; fail=1; }
    # every referenced config file exists in this checkout
    local f d="$(cd "$HERE/../.." && pwd)/config/real_car"
    for f in vesc_t3_erpm2780.yaml vesc_t3_erpm4630.yaml vesc_t3_erpm6480.yaml vesc_t3_erpm9250.yaml vesc_teleop_erpm12620.yaml vesc_teleop_erpm13880.yaml vesc_teleop_erpm13880_brake15.yaml vesc_teleop_erpm18510_brake15.yaml vesc_teleop_erpm23140_brake15.yaml t1b_converter_teleop_t3_2dec.yaml t1b_converter_teleop_t3_2dec_brake8A.yaml t1b_converter_teleop_t3_2dec_brake10A.yaml t1b_converter_teleop_t3_2dec_brake12A.yaml t1b_converter_teleop_t3_2dec_brake15A.yaml amcl_tuned_20261205.yaml; do
        [ -f "$d/$f" ] || { echo "FAIL missing config/real_car/$f"; fail=1; }
    done
    [[ "$(pp_cmd /x.csv 0.7)" != *max_amcl_age_s* ]] || { echo "FAIL PP age override"; fail=1; }
    [[ "$JOY_CMD" == *"deadzone:=0.0"* ]] || { echo "FAIL joy deadzone"; fail=1; }
    [ $fail = 0 ] && echo "PASS: session.sh: AUTO launch lines = the 6 Dec ones (1.0 / 0.5 exact, 0.7), 1.2 / 1.5 AUTO refused; brake lines (+ odom_source:=ekf) and files (1.0 / 12 A exact, 1.5, 2.0, 2.5), 20 A / 3.0 m/s refused; every config file present; PP without the age override; joy deadzone 0.0. No ROS."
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
case "$cmd" in
    clean) env_up; do_clean ;;
    map) [ "$DRY" = 1 ] || env_up; phase_map "$@" ;;
    race) [ "$DRY" = 1 ] || env_up; phase_race "$@" ;;
    brake) [ "$DRY" = 1 ] || env_up; phase_brake "$@" ;;
    run) env_up; [ -f "$STATE" ] || die "no phase running (session.sh map|race|brake first)"
         c=$(run_cmd "${1:-}"); say "$PREFIX && $c"; [ "$DRY" = 1 ] || eval "$c" ;;
    judge) env_up; phase_judge "$@" ;;
    logs) . "$STATE" 2>/dev/null; [ -n "${LOGDIR:-}" ] || die "no phase state"; tail -n 20 -F "$LOGDIR"/${1:-*}.log ;;
    status) env_up; phase_status ;;
    stop) env_up; do_stop ;;
    *) sed -n '2,32p' "$0"; exit 2 ;;
esac
