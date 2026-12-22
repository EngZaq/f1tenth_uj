#!/usr/bin/env bash
# cpp_stand_check.sh (14 Dec, E): one stand check on the Jetson for the 14 Dec C++ / session items, car ON THE STAND
# (wheels free, no AUTO, no driving). Each step prints PASS / FAIL and its numbers. This script NEVER sends a drive
# command: it starts no runner / supervisor (no `session.sh run`), its measurements come from stand_monitor.py, which
# only subscribes (never /drive or /commands/*) and publishes nothing. The stack is the PS4 brake-test stack
# (`session.sh brake 1.0 5`): without `session.sh run` nothing publishes a drive command. session.sh stop between
# stacks. Steps only for the items finished on 14 Dec:
#   E0  evidence: 12 / 13 Dec launch logs (old EKF input node), timesyncd journal, clock status now (F1)
#   E1  IMU (B): 20 s still with imu_impl python, then 20 s with cpp (separate stacks, never both: shared I2C and
#       soft reset), bag /imu/data_raw each; rate, period p99 / max, means / std per axis, |g|, CPU of each
#   E2  EKF inputs C++ (A): rates, then kill -9 ekf_inputs_node -> respawn, CALIBRATION REUSED, input gap < 1 s
#   E3  guard C++ (D): python and cpp guard on the same live /scan for 30 s (still target ahead): wall / thread CPU
#       median / p99, identical verdicts. (The mux computes its guard only with a driver proposal on
#       /exploration/drive, which this script never sends: the mux's own compute_ms / cpu_ms come from the first
#       race run, /control/status.)
#   E4  joystick (C): SESSION_JOY_COALESCE_MS 20 vs 1: controller check, /ps4/joy rate hands off / sticks moving,
#       button events, monitor (= supervisor Joy path) CPU and joy_node CPU
#   E5  PS4 link C++ (G): /ps4/hidraw_link 100 Hz, ~600 reports/s; controller off -> lost within 0.10 s + one tick
#   E6  priorities (F2): nice of every process in session.sh RENICE_HIGH / RENICE_LOW
#   E7  steering split: printed instructions only (manual, the script sends nothing)
#   E8  summary + the commands for tomorrow
#
#   cpp_stand_check.sh [E0 E1 E2 E3 E4 E5 E6 E7 E8]   default: all; stacks start only for the steps needing them
#   cpp_stand_check.sh --dry-run [steps]        print every command (session.sh lines via SESSION_DRY_RUN=1)
#   cpp_stand_check.sh --self-test              no ROS: dry run of every step + the no-drive rules
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
EVID="${SESSION_EVIDENCE:-$HOME/f1tenth_hw_evidence}"
SESSION="$HERE/session.sh"
MON="python3 $HERE/stand_monitor.py"
DRY=0
STEPS=()
declare -A RESULT

say() { printf '\033[1m%s\033[0m\n' "$*"; }
die() { printf '\033[31mSTOPPED: %s\033[0m\n' "$*" >&2; exit 2; }
res() { [ "$DRY" = 1 ] && set -- "$1" "dry run"; RESULT[$1]="$2"; say "== $1: $2"; }
run() { echo "+ $*"; [ "$DRY" = 1 ] && return 0; "$@"; }

env_up() {
    [ "$DRY" = 1 ] && return 0
    cd "$REPO" || exit 1
    set +u
    source /opt/ros/humble/setup.bash
    source install/setup.bash
    [ -f tools/real_car_tests/local_env.sh ] && source tools/real_car_tests/local_env.sh
    set -u
}

stack_up() {   # extra env assignments -> session.sh brake 1.0 5 with them (+ every 14 Dec switch used here)
    say "-- stack: $* session.sh brake 1.0 5   (PS4 brake-test stack; nothing drives without session.sh run)"
    if [ "$DRY" = 1 ]; then env "$@" SESSION_DRY_RUN=1 bash "$SESSION" brake 1.0 5 | sed 's/^/   /'; return 0; fi
    env "$@" bash "$SESSION" brake 1.0 5 || { echo "stack start FAILED"; return 1; }
    sleep 3
}
stack_down() { say "-- session.sh stop"; [ "$DRY" = 1 ] && return 0; bash "$SESSION" stop >/dev/null 2>&1; true; }
logdir() { sed -n 's/^LOGDIR=//p' "$EVID/session/current.env" 2>/dev/null | tail -1; }

wait_log() {   # pattern timeout_s -> 0 when a component log of the running phase has it
    local pat="$1" t="$2" d i
    [ "$DRY" = 1 ] && { echo "+ wait for '$pat' in the phase logs (<= ${t} s)"; return 0; }
    d=$(logdir)
    for ((i = 0; i < t * 2; i++)); do
        grep -q -- "$pat" "$d"/*.log 2>/dev/null && return 0
        sleep 0.5
    done
    return 1
}

proc_cpu() {   # pattern seconds -> "% of one core" of the first matching process over the window (from /proc)
    local p a b hz
    p=$(pgrep -f -- "$1" | head -1)
    [ -n "$p" ] || { echo "-"; return; }
    hz=$(getconf CLK_TCK)
    a=$(awk '{print $14 + $15}' /proc/"$p"/stat 2>/dev/null) || { echo "-"; return; }
    sleep "$2"
    b=$(awk '{print $14 + $15}' /proc/"$p"/stat 2>/dev/null) || { echo "-"; return; }
    awk -v a="$a" -v b="$b" -v hz="$hz" -v s="$2" 'BEGIN { printf "%.1f", 100 * (b - a) / hz / s }'
}

# ------------------------------------------------------------------ E0
step_E0() {
    say "E0: evidence (12 / 13 Dec launch logs: old EKF input node), timesyncd, clock now"
    run bash -c "grep -n -i -E 'ekf_shadow_inputs|Traceback|process has died|RCLError' $EVID/session/logs/2026121[23]_*/launch.log | head -80"
    run bash -c "journalctl -u systemd-timesyncd --since 2026-12-13 --no-pager | tail -30"
    run timedatectl show -p NTPSynchronized -p NTP -p TimeUSec
    run bash -c "cat $EVID/session/clock.json 2>/dev/null || echo 'no session clock.json yet (written by every session.sh phase)'"
    res E0 "printed (read it: any ekf_shadow_inputs Traceback / died, any timesyncd step, NTPSynchronized)"
}

# ------------------------------------------------------------------ E1
step_E1() {   # impl (python | cpp): the stack with SESSION_IMU_IMPL=impl is up
    local impl="$1" pat
    say "E1: IMU $impl: keep the car STILL (gyro calibration ~7 s, then 20 s of samples)"
    wait_log "BMI160 initialization complete" 40 || { res E1 "FAIL: IMU $impl not initialised in 40 s (see the launch log)"; return 1; }
    [ "$impl" = cpp ] && pat='lib/f1tenth_imu_cpp/bmi160_node_cpp' || pat='lib/f1tenth_imu/bmi160_node'
    if [ "$DRY" != 1 ]; then
        timeout -s INT 23 ros2 bag record -o "$OUT/e1_${impl}_bag" /imu/data_raw > "$OUT/e1_${impl}_bag.log" 2>&1 &
        proc_cpu "$pat" 20 > "$OUT/e1_${impl}_cpu.txt" &
    fi
    run $MON imu --seconds 20 --json "$OUT/e1_$impl.json"
    wait
    [ "$DRY" = 1 ] || echo "E1 $impl bmi160 CPU: $(cat "$OUT/e1_${impl}_cpu.txt") % of one core"
}
step_E1_compare() {
    run $MON imu-compare "$OUT/e1_python.json" "$OUT/e1_cpp.json" \
        && res E1 "PASS (cpp within 3 std of python, rate / period not worse; CPU python $(cat "$OUT/e1_python_cpu.txt" 2>/dev/null) % / cpp $(cat "$OUT/e1_cpp_cpu.txt" 2>/dev/null) %)" \
        || res E1 "FAIL (table above)"
}

# ------------------------------------------------------------------ E2
step_E2() {
    say "E2: EKF inputs C++ (ekf_inputs_node): rates, kill -9 -> respawn 0.5 s, CALIBRATION REUSED"
    say "    keep the car STILL until 'calibration written' (IMU still calibration)"
    wait_log "calibration written to" 60 || { res E2 "FAIL: no 'calibration written to' in 60 s (car still? see $(logdir)/launch.log)"; return; }
    run $MON rates --seconds 10 --min-hz 5 || { res E2 "FAIL: /ekf/odom or an input below 5 Hz (numbers above)"; return; }
    local out="$OUT/e2_ekf.json" k pids
    if [ "$DRY" = 1 ]; then
        echo "+ $MON ekf --seconds 12 --out $out &   (then after 4 s: kill -9 the ekf_inputs_node pids, wall time noted)"
        echo "+ $MON ekf-report $out --kill-wall <wall time of the kill>"
    else
        $MON ekf --seconds 12 --out "$out" &
        local mon=$!
        sleep 4
        pids=$(pgrep -f 'lib/f1tenth_ekf_inputs/ekf_inputs_node')
        [ -n "$pids" ] || { wait $mon; res E2 "FAIL: no ekf_inputs_node process (SESSION_EKF_INPUTS=cpp?)"; return; }
        k=$(date +%s.%N); kill -9 $pids; echo "kill -9 $pids at $k"
        wait $mon
        $MON ekf-report "$out" --kill-wall "$k" || { res E2 "FAIL: see the E2 report above"; return; }
    fi
    wait_log "CALIBRATION REUSED" 10 || { res E2 "FAIL: no 'CALIBRATION REUSED' after the respawn"; return; }
    [ "$DRY" = 1 ] || grep -h "CALIBRATION REUSED" "$(logdir)"/*.log | tail -1
    res E2 "PASS (rates, respawn, calibration reused; supervisor watchdog verdict printed above)"
}

# ------------------------------------------------------------------ E3
step_E3() {
    say "E3: guard python vs cpp on the same live /scan, 30 s, race 2.0 settings (travel 1.26 m); put a still box ~1 m ahead"
    run $MON guard --seconds 30 --speed 2.0 --decel 2.2 && res E3 "PASS (identical, faster; numbers above)" || res E3 "FAIL (above)"
}

# ------------------------------------------------------------------ E4 / E5
step_E4a() {   # stack with coalesce 20 is up
    say "E4: joystick with SESSION_JOY_COALESCE_MS=20"
    run $MON ps4 --link-source cpp --check --seconds 10 --json "$OUT/e4_c20_off.json" || { res E4 "FAIL: controller check / hands-off window (above)"; return 1; }
    [ "$DRY" = 1 ] || { proc_cpu 'lib/joy/joy_node' 10 > "$OUT/e4_c20_joycpu.txt" & }
    run $MON ps4 --link-source cpp --moving --buttons --seconds 10 --max-hz 60 --json "$OUT/e4_c20_moving.json"
    local rc=$?
    wait
    E4_C20_RC=$rc
}
step_E4b() {   # stack with coalesce 1 is up
    say "E4: joystick with SESSION_JOY_COALESCE_MS=1 (today's joy default) for the CPU comparison"
    [ "$DRY" = 1 ] || { proc_cpu 'lib/joy/joy_node' 10 > "$OUT/e4_c1_joycpu.txt" & }
    run $MON ps4 --link-source cpp --moving --seconds 10 --json "$OUT/e4_c1_moving.json"
    wait
    [ "$DRY" = 1 ] && { res E4 "dry run"; return; }
    python3 - "$OUT" "${E4_C20_RC:-1}" <<'PY'
import json, sys
from pathlib import Path
o = Path(sys.argv[1])
def j(n):
    try:
        return json.loads((o / n).read_text())
    except (OSError, ValueError):
        return None
def t(n):
    try:
        return (o / n).read_text().strip()
    except OSError:
        return '-'
print('%-26s %10s %10s %14s %12s' % ('E4', 'joy Hz', 'gap max ms', 'monitor CPU %', 'joy_node %'))
for name, f, c in (('coalesce 20 hands off', 'e4_c20_off.json', None),
                   ('coalesce 20 sticks moving', 'e4_c20_moving.json', 'e4_c20_joycpu.txt'),
                   ('coalesce 1 sticks moving', 'e4_c1_moving.json', 'e4_c1_joycpu.txt')):
    d = j(f)
    if d is None:
        print('%-26s (no data)' % name)
        continue
    print('%-26s %10.1f %10.1f %14.1f %12s' % (name, d['joy']['rate_hz'], d['joy']['max_ms'] or 0, d['cpu_pct'],
                                              t(c) if c else '-'))
PY
    if [ "${E4_C20_RC:-1}" = 0 ]; then res E4 "PASS (coalesce 20: check passed, moving <= 60 Hz, no controller problem; table above)"
    else res E4 "FAIL: coalesce 20 moving window (rate > 60 Hz or a controller problem; joy 3.3.0 does not enforce the interval on axes: see the 14 Dec C1 note)"; fi
}
step_E5() {
    say "E5: PS4 link C++ (ps4_link_node): rate, controller off -> CONTROLLER_LOST, on -> back"
    run $MON lost --link-source cpp && res E5 "PASS" || res E5 "FAIL (above)"
}

# ------------------------------------------------------------------ E6
step_E6() {
    say "E6: nice values (F2 list in session.sh; -5 high, +10 low; ros2 bag record only once session.sh run started it)"
    local hi lo pat p n want ok=1
    hi=$(sed -n 's/^RENICE_HIGH=//p' "$SESSION"); lo=$(sed -n 's/^RENICE_LOW=//p' "$SESSION")
    eval "local -a H=$hi L=$lo"
    [ "$DRY" = 1 ] && { echo "+ per pattern: pgrep -f, ps -L -o nice per thread  (${H[*]} | ${L[*]})"; res E6 "dry run"; return; }
    for want in -5 10; do
        local -a pats
        if [ "$want" = -5 ]; then pats=("${H[@]}"); else pats=("${L[@]}"); fi
        for pat in "${pats[@]}"; do
            local found=0
            for p in $(pgrep -f -- "$pat"); do
                case "$(ps -o comm= -p "$p" 2>/dev/null)" in bash|sh|dash|tmux*|timeout|sudo|pgrep|ps|nice|setsid|'') continue ;; esac
                found=1
                n=$(ps -L -o nice= -p "$p" | sort -u | tr -d ' ' | tr '\n' ' ')
                printf '  %-34s pid %-7s thread nice: %-12s want %s %s\n' "$pat" "$p" "$n" "$want" \
                    "$([ "$n" = "$want " ] && echo ok || echo DIFFERENT)"
                [ "$n" = "$want " ] || ok=0
            done
            [ "$found" = 1 ] || printf '  %-34s not running in this phase\n' "$pat"
        done
    done
    [ "$ok" = 1 ] && res E6 "PASS (every running listed process at its nice value)" || res E6 "FAIL: a process is not at its nice value (no sudo? session.sh printed the renice command)"
}

# ------------------------------------------------------------------ E7 / E8
step_E7() {
    cat <<'TXT'
E7: steering split (MANUAL; this script sends nothing)
  1. Car on the stand, `session.sh brake 1.0 5` + `session.sh run` (teleop at the low speed limit), wheels free.
     With the PS4 left stick make small steps (~3 deg: a light tap) and full-lock steps left / right, 2 s apart,
     while filming the servo horn and BOTH front wheels with the phone in slow motion (240 fps), side by side.
  2. Then on the floor at walking speed (normal teleop run, bag recorded): the same small and full steps.
     Afterwards: python3 tools/real_car_tests/steer_delay.py --stages <that run>   (14 Dec item I, once committed)
  Read in the video (frame = 4.2 ms at 240 fps): servo horn travel time per step (first to last moving frame),
  horn -> wheel lag (frames between horn start and wheel start, each side), visible play (horn moves, wheel not).
TXT
    res E7 "instructions printed (manual)"
}
step_E8() {
    say "E8: summary"
    local s
    for s in E0 E1 E2 E3 E4 E5 E6 E7; do [ -n "${RESULT[$s]:-}" ] && printf '  %-3s %s\n' "$s" "${RESULT[$s]}"; done
    cat <<TXT
Tomorrow (each switch only after its step above passed; the default of every switch = today's behaviour):
  SESSION_EKF_INPUTS=cpp SESSION_IMU_IMPL=cpp SESSION_GUARD_IMPL=cpp SESSION_PS4_LINK=cpp SESSION_JOY_COALESCE_MS=20 tools/real_car_tests/session.sh race 2.0 ~/f1tenth_hw_evidence/maps_<date>/final --profile
  then terminal 2: tools/real_car_tests/session.sh run "<note>"; session.sh stop + judge after each run.
Pure Pursuit sequence (H5; race 2.0 --profile, F3 defaults gain 0.8 / max 2.2 on; SW = the switches above):
  1) reference:     SW tools/real_car_tests/session.sh race 2.0 <map>/final --profile
  2) gain 0.65:     SW SESSION_PP_ARGS="-p lookahead_gain_s:=0.65" tools/real_car_tests/session.sh race 2.0 <map>/final --profile
  3) only if 2 weaves on the straights: gain 0.8 + curvature lookahead (H4: k 0.5 -> corner Ld ~1.0 m, straights ~1.7 m):
                    SW SESSION_PP_ARGS="-p lookahead_curv_k:=0.5" tools/real_car_tests/session.sh race 2.0 <map>/final --profile
  separate tries of each (one change at a time): SESSION_MUX_FORWARD=1, and -p publish_hz:=40 appended to SESSION_PP_ARGS
Evidence of this check: $OUT
TXT
}

want() { local s; for s in "$@"; do [[ " ${STEPS[*]} " == *" $s "* ]] && return 0; done; return 1; }

main() {
    case "${1:-}" in
        --self-test) self_test; exit $? ;;
        --dry-run) DRY=1; shift ;;
    esac
    STEPS=("$@"); [ ${#STEPS[@]} -gt 0 ] || STEPS=(E0 E1 E2 E3 E4 E5 E6 E7 E8)
    local s; for s in "${STEPS[@]}"; do case "$s" in E0|E1|E2|E3|E4|E5|E6|E7|E8) ;; *) die "unknown step $s (E0 E1 E2 E3 E4 E5 E6 E7 E8)" ;; esac; done
    OUT="$EVID/stand_check/$(date +%Y%m%d_%H%M%S)"
    [ "$DRY" = 1 ] && OUT=/tmp/stand_check_dry || mkdir -p "$OUT"
    if [ "$DRY" != 1 ]; then
        exec > >(tee -a "$OUT/stand_check.log") 2>&1
        say "CAR ON THE STAND: wheels free, nobody at the wheels, no AUTO. This script sends no drive command."
        read -r -p "Type 'stand' to continue: " ok
        [ "$ok" = stand ] || die "not confirmed"
    fi
    env_up
    want E0 && step_E0
    if want E1; then   # E1 python first, alone (today's stack: every switch at its default)
        stack_up SESSION_IMU_IMPL=python || { stack_down; die "stack (IMU python) did not start (above)"; }
        step_E1 python
        stack_down
    fi
    if want E1 E2 E3 E4 E5 E6; then
        stack_up SESSION_EKF_INPUTS=cpp SESSION_IMU_IMPL=cpp SESSION_GUARD_IMPL=cpp SESSION_PS4_LINK=cpp SESSION_JOY_COALESCE_MS=20 || { stack_down; die "stack did not start (above)"; }
        want E1 && { step_E1 cpp; step_E1_compare; }
        want E2 && step_E2
        want E3 && step_E3
        want E4 && step_E4a
        want E5 && step_E5
        want E6 && step_E6
        stack_down
        if want E4; then
            stack_up SESSION_EKF_INPUTS=cpp SESSION_IMU_IMPL=cpp SESSION_GUARD_IMPL=cpp SESSION_PS4_LINK=cpp SESSION_JOY_COALESCE_MS=1 || { stack_down; die "stack (coalesce 1) did not start"; }
            step_E4b
            stack_down
        fi
    fi
    want E7 && step_E7
    want E8 && step_E8
    true
}

self_test() {
    local fail=0 out
    bash -n "$0" || { echo "FAIL syntax"; fail=1; }
    out=$(SESSION_EVIDENCE=/tmp/stand_selftest_ev bash "$0" --dry-run 2>&1)
    for w in "E0: evidence" "E1: IMU python" "E1: IMU cpp" "stand_monitor.py imu-compare" "imu_impl:=cpp" "guard_impl:=cpp" \
             "E3: guard python vs cpp" "E2: EKF inputs C++" "E4: joystick with SESSION_JOY_COALESCE_MS=20" \
             "E4: joystick with SESSION_JOY_COALESCE_MS=1" "E5: PS4 link C++" "E6: nice values" "E7: steering split" \
             "E8: summary" "ekf_inputs:=cpp" "-p coalesce_interval_ms:=20" "-p coalesce_interval_ms:=1" \
             "ps4_link_node" "stand_monitor.py ekf-report" "stand_monitor.py lost --link-source cpp"; do
        [[ "$out" == *"$w"* ]] || { echo "FAIL dry run lacks: $w"; fail=1; }
    done
    [ "$(grep -c -- '-- session.sh stop' <<< "$out")" = 3 ] || { echo "FAIL: three stacks -> three session.sh stop"; fail=1; }
    # E1: never both IMU drivers at once: the python stack is stopped before the cpp stack starts
    local first_stop cpp_stack
    first_stop=$(grep -n -- '-- session.sh stop' <<< "$out" | head -1 | cut -d: -f1)
    cpp_stack=$(grep -n -- '-- stack: .*SESSION_IMU_IMPL=cpp' <<< "$out" | head -1 | cut -d: -f1)
    [ -n "$first_stop" ] && [ -n "$cpp_stack" ] && [ "$first_stop" -lt "$cpp_stack" ] || { echo "FAIL: IMU python stack not stopped before the cpp one"; fail=1; }
    # never a drive path: no runner / supervisor / session.sh run executed, no topic pub, no /commands or /drive topic
    local body; body=$(sed '/^self_test()/,$d' "$0" | grep -v '^\s*#')
    grep -nE '"\$SESSION" run|run_test\.py|auto_supervisor\.py|topic pub|/commands/|--topics /drive' <<< "$body" \
        && { echo "FAIL: a drive path in the script"; fail=1; }
    out=$(bash "$0" E9 2>&1); [[ "$out" == *"unknown step E9"* ]] || { echo "FAIL unknown step accepted"; fail=1; }
    [ "$fail" = 0 ] && echo "PASS: cpp_stand_check.sh: dry run has E0 / E1 (python stack stopped before the cpp one) / E2 / E3 / E4 (coalesce 20 and 1) / E5 / E6 / E7 / E8, the brake stack with ekf_inputs / imu_impl / guard_impl cpp + ps4_link_node + coalesce, three stacks each followed by session.sh stop; no runner / supervisor / topic pub / /commands in the script; unknown step refused."
    return $fail
}

main "$@"
