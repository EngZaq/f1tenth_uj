#!/usr/bin/env bash
# build_map.sh (10 Dec 2026, laptop): one command from an autonomous mapping lap to a map + racing path on the Jetson.
# Standing rule: every session builds a fresh map from a lap that starts on the taped footprint; the map origin is
# the footprint, so AMCL's seed (0, 0, 0) is right by construction (map_checks.py checks it).
#
#   build_map.sh <run folder name on the Jetson | local run dir> [--tag TAG] [--ref MAP.yaml] [--no-jetson] [--force]
#                [--slam-yaml PATH] [--ekf-bag DIR] [--gyro-scale K] [--maps-only] [--rate R] [--monitor]
#   18 Dec: --slam-yaml = slam_toolbox params for step 2 (default: the repo f1tenth_bringup config/slam_toolbox.yaml,
#   unchanged behaviour). --ekf-bag = an existing <maps_X>/rebuild/ekf/bag_ekf of the same run: step 2 runs only the
#   SLAM replay on it (no new EKF replay; same EKF input for every slam_toolbox variant, slam_sweep.py).
#   18 Dec (offline tests): --gyro-scale K = ekf_map_rebuild.py --gyro-scale (the replay's /ekf_shadow/in/imu
#   angular_velocity.z x K; default 1.0 = unchanged; refused with --ekf-bag). --maps-only = stop after step 3 (map
#   checks + lap closure gate verdict, exit 0 / 4 as before): no racing line (race_path.py), nothing copied.
#   19 Dec (offline tests): --rate R = bag play rate of step 2 (default 1.0 = unchanged); --monitor (needs --ekf-bag) =
#   hall_loop_map.py --monitor (slam_replay_monitor.py: scans delivered / received, nodes, relay delay, CPU).
#     1. rsync the run from the Jetson (always --exclude the damaged 5 Dec 134341 original)
#     2. map, 22 Dec default (SESSION_MAP_SOURCE unset / odom): odom_loop_map.py, live C1 EKF + one scan-verified loop
#        closure; SESSION_MAP_SOURCE=slam: offline C1 EKF replay + slam_toolbox, loop closing ON (domain 89, real time)
#     3. map checks (map_checks.py): origin = start pose, lap closure, wall thickness / doubled-wall candidates,
#        --ref: rigid ICP against a reference map (walls within ~5 cm for the same room)
#     4. racing line (race_path.py, --start-pose 0 0 0, flag < 0.40 m clearance): minimum wall clearance reported.
#        11 Dec: race_path --method fit (default). A line still over 85 % of the lock = INFEASIBLE: printed in capitals
#        with the worst s and %, the csv renamed INFEASIBLE_path_<tag>.csv (session.sh race only takes path_*.csv),
#        exit 3 before anything is copied.
#     5. copy final/{clean,path} to the Jetson: ~/f1tenth_hw_evidence/maps_<TAG>/final/ (the maps_20261205 layout;
#        session.sh race picks the newest maps_*/final)
#   11 Dec: step 3 first removes specks (occupied blobs <= 8 cells, map_checks.py --despeck 8; count + places printed)
#   from final/clean/map_clean.pgm (the original stays in rebuild/ekf/map_lc_on.pgm), then writes map_clean.sha256
#   (sha256sum format; copied with the map, checked on the Jetson with sha256sum -c after the copy). Every ssh / rsync
#   uses BatchMode (no password prompt: a missing key prints the ssh-keygen / ssh-copy-id commands and stops); every
#   rsync keeps the 134341 exclude and is followed by zstd -t on each copied .zstd (a failure stops with the name).
#   TAG: default = the run's date (YYYYMMDD). A second map on the same day: --tag 20261210_2 (sorts after).
#   Env: JETSON (default ftenth@10.119.56.86; 21 Dec F1, was 10.172.154.86), LOCAL_EVID (default ~/Data/real_car_evidence).
#   21 Dec (F1): when ssh (BatchMode) fails, the ssh-keygen / ssh-copy-id lines are printed and the build continues as
#   --no-jetson: step 1 uses the run already in LOCAL_EVID/real_car_tests/<name> (none there = stop, nothing to build),
#   step 5 prints the copy commands instead of copying.
#   17 Dec (M): after the map checks, the lap closure is printed (SLAM trajectory in the final map: lap start = the start
#   mark, lap end = race_path.find_lap: back within 0.6 m and 45 deg after leaving by 2 m; distance + heading) next to the
#   RF2O / EKF / SLAM closure table of the rebuild; a SLAM lap-end error > 0.30 m (or no lap) refuses the racing line
#   (exit 4, nothing copied) unless SESSION_MAP_FORCE=1 (printed). Map at 0.5 m/s (16 Dec: 1.0 drifted).
#   17 Dec (R7): the racing line is race_path --method centerline (the centre of the free space; fit from the centre
#   line only where it is infeasible); SESSION_LINE_METHOD=fit = the 11-16 Dec line (minimal move of the driven lap).
#   The method used, a centre-line failure (then fit from the lap) and every narrow lane (< 0.45 m) are printed.
#   17 Dec (S): SESSION_MAP_SOURCE=odom builds step 2 with odom_loop_map.py instead of slam_toolbox: the live C1 EKF
#   (/ekf/odom) + one scan-verified loop closure (lap end registered onto the lap start) + 2 scan-to-grid refinement
#   passes; steps 3-5 unchanged (map checks, lap closure gate on its trajectory, racing line, copy). 17 Dec v2/v3: the
#   EKF closed every lap within 0.06-0.43 m of the scan-to-scan truth while slam_toolbox ended 1.0-2.8 m off it.
#   22 Dec: default (unset) = odom (every map since 20 Dec was built with SESSION_MAP_SOURCE=odom typed by hand);
#   SESSION_MAP_SOURCE=slam = the slam_toolbox rebuild (--slam-yaml / --ekf-bag / --gyro-scale / --monitor need it).
#   Prints the time of every step and the total.
#   21 Dec (A): step 4 passes race_path --fit-solver ${SESSION_FIT_SOLVER:-bvls_sparse} (bvls = the 11 Dec dense solve, which
#   ran > 25 min on the 20 Dec map; bvls_sparse = the same algorithm on the sparse normal equations, same line within
#   1 cm on the 12 / 16 / 17k / 20 Dec maps). race_path stops a line step longer than SESSION_LINE_TIMEOUT_S (default
#   180 s, 0 = no limit) and falls back to --method fit from the driven lap: shown here in capitals (LINE TIMEOUT).
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
JETSON="${JETSON:-ftenth@10.119.56.86}"
LOCAL_EVID="${LOCAL_EVID:-$HOME/Data/real_car_evidence}"
EXCLUDE='20261205_134341_auto_reactive_v0.70_brake5A_erpmmax6480_armed/'
CLEAR_FLAG_M=0.40
line_method() {   # 17 Dec (R7): SESSION_LINE_METHOD -> race_path --method (default centerline; fit = the 11 Dec line)
    case "${SESSION_LINE_METHOD:-centerline}" in
        centerline|fit) echo "${SESSION_LINE_METHOD:-centerline}" ;;
        *) echo "SESSION_LINE_METHOD must be centerline or fit, got '${SESSION_LINE_METHOD}'" >&2; return 1 ;;
    esac
}
SPECK_CELLS=8
map_source() {   # 17 Dec (S): SESSION_MAP_SOURCE -> step 2 (22 Dec default odom = odom_loop_map.py; slam = slam_toolbox rebuild)
    case "${SESSION_MAP_SOURCE:-odom}" in
        slam|odom) echo "${SESSION_MAP_SOURCE:-odom}" ;;
        *) echo "SESSION_MAP_SOURCE must be slam or odom, got '${SESSION_MAP_SOURCE}'" >&2; return 1 ;;
    esac
}
fit_solver() {   # 21 Dec (A): SESSION_FIT_SOLVER -> race_path --fit-solver (default bvls_sparse)
    case "${SESSION_FIT_SOLVER:-bvls_sparse}" in
        bvls|bvls_sparse|trf|trf_lsmr) echo "${SESSION_FIT_SOLVER:-bvls_sparse}" ;;
        *) echo "SESSION_FIT_SOLVER must be bvls_sparse, bvls, trf or trf_lsmr, got '${SESSION_FIT_SOLVER}'" >&2; return 1 ;;
    esac
}
START_MARK_MAX_M=0.30      # 22 Dec (D): start mark (map origin = the tape) vs the race line: warn above these
START_MARK_MAX_DEG=25
start_mark_report() {   # 22 Dec (D): path csv -> distance / heading of the map origin (0, 0, 0 deg = the taped start)
                        # to the nearest race line point (segment projection; last -> first only when they are < 1 m apart); red warning above the limits.
                        # Report only: exit 0 either way (the line is still built and copied).
    python3 - "$1" "$START_MARK_MAX_M" "$START_MARK_MAX_DEG" <<'PY'
import csv, math, sys
import numpy as np
r = list(csv.DictReader(open(sys.argv[1])))
lim_m, lim_deg = float(sys.argv[2]), float(sys.argv[3])
x = np.array([float(q['x']) for q in r]); y = np.array([float(q['y']) for q in r])
s = np.array([float(q['s']) for q in r]) if r and 's' in r[0] else np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(x), np.diff(y)))])
x2, y2 = np.append(x[1:], x[0]), np.append(y[1:], y[0])        # closed loop: last -> first too
dx, dy = x2 - x, y2 - y
L2 = np.maximum(dx * dx + dy * dy, 1e-12)
t = np.clip(-(x * dx + y * dy) / L2, 0.0, 1.0)
px, py = x + t * dx, y + t * dy
d = np.hypot(px, py)
if math.hypot(x[-1] - x[0], y[-1] - y[0]) > 1.0:                # not a loop: no last -> first segment
    d[-1] = np.inf
k = int(np.argmin(d))
head = math.degrees(math.atan2(dy[k], dx[k]))
herr = (head + 180.0) % 360.0 - 180.0
sk = s[k] + t[k] * math.sqrt(L2[k])
print('start mark (map origin 0, 0, 0 deg = the tape) vs the race line: nearest line point s %.2f m (%.2f, %.2f), '
      'distance %.2f m, line heading %+.1f deg -> %.0f deg off (limits %.2f m / %.0f deg)'
      % (sk, px[k], py[k], d[k], head, abs(herr), lim_m, lim_deg))
if d[k] > lim_m or abs(herr) > lim_deg:
    print('\033[31;1mSTART MARK %.2f m / %.0f deg OFF THE LINE: races need -p max_xte_m / -p max_heading_err_deg, or put the '
          'tape on a straight 1-2 m after a corner and map again\033[0m' % (d[k], abs(herr)))
PY
}
line_timeout_report() {   # 21 Dec (A3): path json -> prints the LINE TIMEOUT record in capitals (nothing when none)
    python3 - "$1" <<'PY'
import json, sys
j = json.load(open(sys.argv[1]))
t = j.get('line_timeout')
if t:
    print('\033[31;1mLINE TIMEOUT: STEP %r (METHOD %s) RAN LONGER THAN %.0f S (SESSION_LINE_TIMEOUT_S) AND WAS STOPPED. '
          'THE LINE IS METHOD FIT FROM THE DRIVEN LAP (%s).\033[0m' % (t.get('step'), str(t.get('method')).upper(),
                                                                         float(t.get('timeout_s') or 0), j.get('method')))
PY
}
SSH_OPTS="-o BatchMode=yes -o ConnectTimeout=8"

infeasible_report() {   # path json -> 0 feasible; else print INFEASIBLE (worst side, s, % of the lock) and return 1
    python3 - "$1" <<'PY'
import json, sys
j = json.load(open(sys.argv[1]))
if j.get('feasible'):
    sys.exit(0)
w = j.get('worst')
if not w:                                       # a json from before 11 Dec: the larger share of the lock
    m = float(j.get('steer_margin') or 0.85)
    km, kl = j.get('kappa_max') or {}, j.get('kappa_limit') or {}
    side = max(('left', 'right'), key=lambda k: abs(km.get(k, 0.0)) / (kl.get(k, 1.0) / m))
    w = dict(side=side, s=None, pct_of_lock=100.0 * abs(km.get(side, 0.0)) / (kl.get(side, 1.0) / m))
print('\033[31;1mINFEASIBLE RACING LINE: needs %.0f %% of the %s steering lock at s = %s m (limit %.0f %%). '
      'NOT COPIED TO THE JETSON.\033[0m' % (w['pct_of_lock'], w['side'].upper(),
                                            '?' if w.get('s') is None else '%.2f' % w['s'],
                                            100 * float(j.get('steer_margin') or 0.85)))
sys.exit(1)
PY
}
MAP_CLOSE_MAX_M=0.30   # 17 Dec (M): SLAM lap-end error above this refuses the race line (SESSION_MAP_FORCE=1 overrides)
lap_closure_check() {   # SLAM trajectory csv (t,x,y,yaw in the final map) -> prints the lap closure; 0 ok, 1 refused
    python3 - "$1" "$MAP_CLOSE_MAX_M" "$HERE" <<'PY'
import math, sys
import numpy as np
sys.path.insert(0, sys.argv[3])
import race_path as rp
lim = float(sys.argv[2])
a = np.genfromtxt(sys.argv[1], delimiter=',', names=True)
tr = np.column_stack([a['t'], a['x'], a['y'], a['yaw'], np.zeros((a.size, 4))])
lap = rp.find_lap(tr, tr[0, 0])
if lap is None:
    print('lap closure (SLAM trajectory in the final map, find_lap from the start mark): NO LAP: the car never came back '
          'within %.1f m of the start with the heading within %.0f deg after leaving it by %.1f m' % (
              rp.LAP_CLOSE_M, rp.LAP_HEADING_DEG, rp.LAP_LEAVE_M))
    sys.exit(1)
i0, i1 = lap
d = math.hypot(tr[i1, 1] - tr[i0, 1], tr[i1, 2] - tr[i0, 2])
h = math.degrees(math.atan2(math.sin(tr[i1, 3] - tr[i0, 3]), math.cos(tr[i1, 3] - tr[i0, 3])))
print('lap closure (SLAM trajectory in the final map): start (%.2f, %.2f) at %.1f s -> lap end (%.2f, %.2f) at %.1f s: '
      'distance %.3f m, heading %+.1f deg (limit %.2f m)' % (tr[i0, 1], tr[i0, 2], 0.0, tr[i1, 1], tr[i1, 2],
                                                           tr[i1, 0] - tr[0, 0], d, h, lim))
sys.exit(0 if d <= lim else 1)
PY
}
ssh_help() {
    echo "SSH to $JETSON failed with BatchMode (no key, or the Jetson is unreachable). Set up the key once, on the laptop:"
    echo "  ssh-keygen -t ed25519"
    echo "  ssh-copy-id $JETSON"
}
ssh_check() {   # -> 0 when key login works; else the key commands and 1 (never waits at a password prompt)
    ssh $SSH_OPTS "$JETSON" true 2>/dev/null && return 0
    ssh_help
    return 1
}
jetson_or_local() {   # 21 Dec (F1): -> 0 when the Jetson answers (BatchMode); else the key lines + "--no-jetson" and 1
    ssh_check && return 0
    echo "CONTINUING AS --no-jetson (JETSON=$JETSON unreachable or no key)"
    return 1
}
rsync_j() {   # every rsync: BatchMode ssh + the 134341 exclude
    rsync -e "ssh $SSH_OPTS" --exclude "$EXCLUDE" "$@"
}
verify_zstd() {   # dir... -> zstd -t on every *.zstd under them; the first failure stops with its name
    local f n=0
    while IFS= read -r -d '' f; do
        zstd -t -q "$f" 2>/dev/null || { echo "ZSTD CHECK FAILED: $f"; return 1; }
        n=$((n + 1))
    done < <(find "$@" -name '*.zstd' -print0 2>/dev/null)
    echo "   zstd -t: $n .zstd file(s) OK"
}
verify_zstd_remote() {   # local_dir remote_dir -> zstd -t on the Jetson for every .zstd copied from local_dir
    local f n=0 rel
    while IFS= read -r -d '' f; do
        rel="${f#$1/}"
        ssh $SSH_OPTS "$JETSON" zstd -t -q "$2/$rel" || { echo "ZSTD CHECK FAILED on the Jetson: $2/$rel"; return 1; }
        n=$((n + 1))
    done < <(find "$1" -name '*.zstd' -print0 2>/dev/null)
    echo "   zstd -t on the Jetson: $n .zstd file(s) OK"
}

self_test() {   # no ROS, no Jetson: the INFEASIBLE refusal on a feasible / infeasible / old-format json
    local td fail=0 out
    td=$(mktemp -d)
    echo '{"feasible": true, "steer_margin": 0.85}' > "$td/ok.json"
    echo '{"feasible": false, "steer_margin": 0.85, "worst": {"side": "right", "s": 16.31, "pct_of_lock": 105.7}}' > "$td/bad.json"
    echo '{"feasible": false, "steer_margin": 0.85, "kappa_max": {"left": 0.19, "right": 1.324}, "kappa_limit": {"left": 1.1897, "right": 1.0653}}' > "$td/old.json"
    infeasible_report "$td/ok.json" >/dev/null || { echo "FAIL feasible json refused"; fail=1; }
    out=$(infeasible_report "$td/bad.json") && { echo "FAIL infeasible json accepted"; fail=1; }
    [[ "$out" == *"INFEASIBLE RACING LINE: needs 106 % of the RIGHT steering lock at s = 16.31 m (limit 85 %)"* ]] || { echo "FAIL text: $out"; fail=1; }
    out=$(infeasible_report "$td/old.json") && { echo "FAIL old infeasible json accepted"; fail=1; }
    [[ "$out" == *"106 % of the RIGHT"* ]] || { echo "FAIL old text: $out"; fail=1; }
    # zstd -t: a good file passes, a truncated one stops with its name
    mkdir -p "$td/run/bag"
    head -c 200000 /dev/urandom > "$td/raw"
    zstd -q "$td/raw" -o "$td/run/bag/bag_0.db3.zstd"
    verify_zstd "$td/run" >/dev/null || { echo "FAIL good zstd refused"; fail=1; }
    head -c 1000 "$td/run/bag/bag_0.db3.zstd" > "$td/run/bag/bag_1.db3.zstd"
    out=$(verify_zstd "$td/run") && { echo "FAIL truncated zstd accepted"; fail=1; }
    [[ "$out" == *"ZSTD CHECK FAILED: $td/run/bag/bag_1.db3.zstd"* ]] || { echo "FAIL zstd text: $out"; fail=1; }
    # rsync_j keeps the 134341 exclude (local copy, no ssh involved)
    mkdir -p "$td/src/20261205_134341_auto_reactive_v0.70_brake5A_erpmmax6480_armed" "$td/src/keep"
    touch "$td/src/20261205_134341_auto_reactive_v0.70_brake5A_erpmmax6480_armed/x" "$td/src/keep/y"
    rsync_j -a "$td/src/" "$td/dst/" >/dev/null 2>&1
    { [ -f "$td/dst/keep/y" ] && [ ! -e "$td/dst/20261205_134341_auto_reactive_v0.70_brake5A_erpmmax6480_armed" ]; } \
        || { echo "FAIL rsync exclude"; fail=1; }
    # BatchMode: an unreachable host prints the key commands, never a password prompt
    out=$(JETSON=nobody@127.0.0.2 SSH_OPTS="$SSH_OPTS -o ConnectTimeout=2" bash -c "$(declare -f ssh_check ssh_help); ssh_check" < /dev/null)
    [[ "$out" == *"ssh-keygen -t ed25519"* && "$out" == *"ssh-copy-id nobody@127.0.0.2"* ]] || { echo "FAIL ssh help: $out"; fail=1; }
    [[ "$SSH_OPTS" == *"BatchMode=yes"* ]] || { echo "FAIL BatchMode"; fail=1; }
    # 21 Dec (F1): Jetson default, unreachable -> key lines + "--no-jetson", rc 1 (the caller continues locally)
    [ "$(unset JETSON; bash "$HERE/build_map.sh" --print-jetson)" = "ftenth@10.119.56.86" ] || { echo "FAIL JETSON default"; fail=1; }
    [ "$(JETSON=me@host bash "$HERE/build_map.sh" --print-jetson)" = "me@host" ] || { echo "FAIL JETSON env"; fail=1; }
    out=$(JETSON=nobody@127.0.0.2 SSH_OPTS="$SSH_OPTS -o ConnectTimeout=2" bash -c "$(declare -f ssh_check ssh_help jetson_or_local); jetson_or_local" < /dev/null); rc=$?
    [ $rc = 1 ] && [[ "$out" == *"ssh-copy-id nobody@127.0.0.2"* && "$out" == *"CONTINUING AS --no-jetson"* ]] || { echo "FAIL jetson_or_local: $rc $out"; fail=1; }
    # 17 Dec (M): lap closure on a SLAM trajectory: a stadium lap back at the start 0.10 m off passes, 0.45 m off and
    # one that never comes back are refused
    for case in "0.10 0" "0.45 1" "none 1"; do
        set -- $case
        python3 - "$td/traj.csv" "$1" <<'PY'
import math, sys
off = sys.argv[2]
with open(sys.argv[1], 'w') as f:
    f.write('t,x,y,yaw\n')
    pts = [(0.0, 0.0, 0.0)] * 40
    L = 2 * math.pi * 1.5
    for k in range(int(L / 0.05) + 40):
        s = k * 0.05
        a = s / 1.5
        r = 1.5 + (0.0 if off == 'none' else float(off) * min(1.0, s / L)) if s <= L else 1.5 + (0 if off == 'none' else float(off))
        if off == 'none' and s > 0.5 * L:
            break
        pts.append((r * math.sin(a), 1.5 - r * math.cos(a), a))
    for i, (x, y, th) in enumerate(pts):
        f.write('%.3f,%.4f,%.4f,%.4f\n' % (i * 0.05, x, y, th))
PY
        out=$(lap_closure_check "$td/traj.csv"); rc=$?
        [ $rc = "$2" ] || { echo "FAIL lap closure $1 rc $rc: $out"; fail=1; }
    done
    # 17 Dec (R7): line method default centerline, fit by switch, anything else refused
    [ "$(SESSION_LINE_METHOD= line_method)" = centerline ] && [ "$(SESSION_LINE_METHOD=fit line_method)" = fit ] \
        && ! SESSION_LINE_METHOD=push line_method 2>/dev/null >/dev/null || { echo "FAIL line_method"; fail=1; }
    [ "$(unset SESSION_LINE_METHOD; line_method)" = centerline ] || { echo "FAIL line_method unset"; fail=1; }
    # 17 Dec (S): map source odom / slam by switch, anything else refused; 22 Dec: default (unset or empty) odom
    [ "$(unset SESSION_MAP_SOURCE; map_source)" = odom ] && [ "$(SESSION_MAP_SOURCE= map_source)" = odom ] \
        && [ "$(SESSION_MAP_SOURCE=slam map_source)" = slam ] && [ "$(SESSION_MAP_SOURCE=odom map_source)" = odom ] \
        && ! SESSION_MAP_SOURCE=cartographer map_source 2>/dev/null >/dev/null || { echo "FAIL map_source"; fail=1; }
    # 22 Dec (D): start mark vs race line: on the line -> no warning; 0.45 m / 40 deg off -> red warning with the numbers;
    # 0.10 m but 30 deg off -> warning (heading alone)
    python3 - "$td" <<'PY'
import math, sys
td = sys.argv[1]
def line(f, pts):
    with open(f, 'w') as o:
        o.write('x,y,yaw,s,curvature\n')
        for i, (x, y) in enumerate(pts):
            o.write('%f,%f,0,%f,0\n' % (x, y, 0.05 * i))
line(td + '/on.csv', [(2 * math.sin(2 * math.pi * i / 80), 2 - 2 * math.cos(2 * math.pi * i / 80)) for i in range(80)])
th = math.radians(40)
line(td + '/off.csv', [(-2 + 0.05 * i * math.cos(th), 0.45 / math.cos(th) - 2 * math.tan(th) + 0.05 * i * math.sin(th)) for i in range(120)])
th = math.radians(30)
line(td + '/head.csv', [(-2 + 0.05 * i * math.cos(th), 0.10 / math.cos(th) - 2 * math.tan(th) + 0.05 * i * math.sin(th)) for i in range(120)])
PY
    out=$(start_mark_report "$td/on.csv"); [[ "$out" == *"distance 0.00 m, line heading +2.2 deg -> 2 deg off"* && "$out" != *"OFF THE LINE"* ]] || { echo "FAIL start mark on the line: $out"; fail=1; }
    out=$(start_mark_report "$td/off.csv"); [[ "$out" == *"distance 0.45 m, line heading +40.0 deg -> 40 deg off"*"START MARK 0.45 m / 40 deg OFF THE LINE: races need -p max_xte_m / -p max_heading_err_deg, or put the tape on a straight 1-2 m after a corner and map again"* ]] || { echo "FAIL start mark 0.45 / 40: $out"; fail=1; }
    out=$(start_mark_report "$td/head.csv"); [[ "$out" == *"distance 0.10 m"*"START MARK 0.10 m / 30 deg OFF THE LINE"* ]] || { echo "FAIL start mark heading only: $out"; fail=1; }
    [ $fail = 0 ] && echo "PASS: build_map.sh 22 Dec (D): start mark vs race line (segment projection, loop closed when the ends are < 1 m apart): on the line (circle, chord 2 deg) no warning; 0.45 m / 40 deg and 0.10 m / 30 deg -> START MARK ... OFF THE LINE in red (limits $START_MARK_MAX_M m / $START_MARK_MAX_DEG deg)."
    [ $fail = 0 ] && echo "PASS: build_map.sh 17 Dec (S) / 22 Dec: map source odom_loop_map.py by default (22 Dec), SESSION_MAP_SOURCE=slam = slam_toolbox, other values refused."
    # 21 Dec (A): fit solver default bvls_sparse, bvls by switch, anything else refused; a line timeout in the json is
    # printed in capitals, none -> nothing printed
    [ "$(unset SESSION_FIT_SOLVER; fit_solver)" = bvls_sparse ] && [ "$(SESSION_FIT_SOLVER=bvls fit_solver)" = bvls ] \
        && ! SESSION_FIT_SOLVER=lstsq fit_solver 2>/dev/null >/dev/null || { echo "FAIL fit_solver"; fail=1; }
    echo '{"method": "fit (fallback: centerline+fit (fit_path from the centre line) timed out after 180 s)", "line_timeout": {"step": "centerline+fit (fit_path from the centre line)", "method": "centerline", "timeout_s": 180.0}}' > "$td/to.json"
    out=$(line_timeout_report "$td/to.json")
    [[ "$out" == *"LINE TIMEOUT: STEP 'centerline+fit (fit_path from the centre line)' (METHOD CENTERLINE) RAN LONGER THAN 180 S"* ]] || { echo "FAIL line timeout text: $out"; fail=1; }
    [ -z "$(line_timeout_report "$td/ok.json")" ] || { echo "FAIL line timeout printed without one"; fail=1; }
    rm -rf "$td"
    [ $fail = 0 ] && echo "PASS: build_map.sh 21 Dec (F1): JETSON default ftenth@10.119.56.86 (env overrides); BatchMode ssh failure prints ssh-keygen / ssh-copy-id and CONTINUING AS --no-jetson (local run copy, copy commands printed)."
    [ $fail = 0 ] && echo "PASS: build_map.sh 21 Dec (A): race_path --fit-solver bvls_sparse by default (SESSION_FIT_SOLVER=bvls = the 11 Dec solve, other values refused); a line timeout (SESSION_LINE_TIMEOUT_S) is printed in capitals with the step."
    [ $fail = 0 ] && echo "PASS: build_map.sh 17 Dec (R7): racing line --method centerline by default, SESSION_LINE_METHOD=fit = the 11 Dec line, other values refused."
    [ $fail = 0 ] && echo "PASS: build_map.sh 17 Dec: lap closure from the SLAM trajectory (find_lap from the start mark): 0.10 m off passes, 0.45 m off and no return refused (limit $MAP_CLOSE_MAX_M m, SESSION_MAP_FORCE=1 overrides)."
    [ $fail = 0 ] && echo "PASS: build_map.sh: feasible line passes; infeasible (11 Dec worst point, and a pre-11 Dec json from kappa_max) -> INFEASIBLE in capitals with side, s and % of the lock, non-zero; zstd -t (good passes, truncated stops with the name); rsync keeps the 134341 exclude; BatchMode ssh failure prints ssh-keygen / ssh-copy-id. No ROS, no Jetson."
    return $fail
}

run_arg="" tag="" ref="" to_jetson=1 force=0 slam_yaml="$REPO/src/f1tenth_bringup/config/slam_toolbox.yaml" ekf_bag="" \
    gyro_scale="" maps_only=0 rate=1.0 monitor=0
while [ $# -gt 0 ]; do
    case "$1" in
        --self-test) SELF_TEST=1; shift ;;
        --print-jetson) echo "$JETSON"; exit 0 ;;
        --tag) tag="$2"; shift 2 ;;
        --ref) ref="$2"; shift 2 ;;
        --no-jetson) to_jetson=0; shift ;;
        --force) force=1; shift ;;
        --slam-yaml) slam_yaml="$2"; shift 2 ;;
        --ekf-bag) ekf_bag="$2"; shift 2 ;;
        --gyro-scale) gyro_scale="$2"; shift 2 ;;
        --maps-only) maps_only=1; shift ;;
        --rate) rate="$2"; shift 2 ;;
        --monitor) monitor=1; shift ;;
        -h|--help) sed -n '2,20p' "$0"; exit 0 ;;
        *) run_arg="$1"; shift ;;
    esac
done
if [ "${SELF_TEST:-0}" = 1 ]; then
    export PATH=/usr/bin:$PATH
    self_test; exit $?
fi
[ -n "$run_arg" ] || { sed -n '2,20p' "$0"; exit 2; }
[ -f "$slam_yaml" ] || { echo "--slam-yaml $slam_yaml: no such file"; exit 2; }
slam_yaml="$(cd "$(dirname "$slam_yaml")" && pwd)/$(basename "$slam_yaml")"
if [ -n "$ekf_bag" ]; then
    [ -f "$ekf_bag/metadata.yaml" ] || { echo "--ekf-bag $ekf_bag: no bag (metadata.yaml) there"; exit 2; }
    ekf_bag="$(cd "$ekf_bag" && pwd)"
    [ -z "$gyro_scale" ] || { echo "--gyro-scale with --ekf-bag: the EKF bag is not rebuilt, the scale would be ignored"; exit 2; }
fi
[ $monitor = 0 ] || [ -n "$ekf_bag" ] || { echo "--monitor needs --ekf-bag (SLAM-only replay)"; exit 2; }

# isolated offline ROS (laptop): nothing reaches the car network
set +u
source /opt/ros/humble/setup.bash
source "$REPO/install/setup.bash" 2>/dev/null
set -u
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=89
unset CYCLONEDDS_URI
export PATH=/usr/bin:$PATH          # system python3 (rosbag2_py, yaml), not a pyenv shim

T_ALL=$SECONDS
declare -a TIMES
step() { echo; printf '\033[1m== %s\033[0m\n' "$*"; T_STEP=$SECONDS; }
done_step() { local dt=$((SECONDS - T_STEP)); TIMES+=("$(printf '%-32s %4d s' "$1" "$dt")"); echo "   ($1: ${dt} s)"; }

# 1. the run
step "1. run"
if [ -d "$run_arg" ]; then
    RUN_DIR="$(cd "$run_arg" && pwd)"
    echo "local run: $RUN_DIR"
else
    name="$(basename "$run_arg")"
    RUN_DIR="$LOCAL_EVID/real_car_tests/$name"
    if [ $to_jetson = 1 ] && jetson_or_local; then
        echo "rsync -av -e 'ssh $SSH_OPTS' --exclude '$EXCLUDE' $JETSON:f1tenth_hw_evidence/real_car_tests/$name/ $RUN_DIR/"
        rsync_j -av "$JETSON:f1tenth_hw_evidence/real_car_tests/$name/" "$RUN_DIR/" | tail -3
        [ "${PIPESTATUS[0]}" = 0 ] || { echo "rsync failed"; exit 1; }
    else
        to_jetson=0
        [ -f "$RUN_DIR/bag/metadata.yaml" ] || { echo "no local copy of $name in $LOCAL_EVID/real_car_tests and no Jetson: nothing to build"; exit 1; }
        echo "using the local copy $RUN_DIR (not refreshed from the Jetson)"
    fi
    verify_zstd "$RUN_DIR" || exit 1
fi
[ -f "$RUN_DIR/bag/metadata.yaml" ] || { echo "no bag in $RUN_DIR"; exit 1; }
tag="${tag:-$(basename "$RUN_DIR" | cut -c1-8)}"
OUT="$LOCAL_EVID/maps_$tag"
FINAL="$OUT/final"
if [ -e "$FINAL/clean/map_clean.yaml" ] && [ $force = 0 ]; then
    echo "$FINAL already holds a map: --tag ${tag}_2 for a second one, or --force to rebuild in place"; exit 2
fi
mkdir -p "$OUT" "$FINAL/clean" "$FINAL/path"
echo "output: $OUT  (tag $tag)"
done_step "1 run (rsync)"

# 2. C1 EKF + SLAM, loop closing on (or 17 Dec (S): SESSION_MAP_SOURCE=odom, EKF + one scan-verified loop closure)
src=$(map_source) || exit 2
if [ "$src" = odom ]; then
    step "2. map from the live C1 EKF + scan-verified loop closure (SESSION_MAP_SOURCE=${SESSION_MAP_SOURCE:-<unset> = odom, 22 Dec default})"
    [ -z "$ekf_bag" ] || { echo "SESSION_MAP_SOURCE=odom uses the run's live /ekf/odom: --ekf-bag does not apply (SESSION_MAP_SOURCE=slam for the slam_toolbox rebuild)"; exit 2; }
    [ -z "$gyro_scale" ] || { echo "SESSION_MAP_SOURCE=odom uses the run's live /ekf/odom: --gyro-scale does not apply (SESSION_MAP_SOURCE=slam for the slam_toolbox rebuild)"; exit 2; }
    [ $monitor = 0 ] || { echo "SESSION_MAP_SOURCE=odom: --monitor is the slam_toolbox replay monitor (SESSION_MAP_SOURCE=slam)"; exit 2; }
    echo "python3 $HERE/odom_loop_map.py $RUN_DIR --out $OUT/rebuild/odom"
    python3 "$HERE/odom_loop_map.py" "$RUN_DIR" --out "$OUT/rebuild/odom" > "$OUT/rebuild.log" 2>&1
    rc=$?
    grep -v 'INFO\]\|multicast' "$OUT/rebuild.log" | grep -E 'correction|rms_m|odom_lap_error_m|true_end|mean_thickness|REFUSED' | head -12
    MAP_STEM="$OUT/rebuild/odom/map_odom"
    TRAJ="$OUT/rebuild/odom/map_odom_trajectory.csv"
else
    step "2. offline C1 EKF replay + slam_toolbox (loop closing on; SESSION_MAP_SOURCE=slam)"
    echo "slam_toolbox params: $slam_yaml"
    if [ -n "$ekf_bag" ]; then
        mon_arg=""; [ $monitor = 1 ] && mon_arg="--monitor"
        echo "python3 $HERE/hall_loop_map.py $ekf_bag --out $OUT/rebuild/ekf --variants on --slam-yaml $slam_yaml --rate $rate $mon_arg  (--ekf-bag: no EKF replay)"
        python3 "$HERE/hall_loop_map.py" "$ekf_bag" --out "$OUT/rebuild/ekf" --variants on --slam-yaml "$slam_yaml" \
            --rate "$rate" $mon_arg > "$OUT/rebuild.log" 2>&1
        rc=$?
    else
        echo "python3 $HERE/ekf_map_rebuild.py $RUN_DIR --out $OUT/rebuild --variants on --slam-yaml $slam_yaml${gyro_scale:+ --gyro-scale $gyro_scale}"
        python3 "$HERE/ekf_map_rebuild.py" "$RUN_DIR" --out "$OUT/rebuild" --variants on --slam-yaml "$slam_yaml" \
            ${gyro_scale:+--gyro-scale "$gyro_scale"} --rate "$rate" > "$OUT/rebuild.log" 2>&1
        rc=$?
    fi
    grep -v 'INFO\]\|multicast' "$OUT/rebuild.log" | tail -8
    MAP_STEM="$OUT/rebuild/ekf/map_lc_on"
    TRAJ="$OUT/rebuild/ekf/map_lc_on_trajectory.csv"
fi
[ $rc = 0 ] && [ -f "$MAP_STEM.yaml" ] || { echo "rebuild FAILED (rc $rc): $OUT/rebuild.log"; exit 1; }
cp "$MAP_STEM.pgm" "$FINAL/clean/map_clean.pgm"
sed 's/^image: .*/image: map_clean.pgm/' "$MAP_STEM.yaml" > "$FINAL/clean/map_clean.yaml"
done_step "2 EKF + SLAM"

# 3. map checks
step "3. map checks"
echo "python3 $HERE/map_checks.py $FINAL/clean/map_clean.yaml --despeck $SPECK_CELLS --stamp --traj $TRAJ ${ref:+--ref $ref }--out $OUT/checks"
python3 "$HERE/map_checks.py" "$FINAL/clean/map_clean.yaml" --despeck "$SPECK_CELLS" --stamp \
    --traj "$TRAJ" \
    ${ref:+--ref "$ref"} --out "$OUT/checks" > "$OUT/checks.json" 2>"$OUT/checks.err" || { cat "$OUT/checks.err"; exit 1; }
[ -f "$FINAL/clean/map_clean.sha256" ] || { echo "no map_clean.sha256 written"; exit 1; }
python3 - "$OUT/checks.json" <<'PY'
import json, sys
j = json.load(open(sys.argv[1]))
sp = j.get('specks') or {}
print('specks removed (occupied blobs <= %s cells, not connected to a wall): %d%s' % (
    sp.get('max_cells'), sp.get('removed', 0), ''.join('\n  %d cell(s) at (%.2f, %.2f)' % (q['cells'], q['x'], q['y'])
                                                     for q in sp.get('list') or [])))
print('map stamp: %s  (sha256 %s)' % (j['stamp']['file'], j['stamp']['sha256']))
w = j['walls']
print('walls: mean thickness %.3f m (flag > 0.12), length %.1f m, doubled-wall candidates %.1f %% (INFO)' % (
    w['mean_thickness_m'], w['wall_length_m'], 100 * w['doubled_fraction']))
o = j.get('origin')
if o:
    print('origin: first pose %s (x, y m, yaw deg): %s' % (o['first_pose'], 'OK = start pose' if o['ok'] else 'NOT the start pose'))
c = j.get('closure')
if c:
    print('lap closure: %s' % (('closest return to the start %.2f m, heading %+.1f deg at %.0f s' % (
        c['closest_return_m'], c['heading_diff_deg'], c['t_s'])) if 'closest_return_m' in c else c.get('note')))
r = j.get('reference')
if r:
    t = r['transform']
    print('vs reference: transform (%.3f, %.3f, %+.2f deg); walls median %.3f m, p95 %.3f m, within 5 cm %.0f %%, 10 cm %.0f %% (overlap %.0f %%)' % (
        t['x'], t['y'], t['yaw_deg'], r['median_m'], r['p95_m'], 100 * r['within_5cm'], 100 * r['within_10cm'], 100 * r['overlap_share']))
print('map checks: %s' % j['verdict'])
PY
if [ "$src" = slam ]; then
    echo "RF2O / EKF / SLAM closure at the start mark (rebuild.log, as before):"
    grep -A5 '^| map | lap closure at the start mark' "$OUT/rebuild.log" | sed 's/^/  /'
fi
if ! lap_closure_check "$TRAJ"; then
    if [ "${SESSION_MAP_FORCE:-0}" = 1 ]; then
        printf '\033[33mSESSION_MAP_FORCE=1: the lap closure check FAILED and is overridden by the operator; racing line built anyway.\033[0m\n'
    else
        printf '\033[31;1mMAP REFUSED FOR RACING: SLAM lap-end error above %.2f m (or no lap). Re-map at 0.5 m/s (16 Dec: 1.0 m/s drifted, 0.5 closed in 0.08 m), or SESSION_MAP_FORCE=1 to build the line anyway.\033[0m\n' "$MAP_CLOSE_MAX_M"
        [ "$src" = slam ] && echo "   17 Dec: if the 'C1 EKF odom only' row above is within ~0.5 m of where the car stopped past the mark, the odometry closed the lap and slam_toolbox bent it: rerun with SESSION_MAP_SOURCE=odom (same run, no re-drive)."
        exit 4
    fi
fi
done_step "3 map checks"
if [ $maps_only = 1 ]; then
    echo "--maps-only: no racing line, nothing copied. Map: $FINAL/clean/map_clean.yaml"
    printf '%s\n' "${TIMES[@]}"
    exit 0
fi

# 4. racing line
step "4. racing line"
method=$(line_method) || exit 2
solver=$(fit_solver) || exit 2
echo "line method: $method (SESSION_LINE_METHOD=${SESSION_LINE_METHOD:-<unset> = centerline}; fit = the 11-16 Dec line)"
echo "fit solver: $solver (SESSION_FIT_SOLVER=${SESSION_FIT_SOLVER:-<unset> = bvls_sparse}); line time budget: ${SESSION_LINE_TIMEOUT_S:-180} s (SESSION_LINE_TIMEOUT_S, 0 = none)"
echo "python3 $HERE/race_path.py $FINAL/clean/map_clean.yaml $RUN_DIR --out $FINAL/path --tag $tag --start-pose 0 0 0 --flag-m $CLEAR_FLAG_M --method $method --fit-solver $solver"
python3 "$HERE/race_path.py" "$FINAL/clean/map_clean.yaml" "$RUN_DIR" --out "$FINAL/path" --tag "$tag" \
    --start-pose 0 0 0 --flag-m "$CLEAR_FLAG_M" --method "$method" --fit-solver "$solver" > "$OUT/race_path.log" 2>&1 \
    || { grep -a '^LINE ' "$OUT/race_path.log"; tail -20 "$OUT/race_path.log"; exit 1; }
line_timeout_report "$FINAL/path/path_$tag.json"
start_mark_report "$FINAL/path/path_$tag.csv"
python3 - "$FINAL/path/path_$tag.json" "$CLEAR_FLAG_M" <<'PY'
import json, sys
j = json.load(open(sys.argv[1]))
flag = float(sys.argv[2])
def g(*ks):
    for k in ks:
        if k in j:
            return j[k]
    return None
cl = g('clearance_min_m', 'clear_min_m')
print('path: %s m, %s points; clearance min %s m, mean %s m; %s points < %.2f m; kappa max %s (limit %s); feasible %s' % (
    g('length_m'), g('points'), cl, g('clearance_mean_m'), len(j.get('flagged') or []), flag,
    g('kappa_max'), g('kappa_limit'), g('feasible')))
km, kl = g('kappa_max') or {}, g('kappa_limit') or {}
lock = {k: v / float(g('steer_margin') or 0.85) for k, v in kl.items()}     # kappa at 100 % steering lock
for side in ('left', 'right'):
    if side in km and side in lock and lock[side] > 0:
        pct = 100.0 * abs(km[side]) / lock[side]
        if pct > 85.0:
            print('FLAG: the path needs %.0f %% of the %s steering lock (kappa %.3f vs lock %.3f 1/m; 85 %% margin %.3f)%s' % (
                pct, side, abs(km[side]), lock[side], kl[side],
                ': NOT followable by PP there, widen that corner / re-drive the lap' if pct > 100.0 else ''))
print('line method used: %s%s' % (g('method'), (' (CENTRE LINE FAILED: %s; fit from the driven lap)' % j['centerline_failed'])
                                    if j.get('centerline_failed') else ''))
for q in j.get('narrow_lanes') or []:
    print('NARROW LANE: s %.2f-%.2f m, clearance min %.3f m < %.2f m, lane width min %s m' % (
        q['s_from'], q['s_to'], q['clearance_min_m'], j.get('clearance_target_m', 0.45), q['lane_width_min_m']))
if cl is not None and cl < flag:
    print('FLAG: minimum wall clearance %.3f m < %.2f m (6 Dec: 0.33 m at the west hairpin -> 2 front-scan stops at 1.0 m/s)' % (cl, flag))
PY
cp "$FINAL/path/path_$tag.png" "$OUT/" 2>/dev/null
if ! infeasible_report "$FINAL/path/path_$tag.json"; then
    mv "$FINAL/path/path_$tag.csv" "$FINAL/path/INFEASIBLE_path_$tag.csv"
    echo "   the csv is now $FINAL/path/INFEASIBLE_path_$tag.csv: NOT copied, session.sh race will not take it."
    echo "   Re-drive the lap wider at that corner, or race_path.py --max-move-m / --clear-m by hand (Moatasem's call)."
    exit 3
fi
done_step "4 racing line"

# 5. to the Jetson
step "5. copy to the Jetson"
D="f1tenth_hw_evidence/maps_$tag/final"
CL="$FINAL/clean/map_clean.yaml $FINAL/clean/map_clean.pgm $FINAL/clean/map_clean.sha256"
if [ $to_jetson = 1 ] && ! jetson_or_local; then
    to_jetson=0                 # 21 Dec (F1): print the copy commands (below) instead of stopping
fi
if [ $to_jetson = 1 ]; then
    echo "ssh $SSH_OPTS $JETSON mkdir -p $D/clean $D/path"
    echo "rsync -av -e 'ssh $SSH_OPTS' --exclude '$EXCLUDE' $CL $JETSON:$D/clean/"
    echo "rsync -av -e 'ssh $SSH_OPTS' --exclude '$EXCLUDE' $FINAL/path/ $JETSON:$D/path/"
    ssh $SSH_OPTS "$JETSON" mkdir -p "$D/clean" "$D/path" || { echo "copy FAILED (mkdir)"; exit 1; }
    # shellcheck disable=SC2086
    rsync_j -av $CL "$JETSON:$D/clean/" | tail -2
    [ "${PIPESTATUS[0]}" = 0 ] || { echo "copy FAILED (map)"; exit 1; }
    verify_zstd_remote "$FINAL/clean" "$D/clean" || exit 1
    rsync_j -av "$FINAL/path/" "$JETSON:$D/path/" | tail -2
    [ "${PIPESTATUS[0]}" = 0 ] || { echo "copy FAILED (path)"; exit 1; }
    verify_zstd_remote "$FINAL/path" "$D/path" || exit 1
    ssh $SSH_OPTS "$JETSON" "cd $D/clean && sha256sum -c map_clean.sha256" || { echo "MAP STAMP MISMATCH on the Jetson"; exit 1; }
else
    echo "--no-jetson: not copied. By hand:"
    echo "  ssh $SSH_OPTS $JETSON mkdir -p $D/clean $D/path"
    echo "  rsync -av -e 'ssh $SSH_OPTS' --exclude '$EXCLUDE' $CL $JETSON:$D/clean/"
    echo "  rsync -av -e 'ssh $SSH_OPTS' --exclude '$EXCLUDE' $FINAL/path/ $JETSON:$D/path/"
    echo "  ssh $SSH_OPTS $JETSON 'cd $D/clean && sha256sum -c map_clean.sha256'"
fi
done_step "5 copy"

echo; printf '\033[1m== timing\033[0m\n'
printf '  %s\n' "${TIMES[@]}"
echo "  total                            $((SECONDS - T_ALL)) s"
echo "Jetson: tools/real_car_tests/session.sh race <speed>   (picks maps_$tag/final if it is the newest)"
