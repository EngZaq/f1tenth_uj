# Session plan 22 Dec 2026 (last car session before the 26 Dec freeze)

Machines: **Jetson** = `ftenth@ftenth-desktop` (repo `~/f1tenth_uj`, evidence `~/f1tenth_hw_evidence`); **Laptop** =
Moatasem's (repo `~/Data/f1tenth_uj`, evidence `~/Data/real_car_evidence`). Terminals on the Jetson: **T1** stack
(`session.sh <phase>`), **T2** supervisor (`session.sh run`), **T3 / T4** checks, shadow node, shadow bag.

Rules for the day:
- **Nobody on the track above 1.0 m/s.** Box tests (X1 / X3) only at 0.5 m/s.
- Every T1 line below spells out every `SESSION_*` switch, also where it equals the default. The RUNNING line
  (printed in bold right before the stack starts, with tonight's patch) must show the same values; without the
  patch check the `[guard]` / `[pp]` lines instead. Any difference: `session.sh stop` and read the line again.
- Every run: T1 phase -> T2 `session.sh run "<note>"` -> `q` in T2 and wait for **BAG CHECK PASS** -> T1
  `session.sh stop` -> T2 `session.sh judge`. Never `judge` while the stack runs.
- Map for every run: `M=~/f1tenth_hw_evidence/maps_20261221/final` (track unchanged since 21 Dec). If the track
  was changed: map first (section 5), then use the new folder as `$M`.
- Start mark: the 21 Dec map's start mark is 0.43 m / 41 deg off the race line (build_map.sh D check), so every race
  keeps `-p max_xte_m:=0.6 -p max_heading_err_deg:=45.0`.

## 0. Jetson after boot  [Jetson, T1]

```bash
sudo nvpmodel -m 1 && sudo jetson_clocks && sudo ip link set lo multicast on
cd ~/f1tenth_uj && git status --short          # must print nothing
git fetch origin
git branch --show-current && git log --oneline -1
echo "SESSION_GUARD_LENGTH=$SESSION_GUARD_LENGTH"   # ~/.bashrc export: brake_table expected
env | grep '^SESSION_'                         # every SESSION_* the shell exports; only SESSION_GUARD_LENGTH expected
unset EKF_GYRO_SCALE EKF_BIAS_TRACK            # in every terminal
tools/real_car_tests/session.sh --self-test    # 0 FAIL (an exported SESSION_GUARD_PATH / SESSION_PP_ARGS makes older checks fail: unset them)
python3 src/f1tenth_bringup/scripts/physical_drive_mux.py --self-test
(cd src/f1tenth_bringup/scripts && python3 test_physical_path_guard.py)
python3 -c "import inspect, tf2_ros; print(inspect.signature(tf2_ros.TransformListener.__init__))"
```
- mux self-test: on `zaid/mpc-controller` **without** tonight's patch it fails in `self_test_guard_length` on the
  3.0 m/s row (old expectation vs the 17 Dec 1.00 m row, known since 21 Dec); with the patch it passes.
- tf2_ros: the signature must contain `spin_thread` (Ahmad's 7b98424 runs the behaviour driver's TF listener on its
  own thread). If it does not: tell Ahmad before S1.

## 1. Sunday's runs to the laptop first  [Laptop]

USB-C cable from the Jetson's USB-C port (Jetson = `192.168.55.1`; `lsusb | grep -i nvidia`). The Jetson's Ethernet
port is the LiDAR's. `-F /dev/null`: no ssh config file used (the laptop's config had a broken line until 22 Dec).
```bash
J=ftenth@192.168.55.1; D=~/Data/real_car_evidence
ssh -F /dev/null $J 'ls -d ~/f1tenth_hw_evidence/real_car_tests/20261220_* | wc -l'
rsync -av --partial -e "ssh -F /dev/null" "$J:/home/ftenth/f1tenth_hw_evidence/real_car_tests/20261220_*" $D/real_car_tests/
ls -d $D/real_car_tests/20261220_* | wc -l        # = the Jetson count above
```
Different counts: run the rsync again (`--partial` resumes); still different: list both sides and compare names.

## 2. Ahmad's gates on `ahmad/behavior-dc38059`  [Jetson]

```bash
# T1
cd ~/f1tenth_uj && git status --short && git switch ahmad/behavior-dc38059 && git pull --ff-only
git merge-base --is-ancestor 7b98424 HEAD && echo HAS_7b98424      # must print HAS_7b98424
python3 tools/real_car_tests/behavior_driver.py --self-test
tools/real_car_tests/session.sh --self-test
M=~/f1tenth_hw_evidence/maps_20261221/final; P=$M/path/path_20261221.csv
```
(Local branch name on the Jetson: use the one that tracks `origin/ahmad/behavior-dc38059`; `git branch -vv`.)

### S1 shadow: PP 1.0 drives, the behaviour driver computes beside it

```bash
# T1: Pure Pursuit 1.0 drives
M=~/f1tenth_hw_evidence/maps_20261221/final
SESSION_RACE_DRIVER=pure_pursuit SESSION_BEHAVIOR_ARGS= \
SESSION_GUARD_LENGTH=brake_table SESSION_GUARD_PATH=arc SESSION_MUX_FORWARD=0 \
SESSION_PP_IMPL=python SESSION_PP_HZ= SESSION_PP_ARGS='-p max_xte_m:=0.6 -p max_heading_err_deg:=45.0' \
SESSION_EKF_INPUTS=python SESSION_IMU_IMPL=python SESSION_GUARD_IMPL=python SESSION_PS4_LINK=python \
SESSION_JOY_COALESCE_MS=20 SESSION_RENICE=1 \
tools/real_car_tests/session.sh race 1.0 $M
```
```bash
# T3: the behaviour driver as node behavior_shadow, output and status remapped away (NO nice)
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh
M=~/f1tenth_hw_evidence/maps_20261221/final; P=$M/path/path_20261221.csv
python3 tools/real_car_tests/behavior_driver.py --ros-args -r __node:=behavior_shadow \
  -r /exploration/drive:=/drive_shadow -r /behavior_driver/status:=/behavior_shadow/status \
  -p path_csv:=$P -p map_yaml:=$M/clean/map_clean.yaml -p speed_mps:=1.0 -p v_avoid_mps:=0.3 \
  -p ftg_unknown_speed_mps:=1.0 -p blocked_action:=stop \
  -p steer_fraction:=0.90 -p fallback_action:=stop -p max_xte_m:=0.6 -p max_heading_err_deg:=45.0
```
```bash
# T4: check BEFORE arming, then the shadow bag
ros2 node info /behavior_shadow     # Publishers ONLY: /drive_shadow, /behavior_shadow/status, /parameter_events, /rosout
ros2 topic info /exploration/drive  # Publisher count: 1 (Pure Pursuit)
ros2 bag record -o ~/f1tenth_hw_evidence/real_car_tests/$(date +%Y%m%d_%H%M%S)_behavior_shadow /drive_shadow /behavior_shadow/status
```
Anything else listed under Publishers, or 2 publishers on `/exploration/drive`: Ctrl-C T3, do not arm.
```bash
# T2: car on the tape, arm, hold R1, 3 laps
tools/real_car_tests/session.sh run "S1 shadow PP 1.0"
# q (BAG CHECK PASS) -> T4 Ctrl-C (bag) -> T3 Ctrl-C (shadow node) -> T1 session.sh stop -> T2:
tools/real_car_tests/session.sh judge
python3 ~/s1_check.py $(ls -d ~/f1tenth_hw_evidence/real_car_tests/*_behavior_shadow | tail -1)
```
S1 PASS (`s1_check.py`, appendix A): FOLLOW >= 95 % of the moving AUTO_ACTIVE ticks, pose_age p95 <= 0.10 s,
tick_gap max < 0.20 s, no NO_POSE / DEAD_END. FAIL: stop Ahmad's gates here (D1 / X3 / X1 not driven), send
`s1_check` + judge output to Ahmad. (21 Dec S1, before 7b98424: FOLLOW 44 %, pose_age p95 2.48 s, 631 NO_POSE.)

### Behaviour runs (only after S1 PASS)

Before **every** behaviour arming, manual pose check  [Jetson, T3]:
```bash
timeout 4 ros2 topic echo --once --full-length /behavior_driver/status --field data | head -c 700; echo
#   want: state FOLLOW, pose_ok true, pose_source amcl+odom, n_boxes 0 (D1) / 1 (X3, X1)
timeout 4 ros2 topic echo --once /amcl_shadow/pose --field pose.pose
#   want: position within ~0.1 m of (0, 0) on the tape; else re-seat the car on the tape, do not arm
```

| # | Track | T1 (all on one line, or with `\` as above) | Pass |
|---|---|---|---|
| D1 | no box | `M=~/f1tenth_hw_evidence/maps_20261221/final; SESSION_RACE_DRIVER=behavior SESSION_BEHAVIOR_ARGS='-p steer_fraction:=0.90 -p fallback_action:=stop -p max_xte_m:=0.6 -p max_heading_err_deg:=45.0' SESSION_GUARD_LENGTH=brake_table SESSION_GUARD_PATH=arc SESSION_MUX_FORWARD=0 SESSION_PP_IMPL=python SESSION_PP_HZ= SESSION_PP_ARGS= SESSION_EKF_INPUTS=python SESSION_IMU_IMPL=python SESSION_GUARD_IMPL=python SESSION_PS4_LINK=python SESSION_JOY_COALESCE_MS=20 SESSION_RENICE=1 tools/real_car_tests/session.sh race 0.5 $M` | 3 laps, FOLLOW, no stop |
| X3 | box blocking the lane | the D1 line | stops before the box (STOP / BLOCKED), no contact |
| X1 | box with 0.8-1.0 m free, start straight, ~3.3 m ahead of the tape | the D1 line | AVOID past the box at <= 0.3 m/s, back to FOLLOW |

T2 for each: `tools/real_car_tests/session.sh run "D1 behavior 0.5"` (X3 / X1 likewise) -> `q` (BAG CHECK PASS) ->
T1 `session.sh stop` -> T2 `session.sh judge`. KILL at once if the car steers toward the box or a wall.

## 3. Jetson back to `zaid/mpc-controller`, guard check  [Jetson]

```bash
# T1 (and unset in T2-T4 too)
unset SESSION_RACE_DRIVER SESSION_BEHAVIOR_ARGS
cd ~/f1tenth_uj && git status --short && git switch zaid/mpc-controller && git pull --ff-only && git log --oneline -1
# if the team takes tonight's patch: section 6, then stay on car-20261222
tools/real_car_tests/mpc_ready.sh              # READY
tools/real_car_tests/session.sh --self-test    # 0 FAIL
```
Guard path **arc** (offline E check: plan missed one of the eight 21 Dec walk-ins, the car 0.16 m off the line).
**Nobody on the track** for G2 / G3. **G3 (3.0 m/s) only with the patch** (the 1.50 m row); without it stop
after G2.

| # | T1 | Pass |
|---|---|---|
| G1 | `M=~/f1tenth_hw_evidence/maps_20261221/final; SESSION_GUARD_LENGTH=brake_table SESSION_GUARD_PATH=arc SESSION_MUX_FORWARD=0 SESSION_PP_IMPL=python SESSION_PP_HZ= SESSION_PP_ARGS='-p max_xte_m:=0.6 -p max_heading_err_deg:=45.0' SESSION_EKF_INPUTS=python SESSION_IMU_IMPL=python SESSION_GUARD_IMPL=python SESSION_PS4_LINK=python SESSION_JOY_COALESCE_MS=20 SESSION_RENICE=1 tools/real_car_tests/session.sh race 1.0 $M` | RUNNING: `driver pure_pursuit \| steering PP \| guard brake_table / arc (1.0 m/s -> 0.50 m)`; 0 mux stops |
| G2 | `M=~/f1tenth_hw_evidence/maps_20261221/final; SESSION_GUARD_LENGTH=brake_table SESSION_GUARD_PATH=arc SESSION_MUX_FORWARD=0 SESSION_PP_IMPL=python SESSION_PP_HZ= SESSION_PP_ARGS='-p controller:=mpc -p max_xte_m:=0.6 -p max_heading_err_deg:=45.0' SESSION_EKF_INPUTS=python SESSION_IMU_IMPL=python SESSION_GUARD_IMPL=python SESSION_PS4_LINK=python SESSION_JOY_COALESCE_MS=20 SESSION_RENICE=1 tools/real_car_tests/session.sh race 2.0 $M --profile` | RUNNING: `steering MPC \| guard brake_table / arc (2.0 m/s -> 0.85 m)` (0.70 without the patch); 0 mux stops |
| G3 | the G2 line with `race 3.0 $M --profile` | RUNNING: `guard brake_table / arc (3.0 m/s -> 1.50 m)`; 0 mux stops |

After each (T2, after judge):
```bash
R=$(ls -d ~/f1tenth_hw_evidence/real_car_tests/*_auto_pp_* | tail -1)
python3 ~/guard_check.py $R          # appendix B: length_mode brake_table, path_source arc, ~3.0 band 1.40-1.50 m (G3)
python3 tools/real_car_tests/mpc_analyze.py --latest --json ~/mpc_$(basename $R).json     # G2 / G3
```
Offline expectation (E, 21 Dec laps with the new rows): 0 would-be stops on the MPC 1.5 / 2.0 / 3.0 laps. A stop
on a clean lap at 2.0 / 3.0 = the longer guard sees a wall in a bend: note s and the stop line, do not go faster.

Optional, only with >= 30 min left after G1-G3 (not part of the plan, F report): one PP 1.0 lap with
`SESSION_MUX_FORWARD=1` (the G1 line with that one switch changed), then
`python3 tools/real_car_tests/steer_delay.py $R --stages` (want drive->servo ~10-15 ms instead of 29-60 ms).

## 4. End of the day

```bash
# Laptop
J=ftenth@192.168.55.1; D=~/Data/real_car_evidence
mkdir -p $D/real_car_tests $D/session/pp_replay $D/session/steer_delay $D/mpc_json
rsync -av --partial -e "ssh -F /dev/null" "$J:/home/ftenth/f1tenth_hw_evidence/real_car_tests/2026122*" $D/real_car_tests/
rsync -av --partial -e "ssh -F /dev/null" "$J:/home/ftenth/f1tenth_hw_evidence/session/pp_replay/2026122*" $D/session/pp_replay/
rsync -av --partial -e "ssh -F /dev/null" "$J:/home/ftenth/f1tenth_hw_evidence/session/steer_delay/2026122*" $D/session/steer_delay/
rsync -av --partial -e "ssh -F /dev/null" "$J:/home/ftenth/mpc_*.json" $D/mpc_json/
for d in real_car_tests session/pp_replay session/steer_delay; do
  echo "$d: jetson $(ssh -F /dev/null $J "ls -d ~/f1tenth_hw_evidence/$d/2026122* 2>/dev/null | wc -l") laptop $(ls -d $D/$d/2026122* 2>/dev/null | wc -l)"
done
```
```bash
# Jetson, T1
cd ~/f1tenth_uj && tools/real_car_tests/session.sh stop; git switch zaid/mpc-controller && git status --short
sudo shutdown -h now
```

## 5. Only if the track was changed: new map  [Jetson T1 / T2, then Laptop]

```bash
# T1
SESSION_GUARD_LENGTH=brake_table SESSION_GUARD_PATH=arc SESSION_MUX_FORWARD=0 SESSION_DRIVER_ARGS= \
SESSION_EKF_INPUTS=python SESSION_IMU_IMPL=python SESSION_GUARD_IMPL=python SESSION_PS4_LINK=python \
SESSION_JOY_COALESCE_MS=20 SESSION_RENICE=1 tools/real_car_tests/session.sh map 0.5
# T2: car on the tape, ONE lap, stop on the straight after the tape
tools/real_car_tests/session.sh run "map-22dec"
# Laptop
JETSON=ftenth@192.168.55.1 SESSION_MAP_SOURCE=odom SESSION_LINE_METHOD=centerline SESSION_FIT_SOLVER=bvls_sparse \
  bash tools/real_car_tests/build_map.sh <run-name> --tag 20261222
```
Put the tape on a straight 1-2 m after a corner, the car pointing along the lane. With tonight's patch
build_map.sh prints the start mark vs the line; a red `START MARK ... OFF THE LINE` = move the tape and map again
(or keep `max_xte_m` / `max_heading_err_deg` as above). Note: the brake_table guard at 0.5 m/s is 0.20 m (the
fixed mode gave 0.80 m); this has been the case since 17 Dec through the Jetson's export.

## 6. Option for the team (morning): tonight's patch on the Jetson

Branch `moatasem/fixes-20261222` = `zaid/mpc-controller` + A-G + this sheet (I): brake rows 2.0 / 2.5 / 3.0 ->
0.85 / 1.10 / 1.50 m, session.sh default brake_table + RUNNING line, build_map.sh default odom + start-mark check,
mpc_analyze verdict without the standing start. It also applies cleanly on `ahmad/behavior-dc38059`.
```bash
# Laptop
J=ftenth@192.168.55.1
ssh -F /dev/null $J mkdir -p patches_20261222
scp -F /dev/null ~/Data/real_car_evidence/patches_20261222/* $J:patches_20261222/
```
```bash
# Jetson, T1
cd ~/patches_20261222 && sha256sum -c SHA256SUMS                    # every line OK
cd ~/f1tenth_uj && git status --short                               # nothing
git switch zaid/mpc-controller && git pull --ff-only && git log --oneline -1   # dc38059 or newer
git switch -c car-20261222
git am ~/patches_20261222/*.patch
git log --oneline -9
tools/real_car_tests/session.sh --self-test && python3 src/f1tenth_bringup/scripts/physical_drive_mux.py --self-test
cp ~/patches_20261222/s1_check.py ~/patches_20261222/guard_check.py ~/
```
No colcon build needed: the mux change is in its self-test only, and the launch reads
`config/real_car/brake_table.yaml` from the repo. Back: `git switch zaid/mpc-controller` (the branch stays).
`git am` fails: `git am --abort`, stay on `zaid/mpc-controller` and run without the patch (no G3).
Behaviour step on the patch too: `git switch -c behavior-20261222 origin/ahmad/behavior-dc38059 && git am ~/patches_20261222/*.patch`.

## Appendix A: `~/s1_check.py`  (also in patches_20261222/)

```python
#!/usr/bin/env python3
"""S1 shadow pass check (22 Dec): python3 ~/s1_check.py <shadow bag folder>
Reads /behavior_shadow/status from the shadow bag; ticks while the mux was AUTO_ACTIVE and the car moved
(v_meas > 0.3 m/s, PP driving). PASS = FOLLOW >= 95 %, pose_age_s p95 <= 0.10 s, tick_gap_s max < 0.20 s,
no NO_POSE / DEAD_END anywhere in those ticks. Read-only."""
import json
import sys
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from std_msgs.msg import String

bag = Path(sys.argv[1])
if list(bag.glob('*.zstd')):
    sys.exit('zstd bag: copy it and unpack first (zstd -d), then run on the copy')
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
rows = []
while r.has_next():
    topic, data, _ = r.read_next()
    if topic == '/behavior_shadow/status':
        raw = deserialize_message(data, String).data
        rows.append((json.loads(raw), raw))
mov = [(j, raw) for j, raw in rows if j.get('mux_mode') == 'AUTO_ACTIVE' and (j.get('v_meas') or 0.0) > 0.3]
if not mov:
    sys.exit('S1 CHECK: no AUTO_ACTIVE moving ticks in %d status messages (wrong bag / topic?)' % len(rows))
n = len(mov)
follow = sum(1 for j, _ in mov if j.get('state') == 'FOLLOW') / n
ages = np.array([j['pose_age_s'] for j, _ in mov if j.get('pose_age_s') is not None], float)
gaps = np.array([j['tick_gap_s'] for j, _ in mov if j.get('tick_gap_s') is not None], float)
bad = {}
for j, raw in mov:
    for w in ('NO_POSE', 'DEAD_END'):
        if w in raw:
            bad[w] = bad.get(w, 0) + 1
states = {}
for j, _ in mov:
    states[j.get('state')] = states.get(j.get('state'), 0) + 1
p95 = float(np.percentile(ages, 95)) if ages.size else None
gmax = float(gaps.max()) if gaps.size else None
checks = [('FOLLOW >= 95 %', follow >= 0.95, '%.1f %%' % (100 * follow)),
          ('pose_age p95 <= 0.10 s', p95 is not None and p95 <= 0.10, 'n/a' if p95 is None else '%.3f s' % p95),
          ('tick_gap max < 0.20 s', gmax is not None and gmax < 0.20,
           'n/a (no tick_gap_s: driver older than 7b98424)' if gmax is None else '%.3f s' % gmax),
          ('no NO_POSE / DEAD_END', not bad, bad or 'none')]
print('S1 shadow %s: %d moving AUTO_ACTIVE ticks of %d; states %s' % (bag.name, n, len(rows), states))
for name, ok, val in checks:
    print('  %-24s %s  (%s)' % (name, 'ok  ' if ok else 'FAIL', val))
ok = all(c[1] for c in checks)
print('S1 CHECK: %s' % ('PASS' if ok else 'FAIL'))
sys.exit(0 if ok else 1)
```

## Appendix B: `~/guard_check.py`  (also in patches_20261222/)

```python
#!/usr/bin/env python3
"""Guard check (22 Dec): python3 ~/guard_check.py <run folder>
From the run's /control/status while AUTO_ACTIVE: guard length mode / path source, the guard length by speed band
(want ~0.50 m <= 1.5 m/s, ~0.85 at 2.0, ~1.50 at 3.0 with the 22 Dec rows), and the mux stops of the run
(supervisor_events.csv MUX_STOP). Read-only: a zstd bag is unpacked into a temp folder, the run is not touched."""
import csv
import json
import shutil
import sqlite3
import subprocess
import sys
import tempfile
from pathlib import Path

from rclpy.serialization import deserialize_message
from std_msgs.msg import String

run = Path(sys.argv[1])
bag = run / 'bag'
tmp = None
db = next(iter(sorted(bag.glob('*.db3'))), None)
if db is None:
    z = next(iter(sorted(bag.glob('*.db3.zstd'))), None)
    if z is None:
        sys.exit('no bag in %s' % bag)
    tmp = Path(tempfile.mkdtemp(prefix='guard_check_'))
    db = tmp / z.name[:-5]
    subprocess.run(['zstd', '-q', '-d', str(z), '-o', str(db)], check=True)
try:
    c = sqlite3.connect(str(db))
    tid = c.execute("select id from topics where name='/control/status'").fetchone()[0]
    js = [json.loads(deserialize_message(r[0], String).data)
          for r in c.execute('select data from messages where topic_id=? order by timestamp', (tid,))]
finally:
    if tmp:
        shutil.rmtree(tmp, ignore_errors=True)
a = [j.get('swept_path') or {} for j in js if j.get('mode') == 'AUTO_ACTIVE']
modes, srcs, bands = {}, {}, {}
for sp in a:
    modes[sp.get('length_mode')] = modes.get(sp.get('length_mode'), 0) + 1
    srcs[sp.get('path_source')] = srcs.get(sp.get('path_source'), 0) + 1
    v, L = sp.get('length_speed_mps'), sp.get('length_m')
    if v is None or L is None:
        continue
    b = min(3.0, round(float(v) * 2) / 2)
    lo, hi = bands.get(b, (9.0, 0.0))
    bands[b] = (min(lo, L), max(hi, L))
stops = []
ev = run / 'supervisor_events.csv'
if ev.exists():
    stops = [r['detail'][:110] for r in csv.DictReader(open(ev)) if r['event'] == 'MUX_STOP']
print('guard %s: %d AUTO_ACTIVE ticks; length_mode %s; path_source %s' % (run.name, len(a), modes, srcs))
for b in sorted(bands):
    print('  speed ~%.1f m/s: guard length %.2f-%.2f m' % (b, bands[b][0], bands[b][1]))
print('  mux stops: %d%s' % (len(stops), ''.join('\n    ' + s for s in stops)))
```
Checked on 21 Dec bags: `s1_check.py` on 20261221_162034_behavior_shadow -> FAIL (FOLLOW 44.1 %, pose_age p95
2.483 s, no tick_gap_s, 631 NO_POSE); `guard_check.py` on 20261221_171221 -> brake_table / arc, 3.0 band
0.90-1.05 m (17 Dec rows), 0 stops; on 152557 -> 8 stops.
