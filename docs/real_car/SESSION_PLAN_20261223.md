# Car session 23 Dec 2026: command sheet

Branch on the Jetson: **`moatasem/fixes-20261223b`** = `zaid/mpc-steer-gain-20261223` + N (automatic start) + O (this
sheet). `zaid/mpc-steer-gain-20261223` = `moatasem/fixes-20261223` (Ahmad's planner + A–I + J / K / L / M)
+ Zaid's 2 commits (`mpc_steer_gain`, `mpc_steer_gain_right`: new MPC driver parameters only, defaults 1.0 / 0 = the
22 Dec MPC bit for bit; checked 23 Dec 00:10: PP self-test incl. "23 Dec mpc_steer_gain" PASS, supervisor 13 PASS,
session.sh 0 FAIL, mux 8 PASS).
Map: `maps_20261222_ga/final` (Zaid's GA line, 37.17 m). Every run below starts on the Jetson.

## What changed (J / K / L)

| | Change | Default | Switch |
|---|---|---|---|
| R1 | press R1 = drive, press again = brake (event `R1_STOP`). Arming still needs R1 released. Circle, any laptop key, PS4 link lost, EKF watchdog and every mux stop: unchanged | toggle | `SESSION_R1=hold` = the old deadman |
| Guard path | the guard sweeps the car along the race line (`/pure_pursuit/plan`), not the steering arc. Race with Pure Pursuit / MPC only; the behaviour driver and the map phase stay on the arc | plan | `SESSION_GUARD_PATH=arc` |
| Guard length | 15 A rows: 1.5 / 2.0 / 2.5 / 3.0 m/s -> 0.75 / 1.10 / 1.60 / 2.30 m (were 0.50 / 0.85 / 1.10 / 1.50); the line ahead is 3.5 m (was 3.0) | | `config/real_car/brake_table.yaml` |
| Auto-resume | after a guard stop only: 2.5 s standing, then once the line ahead is clear for 1.0 s the car drives on by itself (event `AUTO_RESUME`). R1 press cancels, circle = KILL | off | `SESSION_AUTO_RESUME=1` |
| Race line | `SESSION_LINE=ga` takes the `_ga` map folder / `path_*_ga.csv`; without the map argument too | ga | `SESSION_LINE=centre` |
| Start anywhere | AMCL seed at a point of the race line (`SESSION_START_S` metres) or a pose (`SESSION_START_POSE="x y yaw_deg"`), std 0.15 m / 8 deg. Car ON the line at that point, pointing along it | the tape | `SESSION_START_S=` |
| Automatic start | `SESSION_START=auto`: the car stands anywhere **in a bend** of the line (within 0.5 m of it, pointing along it). 1st options press = the supervisor searches the whole line with one scan and seeds AMCL there (`AUTO START: car found at s ...`), no arming; 2nd press = arms if AMCL took the seed. Refused (and says why) on the straights (s 36.5–6.1 and 24.0–30.9 on the GA line), when two places fit almost the same, off the line or against the wrong map. Checked on ~900 scans of the 22 Dec runs: accepted ones within 0.26 m of AMCL | off | `SESSION_START=auto` |
| Judge | new line `Guard path while AUTO_ACTIVE: plan % / arc % / arc_fallback %` (CHECK if fallback > 2 %) and the auto-resume count | | |

Set `SESSION_R1` and `SESSION_AUTO_RESUME` on the **T1** line (`session.sh race`), not on T2: they are saved with the phase.

## 0. Jetson after boot (every boot)

```bash
sudo nvpmodel -m 1 && sudo jetson_clocks && sudo ip link set lo multicast on && hostname -I
cd ~/f1tenth_uj && git fetch origin && git checkout -B car-20261223 origin/moatasem/fixes-20261223b && git --no-pager log --oneline -4
python3 tools/real_car_tests/pure_pursuit_driver.py --self-test 2>&1 | grep "23 Dec mpc_steer_gain"   # want PASS
python3 tools/real_car_tests/auto_supervisor.py --self-test 2>&1 | tail -3
bash tools/real_car_tests/session.sh --self-test 2>&1 | grep -c FAIL        # want 0
python3 src/f1tenth_bringup/scripts/physical_drive_mux.py --self-test 2>&1 | grep -c PASS   # want 8
```

## Run order

Every run: car on the tape, straight (except S1). Nobody on the track above 1.0 m/s. Never push the car after T1 starts.

### T1. R1 toggle + guard on the line, 1.0 m/s (Jetson, Pure Pursuit, steering PP, guard brake_table / plan 0.50 m, GA line)

T1:
```bash
cd ~/f1tenth_uj && M=~/f1tenth_hw_evidence/maps_20261222_ga/final; SESSION_LINE=ga SESSION_GUARD_LENGTH=brake_table SESSION_GUARD_PATH=plan SESSION_R1=toggle SESSION_AUTO_RESUME=0 SESSION_START_S= SESSION_ARM_SCAN_CHECK_M=0 SESSION_PP_ARGS='-p max_xte_m:=0.6 -p max_heading_err_deg:=45.0' tools/real_car_tests/session.sh race 1.0 $M
```
Check the lines: `[line] ... path_20261222_ga.csv`, `[start] the tape`, `RUNNING: race 1.0 | driver pure_pursuit | steering PP | guard brake_table / plan (1.0 m/s -> 0.50 m)`.

T2:
```bash
cd ~/f1tenth_uj && SESSION_ARM_SCAN_CHECK_M=0 tools/real_car_tests/session.sh run "T1 toggle plan 1.0"
```
options = arm, **press R1 once** = drive. Lap 1: let it drive. Lap 2: press **circle** once while driving (KILL), options, press R1 again. End: **press R1** on the straight = brake. Then `q`, wait for `BAG CHECK PASS`.
```bash
tools/real_car_tests/session.sh stop
tools/real_car_tests/session.sh judge
```
PASS: events `R1_DRIVE` / `R1_STOP` / `KILL`, 0 mux stops, `Guard path while AUTO_ACTIVE: OK: plan` >= 98 %.

### T2. Auto-resume, 1.0 m/s (same stack settings + SESSION_AUTO_RESUME=1)

Before T1: a box on the line on the long straight (s about 8–10 m), the car on the tape.

T1:
```bash
cd ~/f1tenth_uj && M=~/f1tenth_hw_evidence/maps_20261222_ga/final; SESSION_LINE=ga SESSION_GUARD_LENGTH=brake_table SESSION_GUARD_PATH=plan SESSION_R1=toggle SESSION_AUTO_RESUME=1 SESSION_START_S= SESSION_ARM_SCAN_CHECK_M=0 SESSION_PP_ARGS='-p max_xte_m:=0.6 -p max_heading_err_deg:=45.0' tools/real_car_tests/session.sh race 1.0 $M
```
Check `[supervisor] SESSION_R1=toggle SESSION_AUTO_RESUME=1`. T2:
```bash
cd ~/f1tenth_uj && SESSION_ARM_SCAN_CHECK_M=0 tools/real_car_tests/session.sh run "T2 auto-resume 1.0"
```
On arming T2 prints `auto-resume: ON ... 0.50 m at 1.00 m/s`. Press R1: the car stops before the box (`GUARD STOP ... AUTO-RESUME`). Take the box away **from the side**, step back off the track, keep a hand on circle: after about 3.5 s (`[RESUME_WAIT] line ahead: CLEAR`, `AUTO-RESUME 1`) it drives on. One lap, press R1 = brake, `q`, wait for `BAG CHECK PASS`.
```bash
tools/real_car_tests/session.sh stop
tools/real_car_tests/session.sh judge
```
PASS: `1 mux stops ['LATCH_STOP_FRONT_SCAN_NOT_CLEAR'] ..., 1 auto-resume`.

### S1. Start away from the tape, 1.0 m/s

Return straight, s = 30.0 on the GA line: rear axle **1.52 m ahead of the tape's rear-axle mark and 1.93 m to its left** (map x / y), car pointing **back toward the start** (yaw 175.7 deg). Easier: the start straight, s = 2.0 (2.96 m ahead, 0.16 m right, yaw -8 deg).

T1:
```bash
cd ~/f1tenth_uj && M=~/f1tenth_hw_evidence/maps_20261222_ga/final; SESSION_LINE=ga SESSION_GUARD_LENGTH=brake_table SESSION_GUARD_PATH=plan SESSION_R1=toggle SESSION_AUTO_RESUME=0 SESSION_START_S=30.0 SESSION_ARM_SCAN_CHECK_M=0 SESSION_PP_ARGS='-p max_xte_m:=0.6 -p max_heading_err_deg:=45.0' tools/real_car_tests/session.sh race 1.0 $M
```
Check `[start] SESSION_START_S=30.0 ... -> AMCL seed x y yaw = 1.5... 1.9... 3.0...` and the PP status before arming: `source amcl+odom`, `std_xy` <= 0.20, `reason null`, `xte` small. T2:
```bash
cd ~/f1tenth_uj && SESSION_ARM_SCAN_CHECK_M=0 tools/real_car_tests/session.sh run "S1 start s30 1.0"
```
1 lap + past the start, press R1, `q`, `BAG CHECK PASS`, then:
```bash
tools/real_car_tests/session.sh stop
tools/real_car_tests/session.sh judge
```

### S2. Automatic start in a bend, 1.0 m/s (Pure Pursuit, steering PP, guard plan 0.50 m)

Before T1: the car **in a bend** of the line, e.g. the far bends (s 6–24) or the bends before the start straight
(s 31–36), on Zaid's line or within 0.5 m of it, pointing along it. No measuring.

T1:
```bash
cd ~/f1tenth_uj && M=~/f1tenth_hw_evidence/maps_20261222_ga/final; SESSION_LINE=ga SESSION_GUARD_LENGTH=brake_table SESSION_GUARD_PATH=plan SESSION_R1=toggle SESSION_AUTO_RESUME=0 SESSION_START=auto SESSION_START_S= SESSION_START_POSE= SESSION_ARM_SCAN_CHECK_M=0 SESSION_PP_ARGS='-p max_xte_m:=0.6 -p max_heading_err_deg:=45.0' tools/real_car_tests/session.sh race 1.0 $M
```
Check `[start] AUTO: put the car ON THE LINE IN A BEND ...`. T2:
```bash
cd ~/f1tenth_uj && SESSION_ARM_SCAN_CHECK_M=0 tools/real_car_tests/session.sh run "S2 auto start bend 1.0"
```
T2 prints `AUTO START on (path_20261222_ga.csv, 37.17 m)`. **Options** once: `AUTO START: car found at s ... m (x .. y ..)`
+ `AMCL seeded there`. Check the s / x / y match where the car stands (table below) and the PP status (`std_xy` <= 0.20,
`reason null`). **Options again**: `AUTO START: AMCL ... -> arming`, then `ARMED`. Press R1, one lap + to the next
bend, press R1, `q`, `BAG CHECK PASS`, `session.sh stop`, `session.sh judge`. If the first press says `refused`, read
why (straight / ambiguous / off the line), put the car in another bend **before T1 next time** (session.sh stop first).
PASS: events `AUTO_START_LOCATED`, `AUTO_START_AMCL_OK`, the car follows the line from the first metre, 0 mux stops.

### G1. MPC 2.0 on the GA line, guard on the line (1.10 m)

T1:
```bash
cd ~/f1tenth_uj && M=~/f1tenth_hw_evidence/maps_20261222_ga/final; SESSION_LINE=ga SESSION_GUARD_LENGTH=brake_table SESSION_GUARD_PATH=plan SESSION_R1=toggle SESSION_AUTO_RESUME=0 SESSION_START_S= SESSION_ARM_SCAN_CHECK_M=0 SESSION_PP_ARGS='-p controller:=mpc -p max_xte_m:=0.6 -p max_heading_err_deg:=45.0' tools/real_car_tests/session.sh race 2.0 $M --profile
```
`RUNNING: race 2.0 --profile | ... steering MPC | guard brake_table / plan (2.0 m/s -> 1.10 m)`. T2:
```bash
cd ~/f1tenth_uj && SESSION_ARM_SCAN_CHECK_M=0 tools/real_car_tests/session.sh run "G1 mpc 2.0 plan"
```
3 laps, R1, `q`, `BAG CHECK PASS`, `session.sh stop`, `session.sh judge`. PASS: 0 mux stops, plan >= 98 %.

### G2. MPC 3.0, a_lat 2.0 (GA-4 settings), guard on the line (2.30 m)

T1:
```bash
cd ~/f1tenth_uj && M=~/f1tenth_hw_evidence/maps_20261222_ga/final; SESSION_LINE=ga SESSION_GUARD_LENGTH=brake_table SESSION_GUARD_PATH=plan SESSION_R1=toggle SESSION_AUTO_RESUME=0 SESSION_START_S= SESSION_ARM_SCAN_CHECK_M=0 SESSION_PP_ARGS='-p controller:=mpc -p a_lat_mps2:=2.0 -p a_accel_mps2:=1.5 -p max_xte_m:=0.6 -p max_heading_err_deg:=45.0' tools/real_car_tests/session.sh race 3.0 $M --profile
```
`guard brake_table / plan (3.0 m/s -> 2.30 m)`. T2:
```bash
cd ~/f1tenth_uj && SESSION_ARM_SCAN_CHECK_M=0 tools/real_car_tests/session.sh run "G2 mpc 3.0 alat2 plan"
```
3+ laps, R1, `q`, `BAG CHECK PASS`, `session.sh stop`, `session.sh judge`. PASS: 0 mux stops (yesterday GA-4: 2 guard stops on the arc), plan >= 98 %, laps about 17.5 s. If `arc_fallback` > 2 % (CHECK): note the reason the judge prints and stop at 2.0.
G2 is the same-day comparison for Zaid's gains (no gain; expect max XTE about 0.20 m).

### G3. MPC 3.0, a_lat 2.0, with Zaid's steering gains (left 1.055 / right 1.24), guard on the line (2.30 m)

T1:
```bash
cd ~/f1tenth_uj && M=~/f1tenth_hw_evidence/maps_20261222_ga/final; SESSION_LINE=ga SESSION_GUARD_LENGTH=brake_table SESSION_GUARD_PATH=plan SESSION_R1=toggle SESSION_AUTO_RESUME=0 SESSION_START_S= SESSION_ARM_SCAN_CHECK_M=0 SESSION_PP_ARGS='-p controller:=mpc -p mpc_steer_gain:=1.055 -p mpc_steer_gain_right:=1.24 -p a_lat_mps2:=2.0 -p a_accel_mps2:=1.5 -p max_xte_m:=0.6 -p max_heading_err_deg:=45.0' tools/real_car_tests/session.sh race 3.0 $M --profile
```
Check the driver start line: `steering gain left 1.055 / right 1.240`. T2:
```bash
cd ~/f1tenth_uj && SESSION_ARM_SCAN_CHECK_M=0 tools/real_car_tests/session.sh run "G3 mpc 3.0 alat2.0 gainLR"
```
3+ laps, R1, `q`, `BAG CHECK PASS`, `session.sh stop`, `session.sh judge`. Expect laps about 17.6 s, max XTE about 0.16 m.

### G4. Same as G3 with a_lat 2.25

T1 = the G3 line with `-p a_lat_mps2:=2.25`:
```bash
cd ~/f1tenth_uj && M=~/f1tenth_hw_evidence/maps_20261222_ga/final; SESSION_LINE=ga SESSION_GUARD_LENGTH=brake_table SESSION_GUARD_PATH=plan SESSION_R1=toggle SESSION_AUTO_RESUME=0 SESSION_START_S= SESSION_ARM_SCAN_CHECK_M=0 SESSION_PP_ARGS='-p controller:=mpc -p mpc_steer_gain:=1.055 -p mpc_steer_gain_right:=1.24 -p a_lat_mps2:=2.25 -p a_accel_mps2:=1.5 -p max_xte_m:=0.6 -p max_heading_err_deg:=45.0' tools/real_car_tests/session.sh race 3.0 $M --profile
```
T2:
```bash
cd ~/f1tenth_uj && SESSION_ARM_SCAN_CHECK_M=0 tools/real_car_tests/session.sh run "G4 mpc 3.0 alat2.25 gainLR"
```
3+ laps, R1, `q`, `BAG CHECK PASS`, `session.sh stop`, `session.sh judge`. Expect about 16.9 s, max about 0.16 m.

### G5. Same as G3 with a_lat 2.5

T1:
```bash
cd ~/f1tenth_uj && M=~/f1tenth_hw_evidence/maps_20261222_ga/final; SESSION_LINE=ga SESSION_GUARD_LENGTH=brake_table SESSION_GUARD_PATH=plan SESSION_R1=toggle SESSION_AUTO_RESUME=0 SESSION_START_S= SESSION_ARM_SCAN_CHECK_M=0 SESSION_PP_ARGS='-p controller:=mpc -p mpc_steer_gain:=1.055 -p mpc_steer_gain_right:=1.24 -p a_lat_mps2:=2.5 -p a_accel_mps2:=1.5 -p max_xte_m:=0.6 -p max_heading_err_deg:=45.0' tools/real_car_tests/session.sh race 3.0 $M --profile
```
T2:
```bash
cd ~/f1tenth_uj && SESSION_ARM_SCAN_CHECK_M=0 tools/real_car_tests/session.sh run "G5 mpc 3.0 alat2.5 gainLR"
```
3+ laps, R1, `q`, `BAG CHECK PASS`, `session.sh stop`, `session.sh judge`. Expect about 16.4 s, max about 0.20 m.

**Rules for G3 to G5 (Zaid's):** go on only with 0 mux / guard stops, no KILL, and a max XTE not above the previous
run's (G3 and G4 both expect about 0.16 m, so read "not above" as not more than 0.02 m higher). Stop going up at the
first guard stop or KILL, or a max XTE > 0.24 m; keep the last setting that passed. If G3 is worse than G2: back to
no gain, skip G4 / G5 (no gain at a_lat 2.5 is not safe). Nobody on the track above 1.0 m/s.

### P1 (if there is time). Pure Pursuit 3.0, a_lat 1.5, no gains (report: PP vs MPC at the same speed; MPC GA-3 = 19.41 s)

T1:
```bash
cd ~/f1tenth_uj && M=~/f1tenth_hw_evidence/maps_20261222_ga/final; SESSION_LINE=ga SESSION_GUARD_LENGTH=brake_table SESSION_GUARD_PATH=plan SESSION_R1=toggle SESSION_AUTO_RESUME=0 SESSION_START_S= SESSION_ARM_SCAN_CHECK_M=0 SESSION_PP_ARGS='-p controller:=pp -p a_lat_mps2:=1.5 -p a_accel_mps2:=1.5 -p max_xte_m:=0.6 -p max_heading_err_deg:=45.0' tools/real_car_tests/session.sh race 3.0 $M --profile
```
`steering PP`. T2:
```bash
cd ~/f1tenth_uj && SESSION_ARM_SCAN_CHECK_M=0 tools/real_car_tests/session.sh run "P1 pp 3.0 alat1.5"
```
3+ laps, R1, `q`, `BAG CHECK PASS`, `session.sh stop`, `session.sh judge`.

### Laptop copy (end of the session, laptop terminal)

```bash
rsync -av --progress ftenth@10.119.56.86:~/f1tenth_hw_evidence/real_car_tests/20261223_* ~/Data/real_car_evidence/real_car_tests/
rsync -av ftenth@10.119.56.86:~/f1tenth_hw_evidence/session/ ~/Data/real_car_evidence/session/
```

## Points of the GA line (map frame = the tape, x forward along the tape, y left)

| s (m) | x | y | yaw (deg) | where |
|---|---|---|---|---|
| 0.0 | 0.97 | -0.06 | 1 | start straight |
| 2.0 | 2.96 | -0.16 | -8 | start straight |
| 10.0 | 10.25 | -1.67 | 14 | |
| 20.0 | 10.93 | -0.03 | 170 | |
| 28.0 | 3.49 | 1.59 | 162 | return straight |
| 30.0 | 1.52 | 1.93 | 176 | return straight |
| 36.0 | -0.18 | -0.07 | 0 | before the start |

## Notes

- The C++ Pure Pursuit (`SESSION_PP_IMPL=cpp`) still publishes a 3.0 m line (golden vectors; no rebuild tonight); the
  race runs above use the Python driver (MPC needs it anyway).
- Auto-resume needs the PP line: with the behaviour driver it never resumes (it waits; R1 cancels). The behaviour
  driver's own STOP already drives on when its path is free.
- A part of the line hidden behind a corner is not seen by the LiDAR (no guard can see it); the bends run at
  1.3–1.5 m/s, where the stop needs about 0.55–0.7 m.
