#!/usr/bin/env python3
"""Real-car SHADOW EKF inputs (Phase F, 21 Nov). ONE definition for the offline replay
(ekf_shadow_replay.py builds its input bags with these functions) and the live node (main() here).

Observation only: subscribes /sensors/core, /imu/data_raw, /odom_rf2o, /t1b_stop_converter/status and
publishes ONLY /ekf_shadow/in/{vesc,vesc_dw,imu,rf2o}. Never /drive, /commands/*, TF or parameters.
Not a replacement for Zaid's tools/shadow_covariance_adapter.py (his sim-port topics /shadow_inputs/*).

Inputs (all already in base_link, so the EKF needs no TF; header stamp = sensor time):
- vesc     vx = ERPM / speed_to_erpm_gain (vehicle_params, 8414), vy = 0 constraint (R_VY).
- vesc_dw  same, vx variance x DEWEIGHT while the brake is active (converter phase STOP_BRAKE) or
           0 < |ERPM| < SENSORLESS_ERPM (T4 bags: below ~2000 ERPM the VESC reads +0.08..+0.12 m/s ahead
           in the start ramp; in braking it drops to 0 while the car still moves 0.2-0.4 m/s).
           Exactly 0 ERPM outside braking stays trusted: it is the standstill (zero-velocity) cue.
- imu      yaw rate = gyro (bias removed) projected on the still gravity direction (= base +z in the IMU frame;
           23 Nov eve, YAW_MODE 'tilt'): the mount is tilted ~9 deg, so -gz alone reads cos(9.2 deg) = 0.987 of
           the yaw rate
           (the 1.2 % C1-vs-RF2O turn deficit in the T3 circles). YAW_MODE 'gz' = the old -(gz - bias).
           Forward accel = specific force projected on the
           IMU -x axis made perpendicular to the still gravity vector, scaled by 9.80665 / |g_still|
           (21 Nov: IMU x points BACKWARD - forward accel reads negative on +x - and the mount is
           tilted ~9-10 deg; 23 Nov eve TF in vehicle_params: pitch pi + tilt). Gravity is removed by the projection.
- rf2o     /odom_rf2o twist vx, vyaw (its covariance fields are 0).
           6 Dec, degeneracy_mode (default OFF = unchanged): vx variance x DEWEIGHT while the latest /scan is
           forward-degenerate (scan_degeneracy.py: corridor, normals all lateral; RF2O vx then reads ~0 while the car
           moves - hall_loop_20261123_172534). The verdict ages out after DEGENERACY_MAX_AGE_S (then trusted again).
13 Dec, rf2o_stamp (opt-in, REPORT ONLY; default 'source' = unchanged): 'arrival' stamps /ekf_shadow/in/rf2o with this
node's clock when the /odom_rf2o message arrives instead of RF2O's own (scan) stamp. 12 Dec: RF2O arrives 65-73 ms
(median) after its stamp, so with smooth_lagged_data every RF2O message makes the EKF rewind and replay ~70 ms.
Moatasem decides; nothing in session.sh / the launch passes it.
Still calibration (gyro bias + gravity): replay = the 1 s before each drive command; live = at start-up,
StillCalib.SECONDS of samples with gyro std <= GYRO_STILL_STD; retried with a log line until the car is
still (F-18 lesson: never exit on motion).
  ekf_shadow_inputs.py [--no-rf2o] [--degeneracy-mode] [--rf2o-stamp source|arrival]   live node (stack running;
                                              shadow only); also --ros-args -p degeneracy_mode:=true (default false)
                                              -p rf2o_stamp:=arrival (default source)
  ekf_shadow_inputs.py --self-test
"""
import argparse
import json
import math
import os
import statistics
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import params as vp  # noqa: E402

SENSORLESS_ERPM = 2000.0   # T4 bags 21 Nov: |ERPM| bins 500-1999 read +0.08..+0.12 m/s; >= 2000 within 0.03
DEWEIGHT = 100.0           # vx variance factor while de-weighted
BRAKE_PHASES = ('STOP_BRAKE',)
G0 = 9.80665
IMU_FORWARD = (-1.0, 0.0, 0.0)   # IMU axis that points forward (measured 21 Nov, T4 ramps and brakes)
# Variances inside the messages; source and method: config/real_car/ekf_real_shadow.yaml header.
# R_IMU_WZ 1.2e-3 (23 Nov eve, applied; was 8.0e-3): T3 steady-turn gyro white noise var 4.2e-5 x ~30 for the 100 Hz
# samples' correlated vibration and the residual scale / bias (results doc "T3 gyro noise in turns").
R_VESC_VX, R_VY, R_IMU_WZ, R_RF_VX, R_RF_WZ, R_AX = 5.0e-3, 4.0e-4, 1.2e-3, 1.0e-2, 1.2e-2, 0.32
YAW_MODE = 'tilt'          # 'tilt' (23 Nov eve): gyro . gravity direction; 'gz': -(gz - bias) (21 Nov .. 23 Nov day)
BIG = 1.0e6
GYRO_STILL_STD = math.radians(0.5)    # rad/s, same limit as the bmi160 driver's own calibration
RF2O_STALE_S = 0.2         # = EKF sensor_timeout: older than this, the EKF stops fusing RF2O (C1 -> C0)
DEGENERACY_MAX_AGE_S = 0.3  # scan verdict older than this: not degenerate (scans arrive at ~30 Hz)
TOPICS = dict(vesc='/ekf_shadow/in/vesc', vesc_dw='/ekf_shadow/in/vesc_dw', imu='/ekf_shadow/in/imu',
              rf2o='/ekf_shadow/in/rf2o')

# 20 Dec (opt-in, default OFF = output unchanged): gyro scale + live yaw-bias tracking.
# 10-turn hand test 20 Dec: left 3589.5 deg, right -3590.9 deg -> the gyro reads 0.27 % low -> scale 1.0027.
# The leftover bias after the start-up still calibration changed by ~0.0005 rad/s within minutes (~1.7 deg / 60 s
# lap), so it is re-measured at EVERY standstill (ZUPT: ERPM 0 and gyro quiet for 1 s), e.g. right before driving
# off, so the stack need not be restarted before a lap. RF2O-based tracking while moving was tried and dropped:
# with RF2O yaw noise (R_RF_WZ 1.2e-2) a 20 s filter has ~0.004 rad/s noise, worse than the bias it would remove.
# Enable: env EKF_GYRO_SCALE=1.0027 EKF_BIAS_TRACK=1 (or -p gyro_scale / -p bias_track:=true).
BIAS_CLAMP = 0.002          # rad/s, max tracked change from the start-up calibration
ZUPT_SAMPLES = 100          # 1 s at 100 Hz
ZUPT_MAX_MEAN = 0.005       # rad/s (0.3 deg/s): a larger 'still' mean = really turning, ignored


class GyroBias:
    """Extra yaw-rate bias (rad/s) on top of the start-up calibration. out = scale * (w0 - off)."""
    def __init__(self, scale=1.0, track=False):
        self.scale, self.track, self.off = float(scale), bool(track), 0.0
        self.still, self.n_zupt = [], 0

    def out(self, w0):
        return self.scale * (w0 - self.off)

    def on_gyro(self, w0, standstill):
        if not self.track:
            return
        if not standstill:
            self.still = []
            return
        self.still.append(w0)
        if len(self.still) >= ZUPT_SAMPLES:
            m = statistics.mean(self.still)
            # also |mean| small: ERPM reads 0 while still rolling (sensorless), e.g. coasting through a turn
            if statistics.pstdev(self.still) <= GYRO_STILL_STD and abs(m) <= ZUPT_MAX_MEAN:
                self.set(0.5 * self.off + 0.5 * m)
                self.n_zupt += 1
            self.still = []

    def set(self, v):
        self.off = max(-BIAS_CLAMP, min(BIAS_CLAMP, v))


def gyro_bias_test():
    import random
    g = GyroBias()
    assert g.out(0.123) == 0.123                                   # default: unchanged
    g.on_gyro(0.1, True)
    assert g.off == 0.0 and g.out(0.123) == 0.123
    assert abs(GyroBias(1.0027).out(1.0) - 1.0027) < 1e-12        # scale applied
    z = GyroBias(1.0, True)                                        # ZUPT recovers a still bias
    for _ in range(ZUPT_SAMPLES * 8):
        z.on_gyro(0.0008 + random.gauss(0, 0.0005), True)
    assert abs(z.off - 0.0008) < 0.0002, z.off
    z.on_gyro(0.5, False)                                          # moving: no update, buffer reset
    assert z.still == []
    st = GyroBias(1.0, True)                                       # shaking at standstill: no update
    for k in range(ZUPT_SAMPLES):
        st.on_gyro(0.05 * (-1) ** k, True)
    assert st.off == 0.0
    tu = GyroBias(1.0, True)                                       # ERPM 0 but coasting in a turn: no update
    for _ in range(ZUPT_SAMPLES):
        tu.on_gyro(0.3, True)
    assert tu.off == 0.0
    c = GyroBias(1.0, True)                                        # clamp
    c.set(0.01)
    assert c.off == BIAS_CLAMP


def gain_from_params():
    return float(vp.get(vp.load(), 'drivetrain.speed_to_erpm_gain'))


# ---------------------------------------------------------------- pure logic

def vesc_vx(erpm, gain):
    return erpm / gain       # ERPM > 0 = forward on this car (T4 bags)


def brake_active(status_text):
    """t1b converter status JSON -> True while it commands the brake. Unknown text -> False."""
    try:
        return json.loads(status_text).get('phase') in BRAKE_PHASES
    except (ValueError, AttributeError):
        return False


def vesc_deweighted(erpm, braking):
    return bool(braking) or 0.0 < abs(erpm) < SENSORLESS_ERPM


def vesc_vx_variance(erpm, braking, deweight):
    return R_VESC_VX * (DEWEIGHT if deweight and vesc_deweighted(erpm, braking) else 1.0)


def yaw_rate(gz, bias):
    return -(gz - bias)      # IMU z points down (YAW_MODE 'gz')


def yaw_rate_vec(gyro, cal, mode=None):
    """Base yaw rate from the 3-axis gyro: (gyro - bias) . up, up = unit still specific force (= base +z in the IMU
    frame, tilt included). mode 'gz' (or a calibration without 'up'): the old -(gz - bias_gz)."""
    if (mode or YAW_MODE) == 'gz' or 'up' not in cal:
        return yaw_rate(gyro[2], cal['bias_gz'])
    return sum(u * (g - b) for u, g, b in zip(cal['up'], gyro, cal['bias']))


class StillCalib:
    """Gyro z bias and gravity vector from still samples (SAMPLES = 2 s at 100 Hz; count-based so the
    live node and the replay use exactly the same samples)."""
    SECONDS = 2.0
    SAMPLES = 200

    def __init__(self):
        self.g, self.a = [], []

    def add(self, gyro, accel):
        self.g.append(tuple(gyro))
        self.a.append(tuple(accel))

    def result(self):
        """dict(bias_gz, gravity, forward, g_norm, gyro_std) or None if too few samples / moving."""
        if len(self.g) < 20:
            return None
        gstd = max(statistics.pstdev(v[i] for v in self.g) for i in range(3))
        if gstd > GYRO_STILL_STD:
            return dict(moving=True, gyro_std=gstd)
        grav = [statistics.mean(v[i] for v in self.a) for i in range(3)]
        n = math.sqrt(sum(x * x for x in grav))
        gh = [x / n for x in grav]
        dot = sum(f * g for f, g in zip(IMU_FORWARD, gh))
        fwd = [f - dot * g for f, g in zip(IMU_FORWARD, gh)]
        fn = math.sqrt(sum(x * x for x in fwd))
        bias = [statistics.mean(v[i] for v in self.g) for i in range(3)]
        return dict(moving=False, bias_gz=bias[2], bias=bias, up=gh, gravity=grav, g_norm=n,
                    forward=[x / fn for x in fwd], gyro_std=gstd,
                    tilt_deg=math.degrees(math.asin(min(1.0, abs(dot)))))


def forward_accel(accel, cal):
    return sum(a * f for a, f in zip(accel, cal['forward'])) * G0 / cal['g_norm']


class Rf2oFreshness:
    """RF2O freshness: receive gaps (stale = no message for > RF2O_STALE_S) and latency (receive - header
    stamp; RF2O stamps with the scan time). Times in seconds, wall clock live."""

    def __init__(self):
        self.last = None
        self.n = 0
        self.lat = []
        self.max_gap = 0.0
        self.stale_events = 0
        self.stale = False
        self.t0 = None

    def add(self, t_recv, t_stamp):
        if self.last is not None:
            self.max_gap = max(self.max_gap, t_recv - self.last)
        self.t0 = t_recv if self.t0 is None else self.t0
        self.last, self.stale = t_recv, False
        self.n += 1
        self.lat.append(t_recv - t_stamp)

    def check(self, now):
        """-> age in s (None before the first message); counts a stale event once per gap."""
        if self.last is None:
            return None
        age = now - self.last
        if age > RF2O_STALE_S and not self.stale:
            self.stale, self.stale_events = True, self.stale_events + 1
        return age

    def report(self, now):
        """Summary since the last report; resets rate, latency and max gap."""
        span = (now - self.t0) if self.t0 is not None else 0.0
        lat = sorted(self.lat)
        out = dict(hz=self.n / span if span > 0 else 0.0, n=self.n, max_gap_s=self.max_gap,
                   lat_med_ms=1e3 * lat[len(lat) // 2] if lat else None, lat_max_ms=1e3 * lat[-1] if lat else None,
                   stale_events=self.stale_events)
        self.n, self.lat, self.max_gap, self.t0 = 0, [], 0.0, now
        return out


def guarded(fn):
    """14 Dec (A7): a live callback never kills the node. Any exception is counted (self.cb_errors) and its traceback
    logged at most once per second (self.cb_error_logged, monotonic); the node keeps running. The 12 / 13 Dec EKF
    lock-ups were this node stopping while its inputs kept coming."""
    import functools
    import time
    import traceback

    @functools.wraps(fn)
    def wrapper(self, *args):
        try:
            return fn(self, *args)
        except Exception:  # noqa: BLE001 (every error: log and keep running)
            self.cb_errors = getattr(self, 'cb_errors', 0) + 1
            now = time.monotonic()
            if now - getattr(self, 'cb_error_logged', -1e9) >= 1.0:
                self.cb_error_logged = now
                self.get_logger().error('ERROR in %s (errors so far %d; still running):\n%s'
                                        % (fn.__name__, self.cb_errors, traceback.format_exc()))
            return None
    return wrapper


# ---------------------------------------------------------------- messages (ROS imported lazily)

def _diag(cov, n, big=BIG):
    for i in range(n):
        cov[(n + 1) * i] = big


def vesc_msg(header_stamp, erpm, braking, gain, deweight):
    from nav_msgs.msg import Odometry
    o = Odometry()
    o.header.stamp, o.header.frame_id, o.child_frame_id = header_stamp, 'odom', 'base_link'
    o.twist.twist.linear.x = vesc_vx(erpm, gain)
    _diag(o.pose.covariance, 6)
    _diag(o.twist.covariance, 6)
    o.twist.covariance[0] = vesc_vx_variance(erpm, braking, deweight)
    o.twist.covariance[7] = R_VY
    return o


def imu_msg(header_stamp, gyro, accel, cal):
    from sensor_msgs.msg import Imu
    o = Imu()
    o.header.stamp, o.header.frame_id = header_stamp, 'base_link'
    o.angular_velocity.z = yaw_rate_vec(gyro, cal)
    o.angular_velocity_covariance = [BIG, 0.0, 0.0, 0.0, BIG, 0.0, 0.0, 0.0, R_IMU_WZ]
    o.linear_acceleration.x = forward_accel(accel, cal)
    o.linear_acceleration_covariance = [R_AX, 0.0, 0.0, 0.0, BIG, 0.0, 0.0, 0.0, BIG]
    o.orientation_covariance[0] = -1.0
    return o


def rf2o_vx_variance(degenerate):
    return R_RF_VX * DEWEIGHT if degenerate else R_RF_VX


RF2O_STAMPS = ('source', 'arrival')     # 13 Dec: rf2o_stamp, default source (= unchanged)


def rf2o_stamp_mode(txt):
    m = str(txt).strip().lower()
    if m not in RF2O_STAMPS:
        raise ValueError('rf2o_stamp must be source or arrival, got %r' % (txt,))
    return m


def rf2o_msg(src, degenerate=False, stamp=None):
    """stamp (13 Dec): None = RF2O's own header stamp (default, unchanged); else this stamp (rf2o_stamp arrival)"""
    from nav_msgs.msg import Odometry
    o = Odometry()
    o.header.stamp = src.header.stamp if stamp is None else stamp
    o.header.frame_id, o.child_frame_id = 'odom', 'base_link'
    o.twist.twist.linear.x = src.twist.twist.linear.x
    o.twist.twist.angular.z = src.twist.twist.angular.z
    _diag(o.pose.covariance, 6)
    _diag(o.twist.covariance, 6)
    o.twist.covariance[0], o.twist.covariance[35] = rf2o_vx_variance(degenerate), R_RF_WZ
    return o


def self_test():
    gyro_bias_test()
    print('PASS: 20 Dec gyro_scale / bias_track: default unchanged, scale, ZUPT, clamp.')
    assert abs(vesc_vx(4207.0, 8414.0) - 0.5) < 1e-12
    assert brake_active('{"phase":"STOP_BRAKE","out":"brake"}') and not brake_active('{"phase":"DRIVE"}')
    assert not brake_active('garbage') and not brake_active('{"phase":"RELEASED"}')
    assert vesc_deweighted(1500.0, False) and vesc_deweighted(-1999.0, False) and vesc_deweighted(4200.0, True)
    assert not vesc_deweighted(0.0, False) and not vesc_deweighted(2000.0, False) and not vesc_deweighted(4200.0, False)
    assert vesc_vx_variance(1000.0, False, True) == R_VESC_VX * DEWEIGHT
    assert vesc_vx_variance(1000.0, False, False) == R_VESC_VX
    assert yaw_rate(-0.1 + 0.003, 0.003) == 0.1
    # Tilted, upside-down IMU with x backward: still specific force (1.8, -0.55, -10.02) (T4 tile bag).
    c = StillCalib()
    for i in range(200):
        c.add((1e-4 * (i % 3), 0.0, 0.003 + 1e-4 * (i % 2)), (1.8, -0.55, -10.02))
    cal = c.result()
    assert not cal['moving'] and abs(cal['bias_gz'] - 0.00305) < 1e-6
    assert abs(forward_accel((1.8, -0.55, -10.02), cal)) < 1e-9                  # gravity removed
    # 0.5 m/s^2 forward = along -x_imu (perpendicular to gravity): reads +0.5 after the g scaling.
    f = cal['forward']
    a = [g + 0.5 * cal['g_norm'] / G0 * fi for g, fi in zip((1.8, -0.55, -10.02), f)]
    assert abs(forward_accel(a, cal) - 0.5) < 1e-9
    a = [g + 0.3 * gi / cal['g_norm'] for g, gi in zip((1.8, -0.55, -10.02), (1.8, -0.55, -10.02))]
    assert abs(forward_accel(a, cal)) < 1e-9                                       # vertical bump: no leak
    assert 9.0 < cal['tilt_deg'] < 11.0, cal['tilt_deg']
    # 23 Nov eve: yaw rate on the tilted mount. Still specific force of 23 Nov (1.54, -0.50, -10.05): a base yaw
    # rate w seen by the IMU is w * up; -gz alone gives w * 0.987 (the C1 T3 turn deficit), the projection gives w back.
    c2 = StillCalib()
    for i in range(200):
        c2.add((0.001, -0.002, 0.003 + 1e-4 * (i % 2)), (1.54, -0.50, -10.05))
    cal2 = c2.result()
    up = cal2['up']
    w = 0.5
    gyro = [w * u + b for u, b in zip(up, cal2['bias'])]
    assert abs(yaw_rate_vec(gyro, cal2) - w) < 1e-9
    assert abs(yaw_rate_vec(gyro, cal2, 'gz') / w - 0.9871) < 2e-3, yaw_rate_vec(gyro, cal2, 'gz') / w
    assert abs(yaw_rate_vec(cal2['bias'], cal2)) < 1e-12                         # still: zero
    gy = [b for b in cal2['bias']]
    gy[1] += 0.3                                                                   # pure pitch-axis rate leaks
    assert abs(yaw_rate_vec(gy, cal2)) < 0.3 * 0.05      # only through the 2.8 deg roll
    m = StillCalib()
    for i in range(200):
        m.add((0.0, 0.0, 0.05 * (-1) ** i), (1.8, -0.55, -10.02))                  # 2.9 deg/s: moving
    assert m.result()['moving']
    fr = Rf2oFreshness()
    assert fr.check(0.0) is None
    for i in range(20):                                    # 20 Hz, 50 ms latency
        fr.add(1.0 + 0.05 * i, 1.0 + 0.05 * i - 0.05)
    assert fr.check(1.0 + 0.05 * 19 + 0.1) < RF2O_STALE_S and fr.stale_events == 0
    assert fr.check(1.0 + 0.05 * 19 + 0.5) > RF2O_STALE_S and fr.stale_events == 1
    fr.check(1.0 + 0.05 * 19 + 0.9)                        # same gap: counted once
    fr.add(2.5, 2.45)
    r = fr.report(2.5)
    assert fr.stale_events == 1 and abs(r['max_gap_s'] - 0.55) < 1e-9 and abs(r['lat_med_ms'] - 50) < 1e-6
    assert 13.0 < r['hz'] < 15.0, r
    assert rf2o_vx_variance(False) == R_RF_VX and rf2o_vx_variance(True) == R_RF_VX * DEWEIGHT
    try:
        from nav_msgs.msg import Odometry
        src = Odometry()
        src.twist.twist.linear.x = 0.7
        assert rf2o_msg(src).twist.covariance[0] == R_RF_VX                        # default: unchanged
        assert rf2o_msg(src, True).twist.covariance[0] == R_RF_VX * DEWEIGHT
        assert rf2o_msg(src, True).twist.covariance[35] == R_RF_WZ                 # yaw rate untouched
        from builtin_interfaces.msg import Time
        assert rf2o_msg(src).header.stamp == src.header.stamp                      # 13 Dec default: source stamp
        arr = Time(sec=src.header.stamp.sec + 1, nanosec=70000000)
        o_arr = rf2o_msg(src, stamp=arr)
        assert o_arr.header.stamp == arr and o_arr.twist.twist == rf2o_msg(src).twist.twist
        assert list(o_arr.twist.covariance) == list(rf2o_msg(src).twist.covariance)
        msg_note = 'message checked'
    except ImportError:
        msg_note = 'nav_msgs not sourced: message not checked'
    assert rf2o_stamp_mode('source') == 'source' and rf2o_stamp_mode(' Arrival ') == 'arrival'
    for bad in ('', 'scan', None):
        try:
            rf2o_stamp_mode(bad)
            raise AssertionError('rf2o_stamp %r accepted' % (bad,))
        except ValueError:
            pass
    class _Log:
        def __init__(self):
            self.lines = []

        def error(self, txt):
            self.lines.append(txt)

    class _Node:
        def __init__(self):
            self.log, self.calls = _Log(), 0

        def get_logger(self):
            return self.log

        @guarded
        def bad(self, m):
            self.calls += 1
            return 1 / m

    nd = _Node()
    for _ in range(5):
        assert nd.bad(0) is None                           # ZeroDivisionError caught, node keeps running
    assert nd.bad(2) == 0.5 and nd.calls == 6 and nd.cb_errors == 5
    assert len(nd.log.lines) == 1 and 'ZeroDivisionError' in nd.log.lines[0] and 'errors so far 1' in nd.log.lines[0]
    assert nd.bad.__name__ == 'bad'
    print('PASS: 14 Dec callback guard: an exception is counted, its traceback logged at most once per second, the')
    print('      node keeps running (5 errors -> 1 log line, next call served).')
    print('PASS: 13 Dec rf2o_stamp: source (default) keeps the RF2O stamp; arrival only replaces the stamp (twist and')
    print('      covariance identical); other values refused.')
    print('PASS: degeneracy_mode: RF2O vx variance x %.0f while degenerate, default unchanged (%s).'
          % (DEWEIGHT, msg_note))
    print('PASS: RF2O freshness: stale after %.1f s (once per gap), max gap, latency, rate.' % RF2O_STALE_S)
    print('PASS: VESC vx/gain, brake phase parse, de-weight rule (brake, 0 < |ERPM| < %.0f, 0 trusted),'
          % SENSORLESS_ERPM)
    print('      yaw from the gyro projected on the still gravity (tilt 9.2 deg: -gz alone 0.987 x), R_IMU_WZ %.1e,'
          % R_IMU_WZ)
    print('      yaw sign/bias, still calibration (moving -> retry), forward accel: gravity and vertical')
    print('      removed on a tilted, x-backward IMU.')


# ---------------------------------------------------------------- live node

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--no-rf2o', action='store_true', help='do not forward /odom_rf2o')
    ap.add_argument('--degeneracy-mode', action='store_true',
                    help='RF2O vx variance x DEWEIGHT while /scan is forward-degenerate (= -p degeneracy_mode:=true)')
    ap.add_argument('--rf2o-stamp', choices=RF2O_STAMPS, default=None,
                    help='13 Dec: source (default, unchanged) or arrival (= -p rf2o_stamp:=arrival); report only')
    ap.add_argument('--self-test', action='store_true')
    args, _ = ap.parse_known_args()
    if args.self_test:
        self_test()
        return 0
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    from std_msgs.msg import String
    from vesc_msgs.msg import VescStateStamped
    gain = gain_from_params()

    class Inputs(Node):
        def __init__(self):
            super().__init__('ekf_shadow_inputs')
            self.pub = {k: self.create_publisher(Imu if k == 'imu' else Odometry, t, 20)
                        for k, t in TOPICS.items() if not (k == 'rf2o' and args.no_rf2o)}
            self.calib, self.cal, self.braking, self.status_at = StillCalib(), None, False, None
            self.create_subscription(VescStateStamped, '/sensors/core', self.on_core, qos_profile_sensor_data)
            self.create_subscription(Imu, '/imu/data_raw', self.on_imu, qos_profile_sensor_data)
            self.create_subscription(String, '/t1b_stop_converter/status', self.on_status, 10)
            if not args.no_rf2o:
                self.create_subscription(Odometry, '/odom_rf2o', self.on_rf2o, qos_profile_sensor_data)
            self.t_start = self.get_clock().now()
            sc = float(os.environ.get('EKF_GYRO_SCALE') or self.declare_parameter('gyro_scale', 1.0).value)
            tr = (os.environ.get('EKF_BIAS_TRACK', '').strip().lower() in ('1', 'true', 'yes')
                  or bool(self.declare_parameter('bias_track', False).value))
            if not (0.95 <= sc <= 1.05):
                raise RuntimeError('gyro_scale %.4f outside 0.95..1.05' % sc)
            self.gb, self.erpm = GyroBias(sc, tr), None
            if sc != 1.0 or tr:
                self.get_logger().warning('20 Dec GYRO: scale %.4f, bias_track %s (ZUPT at every standstill, clamp '
                                          '+-%.4f rad/s)' % (sc, 'ON' if tr else 'off', BIAS_CLAMP))
                self.create_timer(10.0, self.report_bias)
            self.create_timer(5.0, self.check_status)
            self.fresh = Rf2oFreshness()
            self.degeneracy_mode = bool(self.declare_parameter('degeneracy_mode', False).value) or args.degeneracy_mode
            self.degenerate = None
            self.deg_counts = [0, 0]
            self.rf2o_stamp = rf2o_stamp_mode(args.rf2o_stamp or self.declare_parameter('rf2o_stamp', 'source').value)
            if self.rf2o_stamp != 'source':
                self.get_logger().warning('rf2o_stamp ARRIVAL (13 Dec opt-in): /ekf_shadow/in/rf2o stamped on arrival, '
                                          'not with the RF2O scan stamp')
            if self.degeneracy_mode and not args.no_rf2o:
                import scan_degeneracy as sd
                from sensor_msgs.msg import LaserScan
                self.sd = sd
                self.degenerate = sd.DegeneracyState(DEGENERACY_MAX_AGE_S)
                self.laser_yaw = float(vp.get(vp.load(), 'lidar.yaw_rad'))
                self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
                self.create_timer(10.0, self.report_degeneracy)
                self.get_logger().warning('degeneracy_mode ON: RF2O vx variance x %.0f while /scan is forward-'
                                          'degenerate (fx < %.2f)' % (DEWEIGHT, sd.FX_DEGENERATE))
            if not args.no_rf2o:
                self.create_timer(0.1, self.check_rf2o)
                self.create_timer(10.0, self.report_rf2o)
            self.get_logger().warning('SHADOW ONLY: publishes /ekf_shadow/in/* only. gain %.0f. '
                                      'Keep the car still: IMU still calibration %.0f s.' % (gain, StillCalib.SECONDS))

        @guarded
        def on_status(self, msg):
            self.braking, self.status_at = brake_active(msg.data), self.get_clock().now()

        @guarded
        def check_status(self):
            if self.status_at is None or (self.get_clock().now() - self.status_at).nanoseconds > 1e9:
                self.get_logger().warning('No /t1b_stop_converter/status: brake de-weighting OFF '
                                          '(|ERPM| < %.0f rule only).' % SENSORLESS_ERPM)
                self.braking = False

        @guarded
        def on_core(self, m):
            self.erpm = m.state.speed
            for key, dw in (('vesc', False), ('vesc_dw', True)):
                self.pub[key].publish(vesc_msg(m.header.stamp, m.state.speed, self.braking, gain, dw))

        @guarded
        def on_imu(self, m):
            g, a = m.angular_velocity, m.linear_acceleration
            if self.cal is None:
                self.calib.add((g.x, g.y, g.z), (a.x, a.y, a.z))
                if len(self.calib.g) >= StillCalib.SAMPLES:
                    r = self.calib.result()
                    if r and not r['moving']:
                        self.cal = r
                        self.get_logger().info('IMU still calibration OK: gz bias %.5f rad/s, tilt %.1f deg, '
                                               '|g| %.3f' % (r['bias_gz'], r['tilt_deg'], r['g_norm']))
                    else:
                        self.get_logger().warning('IMU still calibration: MOTION (gyro std %.2f deg/s). Keep '
                                                  'the car still; retrying.' % math.degrees((r or {}).get('gyro_std', 0.0)))
                        self.calib = StillCalib()
                return
            o = imu_msg(m.header.stamp, (g.x, g.y, g.z), (a.x, a.y, a.z), self.cal)
            if self.gb.scale != 1.0 or self.gb.track:
                w0 = o.angular_velocity.z
                self.gb.on_gyro(w0, self.erpm is not None and self.erpm == 0)
                o.angular_velocity.z = self.gb.out(w0)
            self.pub['imu'].publish(o)

        @guarded
        def on_scan(self, m):
            info = self.sd.scan_msg_info(m, self.laser_yaw)
            self.degenerate.update(self.now_s(), info['degenerate'])

        @guarded
        def report_degeneracy(self):
            n, d = self.deg_counts
            self.get_logger().info('degeneracy_mode: %d of %d RF2O messages (10 s) de-weighted' % (d, n))
            self.deg_counts = [0, 0]

        @guarded
        def on_rf2o(self, m):
            self.fresh.add(self.now_s(), m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
            deg = self.degenerate.at(self.now_s()) if self.degenerate else False
            if self.degenerate:
                self.deg_counts[0] += 1
                self.deg_counts[1] += int(deg)
            self.pub['rf2o'].publish(rf2o_msg(m, deg, None if self.rf2o_stamp == 'source'
                                              else self.get_clock().now().to_msg()))

        @guarded
        def report_bias(self):
            self.get_logger().info('GYRO bias_track: extra bias %+.5f rad/s (%d standstill updates), scale %.4f'
                                   % (self.gb.off, self.gb.n_zupt, self.gb.scale))

        def now_s(self):
            return self.get_clock().now().nanoseconds * 1e-9

        @guarded
        def check_rf2o(self):
            n0 = self.fresh.stale_events
            age = self.fresh.check(self.now_s())
            if age is None:
                if (self.get_clock().now() - self.t_start).nanoseconds > 5e9:
                    self.get_logger().warning('RF2O MISSING: no /odom_rf2o yet: C1 has no fallback speed.',
                                              throttle_duration_sec=5.0)
            elif self.fresh.stale_events > n0:
                self.get_logger().warning('RF2O STALE: no /odom_rf2o for %.2f s (> %.1f s = EKF sensor_timeout): '
                                          'C1 has no fallback while the VESC is de-weighted.' % (age, RF2O_STALE_S))

        @guarded
        def report_rf2o(self):
            r = self.fresh.report(self.now_s())
            lat = '-' if r['lat_med_ms'] is None else '%.0f / %.0f ms' % (r['lat_med_ms'], r['lat_max_ms'])
            line = ('RF2O freshness (10 s): %.1f Hz, max gap %.2f s, latency median / max %s, stale events total %d'
                    % (r['hz'], r['max_gap_s'], lat, r['stale_events']))
            ok = r['hz'] >= 15.0 and r['max_gap_s'] <= RF2O_STALE_S
            (self.get_logger().info if ok else self.get_logger().warning)(('OK   ' if ok else 'FAIL ') + line)

    rclpy.init()
    node = Inputs()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
