#!/usr/bin/env python3
"""Learned steering model of our F1TENTH car: the neural network of the AI course project (23 Dec 2026).

The network (a multi-layer perceptron: 2 hidden layers of 32 tanh units; the average of 3 trained with different seeds)
maps the last 0.48 s of steering commands (the mux's steer_rad, 25 samples at 50 Hz, newest first) and the wheel speed
(/odom_vesc_observe, m/s) to the car's turn rate (gyro /imu/data_raw, rad/s, left positive). It was trained with
scikit-learn on our own logged runs of 20, 22 and 23 Dec (19 runs and the first half of the 2.0 m/s grip run: 58,617
samples while moving) and tested on data it never saw:
  GA-5 (22 Dec, MPC on the GA line, whole run):   network 0.111 rad/s RMSE; the MPC's own model (0.10 s + 0.12 s, x1.00)
                                                  0.205; best physics model (delay, lag, gain, steering play, grip) 0.137
  2.0 m/s grip run (23 Dec, second half, sliding): network 0.119; physics with play and grip limit 0.118
What the network learned that the MPC's model lacks: about 0.055 rad of free play in the steering (small commands are
partly lost), a gain of about 1.11 once the play is taken up, and the grip limit (about 3.8 m/s^2) when sliding.

Here it is the car's digital twin: simulate(..., plant=NNPlant()) in pure_pursuit_driver.py steers the simulated car with
the network instead of its delay + lag + gain model. PhysPlant is the best physics model, for comparison. numpy only:
nothing new to install on the car. Weights: testdata/steer_nn_20261223.npz.

  python3 steer_nn.py --self-test
"""
import argparse
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
WEIGHTS = HERE / 'testdata' / 'steer_nn_20261223.npz'


class SteerNet:
    """the trained networks; predict(X) -> turn rate (rad/s) for rows X = [steer(t), steer(t - 0.02 s), ...,
    steer(t - 0.48 s), v]"""

    def __init__(self, fn=WEIGHTS):
        z = np.load(fn)
        self.nl = int(z['n_lags'])
        self.dt = float(z['dt_s'])
        self.mux_lag_s = float(z['mux_lag_s'])
        self.v_min = float(z['v_min_mps'])
        self.members = [tuple(np.asarray(z['%s_%d' % (k, m)], dtype=float)
                              for k in ('mean', 'scale', 'W1', 'b1', 'W2', 'b2', 'W3', 'b3'))
                        for m in range(int(z['n_members']))]
        self.check = (np.asarray(z['check_X']), np.asarray(z['check_y']))

    def predict(self, X):
        X = np.atleast_2d(np.asarray(X, dtype=float))
        out = np.zeros(X.shape[0])
        for mean, scale, W1, b1, W2, b2, W3, b3 in self.members:
            h = np.tanh(((X - mean) / scale) @ W1 + b1)
            h = np.tanh(h @ W2 + b2)
            out += (h @ W3 + b3).ravel()
        return out / len(self.members)


class NNPlant:
    """steering plant for simulate(): step(cmd, v, dt) gets the driver's command every integration step and returns the
    turn rate. The network sees the command mux_lag_s later (it was trained on the mux status, which follows the
    driver's command by 30 ms in the GA-5 bag) and updates every 20 ms (its training step). Below 0.3 m/s (no training
    data there) it fades into the kinematic turn rate v tan(command) / wheelbase."""

    def __init__(self, net=None, wheelbase=0.26):
        self.net = net if net is not None else SteerNet()
        self.L = float(wheelbase)
        self.hist, self.k, self.r = None, 0, 0.0

    def step(self, cmd, v, dt):
        n = self.net
        if self.hist is None:
            self.sub = max(1, int(round(n.dt / dt)))
            self.lag = int(round(n.mux_lag_s / dt))
            self.hist = [float(cmd)] * (self.lag + (n.nl - 1) * self.sub + 1)
        self.hist.append(float(cmd))
        self.hist.pop(0)
        if self.k % self.sub == 0:
            last = len(self.hist) - 1 - self.lag
            x = [self.hist[last - j * self.sub] for j in range(n.nl)] + [v]
            w = min(1.0, max(0.0, (v - 0.2) / (n.v_min - 0.2)))
            r_kin = v * math.tan(x[0]) / self.L
            self.r = r_kin if w == 0.0 else w * float(n.predict(x)[0]) + (1.0 - w) * r_kin
        self.k += 1
        return self.r


class PhysPlant:
    """the best physics model (fitted on the same training runs): transport delay, free play, gain, first-order lag,
    kinematic bicycle, grip limit. Delay from the driver's command (mux status delay 0.10 s + the mux's 0.03 s)."""

    FITTED_20261223 = dict(delay_s=0.13, tau_s=0.04, gain=1.109, play_rad=0.055, grip_mps2=3.8, offset_rad=0.0018)

    def __init__(self, delay_s, tau_s, gain, play_rad=0.0, grip_mps2=None, offset_rad=0.0, wheelbase=0.26):
        self.delay_s, self.tau_s, self.gain, self.h = delay_s, tau_s, gain, 0.5 * play_rad
        self.grip, self.offset, self.L = grip_mps2, offset_rad, float(wheelbase)
        self.hist, self.pos, self.delta = None, 0.0, 0.0

    @classmethod
    def fitted(cls, wheelbase=0.26):
        return cls(wheelbase=wheelbase, **cls.FITTED_20261223)

    def step(self, cmd, v, dt):
        if self.hist is None:
            self.hist = [float(cmd)] * (int(round(self.delay_s / dt)) + 1)
            self.pos = float(cmd)
        self.hist.append(float(cmd))
        c = self.hist.pop(0)
        if c - self.pos > self.h:
            self.pos = c - self.h
        elif c - self.pos < -self.h:
            self.pos = c + self.h
        self.delta += (self.gain * self.pos + self.offset - self.delta) * dt / self.tau_s
        r = v * math.tan(self.delta) / self.L
        if self.grip is not None and v > 0.3:
            r = max(-self.grip / v, min(self.grip / v, r))
        return r


def self_test():
    net = SteerNet()
    X, y = net.check
    err = float(np.max(np.abs(net.predict(X) - y)))
    assert err < 1e-9, err                                   # numpy forward pass = the trained scikit-learn networks
    # the learned car: holding 0.15 rad at 1 m/s gives about 1.0 x the commanded angle, 0.05 rad clearly less (play)
    def ratio(d, v):
        r = net.predict([d] * net.nl + [v])[0]
        return math.atan(r * 0.26 / v) / d
    big, small = ratio(0.15, 1.0), ratio(0.05, 1.0)
    assert 0.9 < big < 1.15 and small < 0.85 * big, (big, small)
    # sliding: full lock at 2 m/s turns no harder than the grip limit allows (under 4.5 m/s^2)
    a = 2.0 * abs(net.predict([0.28] * net.nl + [2.0])[0])
    assert a < 4.5, a
    p = NNPlant(net)
    rs = [p.step(0.1, 1.5, 0.005) for _ in range(200)]
    assert abs(rs[-1] - net.predict([0.1] * net.nl + [1.5])[0]) < 1e-12
    q = PhysPlant.fitted()
    for i in range(600):                                     # from straight to 0.15 rad: the play eats 0.0275 rad
        rq = q.step(0.0 if i < 100 else 0.15, 1.0, 0.005)
    assert abs(rq - 1.0 * math.tan(1.109 * (0.15 - 0.0275) + 0.0018) / 0.26) < 1e-3, rq
    print('PASS steer_nn (numpy = trained networks to %.1e; held 0.15 / 0.05 rad at 1 m/s: %.2f / %.2f x the command; '
          'full lock at 2 m/s: %.1f m/s^2 sideways)' % (err, big, small, a))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--self-test', action='store_true')
    args = ap.parse_args()
    if args.self_test:
        self_test()
        sys.exit(0)
    ap.print_help()
