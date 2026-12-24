#!/usr/bin/env python3
"""Neural-network steering controller: the ANN of the AI course project that steers the car (24 Dec 2026).

A multi-layer perceptron (2 hidden layers of 64 tanh units) takes the place of the MPC: 20 times a second it turns what
the car knows into one steering angle. It learned from the MPC by imitation with DAgger (train_ann_steer.py): the
network drives in the simulator, the MPC says what it would have done in every situation the network gets into, and
the network is trained again on all of it. Training used only random computer-made tracks and randomly changed cars
(delay, lag, gain, free play, grip); no real track and no recorded run.

Inputs (27): cross-track error, heading error, speed, turn rate, the last 6 steering commands (0.3 s: this is how it
handles the steering delay), the line's curvature at 13 points and the planned speed at 4 points over the next 1.2 s.
Output: the steering angle. A small filter (the MPC's own) estimates the constant steering offset and removes it.
With fuzzy_speed on, the planned speed it sees is the fuzzy system's.

AnnSteer has the MPC's interface, so pure_pursuit_driver.py uses it as controller:=ann.
SIMULATION ONLY: it has not driven the real car, so the ROS node refuses controller:=ann.
numpy only. Weights: testdata/ann_steer_20261224.npz.

  python3 ann_steer.py --self-test
"""
import argparse
import math
import sys
from pathlib import Path

import numpy as np

WEIGHTS = Path(__file__).resolve().parent / 'testdata' / 'ann_steer_20261224.npz'
N_PAST = 6
KAPPA_AT = tuple(range(0, 26, 2))       # preview steps of 0.05 s
SPEED_AT = (0, 8, 16, 24)
N_IN = 4 + N_PAST + len(KAPPA_AT) + len(SPEED_AT)


def preview(ln, k, v, dt=0.05):
    """curvature and speed the car will meet, stepped along the line exactly as the MPC does"""
    n = KAPPA_AT[-1] + 1
    ks, vs = np.empty(n), np.empty(n)
    idx, vcur = k, max(v, 0.3)
    for i in range(n):
        vp = max(0.3, 0.5 * (vcur + float(ln.v[idx])))
        ks[i], vs[i] = ln.kappa[idx], vp
        acc, dist = 0.0, vp * dt
        while acc < dist:
            acc += ln.seg[idx]
            idx = (idx + 1) % ln.n
        vcur = vp
    return ks, vs


def features(ln, k, e, h, v, r, past):
    """past: the last N_PAST commands, newest first, offset included"""
    ks, vs = preview(ln, k, v)
    return np.concatenate([[e, h, v, r], past, ks[list(KAPPA_AT)], vs[list(SPEED_AT)]])


class Net:
    def __init__(self, fn=WEIGHTS):
        z = np.load(fn)
        self.mean, self.scale = z['mean'], z['scale']
        self.W = [z['W%d' % i] for i in range(int(z['n_layers']))]
        self.b = [z['b%d' % i] for i in range(int(z['n_layers']))]
        self.check = (z['check_X'], z['check_y'])

    def __call__(self, X):
        a = (np.asarray(X, float) - self.mean) / self.scale
        for W, b in zip(self.W[:-1], self.b[:-1]):
            a = np.tanh(a @ W + b)
        return a @ self.W[-1] + self.b[-1]


class AnnSteer:
    name = 'ann'

    def __init__(self, line, net=None, dt=0.05, delay=0.10, tau=0.12, wheelbase=0.26, steer_left=0.349,
                 steer_right=0.315, rate_max=6.0, bias_tau=2.0, bias_max=0.08):
        self.ln, self.net, self.dt = line, net if net is not None else Net(), dt
        self.D, self.tau, self.L = int(round(delay / dt)), tau, wheelbase
        self.lo, self.hi, self.rate = -steer_right, steer_left, rate_max
        self.bias, self.bias_tau, self.bias_max = 0.0, bias_tau, bias_max
        self.reset()

    def reset(self):
        """forget the commands in the pipe; the steering offset is kept (it belongs to the car)"""
        self.k, self.d_est = None, 0.0
        self.hist = [0.0] * max(N_PAST, self.D + 1)        # commands sent, oldest first

    def __call__(self, x, y, th, v, vy=None, r=None, age=0.0):
        ln = self.ln
        self.k = ln.nearest(x, y, self.k)
        e, h = ln.errors(self.k, x, y, th)
        if r is None:
            r = v * math.tan(self.d_est + self.bias) / self.L
        elif v > 0.3 and abs(r) < 6.0:
            a = 1 - math.exp(-self.dt / self.bias_tau)
            need = math.atan(self.L * r / v)
            self.bias = max(-self.bias_max, min(self.bias_max, self.bias + a * (need - self.d_est - self.bias)))
        past = np.array(self.hist[:-N_PAST - 1:-1]) + self.bias
        u = float(self.net(features(ln, self.k, e, h, v, r, past))[0]) - self.bias
        last = self.hist[-1]
        u = max(last - self.rate * self.dt, min(last + self.rate * self.dt, u))
        u = max(self.lo, min(self.hi, u))
        arriving = self.hist[-self.D] if self.D > 0 else u
        self.d_est += (1 - math.exp(-self.dt / self.tau)) * (arriving - self.d_est)
        self.hist = self.hist[1:] + [u]
        return (u, float(ln.v[self.k])), e, h

    def correct_last(self, u):
        self.hist[-1] = u


def self_test():
    net = Net()
    X, y = net.check
    err = float(np.max(np.abs(net(X).ravel() - y)))
    assert err < 1e-9 and X.shape[1] == N_IN, err
    # signs: left of the line -> steer right; a left bend ahead -> steer left
    a = np.arange(0, 2 * math.pi, 0.02)

    class Ln:
        n, kappa, v, seg = 1000, np.zeros(1000), np.full(1000, 2.0), np.full(1000, 0.05)
    z = np.zeros(N_PAST)
    s0 = net(features(Ln, 0, 0.0, 0.0, 2.0, 0.0, z))[0]
    s1 = net(features(Ln, 0, 0.15, 0.0, 2.0, 0.0, z))[0]
    Ln.kappa = np.full(1000, 0.6)
    s2 = net(features(Ln, 0, 0.0, 0.0, 2.0, 0.0, z))[0]
    assert abs(s0) < 0.03 and s1 < s0 - 0.02 and s2 > s0 + 0.03, (s0, s1, s2)
    print('PASS ann_steer (numpy = the scikit-learn network to %.0e; straight %.3f, 0.15 m left of the line %.3f, '
          'left bend %.3f rad)' % (err, s0, s1, s2))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--self-test', action='store_true')
    if ap.parse_args().self_test:
        self_test()
        sys.exit(0)
    ap.print_help()
