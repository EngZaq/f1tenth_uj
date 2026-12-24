#!/usr/bin/env python3
"""Train the steering network of ann_steer.py by imitating the MPC (DAgger). Needs scikit-learn; run on a laptop.

Round 0: the MPC drives random tracks. Rounds 1..R: the network drives (the MPC takes some ticks), the MPC labels every
situation, and the network is trained on all rounds together. Random kicks on the steering show it how to recover.
The runs are seeded: the same command gives the same network. About 4 minutes on 2 cores.
  python3 train_ann_steer.py [--rounds 5] [--runs 120] [--out testdata/ann_steer_20261224.npz]
"""
import argparse
import math
import os
import sys
import time
import warnings
from multiprocessing import Pool
from pathlib import Path

for _k in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(_k, '1')
import numpy as np  # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ann_steer  # noqa: E402
import mpc_core  # noqa: E402
import pure_pursuit_driver as ppd  # noqa: E402
import steer_nn  # noqa: E402

WB = 0.26
REAL_MPC = mpc_core.MPC


def random_track(rng):
    """closed smooth track, 20-45 m, left and right bends, tightest bend 0.5-1.15 1/m (the car's limit is about 1.25)"""
    th = np.linspace(0, 2 * math.pi, 4000, endpoint=False)
    while True:
        rad = np.ones_like(th)
        for k in range(2, 8):
            rad += rng.normal(0, 0.5 / k ** 1.3) * np.cos(k * th + rng.uniform(0, 2 * math.pi))
        if rad.min() < 0.25:
            continue
        x, y = rad * np.cos(th), rad * np.sin(th)
        s = np.concatenate([[0], np.cumsum(np.hypot(np.diff(np.append(x, x[0])), np.diff(np.append(y, y[0]))))])
        size = rng.uniform(20, 45) / s[-1]
        n = int(s[-1] * size / 0.1)
        si = np.linspace(0, s[-1], n, endpoint=False)
        xs = np.interp(si, s, np.append(x, x[0])) * size
        ys = np.interp(si, s, np.append(y, y[0])) * size
        if rng.random() < 0.5:
            ys = -ys
        dx, dy = (np.roll(xs, -1) - np.roll(xs, 1)) / 2, (np.roll(ys, -1) - np.roll(ys, 1)) / 2
        ddx, ddy = np.roll(xs, -1) - 2 * xs + np.roll(xs, 1), np.roll(ys, -1) - 2 * ys + np.roll(ys, 1)
        kap = (dx * ddy - dy * ddx) / (dx * dx + dy * dy) ** 1.5
        kap = np.convolve(np.r_[kap[-2:], kap, kap[:2]], np.ones(5) / 5, mode='valid')
        if 0.5 < np.abs(kap).max() < 1.15:
            return ppd.make_path(xs, ys, np.arctan2(dy, dx), kap)


class Collect:
    """stands where the driver expects its MPC: records (features, MPC's angle); drives with the network or the MPC"""

    def __init__(self, mpc, net, beta, rng):
        self.m, self.net, self.beta, self.rng = mpc, net, beta, rng
        self.X, self.Y, self.kick, self.kn = [], [], 0.0, 0

    ln = property(lambda s: s.m.ln)
    bias = property(lambda s: s.m.bias)

    def reset(self):
        self.m.reset()

    def correct_last(self, u):
        self.m.correct_last(u)

    def __call__(self, x, y, th, v, vy=None, r=None, age=0.0):
        m, past = self.m, np.array(self.m.hist[:-ann_steer.N_PAST - 1:-1])
        out, e, h = m(x, y, th, v, vy=vy, r=r, age=0.0)
        f = ann_steer.features(m.ln, m.k, e, h, v, r, past + m.bias)
        u = out[0]
        if abs(e) < 0.6:
            self.X.append(f)
            self.Y.append(u + m.bias)
        if self.net is not None and self.rng.random() > self.beta:
            u = float(self.net(f)[0]) - m.bias
        if self.kn == 0 and self.rng.random() < 0.02:
            self.kick, self.kn = self.rng.normal(0, 0.09), int(self.rng.integers(3, 8))
        if self.kn > 0:
            self.kn -= 1
            u += self.kick
        u = max(m.lo, min(m.hi, u))
        m.correct_last(u)
        return (u, out[1]), e, h


class RawNet:
    def __init__(self, w):
        self.mean, self.scale, self.W, self.b = w

    __call__ = ann_steer.Net.__call__


def one_run(a):
    seed, w, beta = a
    rng = np.random.default_rng(seed)
    path = random_track(rng)
    box = []

    def make(*q, **kw):
        box.append(Collect(REAL_MPC(*q, **kw), None if w is None else RawNet(w), beta, rng))
        return box[-1]
    mpc_core.MPC = make
    plant = steer_nn.PhysPlant(rng.uniform(0.08, 0.20), rng.uniform(0.04, 0.14), rng.uniform(1.0, 1.25),
                               rng.uniform(0.0, 0.07), rng.uniform(3.0, 5.0), rng.uniform(-0.02, 0.02), WB)
    q = dict(controller='mpc', speed_mps=3.0, accel_mps2=1.5, speed_profile=True, v_max_mps=rng.uniform(1.5, 3.0),
             a_lat_mps2=rng.uniform(1.5, 2.8), a_accel_mps2=1.5, max_xte_m=0.6, max_heading_err_deg=60.0,
             mpc_steer_gain=rng.uniform(1.0, 1.2), fuzzy_speed='on' if rng.random() < 0.5 else 'off')
    ppd.simulate(path, q, WB, laps=1.3, plant=plant, noise=(rng.uniform(0, 0.03), rng.uniform(0, 0.6), 0.3),
                 start=(0.0, rng.uniform(-0.25, 0.25), rng.uniform(-12, 12)), seed=seed)
    mpc_core.MPC = REAL_MPC
    return np.array(box[-1].X), np.array(box[-1].Y)


def fit(X, Y, epochs, seed=0):
    from sklearn.neural_network import MLPRegressor
    from sklearn.preprocessing import StandardScaler
    warnings.filterwarnings('ignore')
    sc = StandardScaler().fit(X)
    m = MLPRegressor(hidden_layer_sizes=(64, 64), activation='tanh', alpha=1e-5, batch_size=512, max_iter=epochs,
                     learning_rate_init=1.5e-3, early_stopping=False, tol=0, n_iter_no_change=epochs, random_state=seed)
    m.fit(sc.transform(X), Y)
    m.set_params(learning_rate_init=3e-4, warm_start=True, max_iter=max(5, epochs // 3))      # finer finish
    m.fit(sc.transform(X), Y)
    return (sc.mean_, sc.scale_, m.coefs_, m.intercepts_), lambda Z: m.predict(sc.transform(Z))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--rounds', type=int, default=5)
    ap.add_argument('--runs', type=int, default=120)
    ap.add_argument('--epochs', type=int, default=24)
    ap.add_argument('--out', default=str(HERE / 'testdata/ann_steer_20261224.npz'))
    a = ap.parse_args()
    t0, w, XX, YY = time.time(), None, [], []
    with Pool() as pool:
        val = pool.map(one_run, [(900000 + i, None, 1.0) for i in range(24)])       # tracks kept for checking only
        Xv, Yv = np.vstack([p[0] for p in val]), np.concatenate([p[1] for p in val])
        for rd in range(a.rounds + 1):
            beta = 1.0 if rd == 0 else max(0.0, 0.5 - 0.2 * rd)
            for X, Y in pool.imap(one_run, [(10000 * rd + i, w, beta) for i in range(a.runs)]):
                if len(X):
                    XX.append(X)
                    YY.append(Y)
            X, Y = np.vstack(XX), np.concatenate(YY)
            w, sk = fit(X, Y, a.epochs)
            e = RawNet(w)(Xv).ravel() - Yv
            print('round %d: %d samples, difference from the MPC on unseen tracks: RMS %.4f rad, p99 %.4f rad (%.0f s)'
                  % (rd, len(Y), np.sqrt(np.mean(e ** 2)), np.percentile(np.abs(e), 99), time.time() - t0), flush=True)
    pick = np.random.default_rng(0).choice(len(Xv), 12, replace=False)
    np.savez(a.out, mean=w[0], scale=w[1], n_layers=len(w[2]), check_X=Xv[pick], check_y=sk(Xv[pick]),
             n_samples=len(Y), rounds=a.rounds, runs=a.runs,
             **{'W%d' % i: c for i, c in enumerate(w[2])}, **{'b%d' % i: c for i, c in enumerate(w[3])})
    print('saved', a.out)


if __name__ == '__main__':
    main()
