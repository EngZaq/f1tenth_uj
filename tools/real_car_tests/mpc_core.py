"""mpc_core: the delay-aware MPC steering controller, without ROS and without SciPy (NumPy only).

Single source of truth: f1tenth_uj_sim tools/ai_racing_line/mpc_core.py. The car repo vendors a byte-identical copy
(tools/real_car_tests/mpc_core.py, MPC_CORE_SOURCE sha256 in pure_pursuit_driver.py), the same rule as ftg_core.py.
mpc.py (simulation, validation, defect tests, Gym node) imports it from here.

Model presets:
  GYM  the f1tenth_gym 'st' car (checked against the team's fork, 14 Dec)
  ref_x: where the pose is measured, metres ahead of the CG (Gym: 0, its pose is the CG; car: -lr, base_link =
       rear axle). The lateral error rate is e' = v h + vy + ref_x r.
  CAR  the UJ car: wheelbase 0.260 m (vehicle_params.yaml, baseline 14 Nov), base_link = rear axle; CG at mid
       wheelbase and the mass are ASSUMED (not measured: weigh the car); tyre stiffness per kg = the Gym's
       (not measured: T3 circles at rising speed). Steering: dead time 0.10 s + first-order lag 0.11 s, fitted on the
       13 Dec FTG bags (drive command -> gyro yaw rate, 6 runs, see CAR_NOTES).
"""
import math

import numpy as np

G = 9.81
GYM = dict(mu=1.0489, C_Sf=4.718, C_Sr=5.4562, lf=0.15875, lr=0.17145, h=0.074, m=3.74, I=0.04712)
CAR = dict(mu=1.0489, C_Sf=4.718, C_Sr=5.4562, lf=0.130, lr=0.130, h=0.05, m=3.5, I=0.044, ref_x=-0.130)
CAR_STEER = dict(dead_s=0.10, tau_s=0.11, left=0.349, right=0.315)
# weights + assumed delay for the car (16 Dec): the real command -> wheel -> pose delay is only known to lie in about
# 0.10-0.30 s (0.10 s dead + 0.11 s lag fitted on 13 Dec, 0.23-0.36 s on the 15 Dec slides, + pose latency).
# Best of 81 sets on mpc.py CarSim (hall line, 2 and 3 m/s, nominal car + 13 Dec defects, true total delay 0.10 /
# 0.15 / 0.25 / 0.30 s): assume 0.25 s, q_e 10, q_h 15, r_du 10 -> 16 of 16 clean, mean max XTE 0.18 m. The tighter
# set (q_e 60, r_du 2, 0.15 s) gives 0.01-0.07 m when the delay is right but fails at 0.25 s and above.
# The Gym defaults below (q_e 5, r_du 10) were tuned for 5-7 m/s.
CAR_DELAY_S = 0.25
CAR_TUNING = dict(q_e=10.0, q_h=15.0, r_du=10.0, r_u=0.5, ay_max=8.0, rate_max=6.0)
CAR_NOTES = """13 Dec FTG bags (0.3-0.7 m/s, 6 runs, 15 min): drive -> yaw rate fit dead 0.10 s + lag 0.11 s (rms 0.04-0.10
rad/s); wheel angle implied by the gyro vs command: about 1.1-1.2x the command, a step of about +/-0.03 rad around the
centre (linkage play: the wheel sits on the side it was last pushed to), offset -0.013..+0.039 rad between runs."""


def expm(M):
    """Matrix exponential (scaling and squaring + 12-term Taylor); enough for the 7 x 7 stage matrices here."""
    n = np.linalg.norm(M, 1)
    s = max(0, int(math.ceil(math.log2(n))) + 1) if n > 0.5 else 0
    A = M / (2 ** s)
    E, T = np.eye(M.shape[0]), np.eye(M.shape[0])
    for k in range(1, 13):
        T = T @ A / k
        E = E + T
    for _ in range(s):
        E = E @ E
    return E


class Path:
    """A closed racing line: x, y, yaw, kappa [, v] arrays (equal length, closed loop)."""

    def __init__(self, x, y, yaw, kappa, v=None):
        self.x, self.y = np.asarray(x, float), np.asarray(y, float)
        self.yaw, self.kappa = np.asarray(yaw, float), np.asarray(kappa, float)
        self.n = len(self.x)
        self.seg = np.hypot(np.diff(np.append(self.x, self.x[0])), np.diff(np.append(self.y, self.y[0])))
        self.s = np.concatenate([[0], np.cumsum(self.seg[:-1])])
        self.L = float(self.seg.sum())
        self.v = None if v is None else np.asarray(v, float)

    def nearest(self, x, y, i0=None, win=80):
        if i0 is None:
            return int(np.argmin((self.x - x) ** 2 + (self.y - y) ** 2))
        w = np.arange(i0 - 10, i0 + win) % self.n
        k = int(w[np.argmin((self.x[w] - x) ** 2 + (self.y[w] - y) ** 2)])
        if (self.x[k] - x) ** 2 + (self.y[k] - y) ** 2 > 1.0:      # lost the window (relocalised): global search
            k = int(np.argmin((self.x - x) ** 2 + (self.y - y) ** 2))
        return k

    def errors(self, k, x, y, th):
        e = (x - self.x[k]) * -math.sin(self.yaw[k]) + (y - self.y[k]) * math.cos(self.yaw[k])
        h = (th - self.yaw[k] + math.pi) % (2 * math.pi) - math.pi
        return e, h


class MPC:
    """Delay-aware LTV-MPC on the dynamic single-track model in path coordinates (see module doc).

    state z = [e, h, vy, r, d]  (lateral error, heading error, lateral speed, yaw rate, actual steering angle)
      e' = v h + vy          h' = r - v kappa
      vy' = (Fyf + Fyr)/m - v r      r' = (lf Fyf - lr Fyr)/I        d' = (u(t - delay) - d)/tau
      Fyf = Cf (d - (vy + lf r)/v),  Fyr = Cr ((lr r - vy)/v)     (linear axle stiffness, as in the Gym 'st' model)
    Exact zero-order-hold discretisation per stage (matrix exponential), so it stays right from 1 to 8 m/s."""
    name = 'mpc'

    def __init__(self, line, delay=0.25, dt=0.05, N=24, p=None, tau=0.04, q_e=5.0, q_h=5.0, q_r=0.0,
                 r_du=10.0, r_u=0.5, q_eN=100.0, steer_left=0.349, steer_right=0.315,
                 xte_stop=0.6, herr_stop=60.0, rate_max=3.2, ay_max=10.0, bias_tau=2.0, bias_max=0.08, bias_v_min=0.3,
                 max_age=0.6):
        p = p or GYM
        self.ln = line
        self.dt, self.N, self.tau = dt, N, tau
        self.D = int(round(delay / dt))
        self.lead = delay
        L = p['lf'] + p['lr']
        self.m, self.I, self.lf, self.lr, self.Lwb = p['m'], p['I'], p['lf'], p['lr'], L
        self.ref_x = p.get('ref_x', 0.0)
        # axle cornering stiffness [N/rad] exactly as the Gym model forms them (mu m C_S g l / L)
        self.Cf = p['mu'] * p['m'] * p['C_Sf'] * G * p['lr'] / L
        self.Cr = p['mu'] * p['m'] * p['C_Sr'] * G * p['lf'] / L
        self.Kv = p['m'] / L * (p['lr'] / self.Cf - p['lf'] / self.Cr)     # understeer gradient [rad/(m/s^2)]
        self.q = (q_e, q_h, q_r, r_du, r_u, q_eN)
        self.lo, self.hi = -steer_right, steer_left
        self.xs, self.hs = xte_stop, herr_stop
        self.rate = rate_max
        self.ay_max = ay_max
        self.sent = [0.0] * self.D
        self.d_est = 0.0
        # real-car defects handled in software (15 Dec car tests):
        #  - steering offset (car drifts 17-21 cm on straights): estimated online from the yaw rate (offset-free MPC)
        #  - pose that arrives late or in bursts (EKF input dropping to 4 Hz): predicted forward with the model
        self.bias, self.bias_tau, self.bias_max = 0.0, bias_tau, bias_max
        self.bias_v_min = bias_v_min      # 17 Dec: was a fixed 0.5 m/s, so at the 0.5 m/s mapping / first-test speed
                                          # (hairpin_study.py, 0.5 m/s, offset 0.03: MPC XTE 0.13-0.15 m vs PP 0.05)
        self.max_m = int(round(max_age / dt))
        self.hist = [0.0] * (self.D + self.max_m)          # every command sent, oldest first
        self.d_hist = [0.0] * (self.max_m + 1)             # servo-angle estimate at each call
        self.k = None
        self.u_prev = np.zeros(N)
        self.delay = delay
        self._cache = {}

    def _index_ahead(self, k, dist):
        ln = self.ln
        j, acc = k, 0.0
        while acc < dist:
            acc += ln.seg[j]
            j = (j + 1) % ln.n
        return j

    def _disc(self, v):
        """(Ad, Bd, Ed) for speed v (cached on a 0.05 m/s grid): z+ = Ad z + Bd u + Ed kappa."""
        key = round(max(v, 0.8) * 20)
        if key in self._cache:
            return self._cache[key]
        v = key / 20.0
        m, I, lf, lr, Cf, Cr, tau = self.m, self.I, self.lf, self.lr, self.Cf, self.Cr, self.tau
        A = np.zeros((5, 5))
        A[0, 1], A[0, 2], A[0, 3] = v, 1.0, self.ref_x
        A[1, 3] = 1.0
        A[2, 2], A[2, 3], A[2, 4] = -(Cf + Cr) / (m * v), (lr * Cr - lf * Cf) / (m * v) - v, Cf / m
        A[3, 2], A[3, 3], A[3, 4] = (lr * Cr - lf * Cf) / (I * v), -(lf * lf * Cf + lr * lr * Cr) / (I * v), lf * Cf / I
        A[4, 4] = -1.0 / tau
        M = np.zeros((7, 7))
        M[:5, :5] = A
        M[4, 5] = 1.0 / tau            # input u
        M[1, 6] = -v                   # kappa (held over the stage)
        Phi = expm(M * self.dt)
        out = (Phi[:5, :5], Phi[:5, 5], Phi[:5, 6])
        self._cache[key] = out
        return out

    def __call__(self, x, y, th, v, vy=None, r=None, age=0.0):
        """age: how old the pose / speed measurement is [s] (0 = taken now). Up to max_age it is predicted forward."""
        ln, dt, N, D = self.ln, self.dt, self.N, self.D
        m = min(self.max_m, max(0, int(round(age / dt))))
        self.k = ln.nearest(x, y, self.k)
        e, h = ln.errors(self.k, x, y, th)
        if abs(e) > self.xs or abs(math.degrees(h)) > self.hs:
            return None, e, h
        d_meas = self.d_hist[-1 - m]                    # servo angle when the measurement was taken
        if r is None:                           # no yaw-rate measurement: steady-state guess from the steering
            r = v * math.tan(d_meas + self.bias) / self.Lwb
        elif m == 0 and v > self.bias_v_min and abs(r) < 6.0:
            # steering offset: the wheel angle the measured yaw rate needs, minus the angle we believe we set
            need = math.atan(self.Lwb * r / v) + self.Kv * v * r
            a = 1 - math.exp(-dt / self.bias_tau)
            self.bias = max(-self.bias_max, min(self.bias_max, self.bias + a * (need - d_meas - self.bias)))
        if vy is None:
            vy = 0.0
        b = self.bias
        # speed and curvature the car will see from the measurement, through the delay and the horizon
        P = D + m
        vs, ks = np.empty(N + P), np.empty(N + P)
        idx, vcur = self.k, max(v, 0.3)
        for i in range(N + P):
            vp = max(0.3, 0.5 * (vcur + float(ln.v[idx])))
            vs[i], ks[i] = vp, ln.kappa[idx]
            idx = self._index_ahead(idx, vp * dt)
            vcur = vp
        # roll forward the commands already sent (fixed): the ones in the delay pipe + those since the measurement
        z = np.array([e, h, vy, r, d_meas])
        past = self.hist[len(self.hist) - P:] if P else []
        for i in range(P):
            Ad, Bd, Ed = self._disc(vs[i])
            z = Ad @ z + Bd * (past[i] + b) + Ed * ks[i]
        vs, ks = vs[m:], ks[m:]
        # condensed prediction over the N free inputs
        n = 5
        Sx = np.zeros((N * n, n))
        Su = np.zeros((N * n, N))
        Sc = np.zeros(N * n)
        Pk, ck = np.eye(n), np.zeros(n)
        Bs = []
        for i in range(N):
            Ad, Bd, Ed = self._disc(vs[D + i])
            Pk = Ad @ Pk
            ck = Ad @ ck + Ed * ks[D + i]
            Sx[i * n:(i + 1) * n] = Pk
            Sc[i * n:(i + 1) * n] = ck
            if i > 0:
                Su[i * n:(i + 1) * n, :i] = Ad @ Su[(i - 1) * n:i * n, :i]
            Su[i * n:(i + 1) * n, i] = Bd
        q_e, q_h, q_r, r_du, r_u, q_eN = self.q
        Sc = Sc + Su @ np.full(N, b)                    # the offset acts on every future command
        Qd = np.tile([q_e, q_h, 0.0, q_r, 0.0], N)
        Qd[-5], Qd[-4] = q_eN, 5 * q_h
        # steady-state steering for the path (Ackermann + understeer) as the input reference
        vh, kh = vs[D:], ks[D:]
        ff = np.clip(np.arctan(self.Lwb * kh) + self.Kv * vh * vh * kh - b, self.lo, self.hi)
        Dm = np.eye(N) - np.eye(N, k=-1)
        u_last = self.sent[-1] if D > 0 else self.d_est
        d0 = np.zeros(N)
        d0[0] = u_last
        H = Su.T @ (Qd[:, None] * Su) + r_du * Dm.T @ Dm + r_u * np.eye(N)
        g = Su.T @ (Qd * (Sx @ z + Sc)) - r_du * Dm.T @ d0 - r_u * ff
        # race-car steering: at speed only the steering the grip can use (a_y <= ay_max), full lock only when slow
        dl = np.arctan(self.Lwb * self.ay_max / np.maximum(vh, 0.3) ** 2) + self.Kv * self.ay_max
        lo, hi = np.maximum(self.lo, -dl), np.minimum(self.hi, dl)
        lo, hi = np.minimum(lo, ff), np.maximum(hi, ff)
        U = self._qp_box(H, g, np.clip(np.append(self.u_prev[1:], self.u_prev[-1]), lo, hi), lo, hi)
        self.u_prev = U
        u0 = float(U[0])
        u0 = max(u_last - self.rate * dt, min(u_last + self.rate * dt, u0))
        if D > 0:
            arriving = self.sent.pop(0)
            self.sent.append(u0)
        else:
            arriving = u0
        self.hist = self.hist[1:] + [u0]
        self.d_est += (1 - math.exp(-dt / self.tau)) * (arriving - self.d_est)
        self.d_hist = self.d_hist[1:] + [self.d_est]
        j = self._index_ahead(self.k, max(v, 0.3) * self.lead)
        return (u0, float(ln.v[j])), e, h

    def _qp_box(self, H, g, u0, lo, hi, iters=80):
        """min 1/2 u'Hu + g'u, lo <= u <= hi: projected gradient, then a Newton polish on the free set."""
        # 20 Dec: fast path. H is positive definite, so when the unconstrained optimum is inside the box it IS the
        # solution (the projected-gradient + Newton polish below converge to the same point): one solve instead of up
        # to 80 projected-gradient steps. Jetson under the full stack: 14.7 ms per tick before this.
        try:
            uc = np.linalg.solve(H, -g)
            if np.all(uc >= lo) and np.all(uc <= hi):
                return uc
        except np.linalg.LinAlgError:
            pass
        u = u0.copy()
        L = np.linalg.eigvalsh(H)[-1]
        for _ in range(iters):
            un = np.clip(u - (H @ u + g) / L, lo, hi)
            if np.max(np.abs(un - u)) < 1e-6:
                u = un
                break
            u = un
        for _ in range(3):
            free = (u > lo + 1e-6) & (u < hi - 1e-6)
            if not free.any():
                break
            Hf = H[np.ix_(free, free)]
            rhs = -(g[free] + H[np.ix_(free, ~free)] @ u[~free])
            try:
                cand = u.copy()
                cand[free] = np.clip(np.linalg.solve(Hf, rhs), lo[free], hi[free])
            except np.linalg.LinAlgError:
                break
            if 0.5 * cand @ H @ cand + g @ cand <= 0.5 * u @ H @ u + g @ u + 1e-12:
                u = cand
            else:
                break
        return u

    def reset(self):
        """Forget the commands in the pipe (call whenever the car was not driven by this controller); the offset
        estimate is kept (it belongs to the car, not to the run)."""
        self.sent = [0.0] * self.D
        self.hist = [0.0] * (self.D + self.max_m)
        self.d_hist = [0.0] * (self.max_m + 1)
        self.d_est = 0.0
        self.k = None
        self.u_prev = np.zeros(self.N)

    def correct_last(self, u):
        """The command really sent this tick was u, not the MPC's (shadow mode: another controller drives)."""
        if self.D > 0:
            self.sent[-1] = u
        self.hist[-1] = u
        self.u_prev = np.full(self.N, u)
