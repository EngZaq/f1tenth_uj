#!/usr/bin/env python3
"""Fuzzy speed supervisor: the fuzzy expert system of the AI course project (23 Dec 2026).

Decides, 20 times a second, how much of the planned racing speed the car may use. Its output is a scale (0.6 to 1.05)
on the speed profile (the GA line's speeds at the base a_lat); the driver (pure_pursuit_driver.py, fuzzy_speed on)
multiplies the profile's target speed by it, never above v_max_mps.

Inputs (crisp, from the driver's own tick):
  demand  sideways acceleration the plan asks for over the next 0.5 s of the line, max of v_plan^2 |curvature| (m/s^2)
  error   |cross-track error| of the measured pose (m)
  loc     AMCL position uncertainty std_xy (m); 0 when the pose has no covariance (simulator)
Two Mamdani systems in a hierarchy (12 rules): rules 1-9 give the scale from demand and error; rules 10-12 give a
ceiling from the localisation; the supervisor takes the lower. (One flat system with all three inputs would need 27
rules for the same coverage, and blending a 'lost car' rule with the error rules can make a larger error ask for more
speed; the hierarchy keeps every input's effect one-way, which the self-test checks, up to ripples of a few
thousandths that min-max centroid inference leaves where two rules with the same conclusion hand over.)
Each rule: AND = min, implication = min (clip), aggregation = max, centroid defuzzification.
Membership functions and rules come from what we measured on the car (no optimiser):
  - grip: the tyres slid above about 3.5-3.8 m/s^2 (23 Dec grip test) and the car's real sideways acceleration
    overshoots the plan by about 1.0-1.5 m/s^2 (GA-5: plan 2.0, peak 3.5), so a plan of 2.5 is at the grip;
  - error: GA-5's |xte| median 0.049, p90 0.111, p99 0.175, max 0.201 m; the 0.40 m line needs max <= 0.16 m;
  - localisation: AMCL std_xy while racing on 22 Dec median 0.05-0.06, p99 0.15-0.19 m; the driver stops at 0.20.
The scale is rate limited: down 2.0 per second, up 0.5 per second (slow down quickly, speed up gently).
Calibration (23 Dec, before any car run): replayed offline on GA-5's recorded ticks, a first version (localisation
'poor' from 0.12 m, look-ahead 1 s) slowed the car on 9 % of the ticks for AMCL std values the car had raced through
without trouble, and its demand input sat at the plan's a_lat 80 % of the time (this track has a bend within every
second); 'poor' now starts at the 22 Dec p99 (0.15 m) and concludes SLOW, and the look-ahead is 0.5 s (speed loop
lag about 0.3 s + the rate limiter).

  python3 fuzzy_speed.py --self-test
  python3 fuzzy_speed.py --table          # the rule surface for a few inputs
"""
import argparse
import sys

import numpy as np


def trap(x, a, b, c, d):
    """trapezoid membership: 0 below a, rising to 1 at b, 1 until c, falling to 0 at d (a == b or c == d: a step)"""
    x = np.asarray(x, dtype=float)
    up = np.ones_like(x) if b <= a else np.clip((x - a) / (b - a), 0.0, 1.0)
    down = np.ones_like(x) if d <= c else np.clip((d - x) / (d - c), 0.0, 1.0)
    return np.where((x < a) | (x > d), 0.0, np.minimum(up, down))


def tri(a, b, c):
    return (a, b, b, c)


# fuzzy sets: (a, b, c, d) trapezoids; inputs outside a universe are clipped to it
INPUTS = {
    'demand': dict(unit='m/s^2', universe=(0.0, 5.0), sets={
        'LOW': (0.0, 0.0, 1.0, 1.6),         # straights and gentle bends
        'MEDIUM': tri(1.0, 1.75, 2.5),
        'HIGH': (1.9, 2.5, 5.0, 5.0)}),      # + the 1.0-1.5 overshoot = at the grip (3.5-3.8)
    'error': dict(unit='m', universe=(0.0, 0.6), sets={
        'SMALL': (0.0, 0.0, 0.05, 0.10),     # GA-5 median 0.049
        'MEDIUM': tri(0.05, 0.11, 0.17),     # GA-5 p90 0.111
        'LARGE': (0.12, 0.18, 0.6, 0.6)}),   # GA-5 p99 0.175, max 0.201; 0.40 m line rule: max <= 0.16
    'loc': dict(unit='m', universe=(0.0, 0.3), sets={
        'GOOD': (0.0, 0.0, 0.07, 0.11),      # racing median 0.05-0.06
        'FAIR': tri(0.07, 0.12, 0.17),       # racing p90 about 0.12
        'POOR': (0.15, 0.19, 0.3, 0.3)}),    # racing p99 0.15-0.19; the driver stops at 0.20
}
OUTPUT = dict(name='scale', universe=(0.5, 1.1), sets={
    'VERY_SLOW': tri(0.5, 0.6, 0.7),
    'SLOW': tri(0.65, 0.75, 0.85),
    'MODERATE': tri(0.8, 0.9, 1.0),
    'NORMAL': tri(0.95, 1.0, 1.05),           # the planned speed
    'FAST': tri(1.0, 1.05, 1.1)})             # 5 % over the plan (never above v_max_mps: the driver caps it)

# rules: ([(input, set), ...] joined by AND, output set, why)
SPEED_RULES = [                                                           # scale from demand x error
    ([('demand', 'LOW'), ('error', 'SMALL')], 'FAST', 'calm straight: use the margin'),
    ([('demand', 'LOW'), ('error', 'MEDIUM')], 'NORMAL', 'straight, some error: hold the plan'),
    ([('demand', 'LOW'), ('error', 'LARGE')], 'MODERATE', 'straight, large error: let it recover'),
    ([('demand', 'MEDIUM'), ('error', 'SMALL')], 'NORMAL', 'bend, on the line: the plan'),
    ([('demand', 'MEDIUM'), ('error', 'MEDIUM')], 'NORMAL', 'bend, some error: the plan'),
    ([('demand', 'MEDIUM'), ('error', 'LARGE')], 'SLOW', 'bend, large error: slow down'),
    ([('demand', 'HIGH'), ('error', 'SMALL')], 'NORMAL', 'hard corner, on the line: the plan'),
    ([('demand', 'HIGH'), ('error', 'MEDIUM')], 'MODERATE', 'hard corner, error growing: ease off'),
    ([('demand', 'HIGH'), ('error', 'LARGE')], 'VERY_SLOW', 'hard corner, large error: at the grip'),
]
CEILING_RULES = [                                                         # ceiling from the localisation
    ([('loc', 'GOOD')], 'FAST', 'localisation good: no limit'),
    ([('loc', 'FAIR')], 'NORMAL', 'localisation only fair: no speeding up'),
    ([('loc', 'POOR')], 'SLOW', 'localisation poor: slow down before the 0.20 m stop'),
]
RULES = SPEED_RULES + CEILING_RULES
RATE_DOWN, RATE_UP = 2.0, 0.5      # scale per second
GRID = np.linspace(OUTPUT['universe'][0], OUTPUT['universe'][1], 601)
_OUT = {k: trap(GRID, *v) for k, v in OUTPUT['sets'].items()}


def fuzzify(name, x):
    spec = INPUTS[name]
    x = min(max(float(x), spec['universe'][0]), spec['universe'][1])
    return {k: float(trap(x, *v)) for k, v in spec['sets'].items()}


def mamdani(rules, mu):
    """rule strengths (min over the antecedents), clipped consequents joined by max, centroid"""
    w = np.array([min(mu[i][s] for i, s in ante) for ante, _, _ in rules])
    agg = np.zeros_like(GRID)
    for wr, (_, out, _) in zip(w, rules):
        if wr > 0.0:
            agg = np.maximum(agg, np.minimum(wr, _OUT[out]))
    tot = float(agg.sum())
    return (float((agg * GRID).sum() / tot) if tot > 0.0 else None), w, agg


def infer(demand, error, loc):
    """crisp inputs -> (scale, strengths of rules 1-12). Pure: no state."""
    mu = dict(demand=fuzzify('demand', demand), error=fuzzify('error', error), loc=fuzzify('loc', loc))
    s1, w1, _ = mamdani(SPEED_RULES, mu)
    s2, w2, _ = mamdani(CEILING_RULES, mu)
    return min(s1, s2), np.concatenate([w1, w2])


class FuzzySpeed:
    """the supervisor with its rate limiter; update(...) once per driver tick -> speed scale"""

    def __init__(self, rate_down=RATE_DOWN, rate_up=RATE_UP):
        self.rate_down, self.rate_up = rate_down, rate_up
        self.reset()

    def reset(self):
        self.scale, self.t, self.raw, self.w = 1.0, None, 1.0, None
        return self.scale

    def update(self, demand, error, loc, now):
        self.raw, self.w = infer(demand, error, loc)
        if self.t is None:
            self.scale = min(1.0, self.raw)       # first tick: never start above the plan
        else:
            dt = max(0.0, now - self.t)
            self.scale = min(self.scale + self.rate_up * dt, max(self.scale - self.rate_down * dt, self.raw))
        self.t = now
        return self.scale

    def top_rule(self):
        """1-based number of the strongest rule (None before the first update)"""
        if self.w is None or not np.any(self.w > 0):
            return None
        return int(np.argmax(self.w)) + 1


def self_test():
    # 1. no dead zones: both systems have a rule firing everywhere; the scale stays in [0.6, 1.05]
    lo_out, hi_out = 9.0, 0.0
    for d in np.linspace(0, 5, 26):
        for e in np.linspace(0, 0.6, 25):
            for s in np.linspace(0, 0.3, 16):
                sc, w = infer(d, e, s)
                assert w[:9].max() > 0.0 and w[9:].max() > 0.0, (d, e, s)
                lo_out, hi_out = min(lo_out, sc), max(hi_out, sc)
    assert 0.59 <= lo_out and hi_out <= 1.051, (lo_out, hi_out)

    # 2. more error, more demand or worse localisation never asks for more speed (min-max centroid leaves ripples of a
    #    few thousandths where two rules with the same conclusion hand over; allowed up to 0.005)
    ripple = [0.0]

    def falls(sc):
        ripple[0] = max([ripple[0]] + [b - a for a, b in zip(sc, sc[1:])])
        return all(b <= a + 0.005 for a, b in zip(sc, sc[1:]))
    for a in np.linspace(0, 5, 11):
        for b in np.linspace(0, 0.6, 13):
            assert falls([infer(a, b, s)[0] for s in np.linspace(0, 0.3, 61)]), ('loc', a, b)
        for s in np.linspace(0, 0.3, 7):
            assert falls([infer(a, e, s)[0] for e in np.linspace(0, 0.6, 61)]), ('error', a, s)
    for e in np.linspace(0, 0.6, 13):
        for s in np.linspace(0, 0.3, 7):
            assert falls([infer(d, e, s)[0] for d in np.linspace(0, 5, 101)]), ('demand', e, s)
    # 3. the cases the rules were written for
    calm, corner, bad, lost = infer(0.5, 0.02, 0.03)[0], infer(2.6, 0.03, 0.04)[0], infer(2.6, 0.25, 0.04)[0], \
        infer(1.0, 0.03, 0.22)[0]
    assert calm > 1.03 and abs(corner - 1.0) < 0.01 and bad < 0.65 and lost < 0.8, (calm, corner, bad, lost)
    # 4. rate limits: 1.0 -> 0.6 within 0.25 s; back up at 0.5 per second
    f = FuzzySpeed()
    f.update(2.6, 0.03, 0.04, 0.0)
    for i in range(1, 6):
        f.update(2.6, 0.3, 0.04, 0.05 * i)
    assert f.scale < 0.65, f.scale
    low = f.scale
    f.update(0.5, 0.02, 0.03, 0.30)
    assert f.raw > 1.03 and abs(f.scale - (low + RATE_UP * 0.05)) < 1e-9, (f.raw, f.scale)
    print('PASS fuzzy_speed (12 rules; scale %.3f-%.3f over the input space, one-way in every input (largest ripple '
          '%.4f); calm straight %.3f, hard corner on the line %.3f, hard corner 0.25 m off %.3f, AMCL std 0.22 m %.3f; '
          'rate limits %.1f down / %.1f up per s)' % (lo_out, hi_out, ripple[0], calm, corner, bad, lost, RATE_DOWN,
                                                     RATE_UP))


def table():
    print('scale for demand (rows, m/s^2) x |error| (columns, m); AMCL std 0.05 m')
    errs = (0.02, 0.06, 0.10, 0.14, 0.18, 0.25)
    print('        ' + ''.join('%7.2f' % e for e in errs))
    for d in (0.5, 1.0, 1.5, 2.0, 2.5, 3.0):
        print('%6.1f  ' % d + ''.join('%7.3f' % infer(d, e, 0.05)[0] for e in errs))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--self-test', action='store_true')
    ap.add_argument('--table', action='store_true')
    args = ap.parse_args()
    if args.self_test:
        self_test()
    if args.table:
        table()
    if not (args.self_test or args.table):
        ap.print_help()
    sys.exit(0)
