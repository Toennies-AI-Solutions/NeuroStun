#!/usr/bin/env python3
"""Offline one-axis model of the follower's re-planning loop, to compare
planning designs and tune --servo-gain / --servo-ff without the robot.

No ROS, no IK: one axis (the camera aim point, m), limits about those
of the camera at --speed 0.3 (V, A, J below). Every 1/30 s a new 3D
point arrives, LAT s old, with POS_NOISE m noise; the follower
re-plans from its commanded state and only the start of each plan is
executed before the next point replaces it (as on the robot).
Uses CruisePath / ChainPath straight from ../ruckig/follow_target.py.

Designs:
  rest   move to rest at the estimated position (like the Kalman
         version / the follower without --target-velocity)
  goal   goal = position + v x (age + duration), ending with
         velocity v (overshoots; for comparison)
  servo  the current --target-velocity: velocity command
         ff x v + K x (position - commanded position)

Motions: "hand" (moves, stops, turns: like the hand-moved marten) and
"sine" (+-150 mm at 0.4 Hz). Printed: mean error, how far past the
turning points, camera path / marten path. The model reproduced
real runs (goal design: path 1.63x, 70-100 mm past turns; velocity
runs 1.25-1.53x) closely enough to rank designs and settings.

    uv run --project ~/NeuroStun python sim_servo_1axis.py
    ... sim_servo_1axis.py --gain 3 4 5 --ff 1 0.8 0.6
"""

import argparse
import os
import sys

import numpy as np
from ruckig import ControlInterface, InputParameter, Ruckig, Trajectory

V, A, J = 0.9, 4.5, 45.0     # m/s, m/s^2, m/s^3 (~camera limits at --speed 0.3)
LAT = 0.06                   # s, capture -> follower (measured ~40 ms + --lead 20 ms)
POS_NOISE = 0.0015           # m, noise of one 3D point
DT = 1 / 30                  # s between 3D points
HOLD = 0.15                  # s, SERVO_HOLD

src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "ruckig", "follow_target.py")).read()
ns = {"np": np}
exec(src[src.index("class CruisePath:"):src.index("def tilt_deg(")], ns)
CruisePath, ChainPath = ns["CruisePath"], ns["ChainPath"]


def rk(p, v, a, tv=None, target=None):
    """One-axis Ruckig: to rest at `target`, or to velocity `tv`."""
    inp = InputParameter(1)
    inp.current_position, inp.current_velocity, inp.current_acceleration = [p], [v], [a]
    inp.max_velocity, inp.max_acceleration, inp.max_jerk = [V], [A], [J]
    inp.target_velocity, inp.target_acceleration = [0.0 if tv is None else tv], [0.0]
    if target is None:
        inp.control_interface = ControlInterface.Velocity
    else:
        inp.target_position = [target]
    tr = Trajectory(1)
    Ruckig(1).calculate(inp, tr)
    return tr


def state(tr, t):
    """(position, velocity, acceleration) of `tr` at t."""
    s = tr.at_time(min(t, tr.duration))
    return tuple(float(np.ravel(x)[0]) for x in s[:3])


def motion(kind):
    """Marten position (m) as a function of time (s)."""
    if kind == "sine":
        return lambda t: 0.15 * np.sin(2 * np.pi * 0.4 * t)
    knots = [(0, 0), (1, 0.3), (2.2, 0.3), (2.5, 0), (3.3, 0), (3.6, -0.25), (5, -0.25), (5.3, 0.2),
             (6.5, 0.2), (6.8, 0), (8, 0)]                       # velocity (m/s) at times (s)

    def f(t):
        ts = np.arange(0, t, 0.005)
        return float(np.sum(np.interp(ts, *zip(*knots))) * 0.005)
    return f


def run(design, mf, K=3.0, ff=0.6, T=9.0, seed=0):
    """Simulate one design; (mean error mm, past turning points mm,
    path ratio).

    """
    rng = np.random.default_rng(seed)
    q = qd = qa = 0.0
    traj, t0, t, on, dur = None, 0.0, 0.0, False, 0.3
    hist, log = [], []
    while t < T:
        if traj is not None:
            q, qd, qa = state(traj, t - t0)
        hist.append((t - LAT, mf(t - LAT) + rng.normal(0, POS_NOISE)))
        if len(hist) >= 5:                                       # line fit over 5 points, as the follower
            h = np.array(hist[-5:])
            c = np.polyfit(h[:, 0] - h[-1, 0], h[:, 1], 1)
            vm, pm = c[0], c[1] + c[0] * LAT                     # velocity, position now
            on = abs(vm) >= (0.025 if on else 0.05)              # VEL_OFF / VEL_ON
        else:
            pm, vm = hist[-1][1], 0.0
        if on and design == "servo":
            cmd = float(np.clip(ff * vm + K * (pm - q), -0.8 * V, 0.8 * V))
            ramp = rk(q, qd, qa, tv=cmd)
            q1 = state(ramp, ramp.duration)[0]
            traj = ChainPath([ramp, CruisePath([q1], [cmd], HOLD), rk(q1 + cmd * HOLD, cmd, 0.0)])
            t0 = t
        elif on and design == "goal":
            vv = float(np.clip(vm, -0.8 * V, 0.8 * V))
            for _ in range(2):
                ahead = float(np.clip(vm * dur, -0.1, 0.1))
                tr = rk(q, qd, qa, tv=vv, target=pm + ahead)
                if abs(tr.duration - dur) < 0.05:
                    break
                dur = tr.duration
            dur = tr.duration
            traj = ChainPath([tr, rk(pm + ahead, vv, 0.0)])
            t0 = t
        elif abs(pm - q) > 0.005:                                # deadband 5 mm
            traj = rk(q, qd, qa, target=pm)
            t0 = t
        log.append((t, q, mf(t)))
        t += DT
    L = np.array(log)
    L = L[L[:, 0] > 1.0]
    x = L[:, 2]
    ov = []
    for i in range(10, len(x) - 10):
        w = x[i - 10:i + 11]
        for s in (1, -1):
            if s * x[i] == np.max(s * w) and s * x[i] - min(s * w[0], s * w[-1]) > 0.02:
                m = (L[:, 0] >= L[i, 0]) & (L[:, 0] <= L[i, 0] + 0.8)
                ov.append(np.max(s * (L[m, 1] - x[i])))
    path = np.sum(np.abs(np.diff(L[:, 1]))) / np.sum(np.abs(np.diff(x)))
    return np.mean(np.abs(L[:, 1] - x)) * 1000, np.median(ov) * 1000, path


def main():
    """Command line: compare the designs and a grid of gains / ff."""
    ap = argparse.ArgumentParser(description="one-axis model of the follower's re-planning loop")
    ap.add_argument("--gain", type=float, nargs="+", default=[3.0], help="servo gains K (1/s)")
    ap.add_argument("--ff", type=float, nargs="+", default=[0.6], help="servo feed-forward fractions")
    a = ap.parse_args()
    for mk in ("hand", "sine"):
        print(f"\nmotion {mk}: mean error / past turning points (mm) / camera path / marten path")
        cases = [("rest", None, None), ("goal", None, None)] + [("servo", k, f) for k in a.gain for f in a.ff]
        for design, k, f in cases:
            r = np.mean([run(design, motion(mk), K=k or 0, ff=f or 0, seed=s) for s in range(3)], axis=0)
            lab = design if design != "servo" else f"servo K {k:g} ff {f:g}"
            print(f"  {lab:20} {r[0]:5.1f} / {r[1]:5.1f} / {r[2]:.2f}x")


if __name__ == "__main__":
    sys.exit(main())
