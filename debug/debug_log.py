"""Debug recording for follow_target.py (--debug): what the publishers
send, what the follower does, how the robot moves.

Helper module (not a script). One run = one folder
``<debug dir>/run_YYYYmmdd_HHMMSS/`` with:

    points.csv    every point received from the 2D and 3D publisher:
                  received values, point in the table frame of the
                  follower (centre of the table surface, z up), height above the
                  table, age (camera frame -> arrival) and whether it
                  was used or dropped (3D below --min-height-3d)
    attempts.csv  every point the follower tried: source, timings of
                  each step (IK, Ruckig, collision check, total),
                  result (sent / skip reason / too slow), trajectory
                  duration, start and target joint angles, the highest
                  planned joint speed, and the latency from the camera
                  frame to the motion start
    joints.csv    /joint_states (measured joint angles and speeds) next
                  to the commanded angles of the running Ruckig
                  trajectory at the same time; the difference = how
                  well the robot follows the plan
    summary.txt   written at the end (Ctrl+C): counts, skip reasons and
                  timing statistics (mean / median / p95 / max)

All times in the CSV files: ``t`` = seconds since the start of the run
(monotonic clock). Angles in deg, speeds in deg/s, positions in mm
in the table frame (centre of the table surface, z up) unless the column
name says otherwise.
"""

import csv
import math
import os
import time
from collections import Counter

import numpy as np

JOINTS = ["J1", "J2", "J3", "J4", "J5", "J6"]


def _f(x, nd=3):
    """Format a number for the CSV ('' for None / NaN)."""
    if x is None or (isinstance(x, float) and not math.isfinite(x)):
        return ""
    return f"{x:.{nd}f}"


def _stats(values):
    """Return 'mean / median / p95 / max (n)' of a list of numbers, or
    'no data'.

    """
    v = np.array([x for x in values if x is not None], dtype=float)
    if not len(v):
        return "no data"
    return (f"mean {v.mean():7.2f}  median {np.median(v):7.2f}  p95 {np.percentile(v, 95):7.2f}  "
            f"max {v.max():7.2f}   (n = {len(v)})")


class DebugLog:
    """Writes the CSV files of one run and the summary at the end."""

    def __init__(self, base_dir, args):
        """Create ``base_dir/run_<date>_<time>/``, open the CSV files
        and write the run settings.

        """
        self.dir = os.path.join(os.path.expanduser(base_dir), time.strftime("run_%Y%m%d_%H%M%S"))
        os.makedirs(self.dir, exist_ok=True)
        self.t0 = time.monotonic()
        self.files = []
        xyz = ["x_table_mm", "y_table_mm", "z_table_mm"]   # the follower's table frame (z = height above the table)
        self.points = self._open("points.csv", [
            "t", "source", "frame", "x_m", "y_m", "z_m", *xyz,
            "height_above_table_mm", "age_ms", "status"])
        self.attempts = self._open("attempts.csv", [
            "t", "source", *xyz, "lead_ms", "result",
            "ik_ms", "ruckig_ms", "check_ms", "total_ms", "traj_duration_s", "latency_frame_to_start_ms",
            "max_planned_speed_deg_s", "max_speed_joint", "max_speed_of_limit"]
            + [f"q0_{j}" for j in JOINTS] + [f"q_target_{j}" for j in JOINTS])
        self.joints = self._open("joints.csv", ["t"] + [f"q_{j}" for j in JOINTS] + [f"v_{j}" for j in JOINTS]
                                 + [f"q_cmd_{j}" for j in JOINTS])
        with open(os.path.join(self.dir, "settings.txt"), "w") as f:
            for k, v in sorted(vars(args).items()):
                f.write(f"{k} = {v}\n")
        # kept in memory for the summary
        self.n_points = Counter()
        self.results = Counter()
        self.timing = {"ik_ms": [], "ruckig_ms": [], "check_ms": [], "total_ms": [], "traj_duration_s": [],
                       "latency_frame_to_start_ms": [], "max_planned_speed_deg_s": []}
        print(f"debug: recording into {self.dir}")

    def _open(self, name, header):
        """Open one CSV file in the run folder, write its header and
        return the writer.

        """
        f = open(os.path.join(self.dir, name), "w", newline="")
        self.files.append(f)
        w = csv.writer(f)
        w.writerow(header)
        return w

    def t(self):
        """Seconds since the start of the run."""
        return time.monotonic() - self.t0

    def point(self, source, msg, table_mm, height_mm, age_s, status):
        """One received point (TargetPoints, m) with its position in the
        table frame (mm or None) and status.

        """
        p = msg.point
        w = table_mm if table_mm is not None else (None, None, None)
        self.points.writerow([_f(self.t()), source, msg.header.frame_id, _f(p.x, 4), _f(p.y, 4), _f(p.z, 4),
                              _f(w[0], 1), _f(w[1], 1), _f(w[2], 1), _f(height_mm, 1),
                              _f(None if age_s is None else age_s * 1000, 1), status])
        self.n_points[f"{source} {status}"] += 1

    def attempt(self, a):
        """One attempt of the follower (dict filled by try_point /
        handle_point).

        """
        q0 = a.get("q0")
        qt = a.get("q_target")
        self.attempts.writerow(
            [_f(a.get("t")), a.get("source", ""), _f(a.get("x"), 1), _f(a.get("y"), 1), _f(a.get("z"), 1),
             _f(a.get("lead_ms"), 1), a.get("result", ""), _f(a.get("ik_ms")), _f(a.get("ruckig_ms")),
             _f(a.get("check_ms")), _f(a.get("total_ms")), _f(a.get("traj_duration_s")),
             _f(a.get("latency_frame_to_start_ms"), 1), _f(a.get("max_planned_speed_deg_s"), 1),
             a.get("max_speed_joint", ""), _f(a.get("max_speed_of_limit"), 2)]
            + [_f(x, 2) for x in (np.degrees(q0) if q0 is not None else [None] * 6)]
            + [_f(x, 2) for x in (np.degrees(qt) if qt is not None else [None] * 6)])
        result = a.get("result", "")
        self.results["sent" if result == "sent" else result.split(":")[0].split(" at t")[0][:60]] += 1
        for k in self.timing:
            if a.get(k) is not None and (k not in ("traj_duration_s", "latency_frame_to_start_ms",
                                                    "max_planned_speed_deg_s") or result == "sent"):
                self.timing[k].append(a[k])

    def joint_state(self, q, v, q_cmd):
        """Measured joint angles / speeds (rad, rad/s; v may be None)
        and the commanded angles (rad or None).

        """
        self.joints.writerow([_f(self.t())] + [_f(x, 3) for x in np.degrees(q)]
                             + [_f(x, 2) for x in (np.degrees(v) if v is not None else [None] * 6)]
                             + [_f(x, 3) for x in (np.degrees(q_cmd) if q_cmd is not None else [None] * 6)])

    def close(self):
        """Write summary.txt, print it and close all files."""
        lines = [f"run folder: {self.dir}", f"duration: {self.t():.1f} s", "",
                 "points received (source status: count):"]
        lines += [f"  {k}: {v}" for k, v in sorted(self.n_points.items())] or ["  none"]
        lines += ["", "follower attempts (result: count):"]
        lines += [f"  {k}: {v}" for k, v in self.results.most_common()] or ["  none"]
        lines += ["", "timings of the follower per attempt [ms]:",
                  f"  IK                {_stats(self.timing['ik_ms'])}",
                  f"  Ruckig            {_stats(self.timing['ruckig_ms'])}",
                  f"  collision check   {_stats(self.timing['check_ms'])}",
                  f"  total             {_stats(self.timing['total_ms'])}",
                  "", "sent trajectories:",
                  f"  duration [s]                          {_stats(self.timing['traj_duration_s'])}",
                  f"  highest planned joint speed [deg/s]   {_stats(self.timing['max_planned_speed_deg_s'])}",
                  f"  camera frame -> motion start [ms]     {_stats(self.timing['latency_frame_to_start_ms'])}"]
        text = "\n".join(lines) + "\n"
        with open(os.path.join(self.dir, "summary.txt"), "w") as f:
            f.write(text)
        for f in self.files:
            f.close()
        print("\n" + text)
