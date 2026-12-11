#!/usr/bin/env python3
"""Tracking metrics of one follower run from its rosbag: how well the
camera follows the marten (lag, error, overshoot, swinging).

Used for the follower comparisons (--target-velocity, Kalman, lead). One bag can hold several
follower runs: give the time window of one (local clock time, from the
log file name / its first and last status line).

    source /opt/ros/jazzy/setup.bash && \
        source ~/ws_fanuc/install/setup.bash
    uv run --project ~/NeuroStun python tracking_metrics.py \
        ~/NeuroStun/debug/logs/bag_<date>_<time> \
        --from 17:37:48 --to 17:39:30 [--name SERVO-1]

"Truth" = the 3D points (table frame, >= 30 mm above the table, like
the follower), lightly smoothed (3 points). "Camera aim" = where the
optical axis of the 3D camera meets the marten's height, from the
measured joint states (FK + the camera calibration of
kinematics/inverse_kinematics_wall.py). Both in mm, table frame.

Printed per run:
  lag          shift (ms) of the marten track that best matches the
               camera (moving > 50 mm/s)
  error        |camera aim - marten| by marten speed (median, p95)
  path         camera path length / marten path length (> 1 = extra
               motion, swinging)
  turns        camera past the marten's turning points (x and y
               separately, prominence > 30 mm), mm; < 0 = never reached
  hard stops   camera past the stop point after a fast move (> 250
               mm/s, then < 60 mm/s for 0.4 s), mm
  along/across camera error along / across the marten's direction of
               motion after removing the lag (moving > 80 mm/s): along
               = surging ahead / falling back, across = sideways
"""

import argparse
import datetime as dt
import os
import sys

import numpy as np
import rosbag2_py
import tf2_ros
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message

sys.path.insert(0, os.path.expanduser("~/NeuroStun/kinematics"))
import inverse_kinematics_wall as ik                                   # noqa: E402

JOINTS = ["J1", "J2", "J3", "J4", "J5", "J6"]
MIN_H = 30.0          # mm above the table, as --min-height-3d
MAX_GAP = 0.3         # s, a longer gap between 3D points starts a new segment


def quat_matrix(tf):
    """4x4 matrix of a geometry_msgs/Transform."""
    q, t = tf.rotation, tf.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    M = np.eye(4)
    M[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    M[:3, 3] = [t.x, t.y, t.z]
    return M


def read_bag(bag, t0, t1):
    """3D points (capture time s, x, y, z mm table) and joint states
    (time s, 6 angles rad) between t0 and t1 (epoch s); base_link ->
    table (4x4, m).

    """
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    pts, js, buf = [], [], tf2_ros.Buffer()
    while r.has_next():
        topic, data, tn = r.read_next()
        t = tn * 1e-9
        if topic == "/target_point_3d":
            m = deserialize_message(data, get_message(types[topic]))
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if t0 <= st < t1:
                pts.append((m.header.frame_id or "wbase", st, (m.point.x, m.point.y, m.point.z)))
        elif topic == "/joint_states" and t0 - 1 <= t < t1 + 1:
            m = deserialize_message(data, get_message(types[topic]))
            d = dict(zip(m.name, m.position))
            if all(j in d for j in JOINTS):
                js.append([t] + [d[j] for j in JOINTS])
        elif topic == "/tf_static":
            for ts in deserialize_message(data, get_message(types[topic])).transforms:
                buf.set_transform_static(ts, "bag")
    T = {}
    rows = []
    for frame, st, xyz in pts:
        if frame not in T:
            T[frame] = np.eye(4) if frame == "table" else quat_matrix(
                buf.lookup_transform("table", frame, Time()).transform)
        p = (T[frame] @ [*xyz, 1.0])[:3] * 1000.0
        if p[2] >= MIN_H:
            rows.append([st, *p])
    P = np.array(rows).reshape(-1, 4)
    T_tb = quat_matrix(buf.lookup_transform("table", "base_link", Time()).transform)
    return P[np.argsort(P[:, 0])], np.array(js), T_tb


def prepare(P, js, T_tb):
    """Run dict: times t, raw xy, smoothed xy sm, marten speed v
    (mm/s), segment ids seg, height z, camera aim xy aim, error err.

    """
    t, xy, z = P[:, 0], P[:, 1:3], P[:, 3]
    seg = np.concatenate([[0], np.cumsum(np.diff(t) > MAX_GAP)])
    sm = xy.copy()
    for i in range(len(t)):
        idx = [j for j in (i - 1, i, i + 1) if 0 <= j < len(t) and seg[j] == seg[i]]
        sm[i] = xy[idx].mean(0)
    v = np.zeros(len(t))
    for i in range(len(t)):
        a, b = max(i - 3, 0), min(i + 3, len(t) - 1)
        while seg[a] != seg[i]:
            a += 1
        while seg[b] != seg[i]:
            b -= 1
        if b > a:
            v[i] = np.hypot(*(sm[b] - sm[a])) / (t[b] - t[a])
    aim = []
    for ti, zi in zip(t, z):
        q = [np.interp(ti, js[:, 0], js[:, 1 + k]) for k in range(6)]
        p, R = ik.fk(q)
        C = T_tb @ ik.homog(R, p) @ ik.T_FL_CAM
        c, ax = C[:3, 3] * 1000.0, C[:3, 2]
        aim.append((c + (zi - c[2]) / ax[2] * ax)[:2])
    aim = np.array(aim)
    return dict(t=t, xy=xy, sm=sm, v=v, seg=seg, z=z, aim=aim, err=np.hypot(*(aim - sm).T))


def truth_xy(R, T):
    """Smoothed marten xy at time T (interpolated, same segment) or None."""
    t = R["t"]
    j = np.searchsorted(t, T)
    if j == 0 or j >= len(t) or R["seg"][j - 1] != R["seg"][j]:
        return None
    a = (T - t[j - 1]) / (t[j] - t[j - 1])
    return R["sm"][j - 1] + a * (R["sm"][j] - R["sm"][j - 1])


def lag(R):
    """(lag s, residual mean error mm) for moving points (> 50 mm/s)."""
    mv = np.where(R["v"] > 50)[0]
    best = None
    for tau in np.arange(-0.3, 0.8, 0.01):
        e = [np.hypot(*(R["aim"][i] - tx)) for i in mv if (tx := truth_xy(R, R["t"][i] - tau)) is not None]
        if len(e) > 20 and (best is None or np.mean(e) < best[1]):
            best = (tau, float(np.mean(e)))
    return best


def turns(R):
    """Camera past the marten's turning points (x, y separately), mm."""
    t, sm, aim, seg = R["t"], R["sm"], R["aim"], R["seg"]
    ov = []
    for ax in (0, 1):
        s = sm[:, ax]
        for i in range(15, len(t) - 15):
            if seg[i - 15] != seg[i + 15]:
                continue
            w = s[i - 15:i + 16]
            for sign in (1, -1):
                if sign * s[i] == np.max(sign * w) and sign * s[i] - min(sign * w[0], sign * w[-1]) > 30:
                    m = (t >= t[i]) & (t <= t[i] + 0.8) & (seg == seg[i])
                    ov.append(np.max(sign * (aim[m, ax] - s[i])))
    return np.array(ov)


def hard_stops(R):
    """Camera past the stop point after a fast move, mm."""
    t, sm, v, seg, aim = R["t"], R["sm"], R["v"], R["seg"], R["aim"]
    res, last = [], -9.0
    for i in range(10, len(t) - 12):
        if t[i] - last < 1.0 or v[i] >= 40 or seg[i] != seg[i + 12] or not np.all(v[i:i + 12] < 60):
            continue
        b = (t >= t[i] - 0.5) & (t < t[i]) & (seg == seg[i])
        if not b.any() or v[b].max() < 250:
            continue
        d = sm[i] - sm[np.where(b)[0][0]]
        n = np.hypot(*d)
        if n < 50:
            continue
        w = (t >= t[i]) & (t <= t[i] + 1.0)
        res.append(np.max((aim[w] - sm[i]) @ (d / n)))
        last = t[i]
    return np.array(res)


def along_across(R, lag_s):
    """|error| along / across the direction of motion (> 80 mm/s)."""
    t, sm, seg, v = R["t"], R["sm"], R["seg"], R["v"]
    al, ac = [], []
    for i in range(3, len(t) - 3):
        if v[i] < 80 or seg[i - 3] != seg[i + 3]:
            continue
        d = sm[i + 3] - sm[i - 3]
        d /= np.hypot(*d)
        tx = truth_xy(R, t[i] - lag_s)
        if tx is None:
            continue
        e = R["aim"][i] - tx
        al.append(abs(e @ d))
        ac.append(abs(e @ np.array([-d[1], d[0]])))
    return np.array(al), np.array(ac)


def stat(a, fmt="{:.0f}"):
    """median / p90 / max of `a`, or '-'."""
    if not len(a):
        return "-"
    return " / ".join(fmt.format(x) for x in (np.median(a), np.percentile(a, 90), np.max(a))) + f"  (n {len(a)})"


def main():
    """Command line: read the window of the bag, print the metrics."""
    ap = argparse.ArgumentParser(description="tracking metrics of one follower run")
    ap.add_argument("bag")
    ap.add_argument("--from", dest="t0", required=True, help="local clock time HH:MM:SS")
    ap.add_argument("--to", dest="t1", required=True, help="local clock time HH:MM:SS")
    ap.add_argument("--date", help="YYYYMMDD (default: from the bag name)")
    ap.add_argument("--name", default="run")
    a = ap.parse_args()
    date = a.date or os.path.basename(a.bag.rstrip("/")).split("_")[1]
    day = dt.datetime.strptime(date, "%Y%m%d")
    ts = [day.replace(**dict(zip(("hour", "minute", "second"), map(int, h.split(":"))))).timestamp()
          for h in (a.t0, a.t1)]
    R = prepare(*read_bag(a.bag, *ts))
    v, e = R["v"], R["err"]
    ok = np.diff(R["seg"]) == 0
    moving = np.sum(np.diff(R["t"])[(v[1:] > 20) & ok])
    tau, _ = lag(R)
    path = np.sum(np.hypot(*np.diff(R["aim"], axis=0).T)[ok]) / np.sum(np.hypot(*np.diff(R["sm"], axis=0).T)[ok])
    al, ac = along_across(R, tau)
    print(f"{a.name}: {len(R['t'])} 3D points, {R['t'][-1] - R['t'][0]:.0f} s, moving {moving:.0f} s, "
          f"marten speed p95 {np.percentile(v, 95):.0f} mm/s")
    print(f"  lag                  {tau * 1000:.0f} ms")
    for lo, hi, lab in ((0, 20, "still"), (20, 100, "slow 20-100"), (100, 200, "medium 100-200"),
                        (200, 1e9, "fast > 200")):
        m = (v >= lo) & (v < hi)
        if m.sum() >= 10:
            print(f"  error {lab:15} median {np.median(e[m]):5.1f}  p95 {np.percentile(e[m], 95):5.1f} mm  (n {m.sum()})")
    print(f"  path                 {path:.2f} x the marten's")
    print(f"  turns (mm)           {stat(turns(R))}   median / p90 / max")
    print(f"  hard stops (mm)      {stat(hard_stops(R))}")
    print(f"  along (mm)           {stat(al, '{:.1f}')}")
    print(f"  across (mm)          {stat(ac, '{:.1f}')}")


if __name__ == "__main__":
    main()
