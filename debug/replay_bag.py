"""Replay the 3D points of a recorded bag through the Kalman filter
(../ruckig_kalman/kalman.py) and check how well it predicts, offline (no robot).

For every 3D point the filter is updated (capture time = header.stamp)
and asked where the marten will be `h` s later; that is compared with
where the 3D camera actually saw it then (measured points, linearly
interpolated), and with simply holding the last point (what the
follower does today). Errors in x-y (mm), for all points and for the
moving ones only (marten moved more than MOVING_MM within h).

The measured points are noisy themselves, so even a perfect prediction
has an error of about the measurement noise.

Points as in the follower: table frame (wbase -> table from the bag's
/tf_static), points less than MIN_HEIGHT_MM above the table dropped.
Writes kalman_replay.png (x, y over time and the error) into the bag
folder.

Run (ROS sourced):
    cd ~/NeuroStun/debug
    uv run --project ~/NeuroStun python replay_bag.py logs/bag_<date>_<time>
    uv run --project ~/NeuroStun python replay_bag.py BAG --sigma-acc 500 2000 8000
    uv run --project ~/NeuroStun python replay_bag.py BAG --horizons 0.1 0.2 --gate 0

Usage:
    replay_bag.py BAG [--sigma-acc MM_S2 ...] [--sigma-meas XY Z]
                  [--gate D2] [--horizons S ...]
Several --sigma-acc: one table each (to tune it), the plot for the
first.
"""

import argparse
import os
import sys

import numpy as np
import rosbag2_py
import tf2_ros
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "ruckig_kalman"))
from kalman import GATE, MAX_GAP, SIGMA_ACC, SIGMA_MEAS, KalmanCV  # noqa: E402

TOPIC_3D = "/target_point_3d"
TABLE = "table"            # frame of the follower: table surface centre
MIN_HEIGHT_MM = 30.0       # as --min-height-3d of the follower
MOVING_MM = 20.0           # x-y, within h: counts as moving
HORIZONS = (0.05, 0.1, 0.2, 0.3)   # s ahead


def quat_matrix(tf):
    """4x4 matrix of a geometry_msgs/Transform."""
    q, t = tf.rotation, tf.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    M = np.eye(4)
    M[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w),
                  2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z),
                  2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w),
                  1 - 2 * (x * x + y * y)]]
    M[:3, 3] = [t.x, t.y, t.z]
    return M


def read_points(bag):
    """3D points of the bag in the table frame.

    bag
        bag folder (mcap)

    return
        array (N, 5): capture time (s), x, y, z (mm, table), latency
        (s, bag receive time - capture time); sorted by capture time

    """
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    raw, buf = [], tf2_ros.Buffer()
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic == TOPIC_3D:
            m = deserialize_message(data, get_message(types[topic]))
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            raw.append((st, m.header.frame_id or "wbase",
                        (m.point.x, m.point.y, m.point.z), t_ns * 1e-9 - st))
        elif topic == "/tf_static":
            m = deserialize_message(data, get_message(types[topic]))
            for ts in m.transforms:
                buf.set_transform_static(ts, "bag")
    T = {}
    rows = []
    for st, frame, xyz, lat in raw:
        if frame not in T:
            T[frame] = np.eye(4) if frame == TABLE else quat_matrix(
                buf.lookup_transform(TABLE, frame, Time()).transform)
        p = (T[frame] @ [*xyz, 1.0])[:3] * 1000.0
        if p[2] >= MIN_HEIGHT_MM:
            rows.append([st, *p, lat])
    rows = np.array(rows).reshape(-1, 5)
    return rows[np.argsort(rows[:, 0])]


def truth_at(t, pts, seg, T):
    """Measured x-y (mm) at time T, linearly interpolated, or None.

    t, pts, seg
        capture times, x-y (N, 2) and segment number of the points (a
        new segment after a gap > MAX_GAP)
    T
        time in s

    return
        x-y at T if T lies between two points of one segment

    """
    j = np.searchsorted(t, T)
    if j == 0 or j >= len(t) or seg[j - 1] != seg[j]:
        return None
    a = (T - t[j - 1]) / (t[j] - t[j - 1])
    return pts[j - 1] + a * (pts[j] - pts[j - 1])


def replay(data, sigma_acc, sigma_meas, gate, horizons):
    """Run the filter over the points and collect the errors.

    data
        array from read_points()
    sigma_acc, sigma_meas, gate
        filter parameters (see kalman.py)
    horizons
        s ahead to predict

    return
        dict: "filtered" (N, 3), "status" (N), "err" {h: (N, 2)
        array of x-y errors kalman, hold; nan where no truth},
        "pred" {h: (N, 3)}, "resets", "rejects"

    """
    t, P = data[:, 0], data[:, 1:4]
    seg = np.concatenate([[0], np.cumsum(np.diff(t) > MAX_GAP)])
    kf = KalmanCV(sigma_meas, sigma_acc, gate)
    filtered = np.zeros((len(t), 3))
    status = []
    err = {h: np.full((len(t), 2), np.nan) for h in horizons}
    pred = {h: np.full((len(t), 3), np.nan) for h in horizons}
    for i in range(len(t)):
        status.append(kf.update(P[i], t[i]))
        filtered[i] = kf.predict_at(t[i])
        for h in horizons:
            pred[h][i] = kf.predict_at(t[i] + h)
            true = truth_at(t, P[:, :2], seg, t[i] + h)
            if true is None or seg[np.searchsorted(t, t[i] + h)] != seg[i]:
                continue
            err[h][i] = (np.hypot(*(pred[h][i][:2] - true)),
                         np.hypot(*(P[i, :2] - true)))
    return {"filtered": filtered, "status": np.array(status), "err": err,
            "pred": pred, "resets": kf.n_reset, "rejects": kf.n_reject}


def print_table(res, sigma_acc):
    """Print the error statistics per horizon for one sigma_acc."""
    print(f"\nsigma_acc {sigma_acc:.0f} mm/s^2: {res['resets']} resets, "
          f"{res['rejects']} points rejected")
    print("  h (ms)   points        kalman  med / 95% / rms    "
          "hold last  med / 95% / rms   (x-y error, mm)")
    for h, e in res["err"].items():
        for name, rows in (("all", e), ("moving", e[e[:, 1] > MOVING_MM])):
            rows = rows[~np.isnan(rows[:, 0])]
            if not len(rows):
                print(f"  {h * 1000:6.0f}   {name:6} no points")
                continue
            st = [(np.median(c), np.percentile(c, 95),
                   np.sqrt(np.mean(c ** 2))) for c in rows.T]
            print(f"  {h * 1000:6.0f}   {name:6} {len(rows):6d}   "
                  + "   ".join(f"{a:7.1f} {b:7.1f} {c:7.1f}"
                               for a, b, c in st))


def plot(data, res, h, path):
    """x, y over time (measured, filtered, predicted h s ahead) and the
    x-y error of the prediction vs. holding the last point.

    """
    t = data[:, 0] - data[0, 0]
    fig, ax = plt.subplots(3, 1, figsize=(14, 9), sharex=True)
    for k, name in ((0, "x"), (1, "y")):
        ax[k].plot(t, data[:, 1 + k], ".", ms=3, color="#8a8a85",
                   label="measured 3D")
        ax[k].plot(t, res["filtered"][:, k], color="#2a78d6", lw=1.2,
                   label="kalman")
        ax[k].plot(t + h, res["pred"][h][:, k], color="#eb6834", lw=1,
                   label=f"kalman predicted {h * 1000:.0f} ms ahead "
                         "(drawn at its target time)")
        ax[k].set_ylabel(f"{name} table (mm)")
    rej = res["status"] == "reject"
    ax[0].plot(t[rej], data[rej, 1], "x", color="#990f3d", label="rejected")
    ax[0].legend(loc="upper right", fontsize=8)
    e = res["err"][h]
    ax[2].plot(t, e[:, 1], color="#8a8a85", lw=1, label="hold last point")
    ax[2].plot(t, e[:, 0], color="#eb6834", lw=1, label="kalman")
    ax[2].set_ylabel(f"x-y error at +{h * 1000:.0f} ms (mm)")
    ax[2].set_xlabel("time (s, capture time)")
    ax[2].legend(loc="upper right", fontsize=8)
    for a in ax:
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    print(f"\nplot: {path}")


def main():
    """Command line: read the bag, replay, print the tables, plot."""
    parser = argparse.ArgumentParser(
        description="Kalman filter replay of the 3D points of a bag")
    parser.add_argument("bag", help="bag folder (debug/logs/bag_...)")
    parser.add_argument("--sigma-acc", type=float, nargs="+",
                        default=[SIGMA_ACC], metavar="MM_S2",
                        help="process noise, mm/s^2; several: one table "
                             f"each (default {SIGMA_ACC:.0f})")
    parser.add_argument("--sigma-meas", type=float, nargs=2,
                        default=list(SIGMA_MEAS), metavar=("XY", "Z"),
                        help="measurement noise, mm (default "
                             f"{SIGMA_MEAS[0]:g} {SIGMA_MEAS[1]:g})")
    parser.add_argument("--gate", type=float, default=GATE,
                        help=f"outlier gate, Mahalanobis^2 (default "
                             f"{GATE:g}; 0 = off)")
    parser.add_argument("--horizons", type=float, nargs="+",
                        default=list(HORIZONS), metavar="S",
                        help="s ahead to predict (default "
                             + " ".join(f"{h:g}" for h in HORIZONS)
                             + "); the plot uses the last")
    args = parser.parse_args()

    data = read_points(args.bag)
    if len(data) < 2:
        print(f"only {len(data)} 3D points in {args.bag}")
        return
    dt = np.diff(data[:, 0])
    print(f"{len(data)} 3D points over {data[-1, 0] - data[0, 0]:.1f} s, "
          f"median {1.0 / np.median(dt):.1f} Hz, "
          f"{int(np.sum(dt > MAX_GAP))} gaps > {MAX_GAP:g} s; "
          f"latency capture -> bag median {np.median(data[:, 4]) * 1000:.0f}"
          f" ms")
    results = [replay(data, s, args.sigma_meas, args.gate, args.horizons)
               for s in args.sigma_acc]
    for s, res in zip(args.sigma_acc, results):
        print_table(res, s)
    plot(data, results[0], args.horizons[-1],
         os.path.join(args.bag, "kalman_replay.png"))


if __name__ == "__main__":
    main()
