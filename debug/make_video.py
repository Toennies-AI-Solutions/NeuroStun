"""Replay video of a follow_target run from its rosbag: x-y top view +
speed, acceleration and jerk of the camera.

Speed / acceleration / jerk are those of the camera in the x-y plane
of the table frame (centre of the table surface, z up, like the
follower), from the trajectories Ruckig planned
(/joint_trajectory_controller/joint_trajectory -> forward kinematics);
the measured speed (from /joint_states) is drawn on top for comparison.
Real time, 10 fps by default. Target points are converted from their
frame (wbase from the publishers) into the table frame with the fixed
transforms in the bag's /tf_static.

    source /opt/ros/jazzy/setup.bash && \
        source ~/ws_fanuc/install/setup.bash
    uv run --project ~/NeuroStun python ~/NeuroStun/debug/make_video.py \
        ~/NeuroStun/debug/logs/bag_<date>_<time> [--speed 1] [--fps 10]

With the GUI recordings of the publishers (started with --record-gui),
the camera images with the inference are shown under the replay,
synchronised by their frame times. They are found automatically in the
folder of the bag (gui_2d_*.mp4 / gui_3d_*.mp4 whose time overlaps the
bag), or given with --gui2d / --gui3d; --no-gui turns it off.

--joints: the right column shows the six measured joint angles with
their limits and the follower's 10 deg margin instead of the camera
speed / acceleration / jerk (video replay_x<speed>[_gui]_joints.mp4).
"""
import csv
import glob
import argparse
import os
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
import tf2_ros
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FFMpegWriter
from matplotlib.patches import Rectangle
import cv2

sys.path.insert(0, os.path.expanduser("~/NeuroStun/kinematics"))
import inverse_kinematics_wall as ik

ap = argparse.ArgumentParser()
ap.add_argument("bag")
ap.add_argument("--speed", type=float, default=1.0, help="playback speed (1 = real time)")
ap.add_argument("--fps", type=int, default=10)
ap.add_argument("--min-height-3d", type=float, default=0.03, help="m, as in follow_target.py")
ap.add_argument("--three-d-timeout", type=float, default=1.0, help="s, as in follow_target.py")
ap.add_argument("--gui2d", help="gui_2d_*.mp4 of ids_2d_target_pub.py --record-gui (default: found automatically)")
ap.add_argument("--gui3d", help="gui_3d_*.mp4 of ids_3d_target_pub.py --record-gui (default: found automatically)")
ap.add_argument("--no-gui", action="store_true", help="replay only, without the camera GUIs")
ap.add_argument("--joints", action="store_true",
                help="right column: the six measured joint angles with their limits (instead of camera speed, "
                     "acceleration and jerk); video replay_x<speed>[_gui]_joints.mp4")
ap.add_argument("--table-size", type=float, nargs=2, default=[2.3, 2.0], metavar=("X", "Y"),
                help="m, table drawn in the top view (default 2.3 2.0, as in the wall description)")
args = ap.parse_args()

TABLE = "table"                                        # frame of the follower: table surface centre, z up
JOINTS = ["J1", "J2", "J3", "J4", "J5", "J6"]
VMAX = np.radians([450, 380, 520, 550, 545, 1000]) * 0.1
C2D, C3D, CCAM, CINK, CMUTED, CGRID = "#2a78d6", "#eb6834", "#1baf7a", "#2b2b29", "#8a8a85", "#e4e3de"

# ---------------------------------------------------------------- read the bag
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
pts = {"2d": [], "3d": []}
js_t, js_q, statics, traj_t, trajs = [], [], [], [], []
while r.has_next():
    topic, data, t_ns = r.read_next()
    t = t_ns * 1e-9
    if topic in ("/target_point_2d", "/target_point_3d"):
        m = deserialize_message(data, get_message(types[topic]))
        pts["2d" if topic.endswith("2d") else "3d"].append((t, m.header.frame_id or "wbase",
                                                            (m.point.x, m.point.y, m.point.z)))
    elif topic == "/joint_states":
        m = deserialize_message(data, get_message(types[topic]))
        d = dict(zip(m.name, m.position))
        if all(j in d for j in JOINTS):
            js_t.append(t)
            js_q.append([d[j] for j in JOINTS])
    elif topic == "/joint_trajectory_controller/joint_trajectory":
        traj_t.append(t)
        m = deserialize_message(data, get_message(types[topic]))
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        idx = [m.joint_names.index(j) for j in JOINTS]
        trajs.append((st, [(p.time_from_start.sec + p.time_from_start.nanosec * 1e-9,
                            [p.positions[i] for i in idx]) for p in m.points]))
    elif topic == "/tf_static":
        statics.append(deserialize_message(data, get_message(types[topic])))

if not js_t or not any(points for _, points in trajs):
    sys.exit(f"make_video: no /joint_states or no /joint_trajectory_controller/joint_trajectory in {args.bag}")
t0 = js_t[0]
t_end = js_t[-1]
buf = tf2_ros.Buffer()
for m in statics:
    for ts in m.transforms:
        buf.set_transform_static(ts, "bag")


def to_table(frame):
    """4x4 transform frame -> table from the bag's /tf_static."""
    tf = buf.lookup_transform(TABLE, frame, Time()).transform
    q, t = tf.rotation, tf.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    M = np.eye(4)
    M[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    M[:3, 3] = [t.x, t.y, t.z]
    return M


# target points -> table frame (rows: t, x, y, z); points in frames without a fixed transform are left out
T_to, P, skipped = {}, {}, 0
for k, v in pts.items():
    rows = []
    for t, frame, xyz in v:
        if frame not in T_to:
            try:
                T_to[frame] = np.eye(4) if frame == TABLE else to_table(frame)
            except tf2_ros.TransformException:
                T_to[frame] = None
        if T_to[frame] is None:
            skipped += 1
            continue
        rows.append([t - t0, *(T_to[frame] @ [*xyz, 1.0])[:3]])
    P[k] = np.array(rows) if rows else np.zeros((0, 4))
if skipped:
    print(f"{skipped} target points in frames without a fixed transform to {TABLE} left out: "
          f"{[f for f, T in T_to.items() if T is None]}")
js_t = np.array(js_t) - t0
js_q = np.array(js_q)
traj_t = np.array(traj_t) - t0

tr = buf.lookup_transform("flange", "camera_optical", Time()).transform.translation
t_fc = np.array([tr.x, tr.y, tr.z])
T_tb = to_table("base_link")                           # base_link -> table (wall mounting)
base_xy = T_tb[:2, 3]                                  # robot base (mounting plate) on the wall, seen from above
wbase_xy = to_table("wbase")[:2, 3]                    # wbase origin (on the J1 axis, 330 mm from the plate)


def cam_table(q):
    """Camera (camera_optical) position in the table frame for joint angles q."""
    p, R = ik.fk(q)
    return (T_tb @ [*(p + R @ t_fc), 1.0])[:3]


step = 10                                              # 500 Hz -> 50 Hz
cam_t = js_t[::step]
cam = []
for q in js_q[::step]:
    cam.append(cam_table(q))
cam = np.array(cam)
# camera x-y of the commanded (Ruckig) motion: each trajectory runs until the next one starts
cmd_t, cmd_q = [], []
trajs.sort(key=lambda x: x[0])
for n, (st, points) in enumerate(trajs):
    end = trajs[n + 1][0] if n + 1 < len(trajs) else np.inf
    for tfs, q in points:
        if st + tfs < end:
            cmd_t.append(st + tfs - t0)
            cmd_q.append(q)
cmd_t, cmd_q = np.array(cmd_t), np.array(cmd_q)
order = np.argsort(cmd_t)
cmd_t, cmd_q = cmd_t[order], cmd_q[order]
DT = 0.01
grid = np.arange(cmd_t[0], cmd_t[-1], DT)
gq = np.column_stack([np.interp(grid, cmd_t, cmd_q[:, j]) for j in range(6)])
gxy = []
for q in gq:
    gxy.append(cam_table(q)[:2])
gxy = np.array(gxy)
# idle gaps (no trajectory running): hold still
running = np.zeros(len(grid), bool)
for n, (st, points) in enumerate(trajs):
    a, b = st - t0, st - t0 + points[-1][0]
    running[(grid >= a) & (grid <= b)] = True


def smooth(x, n=5):
    """Moving average over n samples (numerical derivatives of sampled
    positions are noisy).

    """
    return np.convolve(x, np.ones(n) / n, mode="same")


vel = np.gradient(gxy, DT, axis=0)
v_cmd = smooth(np.linalg.norm(vel, axis=1))
acc = np.gradient(np.column_stack([smooth(vel[:, 0]), smooth(vel[:, 1])]), DT, axis=0)
a_cmd = smooth(np.linalg.norm(acc, axis=1))
jrk = np.gradient(np.column_stack([smooth(acc[:, 0]), smooth(acc[:, 1])]), DT, axis=0)
j_cmd = smooth(np.linalg.norm(jrk, axis=1))
for arr in (v_cmd, a_cmd, j_cmd):
    arr[~running] = 0.0
# measured camera x-y speed (50 Hz camera positions)
v_meas = smooth(np.linalg.norm(np.gradient(cam[:, :2], cam_t, axis=0), axis=1), 3)
print(f"planned camera x-y: speed max {v_cmd.max():.2f} m/s, p95 {np.percentile(v_cmd[running], 95):.2f}; "
      f"acceleration max {a_cmd.max():.2f} m/s^2, p95 {np.percentile(a_cmd[running], 95):.2f}; "
      f"jerk max {j_cmd.max():.1f} m/s^3, p95 {np.percentile(j_cmd[running], 95):.1f}")
ok3 = P["3d"][:, 3] >= args.min_height_3d             # 3D points the follower would use (z = height above table)

# ---------------------------------------------------------------- camera GUI recordings


class GuiStream:
    """Frames of a --record-gui MP4, read in time order; frame(t)
    returns the newest frame at bag time t (RGB)."""

    def __init__(self, path):
        with open(path[:-4] + ".csv") as f:
            self.times = np.array([float(r["wall_time_s"]) for r in csv.DictReader(f)]) - t0
        self.cap = cv2.VideoCapture(path)
        self.i = -1
        self.img = None
        self.name = os.path.basename(path)

    def frame(self, t):
        while self.i + 1 < len(self.times) and self.times[self.i + 1] <= t:
            ok, img = self.cap.read()
            if not ok:
                break
            self.i += 1
            self.img = img
        if self.img is None or t - self.times[max(self.i, 0)] > 2.0:   # nothing (yet / any more)
            return None
        return cv2.cvtColor(self.img, cv2.COLOR_BGR2RGB)


def find_gui(given, name):
    """The GUI recording to use: --gui2d/--gui3d, else the one in the
    bag's folder that overlaps the bag in time.

    """
    if args.no_gui:
        return None
    if given:
        return GuiStream(os.path.expanduser(given))
    folder = os.path.dirname(os.path.abspath(args.bag.rstrip("/")))
    best = None
    for path in sorted(glob.glob(os.path.join(folder, f"gui_{name}_*.mp4"))):
        try:
            with open(path[:-4] + ".csv") as f:
                ts = [float(r["wall_time_s"]) - t0 for r in csv.DictReader(f)]
        except (OSError, KeyError, ValueError):
            continue
        overlap = min(ts[-1], t_end - t0) - max(ts[0], 0.0) if ts else -1     # both relative to the bag start
        if overlap > 0 and (best is None or overlap > best[0]):
            best = (overlap, path)
    return GuiStream(best[1]) if best else None


gui2d, gui3d = find_gui(args.gui2d, "2d"), find_gui(args.gui3d, "3d")
for g, n in ((gui2d, "2D"), (gui3d, "3D")):
    print(f"{n} GUI: {g.name} ({len(g.times)} frames)" if g else f"{n} GUI: none")
with_gui = gui2d is not None or gui3d is not None

# ---------------------------------------------------------------- figure
plt.rcParams.update({"font.size": 10, "axes.edgecolor": CMUTED, "axes.labelcolor": CINK,
                     "xtick.color": CMUTED, "ytick.color": CMUTED})
if with_gui:
    # replay on top, the camera GUIs below (2D: wide grid of the ceiling cameras, 3D: 4:3 image)
    fig = plt.figure(figsize=(19.2, 10.8), dpi=100)
    outer = fig.add_gridspec(2, 1, height_ratios=[1.15, 1], hspace=0.2, left=0.04, right=0.99, top=0.9, bottom=0.04)
    gs = outer[0].subgridspec(6 if args.joints else 3, 2, width_ratios=[0.55, 1],
                              hspace=0.15 if args.joints else 0.35, wspace=0.12)
    gb = outer[1].subgridspec(1, 2, width_ratios=[2.5, 1.33], wspace=0.04)
    im_axes = []
    for k, (g, n) in enumerate(((gui2d, "2D publisher (ceiling cameras)"), (gui3d, "3D publisher (flange camera)"))):
        a = fig.add_subplot(gb[0, k])
        a.set_axis_off()
        a.set_title(n + ("" if g else ": no recording"), loc="left", fontsize=10, color=CINK)
        im_axes.append((a, g, None))
else:
    fig = plt.figure(figsize=(16, 9), dpi=100)
    gs = fig.add_gridspec(6 if args.joints else 3, 2, width_ratios=[1.05, 1], hspace=0.15 if args.joints else 0.35,
                          wspace=0.18, left=0.05, right=0.98, top=0.86, bottom=0.07)
    im_axes = []
top = fig.add_subplot(gs[:, 0])
if args.joints:
    # --joints: one panel per joint, measured angle, joint limits (red dashed) and the follower's 10 deg margin
    ax_q = [fig.add_subplot(gs[0, 1])]
    ax_q += [fig.add_subplot(gs[k, 1], sharex=ax_q[0]) for k in range(1, 6)]
    timeline = ax_q
else:
    ax_v = fig.add_subplot(gs[0, 1])
    ax_a = fig.add_subplot(gs[1, 1], sharex=ax_v)
    ax_j = fig.add_subplot(gs[2, 1], sharex=ax_v)
    timeline = [ax_v, ax_a, ax_j]

# top view (table frame: x, y; the robot sits on the wall bracket at base_xy, its J1 axis runs along +y)
sx, sy = args.table_size
top.set_aspect("equal")
top.set_xlim(-sx / 2 - 0.05, sx / 2 + 0.05)
top.set_ylim(-sy / 2 - 0.05, max(sy / 2, 1.15) + 0.05)                # up to the far end of the reach box
top.add_patch(Rectangle((-sx / 2, -sy / 2), sx, sy, fill=False, ec=CMUTED, lw=1, ls="--"))
top.text(-sx / 2 + 0.02, -sy / 2 - 0.03, f"table {sx:g} x {sy:g} m", color=CMUTED, fontsize=9, va="top")
# reach with the camera 300 mm above the neck (IK only, some image rotation; see ruckig/README.md)
top.add_patch(Rectangle((-0.72, -0.20), 1.45, 1.35, fill=False, ec=CGRID, lw=1.5))
top.text(-0.70, 1.12, "reach (camera 300 mm above the neck)", color=CMUTED, fontsize=8, va="top")
top.plot(*base_xy, "s", color=CINK, ms=9)
top.text(base_xy[0] + 0.03, base_xy[1] - 0.06, "robot base (wall)", color=CINK, fontsize=9)
top.plot(*wbase_xy, "+", color=CINK, ms=12, mew=2)
top.text(wbase_xy[0] + 0.03, wbase_xy[1] + 0.02, "below wbase", color=CINK, fontsize=9)
top.set_xlabel("x on the table [m]")
top.set_ylabel("y on the table [m]")
top.grid(color=CGRID, lw=0.6)
arm, = top.plot([], [], "-", color=CINK, lw=3, alpha=0.35, solid_capstyle="round")
trail, = top.plot([], [], "-", color=CCAM, lw=2, alpha=0.6)
s2d = top.scatter([], [], s=22, color=C2D, label="2D point (last 1 s)")
s3d = top.scatter([], [], s=10, color=C3D, label="3D point (last 1 s)")
s3x = top.scatter([], [], s=40, color=C3D, marker="x", label="3D point < 3 cm above table (dropped)")
camdot = top.scatter([], [], s=160, color=CCAM, edgecolors="white", linewidths=2, zorder=5, label="camera (robot)")
top.legend(loc="upper left", frameon=False, fontsize=8 if with_gui else 9)
title = fig.text(0.04 if with_gui else 0.05, 0.965 if with_gui else 0.95, "", fontsize=15, color=CINK, weight="bold")
info = fig.text(0.04 if with_gui else 0.05, 0.93 if with_gui else 0.905, "", fontsize=11, color=CINK)

WIN = 30.0 if args.joints else 15.0                    # s shown in the timeline (past)
for a in timeline:
    a.grid(color=CGRID, lw=0.6)
    for sp in ("top", "right"):
        a.spines[sp].set_visible(False)
if args.joints:
    q_deg = np.degrees(js_q)
    for k, (a, j) in enumerate(zip(ax_q, JOINTS)):
        lo, hi = ik.LIMITS[j]
        a.axhspan(hi - 10, hi, color="#ec4647", alpha=0.12, lw=0)
        a.axhspan(lo, lo + 10, color="#ec4647", alpha=0.12, lw=0)
        for v in (lo, hi):
            a.axhline(v, color="#ec4647", lw=1, ls="--")
        a.plot(js_t, q_deg[:, k], "-", lw=1.5, color=C2D)
        pad = 0.08 * (hi - lo)
        a.set_ylim(lo - pad, hi + pad)
        a.set_yticks([lo, 0, hi])
        a.set_ylabel(f"{j} [deg]", fontsize=9)
        a.tick_params(labelsize=8)
        if k < 5:
            a.tick_params(labelbottom=False)
    ax_q[0].set_title("measured joint angles; red dashed: joint limits, red band: the follower's 10 deg margin",
                      loc="left", fontsize=9, color=CMUTED)
    ax_q[-1].set_xlabel("time [s]")
else:
    ax_v.plot(grid, v_cmd, "-", lw=1.5, color=C3D, label="planned (Ruckig)")
    ax_v.plot(cam_t, v_meas, "-", lw=1.2, color=CCAM, label="measured")
    ax_v.set_ylim(0, max(0.05, np.percentile(v_cmd[running], 99.5) * 1.15))
    ax_v.set_ylabel("camera x-y speed [m/s]")
    ax_v.legend(loc="upper left", frameon=False, fontsize=9, ncol=2)
    ax_a.plot(grid, a_cmd, "-", lw=1.5, color=C3D)
    ax_a.set_ylim(0, max(0.05, np.percentile(a_cmd[running], 99.5) * 1.15))
    ax_a.set_ylabel("x-y acceleration [m/s²]")
    ax_j.plot(grid, j_cmd, "-", lw=1.5, color=C3D)
    ax_j.set_ylim(0, max(0.5, np.percentile(j_cmd[running], 99.5) * 1.15))
    ax_j.set_ylabel("x-y jerk [m/s³]")
    ax_j.set_xlabel("time [s]")
cursors = [a.axvline(0, color=CINK, lw=1) for a in timeline]

# camera x-y distance to the newest target the follower would use (3D first, else 2D)
dist = []
for i, t in enumerate(cam_t):
    cand = []
    for key, arr, mask in (("3d", P["3d"], ok3), ("2d", P["2d"], np.ones(len(P["2d"]), bool))):
        sel = arr[mask & (arr[:, 0] <= t) & (arr[:, 0] > t - 0.5)]
        if len(sel):
            cand.append(sel[-1])
    dist.append(np.hypot(*(cam[i, :2] - cand[0][1:3])) * 100 if cand else np.nan)
dist = np.array(dist)

# ---------------------------------------------------------------- frames
dt = args.speed / args.fps
times = np.arange(0.0, js_t[-1], dt)
out = os.path.join(args.bag, f"replay_x{args.speed:g}{'_gui' if with_gui else ''}{'_joints' if args.joints else ''}.mp4")
writer = FFMpegWriter(fps=args.fps, bitrate=2500)
with writer.saving(fig, out, dpi=100):
    for n, t in enumerate(times):
        i = min(np.searchsorted(cam_t, t), len(cam_t) - 1)
        c = cam[i]
        arm.set_data([base_xy[0], c[0]], [base_xy[1], c[1]])
        tr = cam[max(0, i - 150):i + 1]                 # last 3 s
        trail.set_data(tr[:, 0], tr[:, 1])
        camdot.set_offsets([c[:2]])
        w2 = P["2d"][(P["2d"][:, 0] <= t) & (P["2d"][:, 0] > t - 1)]
        m3 = (P["3d"][:, 0] <= t) & (P["3d"][:, 0] > t - 1)
        s2d.set_offsets(w2[:, 1:3] if len(w2) else np.zeros((0, 2)))
        s3d.set_offsets(P["3d"][m3 & ok3][:, 1:3] if (m3 & ok3).any() else np.zeros((0, 2)))
        s3x.set_offsets(P["3d"][m3 & ~ok3][:, 1:3] if (m3 & ~ok3).any() else np.zeros((0, 2)))
        fresh3 = ((P["3d"][:, 0] <= t) & (P["3d"][:, 0] > t - args.three_d_timeout) & ok3).any()
        src = "3D (flange camera)" if fresh3 else "2D (ceiling cameras)"
        rate = np.sum((traj_t <= t) & (traj_t > t - 1))
        g = min(np.searchsorted(grid, t), len(grid) - 1)
        title.set_text(f"follow_target replay   t = {t:6.1f} s" + (f"   ({args.speed:g}x)" if args.speed != 1 else ""))
        d = f"camera <-> target {dist[i]:4.1f} cm" if np.isfinite(dist[i]) else "no recent target"
        if args.joints:
            qn = q_deg[min(np.searchsorted(js_t, t), len(js_t) - 1)]
            info.set_text(f"following: {src}    {d}    " + "  ".join(f"{j} {v:+6.1f}" for j, v in zip(JOINTS, qn))
                          + f"    trajectories: {rate}/s")
        else:
            info.set_text(f"following: {src}    {d}    speed {v_cmd[g]:.2f} m/s   acc {a_cmd[g]:.2f} m/s²   "
                          f"jerk {j_cmd[g]:.1f} m/s³    trajectories: {rate}/s")
        for a in timeline:
            a.set_xlim(t - WIN, t + 1)
        for cur in cursors:
            cur.set_xdata([t, t])
        for k, (a, g, art) in enumerate(im_axes):
            if g is None:
                continue
            img = g.frame(t)
            if img is None:
                if art is not None:
                    art.set_visible(False)
                continue
            if art is None:
                art = a.imshow(img)
                im_axes[k] = (a, g, art)
            else:
                art.set_data(img)
                art.set_visible(True)
        writer.grab_frame()
        if n % 200 == 0:
            print(f"frame {n}/{len(times)}", flush=True)
print(f"video: {out}")
