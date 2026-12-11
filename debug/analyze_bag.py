"""Analyse a follow_target run recorded as rosbag: targets, camera
motion, Ruckig trajectories, calc times.

Positions in the table frame (centre of the table surface, z up = height
above the table), like the follower: target points are converted from
their frame (wbase from the publishers) and the camera position from the
joint states (FK) with the fixed transforms in the bag's /tf_static.

    uv run --project ~/NeuroStun python ~/NeuroStun/debug/analyze_bag.py ~/NeuroStun/debug/logs/bag_<date>_<time> [follow_<time>.log]
"""
import glob, os, re, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import tf2_ros
from rclpy.time import Time
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, os.path.expanduser("~/NeuroStun/kinematics"))
import inverse_kinematics_wall as ik

BAG = sys.argv[1]
LOG = sys.argv[2] if len(sys.argv) > 2 else None
OUT = BAG
TABLE = "table"                                     # frame of the follower: table surface centre, z up
JOINTS = ["J1", "J2", "J3", "J4", "J5", "J6"]
C2D, C3D, CCAM, CINK, CMUTED = "#2a78d6", "#eb6834", "#1baf7a", "#2b2b29", "#8a8a85"

reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=BAG, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
types = {t.name: t.type for t in reader.get_all_topics_and_types()}
pts = {"2d": [], "3d": []}
js_t, js_q, js_v = [], [], []
traj = []          # (t_recv, start stamp, duration, peak |v| per joint)
statics = []
while reader.has_next():
    topic, data, t_ns = reader.read_next()
    t = t_ns * 1e-9
    if topic in ("/target_point_2d", "/target_point_3d"):
        m = deserialize_message(data, get_message(types[topic]))
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        pts["2d" if topic.endswith("2d") else "3d"].append((t, m.header.frame_id or "wbase",
                                                            (m.point.x, m.point.y, m.point.z), t - st))
    elif topic == "/joint_states":
        m = deserialize_message(data, get_message(types[topic]))
        d = dict(zip(m.name, m.position)); dv = dict(zip(m.name, m.velocity)) if len(m.velocity) == len(m.name) else None
        if all(j in d for j in JOINTS):
            js_t.append(t); js_q.append([d[j] for j in JOINTS]); js_v.append([dv[j] for j in JOINTS] if dv else [np.nan] * 6)
    elif topic == "/joint_trajectory_controller/joint_trajectory":
        m = deserialize_message(data, get_message(types[topic]))
        if m.points:
            last = m.points[-1].time_from_start
            v = np.max(np.abs([p.velocities for p in m.points]), axis=0) if m.points[0].velocities else np.full(6, np.nan)
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            traj.append((t, st, last.sec + last.nanosec * 1e-9, v))
    elif topic == "/tf_static":
        statics.append(deserialize_message(data, get_message(types[topic])))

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


# target points -> table frame (rows: t, x, y, z, age); points in frames without a fixed transform are left out
T_to = {}
P = {}
skipped = 0
for k, v in pts.items():
    rows = []
    for t, frame, xyz, age in v:
        if frame not in T_to:
            try:
                T_to[frame] = np.eye(4) if frame == TABLE else to_table(frame)
            except tf2_ros.TransformException:
                T_to[frame] = None
        if T_to[frame] is None:
            skipped += 1
            continue
        rows.append([t, *(T_to[frame] @ [*xyz, 1.0])[:3], age])
    P[k] = np.array(rows) if rows else np.zeros((0, 5))
if skipped:
    print(f"{skipped} target points in frames without a fixed transform to {TABLE} left out: "
          f"{[f for f, T in T_to.items() if T is None]}")
t0 = min([P[k][0, 0] for k in P if len(P[k])] + [js_t[0]])
for k in P:
    if len(P[k]): P[k][:, 0] -= t0
js_t = np.array(js_t) - t0; js_q = np.array(js_q); js_v = np.array(js_v)

# camera position (table) from the joint states: FK flange + flange -> camera_optical, base_link -> table (/tf_static)
tr = buf.lookup_transform("flange", "camera_optical", Time()).transform.translation
t_fc = np.array([tr.x, tr.y, tr.z])
T_tb = to_table("base_link")
step = 10                                          # 500 Hz -> 50 Hz is enough for the plot
cam = []
for q in js_q[::step]:
    p, R = ik.fk(q)
    cam.append((T_tb @ [*(p + R @ t_fc), 1.0])[:3])
cam = np.array(cam); cam_t = js_t[::step]

# ------------------------------------------------------------------ figure 1: targets vs camera
fig, ax = plt.subplots(3, 1, figsize=(13, 10), sharex=True)
for i, (lbl, idx) in enumerate([("x on the table [m]", 1), ("y on the table [m]", 2)]):
    a = ax[i]
    if len(P["2d"]): a.plot(P["2d"][:, 0], P["2d"][:, idx], ".", ms=4, color=C2D, label="target 2D (ceiling)")
    if len(P["3d"]): a.plot(P["3d"][:, 0], P["3d"][:, idx], ".", ms=2, color=C3D, label="target 3D (flange)")
    a.plot(cam_t, cam[:, idx - 1], "-", lw=2, color=CCAM, label="camera position (robot)")
    a.set_ylabel(lbl)
a = ax[2]
if len(P["2d"]): a.plot(P["2d"][:, 0], P["2d"][:, 3] * 100, ".", ms=4, color=C2D, label="target 2D")
if len(P["3d"]): a.plot(P["3d"][:, 0], P["3d"][:, 3] * 100, ".", ms=2, color=C3D, label="target 3D")
a.plot(cam_t, cam[:, 2] * 100, "-", lw=2, color=CCAM, label="camera")
a.axhline(18, color=CMUTED, lw=1, ls="--"); a.text(1, 19, "neck 18 cm", color=CMUTED, fontsize=9)
a.axhline(3, color=CMUTED, lw=1, ls=":"); a.text(1, 4, "--min-height-3d 3 cm", color=CMUTED, fontsize=9)
a.set_ylabel("height above table [cm]"); a.set_xlabel("time [s]")
ax[0].legend(loc="upper right", frameon=False, ncol=3)
ax[0].set_title("Published target points and where the camera actually was", loc="left", fontsize=13, color=CINK)
for a in ax:
    a.grid(alpha=0.25); a.spines[["top", "right"]].set_visible(False)
fig.tight_layout(); fig.savefig(os.path.join(OUT, "1_targets_vs_camera.png"), dpi=110); plt.close(fig)

# ------------------------------------------------------------------ figure 2: robot motion / Ruckig
# the follower's --speed from its log ("...; speed 0.10, ..." at startup); without a log: 0.1
sp = re.search(r"; speed ([\d.]+), ", open(LOG).read()) if LOG else None
SPEED = float(sp.group(1)) if sp else 0.1
if not sp:
    print("follower --speed not found (no log given, or not in it): assuming 0.1")
vmax = np.radians([450, 380, 520, 550, 545, 1000]) * SPEED   # joint_limits.yaml x --speed
tr_t = np.array([x[0] for x in traj]) - t0
tr_dur = np.array([x[2] for x in traj])
tr_peak = np.array([np.max(x[3] / vmax) for x in traj]) * 100
fig, ax = plt.subplots(3, 1, figsize=(13, 10), sharex=True)
a = ax[0]
k = 20                                                         # 40 ms window: speed from the measured positions
vd = (js_q[k:] - js_q[:-k]) / (js_t[k:] - js_t[:-k])[:, None]    # (the driver's velocity field is too noisy)
speed_frac = np.max(np.abs(vd) / vmax, axis=1) * 100
a.plot(js_t[k:], speed_frac, "-", lw=1, color=C2D)
a.axhline(100, color=CMUTED, lw=1, ls="--"); a.text(1, 103, f"allowed speed (--speed {SPEED:g})", color=CMUTED, fontsize=9)
a.set_ylabel("fastest joint, measured\n(from positions, 40 ms)\n[% of allowed speed]")
a.set_title("How the robot moved (measured) and what Ruckig planned", loc="left", fontsize=13, color=CINK)
a = ax[1]
a.plot(tr_t, tr_dur, ".", ms=4, color=C3D)
a.set_ylabel("Ruckig trajectory duration [s]\n(time to reach each new target)")
a = ax[2]
a.plot(tr_t, tr_peak, ".", ms=4, color=CCAM)
a.axhline(100, color=CMUTED, lw=1, ls="--")
a.set_ylabel("planned peak joint speed\n[% of allowed speed]"); a.set_xlabel("time [s]")
for a in ax:
    a.grid(alpha=0.25); a.spines[["top", "right"]].set_visible(False)
fig.tight_layout(); fig.savefig(os.path.join(OUT, "2_robot_motion_ruckig.png"), dpi=110); plt.close(fig)

# ------------------------------------------------------------------ figure 3: calc time + target age
fig, ax = plt.subplots(2, 1, figsize=(13, 7))
if LOG:
    calc = [float(m.group(1)) for m in re.finditer(r"slowest calc\s+([\d.]+) ms", open(LOG).read())]
    sent = [int(m.group(1)) for m in re.finditer(r"(\d+) sent", open(LOG).read())]
    a = ax[0]
    a.plot(np.arange(len(calc)), calc, "-o", ms=3, lw=1.5, color=C2D)
    a.axhline(20, color=CMUTED, lw=1, ls="--"); a.text(0, 21, "--lead 20 ms (calc must stay below)", color=CMUTED, fontsize=9)
    a.set_ylabel("slowest calculation per second [ms]\n(IK + Ruckig + collision check)"); a.set_xlabel("status line (1 per s)")
    a.set_title("Follower calculation time and age of the target points", loc="left", fontsize=13, color=CINK)
a = ax[1]
for k, c in (("2d", C2D), ("3d", C3D)):
    if len(P[k]):
        a.plot(P[k][:, 0], P[k][:, 4] * 1000, ".", ms=3, color=c, label=f"{k.upper()}: camera frame -> point received")
a.set_ylabel("age of the point [ms]"); a.set_xlabel("time [s]"); a.legend(frameon=False, loc="upper right")
for a in ax:
    a.grid(alpha=0.25); a.spines[["top", "right"]].set_visible(False)
fig.tight_layout(); fig.savefig(os.path.join(OUT, "3_calc_time_latency.png"), dpi=110); plt.close(fig)

# ------------------------------------------------------------------ numbers
def s(v):
    v = np.asarray(v, float); v = v[np.isfinite(v)]
    return f"mean {v.mean():.1f}  median {np.median(v):.1f}  p95 {np.percentile(v, 95):.1f}  max {v.max():.1f}  (n {len(v)})" if len(v) else "no data"
dur = js_t[-1]
lines = [f"recording {dur:.0f} s",
         f"2D points: {len(P['2d'])} ({len(P['2d'])/dur:.1f} Hz)   3D points: {len(P['3d'])} ({len(P['3d'])/dur:.1f} Hz)",
         f"3D height above table [cm]: {s(P['3d'][:, 3] * 100) if len(P['3d']) else 'none'}",
         f"3D points < 3 cm above table: {int(np.sum(P['3d'][:, 3] < 0.03)) if len(P['3d']) else 0}",
         f"2D height above table [cm]: {s(P['2d'][:, 3] * 100) if len(P['2d']) else 'none'}",
         f"age 2D [ms]: {s(P['2d'][:, 4] * 1000) if len(P['2d']) else '-'}",
         f"age 3D [ms]: {s(P['3d'][:, 4] * 1000) if len(P['3d']) else '-'}",
         f"trajectories sent: {len(traj)} ({len(traj)/dur:.1f} Hz)",
         f"trajectory duration [s]: {s(tr_dur)}",
         f"planned peak joint speed [% allowed]: {s(tr_peak)}",
         f"measured fastest joint [% allowed]: {s(speed_frac)}"]
if LOG:
    lines.append(f"slowest calc per second [ms]: {s(calc)}")
open(os.path.join(OUT, "summary.txt"), "w").write("\n".join(lines) + "\n")
print("\n".join(lines))
