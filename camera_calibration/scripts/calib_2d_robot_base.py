"""2D ceiling camera: floor ArUco marker in robot coordinates (T_wbase_marker) -> ../ceiling_2d/robo_base_transformations.yaml.

Step 3 of the 2D calibration (see ../README.md). The 4 corners are read from the robot: touch each corner of the black square with a
pointed tool on the flange, press Enter, and the flange pose is read in FANUC WORLD (= wbase) with the readers of
tools/actual_position.py (ROS/TF if the MoveIt launch runs, else RMI directly from the controller). --tool-length adds
the pointer length along the tool axis. Then the rigid transform marker -> wbase is fitted to the 4 point pairs
(Kabsch: best rotation + translation) and stored per camera serial; the touched corners are kept in
../ceiling_2d/marker_corners_wbase.yaml.

The marker must lie exactly where it was for calib_2d_marker_pose.py (step 2). Corner order = ArUco order of the
marker PATTERN held upright (top left, top right, bottom right, bottom left), not of the camera image; marker frame
as in calib_2d_marker_pose.py (centre of the black square, z out of the marker).

Run (robot in a safe state, move it by hand with the pendant; this script does not move the robot):
    source /opt/ros/jazzy/setup.bash && source ~/ws_fanuc/install/setup.bash
    uv run --project ~/NeuroStun python ~/NeuroStun/camera_calibration/scripts/calib_2d_robot_base.py --serial 4110037795 --tool-length 120

Usage:
    calib_2d_robot_base.py --serial SERIAL [--tool-length MM] [--marker-size M] [--source auto|ros|rmi] [--ip IP]
                           [--output FILE] [--corners-file FILE]
SERIAL: full camera serial or its last digits (matched against marker_poses.yaml, e.g. 95).
"""

import argparse
import math
import os
import sys
import time

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", ".."))                  # repo root, for cell_config.py
from cell_config import CONFIG, path as config_path  # noqa: E402  (config.yaml)
CEILING = os.path.join(config_path(CONFIG["paths"]["calibration"]), "ceiling_2d")   # config.yaml: paths
MARKER_POSES = os.path.join(CEILING, "marker_poses.yaml")
ROBO_BASE = os.path.join(CEILING, "robo_base_transformations.yaml")
CORNERS = os.path.join(CEILING, "marker_corners_wbase.yaml")
CORNER_NAMES = ["top left", "top right", "bottom right", "bottom left"]
HEADER_T = ("# IDS GV-51FxCP-C ceiling RGB cameras: 4x4 transform marker frame -> robot wbase (m) per camera serial\n"
            "# (camera_calibration/scripts/calib_2d_robot_base.py)\n")
HEADER_C = ("# Touched corners of the floor marker per camera serial, robot wbase (FANUC WORLD), m\n"
            "# (camera_calibration/scripts/calib_2d_robot_base.py; order TL, TR, BR, BL of the marker pattern)\n")
MAX_RESIDUAL_MM = 3.0                 # warn above this


def marker_object_points(size):
    """The 4 corners of the black square in the marker frame (m), ArUco order TL, TR, BR, BL."""
    h = size / 2.0
    return np.array([[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]], dtype=np.float64)


def kabsch(P, Q):
    """4x4 rigid transform T with Q ~ T @ P (rotation + translation, no scale). P, Q: (N, 3)."""
    cP, cQ = P.mean(axis=0), Q.mean(axis=0)
    U, _, Vt = np.linalg.svd((P - cP).T @ (Q - cQ))
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, cQ - R @ cP
    return T


def wpr_matrix(w, p, r):
    """FANUC W/P/R (deg) -> rotation matrix, R = Rz(R) Ry(P) Rx(W)."""
    w, p, r = (math.radians(v) for v in (w, p, r))
    cw, sw, cp, sp, cr, sr = math.cos(w), math.sin(w), math.cos(p), math.sin(p), math.cos(r), math.sin(r)
    Rx = np.array([[1, 0, 0], [0, cw, -sw], [0, sw, cw]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cr, -sr, 0], [sr, cr, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def tool_tip(pos, tool_length_mm):
    """Tip of the pointer in wbase (m) from a pose (X Y Z mm, W P R deg): flange + tool length along the tool z axis."""
    x, y, z, w, p, r = pos
    return (np.array([x, y, z]) + wpr_matrix(w, p, r) @ [0.0, 0.0, tool_length_mm]) / 1000.0


def check(T, P, Q, size):
    """Per-corner residuals (mm) of the fit and the measured edge lengths (mm) vs the marker size."""
    fit = (T @ np.c_[P, np.ones(len(P))].T).T[:, :3]
    residuals = np.linalg.norm(fit - Q, axis=1) * 1000
    edges = [np.linalg.norm(Q[(i + 1) % 4] - Q[i]) * 1000 for i in range(4)]
    return residuals, edges, size * 1000


def find_serial(text, path=MARKER_POSES):
    """Full serial from a full serial or its last digits, matched against the serials in marker_poses.yaml."""
    known = [str(k) for k in (yaml.safe_load(open(path)) or {})] if os.path.exists(path) else []
    hits = [k for k in known if k.endswith(str(text))]
    if str(text) in known:
        return str(text)
    if len(hits) == 1:
        return hits[0]
    if not hits:
        sys.exit(f"no camera serial ending in '{text}' in {path} (known: {known}); run calib_2d_marker_pose.py first")
    sys.exit(f"'{text}' matches several cameras {hits}: give more digits")


def save(path, data, header):
    """Write the per-serial YAML (serials quoted, matrix rows as flow lists) with a comment header."""
    class Dumper(yaml.SafeDumper):
        pass

    def flow_list(dumper, value):
        flow = all(not isinstance(v, (list, dict)) for v in value)
        return dumper.represent_sequence("tag:yaml.org,2002:seq", value, flow_style=flow)
    Dumper.add_representer(list, flow_list)
    with open(path, "w") as f:
        f.write(header)
        yaml.dump({str(k): v for k, v in data.items()}, f, Dumper=Dumper, sort_keys=False, width=200)


def load(path):
    """Per-serial YAML as dict with string keys ({} if missing)."""
    if not os.path.exists(path):
        return {}
    return {str(k): v for k, v in (yaml.safe_load(open(path)) or {}).items()}


def open_source(kind, ip):
    """The robot pose reader of tools/actual_position.py: RosSource (TF) or RmiSource (controller)."""
    sys.path.insert(0, os.path.join(HERE, "..", "..", "tools"))
    from actual_position import RmiSource, RosSource
    if kind in ("auto", "ros"):
        try:
            src = RosSource()
            if src.available():
                return src
            src.close()
            if kind == "ros":
                sys.exit("ROS: no robot pose (is the MoveIt launch running?)")
        except ImportError:
            if kind == "ros":
                raise
    try:
        return RmiSource(ip)
    except (OSError, RuntimeError) as e:
        sys.exit(f"RMI: no connection to {ip}: {e} (if ROS is connected to the robot, use --source ros)")


def main():
    ap = argparse.ArgumentParser(description="2D ceiling camera: touched marker corners -> robo_base_transformations.yaml")
    ap.add_argument("--serial", required=True, help="camera serial or its last digits (e.g. 95)")
    ap.add_argument("--tool-length", type=float, default=0.0,
                    help="mm, pointer tip in front of the flange along the tool axis (default 0: the reading already "
                         "is the tip, e.g. RMI with the pointer set as the active UTOOL)")
    ap.add_argument("--marker-size", type=float, default=0.268, help="side of the black square in m (default 0.268)")
    ap.add_argument("--source", choices=["auto", "ros", "rmi"], default="auto",
                    help="robot pose: ros (TF, MoveIt launch running), rmi (controller), auto = ros, else rmi")
    ap.add_argument("--ip", default=str(CONFIG["robot"]["ip"]), help="robot controller IP (rmi; default: config.yaml)")
    ap.add_argument("--output", default=ROBO_BASE, help="robo_base_transformations.yaml (other cameras are kept)")
    ap.add_argument("--corners-file", default=CORNERS, help="where the touched corners are kept")
    args = ap.parse_args()
    if not 0 < args.marker_size <= 2.0:
        ap.error(f"--marker-size {args.marker_size:g}: the side of the black square in m (e.g. 0.268), not in mm")

    serial = find_serial(args.serial)
    src = open_source(args.source, args.ip)
    print(f"camera {serial}: touch the 4 corners of the black square (pattern upright: {', '.join(CORNER_NAMES)})")
    print(f"tool length {args.tool_length:.1f} mm along the tool axis; Enter = take the corner, r = redo the last, "
          "q = quit\n")
    tips = []
    try:
        while len(tips) < 4:
            key = input(f"corner {len(tips) + 1}/4 ({CORNER_NAMES[len(tips)]}): touch it, then Enter: ").strip().lower()
            if key == "q":
                sys.exit("stopped, nothing saved")
            if key == "r":
                if tips:
                    tips.pop()
                    print("  last corner removed")
                continue
            title, pos, _, _ = src.read()
            if "FANUC WORLD" not in title:
                print(f"  not FANUC WORLD ({title}): set UFRAME 0 on the pendant, then take the corner again")
                continue
            tip = tool_tip(pos, args.tool_length)
            tips.append(tip)
            print(f"  {title}: flange X {pos[0]:.1f} Y {pos[1]:.1f} Z {pos[2]:.1f} mm -> corner "
                  f"{np.round(tip * 1000, 1).tolist()} mm")
    except (KeyboardInterrupt, EOFError):
        sys.exit("\nstopped, nothing saved")
    finally:
        src.close()

    P, Q = marker_object_points(args.marker_size), np.array(tips)
    T = kabsch(P, Q)
    residuals, edges, nominal = check(T, P, Q, args.marker_size)
    print(f"\nfit marker -> wbase: residual per corner {np.round(residuals, 1).tolist()} mm (max {residuals.max():.1f})")
    print(f"measured edges {np.round(edges, 1).tolist()} mm, marker {nominal:.1f} mm")
    print(f"marker centre in wbase {np.round(T[:3, 3] * 1000, 1).tolist()} mm, marker z axis in wbase "
          f"{np.round(T[:3, 2], 3).tolist()}")
    if residuals.max() > MAX_RESIDUAL_MM or max(abs(e - nominal) for e in edges) > MAX_RESIDUAL_MM:
        print(f"WARNING: more than {MAX_RESIDUAL_MM:.0f} mm off: corner order, tool length, marker size or a corner "
              "missed? Check before using it.")
        if input("save anyway? [y/N] ").strip().lower() != "y":
            sys.exit("nothing saved")

    data = load(args.output)
    data[serial] = T.tolist()
    save(args.output, data, HEADER_T)
    corners = load(args.corners_file)
    corners[serial] = {"corners_wbase_m": Q.round(6).tolist(), "order": "TL, TR, BR, BL of the marker pattern",
                       "marker_size_m": args.marker_size, "tool_length_mm": args.tool_length,
                       "max_residual_mm": round(float(residuals.max()), 2), "date": time.strftime("%Y-%m-%d %H:%M")}
    save(args.corners_file, corners, HEADER_C)
    print(f"saved {serial} to {args.output} (corners in {args.corners_file})")


if __name__ == "__main__":
    main()
