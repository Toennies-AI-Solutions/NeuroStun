#!/usr/bin/env python3
"""Analytic inverse kinematics of the FANUC LR Mate 200iD in WALL MOUNTING.

numpy (+ yaml for the camera calibration), no ROS, no collision check. Targets are given in the cell, z up:
  - frame "table" (default): x y on the table (origin = table centre), z = height above the table surface
  - frame "world": floor centre of the portal frame (world of the URDF)
and converted into the robot base with the fixed wall transform (from fanuc_lrmate200id_camera_wall_description).

Two goals:
  flange: the flange at a point, tool pointing straight down, turned `yaw` about the vertical
  camera: the 3D camera on the flange (centred in front of it) looks straight down at a target from `distance` above it,
          image turned `image_rot` about the viewing axis (= the orientation to follow); `offset` puts the camera to
          the side, still aimed at the target
yaw / image_rot not given: chosen automatically (least joint motion with >= 10 deg margin to the joint limits).

Robot core (fk, ik, fit_limits, solve_pose, postures): wrist centre = flange - 80 mm along the tool axis -> J1..J3
place the wrist centre (law of cosines) -> J4..J6 turn the flange. Output in ROS joint angles (pendant J3 = ROS J3 -
ROS J2).

Run:
    uv run --project ~/NeuroStun python inverse_kinematics_wall.py 0 600 450                          # flange 450 mm above the table at x 0, y 600 mm
    uv run --project ~/NeuroStun python inverse_kinematics_wall.py 0 600 450 --yaw 30                 # ... turned 30 deg about the vertical
    uv run --project ~/NeuroStun python inverse_kinematics_wall.py 0 600 170 --camera 300             # camera 300 mm above a point 170 mm above the table
    uv run --project ~/NeuroStun python inverse_kinematics_wall.py 0 600 170 --camera 300 --image-rot 45
    uv run --project ~/NeuroStun python inverse_kinematics_wall.py 0 600 1240 --frame world           # same flange point as the first, in world
    uv run --project ~/NeuroStun python inverse_kinematics_wall.py 0 600 450 --all                    # all solutions (all postures)

Usage:
    uv run --project ~/NeuroStun python inverse_kinematics_wall.py X Y Z [--frame table|world] [--yaw DEG] [--posture A|B|C|D] [--near J1 .. J6]
                                 [--all] [--camera DISTANCE_MM [--image-rot DEG] [--offset X Y]]
                                 [--frame-z MM] [--mount-roll DEG]
X Y Z in mm; --near in deg (current joint angles: picks the nearest solution).
"""

import argparse
import math
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))   # repo root, for cell_config.py
from cell_config import CONFIG, path as config_path  # noqa: E402

# ---- robot ----
D1, A1, A2, A3, D4, D6 = 0.330, 0.050, 0.330, 0.035, 0.335, 0.080
JOINTS = ["J1", "J2", "J3", "J4", "J5", "J6"]
LIMITS = {"J1": (-180, 180), "J2": (-100, 145), "J3": (-70, 205),      # deg, from the URDF
          "J4": (-190, 190), "J5": (-125, 125), "J6": (-360, 360)}
L_FA = math.hypot(D4, A3)             # J3 -> wrist centre
PHI = math.atan2(A3, D4)              # angle of that line (the forearm has a 35 mm offset)

# ---- wall cell (fanuc_lrmate200id_camera_wall_description, wall_mount_macro.xacro) ----
# base_link (= robot_mount = mounting_plate) in world: on the wall bracket, z (J1 axis) horizontal = world +y,
# x = world -z (down). frame_z / mount_roll as the xacro arguments of the same name (both 0 = CAD).
# Mounting plate pose and table height from config.yaml (robot.mount_*, table.height), as the URDF.
MOUNT_XYZ = tuple(CONFIG["robot"]["mount_xyz"])
MOUNT_RPY = tuple(math.radians(a) for a in CONFIG["robot"]["mount_rpy_deg"])
TABLE_Z = CONFIG["table"]["height"]   # table surface above the floor (world z), centre at world x 0, y 0
# 3D camera: fanuc_flange -> camera_optical from the hand-eye calibration (paths.calibration; camera_calibration/scripts/
# hand_eye_calib.py), read once at import. The URDF (camera_90_macro.xacro: optical_xyz / optical_rpy) keeps its own
# copy: update it too after a calibration (follow_target.py reads the camera from TF, i.e. from the URDF)
CAM_CALIB = Path(config_path(CONFIG["paths"]["calibration"])) / "flange_3d" / "hand_eye_result.yaml"
with open(CAM_CALIB) as _f:
    _calib = yaml.safe_load(_f)
CAM_XYZ = tuple(_calib["xyz_m"])
CAM_RPY = tuple(_calib["rpy_rad"])
MIN_MARGIN = 10.0                     # deg to every joint limit preferred when choosing yaw / image rotation
SEARCH_STEP = 15.0                    # deg between the yaw / image rotations tried


def rot_x(a):
    """Rotation matrix (3x3) about x by angle a (rad)."""
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    """Rotation matrix (3x3) about y by angle a (rad)."""
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    """Rotation matrix (3x3) about z by angle a (rad)."""
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rpy_matrix(r, p, y):
    """Rotation matrix from roll, pitch, yaw (rad), URDF convention: Rz(y) @ Ry(p) @ Rx(r)."""
    return rot_z(y) @ rot_y(p) @ rot_x(r)


def homog(R, t):
    """Homogeneous 4x4 transform from rotation R (3x3) and translation t (3)."""
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = R, t
    return M


def wrap(a):
    """Wrap angle a (rad) to [-pi, pi)."""
    return (a + math.pi) % (2 * math.pi) - math.pi


# flange link (tool axis = x) -> fanuc_flange (URDF) -> camera_optical (Z = viewing direction)
T_FL_FANUC = homog(rpy_matrix(math.pi, -math.pi / 2, 0), [0, 0, 0])
T_FL_CAM = T_FL_FANUC @ homog(rpy_matrix(*CAM_RPY), CAM_XYZ)
# flange pointing straight down in the cell, yaw 0: flange x (tool axis) = world -z, flange y = world +y
R_DOWN = np.column_stack([[0, 0, -1], [0, 1, 0], [1, 0, 0]])


def mount(frame_z=0.0, mount_roll=0.0):
    """Pose of base_link in world (4x4) for the wall mounting; frame_z in m, mount_roll in rad."""
    return homog(rpy_matrix(*MOUNT_RPY), np.add(MOUNT_XYZ, (0, 0, frame_z))) @ homog(rot_z(mount_roll), [0, 0, 0])


T_WORLD_BASE = mount()


def to_world(p, frame="table"):
    """Point p (m) in 'table' or 'world' -> world (m). The table frame is world shifted up to the table surface."""
    p = np.asarray(p, dtype=float)
    if frame == "table":
        return p + [0.0, 0.0, TABLE_Z]
    if frame == "world":
        return p
    raise ValueError(f"frame must be table or world, not {frame}")


# ---- robot core ----
def fk(q):
    """Forward kinematics: six ROS joint angles (rad) -> (flange position (m), rotation 3x3) in base_link."""
    q1, q2, q3, q4, q5, q6 = q
    R1 = rot_z(q1)
    p1 = np.array([0, 0, D1])
    p2 = p1 + R1 @ [A1, 0, 0]
    R2 = R1 @ rot_y(q2)
    p3 = p2 + R2 @ [0, 0, A2]
    R3 = R2 @ rot_y(-q3)
    p4 = p3 + R3 @ [0, 0, A3]
    R4 = R3 @ rot_x(-q4)
    p5 = p4 + R4 @ [D4, 0, 0]
    R5 = R4 @ rot_y(-q5)
    R6 = R5 @ rot_x(-q6)
    return p5 + R6 @ [D6, 0, 0], R6


def fk_world(q, T_wb=T_WORLD_BASE):
    """Flange pose in world (4x4) for joint angles q (rad)."""
    p, R = fk(q)
    return T_wb @ homog(R, p)


def camera_world(q, T_wb=T_WORLD_BASE, T_fl_cam=T_FL_CAM):
    """camera_optical pose in world (4x4) for joint angles q (rad)."""
    return fk_world(q, T_wb) @ T_fl_cam


def ik(p, R):
    """All analytic solutions for a flange pose in base_link (p in m, R 3x3, column 0 = tool axis).

    Returns a list of (q, shoulder, elbow), up to 8: shoulder front/back x elbow bent/over x wrist J5 +/-.
    """
    wc = p - D6 * R[:, 0]                       # wrist centre: back from the flange along the tool axis
    out = []
    for shoulder, flip in (("front", 1.0), ("back", -1.0)):
        q1 = wrap(math.atan2(wc[1], wc[0]) + (0.0 if flip > 0 else math.pi))
        X = flip * math.hypot(wc[0], wc[1]) - A1    # wrist centre in the arm plane, seen from J2
        Z = wc[2] - D1
        k = (X * X + Z * Z - A2 * A2 - L_FA * L_FA) / (2 * A2 * L_FA)   # law of cosines
        if abs(k) > 1.0:
            continue                                 # out of reach for this shoulder side
        for elbow, psi in (("bent", math.asin(k)), ("over", math.pi - math.asin(k))):
            q3 = wrap(psi - PHI)
            a, b = A2 + L_FA * math.sin(psi), L_FA * math.cos(psi)
            q2 = math.atan2(a * X - b * Z, b * X + a * Z)
            M = (rot_z(q1) @ rot_y(q2 - q3)).T @ R  # R36 = Rx(-q4) Ry(-q5) Rx(-q6)
            sb = math.hypot(M[1, 0], M[2, 0])
            if sb < 1e-9:                            # J5 = 0: only J4 + J6 is defined -> J4 = 0
                out.append((np.array([q1, q2, q3, 0.0, 0.0, -math.atan2(M[2, 1], M[1, 1])]), shoulder, elbow))
                continue
            for sign in (1.0, -1.0):
                s = sign * sb
                ang_a = math.atan2(M[1, 0] / s, -M[2, 0] / s)
                ang_b = math.atan2(s, M[0, 0])
                ang_c = math.atan2(M[0, 1] / s, M[0, 2] / s)
                out.append((np.array([q1, q2, q3, -ang_a, -ang_b, -ang_c]), shoulder, elbow))
    return out


def fit_limits(q, near):
    """Fit each joint into its limits with the +-2pi variant nearest to `near` (rad): (q, None) or (None, joint)."""
    q = q.copy()
    for i in range(6):
        lo, hi = (math.radians(v) for v in LIMITS[JOINTS[i]])
        options = [q[i] + n * 2 * math.pi for n in (-2, -1, 0, 1, 2)]
        options = [v for v in options if lo - 1e-9 <= v <= hi + 1e-9]
        if not options:
            return None, JOINTS[i]
        q[i] = min(options, key=lambda v: abs(v - near[i]))
    return q, None


def solve_pose(p, R, near_deg=(0, 0, 0, 0, 0, 0)):
    """All solutions for a flange pose in base_link, fitted to the limits and FK-checked (0.01 mm / 0.01 deg).

    Returns (valid, rejected): valid = dicts "name", "posture", "q" (rad), "dist" (sum |q - near|), sorted by "dist".
    """
    near = np.radians(near_deg)
    valid, rejected = [], []
    for q, shoulder, elbow in ik(p, R):
        name = f"{shoulder}, elbow {elbow}, J5 {'+' if q[4] >= 0 else '-'}"
        q, bad = fit_limits(q, near)
        if q is None:
            rejected.append({"name": name, "why": f"{bad} out of limits"})
            continue
        pos, Rq = fk(q)
        err_mm = np.linalg.norm(pos - p) * 1000
        err_deg = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(Rq.T @ R) - 1) / 2))))
        if err_mm > 0.01 or err_deg > 0.01:
            rejected.append({"name": name, "why": f"FK check failed ({err_mm:.3f} mm, {err_deg:.3f} deg)"})
            continue
        valid.append({"name": name, "posture": (shoulder, elbow), "q": q, "dist": float(np.abs(q - near).sum())})
    valid.sort(key=lambda s: s["dist"])
    return valid, rejected


def joint_margin(q):
    """Smallest distance (deg) of any joint angle in q (rad) to its limit."""
    return min(min(math.degrees(q[i]) - LIMITS[j][0], LIMITS[j][1] - math.degrees(q[i])) for i, j in enumerate(JOINTS))


# Arm postures (shoulder front/back, elbow bent/over); A is used for following
POSTURES = {"A": ("front", "bent"), "B": ("front", "over"), "C": ("back", "bent"), "D": ("back", "over")}


def pick_posture(valid, rejected, posture):
    """First valid solution in `posture` (sorted by distance to near): (solution, "") or (None, reason)."""
    mine = [s for s in valid if s["posture"] == POSTURES[posture]]
    if mine:
        return mine[0], ""
    others = sorted({k for k, v in POSTURES.items() for s in valid if s["posture"] == v})
    if others:
        return None, f"not possible in posture {posture}; possible in posture(s) {', '.join(others)}"
    return None, "out of reach or outside the joint limits"


def solve_world(T_world_flange, posture="A", near_deg=(0, 0, 0, 0, 0, 0), T_wb=T_WORLD_BASE):
    """IK for a flange pose given in world (4x4): converts it into base_link and solves (solution or None, why)."""
    T = np.linalg.inv(T_wb) @ T_world_flange
    return pick_posture(*solve_pose(T[:3, 3], T[:3, :3], near_deg), posture)


def choose(cands, why):
    """Of (angle, solution) candidates: least joint motion among those with MIN_MARGIN, else the most margin."""
    if not cands:
        return None, why
    good = [c for c in cands if joint_margin(c[1]["q"]) >= MIN_MARGIN]
    angle, s = min(good, key=lambda c: c[1]["dist"]) if good else max(cands, key=lambda c: joint_margin(c[1]["q"]))
    return dict(s, angle=angle, margin=joint_margin(s["q"])), ""


def angles(fixed_deg):
    """The rotations (deg) to try: the given one, or all in SEARCH_STEP steps."""
    return [fixed_deg] if fixed_deg is not None else list(np.arange(-180.0, 180.0, SEARCH_STEP))


def solve_flange(point, frame="table", yaw_deg=None, posture="A", near_deg=(0, 0, 0, 0, 0, 0), T_wb=T_WORLD_BASE):
    """Flange at `point` (m, in `frame`), tool pointing straight down, turned yaw_deg about the vertical.

    yaw 0: flange y axis = world +y. yaw None: chosen (least joint motion with margin).
    Returns (solution dict with "q" (rad), "angle" = yaw (deg), "margin", ... or None, why not).
    """
    p = to_world(point, frame)
    cands, why = [], "out of reach or outside the joint limits"
    for a in angles(yaw_deg):
        s, w = solve_world(homog(rot_z(math.radians(a)) @ R_DOWN, p), posture, near_deg, T_wb)
        if s is None:
            why = w or why
        else:
            cands.append((a, s))
    return choose(cands, why)


def camera_rotation(z_axis, image_rot):
    """Camera rotation (columns = optical X, Y, Z in world) looking along z_axis; image X axis towards the horizontal
    direction image_rot (rad, about world z), projected onto the image plane."""
    z = np.asarray(z_axis, dtype=float) / np.linalg.norm(z_axis)
    x = np.array([math.cos(image_rot), math.sin(image_rot), 0.0])
    x -= (x @ z) * z
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def solve_camera(target, distance, frame="table", image_rot_deg=None, offset=(0.0, 0.0), posture="A",
                 near_deg=(0, 0, 0, 0, 0, 0), T_wb=T_WORLD_BASE, T_fl_cam=T_FL_CAM):
    """3D camera `distance` (m) above `target` (m, in `frame`) and `offset` (m, x y) to the side, aimed at the target.

    image_rot_deg: direction of the image X axis (right in the image) seen from above, deg about world z; None =
    chosen (least joint motion with margin). Returns (solution dict with "q", "angle" = image rotation, ... or None, why).
    """
    t = to_world(target, frame)
    cam = t + [offset[0], offset[1], distance]
    cands, why = [], "out of reach or outside the joint limits"
    for a in angles(image_rot_deg):
        T_world_cam = homog(camera_rotation(t - cam, math.radians(a)), cam)
        s, w = solve_world(T_world_cam @ np.linalg.inv(T_fl_cam), posture, near_deg, T_wb)
        if s is None:
            why = w or why
        else:
            cands.append((a, s))
    return choose(cands, why)


def print_solution(s, what):
    """Print one solution: joint angles, pendant J3 and the joint limit margin."""
    q = np.degrees(s["q"])
    print(f"posture {s['name']}, {what} {s['angle']:+.0f} deg, joint limit margin {s['margin']:.0f} deg")
    print("  " + "  ".join(f"{j} {v:8.2f}" for j, v in zip(JOINTS, q)) + "   deg, ROS joint angles")
    print(f"  pendant J3 {q[2] - q[1]:.2f} deg")


def main():
    """Command line: parse the arguments, solve the flange or camera IK and print the joint angles."""
    parser = argparse.ArgumentParser(description="Analytic inverse kinematics LR Mate 200iD, wall mounting")
    parser.add_argument("xyz", type=float, nargs=3, help="mm: flange point (with --camera: target point)")
    parser.add_argument("--frame", default="table", choices=["table", "world"],
                        help="table (default): x y on the table, z above the table surface; world: floor centre")
    parser.add_argument("--yaw", type=float, help="deg, flange turned about the vertical (default: chosen)")
    parser.add_argument("--posture", default="A", choices=sorted(POSTURES),
                        help="A front/elbow bent (default), B front/elbow over, C back/bent, D back/over")
    parser.add_argument("--near", type=float, nargs=6, default=[0, 0, 0, 0, 0, 0], metavar="J",
                        help="deg, current ROS joint angles J1..J6: picks the nearest solution")
    parser.add_argument("--all", action="store_true", help="flange mode: all solutions (all postures) for --yaw (0)")
    parser.add_argument("--camera", type=float, metavar="DISTANCE_MM",
                        help="camera mode: the 3D camera looks straight down at the point from this distance")
    parser.add_argument("--image-rot", type=float, metavar="DEG",
                        help="with --camera: image X axis direction about the vertical (default: chosen)")
    parser.add_argument("--offset", type=float, nargs=2, default=[0.0, 0.0], metavar=("X", "Y"),
                        help="mm, with --camera: camera this far to the side, aimed at the point (default 0 0)")
    parser.add_argument("--frame-z", type=float, default=0.0, help="mm, portal frame + robot shifted in z (default 0)")
    parser.add_argument("--mount-roll", type=float, default=0.0, help="deg, robot turned on the mounting plate (0)")
    args = parser.parse_args()

    T_wb = mount(args.frame_z / 1000.0, math.radians(args.mount_roll))
    p = np.array(args.xyz) / 1000.0
    pw = to_world(p, args.frame)
    if args.camera is not None:
        ox, oy = args.offset
        print(f"camera {args.camera:.0f} mm above x {args.xyz[0]:+.1f}  y {args.xyz[1]:+.1f}  z {args.xyz[2]:+.1f} mm "
              f"in '{args.frame}' (world z {pw[2] * 1000:.0f} mm)"
              + (f", {ox:+.0f} {oy:+.0f} mm to the side, aimed at it" if ox or oy else ", looking straight down"))
        s, why = solve_camera(p, args.camera / 1000.0, args.frame, args.image_rot, np.array(args.offset) / 1000.0,
                              args.posture, args.near, T_wb)
        if s is None:
            print(f"NO SOLUTION: {why}")
            return
        print_solution(s, "image rotation")
        C = camera_world(s["q"], T_wb)
        d = pw - C[:3, 3]
        print(f"  check: camera at world {np.round(C[:3, 3] * 1000, 1)} mm, target "
              f"{np.linalg.norm(d - (d @ C[:3, 2]) * C[:3, 2]) * 1000:.2f} mm off the optical axis")
        return

    x, y, z = args.xyz
    print(f"flange at x {x:+.1f}  y {y:+.1f}  z {z:+.1f} mm in '{args.frame}' (world z {pw[2] * 1000:.0f} mm), "
          f"pointing down" + (f", yaw {args.yaw:+.1f} deg" if args.yaw is not None else ""))
    if args.all:
        T = np.linalg.inv(T_wb) @ homog(rot_z(math.radians(args.yaw or 0.0)) @ R_DOWN, pw)
        valid, rejected = solve_pose(T[:3, 3], T[:3, :3], args.near)
        if not valid:
            print("NO SOLUTION: out of reach or outside the joint limits")
            return
        print(f"\n{len(valid)} solution(s), ROS joint angles in deg, nearest to --near first:")
        print("    " + "".join(f"{j:>9}" for j in JOINTS) + "   pendant J3   configuration")
        for i, s in enumerate(valid):
            q = np.degrees(s["q"])
            print(f"{'->' if i == 0 else '  '}  " + "".join(f"{v:9.2f}" for v in q) + f"   {q[2] - q[1]:10.2f}   {s['name']}")
        for r in rejected:
            print(f"    (not possible: {r['name']}: {r['why']})")
        return
    s, why = solve_flange(p, args.frame, args.yaw, args.posture, args.near, T_wb)
    if s is None:
        print(f"NO SOLUTION: {why}")
        return
    print_solution(s, "yaw")
    F = fk_world(s["q"], T_wb)
    print(f"  check: flange at world {np.round(F[:3, 3] * 1000, 1)} mm, tool axis {np.round(F[:3, 0], 3)}")


if __name__ == "__main__":
    main()
