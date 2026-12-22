#!/usr/bin/env python3
"""Show in RViz where the 3D camera reaches the piglet, plus the 2D
cameras projected onto the same plane.

Neck plane = table + --neck (world frame, z up). On a grid of this
plane (--step) the wall IK (../kinematics/inverse_kinematics_wall.py)
checks whether the 3D camera can be straight above the point at
--follow (following) for EVERY image rotation (--rot-step steps). IK
only: joint limits, no collision check.

    green   reachable when following
    red     the 2D cameras (--cameras x y, world) projected straight
            down onto the neck plane, with a label

Published as MarkerArray on /reach_points (frame world, latched); the
wall MoveIt config's RViz has the display "Reach points" for it.
The area (m2) is printed at the start. Ctrl+C ends it.

Run (two terminals, in both first:
    source /opt/ros/jazzy/setup.bash && source ~/ws_fanuc/install/setup.bash)

    Terminal 1 - wall MoveIt config with RViz (simulation is enough):
        ros2 launch fanuc_lrmate200id_camera_wall_moveit_config \\
            lrmate200id_camera_wall_moveit.launch.py use_mock:=true

    Terminal 2 - this script (takes about half a minute to compute):
        uv run --project ~/NeuroStun python ~/NeuroStun/tools/show_reach.py
        # other table height and camera positions:
        uv run --project ~/NeuroStun python ~/NeuroStun/tools/show_reach.py --table 0.80 \\
            --cameras -0.40 0.45 0.40 0.45

If the points do not show: tick the display "Reach points" in RViz (or
Add -> By topic -> /reach_points -> MarkerArray).

Options (m unless noted):
    --table     table surface above the floor (default: TABLE_Z of the
                wall IK = table.height of config.yaml, 0.640)
    --neck      neck above the table (default: detection.target_height
                of config.yaml)
    --follow    camera above the neck when following (default:
                follow.distance_mm of config.yaml)
    --cameras   x y of each 2D camera in world, any number of pairs
                (default: cameras.ceiling_2d.positions of
                config.yaml); --cameras without values: none
    --step      grid step (default 0.025)
    --rot-step  deg, image rotations checked (default 30)
"""

import argparse
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "kinematics"))   # ~/NeuroStun/kinematics
import inverse_kinematics_wall as ik  # noqa: E402
from cell_config import CONFIG  # noqa: E402  (config.yaml; repo root on sys.path by the IK)

CAMERAS = [v for p in CONFIG["cameras"]["ceiling_2d"]["positions"] for v in p[:2]]   # x y of each 2D camera (world)
NECK = CONFIG["detection"]["target_height"]          # m, neck above the table
FOLLOW = CONFIG["follow"]["distance_mm"] / 1000.0    # m, camera above the neck when following
X_RANGE = (-1.15, 1.15)               # m, world x of the grid
Y_RANGE = (-1.0, 1.0)                 # m, world y of the grid (beyond the reach on both sides)
TOPIC = "reach_points"

args = None                           # parsed options, also used by the Pool workers (fork)


def reachable(t, distance):
    """True if the 3D camera can be `distance` straight above point t
    (world, m) for every image rotation.

    """
    return all(ik.solve_camera(t, distance, frame="world", image_rot_deg=a)[0] is not None
               for a in np.arange(-180.0, 180.0, args.rot_step))


def row(y):
    """One grid row at world y: [(point, follow ok), ...]."""
    z = args.table + args.neck
    return [((x, y, z), reachable((x, y, z), args.follow))
            for x in np.arange(X_RANGE[0], X_RANGE[1] + 1e-9, args.step)]


def main():
    """Compute the grid, print the area and publish the markers until
    Ctrl+C.

    """
    global args
    p = argparse.ArgumentParser(description="reach of the 3D camera + 2D camera points in RViz (/reach_points)")
    p.add_argument("--table", type=float, default=ik.TABLE_Z, help="m, table surface above the floor")
    p.add_argument("--neck", type=float, default=NECK, help="m, neck above the table")
    p.add_argument("--follow", type=float, default=FOLLOW, help="m, camera above the neck when following")
    p.add_argument("--cameras", type=float, nargs="*", default=CAMERAS, metavar="X_Y",
                   help="x y of each 2D camera in world (pairs); without values: none")
    p.add_argument("--step", type=float, default=0.025, help="m, grid step")
    p.add_argument("--rot-step", type=float, default=30.0, help="deg, image rotations checked")
    args = p.parse_args()
    if len(args.cameras) % 2:
        p.error("--cameras needs x y pairs")
    cams = [tuple(args.cameras[i:i + 2]) for i in range(0, len(args.cameras), 2)]
    z = args.table + args.neck

    print(f"computing the reach on the neck plane (table {args.table * 1000:.0f} mm + neck {args.neck * 1000:.0f} mm "
          f"= {z * 1000:.0f} mm above the floor) ...", flush=True)
    with Pool() as pool:
        cells = [c for r in pool.map(row, np.arange(Y_RANGE[0], Y_RANGE[1] + 1e-9, args.step)) for c in r]
    follow = [t for t, f in cells if f]
    a = args.step ** 2
    print(f"follow {args.follow * 100:.0f} cm (green) {len(follow) * a:.2f} m2")
    for i, (x, y) in enumerate(cams):
        where = "green" if reachable((x, y, z), args.follow) else "outside"
        print(f"2D camera {i + 1} at x {x:+.2f} y {y:.2f}: projection on the neck plane is {where}")

    import rclpy
    from geometry_msgs.msg import Point
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from visualization_msgs.msg import Marker, MarkerArray

    def marker(ns, i, typ, rgba, scale):
        m = Marker()
        m.header.frame_id = "world"
        m.ns, m.id, m.type, m.action = ns, i, typ, Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = scale
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        return m

    def points(ns, pts, rgba):
        m = marker(ns, 0, Marker.POINTS, rgba, (0.008, 0.008, 0.0))
        m.points = [Point(x=float(q[0]), y=float(q[1]), z=float(q[2])) for q in pts]
        return m

    markers = [points("follow", follow, (0.0, 1.0, 0.0, 1.0))]
    for i, (x, y) in enumerate(cams):
        s = marker("camera_projection", i, Marker.SPHERE, (1.0, 0.0, 0.0, 1.0), (0.03, 0.03, 0.03))
        s.pose.position.x, s.pose.position.y, s.pose.position.z = x, y, z
        t = marker("camera_projection_label", i, Marker.TEXT_VIEW_FACING, (1.0, 1.0, 1.0, 1.0), (0.0, 0.0, 0.04))
        t.pose.position.x, t.pose.position.y, t.pose.position.z = x, y, z + 0.05
        t.text = f"2D camera {i + 1}: x {x:+.2f} y {y:.2f}"
        markers += [s, t]

    rclpy.init()
    node = rclpy.create_node("show_reach")
    pub = node.create_publisher(MarkerArray, TOPIC, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    clear = Marker()
    clear.action = Marker.DELETEALL                   # remove the points of an earlier run
    msg = MarkerArray(markers=[clear] + markers)
    print(f"published on /{TOPIC} (RViz display 'Reach points'); Ctrl+C = end")
    try:
        while rclpy.ok():
            stamp = node.get_clock().now().to_msg()
            for m in msg.markers:
                m.header.stamp = stamp
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=2.0)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
