#!/usr/bin/env python3
"""Show the current position of the LR Mate 200iD in FANUC WORLD
coordinates.

Shows the tool flange (no tool mounted, UTOOL 0) like the teach pendant:
X/Y/Z in mm, W/P/R in deg, plus the joint angles.

Sources:
  ros  - from tf while the MoveIt / driver launch runs (also the position
         in the cell frame "world")
  rmi  - directly from the controller over RMI, only while ROS is NOT
         connected to the robot (values in the controller's active
         UFRAME / UTOOL; WORLD only with UFRAME 0)
  auto - ros if available, else rmi (default)

  P=~/NeuroStun/tools/actual_position.py
  uv run --project ~/NeuroStun python $P            # Enter = update, q = quit
  uv run --project ~/NeuroStun python $P --once     # print once
  uv run --project ~/NeuroStun python $P --loop     # print continuously
  uv run --project ~/NeuroStun python $P --source rmi --ip 192.168.5.100

"""

import argparse
import json
import math
import socket
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))   # repo root, for cell_config.py
from cell_config import CONFIG  # noqa: E402  (config.yaml)

FANUC_WORLD = "wbase"  # URDF frame at the origin of FANUC WORLD (base_link + 330 mm)
TCP = "flange"  # tool flange (no tool mounted)
ORIENTATION = "fanuc_flange"  # FANUC tool orientation (tool W/P/R = 0)
CELL = "world"  # cell (floor centre of the frame)
JOINTS = ["J1", "J2", "J3", "J4", "J5", "J6"]


def quat_to_wpr(x, y, z, w):
    """Quaternion -> FANUC W/P/R [deg] (R = Rz(R) * Ry(P) * Rx(W))."""
    r20 = 2 * (x * z - w * y)
    r21 = 2 * (y * z + w * x)
    r22 = 1 - 2 * (x * x + y * y)
    r10 = 2 * (x * y + w * z)
    r00 = 1 - 2 * (y * y + z * z)
    wd = math.degrees(math.atan2(r21, r22))
    pd = math.degrees(math.asin(max(-1.0, min(1.0, -r20))))
    rd = math.degrees(math.atan2(r10, r00))
    return wd, pd, rd


def print_block(title, pos, joints, extra=""):
    x, y, z, w, p, r = pos
    print(f"\n{title}  ({time.strftime('%H:%M:%S')})")
    print(f"  X {x:9.1f} mm   Y {y:9.1f} mm   Z {z:9.1f} mm")
    print(f"  W {w:9.2f} deg  P {p:9.2f} deg  R {r:9.2f} deg")
    if joints:
        print("  " + "  ".join(f"{n} {v:8.2f}" for n, v in joints))
    if extra:
        print(extra)


# ---------------------------------------------------------------- ROS (tf)
class RosSource:
    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        from tf2_ros import Buffer, TransformListener

        rclpy.init()
        self.rclpy = rclpy
        self.node = Node("actual_position")
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self.node)
        self.joints = {}
        self.node.create_subscription(JointState, "joint_states", self._on_js, 10)

    def _on_js(self, msg):
        self.joints = dict(zip(msg.name, msg.position))

    def _lookup(self, target, source):
        from rclpy.time import Time

        return self.buffer.lookup_transform(target, source, Time()).transform

    def available(self, timeout=10.0):
        end = time.time() + timeout
        while time.time() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.1)
            if self.joints and self.buffer.can_transform(FANUC_WORLD, TCP, self._now0()):
                return True
        return False

    def _now0(self):
        from rclpy.time import Time

        return Time()

    def read(self):
        # wait for fresh joint values (tf runs in the TransformListener's own thread)
        self.joints = {}
        end = time.time() + 2.0
        while not self.joints and time.time() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
        t = self._lookup(FANUC_WORLD, TCP).translation
        q = self._lookup(FANUC_WORLD, ORIENTATION).rotation
        c = self._lookup(CELL, TCP).translation
        pos = (t.x * 1000, t.y * 1000, t.z * 1000, *quat_to_wpr(q.x, q.y, q.z, q.w))
        # ROS J3 is relative to J2; FANUC J3 = ROS J3 - J2 (as in the driver)
        j = {n: math.degrees(self.joints.get(n, float("nan"))) for n in JOINTS}
        j["J3"] = j["J3"] - j["J2"]
        extra = f"  cell (world): X {c.x*1000:8.1f}  Y {c.y*1000:8.1f}  Z {c.z*1000:8.1f} mm"
        return "FANUC WORLD, tool flange (source: ROS)", pos, [(n, j[n]) for n in JOINTS], extra

    def close(self):
        self.node.destroy_node()
        self.rclpy.shutdown()


# ---------------------------------------------------------------- RMI
class RmiSource:
    def __init__(self, ip):
        c = socket.create_connection((ip, 16001), timeout=5)
        r = self._tx(c, {"Communication": "FRC_Connect"})
        c.close()
        if r.get("ErrorID", 1) != 0:
            raise RuntimeError(f"RMI connection refused: {r}")
        self.sock = socket.create_connection((ip, r["PortNumber"]), timeout=5)

    @staticmethod
    def _tx(sock, msg):
        sock.sendall((json.dumps(msg) + "\r\n").encode())
        buf = b""
        while not buf.endswith(b"\r\n"):
            chunk = sock.recv(4096)
            if not chunk:
                raise RuntimeError("RMI connection closed")
            buf += chunk
        return json.loads(buf.decode())

    def read(self):
        cart = self._tx(self.sock, {"Command": "FRC_ReadCartesianPosition", "Group": 1})
        jnt = self._tx(self.sock, {"Command": "FRC_ReadJointAngles", "Group": 1})
        p, cfg = cart["Position"], cart["Configuration"]
        pos = (p["X"], p["Y"], p["Z"], p["W"], p["P"], p["R"])
        joints = [(n, jnt["JointAngle"][n]) for n in JOINTS]
        uf, ut = cfg["UFrameNumber"], cfg["UToolNumber"]
        frame = "FANUC WORLD" if uf == 0 else f"USER FRAME {uf} (not WORLD!)"
        return f"{frame}, UTOOL {ut} (source: RMI)", pos, joints, ""

    def close(self):
        try:
            self._tx(self.sock, {"Communication": "FRC_Disconnect"})
        finally:
            self.sock.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", choices=["auto", "ros", "rmi"], default="auto",
                    help="where the pose is read (default auto: ros, else rmi)")
    ap.add_argument("--ip", default=str(CONFIG["robot"]["ip"]),
                    help="IP of the robot controller (rmi only; default: robot.ip of config.yaml)")
    ap.add_argument("--loop", action="store_true", help="print continuously (Ctrl+C ends)")
    ap.add_argument("--once", action="store_true", help="print once and end")
    ap.add_argument("--rate", type=float, default=2.0, help="updates per second with --loop")
    args = ap.parse_args()

    src = None
    if args.source in ("auto", "ros"):
        try:
            src = RosSource()
            if not src.available():
                src.close()
                src = None
                if args.source == "ros":
                    sys.exit("ROS: no data (is the launch running? tf world / flange there?)")
        except ImportError:
            if args.source == "ros":
                raise
            src = None
    if src is None:
        try:
            src = RmiSource(args.ip)
        except (OSError, RuntimeError) as e:
            sys.exit(f"RMI: no connection to {args.ip}: {e}\n"
                     "(If ROS is connected to the robot, use --source ros.)")

    # default: update on key press (without a terminal, e.g. in a pipe: print once)
    on_key = not args.loop and not args.once and sys.stdin.isatty()
    try:
        while True:
            try:
                print_block(*src.read())
            except Exception as e:  # e.g. connection briefly lost: do not stop
                print(f"\nreading failed: {e}")
            if args.loop:
                time.sleep(1.0 / args.rate)
            elif on_key:
                key = input("\n[Enter] update, [q] + Enter quit: ").strip().lower()
                if key in ("q", "quit", "exit"):
                    break
            else:
                break
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        src.close()


if __name__ == "__main__":
    main()
