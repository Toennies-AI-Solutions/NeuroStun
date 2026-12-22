#!/usr/bin/env python3
"""Head pose follower: follow the piglet like follow_target_head_orientation.py,
with the camera tilted with the head: straight down while the piglet stands normally,
turned with the head when it lowers or lifts it.

The image centre stays on the neck: the camera is --distance (300 mm)
from the neck point and aimed at it, as always. Only where on that
sphere round the neck it sits changes: it is tilted by the head's pitch
minus the standing pitch, along the piglet's heading:

    pitch = angle of the line neck -> nose below the horizontal
            (3D neck and nose of the same message, table frame)
    camera = neck + --distance x (sin(t) cos(h), sin(t) sin(h), cos(t))
             t = tilt = pitch - STANDING_PITCH (at most --tilt-max),
             h = heading (neck -> nose in the table plane, see
             follow_target_head_orientation.py)

- Standing normally (all four feet on the ground): the line neck -> nose
  is STANDING_PITCH (42 deg) below the horizontal (measured, bag
  20261222_092244: median 42.2 deg with the piglet dummy still, 3D depth
  converted from range to Z; 46 deg before, with the range taken as Z,
  the nose read too low); tilt 0,
  straight down, exactly as follow_target_head_orientation.py.
- Head lower than that (nose towards the ground, e.g. eating): the
  camera moves towards the face by the difference and looks back at the
  neck, the nose at the top of the image.
- Head higher than that (head lifted): the camera tilts the other way,
  over the back.
- The tilt is limited to +-TILT_MAX (--tilt-max) from the vertical.
- Standing zone: a head pitch within PITCH_DEADBAND of STANDING_PITCH
  is tilt 0 (straight down), so the camera always ends straight down
  when the head is back at standing.
- Tilt step: outside the standing zone, a tilt less than TILT_STEP from
  the last sent one does not move the robot by itself and is not
  applied with a move for the position either (as the orientation's
  --yaw-deadband); a larger change, or back to 0, moves it even inside
  --deadband.
- The pitch is only measured from 3D points (both heights measured);
  2D points and 3D points without a nose keep the last tilt.
- Not reachable with the full tilt (or a joint closer than MIN_MARGIN
  to its limit): 2/3 and 1/3 of it are tried, then straight down with
  the orientation search of follow_target_head_orientation.py.
- Laser (red / green) as in follow_target_head_orientation.py: it uses the
  camera axis, which still goes through the neck.

All options of follow_target.py and follow_target_head_orientation.py,
except --offset (the tilt sets the camera's side offset). Own option:
--tilt-max DEG (default TILT_MAX).

Run (like follow_target_head_orientation.py, the camera MoveIt config and the
publishers running):
    uv run --project ~/NeuroStun python -u ~/NeuroStun/ruckig/follow_target_head_pose.py \\
        --real --speed 0.1
"""

import argparse
import math
import sys

import numpy as np
import tf2_ros

import follow_target as ft
import follow_target_head_orientation as fo

TILT_MAX = 30.0           # deg, default --tilt-max: the camera at most this far from the vertical
STANDING_PITCH = 42.0     # deg, head pitch of the piglet standing normally: camera straight down (tilt 0)
PITCH_DEADBAND = 5.0      # deg, head pitch within this of STANDING_PITCH: tilt 0 (straight down)
TILT_STEP = 3.0           # deg, a smaller change of the tilt does not move the robot by itself
TILT_TRIES = (1.0, 2.0 / 3.0, 1.0 / 3.0)   # fractions of the wanted tilt tried before straight down

tilt_max = TILT_MAX       # deg, --tilt-max (parsed in main())


class HeadPoseFollower(fo.OrientationFollower):
    """OrientationFollower with the camera tilted by the head's pitch
    minus STANDING_PITCH (see the module docstring).
    """

    def __init__(self, args):
        """OrientationFollower, plus the tilt."""
        super().__init__(args)
        self.pitch = None         # deg, head pitch (nose below the neck > 0) of the last 3D point with a nose
        self.cmd_tilt = 0.0       # deg, tilt wanted for the next move (handle_point())
        self.sent_tilt = None     # deg, cmd_tilt of the last sent trajectory
        self.view_tilt = 0.0      # deg, tilt of the pose straight_pose() / tool_xyzt() use (set in solve())

    def startup(self):
        """OrientationFollower.startup(), then print the tilt."""
        super().startup()
        print(f"head pose: camera {self.args.distance:.0f} mm from the neck, aimed at it, tilted by the "
              f"head's pitch minus {STANDING_PITCH:g} deg (standing) along the heading (at most {tilt_max:g} deg, "
              f"0 within {PITCH_DEADBAND:g} deg of standing, step {TILT_STEP:g} deg)")

    def view_offset(self):
        """Camera minus the neck (m, table) of the pose without the
        wrist tilt: --distance along the direction tilted view_tilt
        from the vertical towards the heading (straight down without a
        heading).

        """
        t = math.radians(self.view_tilt)
        h = self.cmd_heading
        if h is None or t == 0.0:
            return np.array([0.0, 0.0, self.args.distance]) / 1000.0
        u = np.array([math.sin(t) * math.cos(h), math.sin(t) * math.sin(h), math.cos(t)])
        return u * self.args.distance / 1000.0

    def handle_point(self, msg):
        """Update the head's pitch from a 3D point with a nose, choose
        the tilt (PITCH_DEADBAND, TILT_STEP), then OrientationFollower.handle_point()
        (orientation, laser, follow the neck).

        """
        if self.last_source == "3d" and msg.nose_valid:
            try:
                neck = self.to_table_mm(msg)
                nose = self.to_table_mm_point(msg.header, msg.nose)
            except tf2_ros.TransformException:
                neck = None
            if neck is not None:
                d = nose - neck
                if np.linalg.norm(d) >= fo.MIN_HEAD_MM:
                    self.pitch = math.degrees(math.atan2(-d[2], math.hypot(d[0], d[1])))
        dev = 0.0 if self.pitch is None else self.pitch - STANDING_PITCH
        want = 0.0 if abs(dev) <= PITCH_DEADBAND else max(-tilt_max, min(tilt_max, dev))
        last = 0.0 if self.sent_tilt is None else self.sent_tilt
        tilted = abs(want - last) > TILT_STEP or (want == 0.0 and last != 0.0)   # back to standing: always 0
        self.cmd_tilt = want if tilted else last
        deadband = self.args.deadband
        if tilted:
            self.args.deadband = (0.0, 0.0)     # tilted: move even if the position is inside --deadband
        try:
            res = super().handle_point(msg)
        finally:
            self.args.deadband = deadband
        if res is None:
            self.sent_tilt = self.cmd_tilt
        return res

    def solve(self, x, y, z, pos0):
        """IK with the camera tilted by cmd_tilt (TILT_TRIES of it if
        the full tilt is out of reach or a joint comes closer than
        MIN_MARGIN to its limit), the image turned to the piglet's
        orientation; else straight down as
        OrientationFollower.solve().

        """
        if self.cmd_tilt != 0.0 and self.cmd_heading is not None:
            goal = self.table_to_base((x, y, z))
            turn = math.degrees(self.cmd_heading) - 90.0          # nose at the top of the image
            for f in TILT_TRIES:
                self.view_tilt = self.cmd_tilt * f
                s, _ = self.solve_at((x, y, z), turn, pos0)
                if s is not None and s["margin"] >= fo.MIN_MARGIN:
                    return s, "", goal
        self.view_tilt = 0.0
        return super().solve(x, y, z, pos0)

    def status(self):
        """Print the head's pitch and the tilt, then
        OrientationFollower's status line.

        """
        pitch = "no 3D nose yet" if self.pitch is None else f"head pitch {self.pitch:+4.0f} deg"
        print(f"[{pitch}, tilt wanted {self.cmd_tilt:+4.0f}, used {self.view_tilt:+4.0f} deg] ", end="")
        super().status()


def main():
    """Parse --tilt-max and --yaw-deadband, then run follow_target.main()
    with HeadPoseFollower.

    """
    global tilt_max
    p = argparse.ArgumentParser(add_help=False)
    p.add_argument("--tilt-max", type=float, default=TILT_MAX)
    p.add_argument("--yaw-deadband", type=float, default=fo.YAW_DEADBAND)
    own, rest = p.parse_known_args()
    if not 0.0 <= own.tilt_max <= 60.0:
        sys.exit("--tilt-max must be between 0 and 60 deg (the laser check needs the camera within 60 deg of the "
                 "vertical)")
    if own.yaw_deadband < 0:
        sys.exit("--yaw-deadband must be >= 0 (0 = off)")
    if any(a == "--offset" or a.startswith("--offset=") for a in rest):
        sys.exit("--offset does not work here: the tilt sets the camera's side offset")
    tilt_max = own.tilt_max
    fo.yaw_deadband = own.yaw_deadband
    sys.argv = [sys.argv[0]] + rest
    if "-h" in rest or "--help" in rest:
        print(__doc__)
    ft.FollowTarget = HeadPoseFollower          # follow_target.main() creates the node from this name
    print(f"orientation: camera turned so that the nose (TargetPoints.nose) is at the top of the image; "
          f"deadband {fo.yaw_deadband:g} deg")
    ft.main()


if __name__ == "__main__":
    main()
