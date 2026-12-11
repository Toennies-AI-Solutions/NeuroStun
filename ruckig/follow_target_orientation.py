#!/usr/bin/env python3
"""Follow the marten like follow_target.py and turn the
camera with the marten's orientation.

Same as follow_target.py (2D/3D following, deadband, collision check,
all its options), plus the orientation:

    orientation of the marten = direction neck -> nose in the table
        plane (x-y of the table frame, see follow_target)
    the camera (still --distance above the neck, looking straight
        down) is turned about the vertical so that the nose points to
        the TOP of the 3D camera image

The publishers (ids_2d_target_pub.py, ids_3d_target_pub.py) send the
neck and the nose of the same frame in ONE message,
custom_msgs/TargetPoints (point = neck, nose, nose_valid), on
/target_point_2d and /target_point_3d; the nose is calculated exactly
like the neck. The follower reads both from the message it follows.

- No nose with the neck point (not detected, below --conf-thr of the
  publisher, or closer than MIN_HEAD_MM to the neck): the camera keeps
  its last orientation and only the position follows. Before the first
  nose the image rotation is chosen as in follow_target.py.
- Orientation deadband: a change of less than --yaw-deadband (default
  YAW_DEADBAND, 3 deg) does not move the robot by itself (like
  --deadband for the position); a larger one moves it even if the
  position is inside --deadband. --yaw-deadband 0 = off.
- Not every orientation is reachable: turning the image about the
  vertical drives J4..J6 (mostly J6) towards their limits, and how
  much of the circle is reachable depends on where the marten is
  (posture A). Outside the reachable range the nearest reachable
  orientation (STEP_DEG steps, MIN_MARGIN deg from every joint limit)
  is taken, preferring the side the camera is on (HYSTERESIS); if none
  keeps MIN_MARGIN (edge of the reach), the point is skipped and the
  robot stays at the edge, as in follow_target.py. Another orientation
  is only taken if it gains at least ft.MARGIN_GAIN (2 deg) over the
  wanted one: at the edge of the reach J1..J5 set the margin, which
  then hardly depends on the orientation (the camera would turn
  ~100 deg and back for 0.3 deg more margin); then it is skipped
  as well and the camera keeps its orientation. The same if the
  wanted orientation is out of reach (the position is: J4 / J6 reach
  every orientation; others are just reachable through the camera's
  7 mm off the flange axis, and the camera would turn 120-180 deg).
  The status line shows the marten's and the camera's orientation (deg
  in the table frame, 0 = +x, 90 = +y).

Run (like follow_target.py, the camera MoveIt config and the publishers
running):
    uv run --project ~/NeuroStun python -u ~/NeuroStun/ruckig/follow_target_orientation.py \
        --real --speed 0.1

All follow_target.py options work.
Its own option: --yaw-deadband DEG (default 3; 0 = off). The other
values above are constants at the top of the file. 
"""

import argparse
import math
import sys

import tf2_ros

import follow_target as ft

YAW_DEADBAND = 3.0        # deg, a smaller change of the marten's orientation does not move the robot by itself
MIN_HEAD_MM = 20.0        # mm (x-y), neck and nose closer than this: orientation too uncertain, not used
MIN_MARGIN = ft.MIN_MARGIN   # deg, an orientation is only taken if every joint stays this far from its limit
STEP_DEG = 10             # deg, steps of the image rotation tried around the wanted one if it is not reachable
STEPS = sorted(range(-180, 180, STEP_DEG), key=lambda s: (abs(s), s))   # 0, -10, 10, -20, 20, ...
HYSTERESIS = 0.5          # unreachable orientation: cost = |deg from the wanted| + this x |deg from the current camera|

Base = ft.FollowTarget
yaw_deadband = YAW_DEADBAND   # deg, --yaw-deadband (parsed in main())


class OrientationFollower(Base):
    """FollowTarget in camera mode that also turns the camera so the
    marten's nose is at the top of the image.
    """

    def __init__(self, args):
        """Set up FollowTarget (its subscriptions pass the TargetPoints
        messages unconverted, see main()).

        """
        super().__init__(args)
        self.heading = None          # rad, wanted: direction neck -> nose (table x-y); None = no nose yet
        self.sent_heading = None     # self.heading of the last sent trajectory
        self.ostats = {"points": 0, "nose": 0}

    def handle_point(self, msg):
        """Update the wanted orientation from the nose in this message,
        then follow the neck as FollowTarget does.

        """
        self.ostats["points"] += 1
        if msg.nose_valid:                              # TargetPoints with a nose
            try:
                nose = self.to_table_mm_point(msg.header, msg.nose)
                d = nose[:2] - self.to_table_mm(msg)[:2]
            except tf2_ros.TransformException:
                d = None
            if d is not None and math.hypot(*d) >= MIN_HEAD_MM:
                self.heading = math.atan2(d[1], d[0])
                self.ostats["nose"] += 1
        turned = self.heading is not None and (self.sent_heading is None or abs(
            ft.wrap(self.heading - self.sent_heading)) > math.radians(yaw_deadband))
        deadband = self.args.deadband
        if turned:
            self.args.deadband = (0.0, 0.0)     # turned: move even if the position is inside --deadband
        try:
            res = super().handle_point(msg)
        finally:
            self.args.deadband = deadband
        if res is None and self.heading is not None:
            self.sent_heading = self.heading
        return res

    def solve(self, x, y, z, pos0):
        """IK with the camera turned to the marten's orientation (nose
        at the top of the image).

        1. the wanted orientation, if every joint keeps MIN_MARGIN from
           its limit;
        2. else, of the orientations in STEP_DEG steps that keep
           MIN_MARGIN and gain at least ft.MARGIN_GAIN over the wanted
           one, the one nearest to the wanted one;
           HYSTERESIS: one nearer to the current camera orientation is
           preferred (otherwise, with the marten facing away from the
           robot, the camera would swing between both ends of the
           reachable range);
        3. none keeps MIN_MARGIN, or the wanted orientation is out of
           reach (edge of the reach): skipped, the robot stays at the
           edge (as FollowTarget.solve()).
        Without an orientation yet: as FollowTarget.solve().

        """
        if self.heading is None:
            return super().solve(x, y, z, pos0)
        # table frame, z up, camera looking straight down: image up (-Y) along the heading <=> image X axis (the
        # turn of follow_target) at heading - 90 deg
        goal = self.table_to_base((x, y, z))                                   # target point, base_link, m
        want = math.degrees(self.heading) - 90.0

        def view(step):
            """IK with the image rotated `step` deg away from the wanted
            orientation: (solution or None, why).

            """
            return self.solve_at((x, y, z), want + step, pos0)

        s, why = view(0)
        if s is not None and s["margin"] >= MIN_MARGIN:
            return s, "", goal
        if s is None:
            # the wanted orientation out of reach: the position is (J4 / J6 reach every orientation); others are
            # just reachable through the camera's 7 mm off the flange axis, and the camera would turn 120-180 deg there
            # and back at every few mm (far corner). Edge of the reach
            return None, why, goal
        # another orientation only if it gains ft.MARGIN_GAIN: at the edge of the reach J1..J5 set the margin and
        # it hardly depends on the orientation (J3 below wbase: 9.9 wanted, 10.2 at 100 deg away), so the camera
        # would turn ~100 deg and back for a few tenths of a degree
        need = max(MIN_MARGIN, s["margin"] + ft.MARGIN_GAIN)
        cands = [s]
        cur = self.camera_heading()
        good = []
        for step in STEPS[1:]:
            s, w = view(step)
            if s is None:
                why = w or why
                continue
            cands.append(s)
            if s["margin"] >= need:
                cost = abs(step)
                if cur is not None:
                    cost += HYSTERESIS * abs(math.degrees(ft.wrap(self.heading + math.radians(step) - cur)))
                good.append((cost, s))
        if good:
            return min(good, key=lambda c: c[0])[1], "", goal
        # no orientation keeps MIN_MARGIN: the whole circle (10 deg steps) is tried, so FollowTarget.solve() would
        # only try it again and skip as well
        return None, (self.edge_why(cands) if cands else why), goal

    def camera_heading(self):
        """Direction of the top of the image (rad, table x-y) for the
        measured joints, or None.

        """
        if self.joint_pos is None or self.T_fl_cam is None:
            return None
        up = self.T_table_base[:3, :3] @ -self.camera_pose(self.joint_pos)[:3, 1]     # base_link -> table
        return math.atan2(up[1], up[0])

    def status(self):
        """Print the orientation (marten, camera, difference, points
        with a nose), then FollowTarget's status line.

        """
        st = self.ostats
        if self.heading is None:
            text = "orientation: no nose yet"
        else:
            cam = self.camera_heading()
            text = f"marten {math.degrees(self.heading):+4.0f} deg"
            if cam is not None:
                text += (f", camera {math.degrees(cam):+4.0f} deg "
                         f"(diff {math.degrees(ft.wrap(cam - self.heading)):+4.0f})")
        print(f"[{text}, nose {st['nose']}/{st['points']}] ", end="")
        self.ostats = {"points": 0, "nose": 0}
        super().status()


def main():
    """Run follow_target.main() with OrientationFollower.

    """
    global yaw_deadband
    p = argparse.ArgumentParser(add_help=False)
    p.add_argument("--yaw-deadband", type=float, default=YAW_DEADBAND)
    own, rest = p.parse_known_args()
    if own.yaw_deadband < 0:
        sys.exit("--yaw-deadband must be >= 0 (0 = off)")
    yaw_deadband = own.yaw_deadband
    sys.argv = [sys.argv[0]] + rest
    if "-h" in rest or "--help" in rest:
        print(__doc__)
    ft.FollowTarget = OrientationFollower       # follow_target.main() creates the node from this name
    print(f"orientation: camera turned so that the nose (TargetPoints.nose) is at the top of the image; "
          f"deadband {yaw_deadband:g} deg")
    ft.main()


if __name__ == "__main__":
    main()
