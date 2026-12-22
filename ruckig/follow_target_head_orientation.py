#!/usr/bin/env python3
"""Follow the piglet like follow_target.py and turn the
camera with the piglet's orientation.

Same as follow_target.py (2D/3D following, deadband, collision check,
all its options), plus the orientation:

    orientation of the piglet = direction neck -> nose in the table
        plane (x-y of the table frame, see follow_target)
    the camera (still --distance above the neck, looking straight
        down) is turned about the vertical so that the nose points to
        the TOP of the 3D camera image

The publishers (ids_2d_target_pub.py, ids_3d_target_pub.py) send the
neck and the nose of the same frame in ONE message,
custom_msgs/TargetPoints (neck, nose, nose_valid), on
/target_point_2d and /target_point_3d; the nose is calculated exactly
like the neck. The follower reads both from the message it follows.

- No nose with the neck point (not detected, below --conf-thr of the
  publisher, or closer than MIN_HEAD_MM to the neck): the camera keeps
  its last orientation and only the position follows. Before the first
  nose the image rotation is chosen as in follow_target.py.
- Orientation deadband: a change of less than --yaw-deadband (default
  YAW_DEADBAND, 3 deg) does not move the robot by itself (like
  --deadband for the position) and is not applied with a move for the
  position either (that keeps the last sent orientation); a larger one
  moves it even if the position is inside --deadband. --yaw-deadband
  0 = off.
- Not every orientation is reachable: turning the image about the
  vertical drives J4..J6 (mostly J6) towards their limits, and how
  much of the circle is reachable depends on where the piglet is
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
  The status line shows the piglet's and the camera's orientation (deg
  in the table frame, 0 = +x, 90 = +y).
- Two lasers: the green one on RO[GREEN_RO] (8) marks the still
  piglet's neck, the red one on RO[RED_RO] (7) is ON while following,
  i.e. whenever the green one is OFF (never both ON: the one that goes
  OFF is switched first, the other once that was confirmed).
  Green: ON once, for LASER_ON_TIME s without a
  break, the camera axis (camera_optical, from the measured joints)
  has hit the neck: where the axis reaches the height of the (filtered)
  3D neck point it is at most LASER_TOL_MM (x-y, table frame) from it,
  AND the piglet is still (line fit through the raw 3D neck points of
  the last LASER_STILL_TIME s: at most LASER_STILL_MM_S).
  The axis, not the camera position: the follower aims the axis at the
  neck and tilts the camera near the wrist singularity (2.9 deg moved
  the camera position 15 mm at 300 mm). OFF as soon as the axis is more
  than LASER_OFF_MM from the neck or the piglet moves, when no 3D neck
  point came for LASER_MAX_AGE s (2D points never switch it on: too
  coarse) and at the start. Both lasers OFF while a hand is seen in
  the 3D image (follow_target.py: hand_seen(), the robot is stopped)
  and when the program ends (also after Ctrl+C or an error).
  Checked every LASER_EVERY s; an RO is only set when its state
  changes, through /fanuc_gpio_controller/set_bool_io.
  Without --real (mock) the ROs are not switched,
  the status line only shows which laser would be ON.

Run (like follow_target.py, the camera MoveIt config and the publishers
running):
    uv run --project ~/NeuroStun python -u ~/NeuroStun/ruckig/follow_target_head_orientation.py \
        --real --speed 0.1

All follow_target.py options work.
Its own option: --yaw-deadband DEG (default 3; 0 = off). The other
values above are constants at the top of the file. 
"""

import argparse
import math
import sys
import time
from collections import deque

import numpy as np
import rclpy
import tf2_ros
from fanuc_msgs.srv import SetBoolIO

import follow_target as ft

YAW_DEADBAND = 3.0        # deg, a smaller change of the piglet's orientation does not move the robot by itself
MIN_HEAD_MM = 20.0        # mm (x-y), neck and nose closer than this: orientation too uncertain, not used
MIN_MARGIN = ft.MIN_MARGIN   # deg, an orientation is only taken if every joint stays this far from its limit
STEP_DEG = 10             # deg, steps of the image rotation tried around the wanted one if it is not reachable
STEPS = sorted(range(-180, 180, STEP_DEG), key=lambda s: (abs(s), s))   # 0, -10, 10, -20, 20, ...
HYSTERESIS = 0.5          # unreachable orientation: cost = |deg from the wanted| + this x |deg from the current camera|
GREEN_RO = 8              # robot output RO[n] of the green laser: ON over the neck of the still piglet
RED_RO = 7                # robot output RO[n] of the red laser: ON while following (the green one OFF)
LASER_TOL_MM = 3.0        # mm (x-y, table), camera axis at most this far from the neck point ...
# s ... for this long without a break, the piglet still: laser ON (the "still" test keeps it OFF while the camera
# passes over a walking piglet)
LASER_ON_TIME = 0.05
LASER_OFF_MM = 4.0        # mm (x-y), laser ON stays ON until the camera axis is farther than this from the neck
# piglet "still": line fit through the raw 3D neck points of the last LASER_STILL_TIME s (at least LASER_STILL_POINTS)
# at most LASER_STILL_MM_S (x-y). Replayed on the bags of 15.12.2026 (13:49, 14:20, 14:25; 25 robot stops): laser ON
# at the stop (90 %: 90 ms after it; the filter's speed <= 10 mm/s with 0.1 s wait: 350 ms, 90 % 500 ms), 2 instead
# of 7 stops without laser before the next move, no drop-outs while still, never ON while the piglet walks
LASER_STILL_MM_S = 15.0
LASER_STILL_TIME = 0.3    # s
LASER_STILL_POINTS = 5
LASER_MAX_AGE = 0.5       # s, no neck point for longer: laser OFF
LASER_EVERY = 0.05        # s between laser checks
LASER_SRV = "/fanuc_gpio_controller/set_bool_io"

Base = ft.FollowTarget
yaw_deadband = YAW_DEADBAND   # deg, --yaw-deadband (parsed in main())


class OrientationFollower(Base):
    """FollowTarget in camera mode that also turns the camera so the
    piglet's nose is at the top of the image.
    """

    def __init__(self, args):
        """Set up FollowTarget (its subscriptions pass the TargetPoints
        messages unconverted, see main()).

        """
        super().__init__(args)
        self.heading = None          # rad, wanted: direction neck -> nose (table x-y); None = no nose yet
        self.sent_heading = None     # heading of the last sent trajectory
        self.cmd_heading = None      # heading solve() turns the camera to (see handle_point())
        self.ostats = {"points": 0, "nose": 0}
        self.neck = None             # (monotonic time, x y z mm table) of the last 3D neck point
        self.laser_speed = None      # mm/s (x-y), piglet speed at the last laser check (None = unknown)
        self.neck_hist = deque()     # (monotonic time, x, y mm table) of the raw kept 3D points, "still" test
        self.laser_dist = None       # mm (x-y), camera -> neck at the last laser check
        self.laser_want = False      # green laser wanted at the last check (red = not green)
        self.laser_since = None      # monotonic time the camera came within LASER_TOL_MM (green still OFF)
        self.laser_set = {RED_RO: None, GREEN_RO: None}    # state each RO was last set to (None = unknown)
        self.laser_call = None       # (future, ro, value) of the running set_bool_io call
        self.laser_client = self.create_client(SetBoolIO, LASER_SRV)
        self.create_timer(LASER_EVERY, self.update_laser)

    def startup(self):
        """FollowTarget.startup(), then (--real) check the service that
        switches the laser.

        """
        super().startup()
        if self.args.real and not self.laser_client.wait_for_service(timeout_sec=5.0):
            sys.exit(f"service {LASER_SRV} not found: is fanuc_gpio_controller running? "
                     f"(lasers on RO[{RED_RO}] and RO[{GREEN_RO}])")
        print(f"laser: red RO[{RED_RO}] ON while following, green RO[{GREEN_RO}] instead after {LASER_ON_TIME:g} s "
              f"with the camera axis at most {LASER_TOL_MM:g} mm (x-y) from the 3D neck and the piglet still (at most {LASER_STILL_MM_S:g} mm/s), OFF beyond "
              f"{LASER_OFF_MM:g} mm or when it moves"
              + ("" if self.args.real else " (no --real: ROs not switched, status only)"))

    def update_laser(self):
        """Timer: green laser ON once the camera axis (measured joints) has
        been at most LASER_TOL_MM (x-y, table) from a 3D neck point not
        older than LASER_MAX_AGE, with the piglet still (piglet_speed()
        at most LASER_STILL_MM_S), for LASER_ON_TIME s; OFF when the
        axis is farther than LASER_OFF_MM (LASER_TOL_MM while OFF), the
        piglet moves or the neck point is too old. The red laser is ON
        whenever the green one is OFF. send_lasers() sets the ROs.

        """
        self.laser_dist = None
        self.laser_speed = self.piglet_speed()
        if (self.neck is not None and time.monotonic() - self.neck[0] <= LASER_MAX_AGE
                and self.joint_pos is not None and self.T_fl_cam is not None and self.T_table_base is not None):
            C = self.T_table_base @ self.camera_pose(self.joint_pos)
            o, a, n = C[:3, 3] * 1000.0, C[:3, 2], self.neck[1]     # camera (mm, table), viewing direction, neck
            if a[2] < -0.5:                                          # looks down (less than 60 deg from vertical)
                hit = o + (n[2] - o[2]) / a[2] * a                   # the camera axis at the height of the neck
                self.laser_dist = float(np.hypot(*(hit[:2] - n[:2])))
        d = self.laser_dist
        still = self.laser_speed is not None and self.laser_speed <= LASER_STILL_MM_S
        if d is None or not still or self.hand_seen() or d > (LASER_OFF_MM if self.laser_want else LASER_TOL_MM):
            self.laser_want = False
            self.laser_since = None
        elif not self.laser_want:                           # above the neck, laser still OFF: wait LASER_ON_TIME
            now = time.monotonic()
            if self.laser_since is None:
                self.laser_since = now
            self.laser_want = now - self.laser_since >= LASER_ON_TIME
        self.send_lasers()

    def send_lasers(self):
        """Set the next RO whose state differs from the wanted one
        (green = laser_want, red = not laser_want; both OFF while a
        hand is seen, hand_seen()): one call at a time,
        an RO that goes OFF first, so both lasers are never ON together
        (laser_done() sends the next one at once).

        """
        hand = self.hand_seen()                             # safety: hand in the 3D image -> both lasers OFF
        want = {GREEN_RO: self.laser_want and not hand, RED_RO: not self.laser_want and not hand}
        todo = [ro for ro in (RED_RO, GREEN_RO) if want[ro] != self.laser_set[ro]]
        if not todo or self.laser_call is not None:
            return                                          # unchanged, or the last call has not answered yet
        if not self.args.real:
            self.laser_set.update(want)                     # mock: status only
            return
        if not self.laser_client.service_is_ready():
            return                                          # not (yet) there: startup() checks it
        ro = min(todo, key=lambda r: want[r])               # OFF before ON
        req = SetBoolIO.Request()
        req.io_type.type = "RO"
        req.index = ro
        req.value = want[ro]
        future = self.laser_client.call_async(req)
        self.laser_call = (future, ro, want[ro])
        future.add_done_callback(self.laser_done)

    def on_point_3d(self, msg):
        """FollowTarget.on_point_3d(); a kept 3D point (not dropped)
        also goes raw (before any filter) into neck_hist for the
        laser's "still" test.

        """
        try:
            raw = self.to_table_mm(msg)
        except tf2_ros.TransformException:
            raw = None
        before = self.last_3d_at
        super().on_point_3d(msg)
        if raw is not None and self.last_3d_at != before:
            self.neck_hist.append((self.last_3d_at, raw[0], raw[1]))

    def piglet_speed(self):
        """x-y speed of the piglet (mm/s): line fit through the raw 3D
        points of the last LASER_STILL_TIME s; None with fewer than
        LASER_STILL_POINTS of them.

        """
        now = time.monotonic()
        while self.neck_hist and now - self.neck_hist[0][0] > LASER_STILL_TIME:
            self.neck_hist.popleft()
        if len(self.neck_hist) < LASER_STILL_POINTS:
            return None
        h = np.array(self.neck_hist)
        slope = np.polyfit(h[:, 0] - h[-1, 0], h[:, 1:3], 1)[0]                    # mm/s, x and y
        return float(np.hypot(*slope))

    def laser_done(self, future):
        """Answer of set_bool_io: remember the state that was set,
        then send the next RO (the other laser ON after one went OFF).

        """
        _, ro, value = self.laser_call
        self.laser_call = None
        res = future.result()
        if res is None or res.result != 0:
            print(f"setting RO[{ro}] {'ON' if value else 'OFF'} failed"
                  + ("" if res is None else f", error {res.result}"))
            return                                          # laser_set unchanged: the next check tries again
        self.laser_set[ro] = value
        self.send_lasers()

    def destroy_node(self):
        """Switch both lasers OFF (--real: wait for the answers, at
        most 2 s), then destroy the node.

        """
        if self.args.real and any(v is not False for v in self.laser_set.values()):
            end = time.monotonic() + 2.0
            while self.laser_call is not None and time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.01)     # let a running call finish first
            for ro in (GREEN_RO, RED_RO):
                if self.laser_set[ro] is False:
                    continue
                req = SetBoolIO.Request()
                req.io_type.type = "RO"
                req.index = ro
                req.value = False
                future = self.laser_client.call_async(req)
                rclpy.spin_until_future_complete(self, future, timeout_sec=max(end - time.monotonic(), 0.5))
                res = future.result()
                print(f"laser OFF (RO[{ro}])" if res is not None and res.result == 0
                      else f"switching the laser OFF failed: check RO[{ro}]")
        super().destroy_node()

    def handle_point(self, msg):
        """Remember the neck for the laser and update the wanted
        orientation from the nose in this message, then follow the neck
        as FollowTarget does.

        """
        self.ostats["points"] += 1
        try:
            if self.last_source == "3d":
                self.neck = (time.monotonic(), self.to_table_mm(msg))
        except tf2_ros.TransformException:
            pass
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
        # a move for the position alone keeps the last sent heading: the image turns only for a change of more than
        # --yaw-deadband (a 1-2 deg heading change with every small position correction turned the camera +-2 deg
        # back and forth, 15.12.2026)
        self.cmd_heading = self.heading if turned or self.sent_heading is None else self.sent_heading
        deadband = self.args.deadband
        if turned:
            self.args.deadband = (0.0, 0.0)     # turned: move even if the position is inside --deadband
        try:
            res = super().handle_point(msg)
        finally:
            self.args.deadband = deadband
        if res is None and self.cmd_heading is not None:
            self.sent_heading = self.cmd_heading
        return res

    def solve(self, x, y, z, pos0):
        """IK with the camera turned to the piglet's orientation (nose
        at the top of the image).

        1. the wanted orientation, if every joint keeps MIN_MARGIN from
           its limit;
        2. else, of the orientations in STEP_DEG steps that keep
           MIN_MARGIN and gain at least ft.MARGIN_GAIN over the wanted
           one, the one nearest to the wanted one;
           HYSTERESIS: one nearer to the current camera orientation is
           preferred (otherwise, with the piglet facing away from the
           robot, the camera would swing between both ends of the
           reachable range);
        3. none keeps MIN_MARGIN, or the wanted orientation is out of
           reach (edge of the reach): skipped, the robot stays at the
           edge (as FollowTarget.solve()).
        Without an orientation yet: as FollowTarget.solve().

        """
        if self.cmd_heading is None:
            return super().solve(x, y, z, pos0)
        # table frame, z up, camera looking straight down: image up (-Y) along the heading <=> image X axis (the
        # turn of follow_target) at heading - 90 deg
        goal = self.table_to_base((x, y, z))                                   # target point, base_link, m
        want = math.degrees(self.cmd_heading) - 90.0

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
                    cost += HYSTERESIS * abs(math.degrees(ft.wrap(self.cmd_heading + math.radians(step) - cur)))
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
        """Print the orientation (piglet, camera, difference, points
        with a nose), then FollowTarget's status line.

        """
        st = self.ostats
        if self.heading is None:
            text = "orientation: no nose yet"
        else:
            cam = self.camera_heading()
            text = f"piglet {math.degrees(self.heading):+4.0f} deg"
            if cam is not None:
                text += (f", camera {math.degrees(cam):+4.0f} deg "
                         f"(diff {math.degrees(ft.wrap(cam - self.heading)):+4.0f})")
        laser = "OFF (hand)" if self.hand_seen() else "green" if self.laser_want else "red"
        if self.laser_dist is not None:
            laser += f", camera axis {self.laser_dist:.1f} mm from the neck"
        if self.laser_speed is not None:
            laser += f", piglet {self.laser_speed:.0f} mm/s"
        print(f"[{text}, nose {st['nose']}/{st['points']} | laser {laser}] ", end="")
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
