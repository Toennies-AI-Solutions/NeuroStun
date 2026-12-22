#!/usr/bin/env python3
"""Follow the piglet like ruckig/follow_target_head_orientation.py (the
camera turned with the piglet's orientation), with a Kalman filter on
the 3D points. A subclass of its OrientationFollower: only the filter
is added here; orientation, deadbands and all other options as there
and in ruckig/follow_target.py.

Kalman filter (kalman.py, constant velocity, table frame):
- every 3D point the follower keeps (not below --min-height-3d)
  updates the filter at its capture time (header.stamp), all of them,
  also those the follower skips while it is calculating;
- a 3D point to follow is replaced by the filter's position
  (kalman_target()):
  - with --no-target-velocity: predicted to the trajectory start +
    --predict (default PREDICT s): where the piglet will be, not where
    it was when the frame was taken (~40 ms capture -> message +
    --lead before the start); the x-y prediction only if the piglet
    moves faster than MIN_SPEED (else the filtered position: no jitter
    when it stands still) and at most MAX_AHEAD_MM ahead (overshoot
    when it turns); z is filtered, not predicted;
  - with --target-velocity (default): the filtered position without prediction,
    for the move to rest while the piglet is slower than ft.VEL_OFF
    (the deadband then compares filtered positions too). While it
    moves, the filter is the ESTIMATOR of the velocity command:
    servo_velocity() returns the filter's position and velocity (at
    its last update) instead of the line fit over the last 5 3D points
    (predicting the target as well would overshoot).
- no update for more than kalman.MAX_GAP s: the raw point is followed;
- 2D points and the orientation (nose) are not filtered.
Offline check of the filter on a recorded run: ../debug/replay_bag.py.

Run (like follow_target.py, the camera MoveIt config and the publishers
running):
    uv run --project ~/NeuroStun python -u \\
        ~/NeuroStun/ruckig_kalman/follow_target_orientation.py \\
        --real --speed 0.1
    uv run --project ~/NeuroStun python -u \\
        ~/NeuroStun/ruckig_kalman/follow_target_orientation.py \\
        --real --speed 0.5 --target-velocity

Own option: --predict S (default PREDICT; 0 = to the trajectory start
only). --yaw-deadband DEG as in ruckig/follow_target_head_orientation.py,
all options of ruckig/follow_target.py.
"""

import argparse
import copy
import importlib.util
import sys
from pathlib import Path

import numpy as np
import tf2_ros
from rclpy.time import Time

RUCKIG = Path(__file__).resolve().parent.parent / "ruckig"
sys.path.insert(0, str(RUCKIG))
# kalman.py next to this file, also when this file is imported
sys.path.insert(1, str(Path(__file__).resolve().parent))
import follow_target as ft              # noqa: E402  ruckig/follow_target.py
from kalman import MAX_GAP, KalmanCV    # noqa: E402  ruckig_kalman/kalman.py

# ruckig/follow_target_head_orientation.py, loaded by its path: this file has
# the same name, a plain import could find this one
_spec = importlib.util.spec_from_file_location(
    "ruckig_follow_target_orientation",
    RUCKIG / "follow_target_head_orientation.py")
ofo = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(ofo)

PREDICT = 0.05        # s, default --predict: to the trajectory start + this
MIN_SPEED = 30.0      # mm/s (x-y), slower: filtered position, no prediction
MAX_AHEAD_MM = 50.0   # mm (x-y), prediction at most this far ahead

predict = PREDICT     # s, --predict (parsed in main())


class KalmanOrientationFollower(ofo.OrientationFollower):
    """OrientationFollower with the 3D points through the Kalman filter
    (see the module docstring).
    """

    FILTER_3D = False      # the Kalman filter smooths the 3D points itself (no One-Euro filter before it)

    def __init__(self, args):
        """OrientationFollower, plus the filter."""
        super().__init__(args)
        self.kf = KalmanCV()
        self.ahead_mm = 0.0    # x-y prediction of the last 3D target (status)

    def on_point_3d(self, msg):
        """Store the 3D point as FollowTarget does and, if it was kept
        (not below --min-height-3d), update the Kalman filter with it
        at its capture time.

        """
        super().on_point_3d(msg)
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        if self.latest_3d is not msg or stamp <= 0:
            return
        try:
            self.kf.update(self.to_table_mm(msg), stamp)
        except tf2_ros.TransformException:
            pass                                 # handle_point reports it

    def handle_point(self, msg):
        """OrientationFollower.handle_point(), then the laser's neck
        point replaced by the filter's position (the "still" test is
        OrientationFollower's line fit of the raw 3D points).

        """
        res = super().handle_point(msg)
        if self.last_source == "3d" and self.neck is not None and self.kf.x is not None:
            self.neck = (self.neck[0], self.kf.x[:3].copy())
        return res

    def try_point(self, msg, lead):
        """FollowTarget.try_point() with a 3D point replaced by the
        filter's position (kalman_target(); predicted only with
        --no-target-velocity).

        msg
            TargetPoints message to follow
        lead
            s between now and the trajectory start

        return
            as FollowTarget.try_point()

        """
        p = None
        if self.last_source == "3d":
            p = self.kalman_target(lead, ahead=not self.args.target_velocity)
        if p is None:
            return super().try_point(msg, lead)
        out = copy.deepcopy(msg)                 # stamp kept (--debug latency)
        out.header.frame_id = ft.TABLE
        out.neck.x, out.neck.y, out.neck.z = (float(v) / 1000.0 for v in p)
        out.nose_valid = False         # nose already used in handle_point()
        return super().try_point(out, lead)

    def servo_velocity(self):
        """--target-velocity: piglet position and velocity from the
        Kalman filter instead of FollowTarget's line fit, same format
        and the same on / off speeds (ft.VEL_ON / ft.VEL_OFF).

        return
            (x-y mm at the filter's last update, that time (s),
            velocity x-y mm/s), or None if there is no update for more
            than ft.RUN_GAP_3D s or it is slower than VEL_ON (VEL_OFF
            while the velocity command is on)

        """
        kf, fit = self.kf, None
        now = self.now().nanoseconds * 1e-9
        if kf.x is not None and now - kf.t <= ft.RUN_GAP_3D:
            v = kf.velocity[:2]
            if np.hypot(*v) >= (ft.VEL_OFF if self.servo_on else ft.VEL_ON):
                fit = (kf.x[:2].copy(), kf.t, v)
        self.servo_on = fit is not None
        return fit

    def kalman_target(self, lead, ahead=True):
        """Target (mm, table) from the Kalman filter, or None if it has
        no recent update (the raw point is followed then).

        lead
            s between now and the trajectory start
        ahead
            predict x-y to the trajectory start + --predict (if the
            piglet moves faster than MIN_SPEED, at most MAX_AHEAD_MM);
            False: the filtered position

        return
            numpy array x, y, z (mm, table)

        """
        kf = self.kf
        now = self.now().nanoseconds * 1e-9
        if kf.t is None or now - kf.t > MAX_GAP:
            return None
        p = kf.predict_at(kf.t)                  # filtered position
        shift = np.zeros(2)
        v = kf.velocity[:2]
        if ahead and np.hypot(*v) >= MIN_SPEED:
            shift = v * (now + lead + predict - kf.t)
            n = np.hypot(*shift)
            if n > MAX_AHEAD_MM:
                shift *= MAX_AHEAD_MM / n
        p[:2] += shift
        self.ahead_mm = float(np.hypot(*shift))
        return p

    def status(self):
        """Print the filter state, then OrientationFollower's status
        line.

        """
        v = self.kf.velocity
        if v is not None:
            print(f"[kalman {np.hypot(*v[:2]):4.0f} mm/s, ahead "
                  f"{self.ahead_mm:3.0f} mm, {self.kf.n_reset} resets, "
                  f"{self.kf.n_reject} rejected] ", end="")
        super().status()


def main():
    """Parse --predict and --yaw-deadband, then run follow_target.main()
    with KalmanOrientationFollower.

    """
    global predict
    p = argparse.ArgumentParser(add_help=False)
    p.add_argument("--yaw-deadband", type=float, default=ofo.YAW_DEADBAND)
    p.add_argument("--predict", type=float, default=PREDICT)
    own, rest = p.parse_known_args()
    if own.yaw_deadband < 0:
        sys.exit("--yaw-deadband must be >= 0 (0 = off)")
    if own.predict < 0:
        sys.exit("--predict must be >= 0")
    ofo.yaw_deadband = own.yaw_deadband
    predict = own.predict
    sys.argv = [sys.argv[0]] + rest
    if "-h" in rest or "--help" in rest:
        print(__doc__)
    # follow_target.main() creates the node from this name
    ft.FollowTarget = KalmanOrientationFollower
    print("orientation: camera turned so that the nose (TargetPoints.nose) "
          f"is at the top of the image; deadband {ofo.yaw_deadband:g} deg")
    if "--no-target-velocity" not in rest:
        print("kalman: position and velocity of the velocity command "
              "(--target-velocity) and the move to rest from the filter")
    else:
        print(f"kalman: 3D points predicted to the trajectory start + "
              f"{predict:g} s (from {MIN_SPEED:g} mm/s, at most "
              f"{MAX_AHEAD_MM:g} mm ahead)")
    ft.main()


if __name__ == "__main__":
    main()
