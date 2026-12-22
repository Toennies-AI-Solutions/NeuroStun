#!/usr/bin/env python3
"""Follow a moving target point with the LR Mate 200iD on the wall
bracket: own IK (../kinematics/inverse_kinematics_wall.py) + Ruckig
trajectories.

Follow a moving target (the piglet), as fast as allowed. Points from
/target_point_2d are followed by default; a fresh point from
/target_point_3d takes over, and following returns to 2D after
--three-d-timeout seconds without a 3D point. 3D points less than
--min-height-3d mm (default 30) above the table are dropped before that
(the 3D camera sometimes takes the table for the piglet); they never
take over from 2D. The kept 3D points are smoothed by a One-Euro
filter in the table frame (FILTER_*): strong while the piglet stands
still (the neck keypoint flips ~2 mm between neighbouring positions),
almost none while it moves. Both topics carry custom_msgs/TargetPoints, as sent
by ids_publishers/ids_2d_target_pub.py and ids_3d_target_pub.py (m;
frame wbase = default, base_link, world, table). Every selected point replaces the running
motion.

Frames: every point is first converted (fixed transforms from TF, read
once at the start) into the 'table' frame: centre of the table surface,
z UP, axes as world. So x-y is the table plane and z the height above
the table everywhere in this file. wbase (FANUC WORLD, the frame the
publishers send) is turned with the wall mounting (its x points down,
its z is horizontal), so it is only used as an input frame.

  1. pose: the 3D camera on the flange looks STRAIGHT DOWN at the
     point from --distance mm (point below the table: aimed at the
     table); --offset X Y mm: the camera sits that far to the side
     (table axes) and looks at the point at an angle. Uses the flange
     -> camera_optical transform from TF (camera MoveIt config, hand-
     eye calibration); at the start it is compared with
     camera_calibration/flange_3d/hand_eye_result.yaml (check_cell()).
  2. inverse kinematics, posture A (../kinematics/inverse_kinematics_wall.py):
     wrist not flipped (J5 > 0) only, turn about the vertical (image
     rotation) free, least joint motion; no turn with MIN_MARGIN to every joint limit (edge of the
     reach): the point is skipped, the robot stays at
     the edge.
     Wrist singularity: pointing straight down, J5 is 0 at one point
     of the table (x ~0, y ~0.8 m) and J4 turns once round it (J4 at
     +-180 on the line behind it: J4 swung ~350 deg, or the wrist had
     to flip, whenever the target crossed that line). The tool is
     therefore tilted about the J3 axis, round the target point (the
     camera keeps --distance and stays aimed at the point), just
     enough that J5 x cos(J4) >= WRIST_MIN (tool_pose()). Then J4
     stays within +-90 deg and J5 >= WRIST_MIN on the whole table: no
     wrist swing, no flip, J4 changes smoothly. Only behind the
     singularity (y above ~0.75 m) is the tool tilted, ~15 deg at y
     0.95 m, up to ~35 deg at the far edge of the reach (reachable
     only tilted, tilt_out_of_reach()); elsewhere it points straight
     down. At the edge of the reach another turn is only taken for
     the joint margin if it gains MARGIN_GAIN (see solve())
  3. Ruckig: jerk-limited trajectory from the current motion state to
     the new angles, joint_limits.yaml x --speed. 2D point more than
     CART_MIN_MM (300 mm) away (e.g. a jump to the other camera):
     Ruckig plans the tool instead (the point the camera is aimed at;
     x, y, z, turn about the vertical; a straight line), every CART_DT s converted to
     joints by the IK (tool_pose()), so it stays pointing down at its
     height instead of dipping on the long J1 swing (not for the first
     approach, while the tool is not yet at a pose of tool_pose());
     slower if a joint would exceed its limits; a joint move if the
     straight path is not possible.
     Shorter moves: joint moves (a small dip)
  4. checks: joint limits, collisions with table / portal frame (MoveIt
     /check_state_validity); if one fails the point is skipped and the
     robot keeps going to the previous one
  5. sent to joint_trajectory_controller, starting --lead after the
     point arrived; the controller blends smoothly
  --target-velocity (on by default, --no-target-velocity = off; 3D
     points while the piglet moves): a velocity command instead of a
     move to rest at the point, every point:
         joint velocity = --servo-ff x piglet velocity (feed-forward,
             through the IK: the pose VEL_DT later along it)
           + --servo-gain x (IK of the target - commanded joints)
     piglet position and velocity = line fit over the last VEL_POINTS
     3D points (x-y, capture times); on from VEL_ON, off below VEL_OFF
     (hysteresis); the target = the fitted position moved on by that
     velocity for its age (at most SERVO_MAX_AHEAD_MM). Defaults from
     an offline simulation (60 ms latency, hand-like and sine motion):
     feed-forward below 1 lowers the overshoot when the piglet stops /
     turns (the velocity estimate is ~130 ms old) for a little more
     lag. Robot runs (--speed 0.3, lead 6 ms): gain 4 / ff
     0.8 -> lag 120-140 ms (normal follower 240 ms), ~10-30 mm past
     the turning points of fast moves; ff 0.7 and a limit on the
     catch-up speed were calmer but slower. Scaled to at most
     VEL_LIMIT x the joint velocity limits. Ruckig (velocity control,
     jerk-limited) brings the joints to it, they keep it for
     SERVO_HOLD s, then a braking tail (the controller only accepts
     trajectories that end at rest); the next point replaces it before.
     No deadband while it moves. Slower than VEL_OFF, the camera more
     than SERVO_MAX_ERR_MM from the target (a jump) or no IK / Ruckig
     solution: planned as without the option (to rest at the point)

IT MOVES THE ROBOT WITHOUT ASKING. Ctrl+C brakes smoothly to a stop.
See README.md.

Run (with the MoveIt launch running; simulation unless --real):

    Simulation:
        ros2 launch fanuc_lrmate200id_camera_wall_moveit_config \
            lrmate200id_camera_wall_moveit.launch.py use_mock:=true
        uv run --project ~/NeuroStun python follow_target.py [--test-circle 300] [--speed 0.5]
        uv run --project ~/NeuroStun python follow_target.py [--distance 300] [--offset 0 -100] \
            [--test-circle 300]
    Real robot:
        the same launch without use_mock:=true
        uv run --project ~/NeuroStun python follow_target.py --real --speed 0.1

Without --real it only runs with the simulation, with --real only with
the real robot (--speed up to 1.0).

Usage:
    uv run --project ~/NeuroStun python follow_target.py
        [--distance MM] [--offset X Y] [--aim point|table] [--speed F]
        [--lead S] [--no-collision-check]
        [--topic-2d T] [--topic-3d T]
        [--three-d-timeout S] [--min-3d-points N] [--min-2d-points N]
        [--agree-mm MM] [--deadband XY Z]
        [--min-height-3d MM] [--debug [DIR]] [--controller-topic T]
        [--test-circle RADIUS_MM] [--test-period S] [--real]
        [--no-target-velocity] [--servo-gain K] [--servo-ff F]
"""

import argparse
import math
import sys
import time
import traceback
from collections import deque
from pathlib import Path

import numpy as np
import yaml

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
import tf2_ros

from builtin_interfaces.msg import Duration as DurationMsg
from custom_msgs.msg import TargetPoints      # sent by ids_publishers/ids_2d_target_pub.py, ids_3d_target_pub.py
from controller_manager_msgs.srv import ListHardwareComponents
from moveit_msgs.srv import GetStateValidity
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from ruckig import ControlInterface, InputParameter, Result, Ruckig, RuckigError, Synchronization, Trajectory

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "kinematics"))   # ~/NeuroStun/kinematics
import inverse_kinematics_wall as ik                                              # kinematics/inverse_kinematics_wall.py

sys.path.insert(1, str(Path(__file__).resolve().parent.parent))      # ~/NeuroStun, for debug/debug_log.py
from debug.debug_log import DebugLog                                  # ~/NeuroStun/debug/debug_log.py, --debug
from cell_config import CONFIG, path as config_path                  # ~/NeuroStun/cell_config.py (config.yaml)

JOINTS = ik.JOINTS
GROUP = "manipulator"
WBASE = "wbase"          # FANUC WORLD: the frame the publishers send (turned with the wall mounting)
TABLE = "table"          # frame of the follower: centre of the table surface, z up, axes as world
TRAJ_TOPIC = "/joint_trajectory_controller/joint_trajectory"
LIMITS_FILE = (Path(__file__).resolve().parent.parent / "env_packages" / "fanuc_lrmate200id_camera_wall_moveit_config"
               / "config" / "joint_limits.yaml")
LAUNCH = "fanuc_lrmate200id_camera_wall_moveit_config lrmate200id_camera_wall_moveit.launch.py"

# mm: default camera (optical centre) distance above the target point (2D and 3D). No point below wbase skipped for
# a neck up to ~0.864 m above the floor (IK; table 0.640 m + neck 220 mm = 0.860 m),
# and the 3D camera keeps the head in the image in fast moves (at 200 mm it left the image). A higher
# neck needs a smaller distance (J3 limit below wbase).
DISTANCE = float(CONFIG["follow"]["distance_mm"])   # config.yaml: follow.distance_mm
FLANGE = "flange"        # flange link of the IK (ik.fk)
CAMERA = "camera_optical"  # camera frame (OpenCV: Z = viewing direction), child of the flange in the URDF
# turn = rotation about the vertical (deg, table axes) of the image X axis.
# Every point tries the whole circle and takes the least joint motion (see solve())
TURN_FIRST = list(range(-180, 180, 15))
MIN_MARGIN = 10.0        # deg, a turn is only taken if every joint stays this far from its limit
# deg, joints that may come nearer to their limit than MIN_MARGIN (limit_margin()): J3 right below wbase with the
# piglet ~200 mm high needs -61..-63 (limit -70); with MIN_MARGIN the robot would stand still there
JOINT_MARGIN = {"J3": 5.0}
MARGIN_GAIN = 2.0        # deg, another turn than the wanted / least-motion one only if it has this much more margin
WRIST_MIN = 10.0         # deg, wrist singularity: the tool is tilted until J5 x cos(J4) is at least this (tool_pose())
WRIST_BAND = 6.0         # deg of J5 x cos(J4) over which the tilt starts smoothly (centred on WRIST_MIN)
TILT_GUESS = 2.0         # deg of J5 x cos(J4) per deg of tilt, first guess (measured: ~2.3 for the camera at 200 mm)
TILT_OUT_OF_REACH = (6.0, 12.0, 18.0, 24.0)   # deg, tilts tried when straight down is out of reach (tool_pose())
JUMP_DEG = 120.0         # deg, J6 turning more than this for one point: the tool turns round (-> message); J4 is
                         # not checked, on the wall it follows J1 (J4 ~ -J1) on every large move
SPEED = 0.2              # default --speed: fraction of velocity, acceleration and jerk limits of joint_limits.yaml
MAX_SPEED = 1.0          # simulation: 1.0 = 90 % of the controller thresholds (see joint_limits.yaml)
MAX_SPEED_REAL = float(CONFIG["robot"]["max_speed_real"])   # real robot (--real): at most this (config.yaml)
TOPIC_2D = "/target_point_2d"
TOPIC_3D = "/target_point_3d"
# s without a 3D point before following switches back to 2D (bridges short 3D dropouts): at 300 mm the 3D dropouts
# were at most 0.47 s
THREE_D_TIMEOUT = 0.5
MIN_3D_POINTS = 3        # 3D only takes over from 2D after this many 3D points in a row (single wrong detections)
RUN_GAP_3D = 0.3         # s, a longer gap between two 3D points starts the count again
# One-Euro filter of the 3D points (table frame): cutoff = FILTER_MIN_CUTOFF + FILTER_BETA x x-y speed (mm/s). Tuned
# offline on the bags of 15.12.2026: frames where a still piglet's point jumps > 1 mm 3.9 % -> 0.3 %; while it
# moves (> 80 mm/s) the error grows from 1.8 to 2.2 mm (mean)
FILTER_MIN_CUTOFF = 1.0  # Hz, cutoff of a still point (lower = smoother, slower to follow a start)
FILTER_BETA = 0.1        # Hz per mm/s, cutoff rise with the speed (higher = less lag while moving, more jitter)
FILTER_D_CUTOFF = 1.0    # Hz, cutoff of the speed estimate
MIN_2D_POINTS = 2        # after a switch to 2D (and at the start): drive only once this many new 2D points agree
RUN_GAP_2D = 1.0         # s, a longer gap between two 2D points starts the count again (2D comes at ~3 Hz)
AGREE_MM = 100.0         # mm (x-y, table), points in a row only count if each is this close to the previous one
# mm (x-y, height): a target closer than this to the last sent one does not move the robot. Unfiltered 3D points of
# a still piglet at 300 mm scatter 1.2 mm (x-y) / 1.1 mm (height) std, p99 3.2 / 3.8 mm. 3 / 4 also stops the robot
# and the 3D camera rocking each other up: a small camera move (~1.5 mm) shifts the measured neck of a still piglet
# ~2 mm the other way (bags of 15.12.2026), so 1.5 mm made the robot oscillate ~3 times per second, also with the
# One-Euro filter; deadband 0 gave 1.0 mm median error at rest (5 / 8: 6.3 mm)
DEADBAND = tuple(float(v) for v in CONFIG["follow"]["deadband_mm"])   # config.yaml: follow.deadband_mm
HOLD = "hold"            # handle_point(): target inside the deadband, nothing sent (not a skip)
# --target-velocity (3D points): velocity command = piglet velocity + --servo-gain x position error
VEL_POINTS = 5           # 3D points (~130 ms at 30 fps) of the line fit for the piglet's velocity
VEL_ON = 50.0            # mm/s (x-y): the velocity command starts from this piglet speed ...
VEL_OFF = 25.0           # mm/s: ... and stops below this one (then to rest at the point, deadband on)
VEL_DT = 0.05            # s, second IK this much later along the piglet velocity -> joint velocity
VEL_LIMIT = 0.8          # commanded joint velocity at most this x the joint velocity limits (--speed)
SERVO_GAIN = 4.0         # 1/s, default --servo-gain: position error corrected at this rate
SERVO_FF = 0.8           # default --servo-ff: fraction of the piglet velocity commanded directly
SERVO_HOLD = 0.15        # s the joints keep the commanded velocity before the braking tail
SERVO_MAX_AHEAD_MM = 50.0   # mm (x-y), the target is moved on by the velocity for its age, at most this far
SERVO_MAX_ERR_MM = 150.0    # mm (x-y), camera further from the target: a move to rest first (a jump)
MIN_HEIGHT_3D = 30.0     # mm, a 3D point must be at least this high above the table (else: table taken for the piglet)
HAND_HOLD = 0.5          # s, safety: a hand in the 3D image (TargetPoints.hand_detected) brakes the robot; it follows
                         # again only when no hand was seen for this long
LEAD = 0.006             # s, default --lead: a new trajectory starts this long after the point arrived (IK + checks;
                         # calc ~1.6 ms, max ~5 ms)
SAMPLE_DT = 0.01         # s between the trajectory points sent to the controller
CHECK_DT = 0.04          # s between the trajectory points checked for collisions
CHECK_BATCH = 8          # collision check requests sent at once (the service queue holds ~10; more get lost)
STATUS_EVERY = 1.0       # s between status lines
# straight tool path (flange_path()): the flange / the point the camera is aimed at moves on a straight line, the
# tool posed by tool_pose() (Ruckig plans that point, the IK the joints)
CART_DT = 0.02           # s, at most this between the IK points of a straight path (evenly spaced)
CART_LIMITS = ((3.0, 15.0, 150.0),   # x, y, z: m/s, m/s^2, m/s^3 at --speed 1 (scaled down until the joints keep
               (6.0, 30.0, 300.0))   # their own limits); turn about the vertical: rad/s, rad/s^2, rad/s^3
CART_START_TOL = 0.2     # deg: the first IK point of a path must match the start joints within this (else a
                         # joint move, e.g. the first approach)
CART_K_MIN = 0.2         # a straight path that would need less than this x the tool limits (e.g. through the wrist
                         # singularity, J4 / J6 spin) is not used: joint move instead
CART_MIN_MM = 300.0      # mm (x-y): a straight path only for 2D points this far from the tool (e.g. a jump to the
                         # other camera); shorter moves are joint moves (small dip, quicker)
# check_cell(): TF (the URDF, what this node uses) and the files the wall IK and the analysis tools use
# (hand_eye_result.yaml, TABLE_Z / MOUNT_* of inverse_kinematics_wall.py) must agree this well
CELL_TOL_MM = 0.5
CELL_TOL_DEG = 0.1
# state_at(): at rest a new trajectory starts at the end of the last one (the controller runs open loop from
# its last command) if the measured joints are within this of it, else at the measured joints
END_TOL_DEG = 0.5
DEBUG_DIR = config_path(CONFIG["paths"]["logs"])   # --debug without a folder: paths.logs of config.yaml


def load_limits(speed):
    """Read the joint limits from joint_limits.yaml, scaled by `speed`.
    Returns (max velocities, max accelerations, max jerks) as lists in
    JOINTS order (rad/s, rad/s^2, rad/s^3).

    """
    data = yaml.safe_load(LIMITS_FILE.read_text())["joint_limits"]
    return ([data[j]["max_velocity"] * speed for j in JOINTS],
            [data[j]["max_acceleration"] * speed for j in JOINTS],
            [data[j]["max_jerk"] * speed for j in JOINTS])


wrap = ik.wrap           # wrap an angle (rad) to [-pi, pi); also used by follow_target_head_orientation.py


def tf_matrix(ts):
    """Convert a geometry_msgs/TransformStamped into a 4x4 homogeneous
    matrix.

    """
    # geometry_msgs/TransformStamped -> 4x4 matrix
    q, t = ts.transform.rotation, ts.transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return ik.homog(R, [t.x, t.y, t.z])


class OneEuro:
    """One-Euro filter (Casiez et al., 2012) of a 3D point (mm): a
    low-pass whose cutoff rises with the x-y speed, so a still point is
    smoothed strongly and a moving one followed with little lag. A gap
    of more than RUN_GAP_3D starts it again at the new point.

    """

    def __init__(self, min_cutoff=FILTER_MIN_CUTOFF, beta=FILTER_BETA, d_cutoff=FILTER_D_CUTOFF):
        self.min_cutoff, self.beta, self.d_cutoff = min_cutoff, beta, d_cutoff
        self.t = self.x = self.dx = None

    @staticmethod
    def alpha(cutoff, dt):
        """Smoothing factor of a first-order low-pass with `cutoff` (Hz) for the step `dt` (s)."""
        r = 2.0 * math.pi * cutoff * dt
        return r / (r + 1.0)

    def __call__(self, t, p):
        """Filtered point for the point `p` (mm, x y z) at time `t` (s)."""
        p = np.asarray(p, dtype=float)
        if self.t is None or not 0.0 < t - self.t <= RUN_GAP_3D:
            self.t, self.x, self.dx = t, p, np.zeros(3)
            return p
        dt, self.t = t - self.t, t
        a = self.alpha(self.d_cutoff, dt)
        self.dx = a * (p - self.x) / dt + (1.0 - a) * self.dx
        a = self.alpha(self.min_cutoff + self.beta * math.hypot(self.dx[0], self.dx[1]), dt)
        self.x = a * p + (1.0 - a) * self.x
        return self.x


class JointPath:
    """Joint trajectory from joint angles at given times (a straight
    tool path, see FollowTarget.flange_path()), with the interface of a
    Ruckig Trajectory: duration, at_time(t) -> (position, velocity,
    acceleration).

    times
        sample times (s), increasing, starting at 0.
    Q
        joint angles (rad) at these times, shape (N, 6); Q[0] is the
        start state.
    v0, a0
        joint velocity (rad/s) and acceleration (rad/s^2) of the
        start state.

    """

    def __init__(self, times, Q, v0, a0):
        self.t = np.asarray(times, dtype=float)
        self.Q = np.asarray(Q, dtype=float)
        self.V = np.gradient(self.Q, self.t, axis=0)
        # starts exactly in the commanded state (the one-sided gradient at the first point is not it): no velocity
        # step when the path replaces the running trajectory
        self.V[0] = v0
        # the path ends at rest: exactly 0 at the last point (the controller rejects a trajectory whose last point
        # has any velocity, allow_nonzero_velocity_at_trajectory_end: false; the numerical gradient left ~0.1 deg/s)
        self.V[-1] = 0.0
        self.A = np.gradient(self.V, self.t, axis=0)
        self.A[0] = a0
        self.A[-1] = 0.0
        self.J = np.gradient(self.A, self.t, axis=0)       # jerk, only for the check in flange_path()
        self.duration = float(self.t[-1])

    def at_time(self, t):
        """Position (cubic Hermite between the samples), velocity and
        acceleration (linear) at time t (s), clamped to the path.

        """
        t = min(max(t, 0.0), self.duration)
        i = int(min(max(np.searchsorted(self.t, t) - 1, 0), len(self.t) - 2))
        h = self.t[i + 1] - self.t[i]
        s = (t - self.t[i]) / h
        h00, h10 = 2 * s**3 - 3 * s**2 + 1, s**3 - 2 * s**2 + s
        h01, h11 = -2 * s**3 + 3 * s**2, s**3 - s**2
        p = h00 * self.Q[i] + h10 * h * self.V[i] + h01 * self.Q[i + 1] + h11 * h * self.V[i + 1]
        v = (1 - s) * self.V[i] + s * self.V[i + 1]
        a = (1 - s) * self.A[i] + s * self.A[i + 1]
        return p, v, a


class CruisePath:
    """Constant joint velocity `qd` (rad/s) from `q0` (rad) for
    `duration` s (--target-velocity), with the interface of a Ruckig
    Trajectory.

    """

    def __init__(self, q0, qd, duration):
        self.q0, self.qd = np.asarray(q0, dtype=float), np.asarray(qd, dtype=float)
        self.duration = duration

    def at_time(self, t):
        """Position, velocity, acceleration at time t (s)."""
        return self.q0 + self.qd * t, self.qd, np.zeros(6)


class ChainPath:
    """Trajectories one after the other (--target-velocity: to the
    commanded velocity, keeping it, braking tail), with the interface
    of a Ruckig Trajectory: duration, at_time(t) -> (position,
    velocity, acceleration).

    """

    def __init__(self, parts):
        self.parts = parts
        self.duration = sum(p.duration for p in parts)

    def at_time(self, t):
        """State at time t (s): of the part that runs then."""
        for p in self.parts[:-1]:
            if t < p.duration:
                return p.at_time(t)[:3]
            t -= p.duration
        last = self.parts[-1]
        return last.at_time(min(t, last.duration))[:3]


def tilt_deg(distance, ox, oy):
    """Tilt (deg) of the optical axis from the vertical for a camera
    `distance` above and (ox, oy) to the side (any unit).

    """
    return math.degrees(math.atan2(math.hypot(ox, oy), distance))


def limit_margin(q):
    """Joint limit margin of the joint angles `q` (rad), compared with
    MIN_MARGIN: the smallest distance (deg) of a joint to its limit,
    a joint of JOINT_MARGIN counted MIN_MARGIN - JOINT_MARGIN more (so
    >= MIN_MARGIN means every joint keeps its own margin).

    """
    return min(min(math.degrees(q[i]) - ik.LIMITS[j][0], ik.LIMITS[j][1] - math.degrees(q[i]))
               + MIN_MARGIN - JOINT_MARGIN.get(j, MIN_MARGIN) for i, j in enumerate(JOINTS))


def axis_rotation(axis, angle):
    """Rotation matrix (3x3) about `axis` by `angle` (Rodrigues).

    axis
        3-vector, any length (not zero)
    angle
        rad

    return
        3x3 numpy array

    """
    k = np.asarray(axis, dtype=float) / np.linalg.norm(axis)
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + math.sin(angle) * K + (1.0 - math.cos(angle)) * K @ K


class FollowTarget(Node):
    """ROS node that follows the target points: subscriptions, IK,
    Ruckig, checks and trajectory publishing.

    The main loop is in main(); it calls next_point() and handle_point()
    for every new point.
    """

    FILTER_3D = True      # smooth the kept 3D points (OneEuro); a subclass with its own filter sets False
    def __init__(self, args):
        """Set up limits, state, subscriptions (joints, 2D and 3D
        targets), the trajectory publisher and clients.

        """
        super().__init__("follow_target")
        self.args = args
        self.vmax, self.amax, self.jmax = load_limits(args.speed)
        self.lower = np.radians([ik.LIMITS[j][0] for j in JOINTS])
        self.upper = np.radians([ik.LIMITS[j][1] for j in JOINTS])
        self.joint_pos = None                  # measured
        self.latest_2d = None                  # newest 2D point, not handled yet
        self.latest_3d = None                  # newest 3D point, not handled yet
        self.last_3d_at = None                 # monotonic time when a 3D point was received
        self.run_3d = 0                        # agreeing 3D points in a row, for --min-3d-points
        self.prev_3d_xy = None                 # x-y (mm, table) of the previous 3D point
        self.filter_3d = OneEuro() if self.FILTER_3D else None   # smooths the kept 3D points (table frame)
        self.hist_3d = deque(maxlen=VEL_POINTS)   # (capture time s, x, y mm table) of the last 3D points
        self.servo_on = False                  # --target-velocity: velocity command active (hysteresis)
        self.run_2d = 0                        # agreeing new 2D points in a row, for --min-2d-points
        self.prev_2d = None                    # (monotonic time, x-y mm) of the previous 2D point
        self.confirmed_2d = False              # 2D may be followed (after the switch to 2D / at the start)
        self.active_source = "2d"              # 3D takes over as soon as a fresh point arrives
        self.traj, self.t0 = None, None        # running Ruckig trajectory and its start time
        self.goal = None                       # target point of the last sent trajectory, base_link, m
        self.sent_target = None                # target (mm, table) of the last sent trajectory, for --deadband
        self.T_fl_cam = None                   # flange -> camera_optical (4x4), from TF in startup()
        self.wrist_jump = False                # J6 is turning round (JUMP_DEG, no turn avoided it)
        self.T_table_base = None               # base_link -> table (4x4, m), from TF in startup()
        self.T_base_table = None               # its inverse: table -> base_link
        self.T_tool_flange = None              # inverse of tool_T(): tool -> flange
        self.down_base = None                  # downward direction (table -z) in base_link
        self.reach_centre = np.zeros(2)        # mm, table x-y below wbase: --test-circle centre
        self.tf_cache = {}                     # fixed transforms of the cell, read once in startup()
        self.stats = {"in": 0, "sent": 0, "skipped": 0, "why": "", "calc": 0.0, "low_3d": 0, "low_3d_h": 0.0,
                      "held": 0, "vel": 0}
        self.dbg = DebugLog(args.debug, args) if args.debug else None   # --debug: CSV recording
        self.att = None                        # --debug: the attempt being calculated (timings, result)
        self.last_source = "2d"                # source of the point returned by next_point()
        # queue depth 1: /joint_states comes at 500 Hz, only the newest one matters (no backlog that delays
        # the collision check answers)
        self.create_subscription(JointState, "/joint_states", self.on_joints, 1)
        self.create_subscription(TargetPoints, args.topic_2d, self.on_point_2d, 1)
        self.create_subscription(TargetPoints, args.topic_3d, self.on_point_3d, 1)
        print(f"listening to {args.topic_2d} and {args.topic_3d} as custom_msgs/msg/TargetPoints")
        self.pub = self.create_publisher(JointTrajectory, args.controller_topic, 10)
        self.valid_client = self.create_client(GetStateValidity, "/check_state_validity")
        self.otg = Ruckig(6)
        self.otg_flange = Ruckig(4)                    # straight path: x, y, z (table, m), turn about the vertical
        self.flange_k = 1.0                            # speed factor of the last straight path (guess for the next)
        self.calc_s = 0.0                              # s, recent calculation time of a point (sets the lead)
        self.hand_until = None                         # monotonic time until which a seen hand stops the robot
        self.hand_stopped = False                      # braked for a hand, no moves until hand_seen() is False

    # ---- callbacks
    def on_joints(self, msg):
        """Store the measured joint positions (rad) in JOINTS order if
        all six joints are in the message.

        """
        pos = dict(zip(msg.name, msg.position))
        if all(j in pos for j in JOINTS):
            self.joint_pos = np.array([pos[j] for j in JOINTS])
            if self.dbg:
                vel = dict(zip(msg.name, msg.velocity)) if len(msg.velocity) == len(msg.name) else None
                q_cmd = None
                if self.moving():
                    q_cmd = np.array(self.traj.at_time(max((self.now() - self.t0).nanoseconds * 1e-9, 0.0))[0])
                self.dbg.joint_state(self.joint_pos, np.array([vel[j] for j in JOINTS]) if vel else None, q_cmd)

    def on_point_2d(self, msg):
        """Store the newest 2D target point and count it (agreeing
        points in a row, see --min-2d-points).

        """
        if not msg.neck_valid:                    # no neck in this frame (e.g. only the nose): nothing to follow
            return
        self.latest_2d = msg
        self.stats["in"] += 1
        now = time.monotonic()
        xy = self.xy_mm(msg)
        agree = (self.prev_2d is not None and xy is not None and self.prev_2d[1] is not None
                 and now - self.prev_2d[0] < RUN_GAP_2D and np.hypot(*(xy - self.prev_2d[1])) < self.args.agree_mm)
        self.run_2d = self.run_2d + 1 if agree else 1
        self.prev_2d = (now, xy)
        if self.dbg:
            self.debug_point("2d", msg, "used")

    def debug_point(self, source, msg, status):
        """--debug: record a received point with its table position
        (z = height above the table) and age.

        """
        try:
            w = self.to_table_mm(msg)
            height = w[2]
        except tf2_ros.TransformException:
            w, height = None, None
        stamp = Time.from_msg(msg.header.stamp)
        age = (self.now() - stamp).nanoseconds * 1e-9 if stamp.nanoseconds > 0 else None
        self.dbg.point(source, msg, w, height, age, status)

    def on_point_3d(self, msg):
        """Store the newest 3D target point, its arrival time
        (monotonic) and count it.
        A point less than --min-height-3d above the table is dropped: it
        is not stored and does not count as a fresh 3D point, so it
        cannot take over from 2D (the 3D camera sometimes takes the
        table for the piglet).

        """
        if msg.hand_detected:                     # safety: a hand in the 3D image stops the robot (main loop)
            self.hand_until = time.monotonic() + HAND_HOLD
        if not msg.neck_valid:                    # no neck in this frame (e.g. only the hand): nothing to follow
            return
        self.stats["in"] += 1
        try:
            height = self.to_table_mm(msg)[2]                           # mm above the table
        except tf2_ros.TransformException:
            height = None                                               # unknown frame: handle_point reports it
        if height is not None and height < self.args.min_height_3d:
            self.stats["low_3d"] += 1
            self.stats["low_3d_h"] = height
            if self.dbg:
                self.debug_point("3d", msg, "dropped: below --min-height-3d")
            return
        now = time.monotonic()
        xy = self.xy_mm(msg)                                            # raw: agreement and velocity fit
        if self.filter_3d is not None and height is not None:
            self.smooth_3d(msg)
        agree = (self.last_3d_at is not None and now - self.last_3d_at < RUN_GAP_3D and xy is not None
                 and self.prev_3d_xy is not None and np.hypot(*(xy - self.prev_3d_xy)) < self.args.agree_mm)
        self.run_3d = self.run_3d + 1 if agree else 1
        self.prev_3d_xy = xy
        self.latest_3d = msg
        self.last_3d_at = now
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        if xy is not None and stamp > 0:
            if self.hist_3d and stamp - self.hist_3d[-1][0] > RUN_GAP_3D:
                self.hist_3d.clear()                                    # gap: the velocity starts again
            self.hist_3d.append((stamp, *xy))
        if self.dbg:
            self.debug_point("3d", msg, "used")

    def smooth_3d(self, msg):
        """Replace the point of the 3D message `msg` in place by the
        One-Euro filtered one (filter_3d) at its capture time; the
        message is then in the table frame (the nose converted too).

        """
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        p = self.to_table_mm(msg)
        nose = self.to_table_mm_point(msg.header, msg.nose) if msg.nose_valid else None
        f = self.filter_3d(stamp if stamp > 0 else time.monotonic(), p)
        msg.header.frame_id = TABLE
        msg.neck.x, msg.neck.y, msg.neck.z = (float(v) / 1000.0 for v in f)
        if nose is not None:
            msg.nose.x, msg.nose.y, msg.nose.z = (float(v) / 1000.0 for v in nose)

    def xy_mm(self, msg):
        """x-y of a point on the table (mm), or None if its frame is
        unknown.

        """
        try:
            return self.to_table_mm(msg)[:2]
        except tf2_ros.TransformException:
            return None

    def hand_seen(self):
        """True while a hand was seen in the 3D image less than HAND_HOLD
        s ago (TargetPoints.hand_detected): the robot stays stopped.

        """
        return self.hand_until is not None and time.monotonic() < self.hand_until

    def next_point(self):
        """Return the newest not yet handled point of the active source,
        or None.
        "Agreeing points in a row": each arrives soon after the previous
        one and lies within --agree-mm (x-y) of it; a single wrong
        detection, or one that jumps around, does not add up.
        3D takes over from 2D only after --min-3d-points agreeing 3D
        points and stays active until no 3D point came for
        --three-d-timeout s. When it falls back to 2D (and at the
        start), the stored 2D point is dropped and the robot waits until
        --min-2d-points NEW 2D points agree; then it follows 2D as
        usual.

        """
        now = time.monotonic()
        has_fresh_3d = self.last_3d_at is not None and now - self.last_3d_at < self.args.three_d_timeout
        if self.active_source == "3d":
            source = "3d" if has_fresh_3d else "2d"
        else:
            source = "3d" if has_fresh_3d and self.run_3d >= self.args.min_3d_points else "2d"
        self.last_source = source
        if source != self.active_source:
            self.active_source = source
            if source == "2d":
                self.latest_2d = None                      # old: wait for new 2D points received after the switch
                self.run_2d, self.prev_2d, self.confirmed_2d = 0, None, False
                print(f"target source: 2d (no 3D for {self.args.three_d_timeout:.2f} s; waiting for "
                      f"{self.args.min_2d_points} new agreeing 2D points)")
            else:
                print(f"target source: 3d ({self.run_3d} 3D points in a row)")

        if source == "3d":
            msg, self.latest_3d = self.latest_3d, None
            return msg
        if not self.confirmed_2d:
            if self.run_2d < self.args.min_2d_points:
                return None                                # not yet: keep waiting, nothing moves
            self.confirmed_2d = True
            print(f"2D confirmed ({self.run_2d} agreeing 2D points): following 2D")
        msg, self.latest_2d = self.latest_2d, None
        return msg

    # ---- helpers
    def now(self):
        """Current ROS time of the node clock."""
        return self.get_clock().now()

    def startup(self):
        """Wait for /joint_states, check the hardware and services, read
        TF frames and print the setup.
        Exits the program if joint states, the collision check service
        or (camera mode) the camera TF are missing.

        """
        deadline = time.monotonic() + 10.0
        while rclpy.ok() and self.joint_pos is None:
            if time.monotonic() > deadline:
                sys.exit("no /joint_states within 10 s: is the MoveIt launch running?")
            rclpy.spin_once(self, timeout_sec=0.1)
        self.check_hardware()
        if not self.args.no_collision_check and not self.valid_client.wait_for_service(timeout_sec=5.0):
            sys.exit("/check_state_validity not found: is the MoveIt launch running? (or --no-collision-check)")
        self.load_frames()
        if CAMERA not in self.tf_cache:
            sys.exit(f"no TF {FLANGE} -> {CAMERA}: start the CAMERA MoveIt config (ros2 launch {LAUNCH} ...)")
        self.T_fl_cam = tf_matrix(self.tf_cache[CAMERA])
        # base_link and wbase in the table frame (wall mounting: both turned)
        for f in ("base_link", WBASE):
            if f not in self.tf_cache:
                sys.exit(f"no TF {f} -> {TABLE}: start the wall MoveIt config (ros2 launch {LAUNCH} ...)")
        self.T_table_base = tf_matrix(self.tf_cache["base_link"])
        self.T_base_table = np.linalg.inv(self.T_table_base)
        self.T_tool_flange = np.linalg.inv(self.tool_T())
        self.check_cell()
        self.down_base = self.T_table_base[:3, :3].T @ [0.0, 0.0, -1.0]
        self.reach_centre = self.lookup(WBASE)[:2] * 1000.0
        q = self.joint_pos
        print("now:    " + "  ".join(f"{j} {math.degrees(a):7.2f}" for j, a in zip(JOINTS, q)))
        w = self.lookup(WBASE) * 1000.0
        print(f"frame '{TABLE}' (table surface, z up); wbase at x {w[0]:.0f} y {w[1]:.0f} z {w[2]:.0f} mm in it "
              f"(its axes are turned with the wall mounting, points in wbase are converted)")
        c = self.T_fl_cam[:3, 3] * 1000
        print(f"camera (TF {FLANGE} -> {CAMERA}): {c[0]:.1f} {c[1]:.1f} {c[2]:.1f} mm, looks "
              f"{math.degrees(math.acos(self.T_fl_cam[0, 2])):.1f} deg off the tool axis")
        ox, oy = self.args.offset
        side = (f"{ox:+.0f} {oy:+.0f} mm to the side (x y {TABLE}), aimed at it "
                f"({tilt_deg(self.args.distance, ox, oy):.1f} deg tilt)" if ox or oy
                else "looking straight down")
        what = (f"camera {self.args.distance:.0f} mm above the "
                f"{'point' if self.args.aim == 'point' else 'table below the point'}, {side}")
        print(f"{what}; speed {self.args.speed:.2f}, "
              f"{'NO collision check' if self.args.no_collision_check else 'collision check on'}")

    def check_hardware(self):
        """Ask the controller_manager for the hardware plugins and exit
        if mock/real does not match --real.

        """
        # simulation (use_mock:=true) or real robot? ros2_control knows which hardware plugin is loaded.
        # Without --real only the mock hardware is accepted; with --real only the real one.
        client = self.create_client(ListHardwareComponents, "/controller_manager/list_hardware_components")
        if not client.wait_for_service(timeout_sec=5.0):
            sys.exit("/controller_manager/list_hardware_components not found: is the launch running?")
        future = client.call_async(ListHardwareComponents.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if not future.done():
            sys.exit("no answer from the controller_manager")
        plugins = [getattr(c, "plugin_name", "") or c.name for c in future.result().component]
        mock = any("mock" in p.lower() for p in plugins)
        print(f"hardware: {', '.join(plugins)} -> {'SIMULATION (mock)' if mock else 'REAL ROBOT'}")
        if not self.args.real and not mock:
            sys.exit("this is the REAL robot: start with --real if you mean it (test in simulation first)")
        if self.args.real and mock:
            sys.exit("--real given, but the launch runs the simulation (use_mock:=true): leave --real away")
        if self.args.real:
            print(f"\n*** REAL ROBOT: it follows the target WITHOUT ASKING at speed {self.args.speed:.2f}. ***")
            print("Check: AUTO mode, alarms reset, pendant OFF, nobody in the cell, someone at the e-stop.")

    def check_cell(self):
        """Exit if the cell in TF (the URDF, what this node uses) and
        the files the wall IK and the analysis tools use disagree by
        more than CELL_TOL_MM / CELL_TOL_DEG: the camera (flange ->
        camera_optical vs hand_eye_result.yaml) and the robot base in
        the table frame (robot mounting and table height vs MOUNT_* and
        TABLE_Z of inverse_kinematics_wall.py). Both are kept by hand;
        one of them was not updated after a change.

        """
        ik_table_base = ik.homog(np.eye(3), [0.0, 0.0, -ik.TABLE_Z]) @ ik.T_WORLD_BASE
        checks = (("camera: camera_90_macro.xacro (TF) vs camera_calibration/flange_3d/hand_eye_result.yaml",
                   self.T_fl_cam, ik.T_FL_CAM),
                  ("robot base / table height: lrmate200id_wall_camera.urdf.xacro (TF) vs MOUNT_* / TABLE_Z of "
                   "kinematics/inverse_kinematics_wall.py", self.T_table_base, ik_table_base))
        bad = []
        for what, A, B in checks:
            d_mm = np.linalg.norm(A[:3, 3] - B[:3, 3]) * 1000.0
            cos = (np.trace(A[:3, :3].T @ B[:3, :3]) - 1.0) / 2.0
            d_deg = math.degrees(math.acos(max(-1.0, min(1.0, cos))))
            if d_mm > CELL_TOL_MM or d_deg > CELL_TOL_DEG:
                bad.append(f"{what}: {d_mm:.1f} mm / {d_deg:.2f} deg apart")
        if bad:
            sys.exit("the cell in TF and the files disagree (update the one that is out of date, rebuild):\n  "
                     + "\n  ".join(bad))

    POINT_FRAMES = (WBASE, "world", "base_link")   # frames converted into 'table' with the cached TF

    def load_frames(self, timeout=3.0):
        """Read the fixed transforms POINT_FRAMES -> table and flange ->
        camera_optical into tf_cache.
        Uses a temporary helper node and gives up after `timeout` s;
        missing frames are reported.

        """
        # read the fixed transforms ONCE, with a short-lived helper node: frame -> table for the input frames, and
        # flange -> camera_optical (camera calibration, fixed on the flange). Listening to /tf all the time (500 Hz)
        # would slow this node down
        helper = rclpy.create_node("follow_target_tf")
        buffer = tf2_ros.Buffer()
        listener = tf2_ros.TransformListener(buffer, helper)
        end = time.monotonic() + timeout
        missing = {f: TABLE for f in self.POINT_FRAMES}                 # source frame: target frame
        missing[CAMERA] = FLANGE
        while missing and time.monotonic() < end:
            rclpy.spin_once(helper, timeout_sec=0.05)
            for f, target in list(missing.items()):
                try:
                    self.tf_cache[f] = buffer.lookup_transform(target, f, Time())
                    del missing[f]
                except tf2_ros.TransformException:
                    pass
        del listener
        helper.destroy_node()
        for f in self.POINT_FRAMES:
            if f in missing:
                print(f"no TF {f} -> {TABLE}: points in frame {f} are skipped")

    def lookup(self, source):
        """Translation (m) of cached frame `source` in the table frame
        (from the transforms read in load_frames()).

        """
        t = self.tf_cache[source].transform.translation
        return np.array([t.x, t.y, t.z])

    def to_table_mm(self, msg):
        """Convert the point of a TargetPoints message (m) to the table
        frame (mm), see to_table_mm_point().

        """
        return self.to_table_mm_point(msg.header, msg.neck)

    def to_table_mm_point(self, header, p):
        """Convert point `p` (m) given in header.frame_id to the table
        frame (mm; z = height above the table). Accepts table, wbase
        (also an empty frame_id), world and base_link if their TF was
        read; raises tf2_ros.LookupException otherwise.

        """
        frame = header.frame_id or WBASE
        if frame == TABLE:
            return np.array([p.x, p.y, p.z]) * 1000.0
        if frame not in self.POINT_FRAMES or frame not in self.tf_cache:
            raise tf2_ros.LookupException(f"frame '{frame}' unknown (use wbase, base_link, world or table)")
        out = tf_matrix(self.tf_cache[frame]) @ [p.x, p.y, p.z, 1.0]
        return out[:3] * 1000.0

    def table_to_base(self, p_mm):
        """Point `p_mm` (mm, table) in base_link (m)."""
        return (self.T_base_table @ np.append(np.asarray(p_mm) / 1000.0, 1.0))[:3]

    def state_at(self, t):
        """Commanded (position, velocity, acceleration) at ROS time t.
        At rest: the end of the last trajectory, where the controller
        (open loop) holds its command, if the measured joints are within
        END_TOL_DEG of it; else (no trajectory yet, or the robot is
        somewhere else) the measured joints.

        """
        rest = np.zeros(6)
        if self.traj is not None:
            dt = (t - self.t0).nanoseconds * 1e-9
            if dt < self.traj.duration:
                p, v, a = self.traj.at_time(max(dt, 0.0))[:3]
                return np.array(p), np.array(v), np.array(a)
            end = np.array(self.traj.at_time(self.traj.duration)[0])
            if np.max(np.abs(end - self.joint_pos)) <= math.radians(END_TOL_DEG):
                return end, rest, rest.copy()
        return self.joint_pos.copy(), rest, rest.copy()

    def moving(self):
        """True while the last sent trajectory has not reached its
        end.

        """
        return self.traj is not None and (self.now() - self.t0).nanoseconds * 1e-9 < self.traj.duration

    # ---- Ruckig
    def ruckig(self, pos0, vel0, acc0, target=None, target_vel=None):
        """Plan a jerk-limited Ruckig trajectory from the state (pos0,
        vel0, acc0) (rad, rad/s, rad/s^2).
        With `target` (joint angles, rad) it ends at rest there; with
        None it brakes to standstill (velocity control), or reaches the
        joint velocity `target_vel` (rad/s, --target-velocity).
        Returns (trajectory, None) or (None, error message).

        """
        # target = joint angles: go there and stop. None: brake to standstill as fast as allowed.
        inp = InputParameter(6)
        inp.current_position, inp.current_velocity, inp.current_acceleration = list(pos0), list(vel0), list(acc0)
        inp.target_velocity = [0.0] * 6 if target_vel is None else [float(v) for v in target_vel]
        inp.target_acceleration = [0.0] * 6
        inp.max_velocity, inp.max_acceleration, inp.max_jerk = self.vmax, self.amax, self.jmax
        if target is None:
            inp.control_interface = ControlInterface.Velocity
        else:
            inp.target_position = list(target)
        traj = Trajectory(6)
        res = self.otg.calculate(inp, traj)
        return (traj, None) if res in (Result.Working, Result.Finished) else (None, f"Ruckig failed ({res})")

    # ---- IK of the tool, straight tool path
    def tool_T(self):
        """The tool on the flange link (4x4): the camera
        (camera_optical).

        """
        return self.T_fl_cam

    def view_offset(self):
        """Camera minus the point it is aimed at (m, table) of the pose
        without tilt (straight_pose()): --distance above, --offset to
        the side. Subclasses can place the camera elsewhere on the line
        through the point (follow_target_head_pose.py).

        """
        return np.array([self.args.offset[0], self.args.offset[1], self.args.distance]) / 1000.0

    def straight_pose(self, p, turn):
        """Pose of the tool for the target `p` without tilt (see
        tool_pose()): the camera at `p` + view_offset() (--distance
        above, --offset to the side), aimed at it, image X axis at
        `turn`.

        p
            target point (m, table)
        turn
            rotation about the vertical (rad)

        return
            4x4 pose of the tool (tool_T()) in the table frame (m)

        """
        cam = p + self.view_offset()
        return ik.homog(ik.camera_rotation(p - cam, turn), cam)

    def tool_pose(self, p, turn):
        """Pose of the tool for the target `p`: straight_pose(), tilted
        about a horizontal axis (the J3 axis projected into the table
        plane) round the point the camera is aimed at (`p`) just enough
        that the IK solution has wrist_lean() >= WRIST_MIN. In front of the
        wrist singularity it has that already: no tilt. The tilt
        starts smoothly (lean_needed()).

        p
            target point (m, table)
        turn
            rotation about the vertical (rad), see straight_pose()

        return
            4x4 pose of the tool (tool_T()) in the table frame (m)

        """
        # wrist singularity: pointing straight down, J5 is 0 at one point of the table and J4 turns once round it,
        # to +-180 behind it (J4 swung round or the wrist flipped whenever the target crossed that line). Tilting
        # the tool about the J3 axis adds to J5 x cos(J4) (the wrist bend in the arm plane) and leaves the bend
        # across the arm as it is, so with J5 x cos(J4) >= WRIST_MIN everywhere: J5 >= WRIST_MIN, |J4| < 90 and
        # J4 changes smoothly. The axis is made horizontal so that the image / flange turn about the vertical
        # stays (within ~1-2 deg). Turning the tool round the aimed point adds to the effect (~2.3 deg per deg for
        # the camera at 200 mm); the factor is measured per point (one IK more, a secant step), so it fits every
        # --distance
        T0 = self.straight_pose(p, turn)
        # J2 / J3 axis (table frame, made horizontal) from the wrist centre: J1 as in ik.ik(), also out of reach
        T = self.T_base_table @ T0 @ self.T_tool_flange
        wc = T[:3, 3] - ik.D6 * T[:3, 0]
        axis = self.T_table_base[:3, :3] @ ik.rot_z(math.atan2(wc[1], wc[0])) @ [0.0, 1.0, 0.0]
        axis[2] = 0.0
        c = p                                                             # the point the camera is aimed at

        def tilted(deg):
            """straight_pose() turned `deg` about `axis`, round `c`."""
            R = axis_rotation(axis, -math.radians(deg))
            return ik.homog(R @ T0[:3, :3], c + R @ (T0[:3, 3] - c))

        q = self.ik_raw(T0)
        if q is None:
            return self.tilt_out_of_reach(T0, tilted)
        lean = self.wrist_lean(q)
        need = self.lean_needed(WRIST_MIN - lean)
        if need <= 0.0:
            return T0
        tilt = need / TILT_GUESS
        q = self.ik_raw(tilted(tilt))
        if tilt > 1e-3 and q is not None and self.wrist_lean(q) > lean:
            tilt *= need / (self.wrist_lean(q) - lean)                    # secant: the measured factor
        return tilted(tilt)

    def tilt_out_of_reach(self, T0, tilted):
        """tool_pose() when the untilted pose `T0` is out of reach:
        behind the wrist singularity the far edge is reachable only
        tilted (the tilt brings the tool nearer to the robot). From the
        first reachable tilt of TILT_OUT_OF_REACH, the tilt is raised
        until wrist_lean() is WRIST_MIN (Newton, a few steps; the
        deficit is far beyond WRIST_BAND there). Other edges of the
        reach (lean already high): `T0`, skipped as before.

        T0
            4x4 untilted pose (table, m)
        tilted
            function: tilt (deg) -> 4x4 tilted pose

        return
            4x4 pose of the tool (table, m)

        """
        # without this, some image turns would be just reachable straight down there and others not, and the camera
        # would jump ~100 deg between them
        for tilt in TILT_OUT_OF_REACH:
            q = self.ik_raw(tilted(tilt))
            if q is not None:
                break
        else:
            return T0
        lean = self.wrist_lean(q)
        if lean - TILT_GUESS * tilt >= WRIST_MIN + WRIST_BAND / 2.0:
            return T0                                                     # not behind the singularity
        for _ in range(3):
            if lean >= WRIST_MIN - 0.5:
                break
            q = self.ik_raw(tilted(tilt + 1.0))
            if q is None or self.wrist_lean(q) <= lean:
                break
            tilt += (WRIST_MIN - lean) / (self.wrist_lean(q) - lean)     # slope per deg from 1 deg more
            q = self.ik_raw(tilted(tilt))
            if q is None:
                break
            lean = self.wrist_lean(q)
        return tilted(tilt)

    @staticmethod
    def lean_needed(deficit):
        """How much wrist_lean() the tilt has to add (deg) for a
        `deficit` = WRIST_MIN - wrist_lean() (deg): the deficit, but
        starting smoothly over WRIST_BAND (no kink: a straight path
        through the start of the tilt would get a joint velocity step).
        Never less than the deficit, 0 below -WRIST_BAND / 2.

        """
        u = deficit / WRIST_BAND + 0.5
        if u <= 0.0:
            return 0.0
        if u >= 1.0:
            return deficit
        return WRIST_BAND * (u ** 3 - u ** 4 / 2.0)                    # C2: slope 0 -> 1, curvature 0 at both ends

    @staticmethod
    def wrist_lean(q):
        """J5 x cos(J4) (deg): the wrist bend in the arm plane, small
        near the wrist singularity and negative behind it (J4 towards
        +-180).

        q
            joint angles (rad)

        """
        return math.degrees(q[4]) * math.cos(q[3])

    def ik_raw(self, T_tool):
        """Joint angles (rad) for the tool (tool_T()) at the pose
        `T_tool` (4x4, table frame, m), posture A with the wrist not
        flipped (J5 > 0), straight from the analytic IK (joint limits
        not checked, angles not fitted); None if out of reach.

        """
        # only the one branch used (posture A, J5 > 0): the same angles as ik.solve_pose() but ~5x faster (no
        # other branches, no FK check per call; solve() checks the chosen one). With the tilt of tool_pose() J5 > 0
        # is never near the wrist singularity; the camera looks almost along the tool axis, so every image turn is
        # reachable with J5 > 0
        T = self.T_base_table @ T_tool @ self.T_tool_flange
        for q, shoulder, elbow in ik.ik(T[:3, 3], T[:3, :3]):
            if (shoulder, elbow) == ik.POSTURES["A"] and q[4] > 0:
                return q
        return None

    def ik_tool(self, T_tool, near):
        """ik_raw() fitted into the joint limits, nearest to `near`
        (rad); None if there is no solution within the joint limits.

        """
        q = self.ik_raw(T_tool)
        return None if q is None else ik.fit_limits(q, near)[0]

    def tool_xyzt(self, q):
        """Target point and turn of the tool pose of the joint angles
        `q` (rad), the exact inverse of tool_pose() (also with
        --offset): the point |view_offset()| along the viewing
        direction; turn of the pose without tilt.

        return
            numpy array x, y, z (m, table), turn (rad)

        """
        fp, R = ik.fk(q)
        T = self.T_table_base @ ik.homog(R, fp) @ self.tool_T()
        d = self.view_offset()
        axis, axis0 = T[:3, 2], -d / np.linalg.norm(d)                   # viewing direction, without tilt
        p = T[:3, 3] + np.linalg.norm(d) * axis
        # undo the tilt of tool_pose() exactly: it is a turn about a HORIZONTAL axis, which keeps its own direction,
        # so that axis is horizontal and perpendicular to (axis - axis0); the angle follows from the two viewing
        # directions projected onto the plane perpendicular to it (also with --offset, where axis0 is not vertical)
        R0 = T[:3, :3]
        a = np.cross(axis - axis0, [0.0, 0.0, 1.0])
        if np.linalg.norm(a) > 1e-9:
            a /= np.linalg.norm(a)
            u0, u1 = axis0 - (a @ axis0) * a, axis - (a @ axis) * a
            R0 = axis_rotation(a, -math.atan2(a @ np.cross(u0, u1), u0 @ u1)) @ R0
        # invert ik.camera_rotation(): the image X axis is the horizontal direction `turn` projected onto the
        # image plane, so that direction lies in the plane of X and Z (the camera looks down: Z z < 0)
        x, z = R0[:, 0], R0[:, 2]
        h = -z[2] * x + x[2] * z
        turn = math.atan2(h[1], h[0])
        return np.array([p[0], p[1], p[2], turn])

    def flange_path(self, pos0, vel0, acc0, q_goal):
        """Plan the move to `q_goal` as a straight tool path (the point
        the camera is aimed at, tool_xyzt()): Ruckig on x, y, z (table) and the turn about the
        vertical, from the tool state of (pos0, vel0, acc0), at most
        every CART_DT s converted to joints with tool_pose() and
        ik_tool(); planned slower until every joint keeps its velocity,
        acceleration and jerk limit.
        Returns (JointPath, None), or (None, reason) if there is no
        straight path (the caller then makes a joint move); the reason
        is None if the tool is not yet at a pose of tool_pose() or is
        already there.

        """
        c0 = self.tool_xyzt(pos0)
        goal = self.tool_xyzt(q_goal)
        q = self.ik_tool(self.tool_pose(c0[:3], c0[3]), pos0)
        if q is None or np.degrees(np.max(np.abs(q - pos0))) > CART_START_TOL:
            return None, None                                     # not at a pose of tool_pose() (first approach)
        # tool velocity / acceleration of the start state (numerically, from the joint state)
        h = 1e-3
        cp = self.tool_xyzt(pos0 + vel0 * h + 0.5 * acc0 * h * h)
        cm = self.tool_xyzt(pos0 - vel0 * h + 0.5 * acc0 * h * h)
        cp[3] = c0[3] + wrap(cp[3] - c0[3])
        cm[3] = c0[3] + wrap(cm[3] - c0[3])
        cv0, ca0 = (cp - cm) / (2 * h), (cp - 2 * c0 + cm) / (h * h)
        goal[3] = c0[3] + wrap(goal[3] - c0[3])                  # shortest way round
        base = np.array([CART_LIMITS[0]] * 3 + [CART_LIMITS[1]], dtype=float) * self.args.speed   # (4, 3): v a j
        k = self.flange_k                                         # the last path's factor: usually right at once
        raised = False
        for _ in range(6):
            inp = InputParameter(4)
            inp.current_position, inp.current_velocity, inp.current_acceleration = list(c0), list(cv0), list(ca0)
            inp.target_position, inp.target_velocity, inp.target_acceleration = list(goal), [0.0] * 4, [0.0] * 4
            inp.max_velocity = list(base[:, 0] * k)
            inp.max_acceleration = list(base[:, 1] * k * k)
            inp.max_jerk = list(base[:, 2] * k ** 3)
            inp.synchronization = Synchronization.Phase            # all axes in proportion: a straight line
            ctraj = Trajectory(4)
            try:
                res = self.otg_flange.calculate(inp, ctraj)
            except RuckigError:
                # rare numerical edge case (a distance exactly on a profile boundary): again with 0.1 % less jerk
                inp.max_jerk = list(np.array(inp.max_jerk) * 0.999)
                res = self.otg_flange.calculate(inp, ctraj)
            if res not in (Result.Working, Result.Finished):
                return None, f"Ruckig failed on the straight path ({res})"
            if ctraj.duration < 1e-3:
                return None, None                                  # already there (the joint move says so)
            # evenly spaced (no short last step: it made the numerical acceleration / jerk spike at the end)
            n = max(2, int(math.ceil(ctraj.duration / CART_DT)) + 1)
            times = np.linspace(0.0, ctraj.duration, n)
            Q, near = [], np.asarray(pos0, dtype=float)
            for t in times:
                c = ctraj.at_time(t)[0]
                q = self.ik_tool(self.tool_pose(np.array(c[:3]), c[3]), near)
                if q is None:
                    xy = np.round(np.array(c[:2]) * 1000)
                    return None, f"straight path not reachable at x {xy[0]:.0f} y {xy[1]:.0f} mm"
                Q.append(q)
                near = q
            Q[0] = np.asarray(pos0, dtype=float)                   # start exactly in the commanded state (checked)
            path = JointPath(times, Q, vel0, acc0)
            rv = float(np.max(np.abs(path.V) / np.array(self.vmax)))
            ra = float(np.max(np.abs(path.A) / np.array(self.amax)))
            rj = float(np.max(np.abs(path.J) / np.array(self.jmax)))
            # how close the joints come to their limits, as a speed factor (v ~ k, a ~ k^2, j ~ k^3)
            m = max(rv, math.sqrt(ra), rj ** (1.0 / 3.0))
            if m <= 1.0:
                if m < 0.92 and k < 1.0 and not raised:           # the old factor is too slow for this path: once faster
                    k, raised = min(1.0, k * 0.95 / m), True
                    continue
                self.flange_k = k
                return path, None
            k *= 0.95 / m
            if k < CART_K_MIN:
                return None, "straight path too slow (wrist singularity on the way?)"
        return None, "straight path: joint limits not kept even when planned slower"

    @staticmethod
    def sample(traj, dt):
        """Sample `traj` every `dt` s (plus its end) into a list of (t,
        position, velocity, acceleration).

        """
        # arange can give a last element at (or a float above) the duration: left out, so no time comes twice
        # (the controller rejects a trajectory whose times do not increase)
        times = [t for t in np.arange(dt, traj.duration, dt) if t < traj.duration - 1e-6] + [traj.duration]
        return [(t, *(np.array(v) for v in traj.at_time(t)[:3])) for t in times]

    @staticmethod
    def build_msg(samples, t_start):
        """Build a JointTrajectory from (t, p, v, a) samples, stamped to
        start at ROS time `t_start`.

        """
        msg = JointTrajectory()
        msg.header.stamp = t_start.to_msg()
        msg.joint_names = JOINTS
        for t, p, v, a in samples:
            pt = JointTrajectoryPoint(positions=[float(x) for x in p], velocities=[float(x) for x in v],
                                      accelerations=[float(x) for x in a])
            pt.time_from_start = DurationMsg(sec=int(t), nanosec=int((t % 1.0) * 1e9))
            msg.points.append(pt)
        return msg

    def send(self, traj, t_start, msg=None):
        """Publish `msg` (or one built from `traj`) and remember `traj`
        as the running trajectory from `t_start`.

        """
        self.pub.publish(msg or self.build_msg(self.sample(traj, SAMPLE_DT), t_start))
        self.traj, self.t0 = traj, t_start

    def check_path(self, samples):
        """Check sampled positions against the joint limits and (unless
        disabled) MoveIt collisions.
        Collision checks run every CHECK_DT s in batches of CHECK_BATCH,
        with an overall 0.5 s timeout.
        Returns None if the path is fine, else the reason (str).

        """
        for t, p, _, _ in samples:
            out = (p < self.lower - 1e-6) | (p > self.upper + 1e-6)
            if out.any():
                return f"{JOINTS[int(np.argmax(out))]} would leave its limit at t = {t:.2f} s"
        if self.args.no_collision_check:
            return None
        step = max(1, int(round(CHECK_DT / SAMPLE_DT)))
        checked = samples[step - 1::step] + ([samples[-1]] if len(samples) % step else [])
        # in batches: the service queue holds only ~10 requests, more sent at once are lost (never answered)
        deadline = time.monotonic() + 0.5
        for i in range(0, len(checked), CHECK_BATCH):
            futures = []
            for t, p, _, _ in checked[i:i + CHECK_BATCH]:
                req = GetStateValidity.Request()
                req.group_name = GROUP
                req.robot_state.joint_state = JointState(name=JOINTS, position=[float(x) for x in p])
                futures.append((t, self.valid_client.call_async(req)))
            while not all(f.done() for _, f in futures):
                if time.monotonic() > deadline:
                    return "no answer from /check_state_validity"
                rclpy.spin_once(self, timeout_sec=0.001)
            for t, f in futures:
                res = f.result()
                if not res.valid:
                    what = (", ".join(sorted({f"{c.contact_body_1}-{c.contact_body_2}" for c in res.contacts}))
                            or "invalid")
                    return f"collision at t = {t:.2f} s ({what})"
        return None

    # ---- one point
    def handle_point(self, msg):
        """Try a point with --lead, retrying once with a longer lead if
        too slow; None if sent, else the reason.

        """
        # returns None when sent, else the reason why the point was skipped.
        # Long trajectories (e.g. the J1 swing) need many collision checks and can take longer than --lead:
        # then the point is calculated once more at once, with a lead that fits the time it took.
        # lead: at least --lead, else what the last calculations took (a straight path can need 10-40 ms): the first
        # attempt then succeeds instead of being thrown away and calculated again with a longer lead
        res = self.debug_try(msg, max(self.args.lead, 1.3 * self.calc_s + 0.003))
        if isinstance(res, float):
            self.calc_s = max(res, 0.6 * self.calc_s)
            res = self.debug_try(msg, res * 1.5 + 0.005)
            if isinstance(res, float):
                return f"calculation took {res * 1000:.0f} ms, even with a longer lead"
        return res

    def debug_try(self, msg, lead):
        """try_point(), and with --debug record the attempt (timings
        filled in by try_point, result, total).

        """
        if not self.dbg:
            return self.try_point(msg, lead)
        self.att = {"t": self.dbg.t(), "source": self.last_source, "lead_ms": lead * 1000}
        t0 = time.monotonic()
        res = self.try_point(msg, lead)
        self.att["total_ms"] = (time.monotonic() - t0) * 1000
        self.att["result"] = ("sent" if res is None else f"too slow for lead {lead * 1000:.0f} ms"
                              if isinstance(res, float) else res)
        self.dbg.attempt(self.att)
        self.att = None
        return res

    def try_point(self, msg, lead):
        """One attempt to follow `msg`: IK, Ruckig, checks, and publish
        if done before the start time.
        `lead` is the time (s) between now and the trajectory start.
        Returns None when sent (or already there), a reason (str) when
        skipped, or the calculation time (float, s) when it took longer
        than `lead`.

        """
        # one attempt with this lead (s). Returns None when sent, a reason (str) when skipped,
        # or the time it took (float, s) when it took longer than the lead
        t0 = time.monotonic()
        t_start = self.now() + Duration(seconds=lead)
        pos0, vel0, acc0 = self.state_at(t_start)
        try:
            x, y, z = self.to_table_mm(msg)
        except tf2_ros.TransformException as e:
            return f"no transform '{msg.header.frame_id}' -> {TABLE}: {e}"
        att = self.att if self.att is not None else {}          # --debug record (a throw-away dict without it)
        att.update(x=x, y=y, z=z, q0=pos0)
        # never aim below the table; --aim table: always at the table surface
        z = 0.0 if self.args.aim == "table" else max(z, 0.0)
        # deadband: a target this close to the last sent one is noise (or the 3D camera's own motion), not the
        # piglet moving: send nothing, so the robot and the 3D camera cannot rock each other up
        target = np.array([x, y, z])
        fit = self.servo_velocity() if self.args.target_velocity and self.last_source == "3d" else None
        if fit is None and self.sent_target is not None:            # moving with the piglet: no deadband
            d = target - self.sent_target
            if math.hypot(d[0], d[1]) < self.args.deadband[0] and abs(d[2]) < self.args.deadband[1]:
                return HOLD
        t_ik = time.monotonic()
        plan = self.plan_servo(fit, target, t_start, pos0, vel0, acc0) if fit is not None else None
        if plan is not None:
            s, goal, traj = plan
        else:
            s, why, goal = self.solve(x, y, z, pos0)
        att["ik_ms"] = (time.monotonic() - t_ik) * 1000
        if s is None:
            return why
        att["q_target"] = s["q"]
        t_rk = time.monotonic()
        if plan is None:
            traj = None
            if self.last_source == "2d":
                # 2D point far away (CART_MIN_MM): straight path of the camera, no dip from the long J1 swing; not
                # while it is not yet at a pose of tool_pose() (first approach: joint move)
                far = np.hypot(*(self.tool_xyzt(s["q"])[:2] - self.tool_xyzt(pos0)[:2])) * 1000
                if far > CART_MIN_MM:
                    traj, _ = self.flange_path(pos0, vel0, acc0, s["q"])
        att["path"] = "velocity" if plan is not None else "straight" if traj is not None else "joint"
        err = None
        if traj is None:                                    # no straight path (not needed or not possible)
            traj, err = self.ruckig(pos0, vel0, acc0, s["q"])
        att["ruckig_ms"] = (time.monotonic() - t_rk) * 1000
        if err:
            return err
        if traj.duration < 1e-3:
            return None                                 # already there
        samples = self.sample(traj, SAMPLE_DT)
        att["traj_duration_s"] = traj.duration
        if self.dbg:
            vmax = np.max(np.abs([v for _, _, v, _ in samples]), axis=0)          # rad/s per joint
            j = int(np.argmax(vmax / self.vmax))
            att.update(max_planned_speed_deg_s=math.degrees(vmax[j]), max_speed_joint=JOINTS[j],
                       max_speed_of_limit=vmax[j] / self.vmax[j])
            stamp = Time.from_msg(msg.header.stamp)
            if stamp.nanoseconds > 0:
                att["latency_frame_to_start_ms"] = (t_start - stamp).nanoseconds * 1e-6
        t_ck = time.monotonic()
        err = self.check_path(samples)
        att["check_ms"] = (time.monotonic() - t_ck) * 1000
        if err:
            return err
        out = self.build_msg(samples, t_start)
        # everything done (message built): only now check the time, then publish at once
        if self.now() > t_start:
            return time.monotonic() - t0
        self.calc_s = max(time.monotonic() - t0, 0.6 * self.calc_s)   # decays again after a long calculation
        self.send(traj, t_start, out)
        self.goal = goal
        # deadband reference: the point of a move to rest. After a velocity command the robot ends 10-30 mm past
        # the raw target (it keeps the velocity, then brakes), so no reference: the next slow point always gets
        # its move to rest onto the piglet
        self.sent_target = target if plan is None else None
        if plan is not None:
            self.stats["vel"] += 1
        j6_turn = math.degrees(s["q"][5] - pos0[5])
        if abs(j6_turn) > JUMP_DEG and not self.wrist_jump:
            print(f"  J6 turns {j6_turn:+.0f} deg: the tool turns round (J6 near its limit)")
        self.wrist_jump = abs(j6_turn) > JUMP_DEG       # print once per jump
        return None

    def servo_velocity(self):
        """Piglet position and velocity for --target-velocity: line fit
        over the last VEL_POINTS 3D points (x-y, table, capture times).

        return
            (x-y mm at the newest capture time, that time (s), velocity
            x-y mm/s), or None if there are fewer points, the newest is
            older than RUN_GAP_3D, or it is slower than VEL_ON (VEL_OFF
            while the velocity command is on)

        """
        fit = None
        if len(self.hist_3d) == VEL_POINTS:
            h = np.array(self.hist_3d)
            if self.now().nanoseconds * 1e-9 - h[-1, 0] <= RUN_GAP_3D:
                c = np.polyfit(h[:, 0] - h[-1, 0], h[:, 1:3], 1)          # rows: slopes (mm/s), positions (mm)
                if np.hypot(*c[0]) >= (VEL_OFF if self.servo_on else VEL_ON):
                    fit = (c[1], h[-1, 0], c[0])
        self.servo_on = fit is not None
        return fit

    def plan_servo(self, fit, target, t_start, pos0, vel0, acc0):
        """--target-velocity: velocity command for this point (see the
        module docstring) as a trajectory: Ruckig to the commanded
        joint velocity, keep it SERVO_HOLD s, braking tail.

        fit
            piglet position, its time, velocity (servo_velocity())
        target
            target point (x, y, z mm, table) as without the option (its
            z is used)
        t_start
            ROS time the trajectory starts
        pos0, vel0, acc0
            commanded joint state at t_start (rad, rad/s, rad/s^2)

        return
            (solution dict, goal in base_link (m), ChainPath), or None
            if not possible (then planned as without the option)

        """
        xy, t_fit, v = fit
        ahead = v * (t_start.nanoseconds * 1e-9 - t_fit)               # where the piglet is at t_start
        n = np.hypot(*ahead)
        if n > SERVO_MAX_AHEAD_MM:
            ahead *= SERVO_MAX_AHEAD_MM / n
        p = target.copy()
        p[:2] = xy + ahead
        s, _, goal = self.solve(*p, pos0)
        if s is None:
            return None
        if np.hypot(*(self.tool_xyzt(s["q"])[:2] - self.tool_xyzt(pos0)[:2])) * 1000 > SERVO_MAX_ERR_MM:
            return None                                                 # a jump: move there first
        # feed-forward: the same pose VEL_DT later along the piglet velocity
        p2 = p.copy()
        p2[:2] += v * VEL_DT
        s2, _ = self.solve_at(p2, math.degrees(self.tool_xyzt(s["q"])[3]), s["q"])
        if s2 is None:
            return None
        qd = self.args.servo_ff * (s2["q"] - s["q"]) / VEL_DT + self.args.servo_gain * (s["q"] - np.asarray(pos0))
        k = float(np.max(np.abs(qd) / np.asarray(self.vmax)))
        if k > VEL_LIMIT:
            qd *= VEL_LIMIT / k
        ramp, err = self.ruckig(pos0, vel0, acc0, target_vel=qd)        # to the commanded velocity
        if err:
            return None
        q1 = np.asarray(ramp.at_time(ramp.duration)[0])
        cruise = CruisePath(q1, qd, SERVO_HOLD)
        tail, err = self.ruckig(q1 + qd * SERVO_HOLD, qd, np.zeros(6))  # braking tail: to rest
        if err:
            return None
        return s, goal, ChainPath([ramp, cruise, tail])

    def solve(self, x, y, z, pos0):
        """IK for the target (x, y, z) on the table (mm, z = height):
        (solution or None, reason, goal in base_link (m)).

        The turn (image X axis about the vertical, table axes) is free: every point tries
        the whole circle (TURN_FIRST) and takes the least joint motion
        among the turns that keep MIN_MARGIN to every joint limit; only
        the wrist not flipped (J5 > 0) is used (see solve_at()). If no
        turn keeps MIN_MARGIN (edge of the reach), the point is skipped
        and the robot stays at the edge. A turn other than the one with
        the least joint motion is only taken for the margin if it gains
        at least MARGIN_GAIN (else: edge of the reach as well).

        """
        # the turn about the vertical does not matter for following, so every point takes the whole circle and the
        # least joint motion (a kept turn would make J6 turn up to ~90 deg on a jump, and near the edge of the reach
        # the camera would circle round the flange axis, J6 270 deg)
        cands, why = [], "out of reach or outside the joint limits"
        for t in TURN_FIRST:
            s, w = self.solve_at((x, y, z), t, pos0)
            if s is None:
                why = w or why
                continue
            cands.append(s)
        goal = self.table_to_base((x, y, z))                # target point, base_link
        if not cands:
            return None, why, goal
        good = [s for s in cands if s["margin"] >= MIN_MARGIN]
        if not good:
            # edge of the reach: stay at the edge instead of taking whichever turn has the most margin (that changes
            # with every few mm of the target and spins J6)
            return None, self.edge_why(cands), goal
        best = min(good, key=lambda s: s["dist"])
        least = min(cands, key=lambda s: s["dist"])
        if best is not least and best["margin"] < least["margin"] + MARGIN_GAIN:
            # the margin is set by J1..J5 (e.g. J3 right below wbase) and hardly depends on the turn (9.9 vs 10.2
            # deg): another turn would turn the image ~100 deg for a few tenths of a degree, and back a moment later.
            # Edge of the reach instead
            return None, self.edge_why(cands), goal
        return best, "", goal

    @staticmethod
    def edge_why(cands):
        """Skip reason when none of the solutions `cands` keeps
        MIN_MARGIN (edge of the reach).

        """
        best = max(s["margin"] for s in cands)
        own = "".join(f", {j} {m:.0f}" for j, m in JOINT_MARGIN.items())
        return (f"edge of the reach: no turn keeps {MIN_MARGIN:.0f} deg{own} to every joint limit "
                f"(best {best:.0f} of {MIN_MARGIN:.0f})")

    def solve_at(self, p_mm, turn_deg, pos0):
        """One IK attempt: target `p_mm` (mm, table) with the turn
        `turn_deg` (see solve()), the tool posed by tool_pose(), posture
        A with J5 > 0 (ik_tool()).
        Returns (solution dict with "q" (rad), "margin" (deg to the
        nearest joint limit), "dist" (sum |q - pos0|, rad), or None,
        why).

        """
        p = np.asarray(p_mm, dtype=float) / 1000.0
        T_tool = self.tool_pose(p, math.radians(turn_deg))
        q = self.ik_tool(T_tool, pos0)
        if q is None:
            return None, "no solution in posture A with J5 > 0 within the joint limits"
        # FK check (as ik.solve_pose()): the tool really is at T_tool (0.01 mm / 0.01 deg)
        fp, R = ik.fk(q)
        T = self.T_table_base @ ik.homog(R, fp) @ self.tool_T()
        err_mm = np.linalg.norm(T[:3, 3] - T_tool[:3, 3]) * 1000
        cos = (np.trace(T[:3, :3].T @ T_tool[:3, :3]) - 1) / 2
        if err_mm > 0.01 or math.degrees(math.acos(max(-1.0, min(1.0, cos)))) > 0.01:
            return None, "IK solution failed the FK check"
        return {"q": q, "margin": limit_margin(q), "dist": float(np.abs(q - pos0).sum())}, ""

    def camera_pose(self, q):
        """Pose (4x4) of camera_optical in base_link for joint angles q
        (rad).

        """
        # camera_optical in base_link (4x4) for joint angles q
        p, R = ik.fk(q)
        return ik.homog(R, p) @ self.T_fl_cam


    def status(self):
        """Print a status line (points, sent, skipped, slowest calc,
        distance to the goal) and reset the counts.

        """
        st = self.stats
        line = ("HAND: stopped | " if self.hand_stopped else "") + (
                f"{st['in']:3d} points, {st['sent']:3d} sent, {st['skipped']:3d} skipped, "
                f"slowest calc {st['calc'] * 1000:4.1f} ms")
        if self.goal is not None and self.joint_pos is not None:
            C = self.camera_pose(self.joint_pos)
            d = self.goal - C[:3, 3]
            along = float(d @ C[:3, 2])                                       # distance along the optical axis
            off_axis = np.linalg.norm(d - along * C[:3, 2]) * 1000
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(C[:3, 2] @ self.down_base)))))   # from vertical
            line += (f" | camera axis {off_axis:5.1f} mm from the target, {along * 1000:4.0f} mm away, "
                     f"tilt {tilt:4.1f} deg" + (" (moving)" if self.moving() else ""))
        if st["why"]:
            line += f" | last skip: {st['why']}"
        if st["held"]:
            line += f" | {st['held']} held (deadband)"
        if st["vel"]:
            line += f" | {st['vel']} velocity commands"
        if st["low_3d"]:
            line += (f" | {st['low_3d']} 3D points dropped: below {self.args.min_height_3d:.0f} mm above the table "
                     f"(last {st['low_3d_h']:.0f} mm)")
        print(line)
        self.stats = {"in": 0, "sent": 0, "skipped": 0, "why": "", "calc": 0.0, "low_3d": 0, "low_3d_h": 0.0,
                      "held": 0, "vel": 0}

    def stop(self):
        """Brake smoothly to standstill if moving and wait until the
        braking trajectory has ended.

        """
        # brake smoothly from the current motion state to standstill
        if not self.moving():
            return
        t_start = self.now() + Duration(seconds=self.args.lead)
        traj, err = self.ruckig(*self.state_at(t_start))
        if err:
            print(f"{err}: sending an empty trajectory (controller holds position)")
            self.pub.publish(JointTrajectory(joint_names=JOINTS))
            return
        self.send(traj, t_start)
        end = time.monotonic() + self.args.lead + traj.duration + 0.1
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
        print(f"braked to a stop in {traj.duration:.2f} s")


def circle_publisher(node, topic, radius_mm, period):
    """Publish a test target on `topic`: a circle of `radius_mm` on the
    table around the point below wbase (table frame).
    One turn per `period` s, published at 20 Hz by a timer of `node`.

    """
    # test target: moves on a circle on the table surface around the point below wbase, one turn per `period` s, 20 Hz
    pub = node.create_publisher(TargetPoints, topic, 10)
    t0 = time.monotonic()

    def tick():
        """Timer callback: publish the current circle point (m, table
        frame, z = 0: table surface).

        """
        a = 2 * math.pi * (time.monotonic() - t0) / period
        cx, cy = node.reach_centre / 1000.0
        msg = TargetPoints()                      # nose_valid stays False: no orientation
        msg.header.frame_id = TABLE
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.neck_valid = True
        msg.neck.x, msg.neck.y = cx + radius_mm / 1000.0 * math.cos(a), cy + radius_mm / 1000.0 * math.sin(a)
        msg.neck.z = 0.0
        pub.publish(msg)
    node.create_timer(0.05, tick)


class QuietPipe:
    """stdout / stderr that drops what it cannot write: the follower runs as
    `python ... | tee log`, and Ctrl+C ends tee too; a print after that
    raised BrokenPipeError and skipped the braking and the laser OFF
    (21.12.2026).

    """

    def __init__(self, stream):
        """Wrap `stream` (sys.stdout or sys.stderr)."""
        self.stream = stream

    def write(self, text):
        """Write `text`; nothing if the pipe is gone."""
        try:
            return self.stream.write(text)
        except OSError:                                   # BrokenPipeError is an OSError
            return len(text)

    def flush(self):
        """Flush; nothing if the pipe is gone."""
        try:
            self.stream.flush()
        except OSError:
            pass

    def __getattr__(self, name):
        """Everything else from the wrapped stream."""
        return getattr(self.stream, name)


def main():
    """Parse the command line, start the node and run the follow loop
    until Ctrl+C (then brake).

    """
    sys.stdout, sys.stderr = QuietPipe(sys.stdout), QuietPipe(sys.stderr)   # Ctrl+C with | tee: still brake, lasers OFF
    parser = argparse.ArgumentParser(description="Follow the target points with IK (posture A) + Ruckig: "
                                                 "the 3D camera looking straight down at them")
    parser.add_argument("--topic-2d", default=TOPIC_2D, help=f"2D target topic (default {TOPIC_2D})")
    parser.add_argument("--topic-3d", default=TOPIC_3D, help=f"3D target topic (default {TOPIC_3D})")
    parser.add_argument("--three-d-timeout", type=float, default=THREE_D_TIMEOUT,
                        help=f"seconds without a 3D point before switching back to 2D (default {THREE_D_TIMEOUT})")
    parser.add_argument("--min-3d-points", type=int, default=MIN_3D_POINTS,
                        help=f"3D takes over from 2D only after this many 3D points in a row, gaps < {RUN_GAP_3D} s "
                             f"(default {MIN_3D_POINTS}; 1 = at once)")
    parser.add_argument("--min-2d-points", type=int, default=MIN_2D_POINTS,
                        help=f"after a switch to 2D and at the start: drive only once this many NEW 2D points agree "
                             f"(default {MIN_2D_POINTS}; 1 = the first new point)")
    parser.add_argument("--agree-mm", type=float, default=AGREE_MM,
                        help=f"mm (x-y), points in a row only count for --min-3d-points / --min-2d-points if each is "
                             f"this close to the previous one (default {AGREE_MM:.0f})")
    parser.add_argument("--deadband", type=float, nargs=2, default=list(DEADBAND), metavar=("XY_MM", "Z_MM"),
                        help=f"a target closer than this to the last sent one (x-y, height) does not move the robot "
                             f"(default {DEADBAND[0]:.0f} {DEADBAND[1]:.0f}; 0 0 = off)")
    parser.add_argument("--min-height-3d", type=float, default=MIN_HEIGHT_3D,
                        help=f"mm, 3D points less than this above the table are dropped (default {MIN_HEIGHT_3D:.0f}); "
                             "they do not take over from 2D")
    parser.add_argument("--controller-topic", default=TRAJ_TOPIC)
    # camera mode is the only mode; --mode camera is accepted
    parser.add_argument("--mode", choices=["camera"], help=argparse.SUPPRESS)
    parser.add_argument("--distance", type=float, default=DISTANCE,
                        help=f"mm, camera (optical centre) above the target point (default {DISTANCE:.0f})")
    parser.add_argument("--offset", type=float, nargs=2, default=[0.0, 0.0], metavar=("X", "Y"),
                        help="mm, camera this far to the side of the point (x y, table axes), "
                             "tilted to look at it (default 0 0 = straight down)")
    parser.add_argument("--aim", choices=["point", "table"], default="point",
                        help="point = look at the 3D point (default); table = ignore its z, "
                             "look at the table surface below it")
    parser.add_argument("--speed", type=float, default=SPEED,
                        help=f"fraction of the joint velocity/acceleration/jerk limits (default {SPEED})")
    parser.add_argument("--no-collision-check", action="store_true",
                        help="skip the MoveIt collision check (faster, only for tests without MoveIt)")
    parser.add_argument("--test-circle", type=float, metavar="RADIUS_MM",
                        help="also publish a test target on the 2D topic: circle on the table, this radius around "
                             "the point below wbase")
    parser.add_argument("--test-period", type=float, default=10.0, help="s per turn of the test circle (default 10)")
    parser.add_argument("--lead", type=float, default=LEAD,
                        help=f"s, a new trajectory starts this long after the point arrived (default {LEAD}); "
                             "must be longer than 'slowest calc' in the status line")
    parser.add_argument("--debug", nargs="?", const=DEBUG_DIR, default=None, metavar="DIR",
                        help="record the received points, every follower attempt (IK / Ruckig / collision check "
                             "timings) and the joint states as CSV into DIR/run_<date>_<time>/ "
                             f"(default DIR: {DEBUG_DIR}); summary at Ctrl+C")
    parser.add_argument("--target-velocity", action=argparse.BooleanOptionalAction, default=True,
                        help="3D points while the piglet moves (from {:.0f} mm/s): a velocity command = piglet "
                             "velocity + --servo-gain x position error, instead of a move to rest at the point. "
                             "On by default; --no-target-velocity = a move to rest at every point".format(VEL_ON))
    parser.add_argument("--servo-gain", type=float, default=SERVO_GAIN, metavar="K",
                        help=f"1/s, with --target-velocity: position error corrected at this rate (default "
                             f"{SERVO_GAIN:g}; higher = closer but more prone to swinging)")
    parser.add_argument("--servo-ff", type=float, default=SERVO_FF, metavar="F",
                        help=f"with --target-velocity: fraction of the piglet velocity commanded directly "
                             f"(default {SERVO_FF:g}; 1 = least lag, lower = less overshoot when it stops / turns)")
    parser.add_argument("--real", action="store_true",
                        help=f"run on the REAL robot (--speed at most {MAX_SPEED_REAL}); "
                             "without it only the simulation (use_mock:=true) is accepted")
    args = parser.parse_args()
    if args.servo_gain <= 0.0:
        parser.error("--servo-gain must be greater than 0")
    if not 0.0 <= args.servo_ff <= 1.0:
        parser.error("--servo-ff must be between 0 and 1")
    if args.min_3d_points < 1 or args.min_2d_points < 1:
        parser.error("--min-3d-points and --min-2d-points must be at least 1")
    if args.three_d_timeout <= 0.0:
        parser.error("--three-d-timeout must be greater than 0")
    top = MAX_SPEED_REAL if args.real else MAX_SPEED
    if not 0.0 < args.speed <= top:
        parser.error(f"--speed must be > 0 and at most {top}{' with --real' if args.real else ''}")

    # no rclpy signal handler: on Ctrl+C the node must still be able to send the braking trajectory
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = FollowTarget(args)
    try:
        node.startup()
        if args.test_circle:
            circle_publisher(node, args.topic_2d, args.test_circle, args.test_period)
            print(f"test target: circle r = {args.test_circle:.0f} mm, {args.test_period:.0f} s per turn")
        print(f"following 2D {args.topic_2d}; 3D override {args.topic_3d}; "
              f"fallback after {args.three_d_timeout:.2f} s without 3D (Ctrl+C = brake and stop)")
        next_status = time.monotonic() + STATUS_EVERY
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.002)
            msg = node.next_point()
            if node.hand_seen():                  # safety: a hand in the 3D image stops the robot
                if not node.hand_stopped:
                    node.hand_stopped = True
                    print(f"HAND in the 3D image: braking; following again {HAND_HOLD:g} s after the last hand")
                    node.stop()
                msg = None                        # points while the hand is there are dropped
            elif node.hand_stopped:
                node.hand_stopped = False
                print(f"no hand for {HAND_HOLD:g} s: following again")
            if msg is not None:
                t_calc = time.monotonic()
                why = node.handle_point(msg)
                node.stats["calc"] = max(node.stats["calc"], time.monotonic() - t_calc)
                if why is None:
                    node.stats["sent"] += 1
                elif why == HOLD:
                    node.stats["held"] += 1
                else:
                    node.stats["skipped"] += 1
                    node.stats["why"] = why
            if time.monotonic() >= next_status:
                node.status()
                next_status += STATUS_EVERY
    except KeyboardInterrupt:
        print("\nCtrl+C: braking ...")
        node.stop()
    except Exception:
        # an unexpected error (e.g. RuckigError, IK, TF): brake as on Ctrl+C instead of leaving the last trajectory
        # running without the node, then end with the error
        traceback.print_exc()
        print("\nerror: braking ...")
        try:
            node.stop()
        except Exception as e:                                    # the braking itself failed
            print(f"braking failed ({e}): the last trajectory runs to its end (it ends at rest)")
        raise SystemExit(1)
    finally:
        node.destroy_node()                         # lasers off first: its spin still runs callbacks that log
        if node.dbg:
            node.dbg.close()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
