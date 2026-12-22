"""Tests of the follower's math core (ruckig/follow_target.py), offline:
the FollowTarget methods are run without a ROS node, with the cell
transforms of the wall IK (the same ones check_cell() compares with TF
at the start). Needs ROS sourced (follow_target imports rclpy) and the
ruckig Python package; skipped otherwise. No robot, no running ROS.

Run (from ~/NeuroStun):
    source /opt/ros/jazzy/setup.bash && \\
        source ~/ws_fanuc/install/setup.bash
    uv run --project ~/NeuroStun python -m unittest discover -s tests -v
"""

import math
import sys
import types
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "ruckig"))
sys.path.insert(0, str(ROOT / "kinematics"))
try:
    import follow_target as ft
    import inverse_kinematics_wall as ik
except ImportError as e:                       # ROS not sourced / no ruckig
    ft = None
    SKIP = f"follow_target not importable ({e}): source ROS first"
    print(f"\n*** {Path(__file__).name}: ALL TESTS SKIPPED, {SKIP} ***\n", file=sys.stderr)
else:
    SKIP = ""

# the cell shipped with the repository (config.yaml, flange_3d/hand_eye_result.yaml): the reach test checks it,
# another cell (table height, mounting, camera, --distance) has its own reach
REFERENCE_CELL = ft is not None and (
    math.isclose(ik.TABLE_Z, 0.640) and np.allclose(ik.MOUNT_XYZ, (0.0, 0.124, 1.688))
    and np.allclose(np.degrees(ik.MOUNT_RPY), (90.0, 90.0, 180.0))
    and np.allclose(ik.CAM_XYZ, (0.011321, 0.003373, 0.176262), atol=0.005) and ft.DISTANCE == 300.0)

NECK_MM = 220.0      # neck above the table (pig; table 0.640 m: neck 0.860 m above the floor)


def follower(distance=ft.DISTANCE if ft else 300.0):
    """FollowTarget with the transforms startup() reads from TF, here
    from the wall IK (no ROS node).

    """
    f = object.__new__(ft.FollowTarget)
    f.args = types.SimpleNamespace(distance=distance, offset=[0.0, 0.0],
                                   aim="point")
    f.T_fl_cam = ik.T_FL_CAM
    T_table_world = ik.homog(np.eye(3), [0.0, 0.0, -ik.TABLE_Z])
    f.T_table_base = T_table_world @ ik.T_WORLD_BASE
    f.T_base_table = np.linalg.inv(f.T_table_base)
    f.T_tool_flange = np.linalg.inv(f.tool_T())
    return f


def best_margin(f, x_mm, y_mm, z_mm):
    """Largest joint limit margin over all turns of TURN_FIRST (-1 if
    none is reachable).

    """
    margins = []
    for t in ft.TURN_FIRST:
        s, _ = f.solve_at((x_mm, y_mm, z_mm), t, np.zeros(6))
        if s is not None:
            margins.append(s["margin"])
    return max(margins, default=-1.0)


@unittest.skipIf(ft is None, SKIP)
class TestFollower(unittest.TestCase):
    """Pose, tilt and reach of the camera (camera mode, the only one)."""

    @unittest.skipUnless(REFERENCE_CELL, "checks the reach of the shipped cell; config.yaml / the hand-eye "
                         "calibration describe another cell (table height, mounting, camera or distance)")
    def test_no_holes_below_wbase(self):
        """Camera --distance (300 mm) above a neck 220 mm above the
        table: every point of the strip below the robot (x -0.1..0.1,
        y -0.1..0.6 m) is followed, i.e. one turn keeps MIN_MARGIN (J3
        its own JOINT_MARGIN). The strip is hole-free up to a neck ~0.864 m
        above the floor (table 0.640 m + 220 mm = 0.860 m); with a higher
        neck J3 reaches its limit here.

        """
        f = follower()
        holes = []
        for x in np.arange(-0.10, 0.1001, 0.025):
            for y in np.arange(-0.10, 0.6001, 0.025):
                m = best_margin(f, x * 1000, y * 1000, NECK_MM)
                if m < ft.MIN_MARGIN:
                    holes.append((round(x, 3), round(y, 3)))
        self.assertEqual(holes, [], f"not followed (x, y m): {holes}")

    def test_smooth_across_wrist_singularity(self):
        """Along x 0 from y 0.50 to 1.05 m (across the wrist
        singularity at ~0.8 m) in 5 mm steps, the turn chosen as the
        follower does (least motion from the previous point): every
        point followed, no joint jumps (J4 swing / wrist flip), J5 > 0
        and J5 x cos(J4) kept near WRIST_MIN by the tilt.

        """
        f = follower()
        q_prev = np.zeros(6)
        steps = []
        for y in np.arange(0.50, 1.0501, 0.005):
            s, why, _ = f.solve(0.0, y * 1000, NECK_MM, q_prev)
            self.assertIsNotNone(s, f"y {y:.3f}: {why}")
            q = s["q"]
            if y > 0.50:
                steps.append(math.degrees(np.max(np.abs(q - q_prev))))
            self.assertGreater(math.degrees(q[4]), 8.0)
            self.assertLess(abs(math.degrees(q[3])), 90.0)
            self.assertGreater(f.wrist_lean(q), ft.WRIST_MIN - 1.0)
            q_prev = q
        self.assertLess(max(steps), 3.0,
                        "a joint jumps between two points 5 mm apart")

    def test_tool_xyzt_inverts_tool_pose(self):
        """tool_xyzt() gives back the target point and turn of
        tool_pose(), also where the tool is tilted (y > 0.75 m) and
        with --offset (the camera looks at the point at an angle).

        """
        for offset in ([0.0, 0.0], [0.0, -100.0], [100.0, 0.0], [-70.0, 70.0]):
            with self.subTest(offset=offset):
                self.check_tool_xyzt(offset)

    def check_tool_xyzt(self, offset):
        """test_tool_xyzt_inverts_tool_pose() for one --offset (mm)."""
        f = follower()
        f.args.offset = offset
        rng = np.random.default_rng(2)
        n = 0
        while n < 50:
            p = np.array([rng.uniform(-0.5, 0.5), rng.uniform(0.0, 1.0), NECK_MM / 1000.0])
            turn = rng.uniform(-math.pi, math.pi)
            q = f.ik_tool(f.tool_pose(p, turn), np.zeros(6))
            if q is None:
                continue
            n += 1
            back = f.tool_xyzt(q)
            self.assertLess(np.linalg.norm(back[:3] - p) * 1000, 0.1)
            self.assertLess(abs(math.degrees(ik.wrap(back[3] - turn))), 0.1)

    def test_lean_needed_smooth(self):
        """lean_needed(): 0 below -WRIST_BAND/2, the deficit above
        +WRIST_BAND/2, continuous and never less than the deficit in
        between.

        """
        b = ft.WRIST_BAND / 2.0
        self.assertEqual(ft.FollowTarget.lean_needed(-b - 0.1), 0.0)
        self.assertAlmostEqual(ft.FollowTarget.lean_needed(b + 0.1), b + 0.1)
        d = np.linspace(-b - 1, b + 1, 2001)
        v = np.array([ft.FollowTarget.lean_needed(x) for x in d])
        self.assertLess(np.max(np.abs(np.diff(v))), 0.01)   # continuous
        self.assertTrue(np.all(v >= d - 1e-12))

    def test_limit_margin_joint_margin(self):
        """limit_margin(): J3 may come JOINT_MARGIN["J3"] close to its
        limit and still count as MIN_MARGIN.

        """
        j3 = ik.LIMITS["J3"][0] + ft.JOINT_MARGIN["J3"]
        q = np.radians([0.0, 0.0, j3, 0.0, 45.0, 0.0])
        self.assertAlmostEqual(ft.limit_margin(q), ft.MIN_MARGIN, places=9)


if __name__ == "__main__":
    unittest.main()
