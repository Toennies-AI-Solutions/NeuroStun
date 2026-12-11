"""Tests of the wall IK (kinematics/inverse_kinematics_wall.py): FK / IK
round trip, joint limit fitting, camera rotation, camera IK. numpy and
yaml only, no ROS.

Run all tests (from ~/NeuroStun, ROS sourced for test_follower.py):
    uv run --project ~/NeuroStun python -m unittest discover -s tests -v
"""

import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "kinematics"))
import inverse_kinematics_wall as ik  # noqa: E402

LIMITS = np.radians([ik.LIMITS[j] for j in ik.JOINTS])     # (6, 2)


def rot_err_deg(A, B):
    """Angle (deg) between two rotation matrices."""
    c = (np.trace(A.T @ B) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


class TestFkIk(unittest.TestCase):
    """FK and IK of the robot itself (base_link)."""

    def test_round_trip(self):
        """FK of random joint angles -> IK: every IK solution reaches
        the pose, and one of them is the original angles (+-2 pi).

        """
        rng = np.random.default_rng(1)
        n = 0
        while n < 300:
            q = rng.uniform(LIMITS[:, 0], LIMITS[:, 1])
            if abs(q[4]) < math.radians(2.0):
                continue        # wrist singularity: J4 / J6 not unique
            n += 1
            p, R = ik.fk(q)
            sols = ik.ik(p, R)
            self.assertTrue(sols, f"no IK solution for {np.degrees(q)}")
            found = False
            for qs, _, _ in sols:
                ps, Rs = ik.fk(qs)
                self.assertLess(np.linalg.norm(ps - p), 1e-6)
                self.assertLess(rot_err_deg(Rs, R), 1e-4)
                d = (qs - q + math.pi) % (2 * math.pi) - math.pi
                found |= bool(np.all(np.abs(d) < 1e-6))
            self.assertTrue(found, "original angles not among the "
                            f"solutions: {np.degrees(q)}")

    def test_fit_limits(self):
        """fit_limits() keeps every joint in its limits and takes the
        +-2 pi variant nearest to `near`.

        """
        q = np.radians([170.0, 0.0, 0.0, 0.0, 30.0, 300.0])
        near = np.radians([0.0, 0.0, 0.0, 0.0, 0.0, -50.0])
        fitted, bad = ik.fit_limits(q, near)
        self.assertIsNone(bad)
        # J6 300 deg: 300 - 360 = -60 is nearer to -50
        self.assertAlmostEqual(math.degrees(fitted[5]), -60.0, places=6)
        self.assertTrue(np.all(fitted >= LIMITS[:, 0] - 1e-9))
        self.assertTrue(np.all(fitted <= LIMITS[:, 1] + 1e-9))
        q5 = np.radians([0.0, 0.0, 0.0, 0.0, 130.0, 0.0])
        _, bad = ik.fit_limits(q5, near)
        self.assertEqual(bad, "J5")     # 130 > 125, no +-360 variant fits


class TestCamera(unittest.TestCase):
    """Camera rotation and camera IK in the cell (table frame)."""

    def test_camera_rotation(self):
        """camera_rotation(): orthonormal, right-handed, Z = viewing
        direction, image X at the wanted direction about the vertical.

        """
        for rot in (-2.0, 0.0, 0.7, 3.0):
            for z in ([0, 0, -1], [0.2, -0.1, -1.0]):
                R = ik.camera_rotation(np.array(z, dtype=float), rot)
                self.assertTrue(np.allclose(R.T @ R, np.eye(3), atol=1e-12))
                self.assertAlmostEqual(np.linalg.det(R), 1.0, places=12)
                z_unit = np.array(z) / np.linalg.norm(z)
                self.assertTrue(np.allclose(R[:, 2], z_unit))
            R = ik.camera_rotation(np.array([0.0, 0.0, -1.0]), rot)
            self.assertAlmostEqual(math.atan2(R[1, 0], R[0, 0]), rot, places=9)

    def test_solve_camera_straight_down(self):
        """The camera 300 mm straight above a neck 180 mm above the
        table at x 0, y 0.6 m: reachable, camera there, looking down.

        """
        target = np.array([0.0, 0.6, 0.18])
        s, why = ik.solve_camera(target, 0.3, frame="table")
        self.assertIsNotNone(s, why)
        C = ik.camera_world(s["q"])
        cam = ik.to_world(target) + [0.0, 0.0, 0.3]
        self.assertLess(np.linalg.norm(C[:3, 3] - cam), 1e-6)
        self.assertLess(math.degrees(math.acos(-C[2, 2])), 1e-4)
        self.assertGreaterEqual(s["margin"], ik.MIN_MARGIN)

    def test_table_frame(self):
        """The table frame is world shifted up by TABLE_Z."""
        self.assertTrue(np.allclose(ik.to_world([0.1, 0.2, 0.3]),
                                    [0.1, 0.2, 0.3 + ik.TABLE_Z]))


if __name__ == "__main__":
    unittest.main()
