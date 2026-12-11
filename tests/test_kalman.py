"""Tests of the Kalman filter (ruckig_kalman/kalman.py): convergence,
outlier gate (x-y only), restarts. numpy only, no ROS.

Run (from ~/NeuroStun):
    uv run --project ~/NeuroStun python -m unittest discover -s tests -v
"""

import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "ruckig_kalman"))
from kalman import MAX_GAP, MAX_REJECT, KalmanCV  # noqa: E402

DT = 1.0 / 30.0          # s, 3D camera rate


def moving(kf, v, n, t0=0.0, p0=(0.0, 0.0, 180.0), noise=3.0, seed=0):
    """Feed `n` points of a marten moving at `v` (mm/s) with `noise` mm
    measurement noise; returns the last time and true position.

    """
    rng = np.random.default_rng(seed)
    p0, v = np.array(p0, dtype=float), np.array(v, dtype=float)
    for i in range(n):
        t = t0 + i * DT
        true = p0 + v * (t - t0)
        kf.update(true + rng.normal(0.0, noise, 3), t)
    return t, true


class TestKalman(unittest.TestCase):
    """Constant-velocity filter of the 3D points."""

    def test_converges(self):
        """A marten at a constant 200 / -100 mm/s with 3 mm noise: after
        1 s the velocity is right on average over the next second (no
        bias; a single value scatters ~45 mm/s at 30 fps with SIGMA_ACC
        2000) and the filtered position within 5 mm on average.

        """
        kf = KalmanCV()
        rng = np.random.default_rng(0)
        v_true = np.array([200.0, -100.0, 0.0])
        vs, errs = [], []
        for i in range(60):
            t = i * DT
            true = np.array([0.0, 0.0, 180.0]) + v_true * t
            kf.update(true + rng.normal(0.0, 3.0, 3), t)
            if t >= 1.0:
                vs.append(kf.velocity[:2])
                errs.append(np.linalg.norm(kf.predict_at(t)[:2] - true[:2]))
        self.assertLess(np.linalg.norm(np.mean(vs, axis=0) - v_true[:2]), 20.0)
        self.assertLess(np.mean(errs), 5.0)

    def test_outlier_rejected(self):
        """A single point 200 mm off in x-y is rejected; the state
        stays.

        """
        kf = KalmanCV()
        t, true = moving(kf, (0.0, 0.0, 0.0), 30)
        x = kf.x.copy()
        self.assertEqual(kf.update(true + [200.0, 0.0, 0.0], t + DT), "reject")
        self.assertTrue(np.allclose(kf.x, x))

    def test_restart_after_rejects(self):
        """MAX_REJECT points in a row far off: the marten really is
        there, the filter starts again at the new point.

        """
        kf = KalmanCV()
        t, true = moving(kf, (0.0, 0.0, 0.0), 30)
        far = true + [300.0, 0.0, 0.0]
        res = [kf.update(far, t + (i + 1) * DT) for i in range(MAX_REJECT)]
        self.assertEqual(res[:-1], ["reject"] * (MAX_REJECT - 1))
        self.assertEqual(res[-1], "reset")
        self.assertTrue(np.allclose(kf.x[:3], far))

    def test_gap_restarts(self):
        """No point for longer than MAX_GAP: the next one starts the
        filter again (velocity 0).

        """
        kf = KalmanCV()
        t, true = moving(kf, (200.0, 0.0, 0.0), 30)
        self.assertEqual(kf.update(true, t + MAX_GAP + 0.05), "reset")
        self.assertTrue(np.allclose(kf.velocity, 0.0))

    def test_height_jump_accepted(self):
        """A fast real height change (marten lowered) is no false
        detection: the gate looks at x-y only.

        """
        kf = KalmanCV()
        t, true = moving(kf, (0.0, 0.0, 0.0), 30)
        lowered = true + [0.0, 0.0, -150.0]
        self.assertEqual(kf.update(lowered, t + DT), "update")

    def test_old_point_ignored(self):
        """A point older than the last update is ignored."""
        kf = KalmanCV()
        t, true = moving(kf, (0.0, 0.0, 0.0), 10)
        self.assertEqual(kf.update(true, t - DT), "old")


if __name__ == "__main__":
    unittest.main()
