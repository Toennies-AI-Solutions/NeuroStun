"""Kalman filter (constant velocity) for the 3D target points.

State: position and velocity of the marten in the table frame,
[x, y, z, vx, vy, vz] (mm, mm/s), with its covariance P. Only the
position is measured (the 3D points); the velocity follows from how the
positions change over time.

Per 3D point (update()):
  1. predict to the capture time of the point:
         position += velocity * dt,  P += growth Q(dt)
     Q: white-noise acceleration, sigma_acc (how suddenly the marten
     can change its speed)
  2. correct with the measured position:
         error = measured - predicted,  K = gain from P and R
         state += K * error  (corrects the velocity too),  P shrinks
     R: measurement noise, sigma_meas (x-y, z)
  The point is rejected if the error is far beyond what P and R expect
  (Mahalanobis distance in x-y > gate, a false detection); after MAX_REJECT
  rejected points in a row, or a gap > max_gap, the filter starts fresh
  at the new point.

predict_at(t): where the marten is at time t (position + velocity *
(t - time of the last update)); does not change the state.

numpy only, no ROS:

    from kalman import KalmanCV
    kf = KalmanCV()
    kf.update(p_mm, stamp_s)          # each 3D point, capture time
    target = kf.predict_at(t_s)       # e.g. trajectory start + horizon
"""

import numpy as np

SIGMA_MEAS = (3.0, 5.0)   # mm, measurement noise (x-y, z) of the 3D points
SIGMA_ACC = 2000.0        # mm/s^2, process noise: acceleration of the marten
SIGMA_V0 = 500.0          # mm/s, velocity uncertainty at a (re)start
GATE = 13.8               # Mahalanobis distance^2, x-y (2 dof: ~0.1 % out)
MAX_REJECT = 3            # rejected points in a row -> start fresh at the next
MAX_GAP = 0.3             # s without a point -> start fresh (as RUN_GAP_3D)


class KalmanCV:
    """Constant-velocity Kalman filter for one 3D point (mm, s)."""

    def __init__(self, sigma_meas=SIGMA_MEAS, sigma_acc=SIGMA_ACC,
                 gate=GATE, max_gap=MAX_GAP):
        """Store the parameters; the state is set by the first update().

        sigma_meas
            measurement noise (x-y, z) in mm
        sigma_acc
            process noise, acceleration in mm/s^2
        gate
            Mahalanobis distance^2 above which a point is rejected
            (0 = no gate)
        max_gap
            s without a point after which the filter starts fresh

        """
        sxy, sz = sigma_meas
        self.R = np.diag([sxy ** 2, sxy ** 2, sz ** 2])
        self.q = sigma_acc ** 2
        self.gate = gate
        self.max_gap = max_gap
        self.H = np.hstack([np.eye(3), np.zeros((3, 3))])
        self.x = None          # state [x, y, z, vx, vy, vz]
        self.P = None
        self.t = None          # time of the last update (s)
        self.rejected = 0      # rejected points in a row
        self.n_reject = 0      # counters for the statistics
        self.n_reset = 0

    def reset(self, p, t):
        """Start fresh at position p (mm) at time t (s), velocity 0.

        p
            measured position (3,) in mm
        t
            capture time in s

        """
        self.x = np.concatenate([np.asarray(p, dtype=float), np.zeros(3)])
        self.P = np.zeros((6, 6))
        self.P[:3, :3] = self.R
        self.P[3:, 3:] = np.eye(3) * SIGMA_V0 ** 2
        self.t = t
        self.rejected = 0
        self.n_reset += 1

    def predicted(self, dt):
        """State and covariance predicted dt s ahead (not stored).

        dt
            time step in s

        return
            (x, P) after the step

        """
        F = np.eye(6)
        F[:3, 3:] = np.eye(3) * dt
        Q = np.zeros((6, 6))
        Q[:3, :3] = np.eye(3) * dt ** 4 / 4.0
        Q[:3, 3:] = Q[3:, :3] = np.eye(3) * dt ** 3 / 2.0
        Q[3:, 3:] = np.eye(3) * dt ** 2
        return F @ self.x, F @ self.P @ F.T + Q * self.q

    def update(self, p, t):
        """Predict to time t and correct with the measured position p.

        p
            measured position (3,) in mm
        t
            capture time in s (header.stamp)

        return
            "reset", "update", "reject" or "old" (older than the last
            update, ignored)

        """
        p = np.asarray(p, dtype=float)
        if self.x is None or t - self.t > self.max_gap:
            self.reset(p, t)
            return "reset"
        if t < self.t:
            return "old"
        x, P = self.predicted(t - self.t)
        err = p - self.H @ x
        S = self.H @ P @ self.H.T + self.R
        # gate on x-y only: a fast real height change (marten lowered
        # ~200 -> 45 mm) is no false detection; with x, y and z
        # together it would be rejected and the filter restarted
        e2 = err[:2] @ np.linalg.solve(S[:2, :2], err[:2])
        if self.gate > 0 and e2 > self.gate:
            self.rejected += 1
            self.n_reject += 1
            if self.rejected >= MAX_REJECT:
                self.reset(p, t)           # the marten really is there
                return "reset"
            return "reject"
        K = P @ self.H.T @ np.linalg.inv(S)
        self.x = x + K @ err
        self.P = (np.eye(6) - K @ self.H) @ P
        self.t = t
        self.rejected = 0
        return "update"

    def predict_at(self, t):
        """Position (3,) in mm at time t (s); the state is not changed.

        t
            time in s, normally later than the last update

        return
            predicted position, or None before the first update

        """
        if self.x is None:
            return None
        return self.x[:3] + self.x[3:] * (t - self.t)

    @property
    def velocity(self):
        """Estimated velocity (3,) in mm/s, or None before the start."""
        return None if self.x is None else self.x[3:].copy()
