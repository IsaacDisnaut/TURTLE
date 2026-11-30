"""Pure-numpy Extended Kalman Filter for a differential-drive robot.

State vector  s = [x, y, theta, v, w]
    x, y   : position in the odom frame            [m]
    theta  : heading in the odom frame             [rad]
    v      : forward (body x) linear velocity      [m/s]
    w      : yaw rate                              [rad/s]

Process model (unicycle, constant velocity, midpoint integration):
    theta_m = theta + 0.5 * w * dt
    x'      = x + v * cos(theta_m) * dt
    y'      = y + v * sin(theta_m) * dt
    theta'  = theta + w * dt
    v'      = v            (random walk, driven by process noise)
    w'      = w            (random walk, driven by process noise)

Measurements (linear in the state, so H is a selector matrix):
    wheel odometry twist : z = [v, w]
    IMU gyro             : z = [w]
    IMU yaw (optional)   : z = [theta]  (relative to the first IMU sample)
"""

import math

import numpy as np

X, Y, TH, V, W = range(5)
N = 5


def wrap_angle(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class DiffDriveEKF:

    def __init__(self, process_noise, initial_covariance, mahalanobis_threshold=0.0):
        """Create the filter.

        process_noise: continuous-time noise density per state (length 5); Q = diag(q) * dt.
        initial_covariance: diagonal of P0 (length 5).
        mahalanobis_threshold: reject measurements whose squared Mahalanobis distance
            exceeds this value (0 disables gating).
        """
        self.q = np.asarray(process_noise, dtype=float)
        self.p0 = np.asarray(initial_covariance, dtype=float)
        self.gate = float(mahalanobis_threshold)
        self.reset()

    def reset(self, x=0.0, y=0.0, theta=0.0):
        self.s = np.array([x, y, wrap_angle(theta), 0.0, 0.0])
        self.P = np.diag(self.p0)

    # ------------------------------------------------------------------ predict
    def predict(self, dt):
        if dt <= 0.0:
            return
        x, y, th, v, w = self.s
        thm = th + 0.5 * w * dt
        c, s = math.cos(thm), math.sin(thm)

        self.s[X] = x + v * c * dt
        self.s[Y] = y + v * s * dt
        self.s[TH] = wrap_angle(th + w * dt)

        F = np.eye(N)
        F[X, TH] = -v * s * dt
        F[X, V] = c * dt
        F[X, W] = -v * s * 0.5 * dt * dt
        F[Y, TH] = v * c * dt
        F[Y, V] = s * dt
        F[Y, W] = v * c * 0.5 * dt * dt
        F[TH, W] = dt

        Q = np.diag(self.q * dt)
        self.P = F @ self.P @ F.T + Q

    # ------------------------------------------------------------------- update
    def update(self, z, idx, R):
        """Measurement update for directly-observed state components.

        z   : measurement vector
        idx : list of state indices observed (e.g. [V, W])
        R   : measurement covariance (vector of variances or full matrix)
        Returns True if the measurement was fused, False if it was gated out.
        """
        z = np.atleast_1d(np.asarray(z, dtype=float))
        R = np.asarray(R, dtype=float)
        if R.ndim == 1:
            R = np.diag(R)

        H = np.zeros((len(idx), N))
        for row, col in enumerate(idx):
            H[row, col] = 1.0

        innov = z - H @ self.s
        for row, col in enumerate(idx):
            if col == TH:
                innov[row] = wrap_angle(innov[row])

        S = H @ self.P @ H.T + R
        S_inv = np.linalg.inv(S)

        if self.gate > 0.0:
            d2 = float(innov @ S_inv @ innov)
            if d2 > self.gate:
                return False

        K = self.P @ H.T @ S_inv
        self.s = self.s + K @ innov
        self.s[TH] = wrap_angle(self.s[TH])

        # Joseph form keeps P symmetric positive definite.
        I_KH = np.eye(N) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T
        return True
