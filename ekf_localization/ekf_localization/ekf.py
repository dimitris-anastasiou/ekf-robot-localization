"""Sequential extended Kalman filter for known, independent landmarks."""

import math
from collections.abc import Sequence

import numpy as np

from .models import Vector, motion, observation, wrap


def _vector(values: Sequence[float], size: int) -> Vector:
    """
    Copy a finite, fixed-length parameter vector.
    """
    result = np.array(values, dtype=float)
    if result.shape != (size,) or not np.isfinite(result).all():
        raise ValueError(f'Expected {size} finite numbers')
    return result


class ExtendedKalmanFilter:
    """Estimate map x, y and yaw from body twist and range-bearing pairs."""

    def __init__(
        self,
        initial_pose: Sequence[float] = (0.0, 0.0, 0.0),
        initial_variance: Sequence[float] = (1.0, 1.0, 0.25),
        process_variance_rate: Sequence[float] = (0.05, 0.05, 0.1),
        measurement_variance: Sequence[float] = (0.1, 0.05),
        gate: float = 0.0,
    ) -> None:
        """
        Initialize diagonal covariances and an optional squared Mahalanobis gate.
        """
        self.state = _vector(initial_pose, 3)
        self.state[2] = wrap(self.state[2])
        prior = _vector(initial_variance, 3)
        process = _vector(process_variance_rate, 3)
        sensor = _vector(measurement_variance, 2)
        if np.any(prior < 0) or np.any(process < 0) or np.any(sensor <= 0):
            raise ValueError('Require nonnegative prior/process and positive measurement variances')
        if not math.isfinite(gate) or gate < 0:
            raise ValueError('Gate must be finite and nonnegative')

        self.covariance = np.diag(prior)
        self._process = np.diag(process)
        self._sensor = np.diag(sensor)
        self._gate = gate

    def predict(self, linear_velocity: float, angular_velocity: float, dt: float) -> None:
        """
        Advance the pose using forward m/s, yaw rad/s and elapsed seconds.
        """
        if not all(map(math.isfinite, (linear_velocity, angular_velocity, dt))) or dt <= 0:
            raise ValueError('Expected finite velocities and positive finite dt')

        self.state, transition = motion(self.state, linear_velocity, angular_velocity, dt)
        self.covariance = transition @ self.covariance @ transition.T + dt * self._process

    def update(self, landmark: tuple[float, float], measured_range: float, measured_bearing: float) -> bool:
        """
        Correct against one map point. Return False without mutation for unusable or gated readings.
        """
        if measured_range <= 0 or not all(map(math.isfinite, (*landmark, measured_range, measured_bearing))):
            return False

        # Relinearize after each accepted landmark.
        model = observation(self.state, landmark)
        if model is None:
            return False
        expected, h = model
        residual = np.array([measured_range, measured_bearing]) - expected
        residual[1] = wrap(residual[1])

        cross = self.covariance @ h.T
        innovation = h @ cross + self._sensor
        if self._gate and residual @ np.linalg.solve(innovation, residual) > self._gate:
            return False

        gain = np.linalg.solve(innovation, cross.T).T
        self.state += gain @ residual
        self.state[2] = wrap(self.state[2])

        # Joseph form keeps both sources of uncertainty explicit.
        factor = np.eye(3) - gain @ h
        posterior = factor @ self.covariance @ factor.T + gain @ self._sensor @ gain.T
        self.covariance = (posterior + posterior.T) / 2
        return True
