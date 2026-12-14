"""Sequential extended Kalman filter for known, independent landmarks."""

import math
from collections.abc import Sequence

import numpy as np

from .models import Vector, motion, observation, wrap


# ----------------------------------------------------------------------------------------------
# Parameter validation
# ----------------------------------------------------------------------------------------------

def _vector(values: Sequence[float], size: int) -> Vector:
    """
    Copy a finite, fixed-length parameter vector.

    Args:
        values: Parameter values in filter order.
        size: Required number of entries.

    Returns:
        An independent one-dimensional floating-point array.
    """
    # Reject nested arrays and nonfinite parameter values.
    result = np.array(values, dtype=float)
    if result.shape != (size,) or not np.isfinite(result).all():
        raise ValueError(f'Expected {size} finite numbers')
    return result


# ----------------------------------------------------------------------------------------------
# Planar state estimation
# ----------------------------------------------------------------------------------------------

class ExtendedKalmanFilter:
    """Estimate map x, y and yaw from body twist and range-bearing pairs."""


    def __init__(
        self,
        initial_pose: Sequence[float] = (0.0, 0.0, 0.0),
        initial_variance: Sequence[float] = (1.0, 1.0, 0.25),
        process_variance_rate: Sequence[float] = (0.05, 0.05, 0.1),
        measurement_variance: Sequence[float] = (0.1, 0.05),
        gate: float = 0.0,
        integration: str = 'exact',
    ) -> None:
        """
        Initialize diagonal covariances and an optional squared Mahalanobis gate.

        Args:
            initial_pose: Map x and y in metres and yaw in radians.
            initial_variance: Prior diagonal in square metres, square metres and square radians.
            process_variance_rate: Variance added per second in the same order.
            measurement_variance: Positive range and bearing variances in square metres and square radians.
            gate: Maximum squared Mahalanobis distance. Zero disables rejection by distance.
            integration: Translation scheme, exact or euler.
        """
        # Copy the initial pose and normalize its heading.
        self.state = _vector(initial_pose, 3)
        self.state[2] = wrap(self.state[2])

        # Validate all variances before constructing the covariance matrices.
        prior = _vector(initial_variance, 3)
        process = _vector(process_variance_rate, 3)
        sensor = _vector(measurement_variance, 2)
        if np.any(prior < 0) or np.any(process < 0) or np.any(sensor <= 0):
            raise ValueError('Require nonnegative prior/process and positive measurement variances')
        if not math.isfinite(gate) or gate < 0:
            raise ValueError('Gate must be finite and nonnegative')

        # Keep prior, process and sensor uncertainties separate.
        self.covariance = np.diag(prior)
        self._process = np.diag(process)
        self._sensor = np.diag(sensor)
        self._gate = gate

        # Reject invalid motion settings before accepting measurements.
        if integration not in ('exact', 'euler'):
            raise ValueError('Unknown integration method')
        self._integration = integration


    # ----------------------------------------------------------------------------------------------
    # Prediction and measurement correction
    # ----------------------------------------------------------------------------------------------

    def predict(self, linear_velocity: float, angular_velocity: float, dt: float) -> None:
        """
        Advance the pose using forward m/s, yaw rad/s and elapsed seconds.

        Args:
            linear_velocity: Forward body speed in metres per second.
            angular_velocity: Counterclockwise yaw rate in radians per second.
            dt: Positive duration of the constant-twist interval in seconds.
        """
        # Validate the twist and duration before changing the state.
        if not all(map(math.isfinite, (linear_velocity, angular_velocity, dt))) or dt <= 0:
            raise ValueError('Expected finite velocities and positive finite dt')

        # Propagate the mean and scale additive uncertainty by elapsed time.
        self.state, transition = motion(self.state, linear_velocity, angular_velocity, dt, self._integration)
        self.covariance = transition @ self.covariance @ transition.T + dt * self._process


    def update(self, landmark: tuple[float, float], measured_range: float, measured_bearing: float) -> bool:
        """
        Correct against one map point. Return False without mutation for unusable or gated readings.

        Args:
            landmark: Known map coordinates in metres.
            measured_range: Positive distance from the robot base in metres.
            measured_bearing: Counterclockwise bearing from the forward axis in radians.

        Returns:
            True if this observation was accepted, otherwise False.
        """
        # Discard nonphysical observations before evaluating the model.
        if measured_range <= 0 or not all(map(math.isfinite, (*landmark, measured_range, measured_bearing))):
            return False

        # Relinearize after each accepted landmark.
        model = observation(self.state, landmark)
        if model is None:
            return False

        # Wrap the bearing residual across the angle discontinuity.
        expected, measurement_jacobian = model
        residual = np.array([measured_range, measured_bearing]) - expected
        residual[1] = wrap(residual[1])

        # Test the residual against its predicted covariance before correction.
        cross_covariance = self.covariance @ measurement_jacobian.T
        innovation = measurement_jacobian @ cross_covariance + self._sensor
        if self._gate and residual @ np.linalg.solve(innovation, residual) > self._gate:
            return False

        # Solve for the gain and correct the pose without inverting the innovation matrix.
        gain = np.linalg.solve(innovation, cross_covariance.T).T
        self.state += gain @ residual
        self.state[2] = wrap(self.state[2])

        # Joseph form keeps both sources of uncertainty explicit.
        factor = np.eye(3) - gain @ measurement_jacobian
        posterior = factor @ self.covariance @ factor.T + gain @ self._sensor @ gain.T
        self.covariance = (posterior + posterior.T) / 2
        return True
