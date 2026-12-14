"""Check motion, derivatives and covariance propagation."""

import math

import numpy as np
import pytest

from ekf_localization import ExtendedKalmanFilter
from ekf_localization.models import motion, observation, wrap


pytestmark = pytest.mark.unit


def test_prediction() -> None:
    """
    Compare straight motion, a quarter turn and rotation to closed forms.
    """
    # Initialize the filter for this case.
    ekf = ExtendedKalmanFilter()

    # Check that invalid inputs raise before propagation.
    with pytest.raises(ValueError):
        ekf.predict(1, 1, 0)

    # Move two metres along the initial heading.
    ekf.predict(1, 0, 2)
    np.testing.assert_allclose(ekf.state, [2, 0, 0])

    # Follow a unit-radius arc through a quarter turn.
    ekf.predict(1, 1, math.pi / 2)
    np.testing.assert_allclose(ekf.state, [3, 1, math.pi / 2])

    # Rotate in place across the yaw discontinuity.
    ekf.predict(0, 1, math.pi)
    np.testing.assert_allclose(ekf.state, [3, 1, -math.pi / 2])
    assert wrap(5 * math.pi) == pytest.approx(-math.pi)


def test_jacobians() -> None:
    """
    Compare analytical derivatives with central finite differences.
    """
    # Choose a pose away from singularities and angle boundaries.
    state = np.array([1.0, -2.0, 0.7])

    # Perturb each state coordinate on both sides of the nominal pose.
    for model in (lambda x: motion(x, 1.4, -0.2, 0.8), lambda x: observation(x, (-2.0, 1.0))):
        _, analytic = model(state)
        numeric = np.column_stack([(model(state + d)[0] - model(state - d)[0]) / 2e-6 for d in np.eye(3) * 1e-6])
        np.testing.assert_allclose(analytic, numeric, atol=1e-8)


def test_covariance() -> None:
    """
    Check repeated corrections preserve symmetry and positive semidefiniteness.
    """
    # Initialize the filter for this case.
    ekf = ExtendedKalmanFilter()

    # Alternate prediction and correction to expose covariance drift.
    for _ in range(200):
        ekf.predict(0.1, 0.1, 0.05)
        ekf.update((2.0, 1.0), math.sqrt(5), math.atan2(1, 2))
        np.testing.assert_allclose(ekf.covariance, ekf.covariance.T)
        assert np.linalg.eigvalsh(ekf.covariance).min() >= -1e-12


def test_euler() -> None:
    """
    Translate along the previous heading and propagate its derivative.
    """
    # Contrast a forward Euler interval with the exact curved path.
    estimator = ExtendedKalmanFilter(integration='euler')
    estimator.predict(2.0, 1.0, 0.5)
    np.testing.assert_allclose(estimator.state, [1.0, 0.0, 0.5])
    assert estimator.covariance[1, 2] == pytest.approx(0.25)

    # Reject misspelled methods in direct model calls.
    with pytest.raises(ValueError):
        motion(estimator.state, 1.0, 1.0, 1.0, 'invalid')
