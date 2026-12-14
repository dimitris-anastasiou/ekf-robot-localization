"""Regression and numerical checks independent of ROS."""

import math

import numpy as np
import pytest

from ekf_localization import ExtendedKalmanFilter
from ekf_localization.models import motion, observation, wrap


def test_sequential_correction() -> None:
    """
    Recover the analytical posterior for two collinear range measurements.
    """
    ekf = ExtendedKalmanFilter(initial_variance=(0.1, 0.1, 0.1))
    for x in (5.0, 10.0):
        assert ekf.update((x, 0.0), x - 1.0, 0.0)
    assert ekf.state[0] == pytest.approx(2 / 3)
    assert ekf.covariance[0, 0] == pytest.approx(1 / 30)


def test_invalid_observations() -> None:
    """
    Check singular, nonfinite, nonpositive and gated samples leave the prior intact.
    """
    ekf = ExtendedKalmanFilter(gate=5.991)
    for point, r, b in [((0.0, 0.0), 1, 0), ((1.0, 0.0), 0, 0), ((1.0, 0.0), 1, np.nan), ((1.0, 0.0), 100, 0)]:
        assert not ekf.update(point, r, b)
    np.testing.assert_array_equal(ekf.state, np.zeros(3))
    np.testing.assert_array_equal(ekf.covariance, np.diag([1.0, 1.0, 0.25]))
    assert ekf.update((-1.0, 0.0), 1, math.pi - 0.01)
    assert abs(ekf.state[2]) < 0.01


@pytest.mark.parametrize(
    'settings',
    [
        {'gate': -1},
        {'initial_pose': [1, 2]},
        {'measurement_variance': [0, 1]},
        {'initial_variance': [-1, 1, 1]},
        {'process_variance_rate': [1, np.nan, 1]},
    ],
)
def test_invalid_parameters(settings: dict) -> None:
    """
    Reject invalid covariance and state parameters.
    """
    with pytest.raises(ValueError):
        ExtendedKalmanFilter(**settings)


def test_prediction() -> None:
    """
    Compare straight motion, a quarter turn and rotation to closed forms.
    """
    ekf = ExtendedKalmanFilter()
    with pytest.raises(ValueError):
        ekf.predict(1, 1, 0)
    ekf.predict(1, 0, 2)
    np.testing.assert_allclose(ekf.state, [2, 0, 0])
    ekf.predict(1, 1, math.pi / 2)
    np.testing.assert_allclose(ekf.state, [3, 1, math.pi / 2])
    ekf.predict(0, 1, math.pi)
    np.testing.assert_allclose(ekf.state, [3, 1, -math.pi / 2])
    assert wrap(5 * math.pi) == pytest.approx(-math.pi)


def test_jacobians() -> None:
    """
    Compare analytical derivatives with central finite differences.
    """
    state = np.array([1.0, -2.0, 0.7])
    for model in (lambda x: motion(x, 1.4, -0.2, 0.8), lambda x: observation(x, (-2.0, 1.0))):
        _, analytic = model(state)
        numeric = np.column_stack([(model(state + d)[0] - model(state - d)[0]) / 2e-6 for d in np.eye(3) * 1e-6])
        np.testing.assert_allclose(analytic, numeric, atol=1e-8)


def test_covariance() -> None:
    """
    Check repeated corrections preserve symmetry and positive semidefiniteness.
    """
    ekf = ExtendedKalmanFilter()
    for _ in range(200):
        ekf.predict(0.1, 0.1, 0.05)
        ekf.update((2.0, 1.0), math.sqrt(5), math.atan2(1, 2))
        np.testing.assert_allclose(ekf.covariance, ekf.covariance.T)
        assert np.linalg.eigvalsh(ekf.covariance).min() >= -1e-12
