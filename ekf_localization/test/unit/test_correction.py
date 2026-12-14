"""Check sequential updates, rejected observations and gating."""

import math

import numpy as np
import pytest

from ekf_localization import ExtendedKalmanFilter


pytestmark = pytest.mark.unit


def test_sequential_correction() -> None:
    """
    Recover the analytical posterior for two collinear range measurements.
    """
    # Initialize the filter for this case.
    ekf = ExtendedKalmanFilter(initial_variance=(0.1, 0.1, 0.1))

    # Apply two independent readings with the same initial residual.
    for x in (5.0, 10.0):
        assert ekf.update((x, 0.0), x - 1.0, 0.0)

    # Compare the posterior with the scalar precision-weighted solution.
    assert ekf.state[0] == pytest.approx(2 / 3)
    assert ekf.covariance[0, 0] == pytest.approx(1 / 30)


def test_invalid_observations() -> None:
    """
    Check singular, nonfinite, nonpositive and gated samples leave the prior intact.
    """
    # Initialize the filter for this case.
    ekf = ExtendedKalmanFilter(gate=5.991)

    # Exercise each measurement rejection path.
    for point, distance, bearing in [
        ((0.0, 0.0), 1, 0),
        ((1.0, 0.0), 0, 0),
        ((1.0, 0.0), 1, np.nan),
        ((1.0, 0.0), 100, 0),
    ]:
        assert not ekf.update(point, distance, bearing)

    # Verify the rejected measurements left the prior unchanged.
    np.testing.assert_array_equal(ekf.state, np.zeros(3))
    np.testing.assert_array_equal(ekf.covariance, np.diag([1.0, 1.0, 0.25]))

    # Cross the bearing branch cut with a small angular residual.
    assert ekf.update((-1.0, 0.0), 1, math.pi - 0.01)
    assert abs(ekf.state[2]) < 0.01
