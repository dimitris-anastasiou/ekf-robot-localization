"""Check invalid noise and filter settings."""


import numpy as np
import pytest

from ekf_localization import ExtendedKalmanFilter


pytestmark = pytest.mark.unit


@pytest.mark.parametrize(
    'settings',
    [
        {'gate': -1},
        {'integration': 'unknown'},
        {'initial_pose': [1, 2]},
        {'measurement_variance': [0, 1]},
        {'initial_variance': [-1, 1, 1]},
        {'process_variance_rate': [1, np.nan, 1]},
    ],
)
def test_invalid_parameters(settings: dict) -> None:
    """
    Reject invalid covariance and state parameters.

    Args:
        settings: Invalid constructor overrides supplied by pytest.
    """
    # Check that invalid inputs raise before propagation.
    with pytest.raises(ValueError):
        ExtendedKalmanFilter(**settings)
