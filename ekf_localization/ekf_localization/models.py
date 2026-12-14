"""Unicycle motion and landmark geometry in metres and radians."""

import math

import numpy as np
from numpy.typing import NDArray

Vector = NDArray[np.float64]


# ----------------------------------------------------------------------------------------------
# Angle conventions
# ----------------------------------------------------------------------------------------------

def wrap(angle: float) -> float:
    """
    Return the signed principal angle in [-pi, pi).

    Args:
        angle: Angle in radians.

    Returns:
        Equivalent angle in radians.
    """
    # Shift the branch cut to the negative x-axis.
    return (angle + math.pi) % math.tau - math.pi


# ----------------------------------------------------------------------------------------------
# Motion model
# ----------------------------------------------------------------------------------------------

def motion(
    state: Vector, speed: float, yaw_rate: float, dt: float, integration: str = 'exact',
) -> tuple[Vector, Vector]:
    """
    Return the predicted pose and its state Jacobian.

    Args:
        state: Previous map x, y and yaw.
        speed: Forward speed in metres per second.
        yaw_rate: Angular speed in radians per second.
        dt: Elapsed seconds.
        integration: Use exact arc integration or forward euler translation.

    Returns:
        Predicted pose and its 3 by 3 derivative with respect to the prior pose.
    """
    # Euler uses the initial heading while the exact arc follows its chord.
    turn = yaw_rate * dt
    if integration == 'exact':
        heading = state[2] + turn / 2
        distance = speed * dt * np.sinc(turn / (2 * math.pi))
    elif integration == 'euler':
        heading = state[2]
        distance = speed * dt
    else:
        raise ValueError('Unknown integration method')

    # Apply the selected translation and the full yaw increment.
    dx = distance * math.cos(heading)
    dy = distance * math.sin(heading)
    pose = np.array([state[0] + dx, state[1] + dy, wrap(state[2] + turn)])

    # Differentiate the displacement with respect to the previous heading.
    jacobian = np.eye(3)
    jacobian[:2, 2] = -dy, dx
    return pose, jacobian


# ----------------------------------------------------------------------------------------------
# Measurement model
# ----------------------------------------------------------------------------------------------

def observation(state: Vector, landmark: tuple[float, float]) -> tuple[Vector, Vector] | None:
    """
    Return predicted range, bearing and their Jacobian, or None at singular geometry.

    Args:
        state: Map pose in metres and radians.
        landmark: Known x and y coordinates in map metres.

    Returns:
        Range-bearing vector and 2 by 3 derivative, or None below one micrometre.
    """
    # Test predicted distance independently of the noisy measurement.
    dx, dy = landmark - state[:2]
    radius = math.hypot(dx, dy)
    if radius < 1e-6:
        return None

    # Differentiate the base-relative range and bearing with respect to the map pose.
    bearing = wrap(math.atan2(dy, dx) - state[2])
    jacobian = np.array([[-dx / radius, -dy / radius, 0], [dy / radius**2, -dx / radius**2, -1]])
    return np.array([radius, bearing]), jacobian
