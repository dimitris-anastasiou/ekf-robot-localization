"""Unicycle motion and landmark geometry in metres and radians."""

import math

import numpy as np
from numpy.typing import NDArray

Vector = NDArray[np.float64]


def wrap(angle: float) -> float:
    """
    Return the signed principal angle in [-pi, pi).
    """
    return (angle + math.pi) % math.tau - math.pi


def motion(state: Vector, speed: float, yaw_rate: float, dt: float) -> tuple[Vector, Vector]:
    """
    Return the exact constant-twist pose and its state Jacobian.
    """
    # Integrate the arc using its chord, including the straight-line limit.
    half = yaw_rate * dt / 2
    distance = speed * dt * np.sinc(half / math.pi)
    dx = distance * math.cos(state[2] + half)
    dy = distance * math.sin(state[2] + half)
    pose = np.array([state[0] + dx, state[1] + dy, wrap(state[2] + 2 * half)])

    # Differentiate the displacement with respect to the previous heading.
    jacobian = np.eye(3)
    jacobian[:2, 2] = -dy, dx
    return pose, jacobian


def observation(state: Vector, landmark: tuple[float, float]) -> tuple[Vector, Vector] | None:
    """
    Return predicted range, bearing and their Jacobian, or None at singular geometry.
    """
    # Test predicted distance independently of the noisy measurement.
    dx, dy = landmark - state[:2]
    radius = math.hypot(dx, dy)
    if radius < 1e-6:
        return None

    bearing = wrap(math.atan2(dy, dx) - state[2])
    jacobian = np.array([[-dx / radius, -dy / radius, 0], [dy / radius**2, -dx / radius**2, -1]])
    return np.array([radius, bearing]), jacobian
