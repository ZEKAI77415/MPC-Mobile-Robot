"""
trajectories.py

This file generates reference trajectories used for evaluating controller
performance. The three scenarios provide increasing levels of path complexity.
"""

import numpy as np


def generate_trajectory(name: str, total_time: float = 20.0, dt: float = 0.1):
    """Generate a reference trajectory.

    Args:
        name: Name of the trajectory scenario: straight, circle or figure8.
        total_time: Total simulation time in seconds.
        dt: Sampling time in seconds.

    Returns:
        A NumPy array with columns [x, y, theta].
    """
    t = np.arange(0, total_time, dt)

    if name == "straight":
        # Simple straight-line path used as the easiest scenario.
        x = 0.25 * t
        y = np.zeros_like(t)
    elif name == "circle":
        # Circular path used to test continuous turning behaviour.
        r = 2.0
        w = 2 * np.pi / total_time
        x = r * np.cos(w * t)
        y = r * np.sin(w * t)
    elif name == "figure8":
        # Figure-eight path used as the most complex scenario.
        a = 2.0
        w = 2 * np.pi / total_time
        x = a * np.sin(w * t)
        y = a * np.sin(w * t) * np.cos(w * t)
    else:
        raise ValueError(f"Unknown trajectory: {name}")

    # Estimate desired heading from the gradient of the reference path.
    dx = np.gradient(x, dt)
    dy = np.gradient(y, dt)
    theta = np.arctan2(dy, dx)

    return np.vstack([x, y, theta]).T
