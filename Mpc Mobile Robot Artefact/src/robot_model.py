"""
robot_model.py

This file defines the kinematic model used by the simulated mobile robot.
The model is a unicycle/differential-drive approximation, which is common
for mobile robot trajectory tracking research.

State vector:
    x     = robot x-position in metres
    y     = robot y-position in metres
    theta = robot heading angle in radians

Control vector:
    v     = linear velocity in metres per second
    omega = angular velocity in radians per second
"""

import numpy as np


def normalize_angle(angle: float) -> float:
    """Normalize an angle to the range [-pi, pi].

    Normalising the heading is important because the robot orientation should
    remain numerically stable and comparable during tracking error calculation.
    """
    return (angle + np.pi) % (2 * np.pi) - np.pi


class MobileRobot:
    """Unicycle/differential-drive kinematic robot model."""

    def __init__(self, dt: float = 0.1):
        """Create the robot model.

        Args:
            dt: Sampling time in seconds.
        """
        self.dt = dt

    def step(self, state, control):
        """Propagate the robot state by one simulation step.

        Args:
            state: Current robot state [x, y, theta].
            control: Control input [v, omega].

        Returns:
            The next robot state after applying the control input.
        """
        x, y, theta = state
        v, omega = control

        # Discrete-time unicycle model.
        next_state = np.array([
            x + v * np.cos(theta) * self.dt,
            y + v * np.sin(theta) * self.dt,
            normalize_angle(theta + omega * self.dt)
        ], dtype=float)

        return next_state
