"""
pure_pursuit_controller.py

This file implements a Pure Pursuit baseline controller. Pure Pursuit is a
traditional path-tracking algorithm that steers towards a lookahead point on
the reference trajectory. It is computationally simple and useful as a baseline
for comparing MPC performance.
"""

import numpy as np
from robot_model import normalize_angle


class PurePursuitController:
    """Simple Pure Pursuit baseline controller."""

    def __init__(self, lookahead=0.6, target_speed=0.45, max_omega=1.5):
        """Initialise the controller parameters."""
        self.lookahead = lookahead
        self.target_speed = target_speed
        self.max_omega = max_omega

    def control(self, state, trajectory, current_index):
        """Compute a velocity command towards a lookahead point."""
        x, y, theta = state
        target_index = current_index

        # Search forward until a point at least lookahead distance away is found.
        while target_index < len(trajectory) - 1:
            dx = trajectory[target_index, 0] - x
            dy = trajectory[target_index, 1] - y
            distance = np.hypot(dx, dy)

            if distance >= self.lookahead:
                break
            target_index += 1

        tx, ty, _ = trajectory[target_index]
        angle_to_target = np.arctan2(ty - y, tx - x)
        alpha = normalize_angle(angle_to_target - theta)

        # Linear velocity is fixed, while angular velocity is based on curvature.
        v = self.target_speed
        omega = np.clip(
            2.0 * v * np.sin(alpha) / self.lookahead,
            -self.max_omega,
            self.max_omega
        )

        return np.array([v, omega]), target_index
