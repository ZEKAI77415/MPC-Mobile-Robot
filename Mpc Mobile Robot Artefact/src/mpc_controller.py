"""
mpc_controller.py

This file implements the Model Predictive Control controller. MPC works by
predicting future robot states over a finite horizon and solving an optimisation
problem to find the best future control sequence. Only the first control action
is applied before the optimisation is repeated at the next time step.
"""

import numpy as np
from scipy.optimize import minimize
from robot_model import MobileRobot, normalize_angle


class MPCController:
    """Nonlinear MPC controller using scipy.optimize.minimize.

    The controller optimises a sequence of linear and angular velocity commands.
    The objective function penalises position error, heading error, large control
    inputs and sudden changes in control input.
    """

    def __init__(
        self,
        dt=0.1,
        horizon=8,
        v_bounds=(0.0, 1.0),
        omega_bounds=(-1.5, 1.5),
        q_pos=8.0,
        q_theta=1.0,
        r_v=0.1,
        r_omega=0.1,
        r_smooth=0.4,
    ):
        """Initialise the MPC controller and tuning weights."""
        self.dt = dt
        self.N = horizon
        self.robot = MobileRobot(dt)

        # Control limits represent actuator constraints.
        self.v_bounds = v_bounds
        self.omega_bounds = omega_bounds

        # Cost function weights.
        self.q_pos = q_pos
        self.q_theta = q_theta
        self.r_v = r_v
        self.r_omega = r_omega
        self.r_smooth = r_smooth

        # Stored solution is used as a warm start for faster optimisation.
        self.last_solution = np.zeros(2 * self.N)

    def _rollout(self, state, u_flat):
        """Predict future robot states for a proposed control sequence."""
        states = []
        current = np.array(state, dtype=float)

        for i in range(self.N):
            control = np.array([u_flat[2 * i], u_flat[2 * i + 1]])
            current = self.robot.step(current, control)
            states.append(current)

        return np.array(states)

    def _objective(self, u_flat, state, ref_horizon):
        """Calculate the MPC cost for a candidate control sequence."""
        predicted = self._rollout(state, u_flat)
        cost = 0.0

        for i in range(self.N):
            px, py, ptheta = predicted[i]
            rx, ry, rtheta = ref_horizon[min(i, len(ref_horizon) - 1)]

            # Position and heading tracking errors.
            pos_error = (px - rx) ** 2 + (py - ry) ** 2
            theta_error = normalize_angle(ptheta - rtheta) ** 2

            # Control effort.
            v = u_flat[2 * i]
            omega = u_flat[2 * i + 1]

            cost += self.q_pos * pos_error
            cost += self.q_theta * theta_error
            cost += self.r_v * v ** 2
            cost += self.r_omega * omega ** 2

            # Smoothness penalty discourages sudden control changes.
            if i > 0:
                dv = u_flat[2 * i] - u_flat[2 * (i - 1)]
                domega = u_flat[2 * i + 1] - u_flat[2 * (i - 1) + 1]
                cost += self.r_smooth * (dv ** 2 + domega ** 2)

        return cost

    def control(self, state, ref_horizon):
        """Solve the MPC optimisation problem and return the first control.

        Args:
            state: Current robot state.
            ref_horizon: Future reference states over the prediction horizon.

        Returns:
            control: The first optimal control action [v, omega].
            objective_value: Final optimisation objective value.
            success: Whether the optimiser reported success.
        """
        bounds = []
        for _ in range(self.N):
            bounds.append(self.v_bounds)
            bounds.append(self.omega_bounds)

        # Warm start: shift the previous solution forward by one time step.
        x0 = np.roll(self.last_solution, -2)
        x0[-2:] = x0[-4:-2] if self.N > 1 else [0.2, 0.0]

        result = minimize(
            self._objective,
            x0,
            args=(state, ref_horizon),
            method="SLSQP",
            bounds=bounds,
            options={"maxiter": 60, "ftol": 1e-3, "disp": False},
        )

        if result.success:
            self.last_solution = result.x
            return np.array([result.x[0], result.x[1]]), result.fun, True

        # Fallback behaviour prevents the simulator from stopping if one
        # optimisation step fails.
        return np.array([self.last_solution[0], self.last_solution[1]]), np.nan, False
