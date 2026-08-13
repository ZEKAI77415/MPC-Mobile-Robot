"""
simulator.py

This file contains the simulation loop and metric calculations. It connects the
controller, robot model and reference trajectory.
"""

import time
import numpy as np
import pandas as pd

from robot_model import MobileRobot
from mpc_controller import MPCController
from pure_pursuit_controller import PurePursuitController


def nearest_reference_index(state, trajectory, start_index=0):
    """Find the closest reference trajectory index to the current robot state."""
    points = trajectory[start_index:, :2]
    dists = np.linalg.norm(points - state[:2], axis=1)
    return start_index + int(np.argmin(dists))


def simulate(controller_name, trajectory, dt=0.1):
    """Run a complete trajectory tracking simulation.

    Args:
        controller_name: Either 'mpc' or 'pure_pursuit'.
        trajectory: Reference trajectory array [x, y, theta].
        dt: Sampling time.

    Returns:
        states: Robot states over time.
        controls: Control inputs over time.
        errors: Tracking error over time.
        metrics: Dictionary of evaluation metrics.
        data: DataFrame containing raw simulation data.
    """
    robot = MobileRobot(dt)

    # Start slightly away from the first reference point so that tracking
    # performance can be observed.
    state = np.array(
        [trajectory[0, 0] - 0.5, trajectory[0, 1] - 0.5, trajectory[0, 2]],
        dtype=float
    )

    if controller_name == "mpc":
        controller = MPCController(dt=dt)
    elif controller_name == "pure_pursuit":
        controller = PurePursuitController()
    else:
        raise ValueError("Unknown controller")

    states = []
    controls = []
    errors = []
    computation_times = []
    success_flags = []

    ref_index = 0

    for _ in range(len(trajectory) - 1):
        ref_index = nearest_reference_index(state, trajectory, max(0, ref_index - 2))

        start_time = time.perf_counter()

        if controller_name == "mpc":
            # Select a future reference sequence for the MPC prediction horizon.
            horizon = getattr(controller, "N", 8)
            end = min(ref_index + horizon, len(trajectory))
            ref_horizon = trajectory[ref_index:end]

            # Pad the horizon near the end of the path.
            if len(ref_horizon) < horizon:
                padding = np.repeat(
                    ref_horizon[-1][None, :],
                    horizon - len(ref_horizon),
                    axis=0
                )
                ref_horizon = np.vstack([ref_horizon, padding])

            control, _, success = controller.control(state, ref_horizon)
            success_flags.append(success)
        else:
            control, ref_index = controller.control(state, trajectory, ref_index)
            success_flags.append(True)

        elapsed = time.perf_counter() - start_time

        # Apply the selected control input to the robot model.
        state = robot.step(state, control)

        ref = trajectory[ref_index]
        error = np.linalg.norm(state[:2] - ref[:2])

        states.append(state.copy())
        controls.append(control.copy())
        errors.append(error)
        computation_times.append(elapsed)

    states = np.array(states)
    controls = np.array(controls)
    errors = np.array(errors)
    computation_times = np.array(computation_times)

    # Smoothness is measured as the sum of squared control changes.
    smoothness = float(np.sum(np.diff(controls, axis=0) ** 2)) if len(controls) > 1 else 0.0

    metrics = {
        "controller": controller_name,
        "rms_error": float(np.sqrt(np.mean(errors ** 2))),
        "max_error": float(np.max(errors)),
        "mean_compute_time": float(np.mean(computation_times)),
        "p95_compute_time": float(np.percentile(computation_times, 95)),
        "control_smoothness": smoothness,
        "success_rate": float(np.mean(success_flags)),
    }

    data = pd.DataFrame({
        "x": states[:, 0],
        "y": states[:, 1],
        "theta": states[:, 2],
        "v": controls[:, 0],
        "omega": controls[:, 1],
        "tracking_error": errors,
        "compute_time": computation_times,
    })

    return states, controls, errors, metrics, data
