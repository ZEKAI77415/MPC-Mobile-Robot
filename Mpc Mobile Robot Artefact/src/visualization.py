"""
visualization.py

This file contains plotting and animation utilities. The generated figures are
designed to support the project report, poster and artefact screencast.
"""

from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter


def save_standard_plots(scenario, controller_name, trajectory, states, controls, errors, output_dir):
    """Save trajectory, tracking error and control input plots."""
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    plt.figure(figsize=(7, 6))
    plt.plot(trajectory[:, 0], trajectory[:, 1], label="Reference trajectory", linewidth=2)
    plt.plot(states[:, 0], states[:, 1], label="Robot trajectory", linewidth=2)
    plt.scatter(states[0, 0], states[0, 1], marker="o", label="Start")
    plt.scatter(states[-1, 0], states[-1, 1], marker="x", label="End")
    plt.xlabel("x position (m)")
    plt.ylabel("y position (m)")
    plt.title(f"Trajectory Tracking: {controller_name} on {scenario}")
    plt.legend()
    plt.axis("equal")
    plt.grid(True)
    plt.tight_layout()
    plt.savefig(output_dir / f"{scenario}_{controller_name}_trajectory.png", dpi=220)
    plt.close()

    plt.figure(figsize=(7, 4))
    plt.plot(errors, linewidth=2)
    plt.xlabel("Time step")
    plt.ylabel("Tracking error (m)")
    plt.title(f"Tracking Error: {controller_name} on {scenario}")
    plt.grid(True)
    plt.tight_layout()
    plt.savefig(output_dir / f"{scenario}_{controller_name}_error.png", dpi=220)
    plt.close()

    plt.figure(figsize=(7, 4))
    plt.plot(controls[:, 0], label="Linear velocity v", linewidth=2)
    plt.plot(controls[:, 1], label="Angular velocity omega", linewidth=2)
    plt.xlabel("Time step")
    plt.ylabel("Control input")
    plt.title(f"Control Inputs: {controller_name} on {scenario}")
    plt.legend()
    plt.grid(True)
    plt.tight_layout()
    plt.savefig(output_dir / f"{scenario}_{controller_name}_controls.png", dpi=220)
    plt.close()


def save_animation(scenario, controller_name, trajectory, states, output_dir):
    """Create an animated GIF showing the robot following the reference path."""
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    fig, ax = plt.subplots(figsize=(7, 6))
    ax.plot(trajectory[:, 0], trajectory[:, 1], label="Reference trajectory", linewidth=2)
    robot_path, = ax.plot([], [], label="Robot path", linewidth=2)
    robot_marker, = ax.plot([], [], marker="o", markersize=8)
    heading_line, = ax.plot([], [], linewidth=2)

    ax.set_xlabel("x position (m)")
    ax.set_ylabel("y position (m)")
    ax.set_title(f"Animated Tracking: {controller_name} on {scenario}")
    ax.axis("equal")
    ax.grid(True)
    ax.legend()

    x_min = min(trajectory[:, 0].min(), states[:, 0].min()) - 0.8
    x_max = max(trajectory[:, 0].max(), states[:, 0].max()) + 0.8
    y_min = min(trajectory[:, 1].min(), states[:, 1].min()) - 0.8
    y_max = max(trajectory[:, 1].max(), states[:, 1].max()) + 0.8
    ax.set_xlim(x_min, x_max)
    ax.set_ylim(y_min, y_max)

    # Use fewer frames to keep the GIF file size manageable.
    frame_indices = np.linspace(0, len(states) - 1, min(120, len(states))).astype(int)

    def update(frame_number):
        idx = frame_indices[frame_number]
        x, y, theta = states[idx]

        robot_path.set_data(states[:idx + 1, 0], states[:idx + 1, 1])
        robot_marker.set_data([x], [y])

        # Heading line shows the current robot orientation.
        length = 0.35
        heading_line.set_data(
            [x, x + length * np.cos(theta)],
            [y, y + length * np.sin(theta)]
        )

        return robot_path, robot_marker, heading_line

    animation = FuncAnimation(
        fig,
        update,
        frames=len(frame_indices),
        interval=80,
        blit=True
    )

    animation.save(
        output_dir / f"{scenario}_{controller_name}_animation.gif",
        writer=PillowWriter(fps=12)
    )
    plt.close(fig)


def save_comparison_charts(summary_csv, output_dir):
    """Create professional comparison bar charts from the summary CSV file."""
    output_dir = Path(output_dir)
    df = pd.read_csv(summary_csv)

    metrics = [
        ("rms_error", "RMS Tracking Error (m)", "comparison_rms_error.png"),
        ("max_error", "Maximum Tracking Error (m)", "comparison_max_error.png"),
        ("mean_compute_time", "Mean Computation Time (s)", "comparison_compute_time.png"),
        ("control_smoothness", "Control Smoothness", "comparison_smoothness.png"),
    ]

    for metric, ylabel, filename in metrics:
        pivot = df.pivot(index="scenario", columns="controller", values=metric)

        ax = pivot.plot(kind="bar", figsize=(8, 5), rot=0)
        ax.set_title(ylabel + " by Scenario")
        ax.set_xlabel("Scenario")
        ax.set_ylabel(ylabel)
        ax.grid(axis="y", linestyle="--", alpha=0.6)
        ax.legend(title="Controller")
        plt.tight_layout()
        plt.savefig(output_dir / filename, dpi=220)
        plt.close()


def save_markdown_summary(summary_csv, output_dir):
    """Save a Markdown table that can be copied into the report or README."""
    output_dir = Path(output_dir)
    df = pd.read_csv(summary_csv)
    rounded = df.copy()

    for column in rounded.columns:
        if rounded[column].dtype.kind in "fc":
            rounded[column] = rounded[column].round(4)

    markdown_table = rounded.to_markdown(index=False)
    (output_dir / "summary_metrics_table.md").write_text(markdown_table, encoding="utf-8")
