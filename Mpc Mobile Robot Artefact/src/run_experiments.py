"""
run_experiments.py

Runs the full artefact evaluation. This script is the recommended script for
the marker or supervisor because it automatically produces all required outputs.
"""

import pathlib
import json
import pandas as pd

from trajectories import generate_trajectory
from simulator import simulate
from visualization import (
    save_standard_plots,
    save_animation,
    save_comparison_charts,
    save_markdown_summary,
)


def main():
    output_dir = pathlib.Path("results")
    output_dir.mkdir(exist_ok=True)

    scenarios = ["straight", "circle", "figure8"]
    controllers = ["mpc", "pure_pursuit"]

    all_metrics = []

    for scenario in scenarios:
        trajectory = generate_trajectory(scenario)

        for controller in controllers:
            print(f"Running {controller} on {scenario}...")

            states, controls, errors, metrics, data = simulate(controller, trajectory)
            metrics["scenario"] = scenario
            all_metrics.append(metrics)

            save_standard_plots(scenario, controller, trajectory, states, controls, errors, output_dir)
            save_animation(scenario, controller, trajectory, states, output_dir)

            data.to_csv(output_dir / f"{scenario}_{controller}_data.csv", index=False)

            with open(output_dir / f"{scenario}_{controller}_metrics.json", "w") as f:
                json.dump(metrics, f, indent=2)

    summary = pd.DataFrame(all_metrics)
    summary = summary[[
        "scenario",
        "controller",
        "rms_error",
        "max_error",
        "mean_compute_time",
        "p95_compute_time",
        "control_smoothness",
        "success_rate",
    ]]

    summary_csv = output_dir / "summary_metrics.csv"
    summary.to_csv(summary_csv, index=False)

    save_comparison_charts(summary_csv, output_dir)
    save_markdown_summary(summary_csv, output_dir)

    print("\nSummary:")
    print(summary.to_string(index=False))
    print("\nResults saved to:", output_dir.resolve())


if __name__ == "__main__":
    main()
