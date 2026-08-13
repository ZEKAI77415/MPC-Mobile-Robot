"""
main.py

Command-line entry point for running one controller on one trajectory scenario.
"""

import argparse
import pathlib
import json

from trajectories import generate_trajectory
from simulator import simulate
from visualization import save_standard_plots, save_animation


def main():
    parser = argparse.ArgumentParser(description="Run one mobile robot trajectory tracking experiment.")
    parser.add_argument("--controller", choices=["mpc", "pure_pursuit"], default="mpc")
    parser.add_argument("--scenario", choices=["straight", "circle", "figure8"], default="figure8")
    parser.add_argument("--dt", type=float, default=0.1)
    parser.add_argument("--no-animation", action="store_true", help="Disable GIF animation generation.")
    args = parser.parse_args()

    output_dir = pathlib.Path("results")
    output_dir.mkdir(exist_ok=True)

    trajectory = generate_trajectory(args.scenario, dt=args.dt)
    states, controls, errors, metrics, data = simulate(args.controller, trajectory, dt=args.dt)

    save_standard_plots(args.scenario, args.controller, trajectory, states, controls, errors, output_dir)

    if not args.no_animation:
        save_animation(args.scenario, args.controller, trajectory, states, output_dir)

    data.to_csv(output_dir / f"{args.scenario}_{args.controller}_data.csv", index=False)

    with open(output_dir / f"{args.scenario}_{args.controller}_metrics.json", "w") as f:
        json.dump(metrics, f, indent=2)

    print(json.dumps(metrics, indent=2))


if __name__ == "__main__":
    main()
