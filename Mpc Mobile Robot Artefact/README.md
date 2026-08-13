# MPC Mobile Robot Artefact

**Project title:** Control of a Mobile Robot Using Model Predictive Control  
**Module:** CET3011 Computing Project  
**Artefact type:** Python-based mobile robot control simulation

## 1. Project Overview

This artefact implements a Model Predictive Control (MPC) system for trajectory tracking of a mobile robot. The robot is modelled using a unicycle/differential-drive kinematic model. The MPC controller predicts future robot motion over a finite horizon and selects velocity commands that minimise tracking error while respecting velocity and angular velocity limits.

A Pure Pursuit controller is also included as a baseline method so that MPC performance can be evaluated against a traditional path-tracking approach.

## 2. Research Aim

The aim of this artefact is to investigate whether Model Predictive Control can improve mobile robot trajectory tracking performance compared with a traditional baseline controller.

The artefact supports this aim by measuring:

- RMS tracking error
- Maximum tracking error
- Mean and 95th percentile computation time
- Control smoothness
- Controller success rate

## 3. Main Features

- Mobile robot kinematic simulation
- MPC controller with finite-horizon optimisation
- Pure Pursuit baseline controller
- Three trajectory scenarios:
  - straight path
  - circular path
  - figure-eight path
- Automatic generation of:
  - trajectory tracking plots
  - tracking error plots
  - control input plots
  - controller comparison bar charts
  - animated GIF demonstrations
  - CSV result data
  - JSON metrics
  - summary comparison table

## 4. System Architecture

The artefact follows this control loop:

```text
Reference Trajectory
        ↓
Controller: MPC or Pure Pursuit
        ↓
Control Command: v, omega
        ↓
Mobile Robot Kinematic Model
        ↓
Updated Robot State
        ↓
Tracking Error and Evaluation Metrics
```

## 5. Software Requirements

Install Python 3.9 or later.

Required Python packages:

```text
numpy
scipy
matplotlib
pandas
```

Install them using:

```bash
pip install -r requirements.txt
```

## 6. How to Run All Experiments

From the project root folder, run:

```bash
python src/run_experiments.py
```

This runs both controllers on all three scenarios and saves results into the `results/` folder.

## 7. How to Run One Experiment

Run MPC on the figure-eight scenario:

```bash
python src/main.py --controller mpc --scenario figure8
```

Run Pure Pursuit on the circle scenario:

```bash
python src/main.py --controller pure_pursuit --scenario circle
```

Available controllers:

```text
mpc
pure_pursuit
```

Available scenarios:

```text
straight
circle
figure8
```

## 8. Output Files

After running the artefact, the `results/` folder will contain:

| File type | Description |
|---|---|
| `*_trajectory.png` | Reference path and robot path |
| `*_error.png` | Tracking error over time |
| `*_controls.png` | Linear and angular velocity commands |
| `*_animation.gif` | Animated robot trajectory demonstration |
| `*_data.csv` | Raw simulation data |
| `*_metrics.json` | Metrics for one run |
| `summary_metrics.csv` | Summary comparison of all runs |
| `comparison_*.png` | Bar charts comparing controllers |

## 9. Evaluation Metrics

| Metric | Meaning |
|---|---|
| RMS tracking error | Average tracking accuracy over the whole run |
| Maximum tracking error | Worst-case deviation from the reference path |
| Mean computation time | Average time required to calculate each control command |
| 95th percentile computation time | High-end computation time estimate |
| Control smoothness | Sum of squared changes in control signals |
| Success rate | Percentage of successful controller updates |

Lower RMS error, maximum error, computation time and smoothness values generally indicate better performance.

## 10. Current Limitations

- The robot model is kinematic and does not include wheel slip, motor dynamics or sensor noise.
- Obstacle avoidance is not implemented in this version.
- The MPC implementation uses SciPy SLSQP, which is suitable for demonstration but may not be as fast as dedicated MPC solvers such as CasADi, OSQP, acados or IPOPT.
- The artefact runs in simulation rather than on a physical robot.

## 11. Future Improvements

Future work could include:

- adding static and dynamic obstacle avoidance constraints
- deploying the controller in ROS2/Gazebo
- testing the controller on a real differential-drive robot
- replacing SciPy optimisation with a dedicated real-time MPC solver
- adding sensor noise and robustness testing
- using a nonlinear dynamic robot model

## 12. Suggested Screencast Demonstration

A 5–10 minute screencast can follow this order:

1. Introduce the project aim.
2. Show the folder structure and README.
3. Run `python src/run_experiments.py`.
4. Open the generated trajectory plots.
5. Open the animated GIFs.
6. Show `summary_metrics.csv`.
7. Explain how MPC compares with Pure Pursuit.
8. Discuss limitations and future improvements.
