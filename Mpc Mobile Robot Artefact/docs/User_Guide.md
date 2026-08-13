# User Guide: MPC Mobile Robot Artefact

## 1. Purpose

This artefact demonstrates trajectory tracking control of a mobile robot using Model Predictive Control (MPC). It compares MPC with a Pure Pursuit baseline controller using three simulated trajectories.

## 2. Installation

### Step 1: Install Python

Install Python 3.9 or later.

### Step 2: Open the Project Folder

Open the extracted folder in VS Code or another code editor.

### Step 3: Install Dependencies

Run this command in the terminal:

```bash
pip install -r requirements.txt
```

## 3. Running the Artefact

To run all experiments:

```bash
python src/run_experiments.py
```

This will run:

- MPC on straight, circle and figure-eight trajectories
- Pure Pursuit on straight, circle and figure-eight trajectories

## 4. Running a Single Scenario

Examples:

```bash
python src/main.py --controller mpc --scenario figure8
python src/main.py --controller pure_pursuit --scenario circle
```

## 5. Understanding the Results

Generated files are saved in the `results/` folder.

Important files:

- `summary_metrics.csv` gives the main comparison table.
- `comparison_rms_error.png` compares tracking accuracy.
- `comparison_max_error.png` compares worst-case error.
- `comparison_compute_time.png` compares computation time.
- `comparison_smoothness.png` compares control smoothness.
- `*_animation.gif` shows animated robot movement.

## 6. Expected Interpretation

MPC is expected to produce lower tracking error because it optimises future control actions over a prediction horizon. Pure Pursuit is simpler and faster, but it may produce larger tracking errors, especially on curved or complex trajectories.

## 7. Troubleshooting

If Python cannot find a package, run:

```bash
pip install -r requirements.txt
```

If the command cannot find `requirements.txt`, make sure the terminal is opened in the project root folder.

If animations are not generated, check that Matplotlib is installed correctly.
