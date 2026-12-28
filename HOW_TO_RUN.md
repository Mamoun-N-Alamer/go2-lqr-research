# How to run the standing model

From the repository directory (adapt the path if you cloned it elsewhere):

```bash
cd ~/go2-lqr-research
source .venv/bin/activate
git fetch origin
git switch --detach origin/feature/standing-model
```

For a fresh clone and environment installation, see [setup](docs/setup.md).

## Open the passive Go2 scene (simulation only)

```bash
python3 -m mujoco.viewer --mjcf=unitree_mujoco/unitree_robots/go2/scene.xml
```

Without a motor controller the robot can collapse. This is the passive scene, not the PD or LQR controller.

## Run tests and reproduce the model

```bash
python3 -m unittest discover -s tests -v
python3 -m models.go2_params
python3 -m models.standing_model
python3 -m models.standing_analysis
```

The standing-model branch has 20 unit and integration tests reported passing. The model analysis prints equilibrium, inertia, eigenvalues, controllability, observability and a trial LQR result.

## MATLAB

In MATLAB, set the project root as the current folder:

```matlab
addpath('matlab');
sys = standing_model('wrench','planted');
```

The MATLAB implementation has not yet been run in MATLAB. See [model report](models/standing_model_report.md), [initial progress notes](docs/progress.md) and [repository README](README.md). To run the nonlinear closed-loop LQR, switch to the LQR integration branch as described in the README.
