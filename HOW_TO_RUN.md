# How to run Go2 simulation research

This branch contains the current estimated-body DLQI experiment. Use [the root README](README.md) for the nominal screen, payload screen, viewer comparisons and figure generation.

- [One-time setup](docs/setup.md)
- [Complete video demonstration commands](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/main/docs/demo_guide.md)
- [Every branch and its purpose](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/main/docs/branch_guide.md)
- [Evidence and reproducibility](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/main/docs/results_guide.md)

## Standing model (original reproduction)

To reproduce the mathematical model on its original branch:

```bash
cd ~/go2-lqr-research
git status
git fetch origin
git switch --detach origin/feature/standing-model
source .venv/bin/activate
python3 -m unittest discover -s tests -v
python3 -m models.go2_params
python3 -m models.standing_model
python3 -m models.standing_analysis
```

Optional passive simulator scene:

```bash
python3 -m mujoco.viewer --mjcf=unitree_mujoco/unitree_robots/go2/scene.xml
```

The passive scene may collapse without a controller; it is not the PD/LQR demo.

MATLAB model mirror, from the project root on the standing-model branch:

```matlab
addpath('matlab');
sys = standing_model('wrench','planted');
```

The original MATLAB model is not established as MATLAB-validated by the Python tests. See the [model report](models/standing_model_report.md). For development, return to your tracking branch after inspection.
