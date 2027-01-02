# Go2 standing-control research

**Research authors · German Jordanian University**

| Author | GitHub |
| --- | --- |
| Mamoun Al Amer | [@Mamoun-N-Alamer](https://github.com/Mamoun-N-Alamer) |
| Noor Habash | [@nhabash4](https://github.com/nhabash4) |

Both are research co-authors and project collaborators. For citation details, see [CITATION.cff](CITATION.cff).

Model-based standing control of the Unitree Go2 quadruped in MuJoCo. Our goal is to recover upright posture and body height after pushes and unknown loads, not to return to an arbitrary point on the floor.

**Current checkpoint:** estimated-body DLQI using a Kalman filter in the nonlinear simulator. The code and plotting tools are on [`test/kalman-feedback`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/kalman-feedback). The estimator feedback screen assumes zero command delay and nominal heading; the force allocator still uses simulation geometry and contacts. **No physical Go2 controller deployment has been approved.**

## Start here

| If you want to… | Open |
| --- | --- |
| Understand the mathematics | [Controller reference](CONTROLLERS.md) |
| Install and run MuJoCo | [Setup](docs/setup.md) |
| Run or record a demonstration | [Simulation and recording guide](docs/demo_guide.md) |
| Find an experiment or compare controllers | [Branch guide](docs/branch_guide.md) |
| Locate measured results and figures | [Results and reproducibility](docs/results_guide.md) |
| Understand what remains to be done | [Research roadmap](docs/roadmap.md) |
| Contribute with Noor or Mamoun | [Collaboration workflow](CONTRIBUTING.md) |

## Research branches

The main line of research is shown below. All 17 branches, including the independent PD studies, robustness tests and diagnostic branches, are indexed in the [full branch guide](docs/branch_guide.md).

| Stage | Branch |
| --- | --- |
| Shared foundation | [`main`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main) |
| Joint PD and gravity | [`feature/pd-standing-baseline`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/feature/pd-standing-baseline) |
| Mathematical model | [`feature/standing-model`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/feature/standing-model) |
| V1 · Body-wrench DLQR | [`feature/lqr-standing-prototype`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/feature/lqr-standing-prototype) |
| V2 · Contact-aware stance | [`test/lqr-v2`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/lqr-v2) |
| V3 · Vertical tuning | [`test/lqr-v2-tuned`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/lqr-v2-tuned) |
| V3 + I · Integral action | [`test/integral-action`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/integral-action) |
| DLQI · Augmented design | [`test/dlqi-kalman`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/dlqi-kalman) |
| Kalman · Estimated-body feedback | [`test/kalman-feedback`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/kalman-feedback) |

**Benchmarks:** [experiments 1–4](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/feature/research-experiments) and [experiments 5–8](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/feature/noor-experiments). See the branch guide for the research corrections, independent body PD, matched tuning and failure-diagnosis branches.

## 1. Clone and set up (Ubuntu)

For a fresh installation only:

```bash
cd ~
git clone https://github.com/Mamoun-N-Alamer/go2-lqr-research.git
cd go2-lqr-research
git clone https://github.com/unitreerobotics/unitree_mujoco.git
git -C unitree_mujoco switch --detach 1eb6642
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install mujoco==3.17.0 numpy==2.2.6 scipy==1.15.3 matplotlib==3.10.9
python3 -m unittest discover -s tests -v
```

If you already have the repository, reuse your existing simulator and virtual environment. See [setup and optional SDK2/DDS telemetry](docs/setup.md).

## 2. Open the latest research branch

Save or stash uncommitted changes before switching. For an existing cloned repository:

```bash
cd ~/go2-lqr-research
git status
git fetch origin
git switch test/kalman-feedback
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
```

Open a single estimated-body DLQI simulation:

```bash
python3 -m experiments.kalman_feedback_study \
    --show dlqi_estimated --case unloaded_left_30N --slow 3
```

The full [branch README](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/kalman-feedback) explains the nominal and payload screens, figure exports and caveats. Standalone simulation does not need the hardware SDK or a connected robot.

## Research direction

We compare joint PD, independently tuned body PD and model-based optimal controllers with matched conditions and consistent metrics. We keep failures, reference gains and experiment provenance, and distinguish development cases from held-out validation. Next: investigate estimator bias, contact slip, latency, friction and randomized conditions; then study constrained MPC and supervised hardware validation.

The project is working research, not a product or a demonstrated hardware controller. The reports and results do not establish universal superiority of any controller. See [results and reproducibility](docs/results_guide.md) before using figures in a report or paper.

[Earlier detailed README (historical reference)](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/a75868e1019e42f0d2213f88a1e6a407eb70bd0d/README.md).
