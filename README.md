# Go2 LQR Research

**Mamoun Al Amer** ([GitHub](https://github.com/Mamoun-N-Alamer)) and **Noor Habash** ([GitHub](https://github.com/nhabash4)) · German Jordanian University

We study how the Unitree Go2 quadruped can recover its standing posture after pushes and unknown loads, using model-based control in MuJoCo. The goal is standing stability, not returning to an arbitrary floor position.

**Current research:** discrete LQR (DLQR), contact-aware control, integral action, DLQI and initial Kalman state estimation. These are simulation experiments, not hardware-approved controllers.

## Research branches

Each branch has its own README, experiments, run commands and limitations. The index is ordered by research topic and progression; it is not a Git merge history.

| Branch | What we studied |
| --- | --- |
| [`main`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main) | Shared setup, read-only telemetry and project index. |
| [`feature/pd-standing-baseline`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/feature/pd-standing-baseline) | Joint PD, gravity feedforward and repeatable standing tests. |
| [`feature/standing-model`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/feature/standing-model) | 12-state model, equilibrium, stability and MATLAB export. |
| [`feature/lqr-standing-prototype`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/feature/lqr-standing-prototype) | First constrained body-wrench DLQR in MuJoCo. |
| [`feature/research-experiments`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/feature/research-experiments) | Delay, recovery time, time response and payload plots. |
| [`feature/noor-experiments`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/feature/noor-experiments) | Control effort, push limits, gain tuning and heatmaps. |
| [`test/lqr-v2`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/lqr-v2) | Active contacts and foot-relative horizontal position. |
| [`test/lqr-v2-tuned`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/lqr-v2-tuned) | Height stiffness tuning and held-out robustness screen. |
| [`test/research-corrections`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/research-corrections) | Contact, solver, torque-limit and delay diagnostics. |
| [`test/foot-relative-velocity`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/foot-relative-velocity) | Compare world-frame and foot-relative velocity feedback. |
| [`test/body-pd-ablation`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/body-pd-ablation) | Compare matched body PD and V3 using the same allocator. |
| [`test/independent-body-pd`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/independent-body-pd) | Design and validate pole-placement body PD. |
| [`test/matched-dlqr-tuning`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/matched-dlqr-tuning) | Equal candidate-count tuning and fresh validation. |
| [`test/noor-matched-dlqr-diagnostics`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/noor-matched-dlqr-diagnostics) | Trace and analyze selected failures without retuning. |
| [`test/integral-action`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/integral-action) | Add height/attitude integrators and test unknown loads. |
| [`test/dlqi-kalman`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/dlqi-kalman) | Augmented Riccati design and initial state estimation. |
| [`test/kalman-feedback`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/kalman-feedback) | First zero-delay estimated-body DLQI feedback screen. |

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

Save or stash any uncommitted changes before switching. For example:

```bash
cd ~/go2-lqr-research
git status
git fetch origin
git switch test/kalman-feedback
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
```

Follow that branch's README for its specific experiments. Standalone simulation does not require the hardware SDK.

## Research direction

- Establish reproducible comparisons between joint PD, body PD and optimal control.
- Quantify the effect of contact, delay, payload, friction and measurement uncertainty.
- Evaluate integral action and state estimation; then validate on a supervised physical Go2 only after safety review.
- Prepare a research report, paper and presentation with traceable results and limitations.

## Project documents

- [Controller reference: equations, gain design and experimental findings](CONTROLLERS.md)
- [Setup guide](docs/setup.md)
- [Original research roadmap](docs/roadmap.md)
- [Contributing](CONTRIBUTING.md)
- [Previous detailed README (historical reference)](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/a75868e1019e42f0d2213f88a1e6a407eb70bd0d/README.md)

Keep baseline and experimental branches separate. Preserve failed trials and provenance, and do not interpret deterministic simulation pass counts as reliability probabilities.
