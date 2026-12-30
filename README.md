# Go2 Research — DLQI and Kalman state estimation

**Branch:** `test/dlqi-kalman`

Design true discrete LQI and begin replacing ideal state measurements with estimates.

## What we did

- Augment the 12-state standing model with three integral errors: height, roll and pitch.
- Solve the discrete Riccati equation for the 15-state system; allocate feasible wrench forces with conditional integration.
- Implement a linear Kalman filter using IMU-like and joint measurements; test ideal linear feedback and record nonlinear shadow estimates.

## What we learned

For the committed ideal linear disturbance test, V3 height error was -8.08 mm and DLQI nearly eliminated it. The local observability rank is 10/12 for IMU alone and 12/12 with joints under model assumptions. Nonlinear results are not included here; the MuJoCo observer runs in shadow mode, not as the feedback source. Hardware validation remains open.

## Run this branch

For a fresh installation, follow the [shared Ubuntu setup](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#1-clone-and-set-up-ubuntu). For an existing clone, save or stash any uncommitted changes before switching branches.

```bash
cd ~/go2-lqr-research
git status
git fetch origin
git switch test/dlqi-kalman
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
RUN="results/lqi_kalman_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$RUN"
python3 -m experiments.lqi_kalman_linear --output "$RUN/linear"
python3 -m experiments.lqi_kalman_study --output "$RUN/mujoco"
# Optional viewer
python3 -m experiments.lqi_kalman_study --show dlqi --case rear_static
```

## Further reading

- [Research checkpoint, equations and protocol](docs/dlqi_kalman_checkpoint.md)
- [Committed linear results](experiments/results/2026-12-30/dlqi_kalman_linear/summary.json)
- [Previous detailed README (historical reference)](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/45bd900d33bcc0a3f7e97125860d0da2cf3ada4c/README.md)
- [All research branches](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#research-branches)

**Scope:** MuJoCo simulation research only. No physical robot deployment or hardware safety approval.
