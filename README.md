# Go2 research — Kalman estimated-body DLQI feedback

**Branch:** `test/kalman-feedback` · Current development checkpoint

[Project home](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main) · [All branches](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/main/docs/branch_guide.md) · [Demo commands](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/main/docs/demo_guide.md) · [Theory](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/main/CONTROLLERS.md)

## What this branch implements

The first nonlinear closed-loop DLQI study with **estimated body state**, rather than ideal simulated body-state feedback.

- Keep the original DLQI gains, nominal gravity support, and conditional integration.
- Predict and correct a 12-state estimate using simulated IMU quaternion/gyro and 12 joint positions and velocities.
- Feed the same estimate into both the wrench law and height/roll/pitch integral update. Stop on an invalid estimate; no exact-state fallback.
- Compare exact-state DLQI (with unused shadow estimation) against estimated-body DLQI under identical zero-delay cases and seeded synthetic measurement noise.

**Scope:** the allocator still uses simulated contact detection, geometry, joint bias and stance/swing control. The linear measurement model assumes fixed feet and nominal heading. This is not fully sensor-only feedback, calibrated hardware estimation, a delay-compensated design or a hardware-approved controller.

## 1. Open the simulation

For a fresh installation, use the [Ubuntu setup](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#1-clone-and-set-up-ubuntu). Save or stash local changes before switching.

```bash
cd ~/go2-lqr-research
git status
git fetch origin
git switch test/kalman-feedback
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
```

Open the estimated-body viewer for the 30 N unloaded lateral push:

```bash
python3 -m experiments.kalman_feedback_study \
    --show dlqi_estimated --case unloaded_left_30N --slow 3
```

For the presentation, run a matched pair with a centered unknown 5 kg payload:

```bash
python3 -m experiments.kalman_feedback_study \
    --show dlqi_exact --case center_5kg_left_30N --slow 3

python3 -m experiments.kalman_feedback_study \
    --show dlqi_estimated --case center_5kg_left_30N --slow 3
```

Close each viewer after its run finishes. The physical response alone cannot reveal estimation error; use the recorded true, raw and estimated state plots.

## 2. Run the nominal screen

```bash
RUN="results/kalman_feedback_nominal_$(date +%Y%m%d_%H%M%S)"
python3 -m experiments.kalman_feedback_study --stage nominal --output "$RUN"
cat "$RUN/nominal_gate.json"
```

Four unloaded conditions × two modes = eight runs. Review the gate and all failures before proceeding. A passing gate is a development screen, not a stability guarantee.

## 3. Run the payload screen separately

```bash
RUN="results/kalman_feedback_payload_$(date +%Y%m%d_%H%M%S)"
python3 -m experiments.kalman_feedback_study --stage payload --output "$RUN"
```

Four payload cases × two modes = eight runs. The nominal gate is intentionally **not evaluated** for a payload-only matrix. Keep the same gains and noise settings.

Each run writes a summary CSV, provenance, gate information and per-case response/observer traces. See the [protocol](docs/kalman_feedback.md) for units, metrics, conditions, and the interpretation of standing versus tilt recovery.

## 4. Generate research figures

After completing both stages, activate the project environment at the repository root:

```bash
python3 -m pip install matplotlib
FIGDIR="results/final_controller_figures_$(date +%Y%m%d_%H%M%S)"
python3 -m experiments.plot_kalman_feedback --output "$FIGDIR"
```

The plotting script validates paired data and writes PDF/PNG figures via the headless Python backend, together with prepared CSVs and a source manifest. Select historical folders explicitly with `--nominal <folder> --payload <folder>`; no missing traces are invented. The progression panels use separate protocols and should not be read as a common controller ranking.

In MATLAB R2024b's Command Window:

```matlab
cd('~/go2-lqr-research');
addpath('matlab');
plot_kalman_feedback_results;
```

The MATLAB function reads the newest prepared folder and places PDF, PNG and editable FIG files under its `matlab/` subfolder. The corresponding Python figures are under `python/` if MATLAB graphics fail. Pass an explicit prepared folder to override the default.

## 5. Source map and current evidence

| What | File |
| --- | --- |
| DLQI gain design | [controllers/dlqi.py](controllers/dlqi.py) |
| Kalman model and update | [controllers/standing_kalman.py](controllers/standing_kalman.py) |
| Estimated feedback law | [controllers/estimated_feedback.py](controllers/estimated_feedback.py) |
| MuJoCo feedback integration | [simulation/kalman_feedback.py](simulation/kalman_feedback.py) |
| Nominal and payload protocol | [experiments/kalman_feedback_study.py](experiments/kalman_feedback_study.py) |
| Figure generation | [experiments/plot_kalman_feedback.py](experiments/plot_kalman_feedback.py) · [MATLAB](matlab/plot_kalman_feedback_results.m) |
| Detailed equations, assumptions and limitations | [docs/kalman_feedback.md](docs/kalman_feedback.md) |
| All committed research evidence | [results index](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/main/docs/results_guide.md) |

Code and plotting tools are committed. The newest nonlinear runs and figures remain local pending approved archival; they are not committed evidence. Local generated `results/` is ignored to prevent accidentally uploading large or unreviewed archives. The [previous linear DLQI checkpoint](docs/dlqi_kalman_checkpoint.md) and prior recorded summaries are preserved.

**Next:** stress-test estimator bias, contact/slip, heading, sensor noise and latency; compare frozen candidates under matched and held-out conditions before supervised hardware consideration.
