# Go2 Research — Kalman estimated-body feedback

**Branch:** `test/kalman-feedback`

First nonlinear closed-loop DLQI experiment using a Kalman body-state estimate rather than ideal simulator body state.

## What changed

- Keep the original DLQI gains, nominal gravity support and conditional integral protection.
- Use the IMU quaternion/gyro and all twelve joint positions and velocities to update the 12-state Kalman filter.
- Feed the **same corrected estimate** into the wrench law and height/roll/pitch integrator. No exact-state fallback.
- Compare with unchanged exact-state DLQI running the observer in shadow mode, under the same cases and seeded noise.

The existing allocator still uses simulator geometry, contacts, joint bias and swing-leg control. This is only estimated **body feedback**, not a fully sensor-based robot controller. Nominal heading, flat scene, fixed-foot estimator model, zero command delay.

## Run the nominal screen

Save or stash any local changes before switching. Use the [shared setup](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#1-clone-and-set-up-ubuntu).

```bash
cd ~/go2-lqr-research
git status
git fetch origin
git switch test/kalman-feedback
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
RUN="results/kalman_feedback_nominal_$(date +%Y%m%d_%H%M%S)"
python3 -m experiments.kalman_feedback_study --stage nominal --output "$RUN"
cat "$RUN/nominal_gate.json"
```

Four unloaded conditions × two feedback sources = eight runs. Review the gate and all failures before proceeding to the payload stage. The gate is a development screen, not a stability guarantee.

Optional viewer (one 30 N lateral disturbance):

```bash
python3 -m experiments.kalman_feedback_study --show dlqi_estimated --case unloaded_left_30N
```

## Generate figures for the presentation and paper

After completing both stages, run from the repository root:

```bash
cd ~/go2-lqr-research
git fetch origin
git switch test/kalman-feedback
git pull --ff-only
source .venv/bin/activate
python3 -m pip install matplotlib
FIGDIR="results/final_controller_figures_$(date +%Y%m%d_%H%M%S)"
python3 -m experiments.plot_kalman_feedback --output "$FIGDIR"
```

The preparation script uses the newest saved nominal and payload folders, validates the matched trials and writes five PDF/PNG figures with the headless Matplotlib backend. It never invents missing traces. Select earlier folders explicitly with `--nominal <folder> --payload <folder>` when needed.

For MATLAB R2024b, paste into the Command Window:

```matlab
cd('~/go2-lqr-research')
addpath('matlab')
plot_kalman_feedback_results
```

The MATLAB function reads the newest prepared `results/final_controller_figures_*` folder and creates PDF, PNG and editable FIG files under its `matlab/` subfolder. The identical Python figures are under `python/` if MATLAB graphics fail. Pass an explicit prepared folder to the MATLAB function to override the default. To prepare MATLAB data without installing Matplotlib, add `--prepare-only` to the Python command. See the [figure methodology](docs/kalman_feedback.md#paper-and-presentation-figures).

## Further reading

- [Protocol, equations, limitations and next stage](docs/kalman_feedback.md)
- [All research branches](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#research-branches)
- [Previous DLQI checkpoint](docs/dlqi_kalman_checkpoint.md)

**Status:** simulator experiment only. Local numerical/routing tests passed; live-model results require the pinned simulator and are not yet recorded in this branch. No robot deployment or hardware approval.
