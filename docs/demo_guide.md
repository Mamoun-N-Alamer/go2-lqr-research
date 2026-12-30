# MuJoCo demonstrations and presentation recording

[Project home](../README.md) · [Branch guide](branch_guide.md) · [Results guide](results_guide.md)

**Simulation only.** These commands correspond to the research presentation, not instructions for a physical Go2. Stop other viewers and upstream DDS simulation processes first. Install the [shared environment](setup.md) once; the pinned model is `1eb6642`.

Each block starts at the repository root and selects the correct remote branch. Save or stash local work first. Detached checkout is intentional for reproduction; it does not change the local development branch history. Don't close a viewer before its trial completes: many runs keep the final pose visible until you close the window, then print the outcome. Leave the camera angle and zoom unchanged for matched comparisons.

## 1. PD versus LQR V1 — 20 ms delay

Unloaded robot, 60 N left push for 0.1 s, 2 ms step, original joint PD gains (Kp=80, Kd=2). Earlier runs showed PD falling and V1 surviving. This comparison is not evidence that LQR always beats retuned PD.

```bash
cd ~/go2-lqr-research &&
git fetch origin &&
git switch --detach origin/feature/lqr-standing-prototype &&
source .venv/bin/activate && {

python3 -m simulation.push_test --viewer --controller pd+gravity \
    --kp 80 --kd 2 --direction left --force 60 --delay-ms 20 --slow 3

python3 -m simulation.lqr_standing --viewer \
    --direction left --force 60 --delay-ms 20 --slow 3

}
```

The first viewer runs the original PD. Close it after the completed or stopped trial; the second runs LQR. The first command can report nonzero status after a fall, so the commands are not chained with `&&` inside the group.

## 2. V1 versus V2 — foot-relative standing

220 N backward push, 10 ms delay. Keep the starting foot positions in frame. V1 tries to regulate a fixed floor reference while V2 regulates relative to the feet; this is an illustration of the design difference, not a flat-floor maximum-push claim.

```bash
cd ~/go2-lqr-research &&
git fetch origin &&
git switch --detach origin/test/lqr-v2 &&
source .venv/bin/activate &&
python3 -m experiments.lqr_v2 --show backward \
    --force 220 --delay-ms 10 --slow 4
```

The script opens V1 and then V2 in that order. Close each viewer after the run. This historical branch uses the original scene; large displacements may encounter obstacles.

## 3. V3 versus V3 + I versus DLQI — unknown load

5 kg rear payload, offset -0.10 m, no push, zero command delay. Exact body-state feedback in all three arms. The visible difference between V3 + I and DLQI may be small; show the measured height/pitch time series alongside the video.

```bash
cd ~/go2-lqr-research &&
git fetch origin &&
git switch --detach origin/test/dlqi-kalman &&
source .venv/bin/activate && {

python3 -m experiments.lqi_kalman_study --show v3 --case rear_static
python3 -m experiments.lqi_kalman_study --show v3_integral --case rear_static
python3 -m experiments.lqi_kalman_study --show dlqi --case rear_static

}
```

Each case has 2 s settling and 12 s observation. The older branch's observer is shadow-only in MuJoCo. It is **not** the estimated-body feedback experiment.

## 4. Exact versus estimated-body DLQI — latest Kalman work

Centered 5 kg payload, 30 N lateral pulse, zero delay, identical protocol and seeded synthetic measurements. The estimated mode feeds the Kalman body state into both the wrench law and integrator; the existing allocator still uses simulator contact and geometry.

```bash
cd ~/go2-lqr-research &&
git fetch origin &&
git switch --detach origin/test/kalman-feedback &&
source .venv/bin/activate && {

python3 -m experiments.kalman_feedback_study \
    --show dlqi_exact --case center_5kg_left_30N --slow 3

python3 -m experiments.kalman_feedback_study \
    --show dlqi_estimated --case center_5kg_left_30N --slow 3

}
```

A second useful demonstration is the unloaded estimated mode:

```bash
cd ~/go2-lqr-research &&
git fetch origin &&
git switch --detach origin/test/kalman-feedback &&
source .venv/bin/activate &&
python3 -m experiments.kalman_feedback_study \
    --show dlqi_estimated --case unloaded_left_30N --slow 3
```

## Optional: PD gravity compensation

Record the stationary robot to illustrate the difference between plain joint PD and PD with nominal feedforward.

```bash
cd ~/go2-lqr-research &&
git fetch origin &&
git switch --detach origin/feature/lqr-standing-prototype &&
source .venv/bin/activate &&
mkdir -p results && {

python3 -m simulation.pd_standing --viewer --kp 80 --kd 2 \
    --duration 8 --csv "results/demo_pd_$(date +%Y%m%d_%H%M%S).csv"

python3 -m simulation.pd_standing --viewer --kp 80 --kd 2 \
    --gravity-compensation --duration 8 \
    --csv "results/demo_pd_gravity_$(date +%Y%m%d_%H%M%S).csv"

}
```

## Generate the latest figures

The latest branch contains the experiment and plotting tools. Start with the nominal stage; inspect its gate before running payload.

```bash
cd ~/go2-lqr-research &&
git fetch origin &&
git switch --detach origin/test/kalman-feedback &&
source .venv/bin/activate &&
RUN="results/kalman_feedback_nominal_$(date +%Y%m%d_%H%M%S)" &&
python3 -m experiments.kalman_feedback_study --stage nominal --output "$RUN" &&
cat "$RUN/nominal_gate.json"
```

Continue only after reviewing the nominal results:

```bash
cd ~/go2-lqr-research &&
source .venv/bin/activate &&
RUN="results/kalman_feedback_payload_$(date +%Y%m%d_%H%M%S)" &&
python3 -m experiments.kalman_feedback_study --stage payload --output "$RUN"
```

Generate headless Python graphics from the saved paired run folders:

```bash
cd ~/go2-lqr-research &&
source .venv/bin/activate &&
FIGDIR="results/final_controller_figures_$(date +%Y%m%d_%H%M%S)" &&
python3 -m experiments.plot_kalman_feedback --output "$FIGDIR"
```

From MATLAB R2024b (Command Window):

```matlab
cd('~/go2-lqr-research');
addpath('matlab');
plot_kalman_feedback_results;
```

PDF, PNG and FIG outputs are saved to the prepared figure folder. If MATLAB's renderer fails, use the Python PNG/PDF output. Pin the nominal and payload directories explicitly via `--nominal` and `--payload` when comparing historical runs; see the [Kalman protocol and figure methodology](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/test/kalman-feedback/docs/kalman_feedback.md).

## Recording checklist

- Keep viewpoint, initial pose, applied force, duration, delay, payload and playback rate matched.
- Record both successful runs and failures, label controllers, and align clips at the push onset.
- Record the repository commit, vendor commit and settings for every clip. Viewer slow motion does not change the simulated time step.
- Present the measured plots, not guessed curves. Do not infer instantaneous settling from zero recovery time.
- Use supervisor-approved materials only. Return to your tracking branch when finished (for current work: `git switch test/kalman-feedback`).
