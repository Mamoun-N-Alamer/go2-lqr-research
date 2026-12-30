# Go2 LQR Research

A collaborative mechatronics research project on **standing stabilization and disturbance rejection in the Unitree Go2 quadruped**. We are comparing joint PD control with model-based optimal control (LQR), using MuJoCo before any supervised hardware experiments.

**Current phase:** Simulation-only matched body-PD/DLQR comparison and failure-mode diagnostics. The existing PD, V1/V2 and V3 candidate configurations and historical trial data are preserved. No controller is approved for hardware.

**Latest checkpoint (29 Dec 2026):** [Research handoff and Noor's tasks](docs/noor_handoff_2026-12-29.md) · [Measured experiment data](experiments/results/2026-12-29) · [Matched tuning protocol](docs/matched_dlqr_study.md) · [MuJoCo viewer demos](docs/matched_dlqr_viewer.md).

## DLQI and Kalman filter checkpoint (30 Dec 2026)

On branch [`test/dlqi-kalman`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/dlqi-kalman), true 15-state discrete LQI and a linear Kalman filter extend Noor's integral-action branch. See the [interim report, protocol and 15-minute video plan](docs/dlqi_kalman_checkpoint.md). The ideal linear model has been tested; nonlinear MuJoCo screening and hardware validation are pending.

```bash
cd ~/go2-lqr-research
git fetch origin
git switch test/dlqi-kalman
git pull --ff-only
source .venv/bin/activate
RUN="results/lqi_kalman_$(date +%Y%m%d_%H%M%S)"
python3 -m experiments.lqi_kalman_linear --output "$RUN/linear"
python3 -m experiments.lqi_kalman_study --output "$RUN/mujoco"
```

## Team

- [Mamoun Al Amer](https://github.com/Mamoun-N-Alamer) — simulation integration, telemetry, LQR implementation and experimental validation.
- [Noor Habash](https://github.com/nhabash4) — mathematical standing model, PD baseline, tuning and disturbance test bench.

## Repository branches

All branches have different purposes. Switch to the relevant branch before running a command listed below.

| Branch | Purpose | Current status |
| --- | --- | --- |
| [`main`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main) | Shared foundation: project setup, SDK2 read-only telemetry, roadmap | Stable foundation; controller pull requests remain separate |
| [`feature/pd-standing-baseline`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/feature/pd-standing-baseline) | Joint PD and gravity compensation, 500 Hz simulation, gain tuning, repeatable pushes and payload/delay tests | Baseline implemented; 36 reference cases, 18 tests reported |
| [`feature/standing-model`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/feature/standing-model) | Rigid and planted-feet models, 12-state A/B/C/D matrices, stability and LQR analysis, MATLAB export | Python model validated; 20 tests reported; MATLAB execution pending |
| [`feature/lqr-standing-prototype`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/feature/lqr-standing-prototype) | Integration of the PD bench and mathematical model with discrete LQR, constrained foot-force allocation and MuJoCo motor commands | First prototype tested; 38 combined tests passed in headless validation; comparison reproduced on a second laptop |
| [`feature/research-experiments`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/feature/research-experiments) | Shared PD/LQR research analysis, trace export, MATLAB figures and experiment handoff | Experiments 1–4 analyzed; Noor's later experiments 5–8 are on the V2 branch |
| [`test/lqr-v2`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/lqr-v2) | Contact-aware force allocation and foot-relative horizontal position | Experimental V2, simulation only |
| [`test/lqr-v2-tuned`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/lqr-v2-tuned) | Architecture × gain tuning, axis-selective LQR and frozen V3 candidate validation against PD | Experimental candidate screens; no controller defaults changed |
| [`test/research-corrections`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/research-corrections) | Audit corrections, contact and motor traces, captured QP replay and delay analysis | Diagnostic branch; no controller gains or solver defaults changed |
| [`test/foot-relative-velocity`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/foot-relative-velocity) | Horizontal velocity frame ablation with V3 gains | 24 simulations; world-rate reference retained |
| [`test/body-pd-ablation`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/body-pd-ablation) | Joint PD vs inherited diagonal body PD vs full V3 | 48 trials |
| [`test/independent-body-pd`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/independent-body-pd) | Independent discrete pole-placement body PD | 90 trials; 12/12 standing on its first validation set |
| [`test/matched-dlqr-tuning`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/matched-dlqr-tuning) | Matched six-candidate DLQR/Pole-PD comparison, viewer, dated evidence and handoff | 78 trials; fresh validation: V3 9/12, independent PD 10/12, selected DLQR 8/12 standing |

The LQR integration branch contains both feature branches so we can compare controllers on the same test bench. It has not been merged into `main`.

## 1. Clone and set up (Ubuntu)

For a fresh installation:

```bash
cd ~
git clone https://github.com/Mamoun-N-Alamer/go2-lqr-research.git
cd go2-lqr-research
git fetch origin
git branch -a

# Install the shared simulator and a reproducible Python environment.
git clone https://github.com/unitreerobotics/unitree_mujoco.git
git -C unitree_mujoco switch --detach 1eb6642
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install mujoco==3.17.0 numpy==2.2.6 scipy==1.15.3 matplotlib==3.10.9
```

Use your existing working environment and Unitree checkout if already installed; do not clone over them or replace their versions without checking. See [setup and optional SDK2/DDS instructions](docs/setup.md). The standalone PD, model and LQR experiments do not require DDS or a physical robot.

For an existing clone:

```bash
cd ~/go2-lqr-research
git status
git fetch origin
git branch -a
source .venv/bin/activate
```

Commit or stash local edits before switching branches. Use the detached checkouts below to inspect or reproduce a branch without changing its history. For development use a local feature branch instead (see [contributing](CONTRIBUTING.md)).

## 2. Run each branch

### Main — read-only simulation telemetry

```bash
git switch main
git pull --ff-only
python3 -m unittest discover -s tests -v
```

See [simulation setup](docs/setup.md) and [telemetry instructions](simulation/README.md) for the loopback-only SDK2 demonstration and sensor capture. Seven telemetry unit tests exist on this branch. Complete the optional SDK2/DDS setup before live simulation telemetry.

### PD baseline — joint control and disturbance rejection

```bash
git switch --detach origin/feature/pd-standing-baseline
python3 -m unittest discover -s tests -v

# Standing benchmark with gravity feedforward and a new CSV per run.
python3 -m simulation.pd_standing --viewer --gravity-compensation --duration 15 --csv "experiments/raw/pd_$(date +%Y%m%d_%H%M%S).csv"

# 60 N sideways push for 0.1 s.
python3 -m simulation.push_test --viewer --controller pd+gravity --direction left --force 60 --slow 3

# Repeat with delay and an unknown payload.
python3 -m simulation.push_test --viewer --controller pd+gravity --direction backward --force 60 --delay-ms 10 --payload 5 --payload-x -0.15

# Gain search, without the viewer.
python3 -m simulation.pd_tuning --no-view
```

Read [controller documentation](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/feature/pd-standing-baseline/controllers/README.md) and the [36-case PD reference results](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/feature/pd-standing-baseline/experiments/pd_baseline_results.md). Baseline gains: Kp = 80 N·m/rad and Kd = 2 N·m·s/rad. Close the viewer at the end of each push test to print its results.

### Standing model — mathematics and MATLAB

```bash
git switch --detach origin/feature/standing-model
python3 -m unittest discover -s tests -v
python3 -m models.go2_params
python3 -m models.standing_model
python3 -m models.standing_analysis
```

Read [Noor's standing model report](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/feature/standing-model/models/standing_model_report.md) and [initial progress notes](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/feature/standing-model/docs/progress.md). The four model combinations use rigid or planted legs and body-wrench or foot-force inputs. The planted body-wrench model has 12 states, 6 inputs, and 30 sensor outputs.

MATLAB, from the repository root on this branch:

```matlab
addpath('matlab');
sys = standing_model('wrench', 'planted');
size(sys.A)
size(sys.B)
eig(sys.A)
```

The MATLAB implementation is still awaiting validation in MATLAB; the Python model was checked against the pinned-feet simulator equations.

### LQR prototype — full-state controller in MuJoCo

```bash
git switch --detach origin/feature/lqr-standing-prototype
python3 -m unittest discover -s tests -v

# Stand for six simulated seconds.
python3 -m simulation.lqr_standing --viewer

# Matched disturbance tests.
python3 -m simulation.lqr_standing --viewer --force 60 --direction left --slow 3
python3 -m simulation.lqr_standing --viewer --force 60 --direction left --delay-ms 10 --slow 3

# Headless comparison of PD + gravity and LQR.
python3 -m simulation.lqr_compare
```

See the [LQR prototype guide](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/feature/lqr-standing-prototype/docs/lqr-prototype.md) for the implementation, benchmark and limitations.

### Research experiments — shared MATLAB analysis

Use the new branch for the project presentation and paper. Baseline controllers are unchanged; an optional trace callback records post-step simulation samples.

```bash
cd ~/go2-lqr-research
git fetch origin
git switch feature/research-experiments
git pull --ff-only
source .venv/bin/activate
mkdir -p results
if [ ! -f results/robustness_full.csv ]; then
    python3 -m simulation.lqr_robustness --full --csv results/robustness_full.csv
fi
if [ ! -d results/go2_response/traces ] || [ -z "$(ls -A results/go2_response/traces)" ]; then
    python3 -m simulation.export_response --output results/go2_response/traces
fi
```

In MATLAB:

```matlab
cd('~/go2-lqr-research');
addpath(fullfile(pwd,'matlab'));
research_experiments(1:4);
```

Read the [research experiment handoff](experiments/research_handoff.md) for data provenance, results, interpretation and Noor's four remaining tasks. The scripts save PDF, PNG and FIG files in `results/`; use `experiments/results/` for approved shared summaries and figures.

### LQR V2 — candidate gain and axis-selective studies

```bash
cd ~/go2-lqr-research
git fetch origin
git switch test/lqr-v2-tuned
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
mkdir -p results
python3 -m experiments.lqr_v2_gain_study --csv "results/lqr_v2_gain_quick_$(date +%Y%m%d_%H%M%S).csv"
python3 -m experiments.lqr_v2_axis_study --csv "results/lqr_v2_axis_$(date +%Y%m%d_%H%M%S).csv"
```

See the [architecture × gains protocol](experiments/lqr_v2_gain_study.md) and the [axis-selective tuning protocol](experiments/lqr_v2_axis_study.md). These are simulation-only development screens, not approved controllers.

### V3 candidate — held-out robustness screen

The V3 candidate is the vertical-only tuned V2, frozen at force-scale factors `(1, 1, 4)`. Five fixed profiles run on 26 new scenarios (130 trials).

```bash
cd ~/go2-lqr-research
git fetch origin
git switch test/lqr-v2-tuned
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
mkdir -p results
python3 -m experiments.lqr_v3_validation --csv "results/lqr_v3_validation_$(date +%Y%m%d_%H%M%S).csv"
```

See the [validation protocol](experiments/lqr_v3_validation.md) for the fixed scenarios, friction-mismatch verification, comparable motor utilization and full-window effort metrics. This is an experimental screen, not physical robot approval.

### Research corrections — audit and diagnostics

See the [correction plan](docs/research_corrections.md) and its complete run commands. This branch records the numerical QP problems causing stops, distinguishes partial contact loss from zero-foot-contact duration, and recalculates ideal delayed-wrench eigenvalues. It does not claim the delay discrepancy is resolved or replace the live solver. An opt-in paired stance-motor constraint correction can be tested with `python3 -m experiments.research_diagnostics --stance-bounds-comparison --output results/stance_bounds_comparison`; the original formulation remains the default.

### Latest checkpoint — matched DLQR, independent body PD and failure diagnostics

```bash
cd ~/go2-lqr-research
git fetch origin
git switch test/matched-dlqr-tuning
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
RUN="results/matched_dlqr_$(date +%Y%m%d_%H%M%S)"
python3 -m experiments.matched_dlqr_study --output "$RUN"
```

The measured data and gain selections are committed under [dated results](experiments/results/2026-12-29). The benchmark code and original controllers are frozen. See [Noor's assignment](docs/noor_handoff_2026-12-29.md) for targeted diagnostics and the [viewer instructions](docs/matched_dlqr_viewer.md) for illustrative historical cases. All results remain simulation-only.

## 3. Controller architecture

```mermaid
flowchart TD
    State["Simulated body state"] --> LQR["Discrete LQR: u = -Kx"]
    LQR --> Wrench["Nominal gravity support + desired wrench"]
    Wrench --> Allocate["Constrained four-foot force allocation"]
    Allocate --> Torque["Joint torque mapping"]
    Torque --> Sim["MuJoCo Go2: 12 motors"]
    Sim --> State
```

PD is the independent joint-space reference controller. The prototype LQR uses a body-wrench model, friction and unilateral-force constraints, and torque limits to map desired body motion to the twelve motors. The simulated controller currently assumes four planted feet and reads ideal body state rather than estimating it.

## 4. Preliminary results

Matched tests: unloaded robot, 60 N push for 0.1 s, 2 ms sample step, 10 ms assumed actuator-command delay.

| Push direction | PD + gravity peak tilt | LQR peak tilt |
| --- | ---: | ---: |
| Left | 2.823° | 0.436° |
| Forward | 1.803° | 0.381° |
| Backward | 2.114° | 0.359° |

No fall or persistent rattling was reported in these cases. The LQR tilt stayed within the 1° recovery band; a recovery metric of zero does not imply all states recover instantaneously. In some runs only two or three feet were detected in contact; contact loss and ideal state feedback are important limitations. Control effort varied by case and was not always lower for LQR. These are simulation results, not hardware measurements or a general superiority claim.

## 5. Research roadmap

- [x] Read-only simulation telemetry and initial environment.
- [x] PD standing baseline, gravity compensation and repeatable test bench.
- [x] Standing state-space model and Python validation.
- [x] Initial discrete LQR and constrained foot-force mapping in MuJoCo.
- [x] Preliminary PD vs LQR comparison, independently reproduced.
- [ ] MATLAB model validation and LQR gain tuning.
- [ ] Contact-aware force allocation and lifted-foot recovery.
- [ ] State estimation from IMU and joint encoders.
- [ ] Broader delay, payload, friction and model-error experiments.
- [ ] Literature review, research-gap confirmation and supervisor approval.
- [ ] Supervised hardware commissioning, after simulation safety review.

## Project structure

| Directory | Purpose |
| --- | --- |
| `controllers/` | PD and optimal-control implementations |
| `models/` | Kinematics, dynamics and state-space model |
| `simulation/` | MuJoCo integration, telemetry and tests of disturbances |
| `matlab/` | MATLAB model and exported data |
| `experiments/` | Reproducible protocols and result summaries |
| `tests/` | Unit and integration tests |
| `docs/` | Setup, conventions, roadmap and reports |
| `research/` | Literature review and paper planning |

Some files are specific to the feature branch where they were developed. Raw logs, virtual environments and vendor checkouts are intentionally ignored by Git.

## Collaboration and safety

Read [CONTRIBUTING.md](CONTRIBUTING.md) before pushing changes and the [research roadmap](docs/roadmap.md).

All development is simulation-only until an explicit, reviewed commissioning plan is approved. Keep the physical robot disconnected when running these scripts. Do not publish unapproved research data or claim novelty before the literature review and supervisor approval.
