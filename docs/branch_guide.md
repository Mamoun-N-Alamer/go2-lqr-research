# Research branch guide

[Project home](../README.md) · [Simulation and recording guide](demo_guide.md) · [Results and reproducibility](results_guide.md)

The repository preserves controller versions and experiment protocols as separate branches. The groups below describe research progression, **not** a Git merge history or a universal controller ranking. Every branch has its own README and reproduction commands. All controllers are **simulation-only**.

## Where to start

- New to the project: `main` → standing model → joint PD → V1.
- Recording the project presentation: use the [four matched demonstrations](demo_guide.md).
- Continuing the current estimator work: [`test/kalman-feedback`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/kalman-feedback).
- Reading theory: [controller reference](../CONTROLLERS.md).
- Reproducing published results: use the [results index](results_guide.md), record commit IDs, and preserve negative outcomes.

## Foundation

| Branch | Purpose |
| --- | --- |
| [`main`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main) | Shared setup and project navigation; read-only loopback telemetry. |
| [`feature/pd-standing-baseline`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/feature/pd-standing-baseline) | Joint PD, gravity feedforward, delay/push/payload baseline. |
| [`feature/standing-model`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/feature/standing-model) | 12-state planted standing model; equilibrium, eigenvalues, observability and MATLAB export. |

## Controller development

| Branch | Purpose |
| --- | --- |
| [`feature/lqr-standing-prototype`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/feature/lqr-standing-prototype) | V1 — discrete body-wrench LQR with constrained allocation. |
| [`test/lqr-v2`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/lqr-v2) | V2 — support-foot selection and foot-relative position. |
| [`test/lqr-v2-tuned`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/lqr-v2-tuned) | V3 — vertical-only tuning; frozen held-out screen. |
| [`test/integral-action`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/integral-action) | V3 + I / body PID — independently tuned integral terms. |
| [`test/dlqi-kalman`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/dlqi-kalman) | DLQI — augmented Riccati design; linear Kalman feedback and MuJoCo shadow observer. |
| [`test/kalman-feedback`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/kalman-feedback) | Current — estimated-body DLQI feedback in MuJoCo; matched zero-delay protocol and figure export. |

## Benchmarking and visualization

| Branch | Purpose |
| --- | --- |
| [`feature/research-experiments`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/feature/research-experiments) | Experiments 1–4: delay, recovery, time responses, payload tracking; MATLAB. |
| [`feature/noor-experiments`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/feature/noor-experiments) | Experiments 5–8: effort, push limits, tuning, robustness heatmap. |

## Diagnostics and fair comparisons

| Branch | Purpose |
| --- | --- |
| [`test/research-corrections`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/research-corrections) | Contact, friction, solver, torque bounds, delay and amplitude diagnostics. |
| [`test/foot-relative-velocity`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/foot-relative-velocity) | World-frame vs body-minus-feet horizontal velocity feedback; ablation. |
| [`test/body-pd-ablation`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/body-pd-ablation) | Matched-gain body PD versus V3; same allocator. |
| [`test/independent-body-pd`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/independent-body-pd) | Independent pole-placement body PD and separate validation. |
| [`test/matched-dlqr-tuning`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/matched-dlqr-tuning) | Comparable candidate-search budget; frozen DLQR, V3 and independent body PD. |
| [`test/noor-matched-dlqr-diagnostics`](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/noor-matched-dlqr-diagnostics) | Detailed failure traces and nearby-case sensitivity; not a held-out benchmark. |

## The controller research path

```text
Joint PD → PD + gravity
             ↓
    V1: body-wrench DLQR
             ↓
    V2: foot-relative stance and active contacts
             ↓
    V3: vertical-wrench tuning
             ↓
    V3 + I: separately tuned integral action
             ↓
    DLQI: augmented discrete Riccati design
             ↓
    Estimated-body DLQI: Kalman feedback
             ↓
    Future: estimator robustness, delay-aware control and MPC
```

Independent body PD, the matched DLQR search and diagnosis branches are parallel comparisons; they are not abandoned or merged into the controller progression.

## Work on the correct branch

**Read-only/reproduction:** save or stash changes, then fetch and select a named remote snapshot. For example:

```bash
cd ~/go2-lqr-research
git status
git fetch origin
git switch --detach origin/test/kalman-feedback
source .venv/bin/activate
git rev-parse HEAD
```

**Development:** switch to an agreed local tracking branch (or create a new branch from the correct base), make focused changes, test, then push and request review as described in [CONTRIBUTING.md](../CONTRIBUTING.md). Do not commit from a detached checkout. Do not delete historical branches, merge experiments into `main` indiscriminately, or force-push shared branches.

## Folder layout

| Folder | Contents |
| --- | --- |
| `controllers/` | Gain design, feedback laws, allocation and estimator algorithms. |
| `models/` | Physical parameters, model matrices, analysis and audits. |
| `simulation/` | Standalone MuJoCo implementations, push bench, trace export and read-only telemetry. |
| `experiments/` | Research protocols, comparison runners and approved results. |
| `matlab/` | Model mirror and figure generation. |
| `tests/` | Numerical, protocol and simulator regression checks. |
| `docs/` and `research/` | Setup, branch-specific methods, research direction and report material. |

On `main`, several folders are navigation entry points rather than controller implementations. Select the branch that contains the code before running its module. Keep imports and historical paths stable so older experiments remain reproducible.
