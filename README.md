# Go2 LQR Research

A collaborative research project investigating model-based optimal control and disturbance rejection on the Unitree Go2 quadruped, with simulation-first development and eventual supervised hardware validation.

## Research objectives

- Derive a rigid-body model and a linearized standing-equilibrium state-space model.
- Establish a joint-PD baseline; design continuous-time and discrete-time LQR controllers.
- Allocate feasible foot contact forces and map them to joint torques.
- Evaluate posture tracking, disturbance rejection, model uncertainty and control effort.
- Progress to supervised physical experiments only after simulation and safety validation.

The research question and novelty are provisional pending literature review and supervisor approval. No controller or hardware result is claimed yet.

## Project structure

| Directory | Purpose |
|---|---|
| `controllers/` | Baseline and optimal controllers |
| `models/` | Kinematics, dynamics and state-space models |
| `simulation/` | MuJoCo integration and experiments |
| `matlab/` | MATLAB/Simulink analysis |
| `experiments/` | Protocols, results and reproducibility records |
| `tests/` | Unit and integration tests |
| `docs/` | Setup, conventions and roadmap |
| `research/` | Literature review and paper planning |

## Getting started

See [simulation setup](docs/setup.md), [research roadmap](docs/roadmap.md) and [contributing guide](CONTRIBUTING.md).

## Current milestone

- [ ] Both collaborators reproduce the official Go2 standing demo in simulation.
- [ ] Log and verify joint/IMU feedback.
- [ ] Derive and verify the standing model.
- [ ] Design and evaluate the LQR baseline.

Keep this repository private until the team and university agree on publication.

## LQR integration prototype (simulation only)

See [the LQR prototype guide](docs/lqr-prototype.md) for the first wrench-to-joint
controller, run commands, preliminary tests, and limitations.
