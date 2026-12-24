# Progress summary

As of 2026-12-24. Simulation only: no physical robot has been purchased or commanded.

## Aim

Compare control methods for keeping a Go2 stable under disturbances, payload changes and model error, first in simulation and later on a real robot. PD is the baseline and LQR the first optimal controller. The other methods and the research gap will be fixed after the literature review.

## Done

| Work | Where | Evidence |
|---|---|---|
| MuJoCo environment, Go2 scene opens | `HOW_TO_RUN.md` | Viewer checked by hand |
| Read-only telemetry script | `simulation/read_lowstate.py` | 7 unit tests; live run not recorded |
| Model parameters and sensor groups | `models/go2_params.py` | Checked against MuJoCo |
| 12-state standing model, continuous and discrete | `models/standing_model.py` | Checked against the pinned 18-DOF equations |
| Eigenvalues, controllability, observability, trial LQR | `models/standing_analysis.py` | Reproduces the report's numbers |
| Technical report, draft for supervisor review | `models/standing_model_report.md` | 20 of 20 tests pass on this branch |
| MATLAB version of the model | `matlab/standing_model.m` | **Untested**: needs MATLAB |
| Joint-PD standing baseline | Branch `feature/pd-standing-baseline` | Unit tests reported; live run pending |

## Main findings

- The `home` keyframe puts the feet 18.4 mm below the floor. The corrected base height is 0.28837 m.
- A rigid body with frozen legs overstates roll inertia about twofold, so the main model includes the leg motion imposed by fixed feet.
- That model has one unstable roll mode and one unstable pitch mode when the inputs are held constant.
- Joint encoders plus IMU can reconstruct the full state only while the feet do not slip. The IMU alone cannot.
- With the trial weights, LQR designs from both models performed almost the same, and both tolerated 10 ms of delay.
- About half of the roll inertia depends on the simulator's motor armature, which is unverified for the real motors.

## Not done

- Literature review, research gap and final list of controllers.
- Live run and evaluation of the PD baseline.
- Shared test bench: same starting pose, control rate, limits, disturbances and metrics for every controller.
- Final LQR with foot-force allocation, and the other controllers.
- Comparison with MuJoCo's compliant contacts beyond the linear model.
- Any work on a physical robot.
