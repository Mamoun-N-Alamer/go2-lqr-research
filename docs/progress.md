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
| Joint-PD standing baseline, with and without gravity compensation | Branch `feature/pd-standing-baseline` | 18 of 18 tests pass on that branch; watched in the viewer |
| Repeatable test bench: pushes, payload, control delay | `simulation/push_test.py` on that branch | Used for the PD results |
| PD gains chosen by a stated rule, reference results | `simulation/pd_tuning.py`, `experiments/pd_baseline_results.md` on that branch | 36 cases recorded |

## Main findings

- The `home` keyframe puts the feet 18.4 mm below the floor. The corrected base height is 0.28837 m.
- A rigid body with frozen legs overstates roll inertia about twofold, so the main model includes the leg motion imposed by fixed feet.
- That model has one unstable roll mode and one unstable pitch mode when the inputs are held constant.
- Joint encoders plus IMU can reconstruct the full state only while the feet do not slip. The IMU alone cannot.
- With the trial weights, LQR designs from both models performed almost the same, and both tolerated 10 ms of delay.
- About half of the roll inertia depends on the simulator's motor armature, which is unverified for the real motors.

## PD baseline findings

Main case: Kp = 80 N·m/rad, Kd = 2 N·m·s/rad, base height 0.288 m, 60 N push for 0.1 s.

- With gravity compensation and 10 ms delay, a sideways push gives 2.82° peak tilt and 0.33 s recovery. The largest sideways push survived is 160 N.
- Plain PD sags under the weight. At the starting gains, standing 24 mm lower explained most of its higher push limits, so controllers must be compared at the same height.
- With a 10 ms control delay, strong disturbances can cause rattling that does not stop. The real delay is unknown and must be measured.
- An unknown 5 kg load at the rear is the hardest case: after a backward push the robot stays standing but does not return to within 1° of its earlier pose.
- Joint PD does not correct body position or yaw after the feet slip.
- The tuning rule chose Kp = 120, Kd = 2. The baseline uses 80 and 2 because it survives a larger push and tolerates more delay (16 ms against 12 ms).

## Not done

- Literature review, research gap and final list of controllers.
- Extending the test bench to accept controllers other than PD.
- Measuring the real control delay, floor friction and mass.
- Final LQR with foot-force allocation, and the other controllers.
- Comparison with MuJoCo's compliant contacts beyond the linear model.
- Any work on a physical robot.
