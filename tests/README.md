# Tests

Unit tests for kinematics, dimensions, state estimation, numerical linearization and controller calculations; integration tests for isolated simulation. Hardware tests require a separately approved safety procedure.

## Files

| File | Description |
|---|---|
| `test_read_lowstate.py` | Telemetry conversion and CSV checks; needs no simulator |
| `test_standing_model.py` | Model parameters, A, B and C matrices, discretization and MATLAB data; needs MuJoCo and the `unitree_mujoco` checkout |

- `test_joint_pd.py` and `test_pd_standing.py`: Noor's motor PD and simulator tests.
- `test_wrench_lqr.py`: gain and force/torque constraint tests.
- `test_lqr_standing.py`: preliminary nominal standing and 60 N disturbance tests.
- `test_control_effort.py`: pairing, exclusion of incomplete runs and RMS torque in experiment 5; needs no simulator.
- `test_robustness_heatmap.py`: completeness of the 90 cases, outcome names and counts in experiment 8; needs no simulator.
- `test_push_limit.py`: the push search and both limits in experiment 6, using made-up runs.
- `test_gain_tuning.py`: the tuning rule, the LQR weight changes and the separation of tuning and unseen cases in experiment 7.
- `test_tuned_heatmap.py`: the before and after comparison of the tuned gains, using made-up cases.
- `test_lqr_v2.py` (TEST, not approved, can be removed): force plan with lifted feet, position relative to the feet, and a strong forward push with LQR version 2.
- `test_lqr_v2_gain_study.py`: proposed 2 × 2 study variants, case coverage, scale immutability and failure/status logic; simulation dependencies required for imports.
- `test_matched_dlqr_failure_study.py`: event detection, base margin sign, archived gains, and that recording does not change a run.
- `test_integral_action.py`: the integral sum, its pauses and cap, the choice of the integral time, the success limits, and a 2 kg load.
