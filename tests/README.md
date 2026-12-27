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
