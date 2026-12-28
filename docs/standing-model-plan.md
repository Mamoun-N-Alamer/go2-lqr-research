# Plan: Go2 standing model and technical report (first deliverable)

Original plan, kept as a record. For the current status see `progress.md`.

## Context
Your brief asks for a documented, numerically validated model of the Go2 for standing stabilization, ready for later LQR design and for your supervisor. It does **not** ask for the controller yet. You own modelling and control theory.

## Findings so far (read-only)
- `main` has `simulation/read_lowstate.py` (read-only telemetry) and tests. `models/`, `matlab/`, `research/` hold only READMEs.
- `origin/feature/pd-standing-baseline` (commit 1c6cfeb) already adds a joint-PD baseline. I will not duplicate or modify it.
- This machine: Python 3.10 with numpy, scipy, matplotlib. **No** MuJoCo, python-control, Unitree SDK or Go2 model files. MATLAB and `gh` were not found.
- Official `go2.xml` (unitree_mujoco, last changed in commit 4746f6bc): total mass about 15.2 kg (summed from its bodies), torque limits ±23.7 N·m (hip, thigh) and ±45.43 N·m (calf), foot friction 0.4, `home` keyframe at base height 0.27 m. These are simulation-model values, not measurements of your robot.

## Recommended model
Single rigid body with four fixed, non-slipping point feet, linearized about level standing at zero velocity and yaw.

- State (12): `x = [δp, δθ, δv, δω]` (CoM position, roll/pitch/yaw, linear and angular velocity, world frame).
- Input, two forms, both derived:
  - **Body wrench (6)**, for LQR design. Feedback linear part is six double integrators.
  - **Foot force deviations (12)**, to show allocation. With forces held fixed at fixed feet, a CoM shift creates the moment `-δp × (m g ẑ)`, so A gains an inverted-pendulum coupling. This difference will be explained and checked numerically.
- Gravity is cancelled by equilibrium feedforward, not added as a state.
- Maps: forces to wrench (grasp matrix), forces to joint torques (`τ = −Jᵀ Rᵀ f` per leg), with friction, unilateral-contact and torque limits stated. LQR does not enforce these.
- Output: what joints plus IMU can give. Position and velocity come from leg kinematics only while the feet are assumed stationary; observability is analysed with and without that assumption.

Neglected: leg inertia dynamics, joint friction, damping, armature, actuator dynamics, foot slip and compliance, delay.

## Steps (I stop after each for your review)
1. **Setup.** Worktree and branch `feature/standing-model` from `main`. Clone `unitree_mujoco` (gitignore checked first) and create `.venv` with `mujoco`, as in `docs/setup.md`. **Approving this plan approves that project-local install**; no system packages.
2. **Parameters and measurements.** `models/go2_params.py` reads `go2.xml`: mass, CoM and composite inertia at `home`, foot positions, limits. Record file commit and versions. List the sensors, marking simulator-only signals (`frame_pos`, `frame_vel`) apart from real `LowState` fields, and check Unitree's documentation for what low-level access requires.
3. **Floating-base dynamics.** Write `M(q)q̈ + h(q,q̇) = Sᵀτ + Jcᵀλ`, then the reduction to the single rigid body.
4. **State space.** `models/standing_model.py` builds A, B, C, D, continuous and zero-order-hold discrete, at a stated sample time.
5. **Analysis.** Eigenvalues, controllability and observability ranks, conditioning.
6. **Report.** `models/standing_model_report.md`: assumptions, equations, dimensions and units, results, limitations, next steps (LQR, LQI, estimator). Every source opened and cited; anything read only as an abstract is marked. No novelty claim.

Also `matlab/standing_model.m`, mirroring the Python matrices. It will be marked **untested**, since MATLAB is not available here. Simulink waits for controller design.

## Files
New: `models/go2_params.py`, `models/standing_model.py`, `models/standing_model_report.md`, `matlab/standing_model.m`, `tests/test_standing_model.py`.
Reuse: `JOINTS` and `quaternion_to_rpy` from `simulation/read_lowstate.py`.

## Verification
- Total mass, CoM and foot positions match MuJoCo's own values; composite inertia matches the base rotational block of `mj_fullM` (after moving it to the CoM).
- Analytic A and B match finite differences of the nonlinear single-rigid-body equations.
- Analytic leg Jacobians match MuJoCo's.
- Static foot forces sum to `m g` with zero moment, and their torques are within limits.
- `python3 -m unittest discover -s tests -v` passes, including existing tests.

## Delivery and limits
- Commit and push `feature/standing-model`; you open the pull request (no `gh` here) so your colleague can review it.
- Nothing is sent to the physical robot; no DDS command publisher is written.
- The result is validated against the simulator model only.
