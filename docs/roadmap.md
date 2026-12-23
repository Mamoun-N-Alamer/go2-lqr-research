# Research roadmap

## Milestone 1 — Reproducible simulation baseline
- Launch Go2 in MuJoCo, verify SDK2 transport on loopback only.
- Reproduce upstream standing demo and record software versions.
- Read joint/IMU feedback with no command publication.

## Milestone 2 — Modeling
- Document frames, joint order, mass/inertia, contact assumptions and actuator limits.
- Derive nonlinear rigid-body dynamics; establish a standing equilibrium.
- Linearize, validate A/B matrices and analyze stability, controllability and observability.

## Milestone 3 — Control
- Implement and characterize PD baseline.
- Design continuous and discrete LQR near standing equilibrium.
- Allocate feasible foot forces (including contact/friction and torque constraints).
- Compare controllers with matched test conditions and consistent metrics.

## Milestone 4 — Experiments and paper
- Characterize sensor noise, sampling, model mismatch and disturbance rejection.
- Establish repeatable experimental protocols and report failures, uncertainty and limitations.
- Request supervisor review before any real hardware deployment.
- Refine research gap and contribution through literature review before claiming novelty.

Slow locomotion may be considered only after standing stabilization is validated.
