# Research roadmap

[Project home](../README.md) · [Branch guide](branch_guide.md) · [Evidence index](results_guide.md)

Checkpoint: 30 December 2026. The stages below distinguish code implemented, evidence archived, and work still planned. None is a hardware approval or a commitment to a schedule.

| Stage | Current state |
| --- | --- |
| Setup and telemetry | Standalone MuJoCo runs; read-only loopback SDK telemetry instructions. |
| Standing model and PD | Model, equilibrium, controllability/observability, PD + gravity baseline and experiments. |
| V1/V2/V3 DLQR | Body-wrench design, contact-aware stance, vertical tuning and held-out robustness screens. |
| Fair comparisons | Independently tuned body PD, matched DLQR search, and targeted failure diagnosis. |
| Integral action and DLQI | Separately tuned V3 + I and augmented Riccati design; local nonlinear experiment tools. |
| Estimator feedback | Kalman filter in the high-level MuJoCo DLQI feedback loop at zero delay; matched simulation protocol and plotting tools. Latest local results require review and archival. |
| MPC and physical Go2 | Proposed future work; not implemented or demonstrated as a research controller yet. |

## Next simulation work

- Reconcile heading and velocity frames and test arbitrary starting yaw; use a controlled flat-floor scene for matched comparisons.
- Investigate estimator bias, fixed-foot assumptions, slip, contact changes and sensor timestamp/latency effects.
- Characterize delay sensitivity, joint friction, actuator limits and uncertainty. Design delay-aware alternatives using declared tuning and held-out cases.
- Freeze controller candidates, include independent body PD and DLQI baselines, vary conditions and seeds, and report both continuous metrics and failed trials.
- Evaluate constrained MPC under the same standing protocols, before considering slow locomotion.

## Paper and presentation

- Maintain a reviewed results and experiment-provenance index; archive small approved evidence.
- Complete literature review before making novelty claims.
- Present the distinct historical studies, negative results, and the limits of using simulator truth in allocation.
- Write an IEEE-style manuscript with model, methods, protocol, results, discussion and limitations.

## Supervised hardware research proposal

- Obtain an official EDU quote and confirm low-level motor/contact interfaces, laboratory access and supervisor support.
- Begin with read-only telemetry, noise/bias, timing, friction and mechanical-model calibration.
- Establish a physical test space, support frame, emergency stop, torque/speed limits, independent safety oversight and formally approved commissioning procedure.
- Only after that review, conduct staged hardware validation of the baselines and experimental controllers. Hardware deployment and walking are **not yet approved**.
