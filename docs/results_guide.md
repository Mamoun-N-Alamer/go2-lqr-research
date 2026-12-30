# Results and reproducibility

[Project home](../README.md) · [Branch guide](branch_guide.md) · [Simulation guide](demo_guide.md)

This page is a directory of **already committed** evidence. It intentionally does not publish unpublished local measurements or raw recordings. The links below pin the inspected results snapshot at `a6c0f68`; branch READMEs provide the current run commands.

## Evidence index

| Research question | Committed results or report |
| --- | --- |
| Joint PD and gravity, pushes, payload, delay | [PD baseline report](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/a6c0f6847c98884a1338174cf5bfa45fb7666df9/experiments/pd_baseline_results.md) |
| Original PD + gravity vs V1 DLQR | [90-case CSV](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/a6c0f6847c98884a1338174cf5bfa45fb7666df9/experiments/results/mamoun/robustness_full.csv) · [robustness interpretation](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/a6c0f6847c98884a1338174cf5bfa45fb7666df9/experiments/lqr_robustness_results.md) |
| Control effort, delay, push limits, gain tuning and heatmaps | [Experiments 5–8 reports and figures](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/a6c0f6847c98884a1338174cf5bfa45fb7666df9/experiments/results/noor) · [push-limit report](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/a6c0f6847c98884a1338174cf5bfa45fb7666df9/experiments/results/noor/push_limit.md) |
| Contact-aware V2 | [V2 report](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/a6c0f6847c98884a1338174cf5bfa45fb7666df9/experiments/results/noor/lqr_v2.md) |
| Vertical-only V3 | [study protocol](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/a6c0f6847c98884a1338174cf5bfa45fb7666df9/experiments/lqr_v2_axis_study.md) · [held-out 26-condition screen](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/a6c0f6847c98884a1338174cf5bfa45fb7666df9/experiments/results/2026-12-29/lqr_v3_validation_20261229_112520.csv) |
| Contact, solver, delay, damping, torque constraints and relative velocity | [29 December results archive](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/a6c0f6847c98884a1338174cf5bfa45fb7666df9/experiments/results/2026-12-29) · [handoff and interpretation](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/a6c0f6847c98884a1338174cf5bfa45fb7666df9/docs/noor_handoff_2026-12-29.md) |
| Matched body PD | [summary CSV](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/a6c0f6847c98884a1338174cf5bfa45fb7666df9/experiments/results/2026-12-29/body_pd_20261229_162452/summary.csv) |
| Independently designed body PD | [development and validation files](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/a6c0f6847c98884a1338174cf5bfa45fb7666df9/experiments/results/2026-12-29/body_pd_poles_20261229_164039) |
| Matched DLQR tuning | [frozen gains, development and validation results](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/a6c0f6847c98884a1338174cf5bfa45fb7666df9/experiments/results/2026-12-29/matched_dlqr_20261229_211812) |
| Selected failure mechanisms | [matched DLQR diagnostic evidence](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/a6c0f6847c98884a1338174cf5bfa45fb7666df9/experiments/results/noor/matched_dlqr_diagnostics) |
| Integral action under loads and pushes | [V3 + I and body PID experiment](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/a6c0f6847c98884a1338174cf5bfa45fb7666df9/experiments/results/noor/integral_action) |
| DLQI + Kalman in the linear plant | [linear summary and gains](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/a6c0f6847c98884a1338174cf5bfa45fb7666df9/experiments/results/2026-12-30/dlqi_kalman_linear/summary.json) |
| Nonlinear DLQI and observer feedback | [implementation and protocol](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/kalman-feedback); the latest nonlinear run archives and figures are **local / pending review and committed summary**, not part of the above archived evidence. |

The historical scene may contain obstacles, so old strong-push limits are not verified flat-floor bounds. A small number of predetermined runs is not a statistical reliability study.

## How to read a result

| Quantity | Meaning |
| --- | --- |
| Relative peak tilt | Maximum deviation from the pre-disturbance pose, according to the study's metric; not absolute level error. |
| Recovery time | Time according to the recorded tilt-threshold rule. A reported zero means the threshold was not exceeded, not instantaneous convergence. |
| Standing again | Later studies require a completed valid run with no fall/rattle/stop, absolute final roll and pitch ≤ 5°, and absolute height error ≤ 30 mm. Consult each protocol; older studies can use a different window/criterion. |
| Survival | No detected fall under the stated protocol; does not by itself prove successful height/attitude tracking. |
| Height error (mm) | Actual base height minus nominal reference; negative is sag. Distinguish signed final error from final-window mean absolute error. |
| State-estimation RMSE | Estimate versus simulator truth over the declared window. It differs from tracking error against the reference. |
| Control effort | Check the actual definition (for example summed squared applied torque integrated over time, or RMS torque). Do not compare incomparable windows or units. |

Never treat final pose from a prematurely stopped run as steady-state tracking. Keep fall, rattling, allocation/solver stop and incomplete results explicit.

## Reproduction and archival workflow

1. Select the branch and record the full project and Unitree commit IDs; use the pinned model and document modifications to vendor files.
2. Freeze controller gains, sample time, scene, initial pose, contact/friction settings, sensor-noise assumptions and test cases before validation.
3. Run into a unique local `results/<study>_<timestamp>/` directory. Keep terminal output, summary CSV/JSON, provenance, raw response traces and figures together.
4. Record the protocol and metric definitions. Retain failed as well as successful runs. Separate the development and held-out sets.
5. After team/supervisor review, copy only approved small summaries, gain files, provenance and relevant figures into `experiments/results/YYYY-MM-DD/<study>/` (or the existing historical folder used by that study). Add a README linking to the protocol, plus a manifest describing original run paths and omitted large files. Keep raw traces and private footage outside Git.
6. Reproduce from the recorded commit; do not overwrite an earlier baseline or change data to match a presentation.

Use [the existing 29 December archive manifest](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/a6c0f6847c98884a1338174cf5bfa45fb7666df9/experiments/results/2026-12-29/archive_manifest.json) as an example. Verify every claim against the exact matched cases and controller settings before reporting it.

**Hardware:** all evidence above is simulation only. Use a separate supervised safety and telemetry validation plan before hardware control.
