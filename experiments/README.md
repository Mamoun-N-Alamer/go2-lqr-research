# Experiments

This branch includes the earlier studies and the current Kalman feedback experiment. Select a branch from the [research branch guide](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/main/docs/branch_guide.md) when reproducing a historical protocol; current code is not automatically identical to every older version.

## Current work — start here

| Script | Purpose |
| --- | --- |
| [kalman_feedback_study.py](kalman_feedback_study.py) | Matched exact/estimated-body DLQI, nominal and payload stages. |
| [plot_kalman_feedback.py](plot_kalman_feedback.py) | Validate saved paired data and generate Python/MATLAB figure inputs; no simulation rerun. |
| [lqi_kalman_linear.py](lqi_kalman_linear.py) | Idealized nominal linear plant and Kalman/DLQI checkpoint. |
| [lqi_kalman_study.py](lqi_kalman_study.py) | Nonlinear V3 vs V3 + I vs DLQI with exact feedback; optional shadow observer. |

Use [root README](../README.md) for run commands and the [Kalman protocol](../docs/kalman_feedback.md) for definitions.

## Original benchmarks (experiments 1–8)

| Scripts and results | Purpose |
| --- | --- |
| [simulation/lqr_robustness.py](../simulation/lqr_robustness.py) · [simulation/export_response.py](../simulation/export_response.py) | Delay, recovery, time traces and payload experiments 1–4. |
| [control_effort.py](control_effort.py) | Experiment 5: paired applied torque/effort comparison. |
| [push_limit.py](push_limit.py) | Experiment 6: historical scene-dependent push limits. |
| [gain_tuning.py](gain_tuning.py) | Experiment 7: gain rules and unseen cases. |
| [robustness_heatmap.py](robustness_heatmap.py) | Experiment 8: classified outcomes of the 90 cases. |
| [delay_limit.py](delay_limit.py) · [tuned_heatmap.py](tuned_heatmap.py) | Refined delay and after-tuning screens. |
| [PD reference](pd_baseline_results.md) · [90-case results](results/mamoun/robustness_full.csv) · [Noor's reports](results/noor/) | Committed datasets and figures. |

## Controller progression and diagnostics

| Script | Purpose / protocol |
| --- | --- |
| [lqr_v2.py](lqr_v2.py) | V1/V2 architecture comparison; identical baseline gains. |
| [lqr_v2_gain_study.py](lqr_v2_gain_study.py) | Architecture × tuning ablation. |
| [lqr_v2_axis_study.py](lqr_v2_axis_study.py) | All-force vs vertical-only tuning; [protocol](lqr_v2_axis_study.md). |
| [lqr_v3_validation.py](lqr_v3_validation.py) | Frozen harder screen; [protocol](lqr_v3_validation.md). |
| [research_diagnostics.py](research_diagnostics.py) · [qp_replay.py](qp_replay.py) · [delay_response_study.py](delay_response_study.py) | Contact, allocation and delay analysis. |
| [relative_velocity_study.py](relative_velocity_study.py) | Velocity-reference ablation. |
| [body_pd_study.py](body_pd_study.py) · [body_pd_pole_study.py](body_pd_pole_study.py) | Matched and independently designed body PD. |
| [matched_dlqr_study.py](matched_dlqr_study.py) · [matched_dlqr_viewer.py](matched_dlqr_viewer.py) | Comparable search budget and visualization. |
| [matched_dlqr_failure_study.py](matched_dlqr_failure_study.py) · [plot_matched_dlqr_failures.py](plot_matched_dlqr_failures.py) | Selected trace diagnostics; not independent validation. |
| [integral_action_study.py](integral_action_study.py) · [plot_integral_action.py](plot_integral_action.py) | Separately tuned integral terms, load and push screens. |

## Evidence and output organization

- [29 December evidence archive](results/2026-12-29/) — summary CSVs, provenance and archive manifest.
- [Noor's integral-action study](results/noor/integral_action/) and [matched failure diagnosis](results/noor/matched_dlqr_diagnostics/).
- [30 December committed linear checkpoint](results/2026-12-30/dlqi_kalman_linear/summary.json).
- New nonlinear runs and figure outputs go to local, ignored `results/`. Approved summaries belong under `experiments/results/`, with provenance and README after review.

Use the [shared results guide](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/main/docs/results_guide.md) for metric definitions and reproduction. Keep all failures and do not combine incomparable study protocols. All work is simulation only.
