# Research experiment handoff — PD + gravity vs. body-wrench LQR

Mamoun Al Amer and Noor Habash, German Jordanian University — 28 December 2026.

This branch is based on the unchanged simulation controller baseline at `948d3aee2a1ceccd42b0b22410ea64c8842124e8`. Only an optional observation hook was added to the existing push bench; it leaves torque requests, command delay, integration, and metrics unchanged. The new MATLAB plotting scripts are independent of control. No LQI, hardware, DDS or SDK commands.

## Reproduce on Ubuntu

Use the existing Python virtual environment and pinned Unitree simulation checkout. For an existing clone:

```bash
cd ~/go2-lqr-research
git fetch origin
git switch feature/research-experiments
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
mkdir -p results
# The benchmark intentionally refuses to overwrite an existing CSV.
if [ ! -f results/robustness_full.csv ]; then
    python3 -m simulation.lqr_robustness --full --csv results/robustness_full.csv
fi
# The trace exporter intentionally refuses a nonempty output folder.
if [ ! -d results/go2_response/traces ] || [ -z "$(ls -A results/go2_response/traces)" ]; then
    python3 -m simulation.export_response --output results/go2_response/traces
fi
```

If a previous run was interrupted, move the incomplete CSV or trace directory aside before regenerating. The old data are not overwritten.

If this is a fresh checkout, first follow the [repository setup](../README.md#1-clone-and-set-up-ubuntu). These experiments require MuJoCo, NumPy and SciPy, not the hardware SDK.

### MATLAB (R2024b, base MATLAB)

```matlab
cd('~/go2-lqr-research');
addpath(fullfile(pwd,'matlab'));
research_experiments(1:4);
```

Run `research_experiments(3)` for just figure 3, etc. Figures export automatically in PDF, PNG and editable FIG formats to `results/`. The MATLAB analysis was developed from scripts Mamoun successfully ran; the consolidated function must still be verified on the team MATLAB installation.

To reproduce the approximate payload calculation (Control System Toolbox required):

```matlab
cd('~/go2-lqr-research');
addpath(fullfile(pwd,'matlab'));
check_payload_gain;
```

## Completed by Mamoun (1–4)

| Experiment | Matched scope | Interpretation |
| --- | --- | --- |
| 1. Delay sensitivity | Unloaded, lateral push; 0, 10, 16, 20, 30 ms | PD recovered through 16 ms and fell at 20, 30; LQR recovered through 20 and fell at 30. First failure was bracketed only on this sampled grid. Fall peaks are truncated, not full responses. |
| 2. Recovery time | Same cases | PD 0.326, 0.328, 0.328 s at 0, 10, 16 ms. LQR 0 s through 20 ms (never exceeded the 1 degree relative tolerance; not instantaneous settling). Failed trials excluded. |
| 3. Time response | Unloaded, 10 ms, sideways 60 N for 0.1 s | Roll peak magnitude PD 2.8233 deg (0.186 s), LQR 0.4363 deg (0.132 s), about 84.5% lower. Pitch peak magnitudes 0.2806 and 0.0878 deg. Both have residual errors. |
| 4. Unknown payload | Same lateral push and 10 ms, 0 kg, centered +5 kg and rear +5 kg | Centered 5 kg final height errors around -5.7 and -33.2 mm. Rear load also causes pitch bias. Compare outputs only for completed relative-tilt-recovered cases; final pose error is not necessarily fully settled. |

### Why experiment 4 matters

Nominal body support: 15.206408 kg * 9.81 = 149.17 N. An unknown 5 kg mass adds 49.05 N. For the exported planted discrete wrench model, the fixed LQR gain is approximately K(3,3) = 1475.18 N/m, K(3,9) = 260.74 N s/m. A one-axis static estimate of the required displacement is -49.05/1475.18 m = -33.25 mm, close to the nonlinear centered-load result. For rear placement x=-0.15 m (relative to the trunk origin), the extra moment magnitude is approximately 7.36 Nm. With K(5,5)=99.65 Nm/rad the corresponding simplified pitch estimate is -4.23 deg. These are approximations (state coupling, constraints, payload-induced mass/inertia changes and nominal CoM point versus measured base height are neglected). PD's independent joint restoring torques produce different effective body stiffness; this does not prove a universal controller ranking.

The included [reference summary](research_reference/summary.csv) contains the 12 independently reproduced deterministic nonlinear trials used for the first paper draft (not the 90-case CSV from Mamoun's laptop). The [model export](research_reference/standing_model_data.json) contains the actual nominal-model matrices used to calculate gains. The reference used MuJoCo 3.17.0, NumPy 2.5.5, SciPy 1.17.0 and vendor revision 1eb6642, with noncolliding visual meshes omitted in headless execution; physical masses, inertias and collision geometry were retained.

## Noor's remaining experiments (5–8)

Do not edit the fixed baseline gains or overwrite the original 90-case dataset. Work on a separate branch or separate files, retain plots and raw CSVs with configuration and commit IDs, and report failures (including controller stops) explicitly.

### 5. Control effort (existing benchmark)

- Use the 90-case CSV and compare matched payload/direction/delay pairs completed in full by both controllers, preferably starting with unloaded 10 ms for all 3 directions.
- `effort` = integral of sum of squared applied motor torques during the same 4 s window, units (Nm)^2 s. It is an effort proxy, not electrical energy.
- Plot paired control effort, peak tilt and minimum contacts. Report total and RMS torque only with correct normalization (12 motors, observation time); never compare truncated falls as equal-duration effort.
- Record differences in contact loss and torque saturation. Do not claim one is more efficient unconditionally.

### 6. Maximum disturbance rejection (new simulations)

- Use identical nominal posture, 0 and 10 ms delay, flat ground, unloaded robot, 0.1 s push. Test both controllers, left first then forward/backward as time permits.
- Start at 20, 40, 60, 80, 100 N, then increments of 20 N until a selected finite cap or first failure. Increase sampling resolution near first observed failure (e.g. 5 N). Retain all statuses; do not assume failure monotonicity.
- Use `simulation.push_test.push` for both controllers with identical force/delay and `WrenchLQR` as the LQR factory. Record force, impulse, peak, recovery, completion, contact loss, and effort in a CSV.
- The largest sampled successful force is a test result, not a universal stability or safe hardware limit.

### 7. Gain tuning (new simulations)

- Keep baseline PD Kp=80, Kd=2 and baseline LQR Q/R immutable. Use separately named variants and output files; start with unloaded, 10/20 ms delay. Retune PD before making claims about LQR delay advantage.
- Try PD gains on a documented finite grid using the same test bench (e.g., Kp in 40,60,80,100; Kd in 1,2,3,4); inspect the existing pd_tuning code.
- For LQR study, change one position/angle or effort scale at a time in a separate experimental controller configuration. Current Q=diag(repeat([0.02,0.05,0.2,0.5],3)^(-2)); R=diag(repeat([30,5],3)^(-2)). Compute the discrete Riccati gain, use the same allocation and compare peak tilt, effort, final height, stability and saturation. No Integral/LQI or gain changes in the preserved baseline.
- Pick gains using a declared tuning criterion and a tuning subset; validate on held-out conditions. Report trade-offs and contact constraints, not just lowest tilt.

### 8. Robustness heatmap (existing benchmark)

- Create one heatmap per controller with 9 rows (3 payloads x 3 directions) and 5 columns (0,10,16,20,30 ms).
- Encode `tilt_recovered`, `fall`, `rattling`, `tilt_not_recovered`, `incomplete`, `controller_stop` as distinct categories. Do not interpret missing rows as successful runs; verify all 90 unique cases.
- Summarize recovered cases out of the tested cases, by delay and payload. This is a scenario-based recovery fraction, not a probability or statistical reliability estimate.
- Recommend follow-up runs at 18, 22, 24, 26, 28 ms to bracket delay failure on the grid; use both controllers and matched conditions.

## Deliverables and review

Each experiment should include a reproducible script, case CSV with metadata, a PNG and vector PDF, and a short conclusion/limitation. Share compact, approved results under `experiments/results/` and keep bulk raw logs local. Do not push unrelated or confidential data. The locally generated 90-case file and MATLAB figures have to be copied from Mamoun's laptop; after they are shared Noor should verify them or regenerate independently.

Record simulation version, vendor commit, Python environment, controller parameters, force duration, time step and observation window. No physical robot tests or claims of hardware stability. Contact counts are geometric contacts, not load-bearing support. Observability, state estimation, constrained force allocation, model mismatch and unknown-payload errors remain limitations. Review the manuscript with the supervisor before publication.
