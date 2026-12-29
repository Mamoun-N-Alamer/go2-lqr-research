# Research handoff — 29 December 2026

Mamoun Al Amer and Noor Habash. Unitree Go2 standing control in MuJoCo.
This is the current collaboration checkpoint, not a final paper or hardware
commissioning recommendation.

## What we completed today

| Stage | Work and checkpoint | Main finding |
|---|---|---|
| Architecture and axis tuning | `test/lqr-v2-tuned` | Feet-relative horizontal position and contact-aware forces; tune vertical-only V3 to reduce unknown-payload sag. 40- and 80-run development screens. |
| Held-out stress test | `test/lqr-v2-tuned`, `848f68a` | V3 stood in 13/26 conditions, survived 17/26; development success did not generalize completely. |
| Research corrections / solver | `test/research-corrections` | Separate stance and swing motor torque constraints; two QP stops removed in nine paired diagnostic cases, but both replays still fell. |
| Delay and disturbance diagnostics | `test/research-corrections`, `ed60e42` | Ideal delayed wrench model and nonlinear MuJoCo behavior differ; small perturbations can decay where larger pushes fail. At 34 ms with 5 kg, V3 stood at 58 N, fell at 59 N; at 32 ms it stood at 59 N. |
| Relative velocity | `test/foot-relative-velocity`, `4389e8e` | Test body-minus-feet horizontal velocity; world rate 9/12 standing, relative rate 8/12. Retain V3 world rate for comparison. |
| Diagonal body PD ablation | `test/body-pd-ablation`, `867300e` | Joint PD original/tuned stood in 4/12 and 5/12; diagonal body PD and V3 both stood in 9/12. |
| Independent body PD | `test/independent-body-pd`, `b7abefc` | Discrete pole placement, 6 candidates x 7 development cases, then 4 controllers x 12 validation cases. Independent body PD stood in 12/12 vs V3 10/12. |
| Matched DLQR tuning | `test/matched-dlqr-tuning`, benchmark commit `0727dbf` | 6 candidates x identical 7 development cases, then 3 controllers x 12 new cases. New DLQR stood in 8/12, V3 9/12, independent body PD 10/12. |
| Visual demos | `test/matched-dlqr-tuning`, `6a65f45` | Sequential MuJoCo demos use historical cases and the same controller architecture. Do not count them as benchmark runs. |

No controller defaults, history, torque limits, or vendor model were changed
by this results handoff. The earlier 40/80-run development console outputs
were reported during the project, but their raw CSVs were not in the supplied
archives; do not reconstruct them. All available small, measured CSV and
JSON results from today's uploaded archives are in
[experiments/results/2026-12-29](../experiments/results/2026-12-29).
The original report from earlier in the day is separate from this more current
handoff.

## Latest matched DLQR result

Download the original dated tables and gain records from
[the 78-run results folder](../experiments/results/2026-12-29/matched_dlqr_20261229_211812).
The result is from the laptop run at the recorded commit, MuJoCo 3.17.0,
NumPy 2.2.6 and SciPy 1.15.3, vendor commit `1eb6642`.
All 42 development and 36 validation rows are present, unique and protocol-valid.
The original PD and V3 matrices are byte-numerically equal to their archived
previous study matrices, and the selected DLQR gain matches the saved gain.
The seven development cases exactly match the independent pole-PD study.
The scene and robot XML hashes agree with the previous study. The recorded vendor
worktree has a changed `simulate_python/config.py`; verify any such change
does not affect the standalone experiment before claiming full reproducibility.

Six DLQR designs use the same V3 pose weights, wrench scale factor a
and velocity-cost factor b:

- Q_pose = Q_pose,V3
- Q_velocity = b Q_velocity,V3
- R = R_V3 / a^2

| a | b | Stood | Survived | Capped mean peak tilt (deg) |
|---:|---:|---:|---:|---:|
| 0.75 | 0.5 | 6/7 | 7/7 | 7.733 |
| 0.75 | 2.0 | 6/7 | 7/7 | 7.413 |
| 1.00 | 0.5 | 7/7 | 7/7 | 1.768 |
| 1.00 | 2.0 | 6/7 | 6/7 | 7.102 |
| 1.50 | 0.5 | 6/7 | 6/7 | 7.011 |
| 1.50 | 2.0 | 4/7 | 4/7 | 18.244 |

The declared ranking (standing count, then survival, then capped mean peak
tilt, then profile order) selects `dlqr_w1.00_v0.5`. The independent PD
winner was `pole_pd_s1.3_z1.1`. Both stood in 7/7 development cases
(the PD capped mean peak was 1.836 deg). The selected DLQR uses half of
V3's velocity cost and the same wrench cost. This reduced the direct
vertical rate gain from 711.725 to 589.257 N s/m and direct roll rate gain
from 9.605 to 7.534 N m s/rad. Other gains and cross-axis terms also changed.
A lower velocity cost does not prove a particular nonlinear failure mechanism.

### Fresh validation results

| Scenario | V3 | Independent body PD | Selected DLQR |
|---|---|---|---|
| Center static 6 kg | stood | stood | stood |
| Center static 8 kg | stood | stood | stood |
| 5 kg, 57 N right, 34 ms | stood | stood | stood |
| 7 kg, 50 N left, 30 ms | stood | stood | stood |
| Front 6 kg, 90 N | stood | stood | stood |
| Rear 8 kg, 85 N | below criterion | stood | below criterion |
| Left 185 N, 18 ms | fall | fall | fall |
| Right 180 N, 14 ms | fall | stood | fall |
| Forward 250 N, 18 ms | stood | stood | stood |
| Backward 310 N, 20 ms | stood | stood | fall |
| Low friction, 115 N | stood | stood | stood |
| Rear payload + low friction, 105 N | stood | fall | stood |
| **Standing** | **9/12** | **10/12** | **8/12** |
| **Survival** | **10/12** | **10/12** | **9/12** |

"Stood" = completed with no fall, rattling or stop, absolute final roll and
pitch <= 5 deg, absolute height error <= 30 mm. Below criterion is not a fall;
both LQRs in the rear 8 kg case survived but final pitch exceeded 5 deg.
Failed endpoints are not steady-state measures.

On the same seven valid, complete cases where all three stood:

| Metric (mean) | V3 | Independent body PD | Selected DLQR |
|---|---:|---:|---:|
| Peak relative tilt (deg) | 1.180 | 0.967 | 1.472 |
| Absolute final height error (mm) | 9.129 | 6.345 | 9.054 |
| Absolute final pitch error (deg) | 0.582 | 0.384 | 0.577 |
| RMS applied torque (Nm) | 5.224 | 5.231 | 5.216 |

The body PD controller remains our strongest standing baseline on this set.
The new LQR did slightly better on development tilt but worse on validation.
Equal candidate count and development cases are not equal total historical
search budget or an exhaustive parameter search. No probability estimate,
universal superiority claim, or physical-robot safety claim follows from
one simulated trial per condition.

## Noor's next assignment (work in this order)

### 1. Reproduce the benchmark and compare records

Use existing clone and vendor checkout. Do not overwrite uncommitted work.
If this is a new machine, see the top-level README for clone/setup.

```bash
cd ~/go2-lqr-research
git status
git fetch origin
git switch test/matched-dlqr-tuning
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
RUN="results/matched_dlqr_noor_$(date +%Y%m%d_%H%M%S)"
python3 -m experiments.matched_dlqr_study --output "$RUN" && \
tar -czf "${RUN}.tar.gz" "$RUN" && \
echo "${RUN}.tar.gz"
```

Expected reference: winner `dlqr_w1.00_v0.5`; 42 development and 36
validation rows; 8/12 selected DLQR, 9/12 V3 and 10/12 independent PD stood.
If the results differ, don't force the numbers: compare model SHA-256,
vendor commit, package versions, controller matrices and scenario rows.
Share the complete reproduction archive, including provenance and failures.

### 2. Create a separate branch for diagnostics (do not change the frozen design)

```bash
cd ~/go2-lqr-research
git fetch origin
git switch test/matched-dlqr-tuning
git pull --ff-only
git switch -c test/noor-matched-dlqr-diagnostics
source .venv/bin/activate
```

Implement a separate experiment module, e.g.
`experiments/matched_dlqr_failure_study.py`, with a new output directory
and a trace callback using `simulation.push_test.push`.
Read the three frozen gains from the committed
`experiments/results/2026-12-29/matched_dlqr_20261229_211812/selection.json`;
check shape, finite values and consistency with the nominal design.
Reuse `experiments.body_pd_study.configuration`, `TraceStats`,
`set_actual_friction`, `classify` and the same standing criterion.
Use the original 2 ms timestep, 2 s preparation, 0.1 s push, 12 s observation;
preserve motor torque limits, friction checks and stance-only QP formulation.

Run three controllers on these three original validation cases (9 diagnostic
runs). These are **post-validation explanations**, not new blind validation:

| Case ID | Exact conditions | Question |
|---|---|---|
| `fresh_backward_310N` | 310 N backward, 20 ms, no payload | Why did selected DLQR fall after 0.944 s while V3 and body PD stood? |
| `fresh_right_180N` | 180 N right, 14 ms, no payload | What protected independent body PD while both LQRs fell? |
| `fresh_rear_low_mu` | 105 N backward, 26 ms, 5 kg at -0.10 m, friction 0.28 | Why did body PD fall after 1.332 s but both LQRs stand? |

Optional negative-control case: `fresh_left_185N` (185 N left, 18 ms,
no payload), in which all three fell. Do not infer a universal push limit.

### 3. Analyze the traces in MATLAB and write findings

For each case, save aligned PDF/PNG figures and the reproducible MATLAB
script. Plot time from push onset, include the 0.1 s force window, and mark
fall or stop instead of padding the trace.

- Absolute and pre-push-relative roll/pitch, body height, body position, velocities.
- Foot normal contact forces, stance mask, foot slip, and zero-foot-contact interval.
- Desired and achieved wrench; allocation residual, requested and applied motor
  torques and utilization, especially near bounds.
- Identify the earliest onset of growing oscillation, loss of contact,
  sustained torque saturation, and fall; state which happen first.
- Compare all three using identical time windows. A temporal sequence is
  evidence, not proof of causation. Avoid comparing truncated failed endpoint
  height/effort as if steady-state.
- If additional state/velocity trace fields are required, add optional
  trace-only columns and regression tests; do not change the control law.

Deliver 9 traces, 9-row summary CSV, gains and provenance, MATLAB plots,
event table, and a short explanation for each case. Push a small reproducible
summary and MATLAB scripts; share full raw archives directly with Mamoun.
No retuning or LQI in this diagnostic branch. After this, agree on a new LQI
experiment and independent PD baseline together.

## Data retention and integrity

The [archive manifest](../experiments/results/2026-12-29/archive_manifest.json)
lists the source archives with SHA-256, included files, and excluded per-step
traces and binary diagnostics. The small result CSV and non-provenance JSON
files are copied unchanged; human laptop absolute paths in provenance files
are normalized to repo-relative paths. The original archives remain the
authoritative raw evidence and should be shared privately between collaborators.
They were not added as bulky Git blobs. Do not replace, edit, or regenerate
any archived result under the same dated name.
