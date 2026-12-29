# Equal candidate-count DLQR versus independent body PD

## Question

The independent pole-placement PD stood in 12/12 of the previous validation
cases; frozen V3 LQR stood in 10/12. That comparison was not equal in recent
tuning effort. Now give DLQR six fixed candidates on the same seven
development cases, with the exact same ranking. This matches candidate
count and conditions, not the entire historical search budget or search space.

Use the same nominal full 12-state/6-input ZOH-discretized planted model
and 2 ms command period. Preserve the V3 body state, world horizontal
velocity, feet-relative horizontal position, nominal gravity, stance-only
force constraints, swing control, torque clipping and simulated disturbances.
No feedback or allocator changes.

## Six predeclared weights

Beginning at the V3 balance (wrench scale [30,30,120,5,5,5]), vary global
wrench scale by 0.75, 1.0 or 1.5, and the cost on all six velocity states by
0.5 or 2.0. Pose weights stay fixed. All weights are strictly positive.
If the respective factors are a and b:

- Q_pose = Q_pose,V3
- Q_velocity = b Q_velocity,V3
- R = R_V3 / a^2

A larger a makes the desired wrench cheaper in the Riccati cost, not the
force allocator; a larger b increases the penalty on body velocities.
These settings need not improve delay stability. Compute all six full
6-by-12 gains via DARE, record Q/R and the nominal no-delay spectral radii,
and abort if a nominal design is invalid or unstable.

## Protocol

1. Run 6 x 7 = 42 development trials (the seven cases from the pole-PD
   study). Rank by standing count, then survival count, then lowest average
   peak relative tilt, assigning 40 degrees to each non-standing trial
   (same ranking as the independent PD study).
2. Freeze the selected DLQR gain and write selection.json before validation.
   Reuse the recorded independent PD design (frequency factor 1.3,
   damping ratio 1.1); regenerate on the unchanged nominal model, not
   on the payload or friction-mismatched plant. Keep V3 as historical reference.
3. Run 12 fresh, predeclared scenarios x 3 controllers (36 trials).
   These new conditions are separate from the two preceding development
   and validation sets. Report standing and survival counts separately.
   Standing requires no fall/rattling/stop, final roll/pitch within 5 degrees
   and absolute height error within 30 mm. Keep the existing 2 s preparation,
   0.1 s push and 12 s observation. Friction verification is mandatory.
4. Compare peak tilt, absolute final height and pitch error and RMS torque
   only on the shared valid, complete standing cases; keep the selection
   and every failure. No retuning from these outcomes.

## Reproduction

Use the existing pinned Unitree simulator checkout and virtual environment,
with no real robot connected. Run from the repository root:

```bash
source .venv/bin/activate
python3 -m unittest discover -s tests -v
RUN="results/matched_dlqr_$(date +%Y%m%d_%H%M%S)"
python3 -m experiments.matched_dlqr_study --output "$RUN"
tar -czf "${RUN}.tar.gz" "$RUN"
echo "${RUN}.tar.gz"
```

Archive gains.json, provenance.json, development.csv, selection.json,
validation.csv, matched_metrics.json and any captured QP failures. A
failed setup/friction check invalidates the affected comparison, not the
controller. Do not edit prior results or replace the historical branches.

Simulation only; one trial per condition, not a claim of probability,
hardware suitability, optimality across nonlinear constraints, or a
universally superior controller.
