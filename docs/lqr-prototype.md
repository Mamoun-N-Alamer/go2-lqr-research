# First closed-loop Go2 LQR prototype

Simulation only, 2026-12-27. An integration branch combines Noor's standing
model and PD baseline, keeping their original branches and main unchanged.
This is not an estimator or a physical robot controller.

## Pipeline

1. The feet-fixed model is discretized at 2 ms (500 Hz).
2. Solve the discrete Riccati equation with Noor's illustrative Q/R scales.
3. Read the simulated position of body-fixed point p (nominal CoM), RPY,
   world linear velocity at p and world angular velocity. Form the 12-state
   deviation vector. These are perfect simulator states, not an IMU estimator.
4. Request wrench w = [0,0,mg,0,0,0] - K x about current p.
5. Compute the current foot positions and joint contact Jacobian.
6. Allocate four force vectors by minimizing weighted wrench error plus
   1e-4 times squared force deviation from nominal support. Enforce unilateral
   normal forces, |fx|+|fy| <= mu*fz (conservative friction pyramid), and
   the joint torque bounds via tau = h_j - J_j^T f.
7. Apply only motor torques (never the desired foot forces directly).
   MuJoCo calculates the actual compliant contact forces. An optional delay
   queues torques in the same way as the PD test bench.

The unconstrained analytic solution is accepted if feasible. Otherwise SLSQP
solves the constrained allocation; failure is reported and the experiment stops.
No real-time solver deadline or hardware safety guarantee is implied.

## Run

With the existing project environment and Unitree checkout, from the repo root:

```bash
source .venv/bin/activate
python3 -m unittest discover -s tests -v
# Stand for six simulated seconds
python3 -m simulation.lqr_standing --viewer
# Standard 60 N, 100 ms disturbance after 2 s
python3 -m simulation.lqr_standing --viewer --force 60 --direction left --slow 3
# Repeat with 10 ms of torque delay
python3 -m simulation.lqr_standing --viewer --force 60 --direction left --delay-ms 10 --slow 3
# Headless, matched-condition comparison
python3 -m simulation.lqr_compare
```

Close the viewer after the test to see the metrics. Do not send these commands to
a physical robot. The vendor checkout must be in the project root for the standing
model; GO2_SCENE can override the scene only.

## Initial verification

A headless test copy of Unitree's Go2 model at commit 1eb6642 removed only
noncolliding visual mesh geoms/assets so no meshes had to be downloaded.
The explicit inertias, joint settings, collision geometry and scene were retained.
The original standing-model analysis and all 38 combined unit/integration tests
passed using MuJoCo 3.17.0, Python 3.12, NumPy 2.5.5, SciPy 1.17.0.
Repeat with the complete official asset checkout and your own environment.

60 N push, no payload, initial home pose, 2 s settling, 4 s observation.
Peak tilt is relative to the pre-push attitude. Both therefore start from their
own settled pose: pre-push base height was 0.28805 m (PD+gravity), 0.28820 m (LQR).
Results are preliminary, not evidence of superiority across all disturbances.

| Direction | Delay ms | PD+gravity peak deg | LQR peak deg | LQR min foot contacts |
|---|---:|---:|---:|---:|
| Left | 0 | 2.633 | 0.390 | 3 |
| Left | 10 | 2.823 | 0.436 | 2 |
| Forward | 0 | 1.671 | 0.359 | 2 |
| Forward | 10 | 1.803 | 0.381 | 2 |
| Backward | 0 | 1.944 | 0.332 | 2 |
| Backward | 10 | 2.114 | 0.359 | 2 |

No run fell or had persistent rattling in these cases. All LQR tilt deviations
stayed within the 1-degree band (recovery metric 0, not instantaneous recovery
of all states). Control effort differed by case: the delayed left LQR consumed
661 vs PD 614 (Nm)^2 s; for forward delayed LQR consumed 614 vs PD 691.
The first standing check without a push remained supported by all four contacts.

Critical limitations:
- During pushes fewer than four foot-floor contacts were detected. The allocator
  assumes all four feet can carry forces, so transient loss of contact is an
  important model violation. Contact count is geometric, not a load estimator.
  Add contact-aware allocation and feedback that restores lifted feet before
  claiming robust operation.
- Constraints are on requested forces/torques, not actual contact forces. With
  delay, a constrained request is computed at an earlier pose.
- LQR uses ideal simulator state, not sensors or an estimator. The original
  body-wrench model assumes small motion without slip, damping, or compliance.
- No gain tuning, added payload robustness claims, real-time timing validation,
  full-model viewer run, or physical hardware tests have been performed.
- For research, sweep disturbances and delay, add matched-height comparisons,
  plot full trajectories and account for loss of contact. Do not claim novelty.

## Robustness benchmark extension (2026-12-27)

Run `python3 -m simulation.lqr_robustness` for four matched scenario pairs
(unloaded 10 ms, unloaded 20 ms, unknown centered payload, unknown rear payload).
Use `--csv` to save full metrics and `--full` for an optional wider exploratory
sweep. See [results and protocol](../experiments/lqr_robustness_results.md).

The shared bench now reports contact count/loss for both controllers, absolute
nominal-height error, final roll/pitch, and incomplete-run status. Controller
gains and allocation law were not changed. The new results show steady-state
height/pitch error under unknown loads, motivating an LQI prototype.
