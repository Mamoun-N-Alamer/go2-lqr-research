# LQR V1: delay tolerance and unknown payload

Simulation-only exploratory results, 2026-12-27. The PD gains (80, 2),
LQR Q/R, and controller force-allocation law are unchanged from the first
integration prototype. This is a stress-test extension, not final controller
tuning or a physical validation.

## Protocol

- Unitree Go2 simulator model revision: 1eb6642.
- Headless copy with noncolliding visual mesh geoms/assets removed;
  explicit inertias, contact geometry, and scene retained.
- MuJoCo 3.17.0, Python 3.12, NumPy 2.5.5, SciPy 1.17.0.
- 2 ms control/integration period; settle for 2 s, push for 0.1 s,
  observe for 4 s after push onset. Torque delay is modeled in discrete samples.
- Identical 60 N force and nominal starting joint configuration for each
  controller pair. Settled heights may differ. Controllers are unaware of the
  added payload mass and location; nominal gravity compensation is unchanged.
- Fall = base height < 0.12 m or absolute roll/pitch > 40 degrees.
  Early stops and persistent joint rattling are not successful trials.
- Tilt recovery = within 1 degree of **pre-push tilt**, not necessarily the
  desired level pose. Absolute base height error is signed relative to
  the corrected standing reference (0.28837 m).
- Minimum foot contact count is geometric detection over the run, and contact
  loss duration is time with fewer than four reported geometry contacts after
  push onset. Neither quantity is a load-bearing force measurement.
- Partial-run metrics for a fall are not comparable to completed-run averages.

## Reproduce

```bash
python3 -m simulation.lqr_robustness
python3 -m simulation.lqr_robustness --csv "experiments/raw/robustness_$(date +%Y%m%d_%H%M%S).csv"
# Optional 90-run exploratory sweep (may take several minutes)
python3 -m simulation.lqr_robustness --full --csv "experiments/raw/robustness_full_$(date +%Y%m%d_%H%M%S).csv"
```

The eight quick cases below were reproduced at the time of this report;
the optional full sweep is a tool for future evaluation, not a published result.

| Scenario (60 N) | Controller | Peak relative tilt, deg | Tilt recovery, s | Settled height error, mm | Final height error, mm | Final pitch, deg | Minimum detected contacts | Post-push contact loss, s | Outcome |
|---|---|---:|---:|---:|---:|---:|---:|---:|---|
| Left, 10 ms, unloaded | PD+gravity | 2.82 | 0.328 | -0.32 | 1.23 | -0.19 | 2 | 0.010 | Tilt recovered |
| Left, 10 ms, unloaded | LQR | 0.44 | 0.000 | -0.17 | 0.03 | 0.00 | 2 | 0.014 | Tilt recovered |
| Left, 20 ms, unloaded | PD+gravity | 40.33 | never | -0.32 | 15.68 | 10.76 | 0 | 0.248 | Fall (incomplete) |
| Left, 20 ms, unloaded | LQR | 0.51 | 0.000 | -0.17 | 0.01 | 0.00 | 2 | 0.016 | Tilt recovered |
| Left, 10 ms, +5 kg center | PD+gravity | 2.68 | 0.356 | -4.82 | -5.67 | -0.16 | 4 | 0.000 | Tilt recovered |
| Left, 10 ms, +5 kg center | LQR | 0.52 | 0.000 | -28.61 | -33.16 | 0.14 | 4 | 0.000 | Tilt recovered |
| Backward, 10 ms, +5 kg rear | PD+gravity | 2.12 | never | -5.53 | -7.00 | -2.14 | 4 | 0.000 | Tilt not recovered |
| Backward, 10 ms, +5 kg rear | LQR | 0.50 | 0.000 | -28.38 | -34.15 | -4.40 | 4 | 0.000 | Tilt recovered |

## Interpretation and next milestone

The unloaded LQR handled the sampled 20 ms delay case when the fixed-gain PD
baseline crossed its fall threshold. This is not a proof of a 20 ms theoretical
stability margin, nor a comparison against PD retuned for that delay.

With an unknown centered load, V1 LQR settled approximately 29 mm too low.
The rear load also resulted in a final pitch error around -4.4 degrees despite
the reported zero relative tilt recovery time. Strong disturbance rejection
does not imply accurate absolute posture tracking. Its smaller tilt response
may also partly depend on the lower settled height, so compare at matched
postures before drawing superiority claims.

In the nominal 10 ms sideways test, both controllers briefly had only two
detected geometric contacts. Four-foot allocation is therefore a model
limitation for both the benchmark interpretation and LQR design.

Next:
1. Prototype integral action (LQI) for vertical height and pitch/roll tracking under
   unknown static loads, with integrator bounds/anti-windup for constrained wrench.
2. Compare it against unchanged V1 and PD using the same bench and nominal pose.
3. Add contact-aware force allocation and state estimation separately.
4. Tune Q/R and experiment across a wider set of matched conditions before claims.
