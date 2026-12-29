# Independently designed body-wrench PD

The previous 48-run ablation (commit 867300e) found that diagonal body PD and
full V3 LQR stood and survived in the same 9 of 12 conditions; the original
and tuned joint PD stood in 4 and 5 respectively. Across the nine common
standing cases, mean relative peak tilt was 1.649 degrees for diagonal PD and
1.514 degrees for full LQR. Matched casewise RMS joint torque differed by
+0.069% (full LQR relative to diagonal PD). These are descriptive results,
not statistical reliability estimates. The diagonal gains were inherited
from LQR, so an independent design is still needed.

## Independent design

Each nominal continuous single-axis model retains only its two matching
pose/velocity states and one wrench component. Target continuous roots solve
s^2 + 2*zeta*omega*s + omega^2 = 0. Map them to z = exp(s*dt), apply ZOH to
the isolated two-state plant, then use discrete pole placement for its two
feedback gains. No Riccati gain is used in this design. Full nominal coupled
spectral radii are recorded, but these are not delay/contact stability proofs.

Fixed base natural frequencies are [10,10,18,28,14,14] rad/s in x,y,z,roll,
pitch,yaw. Six candidates multiply all frequencies by 0.7, 1.0 or 1.3 and
choose damping ratio 0.8 or 1.1. These are engineering choices, not optimized
global values or hardware safety settings. The same body feedback, nominal
weight, stance-only allocator, swing law and clipping as V3 are used.

## Protocol

- Tune six pole-PD candidates on seven previously seen cases (42 runs).
- Select by maximum standing count, then maximum survival count, then
  minimum mean peak tilt (40 degrees penalty for any non-standing run),
  finally the declared profile order.
- Save the selected gain and scores before any validation outcomes.
- Compare that frozen gain with tuned joint PD, inherited-diagonal PD and
  full V3 LQR on 12 predeclared different cases (48 runs). Conditions vary
  payload, delay, push direction and friction; the controller does not receive
  the changed payload or friction. Actual friction is checked from contacts.
  Invalid protocol rows are identified; don't interpret them as controller
  failures. No tuning after validation. This screen is independent of the new
  PD candidate selection, not blinded or statistically independent research.
- Same 2 ms sampling, 2 s preparation, 0.1 s push, 12 s post-onset window and
  historical standing criterion as the last ablation. RMS torque only for
  equal-duration complete runs.

Run at repository root:
```bash
RUN="results/body_pd_poles_$(date +%Y%m%d_%H%M%S)"
python3 -m experiments.body_pd_pole_study --output "$RUN"
tar -czf "${RUN}.tar.gz" "$RUN"
```

Simulation only. No real-world robot operation is authorized.
