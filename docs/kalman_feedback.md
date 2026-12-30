# First nonlinear Kalman-based DLQI feedback screen

## Question

Can the existing DLQI stabilize standing when its body-state feedback is a sensor-based estimate instead of perfect simulator body state? This is a **development screen at zero command delay**, not a new controller gain design or hardware-ready LQG system.

### Architecture

At sample k, read the simulated IMU and motor sensors and add the declared seeded noise. Starting from a zero-mean estimate:

```text
xhat_minus[k] = Ad xhat_plus[k-1] + Bd u_proxy[k-1]
xhat_plus[k]  = xhat_minus[k] + L[k](y[k] - C xhat_minus[k])
u[k]          = -Kx xhat_plus[k] - Ki xi[k]
xi[k+1]       = xi[k] + Ts E xhat_plus[k]  (only when free of constraints)
```

The exact arm uses the unchanged exact simulated state for the last two equations, but also computes and logs an unused Kalman estimate using identical measurement channels, noise and model. The estimator's predict/correct code, covariance choices, 15-state DARE design, anti-windup caps and nominal support wrench are inherited without retuning. One sensor update precedes the command; the same estimate is bound for both wrench and integral feedback. An absent or nonfinite estimate stops the estimated path rather than switching to exact truth.

The input proxy is the previous allocated wrench minus the nominal support wrench, not the actual force on the body. The unknown external disturbance and payload are not supplied to the observer. Torque clipping and imperfect contact make the proxy inaccurate. The filter does not compensate latency. The measurement rows for the joints assume the feet are fixed. If feet slide, lift or the body rotates far from the nominal heading, the linearized mapping is no longer reliable. The exact V2/V3 position feedback is relative to the four feet, whereas the observer's model assumes the nominal fixed feet; equivalence is local under those assumptions.

**Not fully sensor-only:** allocation still uses simulator point/foot geometry, the live contact Jacobian, joint bias and true stance detection. Evaluation truth is logged after computing each command. No exact body state feeds the estimated high-level law. Swing control and physical allocation have not been replaced by a hardware estimator or nominal kinematics.

## Predeclared experiment

Use a flat floor (static non-floor world geoms disabled), vendor contact and friction unchanged, initial heading zero, 2 ms sampling, 2 s settling and 12 s observation. The push, if any, lasts 0.1 s and starts after settling. Both arms share the fixed seed 42; one run per condition. For the clean condition no synthetic measurement noise is added, but the assumed filter covariances remain unchanged.

| Stage | Condition | Added mass | Push | Noise multiplier |
|---|---|---:|---|---:|
| Nominal | unloaded_clean | 0 kg | none | 0 |
| Nominal | unloaded_static | 0 kg | none | 1 |
| Nominal | unloaded_left_30N | 0 kg | 30 N left | 1 |
| Nominal | unloaded_forward_30N | 0 kg | 30 N forward | 1 |
| Payload | center_2kg_static | 2 kg | none | 1 |
| Payload | center_5kg_static | 5 kg | none | 1 |
| Payload | rear_5kg_static | 5 kg at -0.10 m | none | 1 |
| Payload | center_5kg_left_30N | 5 kg | 30 N left | 1 |

Every condition is run with exact DLQI plus shadow estimation and estimated-body DLQI. Do not change gains or noise after seeing nominal results and then describe payload runs as validation. If nominal conditions fail, diagnose and freeze any new candidate on a separate branch. Payload is exploratory model mismatch testing, not independent statistical validation.

## Nominal screening gate

All eight nominal trials must complete and meet the existing standing criterion (no fall/rattle/stop; final absolute roll and pitch at most 5 degrees and height error at most 30 mm). Additionally, every estimated nominal run must have:

- Final two seconds: mean absolute base-height error at most 10 mm, and mean absolute roll and pitch at most 2 degrees each.
- Entire 12 s post-settling interval: height-estimation RMSE at most 10 mm, and roll/pitch-estimation RMSE at most 1 degree each (all samples, not just planted samples).
- At least 95% four-contact samples and a complete post-settling observer window.

These are engineering screen choices, not limits derived from stability theory or hardware specifications. Standing and relative-tilt recovery are distinct. Foot slip, contact transitions and allocation errors are reported, not silently excluded. Passing the gate does not demonstrate general observability, robustness, arbitrary-heading performance, or hardware safety.

## Run and inspect

Use the root README's nominal commands first. If the nominal gate passes, the separate optional payload stage is:

```bash
cd ~/go2-lqr-research
git fetch origin
git switch test/kalman-feedback
git pull --ff-only
source .venv/bin/activate
RUN="results/kalman_feedback_payload_$(date +%Y%m%d_%H%M%S)"
python3 -m experiments.kalman_feedback_study --stage payload --output "$RUN"
```

The payload-only run intentionally reports the nominal gate as not evaluated. Review the results as a separate diagnostic stage.

Files in each run:

- `provenance.json`: frozen protocol, gain matrices, assumed noise, model hash and software/scene provenance.
- `summary.csv` and `nominal_gate.json`: status, observer accuracy, tracking and gate; only complete nominal matrices get a verdict.
- Each case/arm: `metrics.csv`, `response.csv` (post-step physical state and force plans), `observer.csv` (pre-step truth for evaluation, estimates, actual feedback vector, sensor measurements, previous input proxy, integral states and clipped-command flag). The observer log uses absolute sim time; response time is relative to push onset.
- `qp_failure.npz` if the allocation solver failed. Incomplete traces and status are retained; partial endpoints are not steady-state metrics.

Compare the exact and estimated arms on the same complete trials. The raw and filtered RMSE fields use corresponding truth samples; overall post-settling RMSE and four-contact-only RMSE are named separately. Noise scales are assumed, not calibrated on actual sensors.

## Tests and scope

Pure tests verify that changing simulator truth while keeping the measurements and preceding planned wrench unchanged cannot change estimated-feedback commands or integrals; exact feedback with shadow filtering is unchanged; the estimate is causal and fresh; invalid sensor samples stop; the anti-windup rules still apply; and incomplete nominal matrices cannot pass the gate. The optional ten-step MuJoCo smoke test verifies the actual planned wrench and integral update on both arms.

Then review pose traces, estimator bias, contact and slip, and control effort. Later work must establish arbitrary-heading frames, contact-aware measurement models, calibrated covariances, delay handling and sensor-based force allocation before considering supervised hardware experiments.
