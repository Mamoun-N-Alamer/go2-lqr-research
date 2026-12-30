# Go2 research checkpoint — 30 December 2026

Mamoun Al Amer and Noor Habash · German Jordanian University

**Status:** simulation research, not hardware-ready. This is an interim report
and reproducible study protocol; the nonlinear DLQI and shadow-observer runs
are pending. Earlier branches and frozen comparisons are unchanged.

## Research objective and progression

Investigate standing posture recovery of a quadruped after disturbances and
under unknown loads, with special attention to control delay, contact
constraints, and the availability of state measurements.

1. Joint PD plus nominal gravity support: inexpensive local joint-level
   feedback; repeatable disturbance benchmark.
2. Standing model: 12 states (position, small attitude, linear velocity,
   angular velocity) and six wrench inputs; rigid versus planted-feet models.
   A nominal frozen linearization is exported for MATLAB and Python.
3. V1: body-wrench DLQR, contact-force allocation, torque limits.
4. V2: foot-relative horizontal position and active stance contacts. The goal is
   to stand above the feet instead of returning to an arbitrary floor position.
5. V3: selectively relax the vertical wrench penalty; improve height stiffness
   while keeping the other input weights. Compare joint PD, matched body PD,
   and LQR under delays, disturbances and loads.
6. Noor's integral extension: add three integral errors with Ki = Kp/Ti;
   selected Ti = 1 s for V3. This is not LQI. Eight static-load cases and
   55 push conditions, followed by stronger pushes, showed the benefit of
   integrators for load tracking and the need to check push recovery separately.
   See [Noor's protocol and results](integral_action_plan.md).
7. This branch: true discrete LQI and a linear Kalman filter. First establish
   linear behavior, then test the nonlinear plant and sensor-based estimates.
   Do not change an earlier gain to improve a result after seeing these tests.

Earlier evidence: the original joint PD and V1 LQR measured peak tilt 2.823°
and 0.436° for the nominal 60 N lateral push at 10 ms delay, respectively.
The original LQR still sagged about 33 mm under an unknown 5 kg load; later V3
reduced the sag, but an integral action is needed for constant load tracking.
These are particular simulation conditions, not universal superiority
or hardware results. See prior comparison data and the integral study.

## DLQI mathematical design

Let x = [delta p, small rotation, delta v, delta omega] (12x1) at the nominal
standing point, u = wrench deviation (6x1), and E select z, roll and pitch.

    x[k+1] = Ad x[k] + Bd u[k]
    xi[k+1] = xi[k] + Ts E x[k]
    xa = [x; xi]           (15x1)
    Aa = [[Ad, 0], [Ts E, I]]
    Ba = [[Bd], [0]]
    u = -Kx x - Ki xi

Here xi integrates actual minus desired, so the minus sign is consistent.
Ts = 0.002 s; Kx is 6x12 and Ki is 6x3. Solve the discrete Riccati equation
for (Aa, Ba, Qa, R) using the V3 state and wrench scales; the integral
scales are [0.02 m*s, 0.05 rad*s, 0.05 rad*s]. These design choices are
fixed before nonlinear runs and not claimed optimal over physical scenarios.
The cross-axis integral gains are retained. The simulated controller adds
nominal support wrench, allocates constrained contact forces with the same
V3 allocator, and uses conditional integration: freeze if fewer than four
feet support, allocation first encounters constraints, or a command clips.
Limit the full integral-wrench vector by ray projection to component maxima
[30, 30, 120 N, 15, 15, 5 N*m]. This is heuristic anti-windup; it is not
a proof of stability under saturation, delays, or changing contacts.

## Kalman filter and observability

The output is y = Cx + v. Six IMU-like channels (roll, pitch, yaw,
world angular velocity) and 24 motor channels (12 angle deviations,
12 angular velocities) follow the planted-feet kinematic model.
The archived model has rank 10/12 for IMU alone and 12/12 with joint
measurements; these are local structural ranks, not hardware
observability guarantees. The fixed-contact assumption is essential.

    xhat_minus = Ad xhat + Bd u
    Pminus = Ad P Ad' + W
    L = Pminus C' (C Pminus C' + V)^(-1)
    xhat = xhat_minus + L (y - C xhat_minus)

The code uses a Joseph covariance update and Cholesky solves, with no
truth initialization or true disturbance input. W and V are assumed
covariances, not calibrated sensor specifications. Their standard deviations
are recorded in controllers/standing_kalman.py.
The ideal linear plant uses seeded synthetic noise, and a closed-loop
estimated-state run is included; in nonlinear MuJoCo the observer initially
runs in shadow mode only and cannot affect commands. It reads named IMU
and motor sensors, transforms gyro to world axes, subtracts nominal motor
angles, and uses the previous allocated wrench deviation as a proxy for
actual applied wrench. Ground truth is used solely for error scoring.
This is not an operational hardware estimator or validated nonlinear LQG.
Slip, model mismatch, IMU drift and bias, acceleration and contact transitions,
initial heading, and delay handling need future work.

## Measured today: ideal linear model only

Constant unknown wrench equivalent to 5 kg and a -0.10 m rear offset
(-49.05 N in z, -4.905 N*m in pitch), plus a 60 N lateral 0.1 s pulse at
2 s. Nominal plant matrices are unchanged: added mass/inertia and contact
dynamics are NOT represented here. The final 2 s of a 12 s run are averaged.

| Feedback | Height error (mm) | Pitch error (deg) |
| --- | ---: | ---: |
| V3 DLQR, exact state | -8.0751 | -2.9251 |
| DLQI, exact state | -0.0002 | -0.0001 |
| DLQI, Kalman estimated state | -0.0484 | -0.0345 |

Estimated-state trial late-window pitch RMSE: 0.0359 deg versus
0.2846 deg for raw noisy pitch; z-estimation RMSE 0.0601 mm.
The undelayed linear closed-loop spectral radii are 0.982814 (V3)
and 0.997993 (augmented DLQI); both below one, DLQI has slower integral modes.
The full model export SHA-256, gain matrices and metrics are in
[summary.json](../experiments/results/2026-12-30/dlqi_kalman_linear/summary.json).
These figures are idealized simulations and not predictions of sensor
precision on the real robot.

## Nonlinear protocol (results pending)

Nine declared cases, three controllers (V3, Noor's V3+I, DLQI),
27 runs. 2 s settling and 12 s observation; each push is a
0.1 s horizontal force on the trunk. The initial heading stays zero.
Static vendor obstacles are disabled/hidden without editing the vendor
files; ground contact and joint friction remain as vendor. One trial per
condition. Preserve all failure cases. For zero-delay DLQI trials only,
record shadow observer estimates and compare with exact body-state values,
including four-contact-only RMSE. No delay compensation or gyro bias
model is claimed. Report final height/pitch errors only for completed runs;
use standing-again and survival separately, and show roll/height time series
rather than interpreting a pass count as reliability.

    python3 -m experiments.lqi_kalman_linear --output results/linear_new
    python3 -m experiments.lqi_kalman_study --output results/mujoco_new
    python3 -m experiments.lqi_kalman_study --show dlqi --case rear_static

## Fifteen-minute video plan

| Time | Presenter | Material |
|---|---|---|
| 0:00–1:30 | Mamoun | Research objective, Go2 and why stable standing matters |
| 1:30–4:00 | Noor | Physical model, gravity support, PD and state-space model |
| 4:00–7:00 | Mamoun | V1/V2/V3, foot-relative stance, MuJoCo demos and plots |
| 7:00–10:00 | Noor | Unknown load offset, integral action, DLQI design and comparison |
| 10:00–12:00 | Mamoun | Observability, Kalman estimates vs simulated truth, limitations |
| 12:00–15:00 | Both | University applications, future study, equipment and supervision request |

Use actual measured traces, with the distinction between exact-state nonlinear
simulation, ideal linear output feedback and future hardware. Show a successful
case and a failure, not only best cases.

## Why acquire or support Go2 at GJU?

Potential university applications, subject to equipment access and supervisor
approval: control systems labs (PD, LQR, LQI, estimation), mechatronics labs
(sensing, motor actuation, dynamics), robotics and machine intelligence
projects (perception, localization and eventually autonomous navigation),
supervised inspection/mapping demonstrations, and student capstone platforms.
The current project investigates standing only; these applications are
opportunities, not capabilities demonstrated by our controller.

Request a supervised research platform, controlled test space, access to
telemetry, and faculty support. Build a reproducible workflow and shared
experimental datasets useful to future student teams.

## Future research and paper

1. Complete today's nonlinear comparison and quantify estimator errors.
2. Correct/reference heading frames at arbitrary yaw; separate floor/obstacle
   cases, test contact slip and joint friction sensitivity.
3. Develop delay-aware feedback and contact-aware estimation, measure IMU
   noise/bias, confirm real telemetry conventions, time synchronization and
   actuator dynamics.
4. Freeze candidates and validate independent randomized cases; tune baselines
   fairly and publish metrics, traces and provenance.
5. Prepare IEEE-style paper: related work, modeling, controller synthesis,
   observer, study protocol, results, limitations, next steps. Collect and
   verify literature before claiming novelty.
6. Only with university and supervisor approval: read-only hardware logging,
   model calibration and supervised hardware commissioning with safety
   procedures before any controller deployment.

Current evidence is insufficient to conclude either PD or LQR always wins.
LQI is not a universal cure for delay or slipping, and the Kalman filter
will not create unavailable sensor information when its assumptions fail.
