# Research correction phase — simulation only

Base commit: `848f68af994876c5fbbb8cb2b02b8dc610e8d514` on
`test/lqr-v2-tuned`. Keep that branch, Noor's V2 branch, and all archived
CSVs intact. This branch does not introduce LQI, retune LQR, or authorize
hardware operation.

## Completed: reporting and reproducibility corrections

- The original V2 study contains seven controller-stop rows: three in the
  push-limit search and four in the sweep (four distinct conditions).
  The archived report and generator now say this explicitly. SLSQP's
  line-search error is not a proof that the QP has no feasible point.
- The delay and robustness reports explicitly identify the pre-push-relative
  tilt metric. Relative recovery is distinct from endpoint nominal posture
  recovery, and both are distinct from planted standing.
- The old 90-case CSV has no version provenance. Do not reconstruct missing
  metadata; future diagnostic runs record full repository and vendor commits,
  worktree status, Python and package versions, the scene and nominal robot
  XML paths and SHA-256 hashes. This is not a complete hash of all vendor assets.
- The yaw displacement uses the smallest angular difference across +/- pi.
  Direction-specific torque utilization is used for commanded/clipped torque;
  V2 separately records clipping of lifted-leg PD commands. Existing symmetric
  hardware-model limits make the directional normalization equivalent to the
  previous magnitude calculation in nominal cases.
- Contact-loss duration means fewer than four detected foot contacts. New
  fields distinguish cumulative zero-foot-contact time, the longest contiguous
  zero-foot-contact interval, and non-foot world contact observed in the trace.
  Zero foot contact by itself is not proof of free flight.

## Stage 1: nine diagnostic reproductions

Run the unchanged force controllers on prior outcomes of interest, not an
independent new validation set.

| Case | Profile | Reason |
| --- | --- | --- |
| Centered 5 kg, 32 ms, 60 N | V3 | Previous pass |
| Centered 5 kg, 34 ms, 60 N | V3 | Previous fall |
| Centered 5 kg, 38 ms, 60 N | V3 | Previous solver stop |
| Combined low friction | V3 | Previous solver stop |
| Front 7 kg | V3 | Pitch bias |
| Forward 240 N at 22 ms | V3 and original V2 | Previous contrasting outcomes |
| Backward 580 N and forward 480 N, 0 ms | Original V2 | Historical large-displacement cases |

The QP failure exception preserves the original stop behavior. The script
copies the actual H, b, C, limit, initial and returned candidate, active stance,
desired wrench, kinematics, torque bounds, and state at the failed command into
an NPZ file (no pickle). Each diagnostic trace includes base pose, feet XY,
foot normal-force magnitudes, other world contacts, requested torques and
delayed applied torques, plus the planned force vectors and wrench for LQR.
Do not confuse the pre-delay planned forces with the actual post-delay
MuJoCo contact forces. Contact data are from the most recent dynamics
evaluation; qpos is recorded after integration. The trial status distinguishes
a fall, optimizer stop, invalid friction protocol and success.

The historical standing-again criterion remains unchanged: no fall, rattling
or stop, final roll/pitch within 5 degrees and absolute height error within
30 mm. Report translation, slip and zero-contact intervals alongside it.
Do not choose a slip or zero-contact acceptance threshold after seeing results;
agree a separate planted-standing criterion with the supervisor before
rerunning an independent comparison. This preserves the intended task of
recovering posture even if the feet move.

## Stage 2: offline QP replay (no live solver replacement)

Replay the captured constrained problems with SciPy HiGHS linear-program
feasibility (unrestricted signed force variables). A verified feasible point
disproves an assertion of infeasibility. Replay SLSQP from that feasible
point; optionally evaluate OSQP 1.x, reporting its status, objective and
constraint residual. Do not accept a candidate solely because the solver
reports success. An infeasibility status is not equivalent to a line-search
stop, and a feasible allocation can still have a large wrench tracking error.

Neither allocator has been switched to OSQP or warm-started differently.
After inspecting actual captures, compare the same QPs with success status,
residuals, wrench error and objective, then design and independently test a
warm-start and fallback strategy. Time-budget and contact-change tests are
required before adopting any replacement solver.

## Stage 3: delayed-wrench analysis

`models.delay_audit` uses the checked-in discrete planted-wrench A and B.
All three gain configurations first cross spectral radius one at 12 ms on the
2 ms grid. Original and vertical-only: rho = 1.001834; all-force tuned:
rho = 1.007624. This is an ideal delayed body-wrench model (no joint damping,
compliant contacts, force allocation, clipping or switching), whereas the
nonlinear benchmark delays the applied joint torque. The previous V3
32 ms pass is a finite-horizon observation, not a stability proof.

Investigation still required: derive projected joint damping consistently,
identify the local closed-loop MuJoCo response including torque allocation
and actual delay placement, test small perturbations around the actual
settled equilibrium for longer periods, and compare these predictions to
the paired simulation trajectories. Avoid explaining the gap solely by
damping without evidence.

## Subsequent stages (not implemented in this correction)

- Foot reference: compare all-foot versus a continuous stance-based reference,
  and world-relative damping versus derivative-consistent relative velocity.
  Naively changing the contact centroid can jump when the support set changes.
  Specify no-contact fallback, orientation/rate frame consistency and switching
  behavior. Test as separate variants, never silently alter the frozen V3.
- Weighting: Riccati input cost and allocation tracking weights are different
  objectives; change separately and document both.
- Fair comparison: preserve joint PD baseline and add body-state PD with the
  same state information, contacts, limits and allocator. Predeclare tuning
  and held-out protocols.
- Investigate LQI with anti-windup for unknown payload moments and height only
  after these corrections. Include estimator/noise/contact-delay experiments
  and a reviewed safety plan before hardware work.
- Validate the MATLAB model implementation rather than asserting validation
  from the exported JSON alone.

## Run the first diagnostic phase

```bash
cd ~/go2-lqr-research
git fetch origin
git switch test/research-corrections
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
mkdir -p results
RUN="results/research_diagnostics_$(date +%Y%m%d_%H%M%S)"
python3 -m models.delay_audit --csv "${RUN}_delay.csv"
python3 -m experiments.research_diagnostics --output "$RUN"
python3 -m experiments.qp_replay "$RUN" --json "$RUN/qp_replay_scipy.json"
```

For the optional offline OSQP comparison, install it in the simulation venv
(or use a separate analysis venv with NumPy and SciPy); package version is
recorded when replayed. This does not change either online allocator.

```bash
python3 -m pip install 'osqp>=1,<2'
python3 -m experiments.qp_replay "$RUN" --osqp --json "$RUN/qp_replay_osqp.json"
```

The trace folder is intended for private team review until the raw results
are checked. Package it and the ideal delay CSV together:

```bash
tar -czf "${RUN}.tar.gz" "$RUN" "${RUN}_delay.csv"
```

No full Go2 reruns were executed when this code was prepared; local checks
covered the capture/replay math, actual toy-scene contact forces, wrapped
yaw, trace timing, unchanged profile definitions and nominal delay model.

## Paired stance-motor constraint correction

The contact allocator originally includes torque bounds for all twelve
motors even after removing the lifted feet's force variables. For a
lifted leg whose joint columns in the active contact Jacobian are zero,
an out-of-range bias torque can make a zero-row inequality impossible.
This is a formulation issue; a different solver cannot make that
inequality feasible. The stance-only option retains the unilateral
contact/friction pyramid and the stance-leg motor torque inequalities,
checks that the omitted joint columns are zero (up to 1e-10), and leaves
the existing swing PD and final clipping of all twelve commands in place.
It does not relax motor limits or change gains, the force cost, or SLSQP.
It does not guarantee feasibility for the stance-leg constraints or
stability after a contact transition. The baseline remains the default.

Compare the nine original diagnostic jobs against the opt-in option
(eighteen total, same scenario and controller gains in each pair).
Corrected runs carry the suffix `_stance_bounds` in the summary and
directory names. Compare actual standing status, stops, contact and
torque traces, and any newly captured infeasible QPs; do not interpret
removal of a solver stop alone as successful recovery.

```bash
cd ~/go2-lqr-research
git fetch origin
git switch test/research-corrections
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
mkdir -p results
RUN="results/stance_bounds_comparison_$(date +%Y%m%d_%H%M%S)"
python3 -m experiments.research_diagnostics --stance-bounds-comparison --output "$RUN"
python3 -m experiments.qp_replay "$RUN" --osqp --json "$RUN/qp_replay_osqp.json"
tar -czf "${RUN}.tar.gz" "$RUN"
```

The optional replay command requires OSQP (see earlier install command).
New synthetic tests exercise the impossible lifted-leg constraint,
unchanged four-contact result, coupling guard, genuinely infeasible
stance constraint, zero-contact case, and opt-in behavior. Full Go2
paired simulation validation remains pending. Do not deploy on hardware.

## Delay discrepancy: projected damping and long-window response

After validating the stance-motor constraint variant separately, the next
study holds its V3 gain and allocator fixed. The ideal unloaded
planted-wrench model omits physical joint viscous damping. With the
nominal planted motion map N, diagonal simulator DOF damping d, and
reduced inertia M, the additional acceleration/velocity block is
`-solve(M, N.T @ diag(d) @ N)`. This follows from projecting viscous
generalized forces through N; it does not add derivative feedback or
retune K. The nominal undamped K is used on both discretized plants.
This model comparison isolates one missing term, not the full
torque-delay dynamics: contact compliance, slip, delayed bias and
Jacobian, contact switches and saturation remain omitted.

The companion MuJoCo screen runs each pair at the same deterministic
initial state, load, lateral disturbance timing and delay. Each 0 N run
is matched to a 2 N / 0.1 s pulse; the 12 s post-onset window checks longer
behavior than the original 4 s benchmark. The payloads are 0 and centered
5 kg and delays are 0, 10, 12, 16, 24, 32 and 34 ms. Two additional
60 N loaded cases revisit the 32/34 ms boundary. Total: 30 runs.
The matched unforced trace removes common settling drift from the
measured pulse response. Only complete paired windows report a
last-two-second RMS; early termination is never extrapolated. A lateral
pulse tests one direction, not every mode, and the finite observation
does not prove asymptotic stability.

```bash
cd ~/go2-lqr-research
git fetch origin
git switch test/research-corrections
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
mkdir -p results
RUN="results/delay_response_$(date +%Y%m%d_%H%M%S)"
python3 -m models.delay_damping_audit --output "${RUN}_damping"
python3 -m experiments.delay_response_study --output "$RUN"
tar -czf "${RUN}.tar.gz" "$RUN" "${RUN}_damping"
```

The synthetic regression tests check projection power, block placement,
zero damping, exact matched-time comparison and treatment of incomplete
traces. Both new studies require the actual Go2 simulator assets to
produce results; no hardware use is approved.

## Local torque-delay tangent and disturbance-amplitude screen

The ideal body-wrench model is a different system from MuJoCo with delayed
joint commands. To inspect the latter, freeze the V3 candidate gain and
stance-only allocator and settle the actual unmodified vendor scene for
14 s, at 0 and 34 ms with 0 and centered 5 kg payload. For this diagnostic,
the 36-state tangent comprises the 18 generalized position perturbations
(3 translational, 3 rotational and 12 joint) and 18 generalized velocity
perturbations. The plant input is the 12 applied motor torques. Numerical
central differences of the actual single-step simulation give A and B;
central differences of the existing clipped torque policy at the same
reference give C = d(command)/d(state). For d=0 analyze A+B C; for d>0
augment the state with a shift register of d past 12-vector commands.
Do not replace the actual controller's reference with the settled pose.
The nominal K and physical model remain unchanged.

This is a local numerical tangent, not a proof of stability. The snapshot
is only approximately settled; the saved pose/velocity drift and
command-applied gap show how close it is. Quaternion increments are
computed in tangent coordinates; warmstart is copied, not differentiated
as an independent state. The analysis assumes no motor activation state
and is restricted to four-contact interior motor operating points.
Check sensitivity at three epsilons, one-sided asymmetry and changes to
contact pairs or solver constraint states. A nonsmooth regime or solver
history can invalidate a unique linearization. The saved DOF friction-loss
and damping parameters help distinguish physical dry friction from viscous
damping. Near-unit roots may include translation invariance; the code
reports raw radii and counts (tolerance 1e-4) rather than a binary stability
claim.

The complementary amplitude screen uses the same 12 s push experiment as
the preceding phase, with centered 5 kg payload, 32 and 34 ms delays,
and lateral 10, 20, 30, 40, 50 and 60 N pulses. The two 60 N conditions
are repeated for reproducibility. These 12 deterministic runs provide
a coarse disturbance-response screen, not a guaranteed maximum allowable
push or a monotone stability boundary.

```bash
cd ~/go2-lqr-research
git fetch origin
git switch test/research-corrections
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
mkdir -p results
RUN="results/torque_delay_audit_$(date +%Y%m%d_%H%M%S)"
OPENBLAS_NUM_THREADS=1 python3 -m models.local_torque_delay_audit --output "$RUN"
python3 -m experiments.delay_response_study --amplitude-screen --output "${RUN}_amplitude"
tar -czf "${RUN}.tar.gz" "$RUN" "${RUN}_amplitude"
```

Tests exercise zero/one/two-step delay buffers, quaternion tangent versus
raw coordinate subtraction, and a real MuJoCo one-DOF double integrator
with known plant and command derivatives. The Go2 operating point audit
and disturbance sweep must be run against the vendor assets before
interpreting their results. No hardware use is approved.
