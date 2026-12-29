# Phase 3: axis-selective LQR tuning with PD references

Simulation-only candidate screen, not approved for physical deployment.

## Motivation

The previous quick comparison showed that all-force tuning reduced the final
centered-load height error from -33.04 mm to -8.73 mm in the 60 N push case,
but the tuned V2 fell in the 30 ms centered-load case where the original V2
survived. The goal is to test whether selective vertical gain tuning retains
the height benefit without unnecessarily increasing horizontal feedback gains.
The failure mechanism has not been isolated: vertical feedback, coupled
dynamics, contact transitions and delay may all contribute.

## Fixed profiles

| Controller | PD gains (Kp, Kd) | Riccati force scales (x, y, z) |
| --- | --- | --- |
| pd_original | 80, 2 | not applicable |
| pd_tuned | 60, 2 | not applicable |
| v2_original | not applicable | 1, 1, 1 |
| v2_all_tuned | not applicable | 4, 4, 4 |
| v2_vertical_tuned | not applicable | 1, 1, 4 |

Both PD profiles use nominal gravity compensation. LQR profiles keep the same
V2 controller architecture (contact-aware and foot-relative), nominal gravity
wrench, allocator, moment weights, state weights and lifted-leg gains.
The input scale convention is R_ii = 1/s_i^2. Multiplying the Fz scale by four
divides its R entry by sixteen; it does not multiply commanded force by four.
The full coupled Riccati problem is solved again. Only the input weight changes,
not the allocator's vertical-weight option or the controller's mass estimate.

## Protocol (80 trials)

All 10 cases from the preceding quick screen are repeated, with six additional
centered 5 kg, 60 N lateral push cases at 16, 20, 22, 24, 26 and 28 ms.
Including the previous 10 and 30 ms cases gives an eight-point loaded delay
sweep. No-load strong pushes and static loads are retained as guardrails.
Each of the 16 conditions is run once for all five profiles with the same
initial pose, payload, 2 ms integration step, assumed torque-command delay,
0.1 s push and 4 s post-onset observation window.

```bash
cd ~/go2-lqr-research
git fetch origin
git switch test/lqr-v2-tuned
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
mkdir -p results
python3 -m experiments.lqr_v2_axis_study --csv "results/lqr_v2_axis_$(date +%Y%m%d_%H%M%S).csv"
```

The CSV records all measured metrics, exact scale factors, PD gains and
version metadata. Failed or interrupted observations are not successful
tracking measurements. The final console matrix prints standing/survival as
1/0 for each tested delay. Do not infer a continuous delay margin from the
matrix: passes and failures can be nonmonotonic.

## Interpretation

Standing again is the existing endpoint criterion: no fall, rattling, or
controller stop, final absolute roll and pitch at most 5 degrees and absolute
height error at most 30 mm. Survived is less stringent. Relative tilt recovery
uses the 1 degree pre-push-relative band and is distinct from absolute posture.
For static load cases the nominal push onset is only a timing reference.

Among completed matched cases, compare height/pitch error, peak tilt, effort,
foot slip, body shift and contact loss. Do not treat displacement across the
floor as failure by itself: the research objective is upright standing, not
world-frame position regulation. The height error of a fall is only the last
observed height, not a steady-state value. The PD torque-saturation metric and
LQR optimizer diagnostics are not identical; retain raw diagnostics and
compare common quantities separately.

The two PD references let us compare both baseline and previously tuned joint
control against the three V2 candidates, not claim that either family has been
globally optimized. Because the previous quick results motivated this screen,
these are development cases rather than independent validation. Review the
full paired results with Noor, then freeze a candidate and validate it on
independent loads, delays and disturbances. No hardware approval, probability
estimate, or general superiority follows from this small deterministic screen.
