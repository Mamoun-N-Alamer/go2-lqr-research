# Matched body-state PD ablation (simulation only)

The earlier controller comparison mixed two architectures: joint PD with nominal
gravity feedforward, and body-wrench LQR with exact simulated body state,
contact information, and constrained force allocation. This experiment
isolates **cross-axis feedback terms** in the latter architecture.

Use the existing V3 world-velocity policy as reference. The all-foot relative
velocity ablation was not adopted: in 12 matched, 12-second post-push cases
the world policy stood in 9 and the relative policy in 8. Relative velocity
reduced peak tilt from 2.74 to 0.81 degrees for the 220 N forward push and
3.93 to 1.09 degrees for the 300 N backward push, but newly failed the centered
5 kg, 58 N, 34 ms case. The loss of world-frame damping is a hypothesis,
not an identified cause.

Let x = [e_pose; v] be the same 12-component V3 state. In particular horizontal
position is foot-relative and horizontal velocity is world-frame, as in V3.
The desired wrench is w0 - K x. Split K into two 6-by-6 blocks Kp and Kd.
The diagonal body-PD ablation replaces each block by its diagonal, preserving
all 12 direct P and D coefficients and zeroing all other entries. It uses
exactly the same model-based gravity compensation, point, contact detection,
force allocator (stance-only corrected bounds), swing PD, delays and clipping.
It is **not** a separately optimized PD controller; the experiment measures
the effect of removing cross-axis feedback with direct terms frozen, not
the general superiority of LQR over PD. A later independent body-PD tuning
and held-out comparison would be necessary for that claim.

Compare:
- original joint PD + gravity (80, 2);
- previously tuned joint PD + gravity (60, 2);
- diagonal body-wrench PD;
- unchanged full V3 LQR.

Reuse the 12 cases of the relative-velocity screen (48 deterministic runs, one
per condition). Same 2 ms step, 2 s pre-settle, 0.1 s pulse and 12 s post-onset
window; payload remains unknown to the controller. No new tuning or held-out
claims. Gains and ideal nominal no-delay discrete radii are recorded in
gains.json. The radii are only for the linear planted model, not a stability
guarantee for the actual delayed/contact-switching simulation. Effort RMS is
reported only for complete, equal-duration runs. The usual standing-again
criterion requires completion without fall/rattle/stop, final roll and pitch
within 5 degrees of level and nominal height within 30 mm.

Run from the repository root:
```bash
RUN="results/body_pd_$(date +%Y%m%d_%H%M%S)"
python3 -m experiments.body_pd_study --output "$RUN"
tar -czf "${RUN}.tar.gz" "$RUN"
```

Add `--traces` for per-step CSVs; select `--case` and `--controller` for a single
run, optionally with `--viewer`. Never use this experiment on hardware.
