# Experimental foot-relative velocity study

Simulation only; derived from frozen V3 at `ed60e42` with the opt-in
stance-only torque-bound correction. Existing controllers and gains are unchanged.
Do not deploy this candidate on hardware.

## Why test this?

The V2/V3 horizontal position error is relative to the arithmetic mean of all
four feet, but the horizontal velocity feedback is the world-frame body-point
velocity. These are not a consistent position/rate pair when the feet move:

```
e_xy = p_body,xy - mean(p_foot,xy) - initial_offset
de_xy/dt = v_body,xy - mean(v_foot,xy)
```

In this isolated ablation, subtract the mean of the four foot geometry velocities
from vx, vy only. The velocities are evaluated by MuJoCo position Jacobians.
Keep precisely the same four-foot mean and offset, including swing legs.
Do not change z/attitude/vertical velocity/angular velocity, Riccati weights,
nominal model, contact selection, friction constraints or torque limits.
The original world-velocity variant is retained as the comparison. This is
an experimentally motivated change, not a proof that frame inconsistency
caused the delay failure. Including swing feet can introduce another problem;
stance-only or filtered references are separate future hypotheses.

## Evidence motivating the ablation

In the uploaded 34 ms, centered 5 kg, 59 N lateral trial, the roll oscillations
grow before large foot movement or saturation. All four geometric contacts
remain until 0.846 s. At 0.790 s the allocator first plans less than 1 N vertical
force at a foot; requested torque first reaches 99% at 0.794 s and the delayed
applied torque reaches 99% at 0.828 s. At 0.846 s two actual normal forces become
zero. The trial falls at 1.338 s. A 58 N trial at 34 ms and a 59 N trial at
32 ms complete the 12 s window. No universal threshold is established.
The complete requested/applied traces reproduce exactly the expected clipped
17-sample queue at 34 ms and 16-sample queue at 32 ms.

## Run

```bash
cd ~/go2-lqr-research
git fetch origin
git switch test/foot-relative-velocity
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
RUN="results/relative_velocity_$(date +%Y%m%d_%H%M%S)"
python3 -m experiments.relative_velocity_study --output "$RUN"
tar -czf "${RUN}.tar.gz" "$RUN"
echo "${RUN}.tar.gz"
```

12 fixed cases x 2 variants, 12 s post-onset windows following the initial
settling phase before the pulse. The grid contains the 58/59/60 N transition,
32/30 ms controls, static and offset payload, and strong pushes. This is a
development screen. Compare matching rows, distinguish standing again from
tilt recovery and survival, preserve truncated failures, and do not infer
probability or a hardware stability limit. If the candidate improves selected
cases, validate independently rather than selecting on these 24 runs alone.
