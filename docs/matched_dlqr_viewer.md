# MuJoCo viewer: same conditions, different gains

The viewer uses the exact body state, contact allocator, nominal gravity,
motor limits, pulse duration, and delay model from the matched DLQR study.
It exposes only historical development or earlier validation cases.
The new 12-case validation set remains reserved for the headless study.

Run from the repository root, with the pinned simulator and activated .venv,
and with the physical robot disconnected. Each controller opens a separate
viewer. Wait for the final pose, close its window, and the next controller
opens. The arrows show the scripted force; do not drag the robot with the
mouse for a matched demonstration. The numbers printed after closing the
window are illustrative and must not be used as formal benchmark data.

```bash
# Mild push: joint PD vs V3 vs independent body PD.
python3 -m experiments.matched_dlqr_viewer --case nominal_10ms --controllers joint-pd v3 body-pd --slow 2

# Unknown static payload: compare vertical tracking and candidate gains.
python3 -m experiments.matched_dlqr_viewer --case center_static_34ms --controllers v3 body-pd dlqr_w1.50_v0.5 --slow 2

# Delay-boundary scenario (historically V3 fell).
python3 -m experiments.matched_dlqr_viewer --case center_59N_34ms --controllers v3 body-pd dlqr_w1.50_v2.0 --slow 2

# Strong lateral push from the prior pole-PD validation set.
python3 -m experiments.matched_dlqr_viewer --case left_190N --controllers v3 body-pd --slow 2
```

The named DLQR candidates are illustrative, not the selected winner. After
completing the 78-run benchmark, use its specific selection.json (the
viewer verifies it against the same nominal model and gain definitions):

```bash
python3 -m experiments.matched_dlqr_viewer --case left_190N --controllers v3 body-pd selected-dlqr --selection results/matched_dlqr_YYYYMMDD_HHMMSS/selection.json --slow 2
```

No controller code or study criteria change. Do not retune, hand-pick a new
winner, or include mouse-applied pushes in the study after seeing outcomes.
