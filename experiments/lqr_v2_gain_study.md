# Phase 2: LQR architecture × gains (proposal, simulation only)

**Status:** experimental, not approved; no new hardware commands or integral controller.
Noor's original V1, V2, allocator and gain-tuning code remain untouched.

## Question

Can the contact-aware, foot-relative position controller retain its strong-push recovery
when combined with the force-weight setting selected by Experiment 7? This is a
2 × 2 matched factorial comparison, not a new claim of superiority.

| Variant | Architecture | Riccati force scale |
|---|---|---:|
| v1_original | Fixed-world position, four assumed contacts | 1 |
| v1_tuned | Same V1 | 4 |
| v2_original | Foot-relative horizontal position, contact-aware allocation, lifted-leg PD | 1 |
| v2_tuned | Same V2 | 4 |

The original position and orientation Q weights and moment R weights are unchanged.
The tuned variant multiplies the three force scales by 4, so the three force-input
diagonal R entries are divided by 16. The nominal gravity-support wrench, force-allocation
weights, friction constraints, motor limits, swing gains and sample time are unchanged.

Using the nominal planted-wrench discrete model and weights in
`experiments/research_reference/standing_model_data.json`, the baseline K(3,3) is
1475.176 N/m and the tuned gain is 5722.341 N/m. A one-axis static approximation for
5 kg unknown load is -33.25 versus -8.57 mm. This is an analytical prediction,
not a new V2 simulation measurement. Pitch bias is not expected to disappear simply
by increasing force weights.

## Quick test (40 matched simulations)

Ten predefined scenarios, each executed by all four variants:
unloaded lateral 60 N at 10 ms, centered and rear 5 kg with zero external
force, centered/rear payload 60 N pushes, centered payload at 30 ms delay,
strong lateral 180 N, forward 220 N, backward 300 N at 10 ms and forward
220 N at 20 ms. Static cases isolate the additional load from the external push.

```bash
cd ~/go2-lqr-research
git fetch origin
git switch test/lqr-v2-tuned
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
mkdir -p results
python3 -m experiments.lqr_v2_gain_study --csv "results/lqr_v2_gain_quick_$(date +%Y%m%d_%H%M%S).csv"
```

The optional `--full` flag adds the full extended 60 N grid
(3 payload configurations × 3 directions × 10 delays = 90 cases)
plus the six static/strong cases, for 384 runs. Use a different output filename.
These are deterministic cases; recovery fractions are not measured probabilities.

## How to interpret

- `status`: original relative-tilt metric (1 degree), falls, rattling, incomplete,
  and controller stops tracked separately.
- `survived`: completed without fall, persistent rattling or stop.
- `standing_again`: survived **and** final absolute roll/pitch within 5 degrees and
  final height within 30 mm of nominal (same criterion as Experiment 6). This is
  a screening threshold, not a complete posture/safety guarantee.
- Compare final signed height/pitch errors and peak tilt within matched cases.
  Record body shift and contact loss. V2 is allowed to translate with its feet.
- `effort` is integrated squared motor torque, not energy. Compare only equal
  completed observation windows. Report constraints, max torque fraction and
  solver stops; never treat a missing metric as zero or a truncated fall as a
  completed observation.
- Smaller tracking error alone does not establish stronger disturbance rejection.
  V2's position reference is relative to all four foot locations; body velocity
  feedback remains world-relative. Both versions use perfect simulated body state.
  V2 uses simulated geometric contact; it has no recovery stepping and no approved
  optimizer-failure fallback. It uses the nominal planted model even when feet lift.
- Do not advance to hardware testing or select a winner from these quick cases.
  Review the complete paired comparison with Noor; if useful, run the extended
  screen and additional independent cases before adopting any candidate.

Raw CSV is saved in local results/ without overwriting a previous file.
The executable records the simulation/version metadata and preserves controller-stop rows.
