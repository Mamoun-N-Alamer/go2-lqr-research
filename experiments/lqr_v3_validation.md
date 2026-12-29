# Phase 4: held-out robustness screen of the frozen V3 candidate

**Status:** simulation only; candidate, not approved for hardware. No new
control architecture or integral action. V3 is a label for exactly the
vertical-only tuned V2 from the previous study, not a new implementation.

## Development evidence at the freeze

Mamoun reported 85 passing tests and 80 completed/attempted matched simulations
on 2026-12-29 (axis screen at commit
`2afb964693f29858ed29bde5c25b98b156ad885f`). The reported local CSV is
`results/lqr_v2_axis_20261229_110823.csv`; the raw file has not been inspected
or uploaded as part of this change.

| Profile | Recovered relative tilt | Stood again | Survived |
| --- | ---: | ---: | ---: |
| PD original | 8/16 | 9/16 | 9/16 |
| PD tuned | 8/16 | 11/16 | 11/16 |
| V2 original | 15/16 | 4/16 | 16/16 |
| V2 all-force tuned | 15/16 | 15/16 | 15/16 |
| V2 vertical-only | 16/16 | 16/16 | 16/16 |

Vertical-only tuning reduced the reported centered 5 kg push height error from
-33.04 to -8.74 mm, and stood again at the highest tested loaded delay of 30 ms.
PD still had smaller absolute height error (-5.67 mm original) in the matched
centered 5 kg push case. The earlier screen selected the candidate, so its
16/16 count is not independent validation.

## Freeze and new protocol

Keep these profiles fixed before running; do not retune based on the outcomes
and then count the same cases as validation. The nominal V2 assumptions, Q,
moment weights, force allocation, gravity compensation, state reference,
swing gains and sample time are unchanged.

| Profile | PD gains Kp, Kd | Riccati force-scale factors x, y, z |
| --- | --- | --- |
| pd_original | 80, 2 | — |
| pd_tuned | 60, 2 | — |
| v2_original | — | 1, 1, 1 |
| v2_all_tuned | — | 4, 4, 4 |
| v3_candidate | — | 1, 1, 4 |

All 26 exact scenario tuples are new relative to the 16-case axis screen.
Each of the five fixed profiles sees each scenario once: 130 trials. These
cases extend prior development conditions, so describe them as a held-out
deterministic stress screen, not a random sample or probability estimate.

| Group | Cases | Conditions |
| --- | ---: | --- |
| delay | 6 | Centered 5 kg, left 60 N, 32 to 42 ms in 2 ms steps |
| payload | 6 | 3/7/9 kg centered, 7 kg front/rear at +/-0.15 m, 9 kg static; 16 ms |
| friction | 6 | Unmodified scene plus uniform sliding coefficients 0.15, 0.25, 0.40, 0.60, 0.80; right 90 N, 3 kg, 18 ms |
| strong_push | 5 | Left/right 200 N, forward 260 N, backward 340 N at 14 ms; forward 240 N at 22 ms |
| combined | 3 | Right 140 N at 24 ms with centered 3 kg and mu 0.25; forward 100 N at 28 ms with front 7 kg and mu 0.40; backward 140 N at 24 ms with rear 7 kg and mu 0.60 |

The test bench still uses 2 ms integration, 2 s settling, a 0.1 s force
pulse, and 4 s observation from push onset. The static load case uses zero
force. All values are simulator stress-test settings, not physical payload or
force recommendations. Both PD and LQR remain unaware of the added load.

For explicit friction cases, the script changes the simulation's sliding
coefficient for all contact geoms and explicit geom pairs, and the sliding
portion of the global override coefficient. It leaves torsional/rolling
friction and geometry unchanged. This makes the stress condition uniform
rather than asserting a real terrain coefficient. The LQR allocator still
uses the nominal coefficient extracted from the vendor Go2 XML. The actual
foot-world contact friction values are sampled from MuJoCo; a mismatch or
absence of observed foot contacts in an explicit-friction run is marked as
an invalid protocol observation, with the simulation status preserved
separately. The unmodified vendor scene is also measured, not assumed to
have a specific effective contact coefficient.

## Run

```bash
cd ~/go2-lqr-research
git fetch origin
git switch test/lqr-v2-tuned
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
mkdir -p results
python3 -m experiments.lqr_v3_validation --csv "results/lqr_v3_validation_$(date +%Y%m%d_%H%M%S).csv"
```

Use `--group delay`, `--group payload`, `--group friction`,
`--group strong_push` or `--group combined` with a different CSV if a
smaller screen is needed. To view one condition explicitly:

```bash
python3 -m experiments.lqr_v3_validation --case center_delay_32ms --controller v3_candidate --viewer --csv "results/v3_view_$(date +%Y%m%d_%H%M%S).csv"
```

Close the viewer after the final pose to save results. Closing it before the
run ends is an incomplete observation, not a successful trial.

## Metrics and interpretation

- Report the number valid, recovered tilt, stood again, survived, and
  protocol-invalid separately. The old standing criterion remains fixed:
  no fall/rattle/stop, absolute final roll/pitch at most 5 deg, absolute
  height error at most 30 mm. This is only an endpoint criterion.
- The new optional trace measurements include both controllers' actual
  delayed/clipped applied torque divided by the motor's respective bound.
  Record the peak utilization over the whole run and post-push observation,
  and motor-samples at or above 99% of the limit. The previous `saturated`
  field counts requested/clipped differences and is retained but not used
  as the common metric. MuJoCo commanded torque is not a measured real
  motor torque; no electrical/thermal motor model is included.
- Integrated squared torque `effort` is a proxy for actuator loading,
  not energy; compare only valid matched complete windows of equal duration.
  RMS torque is provided only for valid completed windows. An effort change
  averaged over valid matched pairs must report the number of contributing
  pairs; excluded falls are not zero-effort observations.
- Compare peak tilt, signed absolute final height and pitch, body shift,
  slip and contact loss within each matched case. Post-fall endpoint metrics
  are not settled tracking measurements. Horizontal floor displacement is
  not by itself a failure for this task.
- Do not label the highest passed grid point a proved delay margin.
  Report non-monotonic behavior, if any, and the full test grid.
- A candidate failure is a result to analyze, not a reason to silently
  retune. Review these data with Noor and decide the next research question
  before any LQI work or physical deployment.
