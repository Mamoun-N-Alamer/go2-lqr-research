# Why three runs of the matched DLQR study fell

Simulation only. Three archived controllers, three cases from the 12 validation cases of 29 December, 9 traced runs. The gains, force plan, delay model and motor limits are unchanged. All 9 outcomes match the archive.

These cases had already been seen, so this study explains earlier results. It is not new validation.

![Tilt and base margin in the three cases](overview.png)

## What happened first

Times are in seconds from the start of the push. The definitions were fixed before the traces were read, except for "base past the support feet", which was added afterwards.

| Case | Controller | Feet first lift | Growing pitch oscillation | Motors at limit for 20 ms | Base past the support feet | Tilt above 20° | Fall |
|---|---|---|---|---|---|---|---|
| 310 N backward, 20 ms | V3 LQR | 0.046 | none | none | none | none | none |
| | Body PD | 0.046 | none | none | none | none | none |
| | Tuned DLQR | 0.046 | none | 0.606 | **0.526** | 0.732 | 0.944 |
| 180 N right, 14 ms | V3 LQR | 0.048 | none | none | **0.462** | 1.012 | 1.128 |
| | Body PD | 0.046 | none | none | none | none | none |
| | Tuned DLQR | 0.048 | none | none | **0.422** | 0.834 | 0.950 |
| 105 N backward, 26 ms, rear 5 kg, friction 0.28 | V3 LQR | 0.092 | none | none | none | none | none |
| | Body PD | 0.082 | **0.358** | 0.470 | 0.712 | 0.758 | 1.332 |
| | Tuned DLQR | 0.094 | none | none | none | none | none |

For the 180 N case the oscillation column refers to roll. `events.csv` has every event.

"Base past the support feet" means that the base origin has moved beyond the pair of feet on the side it was pushed towards. It is a simple geometric measure on the base origin, not the exact centre of mass. It happened in all 4 falls and in none of the 5 recoveries. In the 75 nearby runs it happened in all 11 LQR falls and in none of the 54 recoveries, but in only 2 of the 6 body PD falls. So it describes tipping over the feet, and it misses falls that come from oscillation.

## 310 N backward: why did only the tuned DLQR fall?

**Observed.** In all three runs the front feet lift at 0.046 s and the robot slides backward on its rear feet. The body leans back 9° to 10° with V3 and body PD, then turns forward again, and the front feet land at 0.46 s and 0.38 s. With the tuned DLQR the lean reaches 15° and stays there. The base passes behind the rear feet at 0.526 s. The motors reach their limit after that, at 0.606 s.

Between 0.35 s and 0.60 s the tuned DLQR asks for a pitch moment of 27 N m on average. The force plan gives about 0 N m, because only the two rear feet are down.

**Nearby pushes.** This result does not show that V3 is stronger than the tuned DLQR.

| Backward push | 290 | 300 | 305 | 310 | 315 | 320 | 330 N |
|---|---|---|---|---|---|---|---|
| V3 LQR | stood | stood | fell | stood | fell | fell | fell |
| Body PD | stood | stood | stood | stood | stood | stood | stood |
| Tuned DLQR | stood | stood | fell | fell | fell | stood | fell |

Above 300 N both LQRs change between standing and falling. The archived 310 N case is one of these points. Body PD stood in all seven.

## 180 N right: what protected the body PD?

**Observed.** In all three runs the left feet lift at about 0.05 s, and the robot balances on its two right feet. The base keeps moving right. Body PD stops it at 0.49 s, 27 mm before the right feet, and the left feet land at 0.76 s. V3 slows it to 0.12 m/s and the tuned DLQR to 0.20 m/s. Their bases pass the right feet at 0.462 s and 0.422 s, and gravity then tips the robot over.

The motors stay below 38 % of their limit until 0.8 s in all three runs, so motor strength does not explain these falls.

**Likely reason, not proven.** Body PD has a stiffer sideways position gain (2374 against 1473 N/m for V3) and more sideways damping (400 against 256 N s/m). From 0.1 s to 0.4 s its planned sideways force is 32 N on average, against 27 N for V3. That is a small difference, but it is enough when the base stops 27 mm from the edge. The roll gains also differ, and this study does not separate the two effects.

**Nearby pushes.** All three stood at 160, 170 and 175 N, and all three fell at 185 and 190 N. The advantage of body PD here is at most 10 N.

## 105 N backward with rear load and low friction: why did body PD fall?

**Observed.** Both LQRs have all four feet back on the ground for good after about 0.2 s. With body PD the front and rear feet keep lifting in turn. Until 0.45 s the base swings between 42 mm behind and 109 mm ahead of its place over the feet, and the pitch swings grow from 0.358 s. The motors reach their limit at 0.470 s, after the oscillation has started. The final fall is sideways.

**Conditions changed one at a time, body PD.**

| Change | Result |
|---|---|
| Delay 0, 10, 18, 22, 24, 28 ms | stood |
| Delay 26 ms (this case), 30 ms | fell |
| Friction 0.32, 0.40 | stood |
| Friction 0.24, 0.28 (this case) | fell |
| Load centred, or no load | fell |
| Push 95 N | stood |
| Push 115 N | controller stopped, no force plan |

**Likely reason, not proven.** Body PD reacts more strongly to horizontal position errors than the LQRs. With low friction and a long delay, the feet slip and the correction arrives late. More friction or less delay removed the fall. The rear load is not needed for it. The result at 28 ms shows that the change from standing to falling is not a clean limit.

## What we can and cannot say

- All four falls had feet off the ground early. In the three LQR falls the base passed the support feet before any lasting motor limit. In the body PD fall a growing oscillation came first.
- Both weaknesses fit the same difference in gains. The stiffer body PD stops a slide sooner, but it oscillates when friction is low and the delay is long. This is a hypothesis.
- Single results near these limits depend on small changes. A count such as 8, 9 or 10 out of 12 can change by one or more cases with a push that is 5 N different.
- V3 also stopped without a force plan at 30 ms delay and at friction 0.24, and the tuned DLQR at friction 0.24. The corrected motor limits did not remove every stop.
- The order of events is evidence, not proof of a cause. There is one deterministic run for each condition.
- The `nearby.csv` runs were chosen after the traces were read. They must not be used to tune or to rank the controllers.

## Files

| File | Content |
|---|---|
| `summary.csv`, `events.csv` | Results and event times of the 9 runs |
| `nearby.csv` | 75 runs: 25 changed conditions with each controller |
| `overview`, `fresh_*` (`.png`, `.pdf`) | Figures from Python |
| `matlab/` | The same figures from MATLAB R2024b |
| `gains.json`, `provenance.json` | Gains used, software versions and commits |

The per-step traces (about 75 MB) are not in the repository. Noor shares them with Mamoun directly.

```bash
python -m experiments.matched_dlqr_failure_study --output results/failure_study
python -m experiments.matched_dlqr_failure_study --nearby results/failure_study/nearby.csv
python -m experiments.plot_matched_dlqr_failures results/failure_study --figures results/figures
python -m experiments.matched_dlqr_failure_study --show fresh_right_180N --controller body-pd
```

`matlab/matched_dlqr_failure_plots.m` draws the same figures from the same traces. On Noor's laptop MATLAB needed the start option `-softwareopengl`, because the PNG files were black without it.
