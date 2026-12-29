# Integral action for payload errors: results

Simulation only. Step 2 was run on 29 December 2026. Mamoun approved in person after the run. The plan, the code and the chosen times were saved before the run (`frozen_before_step2/`) and did not change until the verdict was read.

One integral term on height, roll and pitch was added to two finished controllers. Their gains did not change. Body PD with this term is a body PID. V3 with this term is not LQI, because the Riccati equation was not solved again.

## Official test: 63 new conditions, 252 runs

Both controllers met all three limits that were fixed in advance.

| Limit | V3 + integral | Body PID |
|---|---|---|
| Final height error at most 2 mm and tilt at most 0.5° in 8 load cases | met | met |
| At most one push case lost in each group | met, 0 lost | met, 0 lost |
| At most two push cases lost in total | met, 0 lost | met, 0 lost |

![Loads](loads.png)

| 8 load cases | Largest height error | Largest tilt | Stood |
|---|---|---|---|
| V3 LQR | 17.1 mm | 5.95° | 6 |
| V3 + integral | 0.09 mm | 0.12° | 8 |
| Body PD | 11.3 mm | 3.80° | 8 |
| Body PID | 0.03 mm | 0.04° | 8 |

All four versions stood in the same 52 of 55 push conditions. This part of the test was too easy: in five of the six groups no run fell, so it could not show a cost near the limit.

## Follow-up with stronger pushes: 44 conditions, 176 runs

These conditions were chosen after the official result. They do not change the verdict and must not be used for tuning.

![Pushes](pushes_with_follow_up.png)

| Stood again, of 44 | Without | With |
|---|---|---|
| V3 LQR | 17 | 17 |
| Body PD | 19 | 17 |

- V3 stood in exactly the same cases with and without integral action. At 270 N forward with 6 kg it stayed up tilted without it, and fell with it.
- Body PID lost two cases: 260 N forward with 6 kg at the front, and 300 N backward with 6 kg at the rear and low friction. In the second group it stood at 320, 340 and 360 N, so this is a single failure and not a limit.
- Backward with 6 kg at the rear and friction 0.34 the limit was still not reached at 360 N.
- At 460 and 490 N forward, body PD stayed up but did not stand properly, with and without integral action.

## Conclusion

Integral action removed the load error in every load case. It caused no loss in the official push test and at most a small one near the limit: two of 44 follow-up cases for body PD and none for V3. Two cases are too few to say whether the cost for body PD is real.

## Limits

- The integral times were nearly tied in step 1, so 1 s for V3 and 0.5 s for body PD are not proven to be the best.
- The two controllers use different integral times. Compare each controller with itself, not V3 + integral with body PID.
- One deterministic run for each condition. The counts are not probabilities.
- The load cannot be moved sideways in this model, so roll integral action was not tested with a load on one side.
- The cap was never reached, so the test says nothing about the cap.
- The controllers read the exact body state and contacts.
- `provenance.json` was written in step 1. Step 2 used the same commit and the files in `frozen_before_step2/`.

## Files

| File | Content |
|---|---|
| `development.csv`, `selection.json` | Step 1: 56 runs and the chosen times |
| `test.csv`, `verdict.json` | Step 2: 252 runs and the verdict |
| `beyond.csv` | Follow-up: 176 runs |
| `frozen_before_step2/` | Plan, code and times before step 2, with SHA-256 values |
