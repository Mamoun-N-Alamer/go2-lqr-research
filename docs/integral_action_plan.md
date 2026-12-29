# Test plan: integral action for payload errors

29 December 2026. Mamoun approved in person after step 2 was run. The code for A and its tests exist. Step 1 was run on 29 December 2026. Step 2 was run on the same day; see `experiments/results/noor/integral_action/README.md`. Simulation only.

## Two versions, one after the other

- **A, add-on.** The finished controller keeps all its gains and gets one extra integral term. This plan covers A. The result is called "V3 with integral action", not LQI, because the integral gain is not optimal.
- **B, LQI.** The Riccati equation is solved again with three extra states, the sums of the height, roll and pitch errors. The gain grows from 6 x 12 to 6 x 15, and the original 12 columns change too. B gets its own plan, with new test conditions, after A is finished.

A comes first because it changes one thing only, and it works the same way for body PD. Comparing A with B then shows what the new optimal design adds.

## Question for A

With an unknown load, the robot stays a little low and tilted. Can integral action remove this error without making the robot fall more easily after a push?

## Why the error exists

The body controllers add force in proportion to the error, so extra weight needs a lasting error.

- Height error = extra weight / vertical gain
- Pitch error = load x distance x g / pitch gain

| Load | V3 LQR, predicted | Body PD, predicted |
|---|---|---|
| 7 kg, centred | 12.0 mm | 8.4 mm |
| 5 kg, 14 cm forward | 8.6 mm, 3.95° | 6.0 mm, 2.61° |
| 9 kg, 10 cm forward | 15.4 mm, 5.08° | 10.8 mm, 3.36° |

The same formula gave 5.42° for V3 with 8 kg at 12 cm. The simulation gave 5.42° before the push.

## The change

    wrench = current controller - Ki * (sum of error x time step)

- It acts on height, roll and pitch. Horizontal position and yaw are left out, because the goal is to recover posture and not a place on the floor.
- Ki = Kp / Ti for each axis, with the controller's own Kp. Ti is the integral time.
- The gains, force plan, swing legs, delay model and motor limits stay as they are.
- The same code is added to body PD and to V3 LQR, so each controller is compared with itself.

**Protection against windup.** After a push the sum could grow too large and tip the robot over. The sum therefore

- pauses while any foot is off the ground, while the force plan is at a limit, or while a motor command is clipped,
- keeps its value during a pause,
- is capped at 120 N in height and 15 N m in roll and pitch. The largest test load needs 88 N and 8.8 N m.

## Check by calculation

In the ideal linear model without load, integral action does not change the first unstable delay: 12 ms for V3 and 18 ms for body PD, for all three values of Ti. This model has been wrong about the simulation before, so it does not replace the tests.

| Ti | Slowest time constant, V3 | Slowest time constant, body PD |
|---|---|---|
| 0.5 s | 0.33 s | 0.42 s |
| 1 s | 0.85 s | 0.91 s |
| 2 s | 1.83 s | 1.90 s |

## Step 1: choose Ti

- Candidates: 0.5, 1 and 2 s, for each controller.
- Cases: the same seven development cases as the pole placement and DLQR studies. Runs: 2 controllers x 4 settings (3 values of Ti and no integral) x 7 = 56.
- Ranking: most cases standing, then most survived, then the smallest mean final error, then the declared order. The final error of a run is the largest of |height| / 30 mm, |roll| / 5° and |pitch| / 5°. A run that does not stand counts as 1.
- The earlier studies used peak tilt as the third rule. Peak tilt does not show whether the lasting error is gone, so it is replaced here.
- The chosen Ti is saved before step 2.

### Result of step 1

The rule chose Ti = 1 s for V3 and Ti = 0.5 s for body PD.

| Mean final error, as a fraction of the standing limits | 0.5 s | 1 s | 2 s |
|---|---|---|---|
| V3 LQR | 0.0102 | **0.0056** | 0.0114 |
| Body PD | **0.0025** | 0.0029 | 0.0027 |

- Every setting stood in all 7 cases, and so did both controllers without integral action. These cases therefore do not show whether integral action costs push recovery.
- The third rule made the choice, and the differences are tiny: 0.01 is 0.3 mm or 0.05°. All three times removed the load error. The choice follows the rule, but it does not show that one time is better.
- With 5 kg at the rear, V3 ended at -7.9 mm and -4.58° without integral action, and within 0.13 mm and 0.11° with it.
- The sum paused for up to 0.46 s in a run. It never reached the cap.
- "Tilt recovered" and peak tilt compare with the pose before the push. After 2 s of settling, integral action is still levelling the robot, so this correction is counted as tilt. Neither measure is used in the choice or in the success limits. Step 2 reports the largest tilt from level instead. This reporting change was made after step 1 and before step 2.

## Step 2: test on new conditions

Four controllers: body PD and V3 LQR, each with and without integral action. The settling time is 2 s, the push lasts 0.1 s and the observation lasts 12 s, as before.

**Loads without a push (8 cases).**

| Load | Position | Delay |
|---|---|---|
| none | | 16 ms |
| 3 kg | centre | 8 ms |
| 7 kg | centre | 16 ms |
| 9 kg | centre | 12 ms |
| 5 kg | 14 cm forward | 8 ms |
| 9 kg | 10 cm forward | 16 ms |
| 7 kg | 8 cm back | 16 ms |
| 9 kg | 10 cm back | 16 ms |

**Pushes at several strengths (6 groups, 55 conditions).** The last study showed that one push strength can mislead: V3 stood at 310 N and fell at 305 and 315 N. Each group therefore tests a range.

| Direction | Load | Delay | Friction | Strengths |
|---|---|---|---|---|
| left | none | 8 ms | 0.4 | 100 to 190 N, every 10 N |
| right | 4 kg centre | 16 ms | 0.4 | 100 to 190 N, every 10 N |
| forward | none | 12 ms | 0.4 | 160 to 400 N, every 30 N |
| backward | none | 12 ms | 0.4 | 160 to 400 N, every 30 N |
| forward | 6 kg, 8 cm forward | 20 ms | 0.4 | 100 to 340 N, every 30 N |
| backward | 6 kg, 8 cm back | 20 ms | 0.34 | 60 to 200 N, every 20 N |

Total: 63 conditions x 4 controllers = 252 runs. None of these combinations of direction, load, delay and friction was used in the validation or development sets so far. Some are close to earlier ones.

## Code

`simulation/integral_action.py` wraps a finished controller, and no existing file changes. `experiments/integral_action_study.py` holds the cases, the choice of Ti and the success limits.

A demo with 2 kg on the centre, no push and no delay was run while building. It is in neither step. It cannot be used to choose Ti.

| Demo, height error after 8 s | No integral | Ti = 1 s |
|---|---|---|
| V3 LQR | -3.48 mm | 0.02 mm |
| Body PD | -2.46 mm | 0.01 mm |

## What counts as success

Fixed before any run, separately for each controller:

1. **Loads.** In all 8 load cases the final height error is at most 2 mm and the final roll and pitch errors are at most 0.5°.
2. **Pushes.** In each group the robot stands in at most one condition fewer than without integral action.
3. **Total.** Over the 55 push conditions it stands in at most two conditions fewer.

If 1 holds and 2 or 3 fails, integral action fixes the load error but costs push recovery. That result is reported as it is. Ti is not changed afterwards.

For each group we report how many strengths the robot stood at, the lowest strength at which it fell, and every single result. We also report peak tilt from level, windup pauses and cap hits.

## Limits of this test

- The payload can only move forward and back in the simulator model, so roll integral action is not tested with a load on one side.
- The controllers read the exact body state and contacts. Sensor noise and a state estimator are not included.
- There is one deterministic run for each condition, so the counts are not probabilities.
- Integral action is not meant to fix the three falls in the failure study.

## Questions for Mamoun

1. Do you agree with A first and B second?
2. Do we use V3 as the LQR? It stood in 9 of 12 cases and the tuned DLQR in 8 of 12, which is too close to call. V3 has the longer history.
3. Are the success limits right (2 mm, 0.5°, one and two conditions)?
