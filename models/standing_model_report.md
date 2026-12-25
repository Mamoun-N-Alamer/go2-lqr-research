# Standing model of the Unitree Go2 for LQR design

Draft for supervisor review, 2026-12-24.

## 1. Summary

This report derives and checks a 12-state linear model of the Go2 standing on four feet, as the basis for a later LQR controller.

- The main model includes the leg motion that fixed feet impose ("feet-fixed"). A plain single rigid body with frozen legs is kept for comparison.
- The feet-fixed matrices match finite differences of the 18-degree-of-freedom equations of motion with pinned feet, excluding joint friction, damping and the contact solver.
- The rigid body overstates roll inertia by about a factor of two (0.170 against 0.086 kg·m²). In the other five directions it is within 5%.
- With constant inputs, the feet-fixed model has one unstable roll mode and one unstable pitch mode. The rigid model has neither.
- Both models are controllable. With joint encoders and IMU, both are observable, provided the feet do not slip.
- A trial LQR behaved almost the same whichever model it was designed on. The feet-fixed model was chosen for its accuracy, not for better LQR performance.

All values come from Unitree's simulator model. Nothing has been measured on, or sent to, a physical robot.

## 2. Scope and conventions

The model covers small motions about level standing. It is not a controller, and it does not cover walking.

- World frame: x forward, y left, z up. SI units.
- Leg order: FR, FL, RR, RL. Joint order: hip, thigh, calf.
- Point *p* is fixed to the body and coincides with the centre of mass (CoM) at the nominal pose.
- State (12): x = [δp, δθ, δv, δω], with θ = roll, pitch, yaw.
- *E* is the identity matrix and [a]× is the cross-product matrix, so [a]× b = a × b.

## 3. Assumptions

| Assumption | Consequence |
|---|---|
| Four point feet that never slip or lift | Not valid for large pushes or steps |
| Rigid, level floor | Contact compliance is ignored |
| Small deviations at zero velocity | Matrices hold only near nominal standing |
| No joint friction or damping | The simulator model contains both (0.2 N·m and 0.1 N·m·s/rad) |
| Ideal torque actuators, no delay | Actuator dynamics and latency must be added before hardware work |
| Leg gravity is compensated by feedforward | Inputs are deviations from equilibrium |

Friction limits, unilateral contact and torque limits are not enforced by the linear model or by LQR.

## 4. Parameters

Read from `go2.xml` [1] by `models/go2_params.py`.

| Quantity | Value |
|---|---|
| Total mass | 15.206408 kg |
| Joint angles (hip, thigh, calf) | 0, 0.9, −1.8 rad |
| Base height | 0.28837 m |
| CoM relative to base origin | (−0.00217, 0, −0.02141) m |
| CoM height | 0.26697 m |
| Front contact points relative to CoM | (0.19433, ±0.142, −0.26697) m |
| Rear contact points relative to CoM | (−0.19247, ±0.142, −0.26697) m |
| Foot sliding friction | 0.4 |
| Torque limits: hip and thigh, calf | ±23.7, ±45.43 N·m |

Composite inertia about the CoM with the legs frozen, in kg·m²:

| | x | y | z |
|---|---|---|---|
| **x** | 0.17029 | 0.00012 | −0.01648 |
| **y** | 0.00012 | 0.48374 | −0.00003 |
| **z** | −0.01648 | −0.00003 | 0.53537 |

**Corrected base height.** The model's `home` keyframe uses 0.27 m, which places the bottoms of the feet 18.4 mm below the floor. The joint angles are kept and the base is raised so that the feet just touch it.

**Mass uncertainty.** Unitree's product page gives about 15 kg both with and without the battery, which weighs 2 to 2.5 kg [2]. The robot should be weighed.

## 5. Equations of motion

With base and joint velocities v (18), joint torques τ (12) and foot forces λ (12):

$$M(q)\dot v+h(q,v)=S^T\tau+J_c^T\lambda$$

### 5.1 Static equilibrium

At rest the base rows give $J_{c,b}^T\lambda=h_b$: only the feet can support the unactuated base. These are 6 equations in 12 unknowns, so the minimum-norm solution is used.

| | Vertical force | Hip | Thigh | Calf |
|---|---|---|---|---|
| Each front foot | 37.115 N | ±2.480 N·m | 0.393 N·m | 5.875 N·m |
| Each rear foot | 37.472 N | ±2.514 N·m | 0.393 N·m | 5.934 N·m |

The forces sum to the weight, 149.175 N, with zero moment about the CoM. The largest torque is 13% of its limit.

### 5.2 Rigid model

Freezing the legs to the body gives

$$m\ddot p=\sum_i f_i-mg\hat z,\qquad I_C\dot\omega+\omega\times I_C\omega=\sum_i r_i\times f_i$$

### 5.3 Feet-fixed model

Fixed feet require $J_b\dot v_b+J_j\dot v_j=0$ at rest, so the joints must move with the body:

$$\begin{bmatrix}\dot v_b\\\dot v_j\end{bmatrix}=N\dot v_b,\qquad N=\begin{bmatrix}E\\-J_j^{-1}J_b\end{bmatrix}$$

Let T convert the motion of p to that of the base origin. The commanded foot forces f are applied through $\tau=h_j-J_j^Tf$. Projecting the equations of motion with NT removes the contact forces and gives

$$M_{eff}\,\ddot q=Gf-\begin{bmatrix}mg\hat z\\(c-p)\times mg\hat z\end{bmatrix},\qquad M_{eff}=T^TN^TMNT$$

Here q = [δp, δθ], c is the true CoM, and G maps foot forces to a force and moment at p. The CoM no longer stays at p, because the legs lag behind the body. To first order its displacement is δc = S_c q, where S_c is computed from the CoM Jacobian.

### 5.4 Comparison of the inertias

| Direction | Rigid | Feet-fixed | Difference | Feet-fixed, no armature |
|---|---|---|---|---|
| x [kg] | 15.206 | 14.665 | −3.6% | 14.188 |
| y [kg] | 15.206 | 14.875 | −2.2% | 14.188 |
| z [kg] | 15.206 | 15.675 | +3.1% | 13.806 |
| Roll [kg·m²] | 0.1703 | 0.0862 | −49.4% | 0.0466 |
| Pitch [kg·m²] | 0.4837 | 0.4661 | −3.6% | 0.3624 |
| Yaw [kg·m²] | 0.5354 | 0.5123 | −4.3% | 0.4771 |

Nearly half of the feet-fixed roll inertia comes from the armature (motor rotor inertia) of 0.01 kg·m² per joint in the simulator model. This value is unverified for the real motors and is a priority for identification.

## 6. State-space model

$$\dot x=\begin{bmatrix}0&E\\M^{-1}K&0\end{bmatrix}x+\begin{bmatrix}0\\M^{-1}H\end{bmatrix}u,\qquad y=Cx$$

| Input u | H | K |
|---|---|---|
| Foot forces (12) | G | [0; mg [ẑ]× S_c] |
| Body wrench at p (6) | E | [0; mg [ẑ]× (S_c − [E 0])] |

For the rigid model, M = diag(mE, I_C) and S_c = [E 0]. With wrench inputs K is then zero, leaving six double integrators.

The output has 30 entries: IMU roll, pitch and yaw, gyro, 12 joint angles and 12 joint velocities. The accelerometer is omitted, so D = 0. Zero-order-hold discretization uses 2 ms, the command period of Unitree's stand example [3].

## 7. Validation

| Check | Result |
|---|---|
| CoM against MuJoCo's own value | Agrees within 1e-9 m |
| Frozen-leg inertia against the base block of MuJoCo's mass matrix | Agrees within 1e-9 |
| Feet-fixed A, acceleration per pose deviation, against finite differences of the pinned 18-DOF model | Agrees within 1e-3 |
| Feet-fixed B against the same model | Agrees within 1e-8 |
| Output matrix C against joint angles solved with pinned feet | Agrees within 1e-6 |
| Rigid A (pose part, both inputs) and B (wrench) against the hand derivation | Agrees within 1e-9 |
| Unit tests | 20 of 20 pass |

Tolerances are absolute, in SI units, plus a relative tolerance of 1e-7. The checks establish consistency with the simulator's equations. The velocity part of A is zero by derivation: at rest, with joint damping neglected, there is no first-order velocity term. The checks do not include a closed-loop simulation with MuJoCo's compliant contacts, or any robot data.

## 8. Analysis

### 8.1 Open-loop modes

| Model and constant input | Unstable λ [1/s] | Doubling time |
|---|---|---|
| Rigid, wrench or forces | none (all zero) | – |
| Feet-fixed, wrench | 5.77 (roll), 2.42 (pitch) | 0.12 s, 0.29 s |
| Feet-fixed, forces | 2.59 (roll), 1.68 (pitch) | 0.27 s, 0.41 s |

The two inputs differ because different quantities are held constant. Zero eigenvalues still mean drift, not stability.

### 8.2 Controllability and observability

Ranks use a 0.5 s window and a relative singular-value tolerance of 1e-8.

| Model, input | Controllability | Observability, joints + IMU | Observability, IMU only |
|---|---|---|---|
| Rigid, wrench | 12 | 12 | 6 |
| Rigid, forces | 12 | 12 | 10 |
| Feet-fixed, wrench | 12 | 12 | 10 |
| Feet-fixed, forces | 12 | 12 | 10 |

The joint encoders are therefore needed, and they give position only while the feet do not slip. The simulator's exact position and velocity are not a substitute: Unitree states that `SportModeState` cannot be read once the built-in motion service is off [4].

### 8.3 Effect of the model choice on a trial LQR

One LQR was designed on each model with the same illustrative weights. Both were applied to the feet-fixed model.

| | Feet-fixed design | Rigid design |
|---|---|---|
| Roll angle gain [N·m/rad] | 90.3 | 93.4 |
| Roll rate gain [N·m·s/rad] | 9.61 | 10.91 |
| Spectral radius | 0.98333 | 0.98350 |
| Largest stable delay (2 ms steps) | 10 ms | 10 ms |
| Relative average cost | 1 | 1.0012 |

For an ideal double integrator the angle gain is √(q/r), independent of inertia, which explains the similarity. This is one set of weights with perfect state feedback. The 10 ms delay limit shows that these weights are aggressive and that latency must be measured.

### 8.4 Choice of model

The feet-fixed model is used for design. It has the same 12 states, matches the pinned-feet dynamics near standing, and represents the roll response and the instability that matter for simulation, estimation and delay analysis.

## 9. Limitations

- Every parameter comes from a simulator model. Mass, CoM, inertia, armature, friction and sensor noise are not identified.
- The size of the region in which the linear model is accurate has not been measured.
- Foot slip, contact compliance, actuator dynamics and delay are not modelled.
- No robot has been purchased. Before choosing a version, note that Unitree lists development support for EDU, "basic support" for X, and none for Air and Pro [2].
- No literature review has been done, so no claim of novelty is made.

## 10. Next steps

1. Run `matlab/standing_model.m` in MATLAB. It mirrors sections 5 and 6 and compares its matrices with the Python ones, but it is **untested** because MATLAB was not available.
2. Test the linear model against MuJoCo with compliant contacts for increasing deviations.
3. Design the LQR with foot-force allocation under friction, contact and torque limits, and compare it with the joint-PD baseline at the same sample rate and starting pose.
4. Add integral action for payload changes, and a state estimator.
5. Plan the identification of mass, CoM, armature and delay.

## 11. Reproduction

From the repository root, with the environment from `docs/setup.md`:

```bash
.venv/bin/python -m unittest discover -s tests -v
.venv/bin/python -m models.go2_params         # section 4
.venv/bin/python -m models.standing_analysis  # sections 5 and 8
.venv/bin/python -m models.export_matlab      # data for matlab/standing_model.m
```

Versions: Python 3.10.12, MuJoCo 3.17.0, NumPy 2.2.6, SciPy 1.15.3; `unitree_mujoco` checkout 1eb6642.

## Sources

1. Unitree, `unitree_robots/go2/go2.xml`, last changed in commit 4746f6bc. https://github.com/unitreerobotics/unitree_mujoco
2. Unitree, "About Go2". https://support.unitree.com/home/en/developer/about_Go2
3. Unitree, `go2_stand_example.py`. https://github.com/unitreerobotics/unitree_sdk2_python/blob/master/example/go2/low_level/go2_stand_example.py
4. Unitree, `unitree_mujoco` readme. https://github.com/unitreerobotics/unitree_mujoco
