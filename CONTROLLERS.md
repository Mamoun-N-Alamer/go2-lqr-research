# Go2 controller reference

**Mamoun Al Amer and Noor Habash | German Jordanian University**

Research checkpoint: 30 December 2026. This reference explains the standing controllers implemented in the Go2 research repository, the mathematics behind them, and what the published simulation experiments establish.

**Research objective:** recover an upright, adequately high standing posture after a disturbance or an unknown payload. Returning to an arbitrary horizontal location is not the main objective. The project is simulation-only; none of these designs is approved for use on a physical robot.

## 1. Common model and notation

The nominal standing point $p$ is fixed to the trunk and coincides with the center of mass (CoM) at the nominal pose. It need not coincide with the actual CoM after the legs move or a load is added. The state is a **12-by-1 column vector**, not a 4-by-3 matrix:

$$
x=\begin{bmatrix}
\Delta p_x\\ \Delta p_y\\ \Delta p_z\\
\phi\\ \theta\\ \psi\\
v_x\\ v_y\\ v_z\\
\omega_x\\ \omega_y\\ \omega_z
\end{bmatrix},
\qquad
u=\begin{bmatrix}F_x\\F_y\\F_z\\M_x\\M_y\\M_z\end{bmatrix}.
$$

| State entries | Meaning | Units |
|---|---|---|
| 1-3 | Position deviation of $p$ | m |
| 4-6 | Roll, pitch, yaw (small attitude deviations) | rad |
| 7-9 | Translational velocity of $p$ | m/s |
| 10-12 | Angular velocity, world frame at nominal heading | rad/s |

The model uses world axes (forward, left, up) and small deviations from level standing. $u$ is a **wrench deviation**: three forces (N) and three moments (N m), not twelve motor torques. With four nominally planted, non-slipping feet:

$$
\dot x=A_c x+B_c u,\qquad
x_{k+1}=A_d x_k+B_d u_k,
\qquad
A_d=e^{A_cT_s},\quad B_d=\int_0^{T_s}e^{A_c t}B_c\,dt.
$$

The sample period is $T_s=0.002$ s (500 Hz). The exact zero-order-hold discretization uses $A_d\in\mathbb R^{12\times12}$ and $B_d\in\mathbb R^{12\times6}$. The nominal plant has controllability rank 12. The planted model includes leg-motion coupling; a rigid-body approximation overstates roll inertia (0.1703 versus 0.0862 kg m²).

| Nominal simulator parameter | Value |
|---|---:|
| Robot mass / gravitational acceleration | 15.206408 kg / 9.81 m/s² |
| Base height / CoM height | 0.28837 m / 0.26697 m |
| Nominal support force $mg$ | 149.175 N |
| Nominal foot friction coefficient | 0.4 |
| Hip/thigh and calf torque limits | ±23.7 / ±45.43 N m |

The linear model excludes joint damping, dry friction, delay and changing contacts. These quantities are important in MuJoCo and on hardware.

Source: [Standing model derivation and validation](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/feature/standing-model/models/standing_model_report.md).

## 2. Joint PD and gravity compensation

**Purpose:** establish a simple baseline that holds all 12 joint angles close to a fixed standing posture. The joint controller does not directly regulate body height or roll.

$$
\tau_{\mathrm{req},i}
=K_p(q_{i,\mathrm{ref}}-q_i)-K_d\dot q_i+\tau_{\mathrm{ff},i},
\qquad
\tau_i=\operatorname{clip}(\tau_{\mathrm{req},i},\tau_{i,\min},\tau_{i,\max}).
$$

$q_i$ is a joint angle (rad), $\dot q_i$ a joint rate (rad/s), and $\tau_i$ a motor torque (N m). The reference velocity is zero.

- $K_p$ (N m/rad): stiffness of the virtual joint spring. Larger error requests larger restoring torque.
- $K_d$ (N m s/rad): damping. It opposes joint motion and tends to reduce oscillation, but delay can turn aggressive damping into destabilizing feedback.
- $\tau_{\mathrm{ff}}$ (N m): anticipates the nominal gravitational load without waiting for a tracking error.

The frozen unloaded holding torques are computed at rest from the floating-base equilibrium. The joint portion of the generalized bias force $h$ is combined with the static foot-force plan $f_0$:

$$
J_b^T f_0=h_b,\qquad
\tau_{\mathrm{ff}}=h_j-J_j^T f_0.
$$

The minimum-norm foot-force solution is used in the nominal simulation. The feedforward is held fixed, not recomputed using the unknown payload. Without gravity feedforward, PD generally needs a nonzero angle error to support weight; with nominal feedforward, much of that error is avoided.

**Worked example.** With $K_p=80$, $K_d=2$, a joint 0.05 rad below reference and moving positively at 0.2 rad/s requests $80(0.05)-2(0.2)=3.6$ N m before feedforward and clipping.

Original gains: $K_p=80$, $K_d=2$. The later comparison also uses a tuned joint-PD baseline $K_p=60$, $K_d=2$. These are simulation settings, not hardware recommendations.

**Evidence:** in the published unloaded lateral 60 N, 0.1 s push at 10 ms delay, original PD+gravity reached a peak relative tilt of 2.823°. It fell in the particular 20 ms test. That is not a theoretical delay limit for all PD gains. PD is computationally light and can operate on local motor measurements; it does not directly coordinate the body wrench.

Source: [Joint PD implementation](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/feature/pd-standing-baseline/controllers/joint_pd.py) and [baseline push bench](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/feature/pd-standing-baseline/simulation/push_test.py).

## 3. V1: discrete linear quadratic regulator (DLQR)

**Purpose:** regulate the body directly, using a model that couples position, orientation and velocities. The regulator requests a six-component wrench instead of twelve independent joint torques.

$$
u_k=-Kx_k,\qquad w_{\mathrm{des},k}=w_0+u_k,\qquad
w_0=\begin{bmatrix}0&0&mg&0&0&0\end{bmatrix}^{T}.
$$

$K\in\mathbb R^{6\times12}$ maps deviations into a requested force and moment. The full matrix includes cross-axis terms: for example, a roll moment can depend on lateral displacement, roll angle, lateral velocity and roll rate. The gain is fixed, not an adaptive controller or a learned model.

The discrete design minimizes the infinite-horizon quadratic cost:

$$
J=\sum_{k=0}^{\infty}\left(x_k^TQx_k+u_k^TRu_k\right).
$$

The project chooses normalization scales $s_x=[0.02,0.05,0.2,0.5]$ repeated in blocks of three (position, angle, linear velocity, angular velocity) and $s_u=[30,30,30,5,5,5]$ (force and moment). Weights are inverse squares:

$$
Q=\operatorname{diag}(s_{x,i}^{-2}),\quad R=\operatorname{diag}(s_{u,i}^{-2}).
$$

The discrete algebraic Riccati equation (DARE) and gain are

$$
P=A_d^TPA_d+Q-A_d^TPB_d(R+B_d^TPB_d)^{-1}B_d^TPA_d,
$$

$$
K=(R+B_d^TPB_d)^{-1}B_d^TPA_d.
$$

The nominal undelayed closed loop is $x_{k+1}=(A_d-B_dK)x_k$. Discrete stability requires the spectral radius $\rho(A_d-B_dK)<1$. This condition does not account for command delay, constraints, friction or contact loss.

**PD comparison:** independent joint PD responds to deviations of motor angles; DLQR responds to the coupled body state. Larger $Q$ relative to $R$ typically prioritizes error reduction; larger $R$ penalizes control effort. Optimality applies to the defined linear quadratic problem, not to every nonlinear MuJoCo outcome.

**Evidence:** the same unloaded 60 N lateral push at 10 ms delay produced 0.436° peak relative tilt with V1 (about 84.5% lower than original PD). At 20 ms V1 survived this scenario, while PD fell; both fell at 30 ms. V1 assumes exact body state and four planned support contacts.

Source: [DLQR implementation](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/feature/lqr-standing-prototype/controllers/wrench_lqr.py) and [published experiment analysis](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/feature/research-experiments/experiments/research_handoff.md).

## 4. Shared body-wrench force allocation

The LQR, body PD and later integral controllers are **high-level body controllers**. The Go2 does not have a direct six-axis wrench actuator. The controller needs a feasible set of foot forces and motor torques.

$$
\boxed{\text{State}}\ \longrightarrow\
\boxed{\text{Desired wrench}}\ \longrightarrow\
\boxed{\text{Foot forces}}\ \longrightarrow\
\boxed{\text{Motor torques}}
$$

For foot $i$, let $r_i$ be its position relative to $p$, and $f_i$ the planned ground reaction force. Stack the four forces in $f\in\mathbb R^{12}$.

$$
w=\begin{bmatrix}\displaystyle\sum_i f_i\\[4pt]
\displaystyle\sum_i r_i\times f_i\end{bmatrix}
=Gf,\qquad
G=\begin{bmatrix}I&I&I&I\\[2pt]
[r_1]_\times &[r_2]_\times &[r_3]_\times &[r_4]_\times
\end{bmatrix}.
$$

With $J$ the contact Jacobian restricted to the actuated joints and $h_j$ the joint bias terms, the implemented sign convention is

$$
\tau_{\mathrm{req}}=h_j-J^Tf.
$$

The allocator minimizes a weighted wrench tracking error with small force-reference regularization:

$$
\min_f\ \tfrac12\|W_a(Gf-w_{\mathrm{des}})\|_2^2
+\tfrac{10^{-4}}2\|f-f_{\mathrm{ref}}\|_2^2.
$$

Constraints in the nominal implementation include

$$
f_{i,z}\ge0,\quad |f_{i,x}|+|f_{i,y}|\le\mu f_{i,z},\quad
\tau_{\min}\le h_j-J^Tf\le\tau_{\max}.
$$

The friction pyramid is a conservative linear approximation to the friction cone. When the unconstrained solution violates a limit, a constrained optimization is attempted. The code stops on infeasible or failed plans; motor torque is clipped as a final limit. V2 and later variants add contact-dependent force selection. The correction branch explores a stance-motor-only constraint option; swing motor commands remain separately clipped.

**Important:** $R$ in LQR controls the cost of requested wrench. $W_a$ in the allocator controls actual force-plan tracking priorities. They are different matrices. Changing LQR's $R$ does not change the allocator's $W_a$.

Source: [Force allocation code](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/feature/lqr-standing-prototype/controllers/wrench_lqr.py) and [constraint diagnostics](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/test/research-corrections/docs/research_corrections.md).

## 5. V2: contact-aware and foot-relative DLQR

**Problem with V1:** it measures the horizontal body position relative to the starting location on the floor. After a strong push, the feet can slide. Trying to pull the body back to its initial location while the feet remain displaced can leave the legs slanted and reduce the ability to stand.

V2 keeps the **same DLQR gain as V1** but changes the control architecture:

1. Plan forces only for feet detected in contact. Assign zero planned force to a lifted foot.
2. Measure horizontal body error relative to the average of the four foot positions, preserving the initial body-to-feet offset.

$$
\bar p_f=\tfrac14\sum_{i=1}^{4}p_{f,i},\quad
d_0=(p_0-\bar p_{f,0})_{xy},\quad
e_{xy}=(p-\bar p_f)_{xy}-d_0.
$$

For example, suppose all feet slide 10 cm forward. A body with the same relative position above them has no new V2 horizontal error, whereas V1 still sees a 10 cm displacement from its initial world position. V2's other states remain those of V1, including world-frame translational velocity.

The active stance set $\mathcal S$ determines the force plan. The lifted legs receive a joint PD correction with $K_{p,s}=30$ N m/rad and $K_{d,s}=1$ N m s/rad, added to the bias/force-derived torque before clipping:

$$
f_i=0\;(i\notin\mathcal S),\qquad
\Delta\tau_{\mathrm{swing}}=30(q_{\mathrm{ref}}-q)-\dot q.
$$

This is posture recovery, not a walking or footstep planner. The feet-center calculation includes all four feet rather than only stance feet, and the feedback uses exact simulated body state and measured contacts.

A later ablation tested body-minus-feet horizontal velocity instead of world velocity. The world-velocity variant stood in 9/12 conditions, relative velocity in 8/12. The frozen V3 therefore retains world velocity. Neither position reference removes the need for consistent heading frames or an estimator.

**Evidence:** V2 improved recovery after some strong pushes compared with V1 but did not universally improve delayed cases. Earlier push limits are sensitive to the original scene, including its obstacles. Avoid interpreting them as flat-floor or physical-robot limits.

Sources: [V2 code](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/test/lqr-v2/simulation/lqr_v2.py), [V2 experiments](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/test/lqr-v2/experiments/results/noor/lqr_v2.md) and [relative velocity study](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/test/foot-relative-velocity/docs/relative_velocity_study.md).

## 6. V3: vertical-wrench tuning and the payload problem

**Problem:** an unknown 5 kg payload adds a downward force of 49.05 N. Nominal gravity feedforward remains unchanged. A pure proportional restoring term needs a persistent height error to generate that additional force.

Under a simplified single-axis steady-state balance, with upward positive and $\Delta z=z-z_{\mathrm{ref}}$:

$$
0=-K_z\Delta z-\Delta m g
\quad\Rightarrow\quad
\Delta z\approx-\frac{\Delta m g}{K_z}.
$$

The original V1 gain has $K_z=1475.18$ N/m. For the 5 kg load,

$$
\Delta z\approx-\frac{5(9.81)}{1475.18}\,\mathrm m
=-0.03325\,\mathrm m=-33.25\,\mathrm{mm}.
$$

This agrees approximately with the measured centered-load error of -33.2 mm. It is a **one-axis approximation**, neglecting cross-axis coupling, changed mass/inertia, allocation error and the distinction between CoM-point and base-height errors.

**V3 change:** retain V2's contact-aware architecture and increase only the vertical wrench scale in the DARE from 30 to 120 N. Pose, rate and other wrench scales stay unchanged:

$$
s_{u,\mathrm{V3}}=[30,30,120,5,5,5],
\qquad R_{zz,\mathrm{V3}}=\frac{R_{zz,\mathrm{V2}}}{16}.
$$

The intended vertical force becomes cheaper in the quadratic cost, so the newly computed full gain is more willing to request vertical restoring force. It does not multiply the actuator torque limit or remove the allocator constraints.

The axis study compared V2 original, V2 all-force-tuned and vertical-only tuning. V3 was frozen after the development study. The 16-case development screen gave 16/16 standing for V3 versus 4/16 for V2, but on 26 tougher held-out conditions V3 stood in only 13/26 and survived 17/26. The standing threshold itself matters; counts are not reliability probabilities. Strong pushes, delay, and unknown loads remain challenging.

**Key insight:** increasing vertical stiffness reduces the static error due to an unknown load; integral action can remove the constant error in a stable, feasible equilibrium.

Sources: [Axis-selective design](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/test/lqr-v2-tuned/experiments/lqr_v2_axis_study.py), [held-out screen](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/test/lqr-v2-tuned/experiments/lqr_v3_validation.md) and [published derivation of payload sag](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/feature/research-experiments/experiments/research_handoff.md).

## 7. Body PD: matched and independently designed

Body PD uses the same high-level body states, support force, contact-aware allocator and swing control as V3. The difference is its diagonal feedback rather than a cross-coupled full LQR gain. Partition the state as $x=[e^T\;\nu^T]^T$, where $e$ contains six pose errors and $\nu$ six velocities.

$$
w_{\mathrm{des}}=w_0-K_p^{b}e-K_d^{b}\nu,\qquad
K_b=\begin{bmatrix}K_p^{b}&K_d^{b}\end{bmatrix}.
$$

$K_p^{b}$ and $K_d^{b}$ are diagonal 6-by-6 matrices, with translational and rotational units appropriate to each axis.

**Matched body PD:** retain only the corresponding direct terms of the V3 gain:

$$
K_p^{b}=\operatorname{diag}(K_{1,1},\ldots,K_{6,6}),\qquad
K_d^{b}=\operatorname{diag}(K_{1,7},\ldots,K_{6,12}).
$$

This isolates whether the cross-axis gains are beneficial without changing the body-control architecture. It is not independently optimized PD. In the 12-case ablation, original/tuned joint PD stood in 4/12 and 5/12, while body PD and V3 both stood in 9/12.

**Independent body PD:** for the isolated continuous axis $i$, use the pose and rate states and corresponding wrench input. Choose desired continuous poles from the second-order target

$$
s^2+2\zeta\omega_{n,i}s+\omega_{n,i}^2=0,
\qquad z_{1,2}=e^{s_{1,2}T_s}.
$$

Discretize each 2-state axis under ZOH and place its two discrete poles. Base natural frequencies are $[10,10,18,28,14,14]$ rad/s. Six candidates scale frequencies by 0.7, 1.0, 1.3 and use damping ratios 0.8, 1.1. The selected profile was scale 1.3, damping ratio 1.1. The full coupled model does not necessarily have the isolated axis poles.

**Evidence:** independent body PD stood in 12/12 versus V3's 10/12 on one separate validation set. The candidate was tuned using development cases; the selected gains were frozen before validation. The result indicates body PD is a serious baseline, not that it universally outperforms LQR.

Sources: [Matched body PD](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/test/body-pd-ablation/controllers/body_pd.py) and [independent pole placement](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/test/independent-body-pd/docs/body_pd_pole_study.md).

## 8. Matched DLQR tuning

**Question:** did independent body PD outperform V3 because it received a separate gain search, or because its controller structure is inherently better? Test DLQR with an equal candidate count and identical development cases.

Relative to V3, the six candidate DLQR designs use a global wrench-scale factor $a\in\{0.75,1,1.5\}$ and a velocity-cost factor $b\in\{0.5,2\}$:

$$
Q_{\mathrm{pose}}=Q_{\mathrm{pose,V3}},\quad
Q_{\mathrm{velocity}}=bQ_{\mathrm{velocity,V3}},\quad
R=R_{\mathrm{V3}}/a^2.
$$

Recompute the full DARE gain for each candidate. Six candidates on seven development cases produce 42 runs. Choose by standing count, then survival, then capped mean peak tilt. Freeze the winner before 36 fresh validation runs (three controllers, 12 cases).

The selected profile was $a=1$, $b=0.5$: same wrench cost as V3 and half the velocity cost. The direct roll-rate gain decreased from 9.605 to 7.534 N m s/rad, with changes elsewhere in the gain matrix.

| Controller | Standing / 12 | Survived / 12 |
|---|---:|---:|
| Frozen V3 | 9 | 10 |
| Independent body PD | 10 | 10 |
| Selected DLQR | 8 | 9 |

Standing requires a completed trial, no fall/rattle/stop, final absolute roll and pitch within 5°, and height error within 30 mm. Surviving does not prove posture recovery. The earlier 12/12 PD result used a different validation set; the two counts must not be directly combined.

**Conclusion:** a fairer search did not establish a general DLQR advantage. Equal candidate count does not imply equal historical search effort or equally expressive choices. Failure-diagnostic traces are useful for understanding why particular cases failed; they are not independent validation.

Source: [Matched tuning design](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/test/matched-dlqr-tuning/docs/matched_dlqr_study.md) and [published 78-run results](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/test/matched-dlqr-tuning/docs/noor_handoff_2026-12-29.md).

## 9. V3+integral and body PID (add-on integral control)

**Goal:** compensate constant load disturbances without changing the existing proportional and derivative feedback gains. Integrate the actual-minus-desired errors on height, roll and pitch. Let $E\in\mathbb R^{3\times12}$ select state entries 3, 4 and 5.

$$
\xi_{k+1}=\xi_k+T_sEx_k,
\qquad \xi\in\mathbb R^3.
$$

For the add-on integral branch, $K_I$ is constructed from the original controller's direct pose gains on those axes. Let $S\in\mathbb R^{6\times3}$ inject the three values into wrench entries 3, 4 and 5:

$$
K_I^{\mathrm{diag}}=\operatorname{diag}\left(
\frac{K_{3,3}}{T_i},\frac{K_{4,4}}{T_i},\frac{K_{5,5}}{T_i}\right),\qquad
w_{\mathrm{des}}=w_0-Kx-SK_I^{\mathrm{diag}}\xi.
$$

$T_i$ is the integral time in seconds. Selected values were 1 s for V3+integral and 0.5 s for body PID. If a load pushes the body below its reference, the height error is negative. Its integral becomes negative, so $-K_I\xi$ requests extra upward force even after the instantaneous height error approaches zero.

**Anti-windup:** integrate only if all four feet support, allocation does not become constrained for that command, and the requested torque is unchanged by clipping. Clamp the three integral-wrench components to magnitudes 120 N, 15 N m and 15 N m. This prevents unbounded accumulation but is not a proof of nonlinear stability.

| Eight load cases | Largest absolute height error (mm) | Largest tilt (deg) |
|---|---:|---:|
| V3 | 17.1 | 5.95 |
| V3 + integral | 0.09 | 0.12 |
| Body PD | 11.3 | 3.80 |
| Body PID | 0.03 | 0.04 |

All four stood in the same 52/55 official push cases. The stronger follow-up yielded 17/44 for V3 both with and without integration and 19/44 versus 17/44 for body PD versus body PID. These deterministic conditions do not establish a universal robustness benefit.

**Not LQI:** the original $K$ is unchanged and the integral gains are separately constructed and tuned. This is LQR plus an integral term or body PID, depending on the underlying controller.

Source: [Add-on integral implementation](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/test/integral-action/simulation/integral_action.py) and [published integral experiments](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/test/integral-action/experiments/results/noor/integral_action/README.md).

## 10. True discrete linear quadratic integral control (DLQI)

Instead of choosing the additional integral gains separately, include the integrals directly in the plant used for optimal design. The same three error channels are integrated, with the convention actual minus desired:

$$
x_a=\begin{bmatrix}x\\\xi\end{bmatrix}\in\mathbb R^{15},
\qquad
x_{a,k+1}=A_ax_{a,k}+B_au_k,
$$

$$
A_a=\begin{bmatrix}A_d&0_{12\times3}\\ T_sE&I_3\end{bmatrix}
\in\mathbb R^{15\times15},\qquad
B_a=\begin{bmatrix}B_d\\0_{3\times6}\end{bmatrix}
\in\mathbb R^{15\times6}.
$$

The augmented cost is

$$
J_a=\sum_{k=0}^{\infty}(x_{a,k}^{T}Q_ax_{a,k}+u_k^TRu_k),
\quad Q_a=\operatorname{blkdiag}(Q,Q_I),
$$

where the integral-state normalization scales are 0.02 m s, 0.05 rad s and 0.05 rad s; $Q_I$ uses their inverse squares. $R$ uses the V3 wrench scales. Solve the same DARE with $A_a,B_a,Q_a,R$ to obtain

$$
K_a=\begin{bmatrix}K_x&K_I\end{bmatrix}
\in\mathbb R^{6\times15},\quad
K_x\in\mathbb R^{6\times12},\quad K_I\in\mathbb R^{6\times3},
$$

$$
w_{\mathrm{des}}=w_0-K_xx-K_I\xi.
$$

Unlike the add-on, both $K_x$ and $K_I$ are determined jointly by the augmented Riccati solution; $K_I$ may include cross-axis terms. If the constant-disturbance equilibrium is stable, feasible and the integrator is active, $\xi_{k+1}=\xi_k$ implies $Ex=0$. This is why selected steady-state errors can vanish.

The implemented conditional integration freezes at the same contact/constraint/clipping conditions as the add-on. A ray projection of the proposed integral state limits all six components of $K_I\xi$ simultaneously, with cap vector $[30,30,120,15,15,5]$ in N and N m.

The nominal undelayed spectral radius is 0.997993 for DLQI, versus 0.982814 for V3. Both are below one, but DLQI has slower integral modes. No stability claim is made for delayed, saturated or contact-switching dynamics.

Source: [Augmented DARE implementation](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/test/dlqi-kalman/controllers/dlqi.py) and [DLQI checkpoint](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/test/dlqi-kalman/docs/dlqi_kalman_checkpoint.md).

## 11. Kalman filter: estimating the body state

The Kalman filter is an **observer, not a controller**. DLQR or DLQI needs a state vector; a robot cannot directly measure every component of it. The model predicts the motion and sensor measurements correct that prediction.

$$
x_{k+1}=A_dx_k+B_du_k+w_k,\qquad y_k=Cx_k+v_k,
$$

where $w_k$ and $v_k$ are zero-mean process and measurement noise with assumed covariances $W$ and $V$. Here $u_k$ is known input, not the unknown payload disturbance.

- Predict: $\hat x_k^-=A_d\hat x_{k-1}^+ + B_du_{k-1}$, $P_k^-=A_dP_{k-1}^+A_d^T+W$.
- Kalman gain: $L_k=P_k^-C^T(CP_k^-C^T+V)^{-1}$.
- Correct: $\hat x_k^+=\hat x_k^-+L_k(y_k-C\hat x_k^-)$.
- Joseph covariance update: $P_k^+=(I-L_kC)P_k^-(I-L_kC)^T+L_kVL_k^T$.

$\hat x$ is the estimated 12-state vector, $P$ is the 12-by-12 estimation-error covariance, and $L$ is the 12-by-30 gain for the full measurement set.

| Nominal measurement channels | Count |
|---|---:|
| IMU-like roll, pitch, yaw and world angular rates | 6 |
| Joint angle deviations and joint rates | 24 |
| Total | 30 |

The observability matrix is $\mathcal O=[C^T,(CA_d)^T,\ldots,(CA_d^{11})^T]^T$. The committed nominal planted model has rank 10/12 using only the six IMU-like channels and 12/12 using joints plus IMU. The joint-to-body kinematic mapping presumes fixed feet; slip and lift compromise the model.

In the code the filter starts from a zero mean, and the noise covariances are assumed, not hardware-calibrated. Simulation reads named IMU quaternion, gyro and motor sensors, transforms gyro to world axes and uses the previous planned wrench as a proxy for applied wrench. The accelerometer and gyro-bias states are not included.

**Current status:** the initial [DLQI/Kalman branch](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/dlqi-kalman) closes the feedback loop in the ideal linear plant and runs the observer in shadow mode in nonlinear MuJoCo. The subsequent [Kalman feedback branch](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/kalman-feedback) implements nonlinear zero-delay estimated-body DLQI: the same corrected estimate is used for the wrench law and height/roll/pitch integrators, with no exact-body-state fallback. The allocator still uses simulator contact geometry, stance detection and joint bias. It is not a fully sensor-only hardware controller, a calibrated estimator, or a validated nonlinear LQG system. See the [matched protocol](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/test/kalman-feedback/docs/kalman_feedback.md).

Source: [Kalman code](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/test/dlqi-kalman/controllers/standing_kalman.py) and [shadow observer](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/test/dlqi-kalman/simulation/standing_observer.py).

## 12. Evidence and limits of the current research

**Ideal linear checkpoint:** an unknown constant wrench equivalent to a 5 kg rear load (offset -0.10 m) was applied, plus a 60 N lateral 0.1 s pulse. This is the *unchanged nominal linear plant* with an added disturbance wrench; it does not model payload-induced mass/inertia changes or nonlinear contacts. Errors are averaged over the final two seconds of a 12 s run.

| Feedback | Height error (mm) | Pitch error (deg) |
|---|---:|---:|
| V3, exact state | -8.0751 | -2.9251 |
| DLQI, exact state | -0.0002 | -0.0001 |
| DLQI, Kalman estimate | -0.0484 | -0.0345 |

For the estimated-state trial, the late-window pitch RMSE was 0.0359°, versus 0.2846° for raw noisy pitch; height-estimation RMSE was 0.0601 mm. These are seeded, idealized linear results under assumed covariances, not real sensor specifications. The nine-case nonlinear DLQI protocol and shadow-observer study are implemented in the earlier branch. A subsequent eight-condition exact/estimated-body nonlinear screen and plotting tools are implemented on the Kalman feedback branch. The public evidence index distinguishes archived data from local runs pending review. This reference deliberately does not include unpublished nonlinear measurements.

| Controller family | Main strength | Main limitation |
|---|---|---|
| Joint PD + gravity | Lightweight local joint feedback | Indirect body regulation |
| V1 DLQR | Coordinated body-state feedback | Fixed floor reference, four planned feet |
| V2 DLQR | Foot-relative position and stance forces | Unknown-load sag, contact transitions |
| V3 DLQR | Higher vertical stiffness | Persistent load errors still possible |
| Body PD | Direct body control with diagonal gain | No explicit cross-axis design |
| V3+I / body PID | Constant-disturbance rejection | Separately tuned integral gain |
| DLQI | Joint optimal design of state and integral gains | Additional slow modes, constraints, delays |
| Kalman observer | Combines prediction and sensor correction | Model/noise/contact assumptions |

**Scientific interpretation.** Peak relative tilt is not absolute tilt; zero measured recovery time means the threshold was not exceeded. A standing count is not a success probability. Compare effort and final errors only for valid completed comparable trials. Retain falls, solver stops and protocol-invalid rows separately. No universal controller ranking is justified.

**Next research steps:** align heading/reference frames; use controlled flat-floor and friction tests; identify actuator latency, dry friction and inertia; validate delay-aware designs; evaluate contact-aware estimation with noisy sensors and bias; then pursue supervised hardware commissioning under a separate safety review.

Source: [Archived linear metrics and full gain matrices](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/test/dlqi-kalman/experiments/results/2026-12-30/dlqi_kalman_linear/summary.json).

## 13. Reproduce and locate the implementations

Use the shared [Ubuntu setup](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#1-clone-and-set-up-ubuntu). Each branch's README explains its complete command sequence and limitations. Begin from an existing clean checkout (save or stash changes before switching).

```bash
cd ~/go2-lqr-research
git status
git fetch origin
git switch test/dlqi-kalman
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
RUN="results/lqi_kalman_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$RUN"
python3 -m experiments.lqi_kalman_linear --output "$RUN/linear"
python3 -m experiments.lqi_kalman_study --output "$RUN/mujoco"
```

For the rear-load DLQI simulation viewer:

```bash
python3 -m experiments.lqi_kalman_study --show dlqi --case rear_static
```

| Branch (click to open) | Primary controller file |
|---|---|
| [PD baseline](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/feature/pd-standing-baseline) | `controllers/joint_pd.py` |
| [V1 prototype](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/feature/lqr-standing-prototype) | `controllers/wrench_lqr.py` |
| [V2 contact-aware](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/lqr-v2) | `simulation/lqr_v2.py` |
| [V3 tuning](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/lqr-v2-tuned) | `experiments/lqr_v2_axis_study.py` |
| [Matched body PD](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/body-pd-ablation) | `controllers/body_pd.py` |
| [Independent body PD](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/independent-body-pd) | `controllers/body_pd_poles.py` |
| [Matched DLQR](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/matched-dlqr-tuning) | `controllers/dlqr_tuning.py` |
| [Integral action](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/integral-action) | `simulation/integral_action.py` |
| [DLQI / Kalman](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/dlqi-kalman) | `controllers/dlqi.py`, `controllers/standing_kalman.py` |
| [Estimated-body DLQI](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/kalman-feedback) | `controllers/estimated_feedback.py`, `simulation/kalman_feedback.py`, `experiments/kalman_feedback_study.py` |

For current MuJoCo demonstrations and exact/estimated comparison, use the [simulation and recording guide](docs/demo_guide.md). For data availability and reproducibility, use the [results guide](docs/results_guide.md).

The mathematical reference is based on the committed project source and published simulation results as of the checkpoint date. The repository index preserves the original branches and historical documentation. No controller gain is changed by this reference.
