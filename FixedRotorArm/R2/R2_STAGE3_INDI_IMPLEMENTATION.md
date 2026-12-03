# R2 Stage 3 Whole-Body INDI Implementation

## 1. Identity and loop structure

| Item | Value |
|---|---|
| Source | `ca_nmpc/stage3_closed_loop.py` |
| SHA-256 | `2106b40562e71ed0559ec338f49f256c4119de557724b00d505560f64b33e107` |
| Control period | 0.002 s (500 Hz logical) |
| Position channel filter | 2nd-order low-pass, 3 Hz |
| Attitude channel filter | 2nd-order low-pass, 6 Hz |
| Joint acceleration filter | 2nd-order low-pass, 3 Hz |
| Attitude gains | `KQ = 50`, `KW = 15` |

The controller receives the NMPC desired linear acceleration, angular acceleration and joint acceleration, computes an incremental thrust vector and body torque, then allocates to four rotors. The plant executes the real MuJoCo actuator dynamics, including the 0.05 s first-order lag and 0–4 N saturation.

## 2. Implemented equations

The mass matrix is extracted from MuJoCo `qM` and partitioned as:

\[
M = \begin{bmatrix}
M_{11} & M_{12} & M_{13}\\
M_{12}^T & M_{22} & M_{23}\\
M_{13}^T & M_{23}^T & M_{33}
\end{bmatrix}
\]

Position-channel incremental thrust:

\[
t_{cmd} = t_f + M_{11}(a_{des}-a_f) + M_{12}(\alpha_{mpc}-\alpha_f) + M_{13}(\ddot\eta_{des}-\ddot\eta_f)
\]

Attitude-channel incremental torque:

\[
\tau_{cmd} = \tau_f + M_{12}^T(a_{des}-a_f) + M_{22}(\alpha_{cmd}-\alpha_f) + M_{23}(\ddot\eta_{des}-\ddot\eta_f)
\]

where

\[
\alpha_{cmd} = \alpha_{mpc} + K_Q e_q - K_\omega \omega
\]

and `e_q` is the vector part of `q^{-1} q_des`. The desired attitude is built directly from the thrust direction using roll/pitch angles:

\[
\theta = \asin(t_x/\|t\|), \quad \phi = -\asin(t_y/\|t\|)
\]

This replaced an earlier `b1/b2` construction that produced an opposite roll/pitch sign for lateral thrust and caused the G1-B “reference y, actual x” mismatch. The final interface also evaluates `a_des` from the **current state and u0**, not from predicted node `X[:,1]`; that earlier choice injected a one-step pitch bias at hover.

## 3. Allocation and saturation

\[
[f_1,f_2,f_3,f_4]^T = H_4^{-1}[F_{des},\tau_x,\tau_y,\tau_z]^T
\]

Then each rotor is clipped to `[0,4] N`. Allocation residual is `H4 f_clip - wrench_desired`. This residual is a **software allocation residual**, not by itself proof of physical violation. `MOTOR_SATURATION` counts clipped entries.

Logged channels:

- `WRENCH_DESIRED`
- `WRENCH_ALLOCATED`
- `WRENCH_ACTUAL`
- `ALLOCATION_RESIDUAL`
- `MOTOR_SATURATION`
- `ACTUAL_BODY_ACCELERATION`
- `a_filtered`, `alpha_filtered`, `eta_ddot_f`
- `t_cmd`, `tau_f`, `M12`, `M22`, `M23` terms

## 4. Deviations from the paper

| Item | Paper | This implementation | Reason |
|---|---|---|---|
| Arm servo gains | `kp=400`, `kd=30` | `kp=4.0`, `kd=0.2` | joint inertia 2.8e-4 kg·m²; paper gains saturate 2 N·m and drive eta_dot to -8 rad/s |
| Arm torque limit | not stated | 0.5 N·m | engineering limit for the small arm |
| Joint acceleration filter | paper does not specify | 3 Hz added | unfiltered `qacc[6]` reached thousands and produced ±2.2 N·m through `M23` |
| Attitude desired construction | tilt-priority | direct roll/pitch from thrust | fixed the lateral axis sign mismatch |
| `a_des` sampling | paper’s current-state INDI | current state with `u0` | removed predicted-node pitch bias |

These are **engineering adaptations**, not paper-identical CINDI. The full coupling structure (`M12`, `M13`, `M23`) is retained; no coupling term was deleted and no PID force compensation was inserted.

## 5. Known structural gaps

- The NMPC prediction does not include the arm reaction term; the INDI mass matrix does include MuJoCo coupling. This mismatch is visible in G1-C and is why G1-C uses the no-end-effector-cost NMPC variant.
- The 500 Hz loop is a logical schedule. Actual NMPC solves take ~0.7–1.1 s, so wall-clock execution is far slower. No hard real-time claim is made.
- The plant actuator force is read from MuJoCo. This is an ideal-state-feedback engineering test, not a hardware sensor loop.
- The joint servo gain scaling is a substantial deviation; it must be carried into the fidelity matrix.

## 6. Validation observations

- G1-A 3 s: no saturation, allocation residual `1.78e-15`, max attitude 3.48 deg, final position error 5.74e-3 m.
- G1-B 3 s: lateral reference reached 0.1058 m; max position error 6.35e-2 m, final 8.20e-3 m, no saturation.
- G1-C 4 s with `use_ee=False`: max position error 3.59e-2 m, final 3.59e-2 m, max attitude 0.145 deg, no saturation.
- G1-C 4 s with `use_ee=True`: failed with 40.29 deg attitude, 1213 saturated samples, allocation residual 2.35. The failure is an EE-reference/NMPC coupling pathology, not a rotor allocation sign error.

The INDI implementation is therefore operational for the no-contact engineering tests, but it is not a validated paper-faithful whole-body CINDI under all arm motions.

## 7. G2 run: altitude/lift coupling failure

The G2 20 s run keeps the same Eq (16)/(17) structure and adds the Eq (11) force estimate into `ContactINDI`. It does not pass. Base altitude falls to 0.8456 m at `t = 5.499 s` (initial 1.0 m), attitude crosses 12° at `t = 4.351 s`, first rotor saturation appears at `t = 4.703 s`, and the arm unintentionally strikes the wall at 8.229 N while the reference is still 3.2 cm from the contact surface. Minimum base altitude is 0.602 m at `10.951 s`; maximum attitude is 34.51°; maximum true normal force is 35.55 N.

No coupling term was deleted and no PID force compensation was added. The observed failure is an altitude-hold/tilt coupling problem in the NMPC–INDI interface, not evidence that the rotor allocation or INDI algebra is wrong.

