# R2 Stage 3 CA-NMPC Implementation

## 1. Implementation identity

| Item | Value |
|---|---|
| Source | `ca_nmpc/stage3_nmpc.py` |
| SHA-256 | `06f72ad2fb901715bdf402800d552795ee63a2d266c9d0d1d6f9c62ba0cca1cc` |
| State dimension | 15 |
| Input dimension | 5 |
| Horizon | `N = 20` |
| Prediction step | `dt = 0.05 s` |
| Outer loop | 100 Hz |
| Integrator | RK4 |
| Solver | CasADi `Opti` + Ipopt |

**Solver deviation:** Stage 3 specified the existing acados environment. The implemented runs use CasADi `Opti` + Ipopt instead. acados was available but not wired in; this is recorded as `ACADOS_NOT_USED`, not silently treated as equivalent.

This is an **independent reimplementation**. It is not a byte-for-byte reproduction of the authors' solver, and the plant parameters differ from the paper.

## 2. State and input mapping

State:

\[
x = [p(3), v(3), q_{wxyz}(4), \omega_b(3), \eta(1), \dot\eta(1)]
\]

- `p`: inertial-frame base position.
- `v`: inertial-frame base linear velocity.
- `q`: `wxyz`, normalized by the dynamics.
- `omega_b`: body-frame angular velocity.
- `eta`, `eta_dot`: arm joint angle and rate.

Input:

\[
u = [f_1, f_2, f_3, f_4, \eta_{cmd}]
\]

The paper input is rotor speed `omega_p`. The current numerical implementation uses an **equivalent single-rotor thrust** per rotor. This is labeled:

`INPUT_EQUIVALENT_THRUST`

`ct = 2e-5 N/(rad/s)^2` and `omega_max = 447.2136 rad/s` are stored as constants, but the `omega -> f` interface is **not** used in the G1 loop. This must not be described as a paper-identical input interface.

## 3. Prediction model

The prediction uses rigid-body translation and a rotor-force wrench:

\[
\dot v = \frac{R(q)[0,0,\sum f_i]^T - m g e_z}{m}
\]

\[
\dot\omega = I_B^{-1}\left(H_4[1{:}4,:]f - \omega\times I_B\omega\right)
\]

with `I_B = diag([0.00320, 0.00320, 0.00540])` kg·m².

The quaternion derivative is the standard `0.5 B(q) omega` form. The joint channel is a servo model:

\[
\ddot\eta = k_p(\eta_{cmd}-\eta) - k_d\dot\eta
\]

with `k_p = 4.0`, `k_d = 0.2`. This is **not** the paper arm gain `400/30`; it is a scaled engineering value for the 2.8e-4 kg·m² joint. See the fidelity matrix.

The current prediction does **not** include the arm reaction force/moment term in the base equations. That is a structural gap of this implementation, not a silent assumption. It limits G1-C fidelity and is the main reason the joint maneuver is treated as a variant test.

## 4. Cost and constraints

Implemented terms:

| Term | Value |
|---|---|
| `Qp` base position | `diag(0.2, 0.2, 0.5)` |
| `Qq` attitude | `diag(0.5, 0.5, 100)` |
| `Qv` | `I3` |
| `Qomega` | `I3` |
| `Qeta` | `10.0` (paper `1e-3`) |
| `Qetadot` | `1.0` (paper `0.1`) |
| `Qu` rotor | `0.6` each |
| `Qu` joint | `0.1` (paper `1.0`) |
| `QpE` end-effector position | `200 I3` |
| `QnE` end-effector direction | `200 I3` |

Constraints:

- `0 <= f_i <= 4 N`
- `-120 deg <= eta_cmd <= +120 deg`

The `Qeta`, `Qetadot`, and joint `Qu` changes are numerical regularization, not paper Table I values. They are logged here and in the fidelity matrix; they are not presented as strict Table I.

## 5. End-effector cost and the G1-C variant

The end-effector position is

\[
p_{ee} = p + R(q)[0.05 + 0.205\cos\eta,\;0,\;-0.205\sin\eta]^T
\]

and the direction is `[cos eta, 0, -sin eta]`.

Two NMPC modes exist:

| Mode | Use |
|---|---|
| `use_ee=True` | G1-A and G1-B: fixed or translating base with a defined end-effector reference |
| `use_ee=False` | G1-C: joint maneuver has no independent end-effector target; moving the EE reference with `eta_ref` produced a 40.3 deg attitude excursion and 1213 saturated samples |

The G1-C pass reported here uses `use_ee=False`. This is a **variant**, not the full paper cost. The failed `use_ee=True` run is retained as `G1-C_EE_FAIL.pkl` and in the first-failure trace.

## 6. Solver behavior

- Warm start: previous `X/U`; first solve uses hover thrust and `eta_ref`.
- Ipopt: `max_iter=60`, `tol=1e-4`, `acceptable_tol=1e-3`.
- Every solve records status, iteration count, solve time, predicted `X/U`.
- Measured first-solve time is about 0.7–1.1 s; subsequent solves are comparable. This is **not hard real-time 100 Hz**. The 100 Hz outer loop is a logical schedule; the actual wall-clock execution is slower and is reported per run.

This timing gap is an implementation limitation. G1 results are therefore engineering closed-loop tests, not real-time-certified 100 Hz results.

## 7. Interface tests before closed loop

- One-step and multi-step open-loop prediction were checked against MuJoCo forward integration for hover and known rotor inputs.
- Static hover alone was not used as the only validation; the test includes nonzero rotor differential inputs and different arm angles.
- State dimension, quaternion order, units, and `a/alpha/eta_ddot` extraction were unit-checked.
- The first G1-B failure showed a lateral reference producing x motion. Two causes were found:
  1. The earlier `b1/b2` desired-attitude construction produced the opposite roll/pitch sign for a lateral thrust command.
  2. Using the derivative of predicted node `X[:,1]` injected a one-step attitude transient into INDI at hover.
- The final interface uses a direct roll/pitch desired attitude and the derivative at the current state with `u0`. This removed the hover pitch bias. The G1-B 3 s run then reached `y = 0.1058 m` for a `0.10 m` reference.

## 8. What the NMPC implementation does not claim

- Not a paper-identical 100 Hz real-time NMPC.
- Not a paper-identical rotor-speed input.
- Not a full arm-reaction prediction model.
- Not strict Table I weights.
- The G1-A/B/C passes are `IDEAL_STATE_FEEDBACK_ENGINEERING_TEST`, using MuJoCo state truth, not a sensor-driven hardware reproduction.

## 9. G2 contact-aware variant and observed failure

`stage3_g2.py` adds `ContactNMPC(use_ee=False, q_eta=10.0)` with parameters `p_ref`, `eta_ref`, `f_n_hat`, `f_ref`, and 21-point `i_c`. Each prediction step uses the Eq (10) virtual penetration force and Eq (9) `Q_f=2.0` cost. The 20 s run executes 10,000 control samples with zero Ipopt failures.

The run still fails before a controlled contact: base altitude falls from 1.0 m to 0.8456 m by the first unintended contact at `t = 5.499 s`, then to a minimum of 0.602 m at `10.951 s`; attitude exceeds the 12° gate at `t = 4.351 s`; first motor saturation is at `t = 4.703 s`. The contact-aware NMPC is therefore not validated by this run. Details are in `R2_STAGE3_G2_RESULTS.csv` and `R2_STAGE3_FINAL_VERDICT.md`.

