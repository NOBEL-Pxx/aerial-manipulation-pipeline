# R2 Stage 3 Paper Fidelity Matrix

Paper: Darwin Liu, Tamas Keviczky, Sihao Sun, “Contact-Aware NMPC for an Aerial Manipulator,” arXiv:2609.11661, RA-L 2026, DOI `10.1109/LRA.2026.3748692`.

This matrix distinguishes **what was reproduced** from **what is an independent engineering assumption**. It is not a claim of exact reproduction.

| Dimension | Paper / stated target | Stage 3 implementation | Status |
|---|---|---|---|
| State dimension | 15 | 15 | MATCH |
| Input dimension | 5 | 5 equivalent rotor thrust + joint command | PARTIAL: input is thrust, not rotor speed |
| Horizon | 20 | 20 | MATCH |
| Prediction step | 0.05 s | 0.05 s | MATCH |
| Outer loop | 100 Hz | logical 100 Hz; actual solve 0.7–1.1 s | **NOT REAL-TIME** |
| Integrator | not specified | RK4 | independent choice |
| NMPC solver | acados (requested Stage 3 environment) | CasADi `Opti` + Ipopt | **DEVIATION: ACADOS_NOT_USED** |
| Rotor model | paper [21], unknown coefficients | standard quadrotor, `kappa=0.02 m`, `s=[+,-,+,-]`, 0–4 N | **ASSUMED_FOR_REIMPLEMENTATION** |
| Rotor input | rotor speed `omega_p` | equivalent thrust `f` | **INPUT_EQUIVALENT_THRUST** |
| Plant inertia | paper CAD | `I_B=diag(0.0032,0.0032,0.0054)` kg·m² | **ASSUMED** |
| Total mass | paper CAD | 0.828 kg | **ASSUMED** |
| `Qp,B` | `diag(0.2,0.2,0.5)` | same | MATCH |
| `Qq,B` | `diag(0.5,0.5,100)` | same | MATCH |
| `Qv`, `Qomega` | `I` | `I` | MATCH |
| `Qeta` | `1e-3` | `10.0` | **DEVIATION: numerical regularization** |
| `Qetadot` | `0.1` | `1.0` | **DEVIATION** |
| `Qu` rotor | `0.6` | `0.6` | MATCH |
| `Qu` joint | `1.0` | `0.1` | **DEVIATION** |
| `Qp,E`, `Qn,E` | `200 I` | `200 I` in G1-A/B; disabled in G1-C | **VARIANT** |
| Arm gains | `kp=400`, `kd=30` | `kp=4.0`, `kd=0.2`, torque 0.5 N·m | **JOINT_SERVO_GAIN_SCALED_FOR_ENGINEERING_MODEL** |
| Position INDI | Eq (16), 500 Hz, 3 Hz LPF | implemented, 0.002 s logical, 3 Hz | MATCH in form; not hard real-time |
| Attitude INDI | Eq (17), 500 Hz, 6 Hz LPF | implemented, 0.002 s logical, 6 Hz | MATCH in form; not hard real-time |
| CINDI structure | full coupling | `M12`, `M13`, `M23` retained | PARTIAL: prediction lacks arm reaction |
| Contact force estimator | Eq (11) | implemented and executed; RMSE 3.421 N over 1,674 true-contact samples (1.343 N in 11.5–14 s window) | **PARTIAL: IMPLEMENTED, NOT ACCURATE** |
| G2 1 N contact | paper reference | executed 20 s; failed at 5.499 s unintended contact; no controlled 1 N hold | **FAILED_CONTROL_INTEGRATION** |
| Contact-aware NMPC | Eq (9)(10)(12), `Q_f=2.0`, `kp_c=2.0` | implemented; `f_n_hat`, `f_ref`, `i_c` parameterized | **PARTIAL: RUN, NOT VALIDATED** |
| External force oracle | not allowed in formal run | not used | COMPLIANT |
| Independent yaw injection | forbidden | not used | COMPLIANT |
| FRA 10 N / 15 deg | not the Stage 3 target | not used | COMPLIANT |

## Fidelity labels

| Label | Value |
|---|---|
| `G0_PAPER_PARAMETER_FIDELITY` | `PARTIAL` |
| `NMPC_PAPER_FIDELITY` | `PARTIAL` |
| `INDI_PAPER_FIDELITY` | `PARTIAL` |
| `CONTACT_ESTIMATOR_FIDELITY` | `PARTIAL_IMPLEMENTED` |
| `G2_TASK_FIDELITY` | `FAILED_CONTROL_INTEGRATION` |
| `OVERALL` | `INDEPENDENT_PAPER_REIMPLEMENTATION` / `PAPER_FIDELITY_LIMITED` |

## What would be required for full fidelity

1. Paper CAD mass/inertia and rotor geometry/thrust coefficients.
2. Rotor-speed input mapping rather than equivalent thrust.
3. Exact Table I weights without numerical regularization.
4. Arm reaction term in the NMPC prediction.
5. Paper Eq (11) external-force estimator and contact-aware constraints.
6. Hard real-time 100 Hz / 500 Hz execution, or an explicitly downscheduled equivalent.

Until those exist, any positive result is an engineering positive for an independent implementation, not a reproduction of the authors’ experiment.
