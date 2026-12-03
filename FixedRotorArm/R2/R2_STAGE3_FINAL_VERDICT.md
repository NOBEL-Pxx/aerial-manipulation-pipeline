# R2 Stage 3 Final Verdict

## 1. Headline

Stage 3 produced the first genuine underactuated **no-contact** closed-loop positive for this independent implementation:

- The yaw row of the rotor allocation matrix is no longer zero: `tau_z = [0.02,-0.02,0.02,-0.02] @ f_rotor`.
- `rank(H) = 4`, `rank(H4) = 4`, `cond(H4) = 50`; yaw authority at hover is `±0.1575 N·m`.
- CA-NMPC and whole-body INDI both execute in the loop, with MuJoCo actuator dynamics and 0–4 N saturation.
- G1-A (hover), G1-B (lateral transfer), and G1-C (joint motion in flight) meet the pre-registered engineering thresholds under the declared variants.

G2 was implemented and executed, but **failed**. It is not a contact-task pass, and it is not a reproduction of the authors’ 10 N / 15° FRA task.

## 2. Status vector

| Code | Value | Evidence |
|---|---|---|
| `G1_CLOSED_LOOP_PASS` | `PASS_WITH_DECLARED_VARIANTS` | `R2_STAGE3_G1_RESULTS.csv` |
| `G2_CONTACT_TASK_PASS` | `FAIL` | `R2_STAGE3_G2_RESULTS.csv`, `R2_STAGE3_G2_SUMMARY.json` |
| `IMPLEMENTATION_BLOCKED` | `NO` | Eq (11) estimator and contact-aware NMPC were executed |
| `G2_CONTROL_INTEGRATION_FAILURE` | `YES` | altitude collapse and unintended wall contact before the force phase |
| `MODEL_STRUCTURAL_FAILURE` | `NO_FOR_CONTROL_ALLOCATION` | `R2_STAGE3_MODEL_STRUCTURE_AUDIT.md` |
| `PAPER_FIDELITY_LIMITED` | `YES` | `R2_STAGE3_PAPER_FIDELITY_MATRIX.md` |
| `NMPC_SOLVER` | `ACADOS_NOT_USED` | CasADi `Opti` + Ipopt, 0.2–0.7 s per solve |
| `G0_ENGINEERING_VALIDITY` | `PARTIAL` | `R2_STAGE3_G0_ENGINEERING_VALIDATION.json` |
| `G0_PAPER_PARAMETER_FIDELITY` | `PARTIAL` | same |

The statuses are simultaneous: the no-contact engineering loop passed, the contact task failed, and paper fidelity remains limited.

## 3. G1 numbers

| Case | Task | Result | Max position error | Final position error | Max attitude | Saturation |
|---|---|---|---|---|---|---|
| G1-A | 3 s hover | PASS | 5.75e-3 m | 5.74e-3 m | 3.48° | 0 |
| G1-B | 0.10 m lateral transfer | PASS | 6.35e-2 m | 8.20e-3 m | 3.52° | 0 |
| G1-C | joint −90° → −60° in flight | PASS | 3.59e-2 m | 3.59e-2 m | 0.145° | 0 |

All three have zero NMPC failures, allocation residual at `1.78e-15`, finite states, and no divergence.

### G1 variants that must not be hidden

1. **G1-C uses `use_ee=False`.** With the end-effector cost enabled, the 4 s run failed: 40.29° attitude, 1213 saturated samples, allocation residual 2.35. The first anomaly is at `t = 2.035 s`, sample 1017: one rotor saturates, allocation residual jumps from ~0 to 6.2e-3 and then grows (see `R2_STAGE3_FIRST_FAILURE_TRACE.csv`). This is recorded as a variant, not as the full paper cost.
2. **The 100 Hz / 500 Hz loops are logical schedules.** A 3–4 s simulation takes 200–365 s wall time. No hard real-time claim is made.
3. **The plant is an engineering model.** `kappa=0.02 m`, `I_B=diag(0.0032,0.0032,0.0054)`, `m=0.828 kg`, and the arm gains are assumed or scaled.
4. **State feedback is MuJoCo truth.** The label is `IDEAL_STATE_FEEDBACK_ENGINEERING_TEST`. Each G1 `.pkl` summary now stores the model SHA-256, source SHA-256, initial state, and frozen run parameters.

## 4. G0 result

`G0_ENGINEERING_VALIDITY = PARTIAL`, not PASS. The passing checks are mass/inertia, hover trim, full-rank allocation, motor lag/saturation, differential torque sign, free-base joint reaction, contact normal force vs penetration, and finite states.

The two declared gaps are:

- Strict momentum conservation during joint motion remains `NOT_PROVEN`; hover momentum is ~2.1e-13 kg·m/s and is stable under a 1 ms → 0.5 ms step change, but that does not prove the joint-motion case.
- Friction direction/slip is `NOT_PROVEN`.

Therefore G1 is an engineering positive on a partially validated plant, not a certified G0 pass.

## 5. G2 result: executed, failed

Run: 20.0 s, 10,000 control samples at 500 Hz, wall time 722.74 s, model hash `f3b5576d…`, source hash `stage3_g2.py = 2183cdc6…`.

All four formal sub-gates are false:

| Sub-gate | Value | Metric |
|---|---|---|
| `CONTACT_ESTIMATION_PASS` | FALSE | estimate RMSE 3.421 N over all true-contact samples (threshold 0.30); 11.5–14 s window 1.343 N |
| `FORCE_TRACKING_PASS` | FALSE | force RMSE 3.345 N; mean 2.290 N; max true force 35.55 N |
| `CONTACT_RELEASE_PASS` | FALSE | release-window max force 7.661 N; 73 contact samples; 6 recontacts |
| `FULL_G2_TASK_PASS` | FALSE | max attitude 34.51°; altitude minimum base 0.602 m |

NMPC did not fail numerically: 0/10,000 samples returned a failed solve. The failure is physical/control integration, not solver divergence. End-effector position RMSE is 0.268 m (max 0.506 m), dominated by the altitude collapse and impacts.

### First failure and its direct evidence

The first unintended wall contact occurred at `t = 5.499 s`, while the reference had not yet reached the wall:

- base `z = 0.8456 m` (initial 1.0 m), `p_e_x = 0.2908 m`, `p_e_ref_x = 0.2586 m`;
- true normal force `8.229 N` on the first contact sample, rising to `8.486 N`;
- attitude had already exceeded 12° at `t = 4.351 s`, and the first motor saturation flag appeared at `t = 4.703 s`; 865/10,000 samples (8.65%) carried a saturation flag;
- the 500 Hz samples around `4.351 s` and `5.499 s` are appended to `R2_STAGE3_FIRST_FAILURE_TRACE.csv` under `G2_ALTITUDE_CONTACT_FAIL`;
- base altitude continued to collapse to `0.602 m` at `10.951 s` (end-effector minimum `0.496 m` at `10.805 s`); maximum attitude reached `34.51°` at `17.757 s`; maximum true normal force `35.55 N` at `17.789 s`.

The contact was therefore not a commanded 1 N touch. The vehicle lost altitude while pitching into the approach, the arm struck the wall, and the rest of the run is impact-dominated. Force RMSE and estimator RMSE computed on this trace are not evidence about the force-tracking controller.

### What worked in G2

- Eq (11) force estimator is implemented and runs from MuJoCo acceleration plus actuator thrust; the formal controller does not read MuJoCo contact force truth.
- Contact-aware NMPC parameters (`f_n_hat`, `f_ref`, `i_c`) and the approach—hold—retract state machine execute.
- The failure is localized before meaningful force tracking, so it does not justify a weight sweep.

## 6. First failure that was actually diagnosed (G1)

The earlier G1-B failure (“reference y, actual x”) was traced to two implementation errors, not to the plant:

1. The `b1/b2` desired-attitude construction inverted roll/pitch for a lateral thrust command.
2. Using predicted node `X[:,1]` for `a_des` injected a one-step attitude transient at hover.

The final interface uses direct roll/pitch desired attitude and current-state `u0`; G1-B then reached 0.1058 m for a 0.10 m reference. The G1-C end-effector failure at 2.035 s is retained as a separate, unresolved coupling pathology.

## 7. What can and cannot be claimed

**Can claim**

- A full-rank four-rotor yaw allocation exists in the Stage 3 model.
- An independent 15-state/5-input/N=20/dt=0.05 CA-NMPC and a 500 Hz-logical whole-body INDI execute a no-contact closed loop.
- G1-A/B/C meet frozen engineering thresholds under the stated variants.
- The model has no unresolved control-allocation rank defect.
- G2’s contact stack was implemented and executed once end-to-end; the first failure is localized at 5.499 s.

**Cannot claim**

- A passed G2 contact—hold—retract task.
- Exact reproduction of the paper’s experiment.
- Real-time 100 Hz/500 Hz execution.
- acados-based NMPC; the runs use CasADi/Ipopt (`ACADOS_NOT_USED`).
- A passed G0 with strict momentum/friction proof.
- That the G1-C end-effector-cost failure is a paper-method success.
- That the G2 force-tracking numbers characterize the paper force controller, because the vehicle never reached a controlled 1 N contact.

## 8. Recommended next action

The next blocking item is not another weight sweep. It is:

1. Fix the altitude/lift coupling during lateral approach: the NMPC prediction lacks the arm reaction and the INDI loop has no altitude-hold margin; reproduce the 4.351 s attitude breach with a diagnostic run that logs predicted vs actual `a_z` and total thrust.
2. Slow or reshape the approach so the reference reaches the wall below the attitude/saturation boundary, then re-run G2 with the same frozen contact thresholds.
3. Only after the unintended contact at 5.499 s is removed, judge Eq (11) estimator and 1 N force tracking on a real commanded contact.

Until then, Stage 3 stands as `G1_CLOSED_LOOP_PASS` + `G2_CONTACT_TASK_PASS=FAIL` + `PAPER_FIDELITY_LIMITED`.
