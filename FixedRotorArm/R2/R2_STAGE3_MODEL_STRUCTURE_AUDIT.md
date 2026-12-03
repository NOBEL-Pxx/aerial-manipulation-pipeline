# R2 Stage 3 Model Structure Audit

## 1. Scope and status

This audit covers the Stage 3 underactuated quadrotor + 1-DoF arm model used for CA-NMPC/INDI. It does not overwrite the Stage 1/2 reports.

## 1.1 Version status table (single source of truth)

| Version | Content | Status |
|---|---|---|
| G0 v1 | initial geometry, base + arm + rotor sites | superseded |
| G0 v2 | rotor geometry, hover trim, joint checks, wall check | superseded |
| G0 v3 | rotor actuator dynamics, 0–4 N saturation, free-base joint reaction | current model predecessor; Stage 3 adds the reaction-torque yaw row |
| Stage 3 model | G0 v3 + `kappa` reaction torque + full 4-rotor yaw allocation | current, `underactuated_arm_stage3.xml` |
| G1 | no-contact closed loop | G1-A/B/C run; see `R2_STAGE3_G1_RESULTS.csv` |
| G2 | 1 N contact | executed 20 s; `FAIL` at unintended contact 5.499 s; see `R2_STAGE3_G2_RESULTS.csv` |
| G3–G5 | later gates | `NOT_RUN` |

The old Stage 2 statement “no rotor actuator / no wall” describes G0 v1/v2 and must not be used to describe G0 v3 or the Stage 3 model.

## 1.2 CSV authenticity check

- `R2_CA_NMPC_G0_G5_RESULTS.csv` is a real CSV: 58 data rows × 7 columns, header `gate,check,status,value,unit,evidence,note`.
- `R2_PAC_FREE_FLIGHT_COMPARISON.csv` is a real CSV (3,290 bytes).
- The specifically named `R2_CA_NMPC_G0_G5_RESULTS (1).csv` was not present on disk during this audit. No HTML page was found under a `.csv` name in the R2 root.
- Policy: an HTML page will not be accepted as an experiment CSV. If such a file is supplied externally, it must be rejected and the data re-exported from the original JSON/log.

| Item | Value |
|---|---|
| Model | `ca_nmpc/model/underactuated_arm_stage3.xml` |
| Model SHA-256 | `f3b5576d73e6da780250ae6c262d5a6980c607733d432824da2c0ab4ccad87fd` |
| Total mass | 0.828 kg |
| Rotor sites | `(±0.35, ±0.35, 0)` m |
| Rotor torque coefficient | `kappa = 0.02 m` (ASSUMED_STANDARD_QUADROTOR) |
| Rotor spin signs | `s = [+1, -1, +1, -1]` |
| Rotor force limit | 0–4 N |
| Actuator lag | first-order filter, `tau = 0.05 s` |
| Wall | plane at `x = 0.30 m`, normal `-x` |

All non-paper rotor parameters are tagged `ASSUMED_FOR_REIMPLEMENTATION`. No independent body yaw torque was injected.

## 2. Complete control-allocation matrix

The physical rotor wrench matrix maps `[f1, f2, f3, f4]` to `[Fx, Fy, Fz, taux, tauy, tauz]`:

\[
H =
\begin{bmatrix}
0 & 0 & 0 & 0\\
0 & 0 & 0 & 0\\
1 & 1 & 1 & 1\\
0.35 & 0.35 & -0.35 & -0.35\\
-0.35 & 0.35 & 0.35 & -0.35\\
0.02 & -0.02 & 0.02 & -0.02
\end{bmatrix}
\]

The relevant square block is:

\[
H_4 =
\begin{bmatrix}
1 & 1 & 1 & 1\\
0.35 & 0.35 & -0.35 & -0.35\\
-0.35 & 0.35 & 0.35 & -0.35\\
0.02 & -0.02 & 0.02 & -0.02
\end{bmatrix}
\]

| Quantity | Result |
|---|---|
| `rank(H)` | 4 |
| `rank(H4)` | 4 |
| Singular values of `H4` | `[2.0, 0.7, 0.7, 0.04]` |
| Condition number of `H4` | 50.0 |
| Yaw torque range, all rotors 0–4 N | ±0.16 N·m |
| Yaw torque range at hover thrust | ±0.1575 N·m |
| Hover zero-yaw residual | `2.78e-17 N·m` |

The previous Stage 3.0 defect was real: without the `kappa` term the yaw row was exactly zero. The rebuilt model now has a full-rank four-rotor allocation, and yaw is produced only through rotor reaction torque.

## 3. Hover trim

Hover trim is computed from the subtree COM offset, not by equal-force allocation alone. At the Stage 3 arm configuration used by the closed-loop runs:

\[
f_{\text{hover}} = [2.03768,\;2.02366,\;2.02366,\;2.03768]\ \text{N}
\]

The residual hover wrench is zero to numerical precision; the G0 validation records position drift `6.35e-14 m` and `qacc` norm `8.13e-13` over 1 s.

## 4. Independent mechanics cross-check

Two force paths were compared at the same state:

1. MuJoCo `general` site actuator path.
2. Per-rotor `mj_applyFT` generalized force path.

| Comparison | Result |
|---|---|
| `qfrc` norm difference | 0.0 |
| `qacc` norm difference | 0.0 |
| Wrench from H vs actuator `qfrc` | identical to 1e-15 |

The earlier `qfrc` difference of 8.2 was caused by passing the full `r × F` torque to `mj_applyFT` while also adding it in `H`. Passing only the pure reaction torque removed the double count. This is recorded as a resolved audit artifact, not a model change.

## 5. Sign and saturation checks

| Check | Result |
|---|---|
| Negative command | clipped to 0 N |
| Command 6 N | actual force 3.96–4.00 N |
| Differential pitch command | `tauy = -0.2898 N·m`, `qacc_y = -88.36 rad/s²`; sign consistent |
| Differential roll command | `qacc_x` sign consistent with `taux` |
| Free-base joint step | `eta` reaches 0.02 rad, base pitch reaction −0.118° |

## 6. What is not established

- Paper CAD inertia, rotor thrust coefficient and rotor geometry are not available. The model is an independent engineering implementation, not an exact paper plant.
- Full friction direction/slip calibration is not independently executed; it remains `NOT_PROVEN`.
- Strict momentum conservation during joint motion is not proven. Hover momentum is bounded at `2.1e-13 kg·m/s`, and changing `dt` from 1 ms to 0.5 ms leaves the residual at the same order. This is recorded as `PARTIAL`, not as a pass.
- Contact normal force vs penetration is established on the wall, but the contact model is not calibrated against the paper.

## 7. Engineering labels

| Label | Value |
|---|---|
| `G0_ENGINEERING_VALIDITY` | `PARTIAL` |
| `G0_PAPER_PARAMETER_FIDELITY` | `PARTIAL` |
| `MODEL_STRUCTURE` | `FULL_RANK_4_ROTOR_ALLOCATION` |
| `ROTOR_PARAMETERS` | `ASSUMED_FOR_REIMPLEMENTATION` |

The model is physically self-consistent for the engineering closed-loop test, but it is not a paper-parameter-identical plant. This limitation propagates to every G1/G2 result.
