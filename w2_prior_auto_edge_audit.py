# -*- coding: utf-8 -*-
"""w2_prior_auto_edge_audit.py -- 1.1 边级 precision 复核（只读审计，不跑新仿真）

读 results/causal_yaw90_e2/seed_{1106,1107,1108}/long_steps.npz（与 w2_prior_auto.py
同口径），对 recall_v2.json 里 12 条一致骨架边逐条复算：
  每 seed 的源系数 b(i→j)、反向系数 b(j→i)、R²；以及若干候选「收紧」判据下
  会保留哪些边（按 seed 求交，与原管线一致）。
输出：results/w2_prior_auto/edge_audit.json（新 schema，拒绝覆盖）。
不改任何已有 result / 脚本 / 上游 core。
"""
import json
import os
from pathlib import Path

import numpy as np

BASE = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
OUT = BASE / "results" / "w2_prior_auto"
DT = 1.0 / 60.0
CH = ["joint_pan", "joint_lift", "joint_elbow", "joint_wrist_flex", "joint_wrist_roll",
      "joint_gripper", "pos_x", "pos_y", "pos_z", "vel_x", "vel_y", "vel_z",
      "roll", "pitch", "yaw", "rate_x", "rate_y", "rate_z",
      "com_x", "com_y", "com_z", "torque_x", "torque_y", "torque_z",
      "rotor_0", "rotor_1", "rotor_2", "rotor_3"]
IDX = {c: i for i, c in enumerate(CH)}
TRUE_EDGES = [("rate_x", "roll"), ("rate_y", "pitch"), ("rate_z", "yaw"),
              ("vel_x", "pos_x"), ("vel_y", "pos_y"), ("vel_z", "pos_z")]
SAME_AXIS = {(IDX[s], IDX[d]) for s, d in TRUE_EDGES}


def load_raw(seed):
    z = np.load(BASE / "results" / "causal_yaw90_e2" / ("seed_%d" % seed) / "long_steps.npz")
    return (z["post"] - z["factual"]).astype(np.float64)


def bivariate(d, i, j):
    """原始单位: j(t) ~ (j(t-1), i(t-1), 1)；返回源系数 b(i->j), R²。"""
    n, t, _ = d.shape
    x = np.c_[d[:, :-1, j].reshape(-1), d[:, :-1, i].reshape(-1), np.ones(n * (t - 1))]
    y = d[:, 1:, j].reshape(-1)
    c, *_ = np.linalg.lstsq(x, y, rcond=None)
    pred = x @ c
    r2 = 1.0 - np.sum((y - pred) ** 2) / max(np.sum((y - y.mean()) ** 2), 1e-12)
    return float(c[1]), float(r2)


def main():
    raw = {s: load_raw(s) for s in (1106, 1107, 1108)}
    edges = [tuple(e) for e in json.load(
        open(OUT / "recall_v2.json", encoding="utf-8"))["e1_consistent_skeleton_edges"]]

    per_edge = {}
    for src, dst in edges:
        i, j = IDX[src], IDX[dst]
        rows = []
        for s in (1106, 1107, 1108):
            b, r2 = bivariate(raw[s], i, j)
            rev, rev_r2 = bivariate(raw[s], j, i)
            rows.append(dict(seed=s, b=b, r2=r2, rev=rev, rev_r2=rev_r2))
        per_edge["%s->%s" % (src, dst)] = dict(
            per_seed=rows,
            b_min=min(r["b"] for r in rows), b_max=max(r["b"] for r in rows),
            r2_min=min(r["r2"] for r in rows), r2_max=max(r["r2"] for r in rows),
            rev_max=max(r["rev"] for r in rows),
            same_axis=bool((i, j) in SAME_AXIS),
            b_over_dt_min=min(r["b"] for r in rows) / DT,
            b_over_dt_max=max(r["b"] for r in rows) / DT,
            is_true=bool((src, dst) in TRUE_EDGES))

    # ---- 候选收紧判据：按 seed 求交（与原管线同口径）----
    cands = {
        "C0_current": dict(band=(0.5, 2.0), r2_min=0.95, same_axis=False, rev=True),
        "C1_same_axis": dict(band=(0.5, 2.0), r2_min=0.95, same_axis=True, rev=True),
        "C2_r2_099": dict(band=(0.5, 2.0), r2_min=0.99, same_axis=False, rev=True),
        "C3_r2_098": dict(band=(0.5, 2.0), r2_min=0.98, same_axis=False, rev=True),
        "C4_band_0p75_1p25": dict(band=(0.75, 1.25), r2_min=0.95, same_axis=False, rev=True),
        "C5_band_0p9_1p1": dict(band=(0.9, 1.1), r2_min=0.95, same_axis=False, rev=True),
        "C6_same_axis_r2_099": dict(band=(0.5, 2.0), r2_min=0.99, same_axis=True, rev=True),
    }
    evals = {}
    for name, c in cands.items():
        per_seed_sets = []
        for s in (1106, 1107, 1108):
            keep = set()
            for (src, dst) in edges:
                i, j = IDX[src], IDX[dst]
                b, r2 = bivariate(raw[s], i, j)
                rev, _ = bivariate(raw[s], j, i)
                ok = (c["band"][0] * DT <= b <= c["band"][1] * DT
                      and (not c["rev"] or rev < 0)
                      and r2 >= c["r2_min"]
                      and (not c["same_axis"] or (i, j) in SAME_AXIS))
                if ok:
                    keep.add((src, dst))
            per_seed_sets.append(keep)
        inter = set.intersection(*per_seed_sets) if per_seed_sets else set()
        tp = sorted([e for e in inter if e in TRUE_EDGES])
        fp = sorted([e for e in inter if e not in TRUE_EDGES])
        evals[name] = dict(
            params=c, per_seed_counts=[len(x) for x in per_seed_sets],
            edges=["%s->%s" % e for e in sorted(inter)],
            n_edges=len(inter), n_true=len(tp), n_false=len(fp),
            precision=(len(tp) / len(inter)) if inter else None,
            recall_of_true=len(tp) / len(TRUE_EDGES),
            lost_true=["%s->%s" % e for e in TRUE_EDGES if e not in inter])

    res = dict(
        task="1.1 edge-level precision audit (read-only; frozen E1 corpus)",
        created="2026-11-08",
        corpus="results/causal_yaw90_e2/seed_{1106,1107,1108}/long_steps.npz",
        dt=DT, band_current=[0.5 * DT, 2.0 * DT], r2_min_current=0.95,
        n_detected=len(edges), n_true=len([e for e in edges if e in TRUE_EDGES]),
        n_false=len([e for e in edges if e not in TRUE_EDGES]),
        edge_precision_current=len([e for e in edges if e in TRUE_EDGES]) / len(edges),
        per_edge=per_edge,
        candidate_criteria=evals,
        notes="Offline audit of the frozen corpus; no simulation, no change to "
              "recall_v2.json or the pipeline. Candidate criteria are diagnostic "
              "only: adopting one requires a protocol revision + full rerun "
              "(injection validation and identification also consume the edge set).",
    )
    out = OUT / "edge_audit.json"
    if out.exists():
        raise RuntimeError("Refusing overwrite: " + str(out))
    out.write_text(json.dumps(res, indent=2, ensure_ascii=False), encoding="utf-8")

    print("### edges=%d true=%d false=%d precision=%.2f"
          % (res["n_detected"], res["n_true"], res["n_false"], res["edge_precision_current"]))
    print("%-22s %-6s %-7s %-7s %-7s %s" % ("edge", "same", "b/dt lo", "b/dt hi", "R2 min", "is_true"))
    for k, v in per_edge.items():
        print("%-22s %-6s %-7.3f %-7.3f %-7.4f %s"
              % (k, v["same_axis"], v["b_over_dt_min"], v["b_over_dt_max"],
                 v["r2_min"], v["is_true"]))
    print("### candidate criteria (seed-intersection):")
    for name, e in evals.items():
        print("  %-20s n=%d true=%d false=%d prec=%s recall=%.2f per_seed=%s lost=%s"
              % (name, e["n_edges"], e["n_true"], e["n_false"],
                 ("%.2f" % e["precision"]) if e["precision"] is not None else "None",
                 e["recall_of_true"], e["per_seed_counts"], e["lost_true"]))
    print("### saved:", out)


if __name__ == "__main__":
    main()
