# -*- coding: utf-8 -*-
"""w4_1p2_curve.py -- 1.2 可辨识性曲线（protocol 先行：results/w4_1p2_identifiability/protocol.md）

回答：1.2 的 partial/negative（主判据 ΔR²≥0.3 失败、E 天花板 0.127）是**窗数伪影**还是
**结构上限**。两条曲线都只读 E1 冻结语料：
- bootstrap：固定 T=60，窗数 N=12/48/240（有放回），3 reps；
- segmentation：N=12/48/240 对应窗长 60/15/3（同一段轨迹切分）。
估计器/响应指标/split 与 1.2 v2 完全一致；不重采数据、不覆盖既有 result。
"""
import json
import sys
from pathlib import Path

import numpy as np
import torch

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "w4_1p2_identifiability"
E2 = ROOT / "results" / "causal_yaw90_e2"
CORE = Path(r"C:\Users\Administrator\Downloads\CausalPhi_CVPR\core")
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(CORE))

from module2_control import estimate_corpus_base_matrices_control  # noqa: E402

CH = ["joint_pan", "joint_lift", "joint_elbow", "joint_wrist_flex", "joint_wrist_roll",
      "joint_gripper", "pos_x", "pos_y", "pos_z", "vel_x", "vel_y", "vel_z",
      "roll", "pitch", "yaw", "rate_x", "rate_y", "rate_z",
      "com_x", "com_y", "com_z", "torque_x", "torque_y", "torque_z",
      "rotor_0", "rotor_1", "rotor_2", "rotor_3"]
M = len(CH)
TRAIN, VAL, HELD = list(range(0, 32)), list(range(32, 40)), list(range(40, 50))
N_LIST = (12, 48, 240)
REPS = 3


def one_step_r2(G0, G1, xs):
    V0 = torch.eye(M, dtype=torch.float64) - torch.from_numpy(G0)
    A = torch.linalg.inv(V0) @ torch.from_numpy(G1)
    r2s = []
    for n in range(xs.shape[0]):
        x = xs[n]
        for t in range(x.shape[0] - 1):
            pred = A @ x[t]
            true = x[t + 1]
            ss = ((true - pred) ** 2).sum() / ((true - true.mean()) ** 2).sum()
            r2s.append(1.0 - float(ss))
    return float(np.mean(r2s))


def identify(windows):
    _, _, G0, G1 = estimate_corpus_base_matrices_control(
        windows, channel_names=CH, lmbda_law=0.05, integrator_prior=True)
    return G0.numpy(), G1.numpy()


def windows_for(dstd, meta, cfgs, n_windows, family, rep, seed):
    out = {}
    for c in cfgs:
        base = dstd[meta == c]
        if family == "bootstrap":
            rng = np.random.default_rng(seed * 1000 + n_windows * 37 + rep)
            w = base[rng.integers(0, len(base), size=n_windows)]
        elif family == "segmentation":
            k = n_windows // len(base)
            L = base.shape[1] // k
            w = base.reshape(len(base), k, L, base.shape[2]).reshape(-1, L, base.shape[2])
        else:
            raise ValueError(family)
        out[c] = torch.from_numpy(w.astype(np.float64)).unsqueeze(-1)
    return out


def pooled(wins, cfgs):
    return torch.cat([wins[c] for c in cfgs], dim=0)


def edge_mse(gmaps, ref):
    err = tot = 0.0
    for c in HELD:
        for k in (0, 1):
            err += float(np.sum((gmaps[c][k] - ref[c][k]) ** 2))
            tot += float(np.sum(ref[c][k] ** 2))
    return err / tot if tot else float("nan")


def evaluate_seed(seed):
    z = np.load(E2 / ("seed_%d" % seed) / "long_steps.npz")
    post = torch.from_numpy(z["post"].astype(np.float64))
    fact = torch.from_numpy(z["factual"].astype(np.float64))
    meta = z["metadata"][:, 0].astype(int)
    delta = post - fact
    mu = delta.mean(dim=(0, 1), keepdim=True)
    sd = delta.std(dim=(0, 1), keepdim=True).clamp(min=1e-9)
    dstd = ((delta - mu) / sd).numpy()
    conditions = json.loads((E2 / ("seed_%d" % seed) / "schema.json")
                            .read_text(encoding="utf-8"))["conditions"]
    contexts = np.array([[1., *c["target"][:5], c["height"]] for c in conditions])

    orig = {c: torch.from_numpy(dstd[meta == c].astype(np.float64)).unsqueeze(-1)
            for c in range(50)}
    orig_graphs = {c: identify(orig[c]) for c in range(50)}
    e_orig = float(np.mean([one_step_r2(*orig_graphs[c], orig[c]) for c in HELD]))
    g0p, g1p = identify(pooled(orig, list(range(40))))
    a_orig = float(np.mean([one_step_r2(g0p, g1p, orig[c]) for c in HELD]))
    print("seed=%d original E=%.5f A=%.5f" % (seed, e_orig, a_orig), flush=True)

    store, cells = {}, []
    for family, reps in (("bootstrap", REPS), ("segmentation", 1)):
        for n in N_LIST:
            for rep in range(reps):
                wins = windows_for(dstd, meta, list(range(50)), n, family, rep, seed)
                graphs = {c: identify(wins[c]) for c in range(50)}
                store[(family, n, rep)] = graphs
                e_self = float(np.mean([one_step_r2(*graphs[c], orig[c]) for c in HELD]))
                gp0, gp1 = identify(pooled(wins, list(range(40))))
                a_pool = float(np.mean([one_step_r2(gp0, gp1, orig[c]) for c in HELD]))
                B = {}
                for i in range(M):
                    for j in range(M):
                        for k in (0, 1):
                            v = np.array([graphs[c][k][i, j] for c in TRAIN])
                            B[(k, i, j)] = np.linalg.lstsq(contexts[TRAIN], v, rcond=None)[0]

                def pred(cfg):
                    g0 = np.array([[contexts[cfg] @ B[(0, i, j)] for j in range(M)]
                                   for i in range(M)])
                    g1 = np.array([[contexts[cfg] @ B[(1, i, j)] for j in range(M)]
                                   for i in range(M)])
                    return g0, g1
                b_r2 = float(np.mean([one_step_r2(*pred(c), orig[c]) for c in HELD]))
                cells.append(dict(family=family, N=n, rep=rep, E_self_r2=e_self,
                                  A_pool_r2=a_pool, B_lstsq_r2=b_r2,
                                  B_minus_A=b_r2 - a_pool, edge_mse_vs_ref=None))
                print("seed=%d %s N=%d rep=%d E=%.4f A=%.4f B=%.4f"
                      % (seed, family, n, rep, e_self, a_pool, b_r2), flush=True)

    ref = store[("bootstrap", 240, 0)]
    for cell in cells:
        if cell["family"] == "bootstrap":
            cell["edge_mse_vs_ref"] = edge_mse(store[(cell["family"], cell["N"], cell["rep"])], ref)
    return dict(seed=seed, original=dict(E_self_r2=e_orig, A_pool_r2=a_orig), cells=cells)


def main():
    assert (OUT / "protocol.md").exists(), "protocol 必须先落盘"
    if (OUT / "result.json").exists():
        raise RuntimeError("Refusing overwrite")
    seeds = [1106, 1107, 1108]
    rows = [evaluate_seed(s) for s in seeds]

    def mean_cell(family, n, key):
        vals = [c[key] for r in rows for c in r["cells"]
                if c["family"] == family and c["N"] == n]
        return float(np.mean(vals))

    summary = {family: {n: dict(E_self_r2=mean_cell(family, n, "E_self_r2"),
                                A_pool_r2=mean_cell(family, n, "A_pool_r2"),
                                B_lstsq_r2=mean_cell(family, n, "B_lstsq_r2"),
                                B_minus_A=mean_cell(family, n, "B_minus_A"))
                        for n in N_LIST}
               for family in ("bootstrap", "segmentation")}
    bs, seg = summary["bootstrap"], summary["segmentation"]
    d_e = bs[240]["E_self_r2"] - bs[12]["E_self_r2"]
    monotone = bs[12]["E_self_r2"] < bs[48]["E_self_r2"] < bs[240]["E_self_r2"]
    verdict = ("window_count_artifact" if (d_e >= 0.05 and monotone)
               else "structural_ceiling" if d_e < 0.02 else "mixed")
    deltas = {"%s_N%d" % (f, n): summary[f][n]["B_minus_A"]
              for f in ("bootstrap", "segmentation") for n in N_LIST}
    e_orig = float(np.mean([r["original"]["E_self_r2"] for r in rows]))
    a_orig = float(np.mean([r["original"]["A_pool_r2"] for r in rows]))
    report = dict(
        task="1.2 identifiability curve: 12/48/240 windows x response R2",
        protocol="results/w4_1p2_identifiability/protocol.md",
        seeds=rows, summary=summary,
        original_12window=dict(E_self_r2=e_orig, A_pool_r2=a_orig),
        verdict=dict(classification=verdict,
                     bootstrap_delta_E_240_minus_12=d_e,
                     bootstrap_monotone=bool(monotone),
                     segmentation_delta_E=seg[240]["E_self_r2"] - seg[12]["E_self_r2"],
                     edge_mse_bootstrap={str(n): mean_cell("bootstrap", n, "edge_mse_vs_ref")
                                         for n in N_LIST}),
        primary_gate=dict(delta_r2_by_cell=deltas,
                          reachable_0p3=bool(max(deltas.values()) >= 0.3),
                          max_delta_r2=float(max(deltas.values()))),
        note="bootstrap 固定 T=60 只变窗数；segmentation 变窗数同时缩短窗长（T=60/15/3），"
             "后者作敏感性。原口径 E_self/A_pool 与 1.2 v2 同式，可与 0.12659/0.17777 对照。")
    (OUT / "result.json").write_text(json.dumps(report, ensure_ascii=False, indent=2),
                                     encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=1))
    print("VERDICT", verdict, "dE=%.4f" % d_e, "gate_reachable", report["primary_gate"]["reachable_0p3"])


if __name__ == "__main__":
    main()
