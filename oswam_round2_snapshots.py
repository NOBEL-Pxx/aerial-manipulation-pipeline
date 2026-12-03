# -*- coding: utf-8 -*-
"""oswam_round2_snapshots.py -- 补落 nesting 快照（Judger 2026-11-09 要求）

背景：`oswam_round2_train.py` 的 nesting 检查只在内存里比哈希，没把 3200 轮内的
400/800/1600 快照落盘，报 False 时无法数组级 diff。本脚本独立重跑 3200 轮（同一确定性轨迹），
把三个快照存成 `weights_snap_ep{400,800,1600}.npz`，并做两条验证：

  1. 重跑最终权重 == `weights_ep3200.npz` 的 `state_sha256`（再现性二次确认）；
  2. 三个快照 == `weights_ep{400,800,1600}.npz` 的 `state_sha256`（nesting 可数组级复核）。

**不改 `oswam_round2_train.py`**（它的 SHA 已记进 `result_round2.json`），也不碰留出集。
本次重跑计入训练次数（第 5 次，≤6 上限内），墙钟照记。
用法：python -X utf8 oswam_round2_snapshots.py
"""
from __future__ import annotations

import hashlib
import json
import sys
import time
from pathlib import Path

import numpy as np
import torch

BASE = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
CORE = r"C:\Users\Administrator\Downloads\CausalPhi_CVPR\core"
OUT = BASE / "results" / "oswam_round1"
RUN = OUT / "runs" / "round2"
sys.path.insert(0, str(BASE))
sys.path.insert(0, CORE)

from oswam_round1_train import TCondPriorNet, delta_r2  # noqa: E402
from oswam_round2_train import gate, build, sha256, H, LR, BATCH, SIGMA_LO, SIGMA_HI, N_OUT  # noqa: E402

SNAP_AT = (400, 800, 1600)
FINAL = 3200


def state_of(net):
    return {k: v.detach().cpu().numpy().copy() for k, v in net.state_dict().items()}


def state_hash(sd):
    h = hashlib.sha256()
    for k in sorted(sd):
        h.update(k.encode()); h.update(np.ascontiguousarray(sd[k]).tobytes())
    return h.hexdigest()


def main() -> int:
    t0 = time.perf_counter()
    g = gate()
    if not g["gate_ok"]:
        print("ABORT: 闸门未通过")
        return 1

    Xo, Cm, A = build(True)
    W = len(Xo)
    xmu, xsd = Xo.mean(0), Xo.std(0).clip(1e-2)
    cmu, csd = Cm.reshape(-1, 6).mean(0), Cm.reshape(-1, 6).std(0).clip(1e-6)
    ymu, ysd = A.reshape(-1, 12).mean(0), A.reshape(-1, 12).std(0).clip(1e-6)
    cond_tr = np.concatenate([(Xo - xmu) / xsd, ((Cm - cmu) / csd).reshape(W, -1)],
                             axis=1).astype(np.float32)
    a_tr = ((A - ymu) / ysd).reshape(W, N_OUT).astype(np.float32)

    torch.manual_seed(0)
    net = TCondPriorNet(H)
    opt = torch.optim.Adam(net.parameters(), lr=LR)
    T = torch.from_numpy(cond_tr); Y = torch.from_numpy(a_tr)
    rng = np.random.RandomState(0)
    snaps = {}
    t_tr = time.perf_counter()
    for ep in range(FINAL):
        net.train()
        sig = rng.uniform(SIGMA_LO, SIGMA_HI, size=W).astype(np.float32)
        eps = rng.randn(W, N_OUT).astype(np.float32)
        z = torch.from_numpy(sig[:, None] * eps)
        vt = torch.from_numpy((a_tr - sig[:, None] * eps) / sig[:, None])
        w = torch.from_numpy((sig ** 2).astype(np.float32))
        tvec = torch.from_numpy(sig)
        perm = torch.randperm(W)
        for i in range(0, W, BATCH):
            b = perm[i:i + BATCH]
            e = net(T[b], z[b], tvec[b]) - vt[b]
            loss = (w[b] * (e ** 2).sum(dim=1)).sum() / w[b].sum()
            opt.zero_grad(); loss.backward(); opt.step()
        if (ep + 1) in SNAP_AT:
            snaps[ep + 1] = state_of(net)
    train_wall = time.perf_counter() - t_tr
    net.eval()
    final_sd = state_of(net)
    final_hash = state_hash(final_sd)
    print("[TRAIN] 3200 epochs wall = %.2f s  final_state=%s" % (train_wall, final_hash[:16]))

    # 验证 1：重跑最终权重 == weights_ep3200.npz 记录
    rec = np.load(RUN / "weights_ep3200.npz")
    recorded = str(rec["state_sha256"][0])
    v1 = final_hash == recorded
    print("[VERIFY1] rerun final == weights_ep3200.state_sha256 : %s (%s)" % (v1, recorded[:16]))

    # 验证 2：三个快照 == 三个独立轮
    nesting = {}
    for e in SNAP_AT:
        p = RUN / ("weights_snap_ep%d.npz" % e)
        sd = snaps[e]
        np.savez(p, **{"w_" + k.replace(".", "_"): v for k, v in sd.items()},
                 state_sha256=np.array([state_hash(sd)]), epochs=np.array([e]),
                 note=np.array(["snapshot taken inside the 3200-epoch run"]))
        rr = np.load(RUN / ("weights_ep%d.npz" % e))
        ref = str(rr["state_sha256"][0])
        nesting[str(e)] = {"snapshot_sha256": state_hash(sd), "standalone_sha256": ref,
                           "bit_equal": bool(state_hash(sd) == ref)}
    all_eq = all(v["bit_equal"] for v in nesting.values())
    print("[VERIFY2] nesting snapshots == standalone runs : %s  %s"
          % (all_eq, " ".join("%s:%s" % (k, v["bit_equal"]) for k, v in nesting.items())))

    report = {
        "what": "nesting 快照补落（Judger 要求：报 False 时可数组级 diff）",
        "trainings_used_this_file": 1,
        "train_wall_s": float(train_wall),
        "total_wall_s": float(time.perf_counter() - t0),
        "rerun_final_matches_weights_ep3200": bool(v1),
        "nesting": nesting,
        "nesting_all_bit_equal": bool(all_eq),
        "gate": g,
        "note": "不改 oswam_round2_train.py；不碰留出集；本次为第 5 次训练（上限 6）",
    }
    p = RUN / "snapshot_report.json"
    p.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print("[OUT] snapshot_report.json %d B %s" % (p.stat().st_size, sha256(p)))

    # 刷新 RUN_SHA（round2 目录）
    lines = ["round2（v4.2，并列第二轮）"]
    lines += ['%s %d B %s' % (f.name, f.stat().st_size, sha256(f))
              for f in sorted(RUN.glob('*')) if f.is_file() and f.name != 'RUN_SHA.txt']
    (RUN / "RUN_SHA.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("[OUT] RUN_SHA.txt %d B %s" % ((RUN / "RUN_SHA.txt").stat().st_size,
                                         sha256(RUN / "RUN_SHA.txt")))
    return 0 if (v1 and all_eq) else 3


if __name__ == "__main__":
    raise SystemExit(main())
