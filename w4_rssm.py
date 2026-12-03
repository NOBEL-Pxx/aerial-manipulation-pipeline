# -*- coding: utf-8 -*-
"""w4_rssm.py -- W4 闭式 vs 学习式世界模型对照（v1 离线）

同语料（causal_yaw90_e2/seed_1106 long_steps）、同划分（config 0-39 训练 / 40-49 留出）、
同一任务（一步状态转移预测）下对比：
  (a) 惯性 x_{t+1}=x_t
  (b) 闭式因果算子 A_r（module2_control 池化辨识）
  (c) 学习式 MLP（z=32 潜变量，2 层 256，一步预测，Adam 训练）
留出配置 = 分布外臂位形（OOD 泛化测试）。
"""
import os
import sys
import numpy as np
import torch
import torch.nn as nn

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
E2 = os.path.join(BASE, "results", "causal_yaw90_e2")
CORE = r"C:\Users\Administrator\Downloads\CausalPhi_CVPR\core"
sys.path.insert(0, BASE)
sys.path.insert(0, CORE)

from module2_control import estimate_corpus_base_matrices_control  # noqa: E402

CH = ["joint_pan", "joint_lift", "joint_elbow", "joint_wrist_flex", "joint_wrist_roll",
      "joint_gripper", "pos_x", "pos_y", "pos_z", "vel_x", "vel_y", "vel_z",
      "roll", "pitch", "yaw", "rate_x", "rate_y", "rate_z",
      "com_x", "com_y", "com_z", "torque_x", "torque_y", "torque_z",
      "rotor_0", "rotor_1", "rotor_2", "rotor_3"]
GROUPS = {"joint": slice(0, 6), "pos": slice(6, 9), "vel": slice(9, 12),
          "att": slice(12, 15), "rate": slice(15, 18), "com": slice(18, 21),
          "torque": slice(21, 24), "rotor": slice(24, 28)}


def one_step_r2_group(pred, true, sl):
    p, t = pred[:, :, sl], true[:, :, sl]
    ss = ((p - t) ** 2).sum()
    den = ((t - t.mean()) ** 2).sum()
    return float(1 - ss / max(den, 1e-12))


class MLP(nn.Module):
    def __init__(self, d=28, h=256, z=32):
        super().__init__()
        self.enc = nn.Sequential(nn.Linear(d, h), nn.ReLU(), nn.Linear(h, z))
        self.dec = nn.Sequential(nn.Linear(z, h), nn.ReLU(), nn.Linear(h, d))

    def forward(self, x):
        return self.dec(self.enc(x))


def main():
    z = np.load(os.path.join(E2, "seed_1106", "long_steps.npz"))
    post = torch.from_numpy(z["post"].astype(np.float64))
    meta = z["metadata"]
    mu = post.mean(dim=(0, 1), keepdim=True)
    sd = post.std(dim=(0, 1), keepdim=True).clamp(min=1e-9)
    xs = ((post - mu) / sd).float()                     # [600,60,28]

    tr_idx = np.isin(meta[:, 0], list(range(40)))
    te_idx = ~tr_idx
    X_tr = xs[tr_idx]
    X_te = xs[te_idx]

    # (b) 闭式算子（池化辨识，Δ 语料）
    delta = post - torch.from_numpy(z["factual"].astype(np.float64))
    dmu = delta[tr_idx].mean(dim=(0, 1), keepdim=True)
    dsd = delta[tr_idx].std(dim=(0, 1), keepdim=True).clamp(min=1e-9)
    R0, R1, G0, G1 = estimate_corpus_base_matrices_control(
        ((delta[tr_idx] - dmu) / dsd).unsqueeze(-1).to(torch.float64),
        channel_names=CH, lmbda_law=0.05, integrator_prior=True)
    V0 = torch.eye(28, dtype=torch.float64) - G0
    U0 = torch.linalg.inv(V0)
    A_r = (-(-G1) @ U0).float()                          # 行侧一步转移

    # (c) 学习式 MLP
    torch.manual_seed(0)
    net = MLP()
    opt = torch.optim.Adam(net.parameters(), lr=1e-3)
    Xp = X_tr[:, 1:].reshape(-1, 28)
    Xc = X_tr[:, :-1].reshape(-1, 28)
    for epoch in range(30):
        net.train()
        idx = torch.randperm(len(Xc))
        for i in range(0, len(Xc), 2048):
            b = idx[i:i + 2048]
            pred = net(Xc[b])
            loss = ((pred - Xp[b]) ** 2).mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
    net.eval()

    def eval_groups(name, model_fn):
        preds = []
        for n in range(X_te.shape[0]):
            x = X_te[n]
            p = model_fn(x[:-1])
            preds.append(p)
        preds = torch.stack(preds)
        true = X_te[:, 1:]
        out = {k: one_step_r2_group(preds, true, sl) for k, sl in GROUPS.items()}
        out["mean"] = float(np.mean(list(out.values())))
        print("### %-12s 平均R²=%.4f | %s" % (name, out["mean"], " ".join("%s=%.3f" % (k, v) for k, v in out.items())))
        return out

    with torch.no_grad():
        res = {}
        res["inertia"] = eval_groups("惯性", lambda x: x)
        res["closed"] = eval_groups("闭式A_r", lambda x: x @ A_r.T)
        res["learned"] = eval_groups("学习MLP", lambda x: net(x))

    # ---- 样本效率曲线：训练配置数 K ∈ {40,20,10,5}，同留出集 OOD 评估 ----
    print("### 样本效率（留出配置一步预测平均R²；闭式另报块召回）")
    for K in (40, 20, 10, 5):
        k_tr = np.isin(meta[:, 0], list(range(K)))
        Xk = xs[k_tr]
        Xp = Xk[:, 1:].reshape(-1, 28)
        Xc = Xk[:, :-1].reshape(-1, 28)
        torch.manual_seed(0)
        netk = MLP()
        optk = torch.optim.Adam(netk.parameters(), lr=1e-3)
        for epoch in range(30):
            idx = torch.randperm(len(Xc))
            for i in range(0, len(Xc), 2048):
                b = idx[i:i + 2048]
                loss = ((netk(Xc[b]) - Xp[b]) ** 2).mean()
                optk.zero_grad()
                loss.backward()
                optk.step()
        netk.eval()
        with torch.no_grad():
            preds = torch.stack([netk(x[:-1]) for x in X_te])
        true = X_te[:, 1:]
        r2k = float(np.mean([one_step_r2_group(preds, true, sl) for sl in GROUPS.values()]))
        delta_k = delta[k_tr]
        dmu_k = delta_k.mean(dim=(0, 1), keepdim=True)
        dsd_k = delta_k.std(dim=(0, 1), keepdim=True).clamp(min=1e-9)
        R0k, R1k, G0k, G1k = estimate_corpus_base_matrices_control(
            ((delta_k - dmu_k) / dsd_k).unsqueeze(-1).to(torch.float64),
            channel_names=CH, lmbda_law=0.05, integrator_prior=True)
        V0k = torch.eye(28, dtype=torch.float64) - G0k
        U0k = torch.linalg.inv(V0k)
        Ark = (-(-G1k) @ U0k).float()
        with torch.no_grad():
            preds_c = torch.stack([x[:-1] @ Ark.T for x in X_te])
        r2c = float(np.mean([one_step_r2_group(preds_c, true, sl) for sl in GROUPS.values()]))
        g1 = G1k.numpy()
        idx = {c: i for i, c in enumerate(CH)}
        blocks = [(("torque_x", "torque_y", "torque_z"), ("rate_x", "rate_y", "rate_z")),
                  (("rate_x", "rate_y", "rate_z"), ("roll", "pitch", "yaw")),
                  (("roll", "pitch", "yaw"), ("vel_x", "vel_y", "vel_z")),
                  (("vel_x", "vel_y", "vel_z"), ("pos_x", "pos_y", "pos_z")),
                  (("joint_pan", "joint_lift", "joint_elbow", "joint_wrist_flex",
                    "joint_wrist_roll", "joint_gripper"), ("torque_x", "torque_y", "torque_z")),
                  (("com_x", "com_y", "com_z"), ("torque_x", "torque_y", "torque_z"))]
        rec = sum(1 for srcs, dsts in blocks
                  if any(abs(g1[idx[s], idx[d]]) > 0.08 for s in srcs for d in dsts))
        print("###   K=%2d  学习MLP R²=%.4f | 闭式A_r R²=%.4f | 闭式块召回=%d/6" % (K, r2k, r2c, rec))

    os.makedirs(os.path.join(E2, "e1_w4"), exist_ok=True)
    torch.save(net.state_dict(), os.path.join(E2, "e1_w4", "mlp.pt"))
    np.savez(os.path.join(E2, "e1_w4", "w4.npz"),
             closed_A=A_r.numpy(), mu=mu.squeeze().numpy(), sd=sd.squeeze().numpy())
    print("### DONE")


if __name__ == "__main__":
    main()
