# -*- coding: utf-8 -*-
"""wm_pipeline_view.py -- 世界模型在环管线验收面板（英文）

三组件影子运行于新演示 seed：
  ① 图掩码 FIR 预测（结构先验）
  ② 谱监控 ρ(A_r)（E3 结构监控，阈值 0.9）
  ③ 因果先验 → 一步学习修正（W7 救援）
"""
import os
import json
import shutil
import tempfile
import numpy as np
import torch

BASE = os.path.dirname(os.path.abspath(__file__))


def compute(out_dir):
    import sys
    sys.path.insert(0, BASE)
    from world_model_pipeline import build_assets, fir_response, N, SIG, BODY, M
    from scipy.linalg import toeplitz, solve_triangular
    assets = build_assets()
    masks, models, vnet, cp = assets["masks"], assets["models"], assets["vnet"], assets["cp"]
    xmu, xsd, ymu, ysd = assets["xmu"], assets["xsd"], assets["ymu"], assets["ysd"]
    z = np.load(os.path.join(out_dir, "long_steps.npz"))
    schema = json.load(open(os.path.join(out_dir, "schema.json"), encoding="utf-8"))
    post = z["post"]
    fact = z["factual"]
    applied = z["applied_target"]
    fact_app = z["factual_applied_target"]
    meta = z["metadata"]
    i0 = 0
    joint = int(meta[i0, 1])
    config = int(meta[i0, 0])
    ctx = np.array([1., *schema["conditions"][config]["target"][:5], schema["conditions"][config]["height"]])
    kernel = (ctx @ models[joint]).reshape(60, M)
    dose = applied[i0, :, joint] - fact_app[i0, :, joint]
    fir_pred = fir_response(kernel, dose)
    truth = post[i0] - fact[i0]
    fir_r2 = float(1 - np.sum((fir_pred[:, [6, 7, 8, 12, 13, 14]] - truth[:, [6, 7, 8, 12, 13, 14]]) ** 2)
                   / max(np.sum((truth[:, [6, 7, 8, 12, 13, 14]] - truth[:, [6, 7, 8, 12, 13, 14]].mean()) ** 2), 1e-12))
    A_r = np.einsum("k,kij->ij", ctx, cp.Actx)
    rho_ep = float(np.abs(np.linalg.eigvals(A_r)).max())
    cond = np.concatenate([(fact[i0, 0] - xmu) / xsd, applied[i0, :N].reshape(-1) / 1.0]).astype(np.float32)
    if rho_ep > 0.9:
        A_r = A_r * (0.9 / rho_ep)
    du = np.diff(np.concatenate([np.zeros((1, 6)), applied[i0, :N]], axis=0), axis=0)
    acc = np.zeros((N, 28))
    for k in range(N):
        e = du[k] / cp.sd[:6]
        imp = np.zeros((N - k, 28))
        row = cp.B.T @ e
        for l in range(N - k):
            imp[l] = row
            row = row @ A_r
        acc[k:] += imp * cp.sd
    causal_prior = ((acc[:, BODY] - ymu) / ysd).reshape(-1).astype(np.float32)
    eps = np.random.randn(96).astype(np.float32)
    a_init = (1 - SIG) * causal_prior + SIG * eps
    with torch.no_grad():
        v = vnet(torch.from_numpy(cond[None]), torch.from_numpy(a_init[None]))
    a_hat = (a_init - SIG * v.numpy()[0]).reshape(N, 12) * ysd + ymu
    y_true = (post[i0] - fact[i0])[:N, BODY]
    prior_r2 = float(1 - np.sum((causal_prior.reshape(N, 12) * ysd + ymu - y_true) ** 2)
                     / max(np.sum((y_true - y_true.mean()) ** 2), 1e-12))
    corr_r2 = float(1 - np.sum((a_hat - y_true) ** 2) / max(np.sum((y_true - y_true.mean()) ** 2), 1e-12))
    data = dict(fir_pred=fir_pred, truth=truth, t=np.arange(60) / 60, err=np.linalg.norm(post[i0, :, :3] - fact[i0, :, :3], axis=1) * 1000,
                rho=rho_ep, prior=causal_prior.reshape(N, 12) * ysd + ymu, corrected=a_hat, y_true=y_true,
                fir_r2=fir_r2, prior_r2=prior_r2, corr_r2=corr_r2)
    np.savez(os.path.join(out_dir, "wm_panel.npz"), **data)
    return data


def show(c, out_dir):
    import omni.ui as ui
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from isaacsim.core.rendering_manager import ViewportManager
    d = compute(out_dir)
    fig, axes = plt.subplots(4, 1, figsize=(8, 8), layout="constrained")
    t = d["t"]
    axes[0].plot(t, d["err"], color="C0")
    axes[0].set(ylabel="Tracking error [mm]")
    axes[1].plot(t, d["fir_pred"][:, 6] * 1000, color="C1", label="graph-masked FIR pred (pos x)")
    axes[1].plot(t, d["truth"][:, 6] * 1000, color="C0", ls="--", label="PhysX truth")
    axes[1].set(ylabel="pos_x Δ [mm]")
    axes[1].legend(fontsize=7)
    axes[2].bar([0], [d["rho"]], color="C2")
    axes[2].axhline(0.9, color="k", ls="--", label="E3 threshold 0.9")
    axes[2].set(ylabel="ρ(A_r)")
    axes[2].set_ylim(0, 1.2)
    axes[2].legend(fontsize=7)
    axes[3].plot(range(8), d["y_true"][:, 0] * 1000, "o--", color="C0", label="truth (pos x)")
    axes[3].plot(range(8), d["prior"][:, 0] * 1000, "x-", color="C3", label="causal prior")
    axes[3].plot(range(8), d["corrected"][:, 0] * 1000, "s-", color="C1", label="after 1-step corrector")
    axes[3].set(ylabel="pos_x Δ [mm]")
    axes[3].legend(fontsize=7)
    for ax in axes:
        ax.grid(alpha=0.2)
    axes[3].set(xlabel="Time [s] / steps")
    png = os.path.join(out_dir, "wm_pipeline_panel.png")
    fig.savefig(png, dpi=150)
    plt.close(fig)
    tmp = os.path.join(tempfile.gettempdir(), "wm_pipeline_panel.png")
    shutil.copy2(png, tmp)
    p = c["follower"].data.root_pos_w.torch[0].numpy()
    ViewportManager.set_camera_view("/OmniverseKit_Persp",
                                    eye=tuple(p + np.array([1.1, 1., .4])),
                                    target=tuple(p + np.array([.1, 0, -.2])))
    panel = ui.Window("World-model pipeline | shadow run", width=900, height=1000)
    with panel.frame:
        with ui.VStack(spacing=5):
            ui.Label("90-degree mount | fixed A/controller | three components run side by side (read-only)")
            ui.Label("1) Graph-masked FIR: pos+att dR2=%.4f" % d["fir_r2"])
            ui.Label("2) Spectral monitor: rho(A_r)=%.3f  %s" % (d["rho"], "OK" if d["rho"] < 0.9 else "ALARM"))
            ui.Label("3) Causal prior dR2=%.3f -> after one-step corrector dR2=%.3f" % (d["prior_r2"], d["corr_r2"]))
            ui.Label("Frozen models (train seeds 1106/1107). Diagnostic only / NO control takeover.",
                     style={"color": 0xff66bbff}, word_wrap=True)
            ui.Image(str(tmp), height=780)
    c["flight"].wm_pipeline_panel = panel
