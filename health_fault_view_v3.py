# -*- coding: utf-8 -*-
"""health_fault_view_v3.py -- V3 验收面板（英文）：主检测器自校准创新 PASS + V2 冻结对照

- 指标读 results/health_labeled_v3/evaluation_v3.json（预注册评价，全新 seed 3706-3711）
- 曲线为本次新演示 seed 的真实物理重放（不参与正式统计）
- 自校准创新：score = 60 帧 RMS / 自身 1-4s 健康段中位；阈值 1.321543（预注册冻结）
"""
from pathlib import Path
import json
import shutil
import tempfile
import numpy as np


def show(c, out):
    import omni.ui as ui
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from isaacsim.core.rendering_manager import ViewportManager

    out = Path(out)
    V3 = Path(__file__).resolve().parent / "results" / "health_labeled_v3"
    V2 = Path(__file__).resolve().parent / "results" / "health_labeled_v2"
    evaluation = json.loads((V3 / "evaluation_v3.json").read_text(encoding="utf-8"))
    proto = json.loads((V3 / "protocol.json").read_text(encoding="utf-8"))
    model = np.load(V2 / "healthy_reference.npz")
    folder = sorted(out.glob("seed_*"))[-1]
    z = np.load(folder / "corpus.npz")
    schema = json.loads((folder / "schema.json").read_text(encoding="utf-8"))

    W, mu, sd, ys, es = model["W"], model["mu"], model["sd"], model["ys"], model["error_sd"]

    def yv(z, case):
        return z[case + "_post"][:, [3, 4, 5, 9, 10, 11]] - z[case + "_pre"][:, [3, 4, 5, 9, 10, 11]]

    def scores_of(case):
        pre = z[case + "_pre"]
        u = z[case + "_input"]
        post = z[case + "_post"]
        fea = z[case + "_features"]
        n = len(pre)
        fx = np.c_[(fea - mu) / sd, np.ones(n)]
        err = ((fx @ W) * ys - yv(z, case)) / es
        inst = np.mean(err ** 2, axis=1)
        rms = np.full(n, np.nan)
        if n >= 60:
            rms[59:] = np.sqrt(np.convolve(inst, np.ones(60) / 60, mode="valid"))
        base = np.nanmedian(rms[60:240])
        sc = np.full(n, np.nan)
        if np.isfinite(base) and base > 0:
            sc = rms / base
        sc[:240] = np.nan
        # 原始 rho（V2 同款 60 窗 VARX 谱）
        from analyze_health_fault import Spectrum
        SS = np.array([.01] * 3 + [.1] * 3 + [.05] * 3 + [.2] * 3)
        US = np.array([.05] * 5 + [.01] * 3 + [.1] * 3 + [.04] * 3 + [.006] * 3)
        mon = Spectrum()
        rho = []
        for i in range(n):
            rho.append(mon.update(pre[i] / SS, u[i] / US, post[i] / SS)[0])
        return rms, sc, np.array(rho)

    fig, axes = plt.subplots(4, 1, figsize=(8, 8), layout="constrained")
    data = {}
    for case, color in [("normal", "C0"), ("gain060", "C3")]:
        rms, sc, rho = scores_of(case)
        t = np.arange(len(rms)) / 60
        pos_err = np.linalg.norm(z[case + "_post"][:, :3] - z[case + "_input"][:, 5:8], axis=1) * 1000
        axes[0].plot(t, pos_err, color=color, label=case)
        axes[1].plot(t, sc, color=color, label=case + " (self-calibrated)")
        axes[2].plot(t, rms, color=color, label=case + " (original)")
        axes[3].plot(t, rho, color=color)
        data[case + "_selfcal"] = sc
        data[case + "_orig_inn"] = rms
        data[case + "_rho"] = rho
    axes[0].axhline(20, color="gray", ls=":", label="position breach 20mm")
    axes[0].set(ylabel="Tracking error [mm]")
    axes[0].legend(fontsize=7)
    axes[1].axhline(proto["primary_detector"]["threshold_frozen_value"], color="k", ls="--", label="V3 frozen threshold")
    axes[1].set(ylabel="Self-cal innovation")
    axes[1].legend(fontsize=7)
    axes[2].axhline(1.5045100743962, color="k", ls="--", label="V2 frozen threshold")
    axes[2].set(ylabel="Orig. innovation")
    axes[2].legend(fontsize=7)
    axes[3].axhline(1.0324683362234277, color="k", ls="--", label="V2 frozen threshold")
    axes[3].set(ylabel="Orig. rho")
    axes[3].legend(fontsize=7)
    for ax in axes:
        ax.axvline(schema["onset_s"], color="orange", ls="--")
        ax.grid(alpha=0.2)
    axes[3].set(xlabel="Time [s]")
    png = out / "v3_health_panel.png"
    fig.savefig(png, dpi=150)
    plt.close(fig)
    np.savez(out / "v3_fresh_scores.npz", **data)
    tmp = Path(tempfile.gettempdir()) / "v3_health_panel.png"
    shutil.copy2(png, tmp)

    prim = evaluation["primary"]
    controls = evaluation["controls"]
    p = c["follower"].data.root_pos_w.torch[0].numpy()
    ViewportManager.set_camera_view("/OmniverseKit_Persp",
                                    eye=tuple(p + np.array([1.1, 1., .4])),
                                    target=tuple(p + np.array([.1, 0, -.2])))
    panel = ui.Window("V3 health monitor acceptance | labeled actuator fault", width=900, height=1000)
    with panel.frame:
        with ui.VStack(spacing=5):
            ui.Label("90-degree mount | fixed A/controller | normal vs motor efficiency 0.60")
            ui.Label("Orange: independent injected fault onset. V3 threshold frozen on healthy validation (p99 x 1.10).", word_wrap=True)
            ui.Label("Primary: self-calibrated innovation | fresh test seeds 3706-3711 | detection %.1f%% | "
                     "healthy-episode false alarm %.1f%% | eligible %.1f%%"
                     % (100 * prim["fault_detection_rate"], 100 * prim["episode_FPR"], 100 * prim["eligible_fraction"]))
            ui.Label("Acceptance (primary): " + ("PASS" if prim["gate_pass"] else "FAIL"),
                     style={"color": 0xff55ff88 if prim["gate_pass"] else 0xffff5555})
            ui.Label("Frozen controls (V2, unchanged): rho " + ("PASS" if controls["rho_original"]["gate_pass"] else "FAIL") +
                     " | innovation " + ("PASS" if controls["innovation_original"]["gate_pass"] else "FAIL"),
                     style={"color": 0xff66bbff})
            ui.Label("Pilot data | wide confidence intervals | diagnostic only / NO control takeover",
                     style={"color": 0xff66bbff}, word_wrap=True)
            ui.Label("Plots are this fresh physical run; metrics are the pre-registered held-out seeds 3706-3711.", word_wrap=True)
            ui.Image(str(tmp), height=760)
    c["flight"].fault_health_panel = panel
