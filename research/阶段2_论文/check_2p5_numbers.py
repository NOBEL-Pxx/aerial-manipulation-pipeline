# -*- coding: utf-8 -*-
"""check_2p5_numbers.py -- 2.5 数字核对表的可复跑校验

读 results/w7_2p5_prior_ablation/ 的协议与四个 result json，逐项断言
research/阶段2_论文/2.5_数字核对表_2026-11-07.md 里的数字。
用法：python check_2p5_numbers.py [--quiet]
退出码：0 = 全过；1 = 有不一致（打印 FAIL 行）。
"""
import hashlib
import json
import os
import sys

import numpy as np

ROOT = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
RES = os.path.join(ROOT, "results", "w7_2p5_prior_ablation")
PROTO_SHA = "f0b9cf947fe260af82437709a90416df6fd6e40d31087f79ff4f4a3a4f613022"

FAILS = []


def check(name, cond, detail=""):
    if cond:
        if "--quiet" not in sys.argv:
            print("OK   %-52s %s" % (name, detail))
    else:
        FAILS.append(name)
        print("FAIL %-52s %s" % (name, detail))


def load(fn):
    # protocol.frozen.json 带 UTF-8 BOM，统一 utf-8-sig 读
    with open(os.path.join(RES, fn), encoding="utf-8-sig") as f:
        return json.load(f)


def close(a, b, tol=1e-6):
    return abs(float(a) - float(b)) <= tol


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main():
    attr = load("attr_result.json")
    suite = load("result_suite.json")
    bud = load("result_budget.json")
    ood = load("result_ood.json")
    det = load("result_details.json")

    # ---- 1. 协议冻结 ----
    check("protocol.md sha256", sha256(os.path.join(RES, "protocol.md")) == PROTO_SHA,
          "F0B9CF94...")
    check("result_suite.assets.protocol_sha256",
          suite["assets"]["protocol_sha256"] == PROTO_SHA)
    frozen = load("protocol.frozen.json")
    check("protocol.frozen.json sha256 字段",
          frozen.get("sha256", "").lower() == PROTO_SHA)

    # ---- 2. 可解释性 ----
    check("attr.n_windows == 720", attr["n_windows"] == 720, attr["n_windows"])
    check("attr.cosine ~= 0.7656169", close(attr["cosine"], 0.7656169, 1e-7),
          "%.7f" % attr["cosine"])
    check("attr.top5_overlap == 3", attr["top5_overlap"] == 3)
    diag = [attr["J_prior"][i][i] for i in range(5)]
    check("attr.J_prior 对角 1.4991/1.4969/1.4591/1.4948/1.5000",
          all(close(d, e, 5e-4) for d, e in zip(diag, [1.4991, 1.4969, 1.4591, 1.4948, 1.5000])),
          " / ".join("%.4f" % d for d in diag))
    check("attr.gate 全 true（预注册数值，历史记录）", all(attr["gate"].values()))

    # ---- 2b. 审计：去对角后只剩对角尺度一致（Demon 2026-11-07）----
    P = np.array(attr["J_prior"])
    C = np.array(attr["J_corrector"])

    def cos(a, b):
        return float(np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b)))

    Po, Co = P.copy(), C.copy()
    np.fill_diagonal(Po, 0.0)
    np.fill_diagonal(Co, 0.0)
    check("审计.去对角 cosine == -0.0279", close(cos(Po.ravel(), Co.ravel()), -0.0279, 5e-5),
          "%.4f" % cos(Po.ravel(), Co.ravel()))
    check("审计.25 元素对角置零 r == 0.0102（另一口径）",
          close(float(np.corrcoef(Po.ravel(), Co.ravel())[0, 1]), 0.0102, 5e-5),
          "%.6f" % float(np.corrcoef(Po.ravel(), Co.ravel())[0, 1]))
    off_mask = ~np.eye(5, dtype=bool)
    check("审计.20 非对角元 r == 0.0212（论文 A4 口径）",
          close(float(np.corrcoef(P[off_mask], C[off_mask])[0, 1]), 0.0212, 5e-5),
          "%.6f" % float(np.corrcoef(P[off_mask], C[off_mask])[0, 1]))
    dp, dc = np.diag(P), np.diag(C)
    check("审计.对角 Pearson == -0.0419",
          close(float(np.corrcoef(dp, dc)[0, 1]), -0.0419, 5e-5),
          "%.4f" % float(np.corrcoef(dp, dc)[0, 1]))
    ratio = dp / dc
    check("审计.对角尺度比 8.6–208×",
          close(ratio.max(), 207.9, 1.0) and close(ratio.min(), 8.62, 0.05),
          "P/C %.2f–%.1f" % (ratio.min(), ratio.max()))
    check("审计.J_c 对角 0.0072–0.1739",
          close(dc.min(), 0.0072, 5e-5) and close(dc.max(), 0.1739, 5e-5),
          " / ".join("%.4f" % x for x in dc))

    # ---- 2c. 派生审计文件（附录 A 的权威出处）----
    # 按定义从原始矩阵复算，再与 attr_audit 比对；不再只比 audit 自身取值
    audit = load("attr_audit.json")
    av = audit["values"]
    check("attr_audit.source_sha256 == 当前 attr_result.json",
          audit["source_sha256"] == sha256(os.path.join(RES, "attr_result.json")))
    check("attr_audit.cosine_full == 0.7656169", close(av["cosine_full"], 0.7656169, 1e-7))
    check("attr_audit.cosine_offdiag == -0.0279", close(av["cosine_offdiag"], -0.027885, 5e-6))
    check("audit.pearson_offdiag_20 == 复算 20 非对角元 r",
          close(av["pearson_offdiag_20"],
                float(np.corrcoef(P[off_mask], C[off_mask])[0, 1]), 1e-12),
          "%.9f" % av["pearson_offdiag_20"])
    check("audit.pearson_offdiag25_zeroed == 复算 25 元素置零 r",
          close(av["pearson_offdiag25_zeroed"],
                float(np.corrcoef(Po.ravel(), Co.ravel())[0, 1]), 1e-12),
          "%.9f" % av["pearson_offdiag25_zeroed"])
    check("audit 已无混用字段 pearson_offdiag", "pearson_offdiag" not in av)
    check("audit.definitions 两个 Pearson 定义分开",
          "pearson_offdiag_20" in audit["definitions"]
          and "pearson_offdiag25_zeroed" in audit["definitions"])
    check("attr_audit.diag_pearson == -0.0419", close(av["diag_pearson"], -0.041860, 5e-6))
    check("attr_audit.diag_scale_ratio 8.63–207.6",
          close(av["diag_scale_ratio_min"], 8.626, 0.01)
          and close(av["diag_scale_ratio_max"], 207.63, 0.5))

    # ---- 3. 多任务 ----
    A = {"t2_clean": ("0/10", 0.0059469), "t1_clean": ("0/10", 0.0061428),
         "t1_rand": ("0/10", 0.0085563), "t6": ("0/10", 0.0060688),
         "t7": ("0/10", 0.0063314), "t8": ("0/10", 0.0060406)}
    C = {"t2_clean": ("4/10", 0.0042226), "t1_clean": ("0/10", 0.0057967),
         "t1_rand": ("2/10", 0.0061246), "t6": ("0/10", 0.0056704),
         "t7": ("4/10", 0.0042310), "t8": ("0/10", 0.0053916)}
    Bs = {"t2_clean": "10/10", "t1_clean": "10/10", "t1_rand": "7/10",
          "t6": "10/10", "t7": "10/10", "t8": "10/10"}
    for cfg in A:
        check("suite.%s A success %s" % (cfg, A[cfg][0]),
              suite["suite"][cfg]["arms"]["causal"]["success"] == A[cfg][0])
        check("suite.%s C success %s" % (cfg, C[cfg][0]),
              suite["suite"][cfg]["arms"]["learned"]["success"] == C[cfg][0])
        check("suite.%s B frozen %s" % (cfg, Bs[cfg]),
              suite["suite"][cfg]["frozen_B"] == Bs[cfg])
        check("details.%s A rms" % cfg,
              close(det["suite"][cfg]["causal"]["mean_arm_rms_rad"
                    if "t1" in cfg else "mean_rms"], A[cfg][1], 5e-6),
              "%.6f" % det["suite"][cfg]["causal"]["mean_arm_rms_rad"
                    if "t1" in cfg else "mean_rms"])
        check("details.%s C rms" % cfg,
              close(det["suite"][cfg]["learned"]["mean_arm_rms_rad"
                    if "t1" in cfg else "mean_rms"], C[cfg][1], 5e-6))
    g = suite["gate"]
    check("suite.mean_A == 0.0", g["mean_A"] == 0.0)
    check("suite.mean_B == 0.95", close(g["mean_B"], 0.95))
    check("suite.mean_C == 0.1667", close(g["mean_C"], 1.0 / 6.0))
    check("suite.gate per_task_A_ge_B false", g["per_task_A_ge_B"] is False)
    check("suite.gate suite_mean_A_gt_B false", g["suite_mean_A_gt_B"] is False)
    check("suite.gate pass_ false", g["pass_"] is False)
    check("suite.note_4_5 提及 P-hold/几何缺口",
          "P-hold" in g.get("note_4_5", "") and "几何" in g.get("note_4_5", ""))

    # ---- 4. 数据效率 ----
    S = {"N1": ("9/10", "9/10", "10/10"), "N2": ("10/10", "10/10", "10/10"),
         "N4": ("10/10", "10/10", "10/10"), "N8": ("4/10", "3/10", "8/10")}
    R = {"N1": (0.002618, 0.003348, 0.003251), "N2": (0.001472, 0.001678, 0.001643),
         "N4": (0.001238, 0.001450, 0.001389), "N8": (0.003071, 0.003016, 0.002885)}
    DROP = {"N1": 21.80, "N2": 12.23, "N4": 14.63}
    for n in S:
        for arm, exp in zip(("A", "B", "C"), S[n]):
            check("budget.%s %s success %s" % (n, arm, exp),
                  bud["budget"][n][arm]["success"] == exp)
        for arm, exp in zip(("A", "B", "C"), R[n]):
            check("budget.%s %s rms" % (n, arm),
                  close(det["budget"][n][arm]["mean_rms"], exp, 5e-6),
                  "%.6f" % det["budget"][n][arm]["mean_rms"])
        if n in DROP:
            a = det["budget"][n]["A"]["mean_rms"]
            b = det["budget"][n]["B"]["mean_rms"]
            check("budget.%s A 比 B 降 %.2f%%" % (n, DROP[n]),
                  close(100 * (b - a) / b, DROP[n], 0.01),
                  "%.2f%%" % (100 * (b - a) / b))
    bg = bud["gate"]
    check("budget.gate lambda_half_A_ge_B_all true",
          bg["lambda_half_A_ge_B_all"] is True)
    check("budget.gate lambda_half_A_ge_C_all false",
          bg["lambda_half_A_ge_C_all"] is False)
    check("budget.gate n1_strict false", bg["n1_strict"] is False)
    check("budget.gate pass_ false", bg["pass_"] is False)

    # ---- 5. 鲁棒性 ----
    a_amp = ood["ood"]["ood_amp"]["arms"]
    a_frq = ood["ood"]["ood_freq"]["arms"]
    check("ood_amp B 5/5", a_amp["B"]["success"] == "5/5")
    check("ood_amp A 0/5", a_amp["A"]["success"] == "0/5")
    check("ood_amp C 3/5", a_amp["C"]["success"] == "3/5")
    check("ood_amp rms 0.0024/0.0060/0.0041",
          close(a_amp["B"]["mean_joint_rms_rad"], 0.0024, 5e-5)
          and close(a_amp["A"]["mean_joint_rms_rad"], 0.0060, 5e-5)
          and close(a_amp["C"]["mean_joint_rms_rad"], 0.0041, 5e-5))
    check("ood_freq 三臂全 0/5", all(a_frq[x]["success"] == "0/5" for x in "ABC"))
    check("ood_freq rms 0.0044/0.0061/0.0051",
          close(a_frq["B"]["mean_joint_rms_rad"], 0.0044, 5e-5)
          and close(a_frq["A"]["mean_joint_rms_rad"], 0.0061, 5e-5)
          and close(a_frq["C"]["mean_joint_rms_rad"], 0.0051, 5e-5))
    fb = ood["fallback_rms_compare"]["ood_freq"]
    check("ood_freq 退路 gain_10pct false", fb["gain_10pct"] is False,
          "A %.6f > 0.9*B %.6f" % (fb["mean_rms_A"], 0.9 * fb["mean_rms_B"]))
    check("ood_freq 表面 gate A_ge_B true（0=0，需按退路读）",
          ood["gates"]["ood_freq"]["A_ge_B"] is True)
    check("ood.gate.pass_ false", ood["gate"]["pass_"] is False)

    # ---- 6. 相邻行 ----
    for fn in ("w7_2p4b_60hz/result.json", "w7_2p4c_suite/README.md"):
        check("相邻行文件存在 " + fn, os.path.exists(os.path.join(ROOT, "results", fn)))

    # ---- 6b. README 措辞（审计后降级口径）----
    with open(os.path.join(RES, "README.md"), encoding="utf-8") as f:
        readme = f.read()
    check("README 标题已撤「作正则的消融」", "作正则的消融" not in readme)
    check("README 不再把「唯一稳健正向」当作结论",
          "**唯一稳健正向**" not in readme)
    check("README 结论写「0 正 4 负」", "0 正 4 负" in readme)

    print("\nFAILED: %d" % len(FAILS))
    for f in FAILS:
        print("  - " + f)
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
