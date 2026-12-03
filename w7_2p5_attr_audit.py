# -*- coding: utf-8 -*-
"""w7_2p5_attr_audit.py -- 2.5 可解释性事后审计（派生统计，不改原始结果）

输入：results/w7_2p5_prior_ablation/attr_result.json（J_prior / J_corrector，720 窗）
输出：results/w7_2p5_prior_ablation/attr_audit.json
内容：全矩阵 cosine（应等于原 0.7656169）、去对角 cosine、两个**定义不同**的 Pearson
      （20 个非对角元素 / 25 元素对角置零）、对角值 Pearson / Spearman（n=5）、
      对角 P/C、对角尺度比。
用途：2.3 附录 A 引用「去对角 cosine −0.0279」「非对角 r 0.0212」时的权威出处；
      `check_2p5_numbers.py` 按定义从原始矩阵复算对齐本文件。
原始 attr_result.json / protocol / result_* 一律不动。
重生成：python w7_2p5_attr_audit.py --rewrite（旧文件 SHA 记在 supersedes_sha256）
"""
import hashlib
import json
import os
import sys

import numpy as np

RES = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\w7_2p5_prior_ablation"
SRC = os.path.join(RES, "attr_result.json")
OUT = os.path.join(RES, "attr_audit.json")


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def cos(a, b):
    return float(np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b)))


def main():
    rewrite = "--rewrite" in sys.argv
    d = json.load(open(SRC, encoding="utf-8"))
    P = np.array(d["J_prior"], dtype=np.float64)
    C = np.array(d["J_corrector"], dtype=np.float64)
    assert P.shape == (5, 5) and C.shape == (5, 5), (P.shape, C.shape)

    Po, Co = P.copy(), C.copy()
    np.fill_diagonal(Po, 0.0)
    np.fill_diagonal(Co, 0.0)
    mask = ~np.eye(5, dtype=bool)          # 20 个非对角元
    dp, dc = np.diag(P), np.diag(C)
    ratio = dp / dc

    res = {
        "task": "2.5 interpretability post-hoc audit (derived; does not alter attr_result.json)",
        "created": "2026-11-08",
        "source_file": "attr_result.json",
        "source_sha256": sha256(SRC),
        "n_windows": d["n_windows"],
        "window_batch": "5211-5212",
        "definitions": {
            "cosine_full": "cosine over all 25 entries of the 5x5 arm Jacobian",
            "cosine_offdiag": "cosine over the 20 non-diagonal entries. Setting the "
                              "diagonal to zero and taking the cosine over 25 entries "
                              "gives the identical value (zeros do not change the dot "
                              "product or the norm), so this convention is unambiguous.",
            "pearson_offdiag_20": "Pearson r over the 20 non-diagonal entries ONLY "
                                  "(paper appendix A4 uses this value).",
            "pearson_offdiag25_zeroed": "Pearson r over all 25 entries after setting the "
                                        "diagonal to zero. Different convention, different "
                                        "number; do NOT label it 'off-diagonal r'.",
            "diag_pearson": "Pearson r between the 5 prior diagonal values and the 5 corrector diagonal values",
            "diag_spearman_note": "Spearman on 5 points is reported for completeness only; n=5 is not interpretable",
            "diag_scale_ratio": "prior diagonal / corrector diagonal, element-wise (P/C)",
            "jacobians": "J_prior = h0 closed-form pseudoinverse; J_corrector = finite diff through r3 corrector at z=0",
        },
        "values": {
            "cosine_full": cos(P.ravel(), C.ravel()),
            "cosine_offdiag": cos(Po.ravel(), Co.ravel()),
            "pearson_offdiag_20": float(np.corrcoef(P[mask], C[mask])[0, 1]),
            "pearson_offdiag25_zeroed": float(np.corrcoef(Po.ravel(), Co.ravel())[0, 1]),
            "diag_pearson": float(np.corrcoef(dp, dc)[0, 1]),
            "diag_spearman": float(np.corrcoef(np.argsort(np.argsort(dp)),
                                               np.argsort(np.argsort(dc)))[0, 1]),
            "diag_prior": [float(x) for x in dp],
            "diag_corrector": [float(x) for x in dc],
            "diag_scale_ratio_P_over_C": [float(x) for x in ratio],
            "diag_scale_ratio_min": float(ratio.min()),
            "diag_scale_ratio_max": float(ratio.max()),
            "max_abs_offdiag_prior": float(np.abs(Po).max()),
            "max_abs_offdiag_corrector": float(np.abs(Co).max()),
        },
        "conclusion": "The full-matrix cosine 0.7656 is driven by the diagonal scale "
                      "(prior diagonal ~1.5; corrector diagonal 0.0072-0.1739). After "
                      "removing the diagonal the two Jacobians are uncorrelated "
                      "(cosine -0.0279; Pearson r 0.0212 over the 20 off-diagonal "
                      "entries), so this is 'diagonal-scale agreement', not evidence "
                      "that causal edge structure is reproduced.",
        "honesty": "pre-registered gate attr_result.gate.pass_=true is kept as a historical "
                   "numeric record; this audit corrects the interpretation only. "
                   "attr_result.json, protocol.md and result_*.json are untouched.",
    }
    if os.path.exists(OUT):
        if not rewrite:
            raise RuntimeError("Refusing overwrite (pass --rewrite): " + OUT)
        res["supersedes_sha256"] = sha256(OUT)
        res["revised"] = "2026-11-08: split the single pearson_offdiag field into " \
                         "pearson_offdiag_20 (0.021201, used in paper A4) and " \
                         "pearson_offdiag25_zeroed (0.010218), each with its own definition."
    with open(OUT, "w", encoding="utf-8") as f:
        json.dump(res, f, ensure_ascii=False, indent=2)
    print("### saved:", OUT)
    print("### source sha256:", res["source_sha256"])
    if "supersedes_sha256" in res:
        print("### supersedes:", res["supersedes_sha256"])
    print("### cosine_full=%.7f cosine_offdiag=%.6f r20=%.6f r25zeroed=%.6f diag_pearson=%.6f"
          % (res["values"]["cosine_full"], res["values"]["cosine_offdiag"],
             res["values"]["pearson_offdiag_20"], res["values"]["pearson_offdiag25_zeroed"],
             res["values"]["diag_pearson"]))
    print("### diag ratio P/C: %.2f - %.1f" % (res["values"]["diag_scale_ratio_min"],
                                               res["values"]["diag_scale_ratio_max"]))


if __name__ == "__main__":
    main()
