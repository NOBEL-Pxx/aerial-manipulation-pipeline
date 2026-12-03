# -*- coding: utf-8 -*-
"""oswam_round1_prepare.py -- 阶段 B 数据闸门（只落 data_sha.json + slice_check.json，不训练）

依据：results/oswam_round1/PREREG.md v4.1（12,315 B / 1107BA1A…）+ Judger "开" 条件 4：
      「先落 data_sha.json（语料/模型逐 SHA256）→ 再落 slice_check.json（三式逐窗断言 +
       键名/shape + 窗口计数）→ 我复核后才开训」。

取窗三式（PREREG §2，B5 写死）：
      obs      = factual[i, 0]                                   # (28,)      窗口第 0 帧
      cmd      = applied_target[i, 0:8] - factual_applied_target[i, 0:8]   # (8,6) 配对 do-剂量
      a_expert = (post[i] - factual[i])[0:8, BODY]               # (8,12)     真值，只作监督

分工：train = causal_yaw90_e2 seed_1106/1107 的 configs 0-39（各 480 窗）；
      留出 = w7_heldout seed_3906..3911（各 600 窗，全用）。

本脚本**不训练、不导入 torch、不写任何模型**；只读语料 + 现算哈希 + 断言。
用法：python -X utf8 oswam_round1_prepare.py
"""
from __future__ import annotations

import hashlib
import json
import sys
from pathlib import Path

import numpy as np

BASE = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
OUT = BASE / "results" / "oswam_round1"
E2 = BASE / "results" / "causal_yaw90_e2"
HO = BASE / "results" / "w7_heldout"

BODY = list(range(6, 18))     # 12 机体通道（w7_actiongen.BODY）
N = 8
TRAIN_SEEDS = (1106, 1107)
TRAIN_CONFIGS = list(range(40))          # PREREG §2：configs 0-39
HELDOUT_SEEDS = (3906, 3907, 3908, 3909, 3910, 3911)

# 冻结对照件（只读，作引用列/算子来源；不改写）
FROZEN_FILES = [
    "results/oswam_round1/PREREG.md",
    "results/w7_oswam_2p1/result.json",
    "results/w7_oswam_2p1/protocol.md",
    "results/w7_heldout/w7_heldout_result.json",
    "results/w7_heldout/protocol.json",
    "results/w7_2p4b_60hz_0deg_retrain/models_rfull_r3.npz",   # A4 参考行（只列不判）
    "w7_oswam_2p1.py",                                        # A1 的 E 算子模块（只读复用）
    "w7_actiongen.py",                                        # PriorNet / BODY / N / SIG
]


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def file_entry(rel: str) -> dict:
    p = BASE / rel
    if not p.exists():
        return {"path": rel, "exists": False}
    return {"path": rel, "exists": True, "bytes": p.stat().st_size, "sha256": sha256(p)}


def load_npz(rel: str) -> dict:
    z = np.load(BASE / rel)
    return {k: z[k] for k in z.keys()}


def slice_arrays(z: dict) -> tuple:
    """按 PREREG §2 三式切窗（全窗向量化）。"""
    post = z["post"]
    fact = z["factual"]
    applied = z["applied_target"]
    fapp = z["factual_applied_target"]
    obs = fact[:, 0]                                   # (W,28)
    cmd = applied[:, 0:N] - fapp[:, 0:N]               # (W,8,6)
    a_expert = (post - fact)[:, 0:N, BODY]             # (W,8,12)
    return obs, cmd, a_expert


def check_file(rel: str, used_configs) -> dict:
    """对一个 long_steps.npz 做键名/shape/逐窗断言，返回检查记录。"""
    z = load_npz(rel)
    need = ("post", "factual", "metadata", "applied_target", "factual_applied_target")
    missing = [k for k in need if k not in z]
    rec = {"path": rel, "keys_present": list(z.keys()), "missing_keys": missing}
    if missing:
        rec["ok"] = False
        rec["error"] = "missing keys"
        return rec

    post, fact = z["post"], z["factual"]
    applied, fapp = z["applied_target"], z["factual_applied_target"]
    meta = z["metadata"]
    rec["shapes"] = {
        "post": list(post.shape), "factual": list(fact.shape),
        "applied_target": list(applied.shape),
        "factual_applied_target": list(fapp.shape),
        "metadata": list(meta.shape),
    }
    rec["dtypes"] = {
        "post": str(post.dtype), "factual": str(fact.dtype),
        "applied_target": str(applied.dtype),
        "factual_applied_target": str(fapp.dtype), "metadata": str(meta.dtype),
    }

    W = post.shape[0]
    rec["windows_total"] = int(W)
    assert fact.shape[0] == W and applied.shape[0] == W and fapp.shape[0] == W
    assert post.shape[1:] == (60, 28) and applied.shape[1:] == (60, 6), "帧数/通道数与 2.1 不一致"

    cfg_all = sorted({int(round(v)) for v in meta[:, 0]})
    rec["configs_present"] = cfg_all
    sel = np.isin(meta[:, 0], list(used_configs))
    rec["windows_used"] = int(sel.sum())
    rec["configs_used"] = sorted({int(round(v)) for v in meta[sel, 0]})
    rec["per_config_windows"] = {
        str(c): int(np.sum(meta[:, 0] == c)) for c in rec["configs_used"]
    }

    obs, cmd, a_expert = slice_arrays(z)
    obs_s, cmd_s, aex_s = obs[sel], cmd[sel], a_expert[sel]
    rec["slice_shapes"] = {
        "obs": list(obs_s.shape), "cmd": list(cmd_s.shape), "a_expert": list(aex_s.shape),
    }
    asserts = {
        "obs_is_frame0_of_factual": bool(np.array_equal(obs_s, z["factual"][sel, 0])),
        # 有牙的错位检查：必须真的是第 0 帧，不是第 1 帧（抓 off-by-one）
        "obs_is_NOT_frame1": bool(not np.array_equal(obs_s, z["factual"][sel, 1])),
        "obs_width_28": bool(obs_s.shape[1] == 28),
        "cmd_is_paired_dose_frames0_7": bool(np.array_equal(
            cmd_s, (z["applied_target"] - z["factual_applied_target"])[sel, 0:N])),
        # 有牙的语义检查：必须是 do-剂量，不是绝对 applied（抓 "用了 applied 而不是 applied−fapp"）
        "cmd_is_NOT_absolute_applied": bool(not np.array_equal(cmd_s, applied[sel, 0:N])),
        "cmd_width_6": bool(cmd_s.shape[2] == 6),
        "a_expert_is_post_minus_factual": bool(np.array_equal(
            aex_s, (post - fact)[sel][:, 0:N][:, :, BODY])),
        # 有牙的语义检查：真值必须是 post−factual 的差分，不是 post 本身
        "a_expert_is_NOT_raw_post": bool(not np.array_equal(aex_s, post[sel][:, 0:N][:, :, BODY])),
        "a_expert_width_12": bool(aex_s.shape[2] == len(BODY)),
        "all_finite": bool(np.all(np.isfinite(obs_s)) and np.all(np.isfinite(cmd_s))
                           and np.all(np.isfinite(aex_s))),
        "cmd_not_all_zero": bool(np.max(np.abs(cmd_s)) > 0.0),
        "a_expert_not_all_zero": bool(np.max(np.abs(aex_s)) > 0.0),
        "window_count_nonzero": bool(sel.sum() > 0),
    }
    rec["asserts"] = asserts
    rec["all_asserts_pass"] = bool(all(asserts.values()))

    # 数值指纹（只作可复现锚，不作判据）
    rec["fingerprint"] = {
        "obs_mean_abs": float(np.mean(np.abs(obs_s))),
        "cmd_mean_abs": float(np.mean(np.abs(cmd_s))),
        "a_expert_mean_abs": float(np.mean(np.abs(aex_s))),
        "a_expert_abs_max": float(np.max(np.abs(aex_s))),
        "obs_checksum": float(np.sum(obs_s.astype(np.float64))),
        "cmd_checksum": float(np.sum(cmd_s.astype(np.float64))),
        "a_expert_checksum": float(np.sum(aex_s.astype(np.float64))),
    }
    return rec


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    print("BASE =", BASE)
    print("OUT  =", OUT)

    # ---------------- data_sha.json ----------------
    corpus_rel = []
    for s in TRAIN_SEEDS:
        corpus_rel.append("results/causal_yaw90_e2/seed_%d/long_steps.npz" % s)
        corpus_rel.append("results/causal_yaw90_e2/seed_%d/schema.json" % s)
    for s in HELDOUT_SEEDS:
        corpus_rel.append("results/w7_heldout/seed_%d/long_steps.npz" % s)
        corpus_rel.append("results/w7_heldout/seed_%d/schema.json" % s)

    files = {rel: file_entry(rel) for rel in corpus_rel + FROZEN_FILES}
    missing = [r for r, e in files.items() if not e.get("exists")]
    self_path = Path(__file__).resolve()
    script_entry = {"path": str(self_path), "bytes": self_path.stat().st_size,
                    "sha256": sha256(self_path)}

    data_sha = {
        "what": "OSWAM round1 数据/模型冻结锚（PREREG v4.1 §2/§7；Judger 开跑条件 4）",
        "algo": "sha256",
        "prereg": {"path": "results/oswam_round1/PREREG.md",
                   "sha256": files["results/oswam_round1/PREREG.md"].get("sha256"),
                   "bytes": files["results/oswam_round1/PREREG.md"].get("bytes")},
        "script": script_entry,
        "slices": {
            "obs": "factual[i, 0]                                # (28,)",
            "cmd": "applied_target[i, 0:8] - factual_applied_target[i, 0:8]   # (8,6)",
            "a_expert": "(post[i] - factual[i])[0:8, BODY]       # (8,12)",
            "BODY": BODY, "N": N,
        },
        "splits": {
            "train": {"seeds": list(TRAIN_SEEDS), "configs": TRAIN_CONFIGS,
                      "windows_per_seed": 480, "windows_total": 480 * len(TRAIN_SEEDS),
                      "source": "causal_yaw90_e2（2.1 冻结划分，继承）"},
            "heldout": {"seeds": list(HELDOUT_SEEDS), "configs": "all",
                        "windows_per_seed": 600, "windows_total": 600 * len(HELDOUT_SEEDS),
                        "source": "w7_heldout（2.1 主判据验证集，继承）"},
        },
        "files": files,
        "missing_files": missing,
        "note": "本文件只冻结输入；不含训练产物。SHA 由本脚本现算，未手写。",
    }
    p_sha = OUT / "data_sha.json"
    p_sha.write_text(json.dumps(data_sha, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print("wrote", p_sha.name, p_sha.stat().st_size, "B", sha256(p_sha))
    if missing:
        print("MISSING FILES:", missing)

    # ---------------- slice_check.json ----------------
    checks = []
    for s in TRAIN_SEEDS:
        rel = "results/causal_yaw90_e2/seed_%d/long_steps.npz" % s
        checks.append(check_file(rel, TRAIN_CONFIGS))
    for s in HELDOUT_SEEDS:
        rel = "results/w7_heldout/seed_%d/long_steps.npz" % s
        checks.append(check_file(rel, list(range(50))))   # 留出全用

    train_ok = all(c.get("all_asserts_pass") for c in checks[:len(TRAIN_SEEDS)])
    held_ok = all(c.get("all_asserts_pass") for c in checks[len(TRAIN_SEEDS):])
    totals = {
        "train_windows": int(sum(c.get("windows_used", 0) for c in checks[:len(TRAIN_SEEDS)])),
        "heldout_windows": int(sum(c.get("windows_used", 0) for c in checks[len(TRAIN_SEEDS):])),
        "files_checked": len(checks),
        "files_all_pass": sum(1 for c in checks if c.get("all_asserts_pass")),
    }
    slice_check = {
        "what": "OSWAM round1 取窗逐窗断言（PREREG v4.1 §2；Judger 开跑条件 4）",
        "frozen_at": "在此之前必须先落 data_sha.json",
        "data_sha_json": {"path": "results/oswam_round1/data_sha.json",
                          "sha256": sha256(p_sha), "bytes": p_sha.stat().st_size},
        "leakage_guards": {
            "obs_frames_used": [0],
            "cmd_frames_used": list(range(N)),
            "truth_frames_used": list(range(N)),
            "rule": "obs 只取窗口第 0 帧 factual；cmd 只取命令流（输入）；"
                    "a_expert 取 post−factual（真值），只进监督，不进推理输入",
            "E_operator_fit": "A1 的 (V,U) 在 1106+1107 上辨识（2.1 protocol L20），不含留出 3906–3911",
        },
        "BODY": BODY, "N": N,
        "per_file": checks,
        "totals": totals,
        "verdict": {
            "train_all_pass": bool(train_ok),
            "heldout_all_pass": bool(held_ok),
            "ready_for_training_gate": bool(train_ok and held_ok and not missing),
        },
    }
    p_sc = OUT / "slice_check.json"
    p_sc.write_text(json.dumps(slice_check, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print("wrote", p_sc.name, p_sc.stat().st_size, "B", sha256(p_sc))

    # ---------------- 控制台摘要 ----------------
    for c in checks:
        print("%-52s windows=%4d used=%4d asserts=%s"
              % (c["path"], c.get("windows_total", -1), c.get("windows_used", -1),
                 "PASS" if c.get("all_asserts_pass") else "FAIL"))
    print("totals:", json.dumps(totals, ensure_ascii=False))
    print("verdict:", json.dumps(slice_check["verdict"], ensure_ascii=False))
    if missing:
        print("MISSING:", missing)
    return 0 if slice_check["verdict"]["ready_for_training_gate"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
