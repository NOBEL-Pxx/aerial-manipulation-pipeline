# -*- coding: utf-8 -*-
"""oswam_round6_export_h128.py -- 导出 round6 的 h=128/seed0 权重（round7 的输入）

背景：round6 的容量扫描（`oswam_round6_capacity.py`）只落了指标 JSON，**没有保存权重**；
round7 要拿 h=128/seed0 接闭环，必须先把这份权重按 round2 的格式落盘并钉 SHA。
本件只做「确定性复现 + 导出」，不引入任何新超参：训练路径与 round6 完全同一份代码
（`oswam_round6_capacity.train`），h=128 / seed=0 / 3,200 ep / 1× 数据（configs 0–39）。

自校验（不通过即失败）：
  · 复现出的 A2 必须等于 round6 记录值 `0.963261157274246`（差 ≤1e-12）；
  · 导出的 npz 键格式与 round2 权重文件一致（`w_` 前缀 + 六个标准化量 xmu/xsd/cmu/csd/ymu/ysd），
    这样 round5b/round7 的 `init_policy` 可以原样读取，只改路径与宽度两处。

用法：python -X utf8 oswam_round6_export_h128.py
"""
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

BASE = Path(__file__).resolve().parent
sys.path.insert(0, str(BASE))

import oswam_round6_capacity as C                                  # noqa: E402

R6 = BASE / "results" / "oswam_round6"
OUT_DIR = R6 / "exports"
H, SEED = 128, 0
REF_A2 = 0.963261157274246        # results/oswam_round6/runs/h128_s0.json
TOL = 1e-12


def _sha(p: Path) -> str:
    h = hashlib.sha256(); h.update(p.read_bytes()); return h.hexdigest()


def main() -> int:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    net, norm, meta = C.train(H, SEED, C.EPOCHS, C.CFG_1X)
    arms = C.evaluate(net, norm, C.CFG_1X)
    a2 = arms["A2"]["r2_mean"]
    print("[TRAIN] h=%d seed=%d params=%d A2=%.15f (ref %.15f, diff=%.2e)"
          % (H, SEED, meta["params"], a2, REF_A2, abs(a2 - REF_A2)), flush=True)
    if abs(a2 - REF_A2) > TOL:
        print("[ABORT] 复现的 A2 与 round6 记录不一致，不导出"); return 3
    sd = {("w_" + k.replace(".", "_")): v.detach().cpu().numpy().astype(np.float32)
          for k, v in net.state_dict().items()}
    sd.update({k: np.asarray(norm[k], dtype=np.float64)
               for k in ("xmu", "xsd", "cmu", "csd", "ymu", "ysd")})
    p = OUT_DIR / ("weights_h%d_s%d_round2fmt.npz" % (H, SEED))
    np.savez(p, **sd)
    doc = {"what": "round6 h=128/seed0 权重导出（round2 格式，供 round7 闭环接入）",
           "source": "oswam_round6_capacity.train(h=128, seed=0, 3200ep, configs 0-39)",
           "params": meta["params"], "h": H, "seed": SEED, "epochs": C.EPOCHS,
           "n_train_windows": meta["n_train_windows"],
           "a2_reproduced": a2, "a2_round6_recorded": REF_A2, "abs_diff": abs(a2 - REF_A2),
           "arms": arms, "keys": sorted(sd.keys()), "file": p.name,
           "bytes": p.stat().st_size, "sha256": _sha(p),
           "norm_arrays": ["xmu", "xsd", "cmu", "csd", "ymu", "ysd"],
           "note": "round6 原扫描未落权重；本件为确定性复现导出，训练路径与 round6 相同"}
    q = OUT_DIR / "weights_h128_s0_export.json"
    q.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[EXPORT] %s %d B %s" % (p.name, p.stat().st_size, _sha(p)))
    print("[KEYS] %d 个: %s ... + %s" % (len(sd), sorted(k for k in sd if k.startswith('w_'))[:3],
                                         ["xmu", "xsd", "cmu", "csd", "ymu", "ysd"]))
    print("[META] %s %d B %s" % (q.name, q.stat().st_size, _sha(q)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
