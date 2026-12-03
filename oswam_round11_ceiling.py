# -*- coding: utf-8 -*-
"""round11 收口后的登记性测量：扰动引入的 IAE 池（无风基线 vs 有风）。

不进 results/oswam_round11（该目录已收口、manifest 48 件已签），
输出全部写到 results/ceiling_r11/。

无风：task=track（无阵风），seeds 5101-5103
有风：复用 round10 closed_loop/A0（level=1.25、gust 60），同为 5101-5103
指标：IAE = Σ_{120}^{358} 0.5(e_t+e_{t+1})·Δt，e_t = 1000‖p_t − p0_w‖，p0_w 取各 trial 自己的 summary
"""
import importlib.util
import json
import sys
import time
from pathlib import Path

import numpy as np

BASE = Path(__file__).resolve().parent
_spec = importlib.util.spec_from_file_location("r11", str(BASE / "oswam_round11_closedloop.py"))
m = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(m)

OUT = BASE / "results" / "ceiling_r11"
R10 = m.R10
DT = 1.0 / 60.0


def _iae(d: Path):
    if not (d / "summary.json").exists():
        return None
    s = json.loads((d / "summary.json").read_text(encoding="utf-8"))
    p0 = s.get("p0_w")
    if p0 is None:
        return None
    a = np.load(d / "data.npz")["data"]
    e = 1000.0 * np.linalg.norm(a[:, 13:16] - np.asarray(p0, dtype=float).reshape(1, 3), axis=1)
    iae = float((0.5 * (e[120:359] + e[121:360]) * DT).sum())
    return {"iae": iae, "peak": float(e[120:360].max()),
            "p0_w": [float(x) for x in p0], "pass_": bool(s.get("pass_")),
            "body": s.get("body_pos_dev_mm"), "att": s.get("attitude_dev_deg"),
            "dpk": s.get("dpk_N")}


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows = {}
    for s in (5101, 5102, 5103):
        d = OUT / "nowind" / ("seed_%d" % s)
        if not (d / "summary.json").exists():
            m._run_trial("A0", s, d, 1e-3, m._ctx_nominal(), g=None, task="track")
        nw = _iae(d)
        wd_dir = R10 / "closed_loop" / "A0" / ("seed_%d" % s)
        wd = _iae(wd_dir)
        rows[str(s)] = {"nowind": nw, "wind": wd,
                        "iae_nowind_dir": str(d.relative_to(BASE)).replace("\\", "/"),
                        "iae_wind_dir": str(wd_dir.relative_to(BASE)).replace("\\", "/")}
        print(json.dumps({"seed": s,
                          "iae_nowind": None if nw is None else round(nw["iae"], 6),
                          "iae_wind": None if wd is None else round(wd["iae"], 6),
                          "delta": None if (nw is None or wd is None) else round(wd["iae"] - nw["iae"], 6)},
                         ensure_ascii=False), flush=True)
    ok = [(v["nowind"]["iae"], v["wind"]["iae"]) for v in rows.values()
          if v["nowind"] and v["wind"]]
    nw_med = float(np.median([x[0] for x in ok]))
    wd_med = float(np.median([x[1] for x in ok]))
    pool_abs = wd_med - nw_med
    pool_rel = pool_abs / wd_med
    doc = {"what": "扰动引入的 IAE 池（登记性数字，不作方法证据）",
           "definition": "IAE = Σ_{120}^{358} 0.5(e_t+e_{t+1})Δt（mm·s），e_t = 1000‖p_t−p0_w‖",
           "nowind": "task=track（无阵风），seeds 5101-5103，本目录 nowind/",
           "wind": "round10 closed_loop/A0，level=1.25、gust_frames=60，同 seeds",
           "per_seed": rows,
           "median_iae_nowind": nw_med, "median_iae_wind": wd_med,
           "pool_abs_mm_s": pool_abs, "pool_rel": pool_rel,
           "how_to_read": "任何方法能把有风 IAE 压低的绝对上限是 pool_abs；"
                          "判据 A 要求 IAE ≤ 0.80·A0，对应需要消掉 20% 的池"
                          "（= {:.4f} mm·s）".format(0.20 * wd_med),
           "caveat": "FF 施加路径（v1.3）从未实现，故这不是『完美前馈天花板』；"
                     "它只度量扰动本身贡献了多少 IAE",
           "ts": time.strftime("%Y-%m-%dT%H:%M:%S")}
    (OUT / "ceiling_r11.json").write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n",
                                          encoding="utf-8")
    print("[CEILING] nowind_med=%.6f wind_med=%.6f pool=%.6f (%.2f%%)"
          % (nw_med, wd_med, pool_abs, 100 * pool_rel))
    return 0


if __name__ == "__main__":
    sys.exit(main())
