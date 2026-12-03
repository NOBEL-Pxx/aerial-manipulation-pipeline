# -*- coding: utf-8 -*-
from pathlib import Path

p = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\research\第二十七轮审稿落实_2026-11-21.md")
t = p.read_text(encoding="utf-8")

pairs = [
 ("0.208 m 下停止谓词失败 1,010 帧、包含失败 943 帧；包含失败必伴随停止失败（该记录中 0 例外）；多出的 67 帧（长 run 60、消融 run 7）在勘测起点，制动距离已伸进未观测地面。故按停止谓词的监测器**不会比包含谓词晚触发**，在此记录上早 67 帧。",
  "0.208 m 下停止谓词失败 **1,070** 帧、包含失败 943 帧；包含失败必伴随停止失败（该记录中 0 例外）；多出的 **127** 帧（unseen 60、v4 cell 60、消融 7）**全在障碍面那一段**（中位帧 4,095，区间 3,479–4,458），是制动距离先触到未观测的障碍面、机体尚未越界。故按停止谓词的监测器**不会比包含谓词晚触发**，在此记录上早 127 帧。"),
 ("按五段 run 求和后应为 **1,010 对 943**，多出 67 帧（60 + 7）。已按 run 求和改写正文两处（§V 执行区域段、契约段），并把「每次运行」与「合计」分开表述。",
  "改成合计时先漏掉 v4 cell 的 60，报成 **1,010 对 943（多 67）**；用 `_probe_stopextra.py` 逐帧定位后定为 **1,070 对 943（多 127 = 60 + 60 + 7）**，并核出这 127 帧在障碍面（中位帧 4,095），不是先前误写的「勘测起点」。正文两处（§V 执行区域段、契约段）、README 与本记录已统一。"),
]
for a, b in pairs:
    if a in t:
        t = t.replace(a, b)
        print("ok")
    else:
        print("MISS:", a[:26])

t = t.replace("22 页 / 24,836 词 / 851,136 B", "22 页 / 24,860 词 / 851,129 B")
p.write_text(t, encoding="utf-8")

# README
r = Path(r"C:\Users\Administrator\AppData\Local\Temp\supp_20261120\README.md")
s = r.read_text(encoding="utf-8")
old = """The stop predicate over the same frames fails on `1,010`
  (943 + 67: 60 in unseen, 60 in the v4 cell, 7 in the ablate run), and every containment failure is
  also a stop failure, so the stop predicate is the stricter test."""
new = """The stop predicate over the same frames fails on `1,070`
  (943 + 127: 60 in unseen, 60 in the v4 cell, 7 in the ablate run), every containment failure is
  also a stop failure, and the 127 added frames all sit on the barrier-face passage (median frame
  4,095, range 3,479-4,458) where the braking distance reaches the unobserved face first."""
assert s.count(old) == 1
r.write_text(s.replace(old, new), encoding="utf-8")
print("readme patched", len(s))
