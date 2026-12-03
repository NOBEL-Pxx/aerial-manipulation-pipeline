# -*- coding: utf-8 -*-
from pathlib import Path

p = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\research\第二十七轮审稿落实_2026-11-21.md")
t = p.read_text(encoding="utf-8")

i = t.find("按五段 run 求和后应为")
j = t.find("分开表述。", i)
assert i > 0 and j > i
tail = "分开表述。" if "分开表述。" in t[i:j + 6] else "。"
old = t[i:t.find("\n", i)]
new = ("改成合计时先漏掉 v4 cell 的 60，报成 **1,010 对 943（多 67）**；用 `_probe_stopextra.py` 逐帧定位后"
       "定为 **1,070 对 943（多 127 = 60 + 60 + 7）**，并核出这 127 帧在障碍面（中位帧 4,095，区间 3,479–4,458），"
       "不是先前误写的「勘测起点」。正文两处（§V 执行区域段、契约段）、README 与本记录已统一。")
t = t.replace(old, new)

t = t.replace("### 本轮自查出的一处口径错误（已修）", "### 本轮自查出的两处口径错误（均已修）")
p.write_text(t, encoding="utf-8")
print(new[:40], "| 1,070 in file:", "1,070" in t, "| stale 1,010:", "1,010" in t)
