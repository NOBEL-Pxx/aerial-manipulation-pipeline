# -*- coding: utf-8 -*-
"""Two clean deck figures from real logs: the 64 dangerous CLEARs and the stop profile."""
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np

BASE = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
sys.path.insert(0, str(BASE))
from guarded_inspection_v2 import guarded_motion_evidence  # noqa: E402

OUT = Path(r'C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\ppt_physical_ai_20261119\assets')
OUT.mkdir(parents=True, exist_ok=True)

CELL, BODY_R = .75, 0.2505
NAVY, BLUE, RED, GREY = '#0D1326', '#2563EB', '#C0392B', '#8A94A6'
BOX_C = np.array([7.529, -26.969, 8.000])
BOX_H = np.array([2.5, 2.5, 4.0])
LO, HI = BOX_C - BOX_H, BOX_C + BOX_H

cjk = None
for name in ('Microsoft YaHei', 'SimHei', 'Noto Sans CJK SC', 'Source Han Sans SC'):
    if any(f.name == name for f in font_manager.fontManager.ttflist):
        cjk = name
        break
print('cjk font:', cjk)
plt.rcParams.update({'font.size': 9, 'font.family': cjk or 'DejaVu Sans',
                     'axes.unicode_minus': False, 'axes.edgecolor': '#33383F',
                     'axes.linewidth': 0.8, 'figure.facecolor': 'white'})


def in_box(c):
    c = np.asarray(c, float)
    return bool(np.all(c >= LO - 1e-6) and np.all(c <= HI + 1e-6))


def corridor_cells(pos, tgt, horizon):
    pos = np.asarray(pos, float)
    delta = np.asarray(tgt, float) - pos
    d = float(np.linalg.norm(delta))
    endpoint = pos + delta * (horizon / max(d, 1e-9))
    centers = np.linspace(pos, endpoint, max(2, int(horizon / .2) + 1))
    return {tuple(np.round(p / CELL) * CELL) for p in centers}


# ---------- (A) the dangerous CLEARs ----------
ROOT = BASE / 'results' / 'guarded_fallback_gui_v2_20261119'
free, occ, dangerous = set(), set(), []
for line in open(ROOT / 'unseen_guarded' / 'evidence.jsonl', encoding='utf-8'):
    if not line.strip():
        continue
    r = json.loads(line)
    k = r.get('kind')
    if k == 'map_delta':
        for c in r.get('added_free', ()):
            free.add(tuple(np.round(np.asarray(c) / CELL) * CELL))
        for c in r.get('removed_free', ()):
            free.discard(tuple(np.round(np.asarray(c) / CELL) * CELL))
        for c in r.get('added_occupied', ()):
            occ.add(tuple(np.round(np.asarray(c) / CELL) * CELL))
        for c in r.get('removed_occupied', ()):
            occ.discard(tuple(np.round(np.asarray(c) / CELL) * CELL))
    elif k == 'guarded_query' and 'target' in r:
        g = guarded_motion_evidence(r['position'], r['target'], r['velocity'], occ, free)
        if any(in_box(c) for c in corridor_cells(r['position'], r['target'], g['horizon_m'])):
            dangerous.append((r['sample'], r['verdict']))

FIRST_CONTACT = 3615
reaching = [s for s, v in dangerous]
cleared = [s for s, v in dangerous if v == 'clear']
pre = [s for s in cleared if s < FIRST_CONTACT]
dur = [s for s in cleared if s >= FIRST_CONTACT]
t = lambda s: (s - FIRST_CONTACT) / 60.
print('corridors reaching box %d, clear %d; pre %d, during %d, span %.2f..%.2f s'
      % (len(reaching), len(cleared), len(pre), len(dur), t(cleared[0]), t(cleared[-1])))

fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(9.4, 3.0), gridspec_kw={'width_ratios': [2.45, 1]})
ax1.axvspan(0, 26.6, color=RED, alpha=0.09, lw=0)
ax1.text(11.0, 0.60, '持续接触 26.6 s', color=RED, ha='center', fontsize=9)
ax1.plot([t(s) for s in pre], [0.30] * len(pre), 'o', ms=6, color=BLUE)
ax1.plot([t(s) for s in dur], [0.10] * len(dur), 'o', ms=6, color=RED)
ax1.axvline(0, color='#666', lw=0.8, ls='--')
ax1.text(0.2, 0.42, '首次接触', fontsize=8.5, color='#555')
ax1.set_xlim(-6.8, 28); ax1.set_ylim(-0.05, 0.85)
ax1.set_yticks([0.30, 0.10])
ax1.set_yticklabels(['13 次\n碰撞前', '51 次\n接触中'], fontsize=9)
ax1.set_xlabel('相对首次接触的时间（s）')
ax1.tick_params(axis='y', length=0)
ax1.set_title('(a) 64 次“危险 CLEAR”落在时间轴哪里', fontsize=10, loc='left')
for s in ax1.spines.values():
    s.set_visible(False)

ax2.bar([0], [64], color=BLUE, width=0.5)
ax2.text(0, 65, '64', ha='center', fontsize=10, color=NAVY)
ax2.bar([1], [64], color=GREY, width=0.5)
ax2.text(1, 65, '64', ha='center', fontsize=10, color=NAVY)
ax2.set_xticks([0, 1]); ax2.set_xticklabels(['撤回前\nCLEAR', '撤回后\nUNDECIDABLE'], fontsize=9)
ax2.set_ylim(0, 76); ax2.set_yticks([])
ax2.set_title('(b) 同一批查询的判决翻转', fontsize=10, loc='left')
for s in ['top', 'right', 'left']:
    ax2.spines[s].set_visible(False)
fig.tight_layout()
fig.savefig(OUT / 'fig_causal.png', dpi=200, facecolor='white')
plt.close(fig)

# ---------- (B) refusal to halt ----------
AB = BASE / 'results' / 'guarded_fallback_gui_v2_ablate_20261119' / 'unseen_guarded_ablate'
fl = np.load(AB / 'flight.npy')
d = np.maximum(np.maximum(LO - fl[:, :3], fl[:, :3] - HI), 0)
gap = np.linalg.norm(d, axis=1)
sp = np.linalg.norm(np.diff(fl[:, :3], axis=0), axis=1) * 60.
i0, i1 = 3306, 3485
tt = np.arange(i1 - i0) / 60.
fig, (axa, axb) = plt.subplots(2, 1, figsize=(5.6, 4.2), sharex=True)
axa.plot(tt, gap[i0:i1], color=NAVY, lw=1.6)
axa.set_ylabel('到障碍面的距离 (m)')
axa.annotate('拒判 0.876 m', (0.02, gap[i0]), (0.85, 0.885), fontsize=8.5,
             arrowprops=dict(arrowstyle='-', color='#666'))
axa.annotate('停机 0.299 m', (tt[-1], gap[i1]), (1.72, 0.62), fontsize=8.5,
             arrowprops=dict(arrowstyle='-', color='#666'))
axa.set_ylim(0.2, 0.95)
axb.plot(tt, sp[i0:i1], color=BLUE, lw=1.6)
axb.set_ylabel('速度 (m/s)'); axb.set_xlabel('距拒判的时间 (s）'.replace('）', ')'))
axb.axhline(0.22, color=GREY, lw=0.8, ls=':')
axb.text(1.85, 0.245, '蠕动 0.22 m/s', fontsize=8.5, color='#555')
axb.annotate('0.5 s 内刹到 0.18 m/s', (0.5, 0.176), (0.72, 0.36), fontsize=8.5,
             arrowprops=dict(arrowstyle='-', color='#666'))
for ax in (axa, axb):
    ax.axvline(3.0, color=RED, lw=0.9, ls='--')
    ax.text(2.86, ax.get_ylim()[0] + 0.10 * (ax.get_ylim()[1] - ax.get_ylim()[0]),
            '3 s 计时器到点', color=RED, fontsize=8.5, ha='right')
    for s in ['top', 'right']:
        ax.spines[s].set_visible(False)
fig.tight_layout()
fig.savefig(OUT / 'fig_stop.png', dpi=200, facecolor='white')
plt.close(fig)
print('ok', (OUT / 'fig_causal.png').stat().st_size, (OUT / 'fig_stop.png').stat().st_size)
