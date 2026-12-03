# -*- coding: utf-8 -*-
"""Figure of the v2 two-tier guard: where it stopped on a known barrier, and what an
invisible barrier does to the same rule."""
import io, json, os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Rectangle

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
V2 = os.path.join(BASE, r"results\guarded_fallback_gui_v2_20261119")
CELL = 0.75
BARRIER = np.array([7.529, -26.969])
HALF = np.array([2.5, 2.5])
RADIUS = 0.55
FRONT = BARRIER[1] - HALF[1]


def jload(path):
    with io.open(path, "r", encoding="utf-8") as fh:
        return json.load(fh)


def evrows(run):
    with io.open(os.path.join(V2, run, "evidence.jsonl"), "r", encoding="utf-8") as fh:
        return [json.loads(l) for l in fh if l.strip()]


def occupancy(run):
    return np.asarray(jload(os.path.join(V2, run, "occupied_voxels.json")), dtype=float).reshape(-1, 3)


fig, ax = plt.subplots(1, 3, figsize=(15.6, 4.4), dpi=200,
                       gridspec_kw=dict(width_ratios=[1.05, 1., 1.15]))

# ---- (a) known barrier, plan view
axa = ax[0]
fl = np.load(os.path.join(V2, 'visible_guarded', 'flight.npy'))
occ = occupancy('visible_guarded')
sel = ((occ[:, 1] > -31) & (occ[:, 1] < -18) & (occ[:, 0] > -4) & (occ[:, 0] < 18)
       & (np.abs(occ[:, 2] - 7.875) < 2.5))
axa.scatter(occ[sel, 0], occ[sel, 1], s=16, marker='s', c='#9aa5b1', linewidths=0,
            label='occupied voxels')
axa.add_patch(Rectangle(BARRIER - HALF, *(2 * HALF), fill=False, edgecolor='#c1121f',
                        linewidth=1.6, label='barrier box'))
axa.plot(fl[:, 0], fl[:, 1], color='#1f4e79', linewidth=1.7, label='flight path')
halt = fl[-1]
axa.add_patch(Rectangle(halt[:2] - RADIUS, 2 * RADIUS, 2 * RADIUS, fill=False,
                        edgecolor='#1f4e79', linewidth=1.1, linestyle='--',
                        label='envelope at halt'))
axa.plot([halt[0], halt[0]], [halt[1], FRONT], color='#c1121f', linewidth=1., linestyle=':')
axa.text(halt[0] + 0.4, 0.5 * (halt[1] + FRONT), '0.877 m', color='#c1121f', fontsize=9, va='center')
axa.plot(halt[0], halt[1], 'o', color='#1f4e79', markersize=5)
axa.annotate('halt after 24.6 m', halt[:2], textcoords='offset points', xytext=(-92, 4),
             fontsize=8.5, color='#1f4e79')
axa.set_xlim(-4, 18)
axa.set_ylim(-30.5, -18.5)
axa.set_xlabel('x (m)')
axa.set_ylabel('y (m)')
axa.set_title('(a) known barrier: 24.6 m flown, 0 contacts', fontsize=9.5)
axa.legend(loc='lower left', fontsize=7.2, frameon=False)
axa.grid(alpha=.25, linewidth=.6)

# ---- (b) verdicts, visible run
axb = ax[1]
ev = [r for r in evrows('visible_guarded') if r['kind'] in ('guarded_query', 'guarded_recheck')]
ys = [r['position'][1] for r in ev]
verdict = [r['verdict'] for r in ev]
cl = [i for i, v in enumerate(verdict) if v == 'clear']
bl = [i for i, v in enumerate(verdict) if v == 'blocked']
axb.plot(range(len(ev)), ys, color='#1f4e79', linewidth=1.4, zorder=2)
axb.scatter(cl, [ys[i] for i in cl], s=12, c='#1f4e79', zorder=3, label='clear')
axb.scatter(bl, [ys[i] for i in bl], s=16, c='#c1121f', zorder=3, label='blocked (hold)')
axb.axhline(FRONT, color='#c1121f', linewidth=1., linestyle='--')
axb.text(4, FRONT - 0.9, 'barrier front face', color='#c1121f', fontsize=8)
axb.annotate('8 blocked queries:\ndecelerate and hold', (bl[0], ys[bl[0]]),
             textcoords='offset points', xytext=(-95, -30), fontsize=8, color='#c1121f')
axb.set_xlabel('guard query index')
axb.set_ylabel('y (m)')
axb.set_title('(b) 138 queries: 122 clear, 16 blocked, 0 undecidable', fontsize=9.5)
axb.legend(loc='upper right', fontsize=7.2, frameon=False)
axb.grid(alpha=.25, linewidth=.6)

# ---- (c) invisible barrier, same rule
axc = ax[2]
un = np.load(os.path.join(V2, 'unseen_guarded', 'flight.npy'))
probe = jload(os.path.join(V2, 'unseen_guarded', 'contact_probe.json'))
axc.plot(np.arange(len(un)), un[:, 1], color='#6b4c9a', linewidth=1.4, label='y (m)')
axc.axhline(FRONT, color='#c1121f', linewidth=1., linestyle='--')
axc.text(150, FRONT - 3., 'barrier front face (never rendered)', color='#c1121f', fontsize=8)
if probe.get('first_contact_frame') is not None:
    axc.axvspan(probe['first_contact_frame'], probe['last_contact_frame'],
                color='#f3d9dc', alpha=.85, zorder=1, label='contact')
axc.set_xlabel('simulation step (60 Hz)')
axc.set_ylabel('y (m)')
axc.set_title('(c) invisible barrier: guard cannot veto what was never seen', fontsize=9.5)
axc.text(0.03, 0.20,
         '%d contact frames, %d events, peak %.1f N\nmission timeout, 11106 steps, final y %.1f m'
         % (probe['unique_contact_poll_frames'], probe['contact_events'],
            probe['max_net_force_N'], un[-1, 1]),
         transform=axc.transAxes, fontsize=7.8, color='#6b4c9a')
axc.legend(loc='upper right', fontsize=7.2, frameon=False)
axc.grid(alpha=.25, linewidth=.6)

fig.tight_layout()
out = os.path.join(V2, 'fig_two_tier_guard.png')
fig.savefig(out, bbox_inches='tight')
print(out)
