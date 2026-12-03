"""Fig. 9: the ring the gate is documented to use, the ring it builds, and what
that difference does to the four factorial flights.

Panels (a) and (b) draw the same query (visible run, sequence 243) under the two
ring conventions: the commanded segment thickened by 0.55 m and intersected with
the 0.75 m lattice, versus the segment's cells summed with {-1,0,1}^3. Panel (c)
plots, for each of the four arms, how far from the barrier face the gate refused.

The query, its map, the cells and the arm outcomes are all read from recorded runs
(audit_supercover_gap.replay and results/factorial_2x2_20261120/*).
"""
import json, sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Rectangle

sys.path.insert(0, r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
from guarded_inspection_v3 import _lattice_cells
from guarded_inspection_v4 import _cells
from audit_supercover_gap import replay

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
VIS = ROOT / 'results/guarded_fallback_gui_v2_20261119/visible_guarded'
ARM = ROOT / 'results/factorial_2x2_20261120'
OUT = ROOT / 'r3_collision_inject_20261115/fig9_spec_impl.pdf'
CELL, RADIUS = .75, .55
FACE_Y = -26.968663964602037 + 2.5
SEQ = 243


def gate_horizon(q):
    pos = np.asarray(q['position'], float)
    tgt = np.asarray(q['target'], float)
    vel = np.asarray(q.get('velocity', [0., 0., 0.]), float)
    delta = tgt - pos
    distance = float(np.linalg.norm(delta))
    speed = max(float(np.linalg.norm(vel)), .5)
    braking = speed * .4 + speed * speed / (2 * 1.5)
    horizon = min(distance, .6 + braking)
    return pos, pos + delta * (horizon / max(distance, 1e-9)), horizon


def cells_xy(cells, z0):
    return sorted({(c[0], c[1]) for c in cells if abs(c[2] - z0) <= CELL})


def draw(ax, occ, corridor, ring, z0, colour, dashed):
    for (x, y) in cells_xy(corridor, z0):
        ax.add_patch(Rectangle((x - CELL / 2, y - CELL / 2), CELL, CELL,
                               facecolor='#ececec', edgecolor='#b4b4b4', lw=.35, zorder=1))
    for (x, y) in cells_xy(ring, z0):
        ax.add_patch(Rectangle((x - CELL / 2, y - CELL / 2), CELL, CELL,
                               facecolor='none', edgecolor=colour, lw=1.0,
                               ls='--' if dashed else '-', zorder=3))
    for (x, y) in cells_xy(occ, z0):
        ax.add_patch(Rectangle((x - CELL / 2, y - CELL / 2), CELL, CELL,
                               facecolor='#2b2b2b', edgecolor='none', zorder=4))


def main():
    checks, _, _, _ = replay(VIS)
    q = occ = None
    for c, o, f in checks:
        if c['sequence'] == SEQ:
            q, occ = c, o
            break
    if q is None:
        raise SystemExit('query not found')
    pos, end, horizon = gate_horizon(q)
    corridor = _lattice_cells(pos, end, CELL)
    doc = _cells(pos, end, RADIUS, CELL)
    offsets = [(x, y, z) for x in (-RADIUS, 0., RADIUS)
               for y in (-RADIUS, 0., RADIUS) for z in (-RADIUS, 0., RADIUS)]
    impl = {tuple(np.round((np.asarray(c) + o) / CELL) * CELL) for c in corridor for o in offsets}
    occ_doc = doc & occ
    occ_impl = impl & occ
    print('query', SEQ, 'horizon', round(horizon, 3), 'corridor', len(corridor),
          'doc', len(doc), 'impl', len(impl), 'occ doc', len(occ_doc), 'occ impl', len(occ_impl))

    fig = plt.figure(figsize=(7.05, 2.32))
    gs = fig.add_gridspec(1, 3, width_ratios=[1., 1., 1.18], wspace=.30,
                          left=.075, right=.985, bottom=.17, top=.855)

    z0 = pos[2]
    boxes = list(doc | impl)
    lo = np.array([min(c[0] for c in boxes), min(c[1] for c in boxes)]) - CELL * .8
    hi = np.array([max(c[0] for c in boxes), max(c[1] for c in boxes)]) + CELL * .8

    ax = fig.add_subplot(gs[0])
    draw(ax, occ, corridor, doc, z0, '#1f5fa8', False)
    ax.set_title('(a) documented ring, 0.55 m\n%d cells, %d occupied'
                 % (len(doc), len(occ_doc)), fontsize=7)
    ax.set_ylabel('y (m)', fontsize=6.5)

    ax2 = fig.add_subplot(gs[1])
    draw(ax2, occ, corridor, impl, z0, '#c8540e', True)
    ax2.set_title('(b) implemented ring, $\\pm1$ cell\n%d cells, %d occupied'
                  % (len(impl), len(occ_impl)), fontsize=7)

    for a in (ax, ax2):
        a.plot([pos[0], end[0]], [pos[1], end[1]], color='#1f5fa8', lw=1.3, zorder=5)
        a.set_xlim(lo[0], hi[0])
        a.set_ylim(lo[1], hi[1])
        a.set_aspect('equal')
        a.tick_params(labelsize=6)
        a.set_xlabel('x (m)', fontsize=6.5)

    ax3 = fig.add_subplot(gs[2])
    rows = json.loads((ARM / 'score.json').read_text(encoding='utf-8'))
    by = {r['arm']: r for r in rows}
    pairs = [('walk_impl', 'sample_impl', '#c8540e', 's', 'both corridors, $\\pm1$ cell'),
             ('walk_doc', 'sample_doc', '#1f5fa8', 'o', 'both corridors, 0.55 m')]
    for a, b, colour, marker, label in pairs:
        if a not in by or b not in by:
            continue
        pa = np.asarray(by[a]['refusal_position'][:2], float)
        pb = np.asarray(by[b]['refusal_position'][:2], float)
        ax3.plot(pa[0], pa[1], marker=marker, ms=6, color=colour, zorder=6,
                 markerfacecolor='none', mew=1.2)
        ax3.plot(pb[0], pb[1], marker=marker, ms=3.2, color=colour, zorder=7)
        offset = (8, -9) if 'impl' in a else (8, -12)
        ax3.annotate(label, (pa[0], pa[1]), textcoords='offset points',
                     xytext=offset, fontsize=6, color=colour, ha='left')
    if 'walk_impl' in by and 'walk_doc' in by:
        pa = np.asarray(by['walk_impl']['refusal_position'][:2], float)
        pb = np.asarray(by['walk_doc']['refusal_position'][:2], float)
        ax3.annotate('', xy=(pb[0], pb[1]), xytext=(pa[0], pa[1]),
                     arrowprops=dict(arrowstyle='<->', lw=.8, color='#333333'))
        ax3.text((pa[0] + pb[0]) / 2 + .022, (pa[1] + pb[1]) / 2 + .028,
                 f'{np.linalg.norm(pb - pa) * 1e3:.0f} mm', fontsize=6.4)
    ax3.set_xlim(6.44, 6.75)
    ax3.set_ylim(-23.12, -22.72)
    ax3.set_aspect('equal')
    ax3.tick_params(labelsize=5.8)
    ax3.set_xlabel('x (m)', fontsize=6.5)
    ax3.set_ylabel('y (m)', fontsize=6.5)
    ax3.set_title('(c) refusal point, four arms\nno contact in any arm', fontsize=7)

    fig.savefig(OUT)
    print('wrote', OUT)


if __name__ == '__main__':
    main()
