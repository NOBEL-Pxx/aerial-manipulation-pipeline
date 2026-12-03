"""Full-frame equivalence across all five gated runs.

The cost audit compared the array decision with the KD-tree decision on every 7th
frame of one run (1,543 pairs).  Sampling is not equivalence on the frames that
matter: the 943 margin failures, the 1,070 frames the stop clause refuses, the
handover segments, and the frames on either side of a switch are exactly the frames
a sample is likely to miss.

Here every frame of every gated run that carries a certificate is decided twice,
with one array and one KD-tree per certificate, at both radii.  Disagreements are
reported with frame numbers.

Output: results/index_equiv_20261121/summary.json
"""
import json, sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from audit_supercover_gap import replay                               # noqa: E402
from audit_exec_region import CASES, positions_of                     # noqa: E402
from audit_monitor_lead import frames_of, trees                      # noqa: E402
from audit_index_cost import cert_grid, local_clearance, RENV         # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/index_equiv_20261121'
EPS_TEST = (0.0, 0.208)


def permit_index(tl, n):
    """Raw index of the certificate in force at each frame, or -1 when none permits.

    The timeline keeps every certificate, refusals included, so a frame under a
    refused certificate is -1 and not the previous permit's: a refusal certifies
    nothing, which is the domain the frame-level audit decides (30,636 frames)."""
    idx = np.full(n, -1, int)
    k = 0
    last = -1
    for i in range(n):
        while k < len(tl) and tl[k][0] <= i:
            last = k
            k += 1
        if last >= 0 and tl[last][1] != 'blocked':
            idx[i] = last
    return idx


def one(rel):
    run = ROOT / rel
    checks, _o, _f, _c = replay(run)
    pos = positions_of(run)
    pos, sp, dh = frames_of(run, len(pos))
    tl = sorted([(int(q['sample']), (q.get('verdict') or '').lower(), occ, free)
                 for q, occ, free in checks], key=lambda x: x[0])
    fidx = permit_index(tl, len(pos))
    switches = sorted({j for j in fidx if j >= 0})

    grids = {j: cert_grid(tl[j][3]) for j in switches}
    exact = {}
    for j in switches:
        tnf, _ = trees(tl[j][3], tl[j][2])
        exact[j] = tnf

    frames = int((fidx >= 0).sum())
    mism, max_abs, far = [], 0.0, 0
    for i in range(len(pos)):
        j = fidx[i]
        if j < 0:
            continue
        d_arr = local_clearance(grids[j], pos[i]) - RENV
        d_ex = float(exact[j].query(pos[i], k=1)[0]) - RENV
        if abs(d_ex) < 1.4:
            max_abs = max(max_abs, abs(d_ex - d_arr))
        else:
            far += 1
        for eps in EPS_TEST:
            if (d_ex > eps) != (d_arr > eps):
                mism.append(dict(frame=int(i), cert=int(j), eps=eps,
                                 exact=round(d_ex, 4), array=round(d_arr, 4)))
                break
    return dict(case=rel, frames=int(len(pos)), frames_with_cert=frames,
                certificates=len(switches), disagreements=len(mism),
                first=mism[:10], max_abs_difference_m=round(max_abs, 6),
                frames_nearest_outside_reach=int(far))


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    runs = [one(rel) for rel in CASES]
    tot = dict(case='all', frames=sum(r['frames'] for r in runs),
               frames_with_cert=sum(r['frames_with_cert'] for r in runs),
               certificates=sum(r['certificates'] for r in runs),
               disagreements=sum(r['disagreements'] for r in runs),
               max_abs_difference_m=max(r['max_abs_difference_m'] for r in runs),
               radii=[RENV + e for e in EPS_TEST])
    out = dict(totals=tot, runs=runs,
               note='every frame of every gated run that carries a certificate, '
                    'decided twice; one array and one KD-tree per certificate')
    (OUT / 'summary.json').write_text(json.dumps(out, indent=1))
    print(json.dumps(tot, indent=1))


if __name__ == '__main__':
    main()
