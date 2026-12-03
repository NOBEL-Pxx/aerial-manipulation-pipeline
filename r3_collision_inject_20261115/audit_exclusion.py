"""Independent evidence for excluding one flight from the tracking-tube radius.

The excluded run diverges from its reference by ~1.2 m over one passage. Two
explanations fit the logs equally well a priori: (a) the controller failed to track
(the executed path is a different curve), or (b) the log registered the executed pose
against a reference that had been moved (a rigid offset between two consistent curves).
This audit separates them with quantities the logs already carry:

  * rigidity  - if the offset vector is constant in body frame (small residual about its
                mean), the two curves are the same curve displaced, which a controller
                cannot do while it is tracking a moving setpoint;
  * speed     - a rigid offset implies |v_actual| = |v_reference| along the passage,
                since the displacement does not change with time;
  * event     - whether the passage starts at a discontinuity of the recorded reference
                (a route/version switch), rather than growing smoothly as a tracking
                error would.

Read-only; writes results/exclusion_evidence_20261120/summary.json.
"""
import json, sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/exclusion_evidence_20261120'
CRUISE = 'Inspect route'
RESAMPLE = 0.02


def load(p):
    rows = [json.loads(x) for x in p.read_text(encoding='utf-8').splitlines()]
    rows = [r for r in rows if 'requested_ref' in r]
    pos = np.asarray([r['position'] for r in rows], float)
    ref = np.asarray([r['requested_ref'] for r in rows], float)
    ph = np.asarray([r.get('phase') for r in rows], object)
    ts = np.asarray([r.get('time_s', 0.) for r in rows], float)
    rv = np.asarray([r.get('ref_velocity', [0., 0., 0.]) for r in rows], float)
    vv = np.asarray([r.get('velocity', [0., 0., 0.]) for r in rows], float)
    return pos, ref, ph, ts, rv, vv, [r.get('frame') for r in rows]


def resample(poly, step=RESAMPLE):
    seg = np.linalg.norm(np.diff(poly, axis=0), axis=1)
    out = [poly[0]]
    for i, s in enumerate(seg):
        if s < 1e-9:
            continue
        n = max(1, int(np.ceil(s / step)))
        out.append(poly[i] + (poly[i + 1] - poly[i]) * (np.arange(1, n + 1) / n)[:, None])
    return np.vstack(out)


def find_run(sub):
    hits = sorted(ROOT.glob('results/**/global_frames.jsonl'))
    for h in hits:
        if sub in str(h.parent).replace('\\', '/'):
            return h
    return None


def analyse(sub):
    fp = find_run(sub)
    if fp is None:
        return {'run': sub, 'error': 'frames not found'}
    pos, ref, ph, ts, rv, vv, frames = load(fp)
    dense = resample(ref)
    tree = cKDTree(dense)
    d_cross, idx = tree.query(pos)
    off = pos - dense[idx]
    cruise = ph == CRUISE
    out = {'run': sub, 'frames': int(len(pos)), 'cruise_frames': int(cruise.sum()),
           'cruise_cross_max': round(float(d_cross[cruise].max()), 4)}
    win = cruise & (d_cross > 0.40)
    if not win.any():
        return out
    o = off[win]
    centre = o.mean(axis=0)
    resid = o - centre
    out.update(
        window={'t': [round(float(ts[win].min()), 2), round(float(ts[win].max()), 2)],
                'frames': int(win.sum()),
                'fraction_of_cruise': round(float(win.sum() / cruise.sum()), 3)},
        offset={'mean': [round(float(x), 3) for x in centre],
                'max_abs_residual_about_mean': round(float(np.linalg.norm(resid, axis=1).max()), 4),
                'mean_abs_offset': round(float(np.linalg.norm(o, axis=1).mean()), 4)},
    )
    # speed consistency: a rigid displacement does not change the speed
    sp_act = np.linalg.norm(vv[win], axis=1)
    sp_ref = np.linalg.norm(rv[win], axis=1)
    out['speed'] = {'actual_mean': round(float(sp_act.mean()), 3),
                    'reference_mean': round(float(sp_ref.mean()), 3),
                    'abs_diff_mean': round(float(np.abs(sp_act - sp_ref).mean()), 3),
                    'abs_diff_max': round(float(np.abs(sp_act - sp_ref).max()), 3)}
    # is the reference itself frozen while the airframe flies?  A setpoint that does
    # not move cannot be "tracked badly": the pair is desynchronised.
    rs = ref[win]
    out['reference'] = {
        'extent': [round(float(x), 4) for x in (rs.max(axis=0) - rs.min(axis=0))],
        'diameter': round(float(np.linalg.norm(rs.max(axis=0) - rs.min(axis=0))), 4),
        'frames_ref_speed_zero': int((sp_ref < 1e-6).sum()),
    }
    pa = pos[win]
    out['actual'] = {'extent': [round(float(x), 3) for x in (pa.max(axis=0) - pa.min(axis=0))],
                     'diameter': round(float(np.linalg.norm(pa.max(axis=0) - pa.min(axis=0))), 3)}
    # where the passage starts: a reference discontinuity would show as a jump in ref
    jump = np.linalg.norm(np.diff(ref, axis=0), axis=1)
    i0 = int(np.argmax(win))
    lo, hi = max(0, i0 - 60), min(len(jump), i0 + 60)
    out['entry'] = {'frame': int(i0), 'largest_ref_step_within_60_frames':
                    round(float(jump[lo:hi].max()), 3) if hi > lo else 0.0,
                    'median_ref_step': round(float(np.median(jump)), 4),
                    'cross_just_before': round(float(d_cross[max(0, i0 - 1)]), 4)}
    # outside the passage the same run tracks normally
    rest = cruise & ~win
    out['outside'] = {'frames': int(rest.sum()),
                      'cross_max': round(float(d_cross[rest].max()), 4) if rest.any() else 0.0,
                      'cross_median': round(float(np.median(d_cross[rest])), 4) if rest.any() else 0.0}
    # congruence: are the two curves the same curve, displaced by one constant vector?
    # A tracking failure bends the executed curve away from the reference along the
    # passage; a registration mismatch leaves the curve intact and shifts it.
    rw = resample(ref[win])
    t_r = cKDTree(rw)
    raw, _ = t_r.query(pos[win])
    shifted = pos[win] - centre
    con, _ = t_r.query(shifted)
    back, _ = cKDTree(resample(pos[win])).query(rw)
    out['congruence'] = {
        'raw_max': round(float(raw.max()), 4), 'raw_median': round(float(np.median(raw)), 4),
        'shifted_max': round(float(con.max()), 4), 'shifted_median': round(float(np.median(con)), 4),
        'reverse_max': round(float(back.max()), 4)}
    return out


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    subs = ['second_gate_v4_20261120/unseen_v4_cell']
    res = [analyse(s) for s in subs]
    for r in res:
        print(json.dumps(r, indent=1))
    (OUT / 'summary.json').write_text(json.dumps({'excluded': res}, indent=1), encoding='utf-8')
    print('written', OUT / 'summary.json')


if __name__ == '__main__':
    main()
