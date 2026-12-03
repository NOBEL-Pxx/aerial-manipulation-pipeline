"""Body or margin? When does the certificate stop being sufficient, and was there
a state at which stopping was still certifiable?

Three questions the previous audits could not answer, all asked frame by frame
against the certificate that was in force at that frame:

  1. Clearance around the flown reference point.  For every frame take the
     distance from the measured position to the nearest cell of the certificate's
     free set, minus the body radius.  That single number c(tau) reproduces the
     whole radius ladder: the observed body leaves known-free at c <= 0, and the
     inflated region leaves it at c <= eps.  It separates "the observed body was
     outside the certificate" from "the margin was too small to certify it".

  2. Lead time of the stop clause.  At every frame ask whether the stop sweep
     (radius r_env + eps, closure c(v)) is certified inside known-free.  The
     first frame where that fails is the last moment at which a predictive
     monitor could have acted; the first frame where containment fails is the
     moment a detection-only monitor fires.  Their difference is the lead time.

  3. Was the refusal too late.  For each withdrawn permit, walk backwards over
     the recorded frames and find the most recent frame at which the stop sweep
     was still certified.  If one exists, the permit could have been discharged
     there; if none exists within the search window, the map never covered the
     stopping region and timing is not the cause.

Plus: the same withdrawn states evaluated at two stop radii (sample composition),
and the measured cost of one monitor step.

Read-only, cell resolution, gate lattice.  Output: results/monitor_lead_20261120/
"""
import json, sys, time
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
from audit_supercover_gap import CASES, LOWI, HIGHI, CELL, replay, tube          # noqa: E402
from audit_contract_envelope import horizon_of, closure                          # noqa: E402
from audit_exec_region import CASES as FRAME_CASES, positions_of, ball_cells     # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/monitor_lead_20261120'
RENV = 0.4330
DT = 1.0 / 60.0
RADII = [0.0, 0.05, 0.10, 0.15, 0.208, 0.30, 0.400, 1.200]
LOOKBACK = 240          # frames searched backwards: 4 s at 60 Hz

LAT = np.stack(np.meshgrid(np.arange(LOWI[0], HIGHI[0] + 1),
                           np.arange(LOWI[1], HIGHI[1] + 1),
                           np.arange(LOWI[2], HIGHI[2] + 1), indexing='ij'),
               -1).reshape(-1, 3) * CELL          # (N, 3) cell centres


def _flat(pts):
    idx = np.round(np.asarray(pts, float) / CELL).astype(np.int64)
    idx = idx - LOWI
    return (idx[:, 0] * (HIGHI[1] - LOWI[1] + 1) + idx[:, 1]) * (HIGHI[2] - LOWI[2] + 1) + idx[:, 2]


LAT_ID = _flat(LAT)


def trees(free, occ):
    """KD-trees over non-free cell centres and over occupied cell centres."""
    fid = _flat(np.asarray(sorted(free), float)) if free else np.zeros(0, np.int64)
    mask = ~np.isin(LAT_ID, fid)
    tnf = cKDTree(LAT[mask])
    to = cKDTree(np.asarray(sorted(occ), float)) if occ else None
    return tnf, to


def stop_class(pos, dhat, speed, free, occ, rc):
    sweep = tube(pos, pos + dhat * closure(speed), rc)
    if sweep & occ:
        return 2                     # touches occupied
    if not sweep <= free:
        return 1                     # reaches unknown
    return 0                         # certified


def frames_of(run, n):
    """Per-frame position, speed, unit velocity from the log (dt = 1/60 s)."""
    pos = positions_of(run)[:n]
    vel = np.zeros_like(pos)
    if n > 2:
        vel[1:-1] = (pos[2:] - pos[:-2]) / (2 * DT)
        vel[0] = (pos[1] - pos[0]) / DT
        vel[-1] = (pos[-1] - pos[-2]) / DT
    sp = np.linalg.norm(vel, axis=1)
    dh = np.where(sp[:, None] > 1e-4, vel / np.maximum(sp, 1e-9)[:, None],
                  np.array([[1., 0., 0.]]))
    return pos, sp, dh


def in_force(tl, n):
    """Index of the last non-blocked certificate at or before each frame (-1 none)."""
    idx = np.full(n, -1, int)
    j = -1
    k = 0
    for i in range(n):
        while k < len(tl) and tl[k][0] <= i:
            if tl[k][1] != 'blocked':
                j = k
            k += 1
        idx[i] = j
    return idx


def scan(rel):
    run = ROOT / rel
    if not (run / 'evidence.jsonl').exists():
        print('SKIP', rel); return None
    checks, _o, _f, _c = replay(run)
    pos, sp, dh = frames_of(run, len(positions_of(run)))
    n = len(pos)
    tl = sorted([(int(q['sample']), (q.get('verdict') or '').lower(), occ, free)
                 for q, occ, free in checks], key=lambda x: x[0])
    fidx = in_force(tl, n)
    dmin = np.full(n, np.inf)
    docc = np.full(n, np.inf)
    scert = np.full(n, 3, int)        # 3 = no certificate in force
    cover = {r: 0 for r in RADII}
    occ_hit = {r: 0 for r in RADII}
    cviol = {r: set() for r in RADII}
    tnf = to = None; tk = -2
    for i in range(n):
        j = fidx[i]
        if j < 0:
            continue
        if j != tk:
            tnf, to = trees(tl[j][3], tl[j][2]); tk = j
        dmin[i] = tnf.query(pos[i], k=1)[0]
        if to is not None:
            docc[i] = to.query(pos[i], k=1)[0]
        scert[i] = stop_class(pos[i], dh[i], sp[i], tl[j][3], tl[j][2], RENV + 0.208)
        cc = (dmin[i] - RENV)
        for r in RADII:
            if cc <= r:
                cover[r] += 1
                cviol[r].add(tl[j][0])
            if docc[i] <= RENV + r:
                occ_hit[r] += 1
    valid = fidx >= 0
    c = (dmin - RENV)[valid]
    cf = np.zeros(n, bool)
    cf[valid] = c <= 0.208
    sf = (~(scert == 0)) & valid                 # stop clause unserved, certificate in force
    # a sustained containment failure (>= 0.5 s) preceded by >= 5 s of healthy containment
    # is what a monitor would have to catch; the contiguous stretch of stop-clause failure
    # immediately before it is the lead a predictive clause would have bought.
    SUS, PRE = 30, 300
    lead = None
    onset = None
    okruns = cf.astype(int)
    for tau in range(PRE, n - SUS):
        if cf[tau] and cf[tau:tau + SUS].all() and not cf[tau - PRE:tau].any():
            onset = tau
            break
    if onset is not None:
        k = 0
        i = onset - 1
        while i >= 0 and sf[i] and not cf[i]:
            k += 1; i -= 1
        lead = dict(onset_frame=onset, frames=k, seconds=round(k * DT, 2),
                    metres=round(float(np.sum(sp[onset - k:onset]) * DT), 3) if k else 0.0)
    pred_only = int((sf & ~cf).sum())
    cover_only = int((cf & ~sf).sum())
    row = dict(case=rel, frames=int(n), frames_with_certificate=int(valid.sum()),
               min_clearance_m=round(float(c.min()), 4),
               median_clearance_m=round(float(np.median(c)), 4),
               p05_clearance_m=round(float(np.percentile(c, 5)), 4),
               cover=cover, occ_hit=occ_hit,
               violating_certificates={r: len(v) for r, v in cviol.items()},
               stop={'certified': int((scert == 0).sum()), 'unknown': int((scert == 1).sum()),
                     'occupied': int((scert == 2).sum()),
                     'no_certificate': int((scert == 3).sum())},
               first=dict(containment_onset=onset, lead=lead,
                          stop_fails_cover_ok=pred_only, cover_fails_stop_ok=cover_only))
    print(rel, 'n', n, 'min c %.4f' % row['min_clearance_m'], 'cover208', cover[0.208],
          'stop', row['stop'], 'lead', lead)
    return row, dict(scert=scert, valid=valid, pos=pos)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    out = {'dt': DT, 'renv': RENV, 'radii': RADII, 'lookback_frames': LOOKBACK, 'runs': []}
    order = list(dict.fromkeys(list(FRAME_CASES) + list(CASES)))
    store = {}
    for rel in order:
        r = scan(rel)
        if r is None:
            continue
        out['runs'].append(r[0])
        store[Path(rel).name] = r[1]

    # ---- withdrawals: stop class, same-state radii, and the walkback ----------
    walk = []
    for rel in CASES:
        run = ROOT / rel
        if not (run / 'evidence.jsonl').exists():
            continue
        checks, _o, _f, _c = replay(run)
        for q, occ, free in checks:
            if not occ:
                continue
            if (q.get('verdict') or '').lower() != 'clear':
                continue
            pos, end, speed, dhat = horizon_of(q)
            if not (tube(pos, end, RENV + 0.208) - occ - free):
                continue                                  # kept, not withdrawn
            rec = dict(case=Path(rel).name, seq=int(q['sequence']), sample=int(q['sample']),
                       speed=round(speed, 3),
                       stop208=stop_class(pos, dhat, speed, free, occ, RENV + 0.208),
                       stop400=stop_class(pos, dhat, speed, free, occ, RENV + 0.400),
                       lookback=None)
            pf = store.get(Path(rel).name)
            if pf is not None:
                i0 = int(q['sample'])
                ok = (pf['scert'] == 0)
                p = pf['pos']
                kf = None
                for k in range(1, LOOKBACK + 1):
                    i = i0 - k
                    if i < 0:
                        break
                    if ok[i]:
                        kf = k
                        break
                rec['lookback'] = (dict(frames=kf, seconds=round(kf * DT, 2),
                                        metres=round(float(np.linalg.norm(p[i0] - p[i0 - kf])), 3))
                                   if kf is not None else dict(frames=None, seconds=None, metres=None))
            walk.append(rec)

    unable = [w for w in walk if w['stop208'] != 0]
    with_state = [w for w in unable if w['lookback'] and w['lookback']['frames']]
    no_state = [w for w in unable if w['lookback'] and not w['lookback']['frames']]
    lags = [w['lookback']['frames'] for w in with_state]
    same = dict(both_certified=sum(1 for w in walk if w['stop208'] == 0 and w['stop400'] == 0),
                certified_208_only=sum(1 for w in walk if w['stop208'] == 0 and w['stop400'] != 0),
                certified_400_only=sum(1 for w in walk if w['stop208'] != 0 and w['stop400'] == 0),
                neither=sum(1 for w in walk if w['stop208'] != 0 and w['stop400'] != 0))
    out['withdrawals'] = dict(
        rows=len(walk), stop_not_certified=len(unable),
        earlier_certified_state=len(with_state), none_in_window=len(no_state),
        lag_frames_median=float(np.median(lags)) if lags else None,
        lag_frames_max=int(max(lags)) if lags else None,
        lag_metres_median=round(float(np.median([w['lookback']['metres'] for w in with_state])), 3)
        if with_state else None,
        same_state_radii=same, detail=walk)

    # ---- cost of one monitor step ---------------------------------------------
    rel = order[0]
    run = ROOT / rel
    checks, _o, _f, _c = replay(run)
    pos, sp, dh = frames_of(run, len(positions_of(run)))
    tl = sorted([(int(q['sample']), (q.get('verdict') or '').lower(), occ, free)
                 for q, occ, free in checks], key=lambda x: x[0])
    fidx = in_force(tl, len(pos))
    ts, tr = [], []
    tnf = to = None; tk = -2
    for i in range(0, len(pos), 4):
        j = fidx[i]
        if j < 0:
            continue
        if j != tk:
            t0 = time.perf_counter()
            tnf, to = trees(tl[j][3], tl[j][2]); tk = j
            tr.append((time.perf_counter() - t0) * 1e3)
        t0 = time.perf_counter()
        tnf.query(pos[i], k=1)
        cells = ball_cells(pos[i], RENV + 0.208)
        _ = cells <= tl[j][3]
        stop_class(pos[i], dh[i], sp[i], tl[j][3], tl[j][2], RENV + 0.208)
        ts.append((time.perf_counter() - t0) * 1e3)
    ts = np.asarray(ts); tr = np.asarray(tr)
    interval = (len(pos) / 4) / max(tr.size, 1)          # in sampled steps, not frames
    frames_between = interval * 4                        # the loop advances 4 frames per step
    out['monitor_cost_ms'] = dict(
        step_samples=int(ts.size), step_mean=round(float(ts.mean()), 3),
        step_p95=round(float(np.percentile(ts, 95)), 3),
        step_p99=round(float(np.percentile(ts, 99)), 3), step_max=round(float(ts.max()), 3),
        rebuild_samples=int(tr.size), rebuild_mean=round(float(tr.mean()), 3),
        rebuild_max=round(float(tr.max()), 3), switch_interval_frames=round(frames_between, 1),
        amortised=round(float(ts.mean()) + float(tr.mean()) / frames_between, 3), budget=16.667)
    print('cost ms', out['monitor_cost_ms'])

    (OUT / 'summary.json').write_text(json.dumps(out, indent=1))
    print('written', OUT / 'summary.json')
    print('withdrawals', {k: v for k, v in out['withdrawals'].items() if k != 'detail'})


if __name__ == '__main__':
    main()
