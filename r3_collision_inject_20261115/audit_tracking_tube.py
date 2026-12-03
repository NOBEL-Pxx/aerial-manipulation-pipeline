"""Measure the dynamic tracking tube from the recorded flights, not from the stop residual.

The certification clause charges a tube radius epsilon around the nominal path. The
paper used to take that radius from the terminal settling residual of the stopping
calibration (6.6 mm, rounded to 15 mm), which is a property of a controller that has
had fifteen seconds to converge, not of a vehicle flying at 0.5-1.0 m/s.

This audit measures the two things that are actually different:

  * along-track lag  - how far the vehicle trails the moving setpoint on its own path;
  * cross-track offset - how far the vehicle sits off the nominal polyline.

Only the cross-track offset eats obstacle clearance: a vehicle that trails its
setpoint by 0.5 m is still on the path, a vehicle that sits 0.5 m to the side is not.
Per frame the nominal path is the polyline through the recorded requested_ref, resampled
at 0.02 m; the frame's cross-track offset is its distance to that polyline, and its
along-track lag is the difference of projected arclengths.

Phases are reported separately because they are different regimes: Takeoff is a
vertical ramp-reference climb, Inspect route is the gated cruise, certify_stop is the
braking segment, post_halt_settle is the tail of the stop.

Output: results/tracking_tube_20261120/summary.json
"""
import json, sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/tracking_tube_20261120'
RESAMPLE = 0.02          # polyline resampling, m
CRUISE = 'Inspect route'  # the gated phase: this is the regime the clause covers


def load(frames_path):
    pos, ref, ph, ts, vel = [], [], [], [], []
    with frames_path.open(encoding='utf-8') as fh:
        for line in fh:
            fr = json.loads(line)
            if 'requested_ref' not in fr:
                continue
            pos.append(fr['position'])
            ref.append(fr['requested_ref'])
            ph.append(fr.get('phase'))
            ts.append(fr.get('time_s'))
            vel.append(fr.get('ref_velocity', [0., 0., 0.]))
    return (np.asarray(pos, float), np.asarray(ref, float),
            np.asarray(ph, object), np.asarray(ts, float), np.asarray(vel, float))


def resample(poly, step=RESAMPLE):
    """Densify a polyline so point-to-path distance is not biased by sparse refs."""
    seg = np.linalg.norm(np.diff(poly, axis=0), axis=1)
    out = [poly[0]]
    for i, s in enumerate(seg):
        if s < 1e-9:
            continue
        n = max(1, int(np.ceil(s / step)))
        out.append(poly[i] + (poly[i + 1] - poly[i]) * (np.arange(1, n + 1) / n)[:, None])
    return np.vstack(out)


def arclength_of(poly):
    return np.concatenate([[0.], np.cumsum(np.linalg.norm(np.diff(poly, axis=0), axis=1))])


def constrained_progress(dense, sl, pos, s_ref, dt, vcap=1.6):
    """Progress along the path, forced monotone.

    Nearest-point projection is ambiguous at corners: a vehicle 0.2 m off a sharp
    bend projects onto whichever leg happens to be closer, which produces jumps of
    metres in reported lag. Progress cannot jump, so the search is constrained to
    [s_prev, s_prev + vcap*dt] each frame, which is what the vehicle can actually
    have advanced at 1.6 m/s (the platform's top speed plus margin).
    """
    tree = cKDTree(dense)
    s_prev, out = 0.0, np.zeros(len(pos))
    for i, p in enumerate(pos):
        step = vcap * max(dt[i], 1.0 / 60.)
        lo = s_prev
        hi = s_prev + max(step, 0.02)
        j0, j1 = np.searchsorted(sl, lo), np.searchsorted(sl, hi)
        j1 = min(max(j1, j0 + 1), len(dense) - 1)
        sub = np.arange(j0, j1 + 1)
        d = np.linalg.norm(dense[sub] - p, axis=1)
        j = sub[int(np.argmin(d))]
        s_prev = float(sl[j])
        out[i] = s_prev
    return out


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    runs, cross_by_run, lag_by_run, inst_by_run, beyond_by_run = {}, {}, {}, {}, {}
    series = {}
    for frames_path in sorted(ROOT.glob('results/**/global_frames.jsonl')):
        pos, ref, ph, ts, vel = load(frames_path)
        if len(pos) < 10:
            continue
        name = str(frames_path.parent.relative_to(ROOT / 'results')).replace('\\', '/')
        dense = resample(ref)
        sl = arclength_of(dense)
        tree = cKDTree(dense)
        d_cross, idx = tree.query(pos)         # distance to the nominal polyline, m
        proj = sl[idx]                         # arclength of the nearest nominal point
        s_ref = arclength_of(ref)              # setpoint arclength at each frame
        dt = np.gradient(ts) if len(ts) > 2 else np.full(len(ts), 1. / 60.)
        prog = constrained_progress(dense, sl, pos, s_ref, dt)
        ahead = prog - s_ref
        beyond = prog - sl[-1]
        rows = []
        for phase in sorted(set(ph)):
            m = ph == phase
            if not m.any():
                continue
            rows.append(dict(
                phase=str(phase), frames=int(m.sum()),
                cross_max=round(float(d_cross[m].max()), 4),
                cross_p99=round(float(np.percentile(d_cross[m], 99)), 4),
                cross_p95=round(float(np.percentile(d_cross[m], 95)), 4),
                cross_median=round(float(np.median(d_cross[m])), 4),
                lag_max=round(float(np.abs(ahead[m]).max()), 4),
                ahead_max=round(float(ahead[m].max()), 4),
                behind_max=round(float(-ahead[m].min()), 4),
                beyond_max=round(float(beyond[m].max()), 4),
                inst_max=round(float(np.linalg.norm(pos[m] - ref[m], axis=1).max()), 4),
                speed_max=round(float(np.linalg.norm(vel[m], axis=1).max()), 3))
        )
        runs[name] = dict(frames=len(pos), phases=rows)
        cruise = ph == CRUISE
        med = float(np.median(d_cross[cruise])) if cruise.any() else 0.0
        mx = float(d_cross[cruise].max()) if cruise.any() else 0.0
        runs[name] = dict(frames=len(pos), cruise_median=round(med, 4),
                          cruise_cross_max=round(mx, 4), phases=rows)
        if cruise.any():
            cross_by_run[name] = d_cross[cruise]
            lag_by_run[name] = ahead[cruise]
            inst_by_run[name] = np.linalg.norm(pos[cruise] - ref[cruise], axis=1)
            beyond_by_run[name] = beyond[cruise]
        series[name] = dict(ts=ts, cross=d_cross, pos=pos, phase=ph)
        (OUT / 'runs').mkdir(exist_ok=True)
        dec = np.arange(0, len(pos), 5)
        np.savetxt(OUT / 'runs' / (name.replace('/', '__') + '.csv'),
                   np.c_[ts[dec], pos[dec], ref[dec], d_cross[dec], ahead[dec]],
                   delimiter=',', header='time_s,px,py,pz,rx,ry,rz,cross_track,progress_ahead',
                   comments='', fmt='%.6f')

    # A run whose cross-track *maximum* exceeds 0.50 m is not tracking the reference at
    # all: over some leg the executed path and the reference lie on different routes
    # (the unseen arm relocates the barrier while the mission keeps the pre-relocation
    # reference). Such a run measures route registration, not controller tracking, and
    # is excluded from the tube radius.
    excluded = [k for k, v in runs.items() if v['cruise_cross_max'] > 0.50]
    # why an excluded run is excluded: a leg-level route divergence is localised in
    # time and space (one passage at the barrier face), while a controller error is
    # spread along the route. Report which one it is instead of asserting it.
    excl_diag = {}
    for name in excluded:
        s = series[name]
        far = s['cross'] > 0.4
        if not far.any():
            continue
        rest = ~far
        excl_diag[name] = dict(
            frames_above_0p4=int(far.sum()),
            fraction=round(float(far.mean()), 3),
            t_window=[round(float(s['ts'][far].min()), 2), round(float(s['ts'][far].max()), 2)],
            centroid=[round(float(x), 2) for x in s['pos'][far].mean(axis=0)],
            extent_at_far=round(float(np.linalg.norm(
                s['pos'][far].max(axis=0) - s['pos'][far].min(axis=0))), 2),
            cross_max_outside=round(float(s['cross'][rest].max()) if rest.any() else 0.0, 4),
            cross_median_outside=round(float(np.median(s['cross'][rest])), 4))
    included = [k for k in cross_by_run if k not in excluded]
    cross = np.concatenate([cross_by_run[k] for k in included])
    lag = np.concatenate([lag_by_run[k] for k in included])
    inst = np.concatenate([inst_by_run[k] for k in included])
    ahead = np.concatenate([lag_by_run[k] for k in included])
    beyond = np.concatenate([beyond_by_run[k] for k in included])
    summary = dict(
        runs=len(runs), runs_included=len(included), runs_excluded=excluded,
        cruise_frames=int(len(cross)),
        cruise_cross_max=round(float(cross.max()), 4),
        cruise_cross_p999=round(float(np.percentile(cross, 99.9)), 4),
        cruise_cross_p99=round(float(np.percentile(cross, 99)), 4),
        cruise_cross_p95=round(float(np.percentile(cross, 95)), 4),
        cruise_cross_median=round(float(np.median(cross)), 4),
        cruise_ahead_max=round(float(ahead.max()), 4),
        cruise_behind_max=round(float(-ahead.min()), 4),
        cruise_ahead_median=round(float(np.median(ahead)), 4),
        cruise_beyond_end_max=round(float(beyond.max()), 4),
        cruise_inst_max=round(float(inst.max()), 4),
        cruise_inst_p99=round(float(np.percentile(inst, 99)), 4),
        cruise_inst_median=round(float(np.median(inst)), 4),
        excluded_diagnostic=excl_diag,
        note=('cross_max is the distance from each flown position to the whole commanded '
              'polyline (a path-following error); inst_max is the distance to the reference '
              'at the same frame (a time-synchronised error); ahead/beyond are monotone '
              'progress past the setpoint and past the path end. Three different objects; '
              'the contract must say which one it charges.'),
        detail=runs)
    (OUT / 'summary.json').write_text(json.dumps(summary, indent=1), encoding='utf-8')
    print(json.dumps({k: v for k, v in summary.items() if k != 'detail'}, indent=2))
    print('\nper run, cruise phase:')
    for name, r in runs.items():
        c = [p for p in r['phases'] if p['phase'] == CRUISE]
        if c:
            print(f'  {name:52s} frames {c[0]["frames"]:6d} cross {c[0]["cross_max"]:.4f} '
                  f'p99 {c[0]["cross_p99"]:.4f} lag {c[0]["lag_max"]:.4f} '
                  f'inst {c[0]["inst_max"]:.4f}')


if __name__ == '__main__':
    main()
