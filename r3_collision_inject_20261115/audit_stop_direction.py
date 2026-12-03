"""Re-read the stationwise stop condition the way the physics reads it.

The condition charged c(v) of the *full* speed against the distance to the nearest
obstacle, in whatever direction that obstacle happened to lie. That is a sufficient
condition, not a necessary one: a vehicle flying parallel to a wall at 1.0 m/s does
not need 0.645 m of wall-normal room to stop, it needs room along its own velocity.

Two readings are computed here for every recorded authorisation, at 0.02 m stations:

  * isotropic  - d_min >= r_env + eps + c(v), c(v) = 0.47 v + v^2/5.7   (sufficient)
  * directional - d_min >= r_env + eps + c(v_close), v_close the closing speed
                  along the nearest-obstacle normal (the tractable scalar form)
  * stop set   - the fallback is a brake along the current velocity, so the object
                  that must stay clear is the swept body over [0, c(v)] along v-hat:
                  min_s d(p + s v-hat) >= r_env + eps  (the physical reading)

eps is charged three ways: none, the terminal settling residual of the stop
calibration (15 mm), and the measured dynamic cross-track bound of the tracking audit.

Output: results/stop_direction_20261120/summary.json
"""
import json, sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from audit_supercover_gap import CASES, replay          # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/stop_direction_20261120'
STEP = 0.02
RENV = {'inscribed': 0.2505, 'worst': 0.4330}
EPS = {'zero': 0.0, 'terminal': 0.015, 'dynamic': 0.208}


def closure(v):
    return 0.47 * v + v * v / 5.7


def horizon_of(q):
    pos = np.asarray(q['position'], float)
    tgt = np.asarray(q['target'], float)
    vel = np.asarray(q.get('velocity', [0., 0., 0.]), float)
    delta = tgt - pos
    distance = float(np.linalg.norm(delta))
    speed = float(np.linalg.norm(vel))
    braking = max(speed, 0.5) * 0.4 + max(speed, 0.5) ** 2 / 3.0
    horizon = min(distance, 0.6 + braking)
    if speed > 1e-3:
        dhat = vel / speed
    else:
        dhat = delta / max(distance, 1e-9)
    return pos, pos + delta * (horizon / max(distance, 1e-9)), speed, dhat


def one_query(q, occ, tree):
    """Return distances for every reading, against the *same* geometry."""
    pos, end, speed, dhat = horizon_of(q)
    length = float(np.linalg.norm(end - pos))
    n = max(2, int(np.ceil(length / STEP)) + 1)
    stations = pos + (end - pos) * (np.arange(n) / (n - 1))[:, None]
    brake = closure(speed)
    roll = np.arange(0., brake + 1e-9, STEP)
    d_iso, d_dir, d_proj, d_set = [], [], [], []
    for p in stations:
        d_min, i = tree.query(p, k=1)
        nrm = (p - occ[i]) / max(d_min, 1e-9)
        v_close = max(0.0, -float(dhat @ nrm)) * speed
        sweep = p + dhat[None, :] * roll[:, None]
        d_sweep, _ = tree.query(sweep, k=1)
        d_iso.append(d_min - closure(speed))
        d_dir.append(d_min - closure(v_close))
        cos = v_close / speed if speed > 1e-6 else 0.0
        d_proj.append(d_min - closure(speed) * cos)
        d_set.append(float(d_sweep.min()))
    out = {}
    for key in EPS:
        out[key] = dict(
            isotropic=min(d_iso) - RENV['worst'] - EPS[key],
            directional=min(d_dir) - RENV['worst'] - EPS[key],
            projection=min(d_proj) - RENV['worst'] - EPS[key],
            stop_set=min(d_set) - RENV['worst'] - EPS[key],
            isotropic_end=d_iso[-1] - RENV['worst'] - EPS[key],
            directional_end=d_dir[-1] - RENV['worst'] - EPS[key],
            projection_end=d_proj[-1] - RENV['worst'] - EPS[key],
            stop_set_end=d_set[-1] - RENV['worst'] - EPS[key],
        )
    for key in EPS:
        out[key]['inscribed'] = dict(
            isotropic=min(d_iso) - RENV['inscribed'] - EPS[key],
            directional=min(d_dir) - RENV['inscribed'] - EPS[key],
            stop_set=min(d_set) - RENV['inscribed'] - EPS[key])
    return dict(speed=round(speed, 3), horizon=round(length, 3), stations=n,
                brake=round(brake, 3), readings=out)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows, cases_done = [], {}
    for rel in CASES:
        run = ROOT / rel
        if not (run / 'evidence.jsonl').exists():
            print('missing', rel)
            continue
        checks, _, _, _ = replay(run)
        name = Path(rel).name
        for q, occ, _free in checks:
            if not occ:
                continue
            cells = np.array(sorted(occ), float)
            tree = cKDTree(cells)
            r = one_query(q, cells, tree)
            r.update(case=name, seq=q['sequence'], verdict=q.get('verdict'))
            rows.append(r)
            cases_done[name] = cases_done.get(name, 0) + 1

    summary = dict(queries=len(rows), step=STEP,
                   stations_total=sum(r['stations'] for r in rows),
                   eps=EPS, renv=RENV, by_case=cases_done, readings={})
    for eps_key in EPS:
        block = {}
        for reading in ('isotropic', 'directional', 'projection', 'stop_set'):
            mins = [r['readings'][eps_key][reading] for r in rows]
            block[reading] = dict(
                min_slack=round(min(mins), 4),
                violating=sum(1 for m in mins if m < 0),
                endpoint_only_violating=sum(
                    1 for r in rows
                    if r['readings'][eps_key][reading + '_end'] < 0),
                endpoint_vs_station=sum(
                    1 for r in rows
                    if r['readings'][eps_key][reading + '_end'] >= 0 > r['readings'][eps_key][reading]))
        summary['readings'][eps_key] = block
    # verdict classes on the worst radius, no eps
    cls = {}
    for v in ('clear', 'blocked', 'undecidable'):
        sub = [r for r in rows if (r['verdict'] or '').lower() == v]
        if sub:
            cls[v] = dict(queries=len(sub),
                          min_iso=round(min(r['readings']['zero']['isotropic'] for r in sub), 4),
                          min_dir=round(min(r['readings']['zero']['directional'] for r in sub), 4),
                          min_proj=round(min(r['readings']['zero']['projection'] for r in sub), 4),
                          min_set=round(min(r['readings']['zero']['stop_set'] for r in sub), 4))
    summary['by_verdict'] = cls
    summary['worst_rows'] = [
        dict(case=r['case'], seq=r['seq'], verdict=r['verdict'], speed=r['speed'],
             isotropic=round(r['readings']['zero']['isotropic'], 4),
             directional=round(r['readings']['zero']['directional'], 4),
             projection=round(r['readings']['zero']['projection'], 4),
             stop_set=round(r['readings']['zero']['stop_set'], 4),
             iso_end=round(r['readings']['zero']['isotropic_end'], 4),
             dir_end=round(r['readings']['zero']['directional_end'], 4),
             proj_end=round(r['readings']['zero']['projection_end'], 4))
        for r in sorted(rows, key=lambda x: x['readings']['zero']['stop_set'])[:8]]
    (OUT / 'summary.json').write_text(json.dumps(dict(summary=summary, rows=rows), indent=1),
                                      encoding='utf-8')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
