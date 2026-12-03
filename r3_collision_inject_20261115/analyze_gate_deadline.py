"""Deadline analysis for the 1,084 replayed gate queries.

The earlier text divided the worst query by the 0.4 s guard period. The physics step is
1/60 s, and the gate is called synchronously inside the mission loop, so the number that
matters is the share of a single 16.67 ms step. This script reports that share per query,
counts deadline violations at both budgets, and fits cost against corridor cell count so
a larger map can be extrapolated instead of guessed.
"""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SRC = ROOT / 'r3_collision_inject_20261115/results_gate_latency.json'
OUT = ROOT / 'r3_collision_inject_20261115/results_gate_latency_deadline.json'
STEP_MS = 1000. / 60.
GUARD_MS = 400.


def pct(xs, q):
    if not xs:
        return None
    s = sorted(xs)
    k = (len(s) - 1) * q
    lo, hi = int(k), min(int(k) + 1, len(s) - 1)
    return s[lo] + (s[hi] - s[lo]) * (k - lo)


def fit(xs, ys):
    n = len(xs); mx = sum(xs) / n; my = sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs); sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    b = sxy / sxx if sxx else 0.
    return my - b * mx, b


def main():
    rows = json.loads(SRC.read_text(encoding='utf-8'))
    if isinstance(rows, dict):
        rows = rows.get('rows') or rows.get('queries') or rows
    models = {}
    for key in ('t_v2_ms', 't_v3_ms'):
        t = [float(r[key]) for r in rows if r.get(key) is not None]
        over_step = sum(1 for x in t if x > STEP_MS)
        over_guard = sum(1 for x in t if x > GUARD_MS)
        models[key] = dict(
            n=len(t), mean_ms=round(sum(t) / len(t), 3),
            p50_ms=round(pct(t, .5), 3), p95_ms=round(pct(t, .95), 3),
            max_ms=round(max(t), 3), min_ms=round(min(t), 3),
            share_of_step_at_max=round(max(t) / STEP_MS, 4),
            share_of_step_at_p95=round(pct(t, .95) / STEP_MS, 4),
            share_of_step_at_mean=round((sum(t) / len(t)) / STEP_MS, 4),
            share_of_guard_at_mean=round((sum(t) / len(t)) / GUARD_MS, 4),
            queries_over_step_budget=over_step, queries_over_guard_period=over_guard,
            cpu_percent_while_querying=100.0,
            cpu_percent_duty_cycle=round((sum(t) / len(t)) / GUARD_MS * 100, 2))
        cells = [int(r['corridor_v3']) for r in rows
                 if r.get('corridor_v3') is not None and r.get(key) is not None]
        ys = [float(r[key]) for r in rows
              if r.get('corridor_v3') is not None and r.get(key) is not None]
        if len(cells) > 8:
            a, b = fit([float(c) for c in cells], ys)
            for factor in (2, 4, 10):
                projected_cells = max(cells) * factor
                models[key].update({
                    'corridor_cells_max': max(cells), 'corridor_cells_mean': round(sum(cells) / len(cells), 1),
                    'cost_fit_intercept_ms': round(a, 3), 'cost_fit_ms_per_cell': round(b, 4),
                    f'projected_ms_at_{factor}x_cells': round(a + b * projected_cells, 2),
                    f'projected_share_of_step_at_{factor}x_cells': round((a + b * projected_cells) / STEP_MS, 3)})
    report = dict(source=str(SRC), queries=len(rows), physics_step_ms=round(STEP_MS, 4),
                  guard_period_ms=GUARD_MS, models=models,
                  threading='guarded_motion_evidence is called inline in the mission loop every 24 of 60 Hz steps (0.4 s of simulation time), on the same thread that commands the setpoint and steps the scene; no asynchronous worker, no queue, no overlap with the physics step',
                  caveats=['warm cache, single host, no onboard compute',
                           'replayed queries, not a flight with live perception and mapping in the loop',
                           'no deadline miss was logged because the loop blocks until the query returns; a miss would appear as cycle slip, not as a dropped query'])
    OUT.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding='utf-8')
    print(json.dumps(report['models'], indent=2))


if __name__ == '__main__':
    main()
