"""Refresh the supplementary bundle with the round-22 audits (tracking tube + stop readings)."""
import shutil
from pathlib import Path

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
PAPER = ROOT / 'r3_collision_inject_20261115'
SUPP = Path(r'C:\Users\Administrator\AppData\Local\Temp\supp_20261120')

# 1. results
for name in ('tracking_tube_20261120', 'stop_direction_20261120', 'revocation_witness_20261120'):
    src, dst = ROOT / 'results' / name, SUPP / 'results' / name
    if dst.exists():
        shutil.rmtree(dst)
    shutil.copytree(src, dst)
    print('copied', name, len(list(dst.rglob('*'))))

# 2. scripts (already resolve ROOT from their own location)
for name in ('audit_tracking_tube.py', 'audit_stop_direction.py', 'audit_revocation_witness.py'):
    text = (PAPER / name).read_text(encoding='utf-8')
    assert "Path(__file__).resolve().parent.parent" in text, name
    (SUPP / 'code' / name).write_text(text, encoding='utf-8')
    print('wrote', name)

# 3. README
readme = SUPP / 'README.md'
text = readme.read_text(encoding='utf-8')
subs = [
    ('(round-21 build, 2026-11-20)', '(round-22 build, 2026-11-20)'),
    ("  revocation_witness_20261120/ the constructed trajectory that separates the endpoint\n"
     "                             and stationwise stop terms (witness.json)\n",
     "  revocation_witness_20261120/ the witness: a 0.15 m fillet that turns into a wall, so the\n"
     "                             endpoint passes while the sweep is 0.245 m inside it\n"
     "  tracking_tube_20261120/    cross-track and along-path deviation of the flown pose from the\n"
     "                             commanded polyline, per run (summary.json + runs/*.csv)\n"
     "  stop_direction_20261120/   the 1,084 queries re-walked under three readings of the braking\n"
     "                             term and three tube radii (summary.json, 1,084 rows)\n"),
    ("  audit_horizon_fine.py, audit_revocation_witness.py\n",
     "  audit_horizon_fine.py, audit_revocation_witness.py\n"
     "  audit_tracking_tube.py, audit_stop_direction.py\n"),
    ("| Stop term at every station: 1,049 clear, zero violations, min margin +0.5837 / +0.4012 m, one violation on a blocked query, `endpoint_vs_horizon = 0` (V-G, Table IX) | `results/horizon_feasibility_20261120/summary.json` | `audit_horizon_feasibility.py` |",
     "| Stop term at every station, three readings: clear min margin +0.4012 (scalar) / +0.4205 (closing) / +0.4403 m (sweep); blocked 8 queries -0.0228 / -0.0116 / +0.0026 m, 1 / 1 / 0 violations; `endpoint_vs_station = 0` (V-G, Table IX) | `results/stop_direction_20261120/summary.json`, `results/horizon_feasibility_20261120/summary.json` | `audit_stop_direction.py`, `audit_horizon_feasibility.py` |\n"
     "| Charging the measured tube 0.208 m: clear min +0.2323 m, violations only among the 8 blocked queries (5 scalar, 4 sweep), none of the 1,049 clear (V-G) | `results/stop_direction_20261120/summary.json` | `audit_stop_direction.py` |\n"
     "| Tracking tube: 215,089 gated cruise frames over 73 runs, cross-track max 0.2084 m, median 0.1338 m, lag max 1.381 m; one run excluded at 1.2 m as a registration error (VI, Table IX) | `results/tracking_tube_20261120/summary.json`, `runs/*.csv` | `audit_tracking_tube.py` |"),
    ("| Stationwise vs endpoint, discriminating case: 1.20 m horizon, 0.70 m at 0.50 m clearance and 1.00 m/s, then 0.10 m/s by 1.60 m; interior slack -0.5784 m (worst) / -0.3959 m (inscribed), endpoint +1.1182 / +1.3007 m; admissible speed at 0.50 m 0.136 m/s (worst) (V-G) | `results/revocation_witness_20261120/witness.json` | `audit_revocation_witness.py` |",
     "| Stationwise vs endpoint, discriminating case: 1.20 m horizon, a wall at y=0, descent 1.60 -> 0.85 m at 1.00 m/s, a 0.15 m fillet turning the heading into the wall by 0.8227 m clearance, then 0.10 m/s along the wall; endpoint +0.2670 m (worst) / +0.4495 m (inscribed), fillet -0.2450 / -0.0625 m; closing speed 0.9833 m/s against 0.6644 admissible (V-G) | `results/revocation_witness_20261120/witness.json` | `audit_revocation_witness.py` |"),
    ("python code/audit_horizon_fine.py            # V-G station spacing (~4 min)\n"
     "python code/audit_revocation_witness.py      # V-G endpoint vs stationwise witness (<1 s)",
     "python code/audit_horizon_fine.py            # V-G station spacing (~4 min)\n"
     "python code/audit_tracking_tube.py           # VI tracking tube, 74 runs (~1 min)\n"
     "python code/audit_stop_direction.py          # V-G three readings, 1,084 queries (~2 min)\n"
     "python code/audit_revocation_witness.py      # V-G endpoint vs stationwise witness (<1 s)"),
    ("from anywhere after extraction; needs `numpy` only.",
     "from anywhere after extraction; needs `numpy` and `scipy` (the stop-reading audit walks\n0.02 m stations against a KD-tree of occupied cells)."),
    ("* `audit_revocation_witness.py` → `witness true` at both radii, interior -0.5784 / -0.3959 m against\n"
     "  endpoint +1.1182 / +1.3007 m, fastest admissible speed on the wall segment 0.136 / 0.454 m/s.",
     "* `audit_revocation_witness.py` → `witness true` at both radii, fillet -0.2450 / -0.0625 m against\n"
     "  endpoint +0.2670 / +0.4495 m, 0.9833 m/s closing against 0.6644 / 0.9090 m/s admissible.\n"
     "* `audit_tracking_tube.py` → `runs 74, included 73, cruise_frames 215,089, cross max 0.2084 m,\n"
     "  median 0.1338 m, lag median 0.475 m` — identical to `summary.json`.\n"
     "* `audit_stop_direction.py` → clear +0.4012 / +0.4205 / +0.4403 m and blocked -0.0228 / -0.0116 /\n"
     "  +0.0026 m over the three readings; at the 0.208 m tube, clear +0.2323 m and 5 / 4 violations\n"
     "  confined to the blocked queries — identical to `summary.json`."),
    ("* The revocation witness is analytic — a wall plane, the measured closure and no cells — and is\n"
     "  not flown: this platform's horizons stay under 0.883 m and its clearances over 1.4 m, so the\n"
     "  regime cannot exhibit the case the construction separates.",
     "* The revocation witness is analytic — a wall plane, the measured closure and no cells — and is\n"
     "  not flown: this platform's horizons stay under 0.883 m and its clearances over 1.4 m, so the\n"
     "  regime cannot exhibit the case the construction separates.\n"
     "* The tracking tube is measured, not proved: one airframe, one controller, one map convention,\n"
     "  and it excludes a run whose log registration is 1.2 m off. The stopping residual of 6.6 mm is a\n"
     "  terminal tolerance at 15 s and is not a bound during flight; the two are kept apart in the paper.\n"
     "* The fallback's disturbance set W is not populated. The universal clause is checked by inflating\n"
     "  the nominal brake sweep; the largest inflation the record admits is 0.232 m (§VI), which is a\n"
     "  residual margin on the measured tube, not a certified reachable set."),
]
for old, new in subs:
    assert old in text, old[:60]
    text = text.replace(old, new)
readme.write_text(text, encoding='utf-8')
print('README updated', len(text))
