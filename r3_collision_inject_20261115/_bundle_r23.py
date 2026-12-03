"""Refresh the supplementary bundle with the round-23 audits (envelope, two walls, four readings)."""
import shutil, re
from pathlib import Path

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
PAPER = ROOT / 'r3_collision_inject_20261115'
SUPP = Path(r'C:\Users\Administrator\AppData\Local\Temp\supp_20261120')

# 1. results
for name in ('tracking_tube_20261120', 'stop_direction_20261120', 'revocation_witness_20261120',
             'contract_envelope_20261120', 'multi_obstacle_20261120'):
    src, dst = ROOT / 'results' / name, SUPP / 'results' / name
    if dst.exists():
        shutil.rmtree(dst)
    shutil.copytree(src, dst)
    print('copied', name, len(list(dst.rglob('*'))))

# 2. scripts
for name in ('audit_tracking_tube.py', 'audit_stop_direction.py', 'audit_revocation_witness.py',
             'audit_contract_envelope.py', 'audit_multi_obstacle.py'):
    text = (PAPER / name).read_text(encoding='utf-8')
    assert "Path(__file__).resolve().parent.parent" in text, name
    (SUPP / 'code' / name).write_text(text, encoding='utf-8')
    print('wrote', name)

# the map-delta replay still hard-codes the absolute root: make it portable in the package
sg = SUPP / 'code' / 'audit_supercover_gap.py'
t = sg.read_text(encoding='utf-8')
t = t.replace("ROOT = Path(r'C:\\Users\\Administrator\\Documents\\ChatGPT\\青苗计划')",
              "ROOT = Path(__file__).resolve().parent.parent")
sg.write_text(t, encoding='utf-8')
print('patched audit_supercover_gap.py', "Path(__file__)" in t)

# 3. README
readme = SUPP / 'README.md'
text = readme.read_text(encoding='utf-8')

subs = [
 ('(round-22 build, 2026-11-20)', '(round-23 build, 2026-11-20)'),

 ("  revocation_witness_20261120/ the witness: a 0.15 m fillet that turns into a wall, so the\n"
  "                             endpoint passes while the sweep is 0.245 m inside it\n",
  "  revocation_witness_20261120/ the witness: a 0.200 m fillet that turns into a wall, so the\n"
  "                             endpoint passes while the sweep is 0.2455 m inside it\n"
  "  contract_envelope_20261120/ the same 1,084 queries with the body ball r_env + eps charged in\n"
  "                             containment, and with the stop sweep charged against occupied cells\n"
  "  multi_obstacle_20261120/   the two-wall counterexample: the closing speed toward the nearest\n"
  "                             surface passes a body that faces a second surface (witness.json)\n"),

 ("  audit_tracking_tube.py, audit_stop_direction.py\n",
  "  audit_tracking_tube.py, audit_stop_direction.py\n"
  "  audit_contract_envelope.py, audit_multi_obstacle.py\n"),

 ("| Stop term at every station, three readings: clear min margin +0.4012 (scalar) / +0.4205 (closing) / +0.4403 m (sweep); blocked 8 queries -0.0228 / -0.0116 / +0.0026 m, 1 / 1 / 0 violations; `endpoint_vs_station = 0` (V-G, Table IX) | `results/stop_direction_20261120/summary.json`, `results/horizon_feasibility_20261120/summary.json` | `audit_stop_direction.py`, `audit_horizon_feasibility.py` |\n"
  "| Charging the measured tube 0.208 m: clear min +0.2323 m, violations only among the 8 blocked queries (5 scalar, 4 sweep), none of the 1,049 clear (V-G) | `results/stop_direction_20261120/summary.json` | `audit_stop_direction.py` |\n",
  "| Stop term at every station, four readings: clear min margin +0.4012 (scalar) / +0.4205 (closing) / +0.4180 (projection) / +0.4403 m (sweep); blocked 8 queries -0.0228 / -0.0116 / -0.0123 / +0.0026 m, 1 / 1 / 1 / 0 violations; `endpoint_vs_station = 0` (V-G, Table IX) | `results/stop_direction_20261120/summary.json`, `results/horizon_feasibility_20261120/summary.json` | `audit_stop_direction.py`, `audit_horizon_feasibility.py` |\n"
  "| Charging the measured tube 0.208 m: clear min +0.1932 / +0.2125 / +0.2100 / +0.2323 m and violations only among the 8 blocked queries (5 scalar, 5 closing, 5 projection, 4 sweep), none of the 1,049 clear (V-G) | `results/stop_direction_20261120/summary.json` | `audit_stop_direction.py` |\n"
  "| The closing-speed reading is dropped from the contract: it passes a body facing a second surface inside its stop distance, and it understates the projection (convexity, 60 deg: 0.279 against 0.323 m) (V-G) | `results/multi_obstacle_20261120/witness.json` | `audit_multi_obstacle.py` |\n"
  "| Two walls at 0.50 / 0.70 m, 1.00 m/s: closing speed +0.0670 m (passes), scalar -0.5784 m, sweep -0.3784 m (refuses), sweep threshold 1.0784 m; at 1.20 m the sweep passes +0.1216 m (V-G) | `results/multi_obstacle_20261120/witness.json` | `audit_multi_obstacle.py` |\n"
  "| Containment charged with the body: permitted queries whose body ball leaves the certified free set 0 / 5 / 37 of 1,049 at eps 0 / 0.015 / 0.208 m; blocked 3 at 0.208 m; sweep against occupied cells 0 / 0 / 0 among the permitted and 1 / 1 / 4 among the blocked (V-G) | `results/contract_envelope_20261120/summary.json` | `audit_contract_envelope.py` |\n"),

 ("| Tracking tube: 215,089 gated cruise frames over 73 runs, cross-track max 0.2084 m, median 0.1338 m, lag max 1.381 m; one run excluded at 1.2 m as a registration error (VI, Table IX) | `results/tracking_tube_20261120/summary.json`, `runs/*.csv` | `audit_tracking_tube.py` |",
  "| Tracking, three quantities: 215,089 gated cruise frames over 73 runs; distance to the path 0.2084 m (median 0.1338), distance to the same-frame reference 1.1872 m (median 0.4946), progress never ahead (-0.0446 m, lag up to 2.3406 m, never past the end by -0.2877 m); excluded run: 14% of frames > 0.4 m in one 26 s window at the barrier face, 0.3999 m elsewhere (VI) | `results/tracking_tube_20261120/summary.json`, `runs/*.csv` | `audit_tracking_tube.py` |"),

 ("| Stationwise vs endpoint, discriminating case: 1.20 m horizon, a wall at y=0, descent 1.60 -> 0.85 m at 1.00 m/s, a 0.15 m fillet turning the heading into the wall by 0.8227 m clearance, then 0.10 m/s along the wall; endpoint +0.2670 m (worst) / +0.4495 m (inscribed), fillet -0.2450 / -0.0625 m; closing speed 0.9833 m/s against 0.6644 admissible (V-G) | `results/revocation_witness_20261120/witness.json` | `audit_revocation_witness.py` |",
  "| Stationwise vs endpoint, discriminating case: 1.200 m horizon (0.750 m descent 1.60 -> 0.85 m at 1.00 m/s, 0.2356 m fillet of radius 0.15 m turning the heading to (1,0) at 0.8135 m clearance, 0.2144 m of run along the wall); endpoint +0.2670 m (worst) / +0.4495 m (inscribed / projection / sweep), fillet -0.2404 m dead on and -0.2455 m swept (worst), -0.0579 / -0.0630 m (inscribed); 0.9699 m/s closing against 0.6681 / 0.9194 m/s admissible (V-G) | `results/revocation_witness_20261120/witness.json` | `audit_revocation_witness.py` |"),

 ("python code/audit_tracking_tube.py           # VI tracking tube, the 14 run logs shipped here (~1 min)\n"
  "python code/audit_stop_direction.py          # V-G three readings, 1,084 queries (~2 min)\n"
  "python code/audit_revocation_witness.py      # V-G endpoint vs stationwise witness (<1 s)",
  "python code/audit_tracking_tube.py           # VI tracking, the 14 run logs shipped here (~1 min)\n"
  "python code/audit_stop_direction.py          # V-G four readings, 1,084 queries (~2 min)\n"
  "python code/audit_contract_envelope.py       # V-G body-ball containment + stop sweep (~5 min)\n"
  "python code/audit_multi_obstacle.py          # V-G two-wall counterexample (<1 s)\n"
  "python code/audit_revocation_witness.py      # V-G endpoint vs stationwise witness (<1 s)"),

 ("* `audit_revocation_witness.py` → `witness true` at both radii, fillet -0.2450 / -0.0625 m against\n"
  "  endpoint +0.2670 / +0.4495 m, 0.9833 m/s closing against 0.6644 / 0.9090 m/s admissible.",
  "* `audit_revocation_witness.py` → `witness true` at both radii, endpoint +0.2670 / +0.4495 m,\n"
  "  fillet -0.2404 m dead on and -0.2455 m swept (worst), -0.0579 / -0.0630 m (inscribed),\n"
  "  0.9699 m/s closing against 0.6681 / 0.9194 m/s admissible.\n"
  "* `audit_multi_obstacle.py` → closing speed +0.0670 m (passes), scalar -0.5784 m, sweep -0.3784 m,\n"
  "  threshold 1.0784 m, and at 1.20 m the sweep passes +0.1216 m — as shipped."),

 ("* `audit_stop_direction.py` → clear +0.4012 / +0.4205 / +0.4403 m and blocked -0.0228 / -0.0116 /\n"
  "  +0.0026 m over the three readings; at the 0.208 m tube, clear +0.2323 m and 5 / 4 violations\n"
  "  confined to the blocked queries — identical to `summary.json`.",
  "* `audit_stop_direction.py` → clear +0.4012 / +0.4205 / +0.4180 / +0.4403 m and blocked -0.0228 /\n"
  "  -0.0116 / -0.0123 / +0.0026 m over the four readings; at the 0.208 m tube, clear +0.1932 m and\n"
  "  5 / 5 / 5 / 4 violations confined to the blocked queries — identical to `summary.json`.\n"
  "* `audit_contract_envelope.py` → permitted queries whose body ball leaves the free set 0 / 5 / 37\n"
  "  of 1,049 and the stop sweep against occupied cells 0 among the permitted, 1 / 1 / 4 among the\n"
  "  blocked — identical to `summary.json`."),

 ("* The tracking tube is measured, not proved: one airframe, one controller, one map convention,\n"
  "  and it excludes a run whose log registration is 1.2 m off. The stopping residual of 6.6 mm is a\n"
  "  terminal tolerance at 15 s and is not a bound during flight; the two are kept apart in the paper.",
  "* The tracking tube is measured, not proved: one airframe, one controller, one map convention,\n"
  "  215,089 correlated frames rather than independent trials, and it bounds the deviation from the\n"
  "  path (0.2084 m), not from the same-frame reference (1.1872 m). What carries the contract is the\n"
  "  sign — progress never runs ahead of the setpoint (-0.0446 m) — plus a corridor certified to the\n"
  "  end of the path. It excludes one run on a stated criterion (14% of its frames > 0.4 m in a single\n"
  "  passage at the barrier face, 0.3999 m elsewhere). The stopping residual of 6.6 mm is a terminal\n"
  "  tolerance at 15 s and is not a bound during flight; the two are kept apart in the paper."),
]
for old, new in subs:
    assert old in text, old[:70]
    text = text.replace(old, new)

# section 5: the sweep is a model, not a certified reachable set
old5 = ("* The fallback's disturbance set W is not populated. The universal clause is checked by inflating\n"
        "  the nominal brake sweep; the largest inflation the record admits is 0.232 m (§VI), which is a\n"
        "  residual margin on the measured tube, not a certified reachable set.")
new5 = ("* The fallback's disturbance set W is not populated. The universal clause is checked by inflating\n"
        "  the nominal brake sweep; the largest inflation the record admits is 0.232 m (§VI), which is a\n"
        "  residual margin on the measured tube, not a certified reachable set.\n"
        "* The stop sweep R_stop is the measured closure law c(v) = 0.47 v + v^2/5.7 swept along the\n"
        "  velocity the query carries. It is not a reachable set of the controller, and no separate\n"
        "  calibration of the normal channel is offered: the record's stop experiments are head-on, so\n"
        "  the scalar, the projection and the sweep coincide there, and only the constructed cases\n"
        "  separate them.")
assert old5 in text
text = text.replace(old5, new5)

readme.write_text(text, encoding='utf-8')
print('README updated', len(text))
