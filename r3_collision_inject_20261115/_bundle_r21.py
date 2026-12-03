"""Refresh the supplementary bundle with the round-21 audits (witness + fine spacing)."""
import shutil
from pathlib import Path

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
PAPER = ROOT / 'r3_collision_inject_20261115'
SUPP = Path(r'C:\Users\Administrator\AppData\Local\Temp\supp_20261120')

# 1. results
for name in ('revocation_witness_20261120', 'horizon_fine_20261120'):
    src, dst = ROOT / 'results' / name, SUPP / 'results' / name
    if dst.exists():
        shutil.rmtree(dst)
    shutil.copytree(src, dst)
    print('copied', name, len(list(dst.rglob('*'))))

# 2. scripts, with paths made relative
patches = {
    'audit_horizon_fine.py': [
        (r"sys.path.insert(0, r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')",
         "sys.path.insert(0, str(Path(__file__).resolve().parent))"),
        (r"ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')",
         "ROOT = Path(__file__).resolve().parent.parent"),
    ],
    'audit_revocation_witness.py': [
        (r"ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')",
         "ROOT = Path(__file__).resolve().parent.parent"),
    ],
}
for name, subs in patches.items():
    text = (PAPER / name).read_text(encoding='utf-8')
    for old, new in subs:
        assert old in text, (name, old)
        text = text.replace(old, new)
    (SUPP / 'code' / name).write_text(text, encoding='utf-8')
    print('wrote', name)

# 3. README
readme = SUPP / 'README.md'
text = readme.read_text(encoding='utf-8')
subs = [
    ('(round-20 build, 2026-11-20)', '(round-21 build, 2026-11-20)'),
    ("  horizon_feasibility_20261120/ the stationwise stop-term audit\n",
     "  horizon_feasibility_20261120/ the stationwise stop-term audit\n"
     "  horizon_fine_20261120/     the same audit at 0.02 m stations (49,927 stations)\n"
     "  revocation_witness_20261120/ the constructed trajectory that separates the endpoint\n"
     "                             and stationwise stop terms (witness.json)\n"),
    ("  audit_ring_conformance.py, audit_horizon_feasibility.py, verify_journal_labels.py\n",
     "  audit_ring_conformance.py, audit_horizon_feasibility.py, verify_journal_labels.py\n"
     "  audit_horizon_fine.py, audit_revocation_witness.py\n"),
    ("| Per-decision evidence: 450/450 from labels",
     "| Stationwise vs endpoint, discriminating case: 1.20 m horizon, 0.70 m at 0.50 m clearance and 1.00 m/s, then 0.10 m/s by 1.60 m; interior slack -0.5784 m (worst) / -0.3959 m (inscribed), endpoint +1.1182 / +1.3007 m; admissible speed at 0.50 m 0.136 m/s (worst) (V-G) | `results/revocation_witness_20261120/witness.json` | `audit_revocation_witness.py` |\n"
     "| Station spacing: 0.02 m re-walk of all 1,084 horizons, 49,927 stations, same counts and the same single violation (V-G) | `results/horizon_fine_20261120/summary.json` | `audit_horizon_fine.py` |\n"
     "| Per-decision evidence: 450/450 from labels"),
    ("python code/verify_journal_labels.py         # V-G per-decision   (~1 min)\n",
     "python code/verify_journal_labels.py         # V-G per-decision   (~1 min)\n"
     "python code/audit_horizon_fine.py            # V-G station spacing (~4 min)\n"
     "python code/audit_revocation_witness.py      # V-G endpoint vs stationwise witness (<1 s)\n"),
    ("* `verify_journal_labels.py` → `450 / 450 / 450, label_disagreements 0, 450 / 450 from map deltas,\n  same_verdict_sequence_as_replicate true`.\n",
     "* `verify_journal_labels.py` → `450 / 450 / 450, label_disagreements 0, 450 / 450 from map deltas,\n  same_verdict_sequence_as_replicate true`.\n"
     "* `audit_horizon_fine.py` → `queries 1084, step 0.02, stations_total 49927, inscribed_violating 0,\n  worst_violating 1, inscribed_min_slack 0.1597, worst_min_slack -0.0228, endpoint_vs_horizon 0` —\n  the same summary as the 0.1 m audit.\n"
     "* `audit_revocation_witness.py` → `witness true` at both radii, interior -0.5784 / -0.3959 m against\n  endpoint +1.1182 / +1.3007 m, fastest admissible speed on the wall segment 0.136 / 0.454 m/s.\n"),
    ("* The 7,214 free-label differences are one-directional",
     "* The revocation witness is analytic — a wall plane, the measured closure and no cells — and is\n"
     "  not flown: this platform's horizons stay under 0.883 m and its clearances over 1.4 m, so the\n"
     "  regime cannot exhibit the case the construction separates.\n"
     "* The 7,214 free-label differences are one-directional"),
]
for old, new in subs:
    assert old in text, old[:60]
    text = text.replace(old, new)
readme.write_text(text, encoding='utf-8')
print('README updated', len(text))
