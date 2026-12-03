"""Apply the in-loop patch: frame-indexed refusal, stop-certificate permit, timings."""
from pathlib import Path

P = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\campus_inspection.py")
text = P.read_text(encoding="utf-8")
n0 = len(text)


def sub(old, new, count=1):
    global text
    assert text.count(old) == count, f"anchor count {text.count(old)} != {count}: {old[:70]!r}"
    text = text.replace(old, new, count)


# 1. imports
sub("import os\nfrom pathlib import Path",
    "import os\nimport time\nfrom pathlib import Path")

# 2. module-level switches
sub('ABLATE_BOX = os.environ.get("WM_ABLATE_BOX", "0") != "0"\n',
    '''ABLATE_BOX = os.environ.get("WM_ABLATE_BOX", "0") != "0"
# Frame-indexed refusal input: replay a recorded decision point by frame number
# (global sample index, not the per-leg tick counter). -1 leaves it off.
AUDIT_REFUSE_FRAME = int(os.environ.get("WM_AUDIT_REFUSE_FRAME", "-1"))
# Stop-certificate permit. 'check' keeps the map verdict and additionally requires
# a certified stop from the pose one decision interval ahead; 'only' replaces the
# map verdict with that certificate. Empty keeps the deployed map-only permit.
PROSPECTIVE_MODE = os.environ.get("WM_PROSPECTIVE", "")
STOP_LOOKAHEAD_S = float(os.environ.get("WM_PROSPECTIVE_LOOKAHEAD_S", "0.4"))
# Per-frame timing of the live cell index and of the whole guard block.
TIME_INDEX = os.environ.get("WM_TIME_INDEX", "0") == "1"
''')

# 3. index + timing containers created once per mission
sub("    evidence_sequence = [0]\n",
    '''    from live_index import CellIndex, summarize
    index = CellIndex()
    timing = dict(frames=0, t_index=[], t_gate=[], t_query=[], delta=[],
                  budget_ms=1000. / 60.)
    evidence_sequence = [0]
''')

# 4. per-frame index sync
sub("""            p = position()
            if late_prim is not None and not late_state["armed"]:""",
    """            p = position()
            if TIME_INDEX:
                dt_index, changed = index.sync(free, memory)
                timing["frames"] += 1
                timing["t_index"].append(dt_index)
                timing["delta"].append(changed)
            if late_prim is not None and not late_state["armed"]:""")

# 5. guard block entry timer + verdict memory
sub("""        guard_wait = 0
        guard_permitted = False""",
    """        guard_wait = 0
        guard_permitted = False
        guard_verdict = [None]""")

sub("""            if GUARDED and watch:
                from guarded_inspection_select import guarded_motion_evidence
                if tick % 24 == 0:""",
    """            if GUARDED and watch:
                from guarded_inspection_select import guarded_motion_evidence
                if TIME_INDEX:
                    gate_t0 = time.perf_counter()
                if tick % 24 == 0:""")

sub("""                    record_evidence('guarded_query', segment=seg_id, target=np.asarray(target).tolist(),
                                    velocity=velocity().tolist(), **guarded)""",
    """                    record_evidence('guarded_query', segment=seg_id, target=np.asarray(target).tolist(),
                                    velocity=velocity().tolist(), **guarded)
                    guard_verdict[0] = guarded['verdict']""")

sub("""                        record_evidence('guarded_recheck', segment=seg_id, **guarded)""",
    """                        record_evidence('guarded_recheck', segment=seg_id, **guarded)
                        guard_verdict[0] = guarded['verdict']""")

# 6. frame-indexed trigger + prospective permit + timing, before the refusal branch
sub("""                if fixed_stop_anchor is not None:
                    guard_permitted = False
                if not guard_permitted:""",
    '''                if fixed_stop_anchor is not None:
                    guard_permitted = False
                if AUDIT_REFUSE_FRAME >= 0 and fixed_stop_anchor is None \\
                        and len(samples) >= AUDIT_REFUSE_FRAME:
                    guard_permitted = False
                    record_evidence('frame_refusal_trigger',
                                    frame_index=int(len(samples)),
                                    threshold_frame=AUDIT_REFUSE_FRAME,
                                    velocity=velocity().tolist(),
                                    fixture='frame-indexed stop input; map verdicts overridden')
                cert = None
                if PROSPECTIVE_MODE and fixed_stop_anchor is None:
                    cert = index.stop_certificate(position(), velocity(),
                                                  lookahead=STOP_LOOKAHEAD_S)
                    record_evidence('prospective_check', segment=seg_id,
                                    frame_index=int(len(samples)),
                                    map_verdict=guard_verdict[0],
                                    map_permitted=bool(guard_permitted), **cert)
                    if PROSPECTIVE_MODE == "only":
                        guard_permitted = cert["verdict"] == "certified"
                    elif cert["verdict"] != "certified":
                        guard_permitted = False
                if TIME_INDEX:
                    timing["t_gate"].append((time.perf_counter() - gate_t0) * 1e3)
                    timing["t_query"].append(None if cert is None else cert["query_ms"])
                if not guard_permitted:''')

# 7. timing summary next to the mission summary
sub('        (out/"summary.json").write_text(json.dumps(summary,indent=2),encoding="utf-8")',
    '''        if TIME_INDEX:
            stats = dict(
                budget_ms=timing["budget_ms"], frames=timing["frames"],
                index_update=summarize(timing["t_index"]),
                gate_block=summarize(timing["t_gate"]),
                stop_query=summarize([q for q in timing["t_query"] if q is not None]),
                delta_cells=summarize(timing["delta"]),
                index_overruns=int(sum(1 for v in timing["t_index"] if v > timing["budget_ms"])),
                gate_overruns=int(sum(1 for v in timing["t_gate"] if v > timing["budget_ms"])),
                worst_decision_ms=(round(max(timing["t_index"]) + max(timing["t_gate"]), 4)
                                   if timing["t_gate"] and timing["t_index"] else None),
                note="wall clock inside the control loop; budget is 16.67 ms at 60 Hz; "
                     "gate_block includes the depth observation pass when one runs")
            summary["timing"] = stats
            (out / "timing.json").write_text(json.dumps(
                dict(stats=stats, index_series=timing["t_index"],
                     gate_series=timing["t_gate"], query_series=timing["t_query"],
                     delta_series=timing["delta"]), indent=2), encoding="utf-8")
        (out/"summary.json").write_text(json.dumps(summary,indent=2),encoding="utf-8")''')

P.write_text(text, encoding="utf-8")
import ast
ast.parse(text)
print("patched", n0, "->", len(text), "bytes; ast ok")
