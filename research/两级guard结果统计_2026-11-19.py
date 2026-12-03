# -*- coding: utf-8 -*-
"""Summarise the v2 two-tier guard batch and the v1 batch for side-by-side comparison."""
import io, json, os

import numpy as np

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
V2 = os.path.join(BASE, r"results\guarded_fallback_gui_v2_20261119")
V1 = os.path.join(BASE, r"results\guarded_fallback_gui_20261119")


def jload(path):
    with io.open(path, "r", encoding="utf-8") as fh:
        return json.load(fh)


def evidence_rows(run_dir):
    path = os.path.join(run_dir, "evidence.jsonl")
    rows = []
    if os.path.exists(path):
        with io.open(path, "r", encoding="utf-8") as fh:
            rows = [json.loads(l) for l in fh if l.strip()]
    return rows


def stats(root, run):
    d = os.path.join(root, run)
    s = jload(os.path.join(d, "summary.json"))
    c = jload(os.path.join(d, "contact_probe.json"))
    fl = np.load(os.path.join(d, "flight.npy"))
    xy = fl[:, :2]
    span = float(np.max(np.linalg.norm(xy - xy[0], axis=1)))
    path_len = float(np.sum(np.linalg.norm(np.diff(xy, axis=0), axis=1)))
    ev = [r for r in evidence_rows(d) if r["kind"] in ("guarded_query", "guarded_recheck")]
    verdicts = [r["verdict"] for r in ev]
    unver = [r.get("unverified", 0) for r in ev]
    corr = [r.get("corridor_free", 0) / max(r.get("corridor_total", 1), 1) for r in ev]
    return dict(
        run=run, result=s.get("result"), contacts=c.get("unique_contact_poll_frames", 0),
        contact_events=c.get("contact_events", 0),
        peak_force=round(float(c.get("max_net_force_N", 0.0)), 3),
        contact_s=round(float(c.get("contact_active_duration_s", 0.0)), 3),
        obs_clr=round(float(s.get("obstacle_min_center_clearance_m", float("nan"))), 3),
        bld_clr=round(float(s.get("building_min_center_clearance_m", float("nan"))), 2),
        occ=s.get("occupied_voxels"), free=s.get("known_free_voxels"),
        passed=s.get("passed"), halted=s.get("halted"),
        schema=s.get("evidence_schema"), guard_run=s.get("guarded"),
        queries=len(ev), clear=verdicts.count("clear"), blocked=verdicts.count("blocked"),
        undec=verdicts.count("undecidable"),
        unver_max=max(unver) if unver else 0,
        unver_mean=round(float(np.mean(unver)), 2) if unver else 0.0,
        corridor_min=round(min(corr), 3) if corr else None,
        samples=len(fl), span=round(span, 3), path=round(path_len, 2),
        final=[round(float(v), 3) for v in fl[-1]],
        z_range=[round(float(fl[:, 2].min()), 3), round(float(fl[:, 2].max()), 3)],
    )


print("== v2 batch ==")
for run in ("visible_guarded", "unseen_guarded", "late12_guarded"):
    print(json.dumps(stats(V2, run), ensure_ascii=False))
print("\n== v1 batch (guarded and disable) ==")
for run in ("visible_guarded", "unseen_guarded", "late12_guarded",
            "visible_disable", "unseen_disable", "late12_disable"):
    print(json.dumps(stats(V1, run), ensure_ascii=False))

print("\n== v2 verdict sequences ==")
for run in ("visible_guarded", "unseen_guarded", "late12_guarded"):
    ev = [r for r in evidence_rows(os.path.join(V2, run))
          if r["kind"] in ("guarded_query", "guarded_recheck")]
    seq = "".join("c" if r["verdict"] == "clear" else "b" if r["verdict"] == "blocked" else "u"
                  for r in ev)
    print("%-16s %s" % (run, seq))
    if any(r["verdict"] == "blocked" for r in ev):
        first_blocked = next(r for r in ev if r["verdict"] == "blocked")
        print("   first blocked at sequence=%s position=%s occupied=%s"
              % (first_blocked.get("sequence"),
                 [round(v, 3) for v in first_blocked["position"]],
                 first_blocked.get("occupied")))
