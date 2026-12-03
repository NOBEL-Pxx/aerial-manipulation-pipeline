"""Certified-stop grid scorer.

For each cell under results/certified_stop_20261120/<cell>/, read summary.json and
global_frames.jsonl and report the quantities a certified-stop claim needs:

  refusal time/speed, time to reach eps_v, to reach eps_p, and to hold both to
  the end of the run (the terminal condition certify_stop tests), overshoot,
  first contact after the refusal, contact frames inside the window, minimum
  centre distance, and the body attitude (roll/pitch/yaw) at refusal, at
  certification and at closest approach.

Writes table.json and table.csv beside the run directories. Nothing here changes
the run; it only reads its logs.
"""
import csv, json, math, os

ROOT = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\certified_stop_20261120"
EPS_V, EPS_P = 0.02, 0.05
RADIUS = 0.2505


def euler(rec):
    e = rec.get("euler_deg")
    return [round(float(x), 4) for x in e] if e else None


def analyse(cell_dir):
    sp = os.path.join(cell_dir, "summary.json")
    fp = os.path.join(cell_dir, "global_frames.jsonl")
    if not (os.path.exists(sp) and os.path.exists(fp)):
        return None
    with open(sp, encoding="utf-8") as f:
        summary = json.load(f)
    rows = []
    with open(fp, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if line:
                rows.append(json.loads(line))

    stop = summary.get("stop") or {}
    certify = next((i for i, r in enumerate(rows) if r.get("phase") == "certify_stop"), None)
    if certify is None:
        return dict(cell=os.path.basename(cell_dir), result=summary.get("result"),
                    note="no certify_stop phase found")
    seg = rows[certify:]
    # certify_stop freezes the setpoint at position() *before* the first step, and that
    # frame is written by tick() after stepping; the last pre-certify row is that anchor.
    anchor = rows[certify - 1]["position"] if certify >= 1 else seg[0]["position"]
    t0 = seg[0]["time_s"]

    in_v = [math.hypot(*r["velocity"]) <= EPS_V for r in seg]
    in_p = [math.dist(r["position"], anchor) <= EPS_P for r in seg]
    both = [a and b for a, b in zip(in_v, in_p)]

    def first_true(flags):
        for i, f in enumerate(flags):
            if f:
                return round(seg[i]["time_s"] - t0, 3)
        return None

    def sustained_since(flags):
        # earliest index after which flags stay true to the end of the run
        last_break = -1
        for i, f in enumerate(flags):
            if not f:
                last_break = i
        if last_break == len(flags) - 1:
            return None
        return round(seg[last_break + 1]["time_s"] - t0, 3) if last_break + 1 < len(seg) else None

    errs = [math.dist(r["position"], anchor) for r in seg]
    speeds = [math.hypot(*r["velocity"]) for r in seg]
    overshoot = max(errs)
    i_over = errs.index(overshoot)
    first_contact = next((i for i, r in enumerate(seg) if r.get("contact_frames")), None)
    contact_frames = sum(1 for r in seg if r.get("contact_frames"))
    # closest approach from positions is not the surface distance; take the summary value
    min_center = (summary.get("stop") or {}).get("min_center") or summary.get("min_center_m")

    eul_key = euler(seg[0])
    eul_end = euler(seg[-1])
    eul_over = euler(seg[i_over])
    rolls = [abs(euler(r)[0]) for r in seg if euler(r)]
    pitches = [abs(euler(r)[1]) for r in seg if euler(r)]

    return dict(
        cell=os.path.basename(cell_dir),
        result=summary.get("result"),
        mode=stop.get("mode"),
        refusal_speed_m_s=round(stop.get("refusal", {}).get("speed_m_s", float("nan")), 4),
        window_frames=len(seg),
        window_s=round(seg[-1]["time_s"] - t0, 3),
        t_eps_v_sustained_s=sustained_since(in_v),
        t_eps_p_sustained_s=sustained_since(in_p),
        t_both_sustained_s=sustained_since(both),
        t_first_eps_v_s=first_true(in_v),
        overshoot_m=round(overshoot, 4),
        t_overshoot_s=round(seg[i_over]["time_s"] - t0, 3),
        end_speed_m_s=round(speeds[-1], 5),
        end_anchor_error_m=round(errs[-1], 5),
        first_contact_s=None if first_contact is None else round(seg[first_contact]["time_s"] - t0, 3),
        contact_frames_in_window=contact_frames,
        min_center_m=min_center,
        contact_free=contact_frames == 0,
        euler_at_refusal_deg=eul_key,
        euler_at_end_deg=eul_end,
        euler_at_overshoot_deg=eul_over,
        max_abs_roll_deg=round(max(rolls), 4) if rolls else None,
        max_abs_pitch_deg=round(max(pitches), 4) if pitches else None,
        certified_def2=(contact_frames == 0 and speeds[-1] <= EPS_V and errs[-1] <= EPS_P),
    )


def main():
    cells = sorted(d for d in os.listdir(ROOT) if os.path.isdir(os.path.join(ROOT, d)) and d != "source")
    out = [analyse(os.path.join(ROOT, c)) for c in cells]
    out = [r for r in out if r]
    with open(os.path.join(ROOT, "table.json"), "w", encoding="utf-8") as f:
        json.dump(out, f, indent=1)
    keys = list(out[0].keys()) if out else ["cell"]
    with open(os.path.join(ROOT, "table.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in out:
            w.writerow({k: r.get(k) for k in keys})
    for r in out:
        print(r["cell"], r.get("result"), "t_both=", r.get("t_both_sustained_s"),
              "overshoot=", r.get("overshoot_m"), "contact_s=", r.get("first_contact_s"),
              "cf=", r.get("contact_frames_in_window"), "def2=", r.get("certified_def2"),
              "euler=", r.get("euler_at_end_deg"))
    print(f"rows {len(out)} -> table.json/csv")


if __name__ == "__main__":
    main()
