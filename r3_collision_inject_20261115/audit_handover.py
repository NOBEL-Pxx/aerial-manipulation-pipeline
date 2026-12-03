"""Handover, interpolation and stop semantics, in one replay of the five gated runs.

Three questions the framewise and segwise audits left open:

  1. Ledger.  How many adjacent-frame intervals are there, how many start with no
     certificate, how many cross a certificate switch, and how many switches fall
     in one interval?  The previous capsule audit dropped every interval that
     crossed a switch; this audit tests those intervals instead, against the
     certificate that was in force at the START of the interval, which is the
     certificate the vehicle was flying on until the new one was issued.

  2. Handover validity.  At each switch, how old is the certificate being
     replaced, and does that age stay inside the evidence horizon?  If it does,
     the old certificate covers the whole interval up to the switch and the
     interval test above is sound.

  3. Interpolation error and stop semantics.
     - The capsule is a straight segment; a curved motion between samples could
       leave it.  With |p''| <= a_max the deviation is bounded by
       a_max dt^2 / 8.  a_max is measured from the logged velocities; the capsule
       is re-tested with that bound added, and the cell sets are compared, which
       says whether the lattice is fine enough to see the difference at all.
     - The contract's stop clause asks only for cl(B_stop; 0) > 0, i.e. no
       occupied cell in the sweep.  The audit's stop test asks for the sweep to
       sit inside known-free.  Both are evaluated per frame at two radii, so the
       gap between the two semantics is counted instead of argued.

Output: results/handover_20261121/summary.json
"""
import json, sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from audit_supercover_gap import replay, tube                          # noqa: E402
from audit_exec_region import CASES, positions_of                       # noqa: E402
from audit_monitor_lead import frames_of, in_force                      # noqa: E402
from audit_contract_envelope import closure                             # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/handover_20261121'
RENV, DT, EPS = 0.4330, 1.0 / 60.0, 0.208


def permit_index(tl, n):
    """Raw index of the certificate in force at each frame, or -1 when none permits.

    The timeline keeps every certificate, refusals included, so a frame under a
    refused certificate is -1 and not the previous permit's: a refusal certifies
    nothing, which is the domain the frame-level audit decides (30,636 frames)."""
    idx = np.full(n, -1, int)
    k = 0
    last = -1
    for i in range(n):
        while k < len(tl) and tl[k][0] <= i:
            last = k
            k += 1
        if last >= 0 and tl[last][1] != 'blocked':
            idx[i] = last
    return idx


def scan(rel):
    run = ROOT / rel
    checks, _o, _f, _c = replay(run)
    pos, sp, dh = frames_of(run, len(positions_of(run)))
    n = len(pos)
    tl = sorted([(int(q['sample']), (q.get('verdict') or '').lower(), occ, free)
                 for q, occ, free in checks], key=lambda x: x[0])
    raw = permit_index(tl, n)      # the frame-level audit's domain
    blocked = raw < 0
    fidx = raw

    # --- acceleration bound from logged velocities -------------------------
    v = sp[:, None] * dh
    a = np.linalg.norm(np.diff(v, axis=0), axis=1) / DT
    a_max = float(np.nanmax(a)) if len(a) else 0.0
    e_int = a_max * DT * DT / 8.0

    r0, r1 = RENV, RENV + EPS
    r2, r3 = RENV + e_int, RENV + EPS + e_int

    led = dict(frames=n, intervals=0, no_cert_start=0, switch=0, jump_gt_one=0,
               switch_tested=0, certs=len(tl),
               frames_any_cert=int((raw >= 0).sum()), frames_under_permit=int((fidx >= 0).sum()),
               frames_under_blocked=int(blocked.sum()))
    bad_segments = []
    fail = {k: 0 for k in ['eps0', 'eps208', 'eint', 'eint208']}
    setdiff = 0
    seg_tested = 0
    sw_fail = {k: 0 for k in ['eps0', 'eps208']}
    sw_setdiff = 0
    # age of the replaced certificate at each switch
    ages = []

    for i in range(n - 1):
        j = fidx[i]
        led['intervals'] += 1
        if j < 0:
            led['no_cert_start'] += 1
            continue
        nxt = fidx[i + 1]
        switching = nxt != j
        if switching:
            led['switch'] += 1
            if nxt - j > 1:
                led['jump_gt_one'] += 1
            ages.append((i + 1 - tl[j][0]) * DT)
            led['switch_tested'] += 1
        free_j, occ_j = tl[j][3], tl[j][2]
        seg_tested += 1

        c0 = tube(pos[i], pos[i + 1], r0)
        c1 = tube(pos[i], pos[i + 1], r1)
        c2 = tube(pos[i], pos[i + 1], r2)
        c3 = tube(pos[i], pos[i + 1], r3)

        bad0 = not c0 <= free_j
        bad1 = not c1 <= free_j
        bad2 = not c2 <= free_j
        bad3 = not c3 <= free_j
        fail['eps0'] += bad0
        if bad0 and len(bad_segments) < 6:
            bad_segments.append(dict(frame=int(i), cert=int(j), nxt=int(nxt),
                                     step_mm=round(float(np.linalg.norm(pos[i + 1] - pos[i])) * 1000, 2),
                                     outside_old=int(len(c0 - free_j)),
                                     outside_new=int(len(c0 - tl[nxt][3])) if nxt >= 0 else -1))
        fail['eps208'] += bad1
        fail['eint'] += bad2
        fail['eint208'] += bad3
        changed = (c0 != c2) or (c1 != c3)
        setdiff += changed
        if switching:
            sw_fail['eps0'] += bad0
            sw_fail['eps208'] += bad1
            sw_setdiff += changed

    # --- stop semantics per frame, two radii -------------------------------
    sem = {}
    for rc_name, rc in (('r_env', RENV), ('r_env_eps', RENV + EPS)):
        contained = 0; clr_only = 0; occ_hit = 0; both_fail = 0
        for i in range(n):
            j = fidx[i]
            if j < 0:
                continue
            free_j, occ_j = tl[j][3], tl[j][2]
            sweep = tube(pos[i], pos[i] + dh[i] * closure(max(sp[i], 0.0)), rc)
            hit = bool(sweep & occ_j)
            inside = sweep <= free_j
            occ_hit += hit
            contained += (inside and not hit)
            clr_only += (not hit)
            both_fail += (hit and not inside)
        sem[rc_name] = dict(frames_with_cert=int((fidx >= 0).sum()),
                            containment=contained, clearance_only=clr_only,
                            occupied_hit=occ_hit, gap=clr_only - contained,
                            both_fail=both_fail)

    return dict(case=Path(rel).name, a_max=round(a_max, 4), e_int_mm=round(e_int * 1000, 4),
                intervals=led, segment_fail=fail, cellset_changed=setdiff,
                switch_fail=sw_fail, switch_cellset_changed=sw_setdiff,
                switch_age_max_s=round(max(ages), 3) if ages else None,
                switch_age_median_s=round(float(np.median(ages)), 3) if ages else None,
                stop_semantics=sem, bad_segments=bad_segments)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows = [scan(rel) for rel in CASES if (ROOT / rel / 'evidence.jsonl').exists()]
    tot = dict(
        frames=sum(r['intervals']['frames'] for r in rows),
        intervals=sum(r['intervals']['intervals'] for r in rows),
        no_cert_start=sum(r['intervals']['no_cert_start'] for r in rows),
        switch=sum(r['intervals']['switch'] for r in rows),
        jump_gt_one=sum(r['intervals']['jump_gt_one'] for r in rows),
        certs=sum(r['intervals']['certs'] for r in rows),
        frames_any_cert=sum(r['intervals']['frames_any_cert'] for r in rows),
        frames_under_permit=sum(r['intervals']['frames_under_permit'] for r in rows),
        frames_under_blocked=sum(r['intervals']['frames_under_blocked'] for r in rows),
        a_max=max(r['a_max'] for r in rows),
        e_int_mm=max(r['e_int_mm'] for r in rows),
        segment_fail={k: sum(r['segment_fail'][k] for r in rows)
                      for k in ['eps0', 'eps208', 'eint', 'eint208']},
        switch_fail={k: sum(r['switch_fail'][k] for r in rows) for k in ['eps0', 'eps208']},
        cellset_changed=sum(r['cellset_changed'] for r in rows),
        switch_cellset_changed=sum(r['switch_cellset_changed'] for r in rows),
        stop_semantics={rc: {k: sum(r['stop_semantics'][rc][k] for r in rows)
                             for k in ['frames_with_cert', 'containment', 'clearance_only',
                                       'occupied_hit', 'gap', 'both_fail']}
                        for rc in ['r_env', 'r_env_eps']},
    )
    (OUT / 'summary.json').write_text(json.dumps(dict(runs=rows, totals=tot), indent=1))
    print(json.dumps(tot, indent=1))


if __name__ == '__main__':
    main()
