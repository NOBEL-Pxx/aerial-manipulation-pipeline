"""Compare the physical re-flights with the low-speed stopping closure.

The reported physical quantity is the maximum excursion from the frozen anchor,
not a reconstructed one-dimensional braking distance.  That distinction matters:
these six historical states are already in the wall-contact/sliding regime.  The
comparison therefore tests whether c(v) bounds the excursion the fallback must
contain there; it is not a universal low-speed controller identification.
"""
import json
import os
from pathlib import Path

ROOT = Path(os.environ.get('PHYSICAL_AI_ROOT', r'C:\Users\Administrator\Documents\ChatGPT\青苗计划'))
OUT = ROOT / 'results/state_refly_20261121'


def closure(v):
    return .47 * v + v * v / 5.7


def load(path):
    return json.loads(path.read_text(encoding='utf-8'))


def main():
    rows = []
    for directory in sorted(p for p in OUT.iterdir() if p.is_dir() and not p.name.startswith('_')
                            and p.name != 'source'):
        cfg_path = directory / 'config.json'
        if not cfg_path.exists() or not (directory / 'summary.json').exists():
            continue
        cfg = load(cfg_path)['case']
        run = load(directory / 'summary.json')
        probe = load(directory / 'contact_probe.json')
        stop = run['stop']
        refusal = stop['refusal']
        speed = float(refusal['speed_m_s'])
        model = closure(speed)
        actual = float(stop['overshoot_m'])
        frame = int(cfg['frame'])
        first_contact = probe.get('first_contact_frame')
        window = stop.get('window') or {}
        rows.append(dict(
            name=directory.name, frame=frame, role=cfg.get('role', cfg.get('arm')),
            speed_m_s=speed, model_stop_m=model, measured_anchor_excursion_m=actual,
            excursion_minus_model_m=actual - model,
            excursion_over_model=actual / model,
            first_contact_frame=first_contact,
            contact_precedes_trigger=None if first_contact is None else first_contact < frame,
            first_contact_offset_frames=None if first_contact is None else first_contact - frame,
            contact_events=probe.get('contact_events'),
            contact_frames=probe.get('unique_contact_poll_frames'),
            window_s=window.get('window_s'), inside_at_end=window.get('inside_at_end'),
            speed_end_m_s=window.get('speed_end_m_s'),
            anchor_error_end_m=window.get('anchor_error_end_m'),
            result=run.get('result'),
        ))
    low = [r for r in rows if r['speed_m_s'] < .2]
    six = [r for r in low if '_state_' in r['name']]
    early = [r for r in low if '_earlier_' in r['name']]
    pre = [r for r in rows if r['speed_m_s'] >= .2]
    summary = dict(
        schema='state_refly_low_speed_v1', closure='c(v)=0.47v+v^2/5.7',
        measured_quantity='maximum 3-D excursion from the frozen anchor over the fixed 15 s window',
        scope='wall-contact/sliding regime for the low-speed rows; not a universal braking law',
        rows=rows,
        low_speed=dict(
            cases=len(low), six_refusal_states=len(six), two_earlier_states=len(early),
            speed_range_m_s=[min(r['speed_m_s'] for r in low), max(r['speed_m_s'] for r in low)],
            model_range_m=[min(r['model_stop_m'] for r in low), max(r['model_stop_m'] for r in low)],
            excursion_range_m=[min(r['measured_anchor_excursion_m'] for r in low),
                               max(r['measured_anchor_excursion_m'] for r in low)],
            underestimate_range_m=[min(r['excursion_minus_model_m'] for r in low),
                                   max(r['excursion_minus_model_m'] for r in low)],
            nonconservative=sum(r['excursion_minus_model_m'] > 0 for r in low),
            preexisting_contact=sum(bool(r['contact_precedes_trigger']) for r in low),
            stop_window_pass=sum(r['result'] == 'certified_stop_window' for r in low),
            stop_window_fail=sum(r['result'] == 'stop_window_fail' for r in low),
        ),
        precontact=dict(
            cases=len(pre), no_contact=sum((r['contact_events'] or 0) == 0 for r in pre),
            with_contact=sum((r['contact_events'] or 0) > 0 for r in pre),
            names_no_contact=[r['name'] for r in pre if (r['contact_events'] or 0) == 0],
            names_with_contact=[r['name'] for r in pre if (r['contact_events'] or 0) > 0],
        ),
    )
    (OUT / 'low_speed_readback.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
    print(json.dumps(dict(low_speed=summary['low_speed'], precontact=summary['precontact']), indent=2))


if __name__ == '__main__':
    main()
