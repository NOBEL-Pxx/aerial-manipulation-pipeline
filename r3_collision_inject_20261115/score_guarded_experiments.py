"""Score paired runs and replay guard queries with their historical maps."""

import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from guarded_inspection import guarded_motion_evidence


def score(directory):
    summary = json.loads((directory / 'summary.json').read_text(encoding='utf-8'))
    probe = json.loads((directory / 'contact_probe.json').read_text(encoding='utf-8'))
    occupied, free = set(), set()
    queries = replay_mismatches = clears = 0
    last_sequence = -1
    evidence = directory / 'evidence.jsonl'
    with evidence.open(encoding='utf-8') as stream:
        for line in stream:
            row = json.loads(line)
            assert row['sequence'] == last_sequence + 1, 'Evidence sequence gap'
            last_sequence = row['sequence']
            if row['kind'] == 'map_delta':
                for name, cells in (('free', free), ('occupied', occupied)):
                    cells.difference_update(map(tuple, row['removed_' + name]))
                    cells.update(map(tuple, row['added_' + name]))
            if row['kind'] == 'guarded_query':
                queries += 1
                prediction = guarded_motion_evidence(row['position'], row['target'],
                                                      row['velocity'], occupied, free)
                replay_mismatches += int(any(prediction[key] != row[key]
                                            for key in ('verdict', 'total', 'occupied', 'unknown', 'free')))
                clears += row['verdict'] == 'clear'
    final_occupied = set(map(tuple, json.loads((directory / 'occupied_voxels.json').read_text())))
    final_free = set(map(tuple, json.loads((directory / 'known_free_voxels.json').read_text())))
    trajectory = np.load(directory / 'flight.npy')
    return dict(run=directory.name, result=summary['result'], task_passed=summary['passed'],
                center_clearance_m=summary['obstacle_min_center_clearance_m'],
                inspection_error_m=summary.get('inspection_error_m'),
                return_error_m=summary.get('return_error_m'),
                contact_frames=probe['unique_contact_poll_frames'],
                sensor_contact_records=probe['total_sensor_contact_records'],
                saved_records=probe['stored_records'], truncated=probe['records_truncated'],
                active_contact_s=probe['contact_active_duration_s'],
                peak_L1_N=probe['max_net_force_N'], peak_L2_N=probe['max_net_force_L2_N'],
                first_contact_frame=probe['first_contact_frame'],
                last_contact_frame=probe['last_contact_frame'], sensor_errors=probe['errors'],
                evidence_rows=last_sequence+1, guard_queries=queries, guard_clears=clears,
                guard_historical_replay_mismatches=replay_mismatches,
                reconstructed_maps_match_final=occupied == final_occupied and free == final_free,
                trajectory_samples=len(trajectory), final_z_m=float(trajectory[-1, 2]))


def main():
    root = ROOT / 'results' / 'guarded_fallback_gui_20261119'
    protocol = json.loads((root / 'PREREG.json').read_text(encoding='utf-8'))
    directories = [root / f'{scene}_{policy}'
                   for scene in protocol['scenes'] for policy in protocol['policies']]
    rows = [score(directory) for directory in sorted(directories)]
    (root / 'score.json').write_text(json.dumps(rows, ensure_ascii=False, indent=2), encoding='utf-8')
    for row in rows:
        print(f"{row['run']:20s} {row['result']:8s} pass={row['task_passed']} "
              f"d={row['center_clearance_m']:.4f}m contact_frames={row['contact_frames']} "
              f"saved={row['saved_records']} L1/L2={row['peak_L1_N']:.2f}/{row['peak_L2_N']:.2f} "
              f"replay_errors={row['guard_historical_replay_mismatches']}")


if __name__ == '__main__':
    main()
