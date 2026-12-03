"""Export the four-way verdict table, one row per query, for release with the logs.

Columns keep the two tiers apart: corridor cells, ring cells, occupied cells in the ring,
then the verdict each rule returned. That is the table the text summarises in counts.
"""
import csv, json
from pathlib import Path

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
SRC = ROOT / 'results/gate_crosscheck_v4_20261120/report.json'
DST = ROOT / 'results/gate_crosscheck_v4_20261120/rows.csv'
FIELDS = ['case', 'seq', 'recorded',
          'corridor_cells_v3', 'corridor_cells_second',
          'ring_cells_v3_075', 'ring_cells_second_075', 'ring_cells_second_055',
          'occupied_v3', 'occupied_second_075', 'occupied_second_055',
          'verdict_v3', 'verdict_second_075', 'verdict_second_055']


def main():
    rows = json.loads(SRC.read_text(encoding='utf-8'))['rows']
    with DST.open('w', newline='', encoding='utf-8') as fh:
        writer = csv.DictWriter(fh, fieldnames=FIELDS)
        writer.writeheader()
        for r in rows:
            writer.writerow(dict(
                case=r['case'], seq=r['seq'], recorded=r['recorded'],
                corridor_cells_v3=r['corridor_v3'], corridor_cells_second=r['corridor_v4'],
                ring_cells_v3_075=r['env_v3'], ring_cells_second_075=r['env_v4C'],
                ring_cells_second_055=r['env_v4R'],
                occupied_v3=r['occ_v3'], occupied_second_075=r['occ_v4C'],
                occupied_second_055=r['occ_v4R'],
                verdict_v3=r['v3'], verdict_second_075=r['v4C'], verdict_second_055=r['v4R']))
    print('wrote', DST, len(rows), 'rows')


if __name__ == '__main__':
    main()
