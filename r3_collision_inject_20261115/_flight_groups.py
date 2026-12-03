import json
p = r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\flight_audit_r37\summary.json'
d = json.load(open(p, encoding='utf-8'))
for name, a in d['arms'].items():
    s = a['samples']
    bad = [x for x in s if x['unknown'] or x['occupied']]
    print(name, len(bad), bad[0]['frame'], bad[-1]['frame'])
    # group contiguous frames
    groups = []
    start = prev = bad[0]['frame']
    for x in bad[1:]:
        if x['frame'] == prev + 1:
            prev = x['frame']
        else:
            groups.append((start, prev))
            start = prev = x['frame']
    groups.append((start, prev))
    print('groups', groups[:10], '...', groups[-3:], 'n=', len(groups))
    print('by unknown count', sorted({x['unknown'] for x in bad}))
