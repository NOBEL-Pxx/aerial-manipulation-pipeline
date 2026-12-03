import json, sys
rows = [json.loads(x) for x in open(sys.argv[1], encoding='utf-8') if '"map_delta"' in x]
print(len(rows))
print([(x['sample'], len(x['added_free']), len(x['removed_free']), len(x['added_occupied']), len(x['removed_occupied'])) for x in rows[:5]])
print('last', [(x['sample'], len(x['added_free']), len(x['removed_free'])) for x in rows[-3:]])
