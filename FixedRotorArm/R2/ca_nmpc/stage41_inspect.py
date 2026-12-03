import pickle, numpy as np
from pathlib import Path
p=Path('/mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划/FixedRotorArm/R2/ca_nmpc/runs/stage4/G1-B.pkl')
d=pickle.load(open(p,'rb')); L=d['logs']
st=np.array([r['nmpc_solve_time'] for r in L])
print('unique solve times',len(np.unique(st)), 'logs',len(L))
print('first 12',st[:12])
print('summary calls',d['summary']['nmpc_calls'],'fail',d['summary']['nmpc_fail_samples'])
# group by solve time changes
groups=[]; last=None
for i,r in enumerate(L):
    if last is None or r['nmpc_solve_time']!=last:
        groups.append([i]); last=r['nmpc_solve_time']
    else: groups[-1].append(i)
print('groups',len(groups),'first lens',[len(g) for g in groups[:5]])
bad=sum(1 for g in groups if not L[g[0]]['nmpc_ok'])
print('bad groups',bad)
print('u0 range y?',L[0]['u0'])
