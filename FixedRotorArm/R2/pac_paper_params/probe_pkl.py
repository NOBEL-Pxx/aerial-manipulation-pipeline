import pickle, numpy as np, sys
p=sys.argv[1]
with open(p,'rb') as f: d=pickle.load(f)
print(d.keys())
for k in ['times','actual_states','actual_controls','solve_times']:
    v=d[k]
    if isinstance(v,dict):
        print(k, {kk:(np.asarray(vv).shape if hasattr(vv,'__len__') else vv) for kk,vv in v.items()})
    else:
        print(k, np.asarray(v).shape)
t=np.asarray(d['times'])
pos=np.asarray(d['actual_states']['position'])
print('t range',t[0],t[-1])
for tt in [0,1,4,5,6,10,15,20,21,25,29.9]:
    i=np.argmin(abs(t-tt)); print(tt,pos[i])
print('pos min max',pos.min(0),pos.max(0))
print('solve mean ms',np.mean(np.asarray(d['solve_times'])[np.asarray(d['solve_times'])>0])*1000)
