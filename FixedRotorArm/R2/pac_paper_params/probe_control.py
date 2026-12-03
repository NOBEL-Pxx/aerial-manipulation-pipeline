import pickle, numpy as np, sys
p=sys.argv[1]
with open(p,'rb') as f: d=pickle.load(f)
t=np.asarray(d['times']); s=d['actual_states']; c=np.asarray(d['actual_controls']); st=np.asarray(d['solve_times'])
for tt in [0,0.04,0.1,0.2,0.5,1.0,2.0,3.0,4.0]:
    i=np.argmin(abs(t-tt))
    print('t',round(float(t[i]),3),'pos',np.round(s['position'][i],3),'quat',np.round(s['quaternion'][i],3),'rot',np.round(s['rotor_forces'][i],2),'u',np.round(c[i],2))
print('status nonzero sample times', t[np.asarray(st)>0][:10])
print('max |u|',np.abs(c).max(0))
