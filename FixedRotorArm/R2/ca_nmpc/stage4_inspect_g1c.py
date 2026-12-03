import pickle

d = pickle.load(open('runs/stage3/G1-C_EE_FAIL.pkl', 'rb'))
print(d.keys())
print(d['summary'])
l = d['logs'][0]
print(sorted(l.keys()))
print({k: type(v).__name__ for k, v in l.items()})
