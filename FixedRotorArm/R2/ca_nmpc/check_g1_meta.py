import pickle
d = pickle.load(open('runs/stage3/G1-A.pkl', 'rb'))['summary']
print(d['model_sha256'][:12], d['initial_state']['p'], d['parameters']['nmpc_variant'])
