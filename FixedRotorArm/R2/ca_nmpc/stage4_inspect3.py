import pickle, numpy as np, math
L = pickle.load(open('runs/stage3/G2.pkl', 'rb'))['logs']
for t0 in [0.5, 1, 2, 3, 3.5, 4, 4.5, 5]:
    r = min(L, key=lambda x: abs(x['t'] - t0))
    print(f"{r['t']:.3f} eta={math.degrees(r['eta']):+.2f}deg etadot={r['eta_dot']:+.3f} "
          f"arm_tau={r['arm_tau']:+.3f} eta_dd_des={r['eta_dd_des']:+.2f} "
          f"eta_cmd={r['eta_cmd']:+.3f} f_cmd={np.round(r['f_cmd'],3)}")
