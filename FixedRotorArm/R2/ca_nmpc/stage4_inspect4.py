import pickle, numpy as np, math
L = pickle.load(open('runs/stage3/G2.pkl', 'rb'))['logs']
for t0 in [3.5, 3.9, 4.0, 4.3, 4.5, 4.7, 5.0]:
    r = min(L, key=lambda x: abs(x['t'] - t0))
    print(f"{r['t']:.3f} x={r['p'][0]:+.4f} vx={r['v'][0]:+.4f} qy={r['q'][2]:+.4f} "
          f"alpha_cmd={np.round(r['alpha_cmd'],3)} ades={np.round(r['a_des'],3)} "
          f"u0={np.round(r['u0'],3)} F={r['F_des']:.2f} "
          f"tau_des={np.round([r['tx_des'],r['ty_des'],r['tz_des']],3)}")
