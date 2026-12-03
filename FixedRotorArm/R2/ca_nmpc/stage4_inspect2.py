import pickle, numpy as np, math
L = pickle.load(open('runs/stage3/G2.pkl', 'rb'))['logs']
for t0 in [0.5, 1, 1.5, 2, 2.5, 3, 3.5, 3.9, 4, 4.3, 4.5, 4.7, 5, 5.3, 5.499]:
    r = min(L, key=lambda x: abs(x['t'] - t0))
    att = math.degrees(2 * math.acos(min(1, abs(r['q'][0]))))
    print(f"{r['t']:.3f} x={r['p'][0]:+.4f} z={r['p'][2]:.4f} att={att:.2f} "
          f"F={r['F_des']:.2f} Fz={sum(r['f_actual']):.2f} sat={r['motor_saturation']} "
          f"eta={math.degrees(r['eta']):+.1f} ades={np.round(r['a_des'],2)} "
          f"alloc={np.linalg.norm(r['allocation_residual']):.2f}")
