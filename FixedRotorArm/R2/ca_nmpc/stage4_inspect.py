import pickle, numpy as np, math
L = pickle.load(open('runs/stage3/G2.pkl', 'rb'))['logs']
for r in L:
    t = r['t']
    if 3.9 <= t <= 5.55 and abs(t - round(t, 1)) < 0.0021:
        att = math.degrees(2 * math.acos(min(1, abs(r['q'][0]))))
        print(f"t={t:.3f} p={r['p'][0]:+.4f},{r['p'][2]:.4f} "
              f"v={r['v'][0]:+.3f},{r['v'][2]:+.3f} att={att:.2f} "
              f"eta={math.degrees(r['eta']):+.1f} F={r['F_des']:.3f} "
              f"Fz={sum(r['f_actual']):.3f} fh={r['fn_hat']:+.3f} "
              f"ic={r['i_c']:.2f} sat={r['motor_saturation']} "
              f"ades={np.round(r['a_des'],3)} aact={np.round(r['a_actual'],3)} "
              f"alloc={np.linalg.norm(r['allocation_residual']):.3f} q={np.round(r['q'],3)}")
