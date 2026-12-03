import pickle, numpy as np
L = pickle.load(open('runs/stage3/G2.pkl', 'rb'))['logs']
for r in L:
    if 3.4 <= r['t'] <= 4.1 and abs(r['t'] - round(r['t'], 2)) < 0.0021:
        print(f"{r['t']:.3f} it={r['nmpc_iters']} status={r['nmpc_status']} ok={r['nmpc_ok']} "
              f"cost? solve={r['nmpc_solve_time']:.2f}")
