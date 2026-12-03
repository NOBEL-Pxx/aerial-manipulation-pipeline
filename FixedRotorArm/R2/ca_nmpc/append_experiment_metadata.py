import hashlib
import pickle
from pathlib import Path

ROOT = Path('/mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划/FixedRotorArm/R2/ca_nmpc')
MODEL = ROOT / 'model' / 'underactuated_arm_stage3.xml'
RUNS = ROOT / 'runs' / 'stage3'


def sha(p):
    h = hashlib.sha256()
    with open(p, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def metadata(initial, variant):
    return {
        'model_sha256': sha(MODEL),
        'source_sha256': {
            'stage3_g2.py': sha(ROOT / 'stage3_g2.py'),
            'stage3_nmpc.py': sha(ROOT / 'stage3_nmpc.py'),
            'stage3_common.py': sha(ROOT / 'stage3_common.py'),
            'stage3_closed_loop.py': sha(ROOT / 'stage3_closed_loop.py'),
        },
        'initial_state': {k: [float(x) for x in v] if hasattr(v, '__len__') else float(v)
                          for k, v in initial.items()},
        'parameters': {
            'control_rate_hz': 500.0,
            'nmpc_rate_hz': 100.0,
            'prediction_steps': 20,
            'prediction_dt_s': 0.05,
            'rotor_thrust_limit_n': [0.0, 4.0],
            'mass_total_kg': 0.828,
            'kappa_m': 0.02,
            'nmpc_variant': variant,
            'state_feedback': 'IDEAL_STATE_FEEDBACK_ENGINEERING_TEST',
        },
    }


files = {
    'G1-A.pkl': 'NMPC_USE_EE_TRUE',
    'G1-B.pkl': 'NMPC_USE_EE_TRUE',
    'G1-C.pkl': 'EE_COST_DISABLED_NO_EE_REFERENCE',
    'G1-C_EE_FAIL.pkl': 'NMPC_USE_EE_TRUE_EE_FAILURE',
}
for name, variant in files.items():
    p = RUNS / name
    d = pickle.load(open(p, 'rb'))
    first = d['logs'][0]
    initial = {k: first[k] for k in ('p', 'v', 'q', 'omega', 'eta', 'eta_dot')}
    d['summary'].update(metadata(initial, variant))
    with open(p, 'wb') as f:
        pickle.dump(d, f)
    print(name, 'patched', len(d['logs']))
