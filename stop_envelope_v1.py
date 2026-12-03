"""Finite-window stop predictions; fitted response correction, no safety guarantee."""
import json
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parent
MODEL=ROOT/'results/stop_predictor_v1_20261121/model.json'

def features(v,normal,delay):
    speed=float(np.linalg.norm(v));vn=max(0.,-float(np.dot(v,normal)))
    return np.array([1.,vn,vn*vn,delay*vn]),np.array([1.,speed,speed*speed,delay*speed])

def predict(position,velocity,box,delay,model=None):
    m=model or json.loads(MODEL.read_text())
    p=np.asarray(position);v=np.asarray(velocity);lo=np.asarray(box[0]);hi=np.asarray(box[1])
    normal=p-np.clip(p,lo,hi);gap=float(np.linalg.norm(normal));normal/=max(gap,1e-12)
    x,z=features(v,normal,delay);vn=max(0.,-float(v@normal))
    physical=vn*delay+vn*vn/(2*1.5)
    corrected=max(0.,physical+float(x@np.asarray(m['residual_coef'])))
    e=max(0.,float(z@np.asarray(m['final_error_coef'])))
    s=max(0.,float(z@np.asarray(m['final_speed_coef'])))
    base_clear=gap>.2505+physical
    corrected_clear=gap>corrected+m['residual_risk_threshold_m']
    converged=e<=.05 and s<=.02
    return dict(initial_gap_m=gap,approach_speed_m_s=vn,delay_s=delay,
        physical_advance_m=physical,corrected_advance_m=corrected,
        corrected_forward_bound_m=corrected+m['advance_calibration_margin_m'],
        predicted_final_error_m=e,predicted_final_speed_m_s=s,
        predicted_return_from_peak_m=max(0.,float(z@np.asarray(m['return_coef']))),
        predicted_settling_time_s=max(0.,float(z@np.asarray(m['settling_time_coef']))),
        physical_predicts_no_contact=bool(base_clear),corrected_predicts_no_contact=bool(corrected_clear),
        predicts_convergence=bool(converged),
        physical_accept=bool(base_clear and converged),corrected_accept=bool(corrected_clear and converged),
        status='empirical finite-window prediction; no certified guarantee')

def save_before_step(directory,frame,position,velocity,reference,delay,barrier,scale):
    path=Path(directory)/'prediction_before_brake.json'
    if path.exists():return
    center=np.asarray(barrier);half=np.asarray(scale)/2;box=[(center-half).tolist(),(center+half).tolist()]
    import hashlib,os
    result=dict(frame_before_step=int(frame),position=np.asarray(position).tolist(),
        velocity=np.asarray(velocity).tolist(),reference=np.asarray(reference).tolist(),box=box,
        model_sha256=hashlib.sha256(MODEL.read_bytes()).hexdigest(),
        prediction=predict(position,velocity,box,delay))
    with path.open('x',encoding='utf-8') as stream:
        json.dump(result,stream,indent=2);stream.flush();os.fsync(stream.fileno())
