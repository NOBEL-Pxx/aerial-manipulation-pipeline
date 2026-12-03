from pathlib import Path
import json,numpy as np
from gripper_metrology import rotation
from tool_kinematics import evaluate
ROOT=Path(__file__).resolve().parent
def measure(folder):
    folder=Path(folder);s=json.loads((folder/'summary.json').read_text());tr=np.load(folder/'arm_motion_trace.npz');a=tr['data']
    start=int(tr['start_row']) if 'start_row' in tr else 2401
    d=np.load(folder/'demonstration.npz');obs=d['observation'][start+1:start+len(a)+1]
    assert np.max(abs(d['action'][start:start+len(a),4:9]-a[:,1:6]))<1e-6
    fk=np.load(ROOT/'results/yaw90_kinematic_v3/fk_model.npz');R=np.array([rotation(q) for q in obs[:,3:7]])
    predicted=evaluate(obs[:,13:18],fk['center'],fk['weights']);target=np.array(s['initial_object'])-.2*np.array(s['approach_direction_world'])
    actual_offset=np.einsum('nij,nj->ni',R.transpose(0,2,1),a[:,6:9]-obs[:,:3])
    parts={'translation':obs[:,:3]-a[:,12:15],'attitude':np.einsum('nij,nj->ni',R,predicted)-predicted,
           'fk':np.einsum('nij,nj->ni',R,actual_offset-predicted),'reference_geometry':a[:,12:15]+predicted-target}
    error=a[:,6:9]-target
    identity=float(abs(error-sum(parts.values())).max());assert identity<1e-7
    physical=np.load(folder/'data.npz')['data'][start:start+len(a)]
    result=dict(folder=str(folder),tracking=s.get('tool_tracking_mode','legacy'),grasp_pass=s['combined_pass'],
       tool_rms_mm=float(np.sqrt(np.mean(np.sum(error**2,axis=1)))*1000),tool_peak_mm=float(np.linalg.norm(error,axis=1).max()*1000),
       moving_tilt_deg=float(np.rad2deg(np.linalg.norm(physical[:,19:21],axis=1).max())),
       moving_height_tracking_mm=float(abs(physical[:,13]-physical[:,24]).max()*1000),
       moving_saturation_pct=float(np.any((physical[:,25:29]<.15)|(physical[:,25:29]>9),axis=1).mean()*100),
       parts_rms_mm={k:float(np.sqrt(np.mean(np.sum(v*v,axis=1)))*1000) for k,v in parts.items()},identity_error_m=identity)
    return result
if __name__=='__main__':
    import sys
    print(json.dumps(measure(sys.argv[1]),indent=2))
