"""Formal five-second hover gates for the current geometry/velocity baseline."""
from pathlib import Path
import json,hashlib,numpy as np
def run(c):
    import __main__ as m
    assert m.ARGS.tool_tracking=='geometry_velocity' and m.ARGS.physical_grasp and m.ARGS.causal_calibration_only
    assert m.ARGS.thrust_model=='baseline010'
    p=Path(m.ARGS.causal_output);p.mkdir(parents=True,exist_ok=True)
    if (p/'static.json').exists():raise RuntimeError('Refusing overwrite')
    rng=np.random.default_rng(m.ARGS.causal_seed);q=c['leader_home'].copy();q[4]=np.pi/2;q[:5]+=rng.uniform(-.003,.003,5)
    flight=c['flight'];robot=c['follower'];c['gripper_channel'].g=1.
    flight.ref[:]=[0,0,float(rng.uniform(1.25,1.4))];flight.ref_velocity[:]=0.
    def tick():
        c['set_leader_target'](q);c['physics_step'](c['source_sample'](q))
        rate=m.world_to_body(robot.data.root_quat_w.torch,robot.data.root_ang_vel_w.torch)[0].numpy()
        return np.r_[flight.last_scale,flight.last_delta_peak,rate,robot.data.root_pos_w.torch[0].numpy(),flight.telemetry[-1][15:19]]
    for _ in range(480):tick()
    rows=np.array([tick() for _ in range(300)])
    r=dict(seed=m.ARGS.causal_seed,context=q.tolist(),height=float(flight.ref[2]),measurement_seconds=5,settle_seconds=8,
        scale_min=float(rows[:,0].min()),delta_peak_N=float(rows[:,1].max()),raw_body_wz_peak_rad_s=float(abs(rows[:,4]).max()),
        height_error_peak_mm=float(abs(rows[:,7]-flight.ref[2]).max()*1000),motor_min_N=float(rows[:,8:].min()),motor_max_N=float(rows[:,8:].max()),
        thrust_model='baseline010, virtual xy arms 0.10m and yaw arm +/-0.07 Nm/N; no yaw010 substitution',
        contact=False,dt=1/60,asset_sha256=hashlib.sha256(Path(m.FOLLOWER_ASSET).read_bytes()).hexdigest())
    r['pass']=r['scale_min']>=.95 and r['raw_body_wz_peak_rad_s']<.02 and r['delta_peak_N']<3
    np.savez(p/'static.npz',data=rows);(p/'static.json').write_text(json.dumps(r,indent=2));m.log('Formal static '+json.dumps(r))
