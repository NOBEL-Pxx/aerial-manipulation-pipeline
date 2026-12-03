"""Free-space arm excitation with measured tool-point station keeping."""
import numpy as np

def run(q,flight,tick,object_start,local,approach,output,family,log,dt,causal_mode='off'):
    home=q.copy();desired=object_start-.20*approach;trace=[]
    p,pf,R=tick(1)
    # Settle before changing the arm.
    for _ in range(600):
        error=desired-(pf+R@local);flight.ref[:]+=np.clip(2*error,-.01,.01)*dt
        p,pf,R=tick(1)
    amplitude=np.array([.08,.08,.06,.04,.06])
    frequency=np.array([.15,.17,.12,.13,.10])*(1+.10*(family-1))
    phase=np.arange(5)*(.5+.2*(family-1))
    nominal=flight.ref.copy();compensation=[]
    import __main__ as main
    tracking=main.ARGS.tool_tracking
    if tracking!='legacy' and abs(main.ARGS.grasp_size-.03)>1e-8:
        raise ValueError('Local FK is calibrated for the 30 mm task tool point only')
    start_row=getattr(tick,'row_count',None)
    reference_velocities=[]
    if tracking!='legacy':
        from pathlib import Path
        from tool_kinematics import evaluate,jacobian
        fk=np.load(Path(__file__).parent/'results/yaw90_kinematic_v3/fk_model.npz')
        if tracking=='base_replay':replay=np.load(main.ARGS.tool_replay_path)['data'][:,12:15]
    if causal_mode!='off':
        from pathlib import Path
        model=np.load(Path(__file__).parent/'results/yaw90_grasp_v1/training_v1_10hz/normalization_and_causal_model.npz')
        weights=model['models'][:5].reshape(5,7,60,28);lo=model['context_min'];hi=model['context_max']
    def planned(t):
        t=np.clip(t,0,20)
        return home[:5]+amplitude*np.sin(np.pi*t/20)**2*np.sin(2*np.pi*frequency*t+phase)
    try:
        for i in range(1200):
            t=i*dt;envelope=np.sin(np.pi*t/20)**2
            q[:5]=home[:5]+amplitude*envelope*np.sin(2*np.pi*frequency*t+phase)
            error=desired-(pf+R@local)
            correction=np.zeros(3)
            if tracking!='legacy':
                if tracking=='base_replay':
                    q[:5]=home[:5];flight.ref[:]=replay[i]
                else:
                    if np.any(q[:5]<fk['q_min']-.002) or np.any(q[:5]>fk['q_max']+.002):
                        raise RuntimeError('Planned joints outside local FK calibration domain')
                    flight.ref[:]=desired-evaluate(q[:5],fk['center'],fk['weights'])[0]
                    if tracking=='geometry_velocity':
                        dq=(planned(t+1e-4)-planned(t-1e-4))/2e-4
                        flight.ref_velocity[:]=-jacobian(q[:5],fk['center'],fk['weights'])@dq
            elif causal_mode=='off':
                flight.ref[:]+=np.clip(2*error,-.02,.02)*dt
            else:
                nominal+=np.clip(2*error,-.02,.02)*dt
                state=flight.robot.data;ids=[list(flight.robot.joint_names).index(n) for n in ['shoulder_pan','shoulder_lift','elbow_flex','wrist_flex','wrist_roll']]
                context=np.r_[1.,state.joint_pos.torch[0,ids].cpu().numpy(),float(state.root_pos_w.torch[0,2])]
                if np.all(context[1:]>=lo) and np.all(context[1:]<=hi):
                    kernels=np.einsum('c,jctk->jtk',context,weights[:,:,:6,6:9])
                    if causal_mode=='shuffled':kernels=kernels[::-1]
                    previous=planned(t-dt)
                    for k in range(6):
                        future=planned(t+k*dt);correction-=(future-previous)@kernels[:,5-k,:];previous=future
                correction=np.clip(correction,-.0005,.0005)
                flight.ref[:]=nominal+correction
            compensation.append(correction.copy())
            reference_velocities.append(flight.ref_velocity.copy())
            p,pf,R=tick(1)
            trace.append(np.r_[t,q[:5],pf+R@local,error,flight.ref,p])
            if np.linalg.norm(p-object_start)>.002:raise RuntimeError('Object moved during free-space excitation')
        q[:]=home
        flight.ref_velocity[:]=0.
        for _ in range(300):
            error=desired-(pf+R@local);flight.ref[:]+=np.clip(2*error,-.01,.01)*dt
            p,pf,R=tick(1)
        log('20s预接触多关节运动完成 family=%d'%family)
        return p,pf,R
    finally:
        flight.ref_velocity[:]=0.
        if causal_mode!='off':flight.ref[:]-=correction
        q[:]=home
        np.savez(output/'arm_motion_trace.npz',data=np.array(trace),amplitudes=amplitude,frequencies=frequency,compensation=np.array(compensation),mode=causal_mode,
                 reference_velocity=np.array(reference_velocities),tracking=tracking,start_row=start_row)
