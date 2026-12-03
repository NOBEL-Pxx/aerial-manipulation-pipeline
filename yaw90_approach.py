"""Measured tool-point alignment, then cross-track-gated slow insertion."""
import numpy as np

def run(flight,tick,object_start,local,approach,output,log,dt=1/60):
    records=[];progress=0.;stable=0
    p,pf,R=tick(1)
    try:
        for frame in range(18000):
            tool=pf+R@local
            desired=object_start-(.20-progress)*approach
            error=desired-tool
            along=float(error@approach);cross=error-along*approach
            # First converge at stand-off. Move at 3 mm/s only while laterally
            # aligned, preserving the calibrated open-pad clearance.
            if np.linalg.norm(cross)<.0003 and abs(along)<.002:
                progress=min(.20,progress+.003*dt)
            flight.ref[:]+=np.clip(2.*error,-.006,.006)*dt
            p,pf,R=tick(1)
            records.append(np.r_[frame*dt,progress,desired,pf+R@local,p,error,flight.ref])
            if np.linalg.norm(p-object_start)>.002:
                raise RuntimeError('Payload displaced before closure; refusing to continue')
            stable=stable+1 if progress>=.20 and np.linalg.norm(error)<.0003 else 0
            if stable>=60:
                log('90度分段进场完成: frames=%d tool_error_mm=%s'%(frame,(error*1000).tolist()))
                return p,pf,R
        raise RuntimeError('90-degree insertion alignment timed out')
    finally:
        np.savez(output/'approach_trace.npz',data=np.asarray(records))
