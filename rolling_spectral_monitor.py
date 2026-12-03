"""Read-only raw-stream VARX spectrum diagnostic, never a safety decision.

One observation is (pre state, known command, post state). No paired
counterfactual, population normalization or hidden future state is needed.
Sufficient statistics are updated when the oldest transition leaves the window.
"""
from collections import deque
import time
import numpy as np

STATE_SCALE=np.array([.01]*3+[.1]*3+[.05]*3+[.2]*3)
INPUT_SCALE=np.array([.05]*6+[.01]*3+[.1]*3)

def batch_estimate(pre,inputs,post,ridge=1e-4):
    X=np.c_[np.asarray(pre)/STATE_SCALE,np.asarray(inputs)/INPUT_SCALE,np.ones(len(pre))]
    Y=np.asarray(post)/STATE_SCALE
    penalty=np.eye(25)*ridge;penalty[-1,-1]=1e-8
    W=np.linalg.solve(X.T@X+penalty,X.T@Y)
    return float(np.max(np.abs(np.linalg.eigvals(W[:12]))))

class RollingSpectralMonitor:
    def __init__(self,window=60,threshold=.9,consecutive=3):
        self.window=window;self.threshold=threshold;self.consecutive=consecutive;self.rows=deque()
        self.xx=np.zeros((25,25));self.xy=np.zeros((25,12));self.streak=0;self.frame=0
    def update(self,pre,inputs,post):
        start=time.perf_counter_ns();self.frame+=1
        x=np.r_[np.asarray(pre)/STATE_SCALE,np.asarray(inputs)/INPUT_SCALE,1.];y=np.asarray(post)/STATE_SCALE
        if len(self.rows)==self.window:
            oldx,oldy=self.rows.popleft();self.xx-=np.outer(oldx,oldx);self.xy-=np.outer(oldx,oldy)
        self.rows.append((x,y));self.xx+=np.outer(x,x);self.xy+=np.outer(x,y)
        result=dict(frame=self.frame,rho=None,threshold_exceeded=False,consecutive_candidate=False,status='WARMUP',rank=0,control_action=False)
        if len(self.rows)==self.window:
            penalty=np.eye(25)*1e-4;penalty[-1,-1]=1e-8
            W=np.linalg.solve(self.xx+penalty,self.xy)
            value=float(np.max(np.abs(np.linalg.eigvals(W[:12]))))
            X=np.array([row[0] for row in self.rows]);active=X[:,:24].std(0)>1e-5
            design=np.c_[X[:,:24][:,active],np.ones(len(X))]
            rank=int(np.linalg.matrix_rank(design,tol=1e-5));needed=int(active.sum()+1)
            excited=rank>=needed and int(active[:12].sum())>=6
            self.streak=self.streak+1 if value>self.threshold and excited else 0
            result.update(rho=value,rank=rank,active_columns=needed,threshold_exceeded=value>self.threshold,
                consecutive_candidate=self.streak>=self.consecutive,
                status='UNVALIDATED' if excited else 'INSUFFICIENT_EXCITATION')
        result['latency_ms']=(time.perf_counter_ns()-start)/1e6
        return result
