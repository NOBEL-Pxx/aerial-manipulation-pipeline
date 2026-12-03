"""Second policy: same force/torque caps, add slip-triggered trajectory pause."""
import concurrent.futures,json
import validate_slip_compensation as trial
from pathlib import Path

if __name__=='__main__':
    trial.OUT=trial.ROOT/'results/slip_compensation_v2'
    trial.OUT.mkdir(parents=True,exist_ok=True)
    jobs=[(True,mu,1106) for mu in (.1,.05)]
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
        results=list(pool.map(trial.run,jobs))
    (trial.OUT/'pilot.json').write_text(json.dumps(results,indent=2),encoding='utf-8')
