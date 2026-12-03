"""Retry missing-summary infrastructure errors, retaining original failed logs."""
import json,shutil,concurrent.futures
from run_grasp_robustness import OUT,CASES,run
rows=json.loads((OUT/'results.json').read_text())
errors=[r for r in rows if 'error' in r]
(OUT/'infrastructure_errors.json').write_text(json.dumps(errors,indent=2),encoding='utf-8')
for r in errors:
    folder=OUT/r['case']/('repeat_%d'%r['repeat'])
    shutil.copy2(folder/'console.log',folder/'console_initial_error.log')
with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
    futures={pool.submit(run,next(c for c in CASES if c[0]==r['case']),r['repeat']):r for r in errors}
    for future,r in futures.items():
        replacement=future.result();replacement['infrastructure_retry']=True
        rows[rows.index(r)]=replacement
(OUT/'results.json').write_text(json.dumps(rows,indent=2),encoding='utf-8')
(OUT/'progress.json').write_text(json.dumps(rows,indent=2),encoding='utf-8')
