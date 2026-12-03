"""Archive measured acceptance, source and hashes; exclude live GUI log files."""
from pathlib import Path
import hashlib,json,shutil
import numpy as np

ROOT=Path(__file__).resolve().parent
SOURCES=['teleop_m1.py','physical_grasp.py','hover_ctrl_v2.py','grip_compliance.py',
    'grip_slip_compensation.py','grip_test_material.py','thrust_models.py',
    'teleop_gripper.py','gripper_metrology.py','validate_loaded_lift.py',
    'validate_loaded_lift_repeats.py','validate_slip_compensation.py',
    'validate_slip_paused.py','validate_slip_force_budget.py','validate_slip_final.py',
    'analyze_loaded_lift_slip.py','archive_loaded_lift_slip.py']

def main():
    slip=ROOT/'results/slip_compensation_final'
    rows=[]
    for f in sorted(slip.glob('adaptive*/summary.json')):
        s=json.loads(f.read_text());a=np.load(f.parent/'data.npz')['data'];h=a[a[:,1]==4];r=a[a[:,1]==7]
        safe=bool(s['safe_abort'] and s['safe_abort']['returned_to_support'] and
                  abs(h[:,4]-s['initial_object'][2]).max()<.002 and
                  np.linalg.norm(h[:,5:8],axis=1).max()<.005 and s['peak_contact_force_N']<=4)
        rows.append(dict(case=f.parent.name,**s,safe_abort_verified_from_hold=safe,
                         return_tracking_height_error_max_mm=float(abs(r[:,13]-r[:,24]).max()*1000) if len(r) else None))
    result=dict(date='2026-11-06',mount='original unchanged',thrust_model='baseline010',
                sensor='simulation relative pose, not hardware tactile/visual sensing',
                trials=rows,grasp_pass=sum(r['grasp_pass'] for r in rows),
                safe_abort_verified=sum(r['safe_abort_verified_from_hold'] for r in rows))
    gui_checks=[]
    for mu in ('100','050'):
        g=json.loads((slip/f'gui_mu{mu}/summary.json').read_text())
        h=json.loads((slip/f'adaptive_mu{mu}_seed1106/summary.json').read_text())
        error=max(abs(g[k]-h[k]) for k in ('lift_hold_height_error_max_mm','peak_contact_force_N','lift_min_mm'))
        assert error<.01 and g['grasp_pass']==h['grasp_pass']
        gui_checks.append(dict(mu=float(mu)/1000,integrated_callback_metrics_max_difference=error,
                               safe_abort_pass=g['safe_abort_pass'],grasp_pass=g['grasp_pass']))
    result['gui_integration_checks']=gui_checks
    (slip/'acceptance_summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    for folder in (ROOT/'results/loaded_lift_v3',slip):
        snap=folder/'source_snapshot';snap.mkdir(exist_ok=True)
        for name in SOURCES:shutil.copy2(ROOT/name,snap/name)
        manifest={p.relative_to(folder).as_posix():hashlib.sha256(p.read_bytes()).hexdigest()
                  for p in folder.rglob('*') if p.is_file() and p.suffix in ('.py','.json','.npz','.png','.md')
                  and p.name!='sha256.json'}
        (folder/'sha256.json').write_text(json.dumps(manifest,indent=2,ensure_ascii=False),encoding='utf-8')
    print(json.dumps(dict(final_grasp_pass=result['grasp_pass'],safe_abort_verified=result['safe_abort_verified'],
                          gui_integration_checks=gui_checks),ensure_ascii=False))

if __name__=='__main__':main()
