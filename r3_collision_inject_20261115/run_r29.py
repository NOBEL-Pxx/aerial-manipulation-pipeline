"""Round-29 GUI runs through the verified teleop inspection entry point."""
import datetime, hashlib, json, os, pathlib, subprocess, sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
PAPER = ROOT / 'r3_collision_inject_20261115'
OUT = ROOT / 'results' / 'r29_20261121'
BASE = ROOT / 'results/v3_visible_causal_20261120/visible_v2_brake/config.json'
OUT.mkdir(parents=True, exist_ok=True)
CASES = [
    dict(name='strict_bootstrap_safe_scan', barrier=1, mode='only', la='.4', unv='veto', frame=None, speed='1', safe=1, boot=1),
    dict(name='visible_occupied_safe_scan', barrier=1, mode='only', la='.4', unv='allow', frame=None, speed='1', safe=1, boot=0),
    dict(name='visible_occupied_safe_scan_long', barrier=1, mode='only', la='.4', unv='allow', frame=None, speed='1', safe=1, boot=0, vector=1, time_s=900),
    dict(name='visible_occupied_safe_scan_legacy', barrier=1, mode='only', la='.4', unv='allow', frame=None, speed='1', safe=1, boot=0, vector=0),
    dict(name='free_low_f600', barrier=0, mode='off', la='0', unv='veto', frame=600, speed='.25', safe=0, boot=0, guard=1, mapoff=1),
    dict(name='free_low_f800', barrier=0, mode='off', la='0', unv='veto', frame=800, speed='.25', safe=0, boot=0, guard=1, mapoff=1),
    dict(name='free_low_f1000', barrier=0, mode='off', la='0', unv='veto', frame=1000, speed='.25', safe=0, boot=0, guard=1, mapoff=1),
]
prereg = dict(created=datetime.datetime.now().isoformat(), cases=CASES,
    entry='teleop_m1.py --inspection (GUI)', seed=0, render_steps=5,
    vectorized_map=True, fixed_stop_window_s=15,
    invalid_prior_attempt='direct campus_inspection.py execution produced no simulation and is excluded',
    source_hashes={n:hashlib.sha256((ROOT/n).read_bytes()).hexdigest()
                   for n in ['campus_inspection.py','teleop_m1.py','live_index.py']},
    limits=['safe scan measures protective-action latency, not a real-time depth pipeline',
            'strict bootstrap may fail if evidence remains insufficient',
            'three free-space pilots do not establish a universal stopping law'])
(OUT/'PREREG.json').write_text(json.dumps(prereg,indent=2),encoding='utf-8')
base = json.loads(BASE.read_text(encoding='utf-8'))
log_path = PAPER/'_r29_runs.log'
with log_path.open('a',encoding='utf-8') as log:
    for c in CASES:
        if len(sys.argv) > 1 and c['name'] not in sys.argv[1].split(','):
            continue
        directory=OUT/c['name']; directory.mkdir(parents=True,exist_ok=True)
        if (directory/'summary.json').exists():
            print('SKIP',c['name'],flush=True); continue
        env={k:v for k,v in os.environ.items() if not k.startswith('WM_')}
        env.update({k:v for k,v in base['environment'].items() if isinstance(v,str)})
        env.update(WM_FAST_EXIT='1',WM_BARRIER=str(c['barrier']),WM_SEED='0',WM_EVIDENCE='1',
            WM_GUARDED=str(c.get('guard',1)),WM_GUARD_V2='1',WM_STOP_MODE='brake',
            WM_STOP_EPS_V_M_S='.02',WM_STOP_EPS_P_M='.05',WM_STOP_WINDOW_S='15',
            WM_STOP_FIXED_S='15',WM_GUARD_WAIT_S='15',WM_FIXED_STOP_ANCHOR='1',
            WM_PROSPECTIVE=c['mode'],WM_PROSPECTIVE_LOOKAHEAD_S=c['la'],
            WM_PROSPECTIVE_UNKNOWN=c['unv'],WM_PROSPECTIVE_MIN_SPEED_M_S='.05',
            WM_TIME_INDEX='1',WM_SAFE_SCAN=str(c['safe']),WM_STRICT_BOOTSTRAP=str(c['boot']),
            WM_LEG_TIMEOUT_S=str(c.get('time_s',180)),
            WM_MAP_VECTORIZED=str(c.get('vector',1)),WM_MAP_GATE_DISABLED=str(c.get('mapoff',0)),
            WM_SENSE_RENDER_STEPS='5',WM_GUARD_SPEED_FACTOR=c['speed'])
        if c['frame'] is None: env.pop('WM_AUDIT_REFUSE_FRAME',None)
        else:
            env['WM_AUDIT_REFUSE_FRAME']=str(c['frame'])
            # Calibration fixture: remove the mission map gate so the run can
            # reach its preregistered free-space frame. The stop trigger remains.
            env.update(WM_C_MIN='0',WM_M_MIN='0')
        cmd=base['command'].copy(); cmd[cmd.index('--inspection')+1]=str(directory)
        log.write('\n=== %s %s ===\n'%(datetime.datetime.now().isoformat(),c['name'])); log.flush()
        proc=subprocess.Popen(cmd,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                              text=True,encoding='utf-8',errors='replace',bufsize=1)
        with (directory/'run.log').open('w',encoding='utf-8',newline='') as run_log:
            for line in proc.stdout:
                run_log.write(line); run_log.flush(); log.write(line); log.flush()
        code=proc.wait(); log.write('EXIT %d\n'%code); log.flush()
        if code: raise SystemExit(code)
print('ALL R29 RUNS COMPLETE',flush=True)
