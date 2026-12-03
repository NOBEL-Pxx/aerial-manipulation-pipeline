from pathlib import Path
import sys,subprocess,json,concurrent.futures
ROOT=Path(__file__).resolve().parent;OUT=ROOT/'results/health_labeled_v1'
SPLITS=dict(train=[2306,2307,2308],validation=[2406,2407,2408],test=[2506,2507,2508,2509,2510,2511])
def run(name):
    folder=OUT/name;folder.mkdir(exist_ok=True)
    cmd=[sys.executable,'-u','-X','utf8','teleop_m1.py','--headless','--health-corpus','--health-seeds',','.join(map(str,SPLITS[name])),
        '--physical-grasp','--causal-calibration-only','--tool-tracking','geometry_velocity','--causal-output',str(folder),
        '--follower-asset','assets/mounted_arl_so101_down_yaw_m90_candidate.usda','--hold','0']
    (folder/'command.json').write_text(json.dumps(cmd,indent=2))
    with (folder/'console.log').open('w',encoding='utf8') as log:r=subprocess.run(cmd,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,timeout=1800)
    result=dict(split=name,exit=r.returncode,complete=all((folder/f'seed_{s}/corpus.npz').exists() for s in SPLITS[name]));print(json.dumps(result),flush=True);return result
if __name__=='__main__':
    OUT.mkdir(parents=True,exist_ok=True)
    protocol=dict(splits=SPLITS,dt=1/60,episode_s=24,cases=['normal','repeat','gain080','gain060'],
        constant_model='90-degree fixed asset, baseline010 xy .10/yaw .07, hover_v3, geometry_velocity; no controller edits',
        fault='one virtual motor efficacy .8 or .6, abrupt onset uniform 7-9s; channel random by seed; matched excitation, initial state, schedule across cases',
        excitation='bounded filtered random joint and reference plans plus known body probe force +/- .04N and torque +/-.006Nm, updated every3frames',
        independent_labels='intervention schedule for efficacy truth; performance breach: position error >20mm OR roll/pitch norm >.08rad OR body rate norm>.3rad/s for12consecutiveframes',
        monitor='primary 12-state VARX with all17 known external inputs, 60 transitions; full-rank active-column excitation gate',
        comparator='healthy-only closed-form one-step reference innovation, scored on velocity/body-rate change residuals; rolling60-frame RMS; no effective motor/gain/onset feature',
        thresholds='each detector threshold=max of per-episode maximum eligible score on normal validation seeds; freeze before test; alarms require3consecutive windows',
        metrics='healthy episode/window FPR, post-fault NEW-alarm detection rate and delay, pre-performance-event lead time, coverage, abstention and abort censoring; Wilson intervals',
        gates=dict(eligible_window_fraction=.8,cpu_window_p99_ms=10,normal_test_episode_FPR=.1,fault_test_detection=.8),
        no_deployment=True,no_sensor_noise=True,
        scope='pilot: six normal test episodes and12fault episodes; wide confidence intervals; no validated general detector or wind equivalence claim')
    path=OUT/'protocol.json'
    if path.exists():assert json.loads(path.read_text())==protocol
    else:path.write_text(json.dumps(protocol,indent=2))
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:rows=list(pool.map(run,SPLITS))
    (OUT/'status.json').write_text(json.dumps(rows,indent=2))
