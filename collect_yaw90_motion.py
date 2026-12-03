from pathlib import Path
import concurrent.futures,json,shutil
import collect_yaw90_demonstrations as collector
if __name__=='__main__':
    base=collector.ROOT/'results/yaw90_motion_v2';collector.OUT=base/'demonstrations';collector.OUT.mkdir(parents=True,exist_ok=True)
    calibration=base/'operating_calibration'
    if not calibration.exists():shutil.copytree(collector.ROOT/'results/yaw90_grasp_v1/operating_calibration',calibration)
    protocol=dict(train=list(range(1700,1708)),validation=[1708,1709],test=[1710,1711],
        family_by_seed={str(s):1+(s-1700)%3 for s in range(1700,1712)},motion_duration_s=20,
        amplitude_rad=[.08,.08,.06,.04,.06],test_scope='seen motion families, new start jitter; not unseen-family generalization')
    (collector.OUT/'protocol.json').write_text(json.dumps(protocol,indent=2),encoding='utf-8')
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
        rows=list(pool.map(lambda s:collector.run(s,1+(s-1700)%3),range(1700,1712)))
    (collector.OUT/'results.json').write_text(json.dumps(rows,indent=2),encoding='utf-8')
