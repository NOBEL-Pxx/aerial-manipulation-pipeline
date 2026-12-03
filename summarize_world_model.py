"""Summarize verified runs; archive sources and immutable dependency hashes."""
from pathlib import Path
import json,hashlib,shutil
ROOT=Path(__file__).resolve().parent;OUT=ROOT/'results/world_model_w1w6_v1'
def main():
    reports=[json.loads((OUT/f'verified/seed_{s}/report.json').read_text()) for s in [2106,2107,2108]]
    static=[json.loads((OUT/f'current_static/seed_{s}/static.json').read_text()) for s in [2206,2207,2208]]
    for r in reports:
        windows=json.loads((OUT/f"verified/seed_{r['seed']}/monitor.json").read_text())
        r['whole_episode_component_compute_s']=r['hot_pipeline_s']+sum(w['latency_ms'] for w in windows)/1000
        r['gates']['episode_component_compute']=r['whole_episode_component_compute_s']<1.
    summary=dict(world_episodes=reports,current_static=static,
        w1_engineering_pass=all(all(r['gates'].values()) for r in reports),
        c4_current_baseline_pass=all(r['pass'] for r in static),
        w6_numerical_engineering_pass=all(r['gates']['window_match'] and r['gates']['window_latency'] for r in reports),
        w6_health_detector_validated=False,default_control_action=False,
        timing_scope='whole_episode_component_compute_s sums all in-memory monitor update durations plus final masked native counterfactual and spectral query; excludes simulator, file I/O, imports, sensor/communication transport and verification batch comparisons',
        caveat='97-99% windows lack excitation; candidate threshold is not validated; raw VARX spectrum is not legacy paired-difference E3 spectrum')
    (OUT/'summary.json').write_text(json.dumps(summary,indent=2))
    names=['teleop_m1.py','causal_world_episode.py','causal_world_view.py','rolling_spectral_monitor.py','run_world_episodes.py','flight_static_acceptance.py','run_current_static.py','summarize_world_model.py']
    dest=OUT/'source';dest.mkdir(exist_ok=True)
    for name in names:shutil.copy2(ROOT/name,dest/name)
    for r in reports:
        for name,sha in r['source_sha256'].items():
            assert hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==sha,(r['seed'],name,'changed since run')
    core=Path(r'C:\Users\Administrator\Downloads\CausalPhi_CVPR\core')
    dependencies=[ROOT/'results/harness_integration_audit/shadow_seed_1106/predictions.npz',ROOT/'results/causal_yaw90_e2/model_contract.json',
        ROOT/'assets/mounted_arl_so101_down_yaw_m90_candidate.usda',Path(r'C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\assets\mounted_arl_so101_down.usd')]
    dependencies+=list(core.glob('module*.py'))
    hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in dependencies}
    previous=json.loads((ROOT/'results/separated_causal_v5/seed_1906/identification.json').read_text())['native_operator']['upstream_sha256']
    assert hashes[str(core/'module5_manipulation.py')]==previous,'Upstream node_clamp changed'
    (OUT/'dependencies.json').write_text(json.dumps(hashes,indent=2))
    (OUT/'acceptance.json').write_text(json.dumps(dict(date='2026-11-06',confirmation='看得清，方向和面板正常',scope='90-degree mount; three plots; health UNVALIDATED/no action visible',health_validated=False),ensure_ascii=False,indent=2),encoding='utf-8')
    manifest={str(p.relative_to(OUT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in OUT.rglob('*') if p.is_file() and p.name!='sha256.json' and p.suffix!='.log'}
    (OUT/'sha256.json').write_text(json.dumps(manifest,indent=2))
    print(json.dumps({k:v for k,v in summary.items() if k not in ['world_episodes','current_static']},indent=2))
    for r in reports:print(r['seed'],r['position']['delta_R2'],r['attitude']['delta_R2'],r['whole_episode_component_compute_s'],r['raw_monitor'])
if __name__=='__main__':main()
