"""Run frozen aircraft implementation with a separate planning-only task hook."""
import argparse,ast,hashlib,json,os,sys,shutil
from pathlib import Path
ROOT=Path(__file__).resolve().parent.parent
parser=argparse.ArgumentParser();parser.add_argument('--out',required=True)
parser.add_argument('--host',required=True);parser.add_argument('--mission',choices=['roundtrip','inspection','campus'],default='roundtrip')
parser.add_argument('--headless',action='store_true');parser.add_argument('--hold',default='900')
parser.add_argument('--scripted-handoff',action='store_true')
parser.add_argument('--keyboard-checkpoint',action='store_true')
args=parser.parse_args();out=ROOT/'results'/args.out;out.mkdir(exist_ok=True)
os.environ.update(EGO_HOST=args.host,EGO_MISSION=args.mission,EGO_SCRIPTED_HANDOFF=str(int(args.scripted_handoff)),
                  EGO_KEYBOARD_CHECKPOINT=str(int(args.keyboard_checkpoint)))
source=ROOT/'results/braking_boundary_20261120/source';entry=source/'teleop_m1.py'
archive=out/'source';archive.mkdir(exist_ok=False)
for p in source.glob('*.py'):shutil.copy2(p,archive/p.name)
for p in [ROOT/'ego_isaac_pipeline.py',ROOT/'contact_envelope_diagnostics.py',
          ROOT/'collision_probe.py',ROOT/'r3_collision_inject_20261115/ego_ros_udp_bridge.py',
          ROOT/'r3_collision_inject_20261115/ego_isaac.launch',Path(__file__).resolve()]:
    shutil.copy2(p,archive/p.name)
text=entry.read_text(encoding='utf-8')
site=None
if args.mission=='campus':
    site_path=ROOT/'results/ego_campus_preflight_20261203/selected_site.json'
    site=json.loads(site_path.read_text(encoding='utf-8'))
    os.environ['EGO_SITE_JSON']=str(site_path)
    spawn='init_state=ArticulationCfg.InitialStateCfg(pos=(0.0, 0.0, HOVER_Z))'
    assert text.count(spawn)==1
    text=text.replace(spawn,'init_state=ArticulationCfg.InitialStateCfg(pos='+repr(tuple(site['home']))+')')
    hook='        flight = FlightController(follower)'
    assert text.count(hook)==1
    text=text.replace(hook,hook+'\n        flight.ref[:2] = '+repr(site['home'][:2]))
old='        if ARGS.inspection:\n            request_inspection()\n            run_inspection()'
new='        if ARGS.inspection:\n            from ego_isaac_pipeline import run as ego_run\n            ego_run(dict(locals(), DT=DT, APP=APP, ARGS=ARGS, log=log))'
assert text.count(old)==1
original=ast.parse(text);modified=ast.parse(text.replace(old,new))
def ctrl(t):return ast.dump(next(n for n in t.body if isinstance(n,ast.ClassDef) and n.name=='FlightController'))
assert ctrl(original)==ctrl(modified)
(out/'provenance.json').write_text(json.dumps(dict(frozen_entry_sha256=hashlib.sha256(entry.read_bytes()).hexdigest(),
    controller_ast_identical=True,planner_commit='92fe9f7227b2da819133eb8e0e8c7fc000f6ae20',
    integration_sources={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [
        ROOT/'ego_isaac_pipeline.py',ROOT/'r3_collision_inject_20261115/ego_ros_udp_bridge.py',
        ROOT/'external/ego_planner_swarm_20261203/src/planner/plan_manage/src/ego_replan_fsm.cpp',
        ROOT/'external/ego_planner_swarm_20261203/src/planner/plan_env/src/grid_map.cpp',
        ROOT/'external/ego_planner_swarm_20261203/src/planner/plan_env/include/plan_env/grid_map.h']},
    schema='ego_isaac_reference_v1',mission=args.mission,scripted_handoff=args.scripted_handoff),indent=2))
(out/'empty_scene.usda').write_text('#usda 1.0\n(defaultPrim = "Campus"\n upAxis = "Z"\n metersPerUnit = 1)\ndef Xform "Campus" {}\n')
sys.path.insert(0,str(archive));sys.path.insert(1,str(ROOT))
sys.argv=[str(ROOT/'teleop_m1.py'),'--inspection',str(out),'--campus-usd',site['campus'] if site else str(out/'empty_scene.usda'),
    '--follower-asset',str(ROOT/'assets/mounted_arl_so101_down_yaw_m90_candidate.usda'),
    '--manual-flight','--hold',args.hold,'--playback-rate','1',
    '--tool-tracking','geometry_velocity']
if args.headless:sys.argv.append('--headless')
exec(compile(text.replace(old,new),str(ROOT/'teleop_m1.py'),'exec'),{'__name__':'__main__','__file__':str(ROOT/'teleop_m1.py')})
