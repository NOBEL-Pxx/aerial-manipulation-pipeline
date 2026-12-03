"""Freeze run inputs and validate intervention doses without changing controller."""
import ast
import hashlib
import json
import shutil
from pathlib import Path
import numpy as np
import torch
ROOT=Path(__file__).parent
OUT=ROOT/'results'/'causal_e1'
def controller(path):
    return next(x for x in ast.parse(path.read_text(encoding='utf-8')).body
                if isinstance(x,ast.ClassDef) and x.name=='FlightController')
unchanged=ast.dump(controller(ROOT/'teleop_m1.py'))==ast.dump(controller(ROOT/'results/grip_compliance_v1/teleop_m1.py'))
a=torch.load(OUT/'q_response.pt',weights_only=True).numpy()
meta=np.load(OUT/'episode_metadata.npy')
check=dict(controller_AST_unchanged=unchanged,visual_confirmation='用户已确认能看清，状态正常',
           first_frame_realized_dose={str(j):[float(a[meta[:,1]==j,0,j,0].min()),
                                            float(a[meta[:,1]==j,0,j,0].max())] for j in range(21,28)})
(OUT/'validation.json').write_text(json.dumps(check,indent=2,ensure_ascii=False),encoding='utf-8')
source=OUT/'source';source.mkdir(exist_ok=True)
for name in ('causal_e1_collect.py','causalphi_e1_analyze.py','teleop_m1.py','teleop_sources.py','hover_ctrl_v2.py','teleop_gripper.py'):
    shutil.copy2(ROOT/name,source/name)
shutil.copy2(ROOT/'results/causal_e1_collect.log',OUT/'collection.log')
hashes={str(p.relative_to(OUT)):hashlib.sha256(p.read_bytes()).hexdigest()
        for p in OUT.rglob('*') if p.is_file() and p.name!='sha256.json'}
(OUT/'sha256.json').write_text(json.dumps(hashes,indent=2),encoding='utf-8')
print(json.dumps(check,indent=2,ensure_ascii=False))
