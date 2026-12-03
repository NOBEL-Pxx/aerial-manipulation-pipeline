"""Exercise the actual task guard without importing Isaac or simulating flight."""
import ast,json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
root=Path(__file__).resolve().parent.parent
tree=ast.parse((root/'ego_isaac_pipeline.py').read_text(encoding='utf-8'))
nodes=[n for n in ast.walk(tree) if isinstance(n,ast.If) and
       ast.unparse(n.test)=='last_cmd is not None and (not fresh) and (not runtime[\'manual\']) and (not done)']
assert len(nodes)==1,len(nodes)
code=compile(ast.fix_missing_locations(ast.Module(body=nodes,type_ignores=[])),'actual_timeout_guard','exec')
events=[];stops=[]
scope=dict(last_cmd={'t':1.0},fresh=False,runtime=dict(manual=False),done=False,
    mode={},ctx={'manual_stop':lambda:stops.append(True)},p=np.array([4.,3.,1.3]),
    flight=SimpleNamespace(ref_velocity=np.ones(3)),hold_anchor=np.zeros(3),
    event=lambda *a,**kw:events.append((a,kw)),t=1.5,handoffs=0)
exec(code,scope)
assert scope['runtime']['manual'] and scope['mode']['mode']=='inspection_manual'
assert scope['last_cmd'] is None and np.array_equal(scope['hold_anchor'],[4.,3.,1.3])
assert np.array_equal(scope['flight'].ref_velocity,[0.,0.,0.]) and len(stops)==1
scope['p']=np.array([4.2,3.,1.3]);exec(code,scope)
assert np.array_equal(scope['hold_anchor'],[4.,3.,1.3]) and len(stops)==1
print(json.dumps(dict(passed=True,checks=['capture measured pose on timeout','zero velocity reference',
    'latch manual hold until explicit resume','do not move anchor with drift'],
    scope='pure task-guard logic; not a PhysX network-loss acceptance')))
