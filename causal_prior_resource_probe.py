"""Resource-only probe: existing ACT checkpoint plus untrained flow refiner.

Random tensors below test shape, latency and memory, NOT task success or model
quality. No video teacher, no pretrained causal/action fusion claim.
"""
from pathlib import Path
import json,time,platform
import numpy as np
import torch
from torch import nn
from safetensors.torch import load_file
from lerobot.policies.act.configuration_act import ACTConfig
from lerobot.policies.act.modeling_act import ACTPolicy

ROOT=Path(__file__).resolve().parent
CKPT=Path(r'C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\ckpt_act_mounted8')
OUT=ROOT/'results/causal_prior_feasibility'

class OneStepRefiner(nn.Module):
    def __init__(self):
        super().__init__()
        self.action=nn.Linear(8,256)
        self.context=nn.Linear(31+28+1,256)
        self.position=nn.Parameter(torch.zeros(1,51,256))
        layer=nn.TransformerEncoderLayer(256,4,1024,dropout=0.,batch_first=True)
        self.blocks=nn.TransformerEncoder(layer,4,enable_nested_tensor=False)
        self.output=nn.Linear(256,8)

    def forward(self,x,observation,causal_summary,t):
        context=self.context(torch.cat((observation,causal_summary,t),dim=-1))[:,None]
        tokens=torch.cat((context,self.action(x)),dim=1)+self.position
        return self.output(self.blocks(tokens)[:,1:])

def timed(fn,repeats=60):
    for _ in range(10):fn()
    torch.cuda.synchronize();ms=[]
    for _ in range(repeats):
        start=time.perf_counter();fn();torch.cuda.synchronize();ms.append((time.perf_counter()-start)*1000)
    return dict(median_ms=float(np.median(ms)),p95_ms=float(np.percentile(ms,95)))

def main():
    torch.manual_seed(1106);torch.set_num_threads(2)
    OUT.mkdir(parents=True,exist_ok=True)
    cfg=ACTConfig.from_pretrained(str(CKPT));cfg.device='cuda'
    policy=ACTPolicy(cfg)
    policy.load_state_dict(load_file(str(CKPT/'model.safetensors')),strict=True)
    policy=policy.cuda().eval()
    refiner=OneStepRefiner().cuda().eval()
    obs=torch.randn(1,31,device='cuda');summary=torch.randn(1,28,device='cuda')
    x=torch.randn(1,50,8,device='cuda');t=torch.zeros(1,1,device='cuda')
    with torch.inference_mode():
        batch1={'observation.environment_state':obs,'observation.state':obs[:,3:]}
        act_time=timed(lambda:policy.predict_action_chunk(batch1))
        ref_time=timed(lambda:refiner(x,obs,summary,t))
        def combined():
            prior=policy.predict_action_chunk(batch1)
            z=.5*prior+.5*x
            return z+refiner(z,obs,summary,t)
        combined_time=timed(combined)
    refiner.train();opt=torch.optim.AdamW(refiner.parameters(),lr=1e-4)
    batch=16
    obs=torch.randn(batch,31,device='cuda');summary=torch.randn(batch,28,device='cuda')
    prior=torch.randn(batch,50,8,device='cuda');expert=torch.randn_like(prior)
    # Structured-source flow: z=.5*prior+.5*noise; x_t=(1-t)z+t*expert.
    # This defines our proposed small prototype, not an exact OSWAM reproduction.
    def step():
        z=.5*prior+.5*torch.randn_like(prior);t=torch.rand(batch,1,device='cuda')
        x=(1-t[:,:,None])*z+t[:,:,None]*expert
        prediction=refiner(x,obs,summary,t)
        loss=(prediction-(expert-z)).square().mean()
        opt.zero_grad(set_to_none=True);loss.backward();opt.step()
        return loss
    for _ in range(5):step()
    torch.cuda.synchronize();torch.cuda.reset_peak_memory_stats();start=time.perf_counter()
    for _ in range(40):loss=step()
    torch.cuda.synchronize();elapsed=time.perf_counter()-start
    result=dict(scope='resource/shape probe on random tensors; NOT control or learning-quality evidence',
        gpu=torch.cuda.get_device_name(),gpu_total_GiB=torch.cuda.get_device_properties(0).total_memory/2**30,
        torch=torch.__version__,python=platform.python_version(),precision='float32',batch=batch,horizon=50,
        checkpoint=str(CKPT),act_parameters=sum(p.numel() for p in policy.parameters()),
        refiner_parameters=sum(p.numel() for p in refiner.parameters()),
        act_inference=act_time,untrained_refiner_inference=ref_time,combined_inference=combined_time,
        refiner_training_step_ms=elapsed/40*1000,training_peak_allocated_GiB=torch.cuda.max_memory_allocated()/2**30,
        training_peak_reserved_GiB=torch.cuda.max_memory_reserved()/2**30,
        estimated_10000_step_compute_hours=elapsed/40*10000/3600,
        includes_simultaneous_isaac_rendering=True,teacher='none',trained_control_policy=False)
    (OUT/'resource_probe.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps(result,indent=2))

if __name__=='__main__':main()
