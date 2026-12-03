from pathlib import Path
import argparse,json,hashlib,numpy as np
def main(root):
    protocol=json.loads((root/'protocol.json').read_text());rows=[]
    for split,seeds in protocol['splits'].items():
        for seed in seeds:
            p=root/split/f'seed_{seed}';schema=json.loads((p/'schema.json').read_text());z=np.load(p/'corpus.npz')
            entry=dict(split=split,seed=seed,null=schema['null_repeat_max'],source_match=all(hashlib.sha256(Path(n).read_bytes()).hexdigest()==s for n,s in schema['source_sha256'].items()))
            expected_onset=np.ceil(schema['onset_s']*60-1e-10)/60;gain_errors=[];clock=[];initial=[];inputs=[];nominal_features=[]
            for case,gain in [('normal',1.),('repeat',1.),('gain080',.8),('gain060',.6)]:
                pre=z[case+'_pre'];post=z[case+'_post'];u=z[case+'_input'];act=z[case+'_actuation'];n=len(pre)
                expected=act[:,:4].copy();mask=np.arange(n)/60>=expected_onset;expected[mask,schema['motor']]*=gain
                gain_errors.append(float(abs(expected-act[:,4:8]).max()))
                clock.append(float(abs(pre[1:]-post[:-1]).max()));initial.append(float(abs(pre[0]-z['normal_pre'][0]).max()))
                inputs.append(float(abs(u-z['normal_input'][:n]).max()));nominal_features.append(float(abs(z[case+'_features'][:,22:26]-act[:,:4]).max()))
            entry.update(efficacy_label_error=max(gain_errors),clock_max=max(clock),initial_max=max(initial),matched_plan_max=max(inputs),nominal_feature_error=max(nominal_features),actual_onset_s=float(expected_onset))
            assert entry['source_match'] and max(entry[k] for k in ['null','efficacy_label_error','clock_max','initial_max','matched_plan_max','nominal_feature_error'])<1e-6,entry
            rows.append(entry)
    (root/'integrity.json').write_text(json.dumps(dict(all_pass=True,checks=rows),indent=2));print('Integrity PASS:',len(rows),'seed configurations')
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('root',type=Path);main(p.parse_args().root)
