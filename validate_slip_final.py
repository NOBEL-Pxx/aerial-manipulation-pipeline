"""Final bounded policy, including safe return on persistent slip at force cap."""
import concurrent.futures,json
import validate_slip_compensation as trial

if __name__=='__main__':
    trial.OUT=trial.ROOT/'results/slip_compensation_final'
    trial.OUT.mkdir(parents=True,exist_ok=True)
    jobs=[(True,mu,seed) for mu in (.1,.05) for seed in (1106,1107,1108)]
    jobs += [(True,mu,1106) for mu in (.2,.8)]
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
        results=list(pool.map(trial.run,jobs))
    (trial.OUT/'results.json').write_text(json.dumps(results,indent=2),encoding='utf-8')
