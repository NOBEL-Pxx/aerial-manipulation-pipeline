from validate_loaded_lift import run, OUT
import concurrent.futures,json

if __name__=='__main__':
    jobs=[('v3',mass,seed) for mass in (.02,.1) for seed in (1107,1108)]
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
        results=list(pool.map(run,jobs))
    (OUT/'repeats.json').write_text(json.dumps(results,indent=2),encoding='utf-8')
