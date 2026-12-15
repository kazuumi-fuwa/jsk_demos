#!/usr/bin/env python3
"""Small deterministic random search; every trial starts a new model and MjData."""
import argparse
import copy
import json
from pathlib import Path
import numpy as np
import yaml
from simulate_cloth import load_config, run


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',required=True); p.add_argument('--trials',type=int,default=3)
    p.add_argument('--output',default='simulation/results/search'); args=p.parse_args()
    if args.trials<1: p.error('--trials must be positive')
    cfg=load_config(args.config); rng=np.random.default_rng(cfg['simulation']['seed'])
    out=Path(args.output); out.mkdir(parents=True,exist_ok=True)
    if (out/'results.json').exists() or (out/'best_config.yaml').exists():
        p.error('Output directory already contains search results; choose a new directory')
    results=[]
    bounds={'far_edge_overhang':(-.05,.1),'pull_height':(.06,.2),'pull_speed':(.06,.16),
            'release_height':(.03,.13),'release_offset':(-.05,.05)}
    for i in range(args.trials):
        trial=copy.deepcopy(cfg)
        if i:
            for key,(lo,hi) in bounds.items(): trial['motion'][key]=float(rng.uniform(lo,hi))
        print(f'Trial {i+1}/{args.trials}',flush=True)
        try:
            metrics=run(trial,headless=True,output=out/f'trial_{i:03}',quiet=True)
            score=metrics['coverage_fraction'] if metrics['completed'] and not metrics['floor_contact'] and not metrics['stretch_warning'] else -1.0
        except (ValueError,RuntimeError) as e:
            metrics={'completed':False,'abnormal':str(e)}; score=-1.0
        results.append({'trial':i,'score':score,'motion':trial['motion'],'metrics':metrics})
        (out/'results.json').write_text(json.dumps(results,indent=2,allow_nan=False)+'\n')
    eligible=[r for r in results if r['score']>=0]
    if eligible:
        best=max(eligible,key=lambda r:(r['score'],-r['metrics']['max_edge_ratio']))
        selected=copy.deepcopy(cfg); selected['motion']=best['motion']
        (out/'best_config.yaml').write_text(yaml.safe_dump(selected,sort_keys=False))
        print(f"Best trial {best['trial']}, coverage {best['score']:.4f}")
    else: print('No completed trial without floor contact or excessive stretch; no best configuration written')
if __name__=='__main__': main()
