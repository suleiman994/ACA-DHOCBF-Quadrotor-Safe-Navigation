#!/usr/bin/env python3
"""Paired offline audit of logged encountered states, NOT a volume/viability certificate."""
import argparse,json,csv,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parent;sys.path.insert(0,str(ROOT/'scripts'))
from estimated_filter import Filter
from estimated_geometry import SurfaceMap
from full_model import Plant,design
from static_world import CONTROL
p=argparse.ArgumentParser();p.add_argument('runs');p.add_argument('--stride',type=int,default=20);a=p.parse_args();root=Path(a.runs);out=root/'analysis';out.mkdir(exist_ok=True);c=dict(CONTROL,est_position_bound_m=.015,map_error_assumption_m=.045);models={}
for loaded in (False,True):pl=Plant(loaded);models[loaded]=(pl,*design(pl))
rows=[]
for trial in sorted(root.glob('S*_r*')):
    if '.archived_' in trial.name or not (trial/'runner.json').exists():continue
    meta=json.loads((trial/'runner.json').read_text());f=trial/'mission/decision_inputs.jsonl'
    if meta.get('infrastructure_failure',True) or not f.exists():continue
    for j,l in enumerate(f.open()):
        if j%max(1,a.stride):continue
        d=json.loads(l)
        if not d.get('history_valid') or d['phase'] not in ('FLY_TO_PICKUP','FLY_TO_PLACE_LOADED','RETURN_HOME'):continue
        m=SurfaceMap();m.add(np.load(trial/'mission/maps'/f"map_{d['map_version']:05d}.npz")['points']);x=np.array(d['x']);prev=np.array(d['prev']);nom=np.array(d['nominal']);tr=np.empty((0,13));result={}
        for mode in ('distance','tightened','full'):
            sf=Filter(*models[d['loaded']],c,mode);sf.map=m
            try:sf.choose(x,prev,nom,d['nominal_direct'],tr,mode,False,.22);result[mode]=1
            except RuntimeError:result[mode]=0
        rows.append(dict(trial=trial.name,scenario=d.get('scenario',meta['scenario']),source_mode=meta['mode'],t=d['t'],phase=d['phase'],map_version=d['map_version'],**result))
        print('AUDIT',trial.name,d['t'],result,flush=True)
if rows:
    with (out/'encountered_recoverability.csv').open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    print('Paired encountered-state candidate-found ratios:',{k:sum(r[k] for r in rows)/len(rows) for k in ('distance','tightened','full')})
else:print('No valid sampled navigation states')
