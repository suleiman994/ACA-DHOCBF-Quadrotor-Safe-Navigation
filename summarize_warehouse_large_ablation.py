#!/usr/bin/env python3
"""Descriptive warehouse ablation. Missing or disabled quantities are not zero."""
import csv,json,sys
from pathlib import Path
import numpy as np
MODES=['planner','distance','tightened','full','full_nlp','cov_only','nis_only','aca_no_recovery','aca_no_nlp','aca_dhocbf']
REC=set(MODES[3:7]+MODES[8:]); NLP={'full_nlp','cov_only','nis_only','aca_dhocbf'}
FIX={'tightened','full','full_nlp'}
root=Path(sys.argv[1]); out=root/'analysis';out.mkdir(exist_ok=True)
def read(p):return json.loads(p.read_text())
def ratio(x,n):return x/n if n else None
rows=[]
for d in sorted(root.glob('SWHL_*_r*')):
    if '.archived_' in d.name or not (d/'runner.json').exists():continue
    m=read(d/'runner.json');mode=m['mode'];p=d/'mission/summary.json';s=read(p) if p.exists() else {};valid=not m.get('infrastructure_failure',True);n=s.get('decisions',0);nc=s.get('completed_decisions',0);a=s.get('aca',{});fixed=mode in FIX;radius=a.get('decision_radius_m') or {};nerr=s.get('post_calibration_samples',0) if fixed else a.get('samples',0);ex=s.get('post_calibration_bound_exceedances') if fixed else a.get('sample_exceedances');f=d/'mission/decisions.csv';ds=list(csv.DictReader(f.open())) if f.exists() else []
    def minimum(key):return min((float(x[key]) for x in ds if x.get(key) not in ('',None)),default=None)
    rows.append(dict(id='A'+str(MODES.index(mode)),mode=mode,seed=m['seed'],valid=int(valid),status=s.get('status','INFRA_FAIL'),success=int(s.get('status')=='MISSION_COMPLETED_UNCERTIFIED') if valid else None,error=s.get('error',m.get('error')),duration_s=s.get('duration_s'),obstacle_clearance_m=s.get('minimum_obstacle_clearance_m'),overall_clearance_m=s.get('minimum_sampled_assumed_clearance_m'),sampled_violations=s.get('sampled_violations'),physical_contacts=s.get('physical_collision_count'),decisions=n,completed_decisions=nc,position_rmse_m=(s.get('post_calibration_rmse') or [None])[0],radius_mean_m=.015 if fixed and n else radius.get('mean'),radius_max_m=.015 if fixed and n else radius.get('max'),bound_samples=nerr if nerr else None,bound_exceedances=ex,coverage=1-ex/nerr if nerr and ex is not None else None,min_predicted_residual=minimum('min_predicted_residual'),min_true_distance_psi2=minimum('true_distance_psi2'),nominal_rejections=s.get('nominal_rejections') if mode!='planner' else None,filter_failures=s.get('filter_rejections') if mode!='planner' else None,intervention_rate=ratio(s.get('interventions',0),n) if mode!='planner' else None,recovery_rejections=s.get('recovery_rejections') if mode in REC else None,recovery_rejections_per_decision=ratio(s.get('recovery_rejections',0),n) if mode in REC else None,backup_cycles=s.get('backup_cycles') if mode in REC else None,nlp_attempts=s.get('nlp_attempts') if mode in NLP else None,nlp_accepted=s.get('nlp_accepted') if mode in NLP else None,nlp_solver_successes=s.get('nlp_successes') if mode in NLP else None,mean_compute_ms=1000*s['mean_compute_s'] if s.get('mean_compute_s') is not None else None,deadline_miss_rate=ratio(s.get('deadline_misses',0),nc)))
def write(name,rs):
    if rs:
        with (out/name).open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(rs[0]));w.writeheader();w.writerows(rs)
write('ACA_ABLATION_TRIALS.csv',rows)
metrics=['success','duration_s','obstacle_clearance_m','sampled_violations','radius_mean_m','coverage','min_predicted_residual','filter_failures','intervention_rate','recovery_rejections','recovery_rejections_per_decision','backup_cycles','nlp_attempts','nlp_accepted','mean_compute_ms','deadline_miss_rate']
agg=[]
for i,mode in enumerate(MODES):
    v=[r for r in rows if r['mode']==mode and r['valid']];a=dict(id='A'+str(i),mode=mode,valid_trials=len(v))
    for k in metrics:
        z=[r[k] for r in v if r[k] is not None];a[k+'_mean']=float(np.mean(z)) if z else None;a[k+'_sd']=float(np.std(z,ddof=1)) if len(z)>1 else None;a[k+'_n']=len(z)
    agg.append(a)
write('ACA_ABLATION_AGGREGATE.csv',agg)
pairs=[]
for i,j in [(0,1),(1,2),(2,3),(3,4),(4,5),(4,6),(5,9),(6,9),(7,8),(8,9),(4,9)]:
    x={r['seed']:r for r in rows if r['id']=='A'+str(i) and r['valid']};y={r['seed']:r for r in rows if r['id']=='A'+str(j) and r['valid']}
    for seed in sorted(x.keys()&y.keys()):
        for k in metrics:
            a,b=x[seed][k],y[seed][k];pairs.append(dict(baseline='A'+str(i),comparison='A'+str(j),seed=seed,metric=k,baseline_value=a,comparison_value=b,delta=b-a if a is not None and b is not None else None))
write('ACA_ABLATION_PAIRED.csv',pairs)
if rows:
    import matplotlib;matplotlib.use('Agg');import matplotlib.pyplot as plt
    for k in metrics:
        fig,ax=plt.subplots(figsize=(9,4));z=[r[k+'_mean'] for r in agg];ax.bar([r['id'] for r in agg],[np.nan if v is None else v for v in z]);ax.set_ylabel(k);ax.grid(axis='y',alpha=.25);fig.tight_layout();fig.savefig(out/('ACA_'+k+'.png'),dpi=150);plt.close(fig)
print('Ablation results:',out)
