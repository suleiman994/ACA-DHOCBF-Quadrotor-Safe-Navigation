#!/usr/bin/env python3
"""Metric denominators explicit; missing/unexercised metrics are null, not zero."""
import csv,json,sys,math
from pathlib import Path
import numpy as np
from collections import defaultdict
root=Path(sys.argv[1]);out=root/'analysis';out.mkdir(exist_ok=True)
def div(a,b):return a/b if b else None
rows=[]
for d in sorted(root.glob('S*_r*')):
    if '.archived_' in d.name or not (d/'runner.json').exists():continue
    meta=json.loads((d/'runner.json').read_text());p=d/'mission/summary.json';s=json.loads(p.read_text()) if p.exists() else {};n=s.get('decisions',0);nc=s.get('completed_decisions',0);valid=not meta.get('infrastructure_failure',True);e=s.get('estimation_rmse') or [None]*5;rr=s.get('recovery_times_s',[]);path=0.;prev=None;f=d/'mission/flight.csv'
    if f.exists():
        for q in csv.DictReader(f.open()):
            v=np.array([float(q[k]) for k in ['base_x','base_y','base_z']]);path+=0 if prev is None else np.linalg.norm(v-prev);prev=v
    ss=d/'mission/decisions.csv';rrs=list(csv.DictReader(ss.open())) if ss.exists() else [];res=lambda key:min([float(r[key]) for r in rrs if r.get(key) not in (None,'')],default=None)
    row=dict(min_true_distance_psi2=res('true_distance_psi2'),min_true_altitude_psi2=res('true_altitude_psi2_min'),min_true_workspace_psi2=res('true_workspace_psi2_min'),min_predicted_residual=res('min_predicted_residual'),trial=d.name,scenario=meta['scenario'],mode=meta['mode'],seed=meta['seed'],valid=int(valid),status=s.get('status','INFRA_FAIL'),error=s.get('error',meta.get('error')),mission_success=int(s.get('status')=='MISSION_COMPLETED_UNCERTIFIED') if valid else None,deadlock=int(s.get('failure_kind')=='deadlock') if valid else None,safety_violation=int(s.get('sampled_violations',0)>0 or s.get('failure_kind')=='physical_contact') if valid else None,min_clearance_m=s.get('minimum_sampled_assumed_clearance_m'),min_obstacle_clearance_m=s.get('minimum_obstacle_clearance_m'),physical_contacts=s.get('physical_collision_count'),loss_of_feasibility=div(s.get('filter_rejections',0),n) if meta['mode']!='planner' else None,recoverable_region_ratio=None,recovery_success_rate=div(s.get('recovery_successes',0),s.get('backup_episodes',0)),terminal_violation_rate=div(s.get('terminal_exits',0),s.get('terminal_transitions',0)),mean_recovery_s=float(np.mean(rr)) if rr else None,intervention_frequency=div(s.get('interventions',0),n),intervention_magnitude=s.get('motor_deviation_integral'),deadline_miss_rate=div(s.get('deadline_misses',0),nc),decisions=n,completed_decisions=nc,backup_cycles=s.get('backup_cycles'),backup_episodes=s.get('backup_episodes'),terminal_transitions=s.get('terminal_transitions'),nominal_rejections=s.get('nominal_rejections'),recovery_rejections=s.get('recovery_rejections'),negative_residuals=s.get('negative_residuals'),duration_s=s.get('duration_s'),path_length_m=float(path) if prev is not None else None,mean_compute_s=s.get('mean_compute_s'),p95_compute_s=s.get('p95_compute_s'),max_compute_s=s.get('max_compute_s'),pos_rmse_m=e[0],vel_rmse_mps=e[1],att_rmse_rad=e[2],rate_rmse_radps=e[3],motor_rmse_radps=e[4],position_bound_exceedances=s.get('estimate_bound_exceedances'),model_position_bound_exceedances=s.get('model_position_bound_exceedances'),nav_measurements=s.get('nav_measurements'),imu_measurements=s.get('imu_measurements'),forced_cycles=s.get('forced_cycles'),injected_cycles=s.get('injected_cycles'))
    rows.append(row)
def write(name,rs):
    if rs:
        with (out/name).open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rs for k in r)));w.writeheader();w.writerows(rs)
write('trials.csv',rows);(out/'trials.json').write_text(json.dumps(rows,indent=2,allow_nan=False));groups=defaultdict(list)
for r in rows:groups[(r['scenario'],r['mode'])].append(r)
agg=[]
for (s,m),rs in sorted(groups.items()):
    v=[r for r in rs if r['valid']];x=dict(scenario=s,mode=m,attempts=len(rs),valid_attempts=len(v),infrastructure_failures=len(rs)-len(v));
    for k in ['mission_success','deadlock','safety_violation','min_clearance_m','min_obstacle_clearance_m','loss_of_feasibility','recovery_success_rate','terminal_violation_rate','mean_recovery_s','intervention_frequency','intervention_magnitude','deadline_miss_rate','duration_s','path_length_m','pos_rmse_m','vel_rmse_mps','att_rmse_rad','mean_compute_s']:
        z=[r[k] for r in v if r[k] is not None];x[k+'_mean']=float(np.mean(z)) if z else None;x[k+'_n']=len(z)
    agg.append(x)
write('comparison.csv',agg)
if agg:
    import matplotlib;matplotlib.use('Agg');import matplotlib.pyplot as plt
    for metric in ['mission_success_mean','safety_violation_mean','min_obstacle_clearance_m_mean','loss_of_feasibility_mean','intervention_frequency_mean','pos_rmse_m_mean','deadline_miss_rate_mean','recovery_success_rate_mean']:
        fig,ax=plt.subplots(figsize=(10,5));sc=sorted(set(r['scenario'] for r in agg));ms=[m for m in ['planner','original','distance','tightened','full','full_nlp','cov_only','nis_only','aca_no_recovery','aca_no_nlp','aca_dhocbf'] if any(r['mode']==m for r in agg)];xx=np.arange(len(sc));width=.8/max(1,len(ms))
        for j,m in enumerate(ms):
            z=[next((r[metric] for r in agg if r['scenario']==s and r['mode']==m),None) for s in sc];ax.bar(xx+(j-(len(ms)-1)/2)*width,[np.nan if q is None else q for q in z],width,label=m)
        ax.set_xticks(xx,sc);ax.set_ylabel(metric.replace('_mean','').replace('_',' '));ax.legend(fontsize=8);ax.grid(axis='y',alpha=.25);fig.tight_layout();fig.savefig(out/(metric+'.png'),dpi=160);plt.close(fig)
print('Results:',out)
