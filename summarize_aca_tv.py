#!/usr/bin/env python3
"""Window-specific descriptive results; missing values remain empty. All clocks are Gazebo seconds."""
import csv,json,sys,math
from pathlib import Path
from collections import defaultdict
import numpy as np
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
ROOT=Path(__file__).resolve().parent;sys.path.insert(0,str(ROOT/'scripts'))
from estimated_scenarios import scene,distance
from estimated_tv_state import START_S,END_S,position_noise
MODES={'full_nlp':'A4','cov_only':'A5','nis_only':'A6','aca_dhocbf':'A9'}
NAV={'FLY_TO_PICKUP','FLY_TO_PLACE_LOADED','RETURN_HOME'}
root=Path(sys.argv[1]); out=root/'tv_analysis';out.mkdir(parents=True,exist_ok=True)
def jread(p):return json.loads(p.read_text())
def lines(p):
    if p.exists():
        with p.open() as f:return [json.loads(x) for x in f if x.strip()]
    return []
def csvrows(p):
    if p.exists():
        with p.open() as f:return list(csv.DictReader(f))
    return []
def val(x):
    try:y=float(x);return y if np.isfinite(y) else None
    except (ValueError,TypeError):return None
def nums(rs,k):return [v for x in rs if (v:=val(x.get(k))) is not None]
def stat(z,f=np.mean):return float(f(z)) if len(z) else None
def frac(a,b):return a/b if b else None
def write(name,rs):
    if rs:
        with (out/name).open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rs for k in r)));w.writeheader();w.writerows(rs)
def timewin(t):return 'pre' if t<START_S else ('degraded' if t<END_S else 'post')
def selected(rows,win,horiz=False):return [r for r in rows if (win=='all' or timewin(float(r['t']))==win) and (not horiz or r.get('phase') in NAV)]
def decorate(r,s,meta):return dict(id=MODES[meta['mode']],mode=meta['mode'],seed=meta['seed'],profile=meta.get('noise_profile','unlabelled'),valid=int(not meta.get('infrastructure_failure',True)),status=s.get('status'),**r)
trials=[];windows=[];navstats=[];plot_data=[];decision_trace=[]
for d in sorted(root.glob('S0_*_r*')):
    if '.archived_' in d.name or not (d/'runner.json').is_file():continue
    meta=jread(d/'runner.json');mode=meta['mode']; m=d/'mission'
    if mode not in MODES or not (m/'summary.json').is_file():continue
    s=jread(m/'summary.json');fixed=mode=='full_nlp';cal=s.get('startup_calibration') or {};ct=cal.get('t');est=csvrows(m/'estimation.csv');flight=csvrows(m/'flight.csv');dec=csvrows(m/'decisions.csv');di=lines(m/'decision_inputs.jsonl');raw=[r for r in lines(m/'raw_sensor_trace.jsonl') if r.get('type')=='nav' and ct is not None and float(r['t'])>ct];samples=lines(m/'aca_samples.jsonl') if not fixed else [dict(t=float(r['t']),phase=r['phase'],actual_error_m=float(r['pos_error_m']),radius_m=.015,exceeded=float(r['pos_error_m'])>.015) for r in est if ct is not None and float(r['t'])>ct]
    if meta.get('noise_profile') in ('known','unknown'):
        for r in raw:
            expected=position_noise(float(r['t']),meta['noise_profile'])
            if (r.get('position_sigma_injected_m'),r.get('position_sigma_assumed_m'))!=expected:
                raise ValueError('Noise schedule mismatch: '+d.name)
    for r in di:
        a=r.get('aca');r['radius_m']=.015 if fixed else (a or {}).get('current',{}).get('radius_m');r['beta']=(a or {}).get('current',{}).get('beta');r['anis']=(a or {}).get('current',{}).get('anis');r['sigma_max_m']=(a or {}).get('current',{}).get('sigma_max_m');r['future_m']=.04 if fixed else (a or {}).get('future_m');prev=.015 if fixed else (a or {}).get('previous',{}).get('radius_m');r['tightening_m']=r['future_m']+.30*r['radius_m']+.0225*prev if all(x is not None for x in (r['future_m'],r['radius_m'],prev)) else None
        decision_trace.append(decorate({k:r.get(k) for k in ('t','phase','radius_m','beta','anis','sigma_max_m','future_m','tightening_m','nominal_ok')},s,meta))
    # Pair only logged completed/failure decisions by timestamp. Do not fill incomplete decisions with zero.
    path=np.array([[float(r[k]) for k in ('px','py','pz')] for r in flight]).reshape(-1,3)
    sc=scene('S0');ob=distance(path[:,:2],sc['obstacles'])-.4 if len(path) else np.array([])
    for r,c in zip(flight,ob):r['obstacle_clearance_m']=float(c)
    for win in ('all','pre','degraded','post'):
        for horiz in (False,True):
            a=selected(samples,win,horiz);b=selected(di,win,horiz);c=selected(dec,win,horiz);f=selected(flight,win,horiz);errors=nums(a,'actual_error_m');radii=nums(a,'radius_m');ex=[float(r['actual_error_m'])-float(r['radius_m']) for r in a];computes=nums(c,'compute_s');nom=nums(b,'nominal_ok');pred=nums(c,'min_predicted_residual');actual=nums(c,'true_distance_psi2')
            windows.append(decorate(dict(window=win,scope='horizontal' if horiz else 'all_phases',sample_count=len(a),decision_count=len(b),decision_rows=len(c),completed_decision_rows=len(pred),coverage=frac(sum(v<=0 for v in ex),len(ex)),exceedances=sum(v>0 for v in ex) if ex else None,max_exceedance_m=max(0,max(ex)) if ex else None,position_rmse_m=stat(np.square(errors),lambda z:np.sqrt(np.mean(z))),max_position_error_m=stat(errors,np.max),mean_sample_radius_m=stat(radii),max_sample_radius_m=stat(radii,np.max),mean_decision_radius_m=stat(nums(b,'radius_m')),max_decision_radius_m=stat(nums(b,'radius_m'),np.max),mean_beta=stat(nums(b,'beta')),mean_anis=stat(nums(b,'anis')),mean_tightening_m=stat(nums(b,'tightening_m')),min_predicted_residual=stat(pred,np.min),min_actual_obstacle_psi2=stat(actual,np.min),nominal_rejections=sum(v==0 for v in nom) if nom else None,nominal_rejection_rate=frac(sum(v==0 for v in nom),len(nom)),recovery_rejections_logged=sum(nums(c,'recovery_rejections')) if nums(c,'recovery_rejections') else None,filter_failures_logged=sum(bool(r.get('error')) for r in c) if c else None,backup_cycles_logged=sum(nums(c,'backup')) if nums(c,'backup') else None,interventions_logged=sum(nums(c,'intervention')) if nums(c,'intervention') else None,mean_recovery_horizon_s=stat([.1*v for v in nums(c,'recovery_horizon')]),min_obstacle_clearance_m=stat(nums(f,'obstacle_clearance_m'),np.min),min_overall_clearance_m=stat(nums(f,'sampled_clearance_m'),np.min),negative_sampled_clearance_count=sum(v<0 for v in nums(f,'sampled_clearance_m')) if f else None,max_prediction_error_m=stat(nums(c,'prediction_pos_error_m'),np.max),mean_compute_ms=stat([1000*v for v in computes]),p95_compute_ms=stat([1000*v for v in computes],lambda z:np.quantile(z,.95)),deadline_misses_logged=sum(v>.1 for v in computes) if computes else None),s,meta))
        r=selected(raw,win);inj=nums(r,'position_sigma_injected_m');ass=nums(r,'position_sigma_assumed_m');noise=[x['added_noise'][:3] for x in r if 'added_noise' in x];std=np.std(noise,axis=0,ddof=1) if len(noise)>1 else [None]*3
        navstats.append(decorate(dict(window=win,nav_samples=len(r),mean_nis=stat(nums(r,'nis')),mean_injected_sigma_m=stat(inj),mean_assumed_sigma_m=stat(ass),actual_added_noise_std_x_m=std[0],actual_added_noise_std_y_m=std[1],actual_added_noise_std_z_m=std[2]),s,meta))
    trials.append(decorate(dict(success=int(s.get('status')=='MISSION_COMPLETED_UNCERTIFIED'),duration_s=s.get('duration_s'),path_length_m=float(np.linalg.norm(np.diff(path,axis=0),axis=1).sum()) if len(path) else None,min_obstacle_clearance_m=s.get('minimum_obstacle_clearance_m'),sampled_violations=s.get('sampled_violations'),physical_contacts=s.get('physical_collision_count'),decisions=s.get('decisions'),completed_decisions=s.get('completed_decisions'),recovery_rejections=s.get('recovery_rejections'),filter_failures=s.get('filter_rejections'),backup_cycles=s.get('backup_cycles'),nlp_attempts=s.get('nlp_attempts'),nlp_accepted=s.get('nlp_accepted'),deadline_misses=s.get('deadline_misses'),mean_compute_s=s.get('mean_compute_s'),max_compute_s=s.get('max_compute_s'),error=s.get('error')),s,meta))
    plot_data.append((meta,samples,di,raw,path,flight))
write('trial_metrics.csv',trials);write('window_metrics.csv',windows);write('noise_verification.csv',navstats);write('decision_allowances.csv',decision_trace)
agg=[]
for key in sorted({(r['id'],r['window'],r['scope']) for r in windows}):
    rs=[r for r in windows if (r['id'],r['window'],r['scope'])==key and r['valid']];a=dict(id=key[0],window=key[1],scope=key[2],valid_trials=len(rs))
    for k in ('coverage','position_rmse_m','mean_sample_radius_m','max_sample_radius_m','mean_decision_radius_m','mean_tightening_m','mean_anis','min_obstacle_clearance_m','min_predicted_residual','nominal_rejections','recovery_rejections_logged','filter_failures_logged','backup_cycles_logged','mean_compute_ms'):
        z=nums(rs,k);a[k+'_mean']=stat(z);a[k+'_sd']=stat(z,lambda v:np.std(v,ddof=1)) if len(z)>1 else None;a[k+'_n']=len(z)
    agg.append(a)
write('window_aggregate.csv',agg)
# Individual time traces are not interpolated across failures; plots show observed portions only.
for meta,a,b,raw,path,flight in plot_data:
    label=f"{MODES[meta['mode']]}_seed{meta['seed']}"
    for name,series,ylabel in [('bounds',[(a,'actual_error_m','Actual error'),(a,'radius_m','Applied allowance')],'Position error / radius (m)'),('nis',[(raw,'nis','NIS'),(b,'anis','Rolling NIS (adaptive modes)')],'NIS'),('tightening',[(b,'tightening_m','DHOCBF tightening')],'Tightening (m)'),('clearance',[(flight,'obstacle_clearance_m','True obstacle clearance')],'Clearance (m)'),('adaptive',[(b,'beta','Applied beta')],'Adaptive factor')]:
        fig,ax=plt.subplots(figsize=(9,3.5));has=False
        for rs,k,l in series:
            z=[(float(r['t']),v) for r in rs if (v:=val(r.get(k))) is not None]
            if z:ax.plot(*np.array(z).T,label=l,lw=1);has=True
        if has:
            ax.axvspan(START_S,END_S,alpha=.13,label='High-noise interval');ax.set(xlabel='Gazebo time (s)',ylabel=ylabel,title=label);ax.legend();ax.grid(alpha=.2);fig.tight_layout();fig.savefig(out/f'{label}_{name}.png',dpi=160)
        plt.close(fig)
    if len(path):
        fig,ax=plt.subplots(figsize=(7,6));sc=scene('S0')
        for _,x,y,r,_ in sc['obstacles']:ax.add_patch(Circle((x,y),r,alpha=.35));ax.add_patch(Circle((x,y),r+.4,fill=False,ls=':',alpha=.45))
        ax.plot(path[:,0],path[:,1],label='True COM',lw=1.4);t=np.array([float(r['t']) for r in flight]);mask=(t>=START_S)&(t<END_S);ax.plot(np.where(mask,path[:,0],np.nan),np.where(mask,path[:,1],np.nan),label='High-noise interval',lw=2);ax.scatter(*path[0,:2],marker='o',label='Start');ax.scatter(*path[-1,:2],marker='x',label='End');ax.set(xlim=(-5,5),ylim=(-4.5,4.5),xlabel='x (m)',ylabel='y (m)',title=label,aspect='equal');ax.legend();fig.tight_layout();fig.savefig(out/f'{label}_trajectory.png',dpi=160);plt.close(fig)
for mode,id_ in MODES.items():
    group=[(meta,path) for meta,a,b,raw,path,flight in plot_data if meta['mode']==mode and len(path)]
    if not group:continue
    fig=plt.figure(figsize=(8,6));ax=fig.add_subplot(111,projection='3d')
    for meta,path in group:ax.plot(*path.T,label=f"seed {meta['seed']}",lw=1.1)
    ax.set(xlabel='x (m)',ylabel='y (m)',zlabel='z (m)',title=f'{id_} — True COM trajectories');ax.legend();fig.tight_layout();fig.savefig(out/f'{id_}_3D_trajectories.png',dpi=160);plt.close(fig)
print('TV results:',out,'trials:',len(trials))
