#!/usr/bin/env python3
"""Aggregate completed/failed trials and compare Gazebo against frozen V1 Python data."""
import argparse,csv,json,math
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('--root',required=True);p.add_argument('--out',required=True);a=p.parse_args();root=Path(a.root);out=Path(a.out);out.mkdir(parents=True,exist_ok=True)
base=list(csv.DictReader((ROOT/'python_baseline/V1_integrated_summary.csv').open()));entries=[]
paths=sorted(root.rglob('summary.json'))
if root.is_file():raise SystemExit('Specify run folder, not a file')
if not paths:raise SystemExit('No summary.json found; run experiments first')
for path in paths:
    s=json.loads(path.read_text());c=json.loads((path.parent/'config.json').read_text());s['run']=str(path.parent);s['force_duration']=c.get('force_duration',0)
    b=next((v for v in base if v['scene']==s['scene'] and v['controller']==s['controller'] and abs(float(v['margin'])-s['margin'])<1e-8 and (v['forced']=='True')==(s['force_duration']>0) and (s['force_duration']==0 or float(v['duration'])==s['force_duration'])),None) if s['mode']=='backup' else None
    s['python_time_s']=float(b['time_s']) if b else None;s['python_min_clearance_m']=float(b['min_clearance_m']) if b else None;s['delta_time_s']=s['time_s']-s['python_time_s'] if b else None;s['delta_clearance_m']=s['min_clearance_m']-s['python_min_clearance_m'] if b and s['min_clearance_m'] is not None else None
    t=np.genfromtxt(path.parent/'ticks.csv',delimiter=',',names=True);t=np.atleast_1d(t);s['max_prediction_error_m']=float(np.max(t['prediction_error_m'])) if len(t) else None;s['p95_compute_ms']=float(np.percentile(t['time_ms'],95)) if len(t) else None;s['actual_psi2_violations']=int(np.sum(t['psi2_actual']<-1e-8)) if len(t) else 0
    entries.append((s,c,t,path.parent,b))
fields=list(dict.fromkeys(k for s,*_ in entries for k in s))
with (out/'comparison.csv').open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(s for s,*_ in entries)
# Include failed launch/build trials with no summary, rather than silently discarding them.
missing=[str(f) for f in sorted(root.rglob('*.gzserver.log')) if not Path(str(f).removesuffix('.gzserver.log'),'summary.json').is_file()]
(out/'missing_run_summaries.json').write_text(json.dumps(missing,indent=2))
for scene in sorted({s['scene'] for s,*_ in entries}):
    subset=[v for v in entries if v[0]['scene']==scene];meta=subset[0][1]['world_metadata'];obs=np.array(meta['obstacle_centers']).reshape(-1,3)
    groups={}
    for v in subset:
        s=v[0];groups.setdefault((s['margin'],s['force_duration'],s['backend']),[]).append(v)
    for (margin,forced,backend),rows in groups.items():
        fig,ax=plt.subplots(figsize=(8,6));ax.set_aspect('equal');ax.set_xlabel('x [m]');ax.set_ylabel('y [m]');ax.set_title(f'{backend} | {scene} | margin {margin:g} m | interruption {forced:g} s')
        for o in obs:ax.add_patch(Circle(o[:2],.38,alpha=.25,color='tab:red'));ax.add_patch(Circle(o[:2],.7,fill=False,ls='--',lw=.8,color='tab:red'))
        for name,pt in [('Home',meta['home']),('Pickup',[-2.4,0,.35]),('Placement',[2.4,0,.35])]:ax.scatter(*pt[:2],marker='s',c='k');ax.annotate(name,pt[:2],xytext=(4,7),textcoords='offset points')
        for s,c,t,folder,b in rows:
            if len(t):ax.plot(t['x'],t['y'],label=s['controller']+{'nominal':'','hocbf':' + HOCBF','backup':' + HOCBF + Backup LQR'}[s['mode']]+f" ({s['status']})",lw=1.4)
        ax.grid(alpha=.2);ax.legend(fontsize=7,loc='best');fig.tight_layout();fig.savefig(out/f'{backend}_{scene}_m{margin:g}_f{forced:g}_paths.png',dpi=170);plt.close(fig)
for s,c,t,folder,b in entries:
    if not len(t):continue
    tag=folder.name;fig=plt.figure(figsize=(9,6));ax=fig.add_subplot(111,projection='3d');ax.plot(t['x'],t['y'],t['z'],label=s['controller']+' | '+s['mode']);ax.set(xlabel='x [m]',ylabel='y [m]',zlabel='z [m]',title=f"{s['backend']} | {s['scene']} | {s['status']}");ax.legend();fig.tight_layout();fig.savefig(out/f'{tag}_3d.png',dpi=160);plt.close(fig)
    # Individual diagnostics, common time axis and clear labels.
    for key,label in [('clearance','Safety clearance [m]'),('z','Altitude [m]'),('psi2_actual','Actual sampled HOCBF residual [m²]'),('prediction_error_m','Position prediction error [m]'),('time_ms','Computation time [ms]'),('max_motor_command','Maximum motor command [rad/s]')]:
        fig,ax=plt.subplots(figsize=(8,3.6));ax.plot(t['t'],t[key]);ax.set(xlabel='Simulation time [s]',ylabel=label,title=f'{tag} | {s["status"]}');ax.grid(alpha=.25)
        if key in ('clearance','psi2_actual'):ax.axhline(0,c='k',ls='--',lw=.8)
        if key=='time_ms':ax.axhline(100,c='k',ls='--',lw=.8,label='100 ms deadline');ax.legend()
        if key=='max_motor_command':ax.axhline(1000,c='k',ls='--',lw=.8)
        for j in np.where(t['fallback']>0)[0]:ax.axvspan(t['t'][j]-.1,t['t'][j],color='tab:orange',alpha=.10,lw=0)
        fig.tight_layout();fig.savefig(out/f'{tag}_{key}.png',dpi=150);plt.close(fig)
    if b:
        f=ROOT/'python_baseline'/f"{s['scene']}_{s['controller']}_m{s['margin']}_forced{bool(s['force_duration'])}_d{int(s['force_duration'] or 5)}_backup.csv"
        if f.is_file():
            z=np.atleast_1d(np.genfromtxt(f,delimiter=',',names=True));fig,ax=plt.subplots(figsize=(7,5));ax.plot(z['x'],z['y'],'--',label='Frozen Python V1');ax.plot(t['x'],t['y'],label=s['backend']+' port');ax.set(xlabel='x [m]',ylabel='y [m]',title=tag,aspect='equal');ax.grid(alpha=.2);ax.legend();fig.tight_layout();fig.savefig(out/f'{tag}_python_overlay.png',dpi=170);plt.close(fig)
print(f'{len(entries)} trial summaries, {len(missing)} incomplete launches; report {out / "comparison.csv"}')
