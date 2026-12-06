import zipfile,json,pandas as pd,numpy as np,matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from pathlib import Path
import sys
z=zipfile.ZipFile(sys.argv[1] if len(sys.argv)>1 else '/mnt/data/warehouse_joined.zip'); root='runs/ACA_WAREHOUSE_LARGE_V2_ABLATION/';out=Path(__file__).parent
G=json.load(z.open(root+'warehouse_geometry.json')); modes=['planner','distance','tightened','full','full_nlp','cov_only','nis_only','aca_no_recovery','aca_no_nlp','aca_dhocbf'];rows=[]; close=[]
nav=['FLY_TO_PICKUP','FLY_TO_PLACE_LOADED','RETURN_HOME']; fig,ax=plt.subplots(figsize=(11,4));fig2,ax2=plt.subplots(figsize=(11,4))
for i,m in enumerate(modes):
 for rep in range(1,4):
  seed=41+rep;p=root+f'SWHL_{m}_r{rep:02d}/mission/';s=json.load(z.open(p+'summary.json'));f=pd.read_csv(z.open(p+'flight.csv'));d=pd.read_csv(z.open(p+'decisions.csv'));n=f[f.phase.isin(nav)];wp=n[['wp_x','wp_y','wp_z']].to_numpy();pos=n[['px','py','pz']].to_numpy();v=np.linalg.norm(pos-wp,axis=1);v=v[np.isfinite(v)];e=s['events'][-1]; payload=np.array(e['payload']); home=np.array(e['base']);row=dict(id=f'A{i}',seed=seed,waypoint_distance_rms_m=np.sqrt(np.mean(v**2)) if len(v) else np.nan,final_payload_xy_error_mm=1000*np.linalg.norm(payload[:2]-G['place']),final_base_xy_error_mm=1000*np.linalg.norm(home[:2]-G['home']),final_phase=s['last_phase'],final_joint=e['joint']);rows.append(row)
  if i==9:
   ax.plot(d.t,d.true_clearance_m,label=f'Seed {seed}');ax2.plot(n.t,np.linalg.norm(n[['px','py','pz']].to_numpy()-n[['goal_x','goal_y','goal_z']].to_numpy(),axis=1),label=f'Seed {seed}');
   for o in G['items']:
    q=np.maximum(np.abs(f[['px','py']].to_numpy()-np.array([o['x'],o['y']]))-np.array([o['width']/2,o['depth']/2]),0);dist=np.linalg.norm(q,axis=1)-.4;ix=np.argmin(dist);close.append(dict(seed=seed,obstacle=o['name'],clearance_xy_m=dist[ix],t=f.t.iloc[ix],phase=f.phase.iloc[ix],px=f.px.iloc[ix],py=f.py.iloc[ix]))
ax.axhline(0,ls='--');ax.set(xlabel='Time (s)',ylabel='Logged true clearance (m)',title='A9: true clearance at completed control decisions');ax.legend();fig.tight_layout();fig.savefig(out/'A9_clearance_time.png',dpi=160);plt.close(fig)
ax2.set(xlabel='Time (s)',ylabel='Distance to phase goal (m)',title='A9: navigation goal distance (three mission legs)');ax2.legend();fig2.tight_layout();fig2.savefig(out/'A9_goal_distance.png',dpi=160);plt.close(fig2)
pd.DataFrame(rows).to_csv(out/'mission_accuracy.csv',index=False);c=pd.DataFrame(close);c.to_csv(out/'A9_obstacle_geometry_clearance.csv',index=False);print(pd.DataFrame(rows).groupby('id').mean(numeric_only=True).round(3));print(c.loc[c.groupby('seed').clearance_xy_m.idxmin()].to_string(index=False))
