"""Reproduce V3 rejection and test corrected planner+filter using logged LiDAR tracks.
The plant evolves closed loop. Perception is a replay from the old trajectory, not live.
No claim of full mission or certified safety.
"""
import json,sys,time
from pathlib import Path
import numpy as np
from full_model import Plant,design,b
from crowd_safety import CrowdFilter
from crowd_world import C
from crowd_planner import waypoint,swept_centers

def run(p):
 ds=[json.loads(l) for l in open(Path(p)/'filter_diagnostics.jsonl')];ds=[d for d in ds if d.get('nominal',{}).get('constraint')=='x_upper:psi2'];ds=[d for d in ds if d['t']>=54.361-1e-6];pl=Plant(True);K,P,rho=design(pl);f=CrowdFilter(pl,K,P,rho,C)
 x=np.array(ds[0]['x']);prev=np.array(ds[0]['prev']);g=np.array([2.4,0,1.5]);initial=x.copy();mins=[];maxes=[];nbackup=0;pos=[];result='HORIZON_COMPLETE';t0=ds[0]['t'];f.target=x[:3].copy()
 for k,d in enumerate(ds[:150]):
  tr=np.array(d['tracks']);p0=x[:3]-b.rot(x[6:10])@pl.com;wp=waypoint(p0,g,swept_centers(tr),C['planner_margin_m']);f.goal=wp+pl.com;nom,di,_=b.nominal('PD',x,f.goal,np.zeros(3),pl,pl.pars,K,None);start=time.perf_counter()
  try:ref,dd,fb=f.choose(x,prev,nom,di,tr,'robust',False,.22)
  except RuntimeError as e:result=str(e);break
  path=f.roll(x,ref,dd);mins.append(float(np.min(f.tube_residuals(path,prev,tr,lower=.22) if fb else f.residuals(path,prev,tr,True,lower=.22))));maxes.append(time.perf_counter()-start);prev=x[:3].copy();x=path[-1];nbackup+=int(fb);pos.append(x[:3].tolist())
  if k%20==0:print(k, np.round(x[:3],3),np.round(wp,3),fb,flush=True)
  if np.linalg.norm(x[:3]-(g+pl.com))<.07 and np.linalg.norm(x[3:6])<.09:result='TARGET_NEAR';break
 return dict(status=result,source='logged perception replay, plant evolves; not live sensor validation',start_t=t0,steps=len(mins),start=initial[:3].tolist(),end=x[:3].tolist(),displacement_m=float(np.linalg.norm(x[:2]-initial[:2])),goal_error_start=float(np.linalg.norm(initial[:3]-g-pl.com)),goal_error_end=float(np.linalg.norm(x[:3]-g-pl.com)),min_checked_residual=min(mins) if mins else None,backup_cycles=nbackup,mean_filter_ms=1000*np.mean(maxes) if maxes else None,max_filter_ms=1000*max(maxes) if maxes else None,positions=pos)
if __name__=='__main__':
 r=run(sys.argv[1]);Path('V4_BOUNDARY_REPLAY.json').write_text(json.dumps(r,indent=2));print(json.dumps({k:v for k,v in r.items() if k!='positions'},indent=2))
