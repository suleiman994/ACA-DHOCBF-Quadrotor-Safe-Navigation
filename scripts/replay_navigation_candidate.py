"""Closed-loop rigid-plant test with synthetic raycasts and actual perception/tracking code.
No Gazebo, no grasp/contact physics, no certificate. World truth is used only by ray generator/evaluator.
"""
import sys,json,time,threading
from pathlib import Path
from types import SimpleNamespace as S
import numpy as np
from scipy.spatial.transform import Rotation
from full_model import Plant,design,b,R
from crowd_world import C,centers
from crowd_perception import ScanTracker
from crowd_safety import CrowdFilter
from crowd_launch import launch_preview,launch_check
from crowd_timeplan import TimePlanner

def run():
 pl=Plant(False);K,P,rho=design(pl);f=CrowdFilter(pl,K,P,rho,C)
 origin=np.array([-3.5,-1.5,.582]);quat=np.array([0.,0.,0.,1.]);tr=ScanTracker.__new__(ScanTracker);tr.pose_at=lambda stamp:(origin,quat);tr.c=C;tr.lock=threading.Lock();tr.scan=None;tr.tracks=[];tr.next_id=0;tr.last=-1;tr.last_stats={}
 n,v=720,32;a=np.linspace(-np.pi,np.pi,n);e=np.linspace(-.45,.45,v);aa,ee=np.meshgrid(a,e);local=np.c_[np.cos(ee.ravel())*np.cos(aa.ravel()),np.cos(ee.ravel())*np.sin(aa.ravel()),np.sin(ee.ravel())]
 def observe(t,x):
  nonlocal origin,quat
  rot=Rotation.from_quat(x[6:10]);quat=x[6:10].copy();origin=x[:3]+rot.apply(np.array([0.,0.,.355])-pl.com);dire=rot.apply(local);d=dire[:,:2];den=np.sum(d*d,axis=1);o=centers(t,'crowd')-origin[:2];proj=d@o.T;disc=proj**2-den[:,None]*(np.sum(o**2,axis=1)-C['cylinder_radius_m']**2);dist=(proj-np.sqrt(np.maximum(disc,0)))/np.maximum(den[:,None],1e-10);z=origin[2]+dist*dire[:,2,None];dist=np.where((disc>=0)&(dist>0)&(z>0)&(z<3.5),dist,np.inf);ranges=dist.min(axis=1);sec=int(t+1e-8);ns=int(round((t-sec)*1e9));tr.scan=S(count=n,vertical_count=v,ranges=ranges,angle_min=a[0],angle_step=a[1]-a[0],vertical_angle_min=e[0],vertical_angle_step=e[1]-e[0],range_min=.15,header=S(stamp=S(sec=sec,nsec=ns)));return tr.read(t+.001)
 x=pl.init(np.array([-3.5,-1.5,.227])+pl.com);x[13:]=0.;goal=np.array([-3.5,-1.5,1.5])+pl.com;xp,prev,dt=launch_preview(x,goal,pl,K)
 for t in np.arange(2.1,14.2,.1):
  ts=observe(t,x)
  if t>=3.2 and launch_check(f,xp,prev,ts,0.,goal,'PD')[0]:break
 else:return dict(status='launch_preview_failed')
 for tt in np.arange(t+.1,t+dt,.1):observe(tt,x)
 t+=dt;x=xp.copy();f=CrowdFilter(pl,K,P,rho,C);stable=0.;nbackup=0;report=[]
 for phase,basegoal in [('TAKEOFF',[-3.5,-1.5,1.5]),('PICKUP_NAV',[-2.4,0,1.5]),('PLACE_NAV',[2.4,0,1.5]),('HOME_NAV',[-3.5,-1.5,1.5])]:
  if phase in ('PLACE_NAV','HOME_NAV'):
   # Ideal instantaneous payload-model change only, no simulated contact/attachment.
   oldcom=pl.com.copy();pl=Plant(phase=='PLACE_NAV');x[:3]+=b.rot(x[6:10])@(pl.com-oldcom);x[13:]=pl.hover;K,P,rho=design(pl);prev=x[:3].copy()
  f=CrowdFilter(pl,K,P,rho,C);planner=TimePlanner(C);g=np.array(basegoal);goal=g+pl.com;stable=0.;start=t;dist0=float(np.linalg.norm(x[:3]-goal));clear=10.;times=[];backup=0;inter=0;last=t;status='TIMEOUT'
  for k in range(900):
   ts=observe(t,x);p=x[:3]-b.rot(x[6:10])@pl.com;
   wp=planner.update(p,g,ts,t) if phase!='TAKEOFF' else g;f.goal=wp+pl.com if phase!='TAKEOFF' else None;f.route=planner.route[1:]+pl.com[:2] if planner.route is not None else None
   nom,di,_=b.nominal('PD',x,wp+pl.com,np.zeros(3),pl,pl.pars,K,None);clock=time.perf_counter()
   try:ref,dd,fb=f.choose(x,prev,nom,di,ts,'robust',False,.22)
   except RuntimeError as ex:
    status=str(ex);(R/'CROWD_PROGRESS_FAILURE.json').write_text(json.dumps(dict(t=t,phase=phase,x=x.tolist(),prev=prev.tolist(),tracks=ts.tolist(),wp=wp.tolist(),nom=nom.tolist(),target=None if f.target is None else f.target.tolist(),diagnostics=f.diagnostics),indent=2));break
   times.append(time.perf_counter()-clock);backup+=int(fb);inter+=int(fb or dd!=di or np.linalg.norm(ref-nom)>1e-9)
   path=f.roll(x,ref,dd);prev=x[:3].copy();x=path[-1];t+=.1
   clear=min(clear,float(np.min(np.linalg.norm(centers(t,'crowd')-x[:2],axis=1)))-.64);dist=float(np.linalg.norm(x[:3]-goal));stable=stable+.1 if dist<.07 and np.linalg.norm(x[3:6])<.09 else 0.
   if t-last>=5:print(phase,round(t,2),round(dist,3),'strip',int(np.sum(ts[:,8]>=0)), 'clear',round(clear,3),flush=True);last=t
   if clear<0:status='ENVELOPE_VIOLATION';break
   if stable>=.6-1e-9:status='PASS';break
  report.append(dict(phase=phase,status=status,start_error=dist0,end_error=float(np.linalg.norm(x[:3]-goal)),duration=t-start,min_sampled_clearance=clear,decisions=len(times),backup_cycles=backup,interventions=inter,mean_filter_ms=1000*np.mean(times) if times else None,max_filter_ms=1000*max(times) if times else None));print(report[-1],flush=True)
  if status!='PASS':break
 return dict(status='OFFLINE_ONLY',phases=report,gazebo_tested=False,certified=False)
if __name__=='__main__':
 result=run();print(json.dumps(result,indent=2));(R/'V5_OFFLINE_NAVIGATION.json').write_text(json.dumps(result,indent=2)+'\n')
