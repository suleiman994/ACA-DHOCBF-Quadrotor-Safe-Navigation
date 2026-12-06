"""Closed-loop rigid-model horizontal flight with synthetic scan-only map.
Ideal hover/load resets; no contact, grasp or Gazebo validation.
"""
import sys,json,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from static_world import C,centers
from static_planner import StaticPlanner
from static_safety import CrowdFilter
from full_model import Plant,design,b,controller
from test_static_crowd import fake_tracker,scan

def main():
    obs=centers(0,'crowd');tracker=fake_tracker();t=1.;results=[];p0=np.array([-3.5,-1.5,1.5]);start=time.monotonic()
    for name,load,g in [('Home_A',False,[-2.4,0,1.5]),('A_B',True,[2.4,0,1.5]),('B_Home',False,[-3.5,-1.5,1.5])]:
        pl=Plant(load);K,P,rho=design(pl);f=CrowdFilter(pl,K,P,rho,C);x=pl.init(p0+pl.com);prev=x[:3].copy();planner=StaticPlanner(C);stable=0;goal=np.array(g,float);mi=10.;inter=0;backup=0;times=[];status='TIMEOUT';err='';n=0;tr=np.empty((0,13))
        for k in range(600):
            n=k+1;ss=time.monotonic();rot=Rotation.from_quat(x[6:10]);p=x[:3]-rot.apply(pl.com);origin=p+rot.apply([0.,0.,.355]);tr=scan(tracker,origin,x[6:10],t,obs) if k%2==0 else tracker.snapshot(t)
            wp=planner.update(p,goal,tr,t);_,nom,di,_=controller('PD',x,wp+pl.com,np.zeros(3),pl,K)
            f.goal=wp+pl.com;f.planned_wait=planner.waiting;f.route=planner.suffix(t)+pl.com[:2];f.timed_refs=np.c_[planner.references(t,12)+pl.com[:2],np.full(12,wp[2]+pl.com[2])]
            try:a,d,fb=f.choose(x,prev,nom,di,tr,'robust',False,.22)
            except RuntimeError as e:status='FAIL';err=str(e);break
            path=f.roll(x,a,d);rr=f.residuals(path,prev,tr,True);assert np.min(rr)>=-1e-8
            inter+=int(fb or d!=di or np.linalg.norm(a-nom)>1e-9);backup+=int(fb);prev=x[:3].copy();x=path[-1].copy();t=round(t+.1,6);mi=min(mi,float(np.min(np.linalg.norm(path[:,None,:2]-obs[None,:,:],axis=2))-.64));times.append(time.monotonic()-ss)
            p=x[:3]-b.rot(x[6:10])@pl.com;error=np.linalg.norm(p-goal);stable=stable+1 if error<.07 and np.linalg.norm(x[3:6])<.09 else 0
            if k%50==0:print(name,k,'error',round(error,3),'tracks',len(tr),'backup',backup,'wp',wp,flush=True)
            if stable>=6:status='PASS';break
            if time.monotonic()-start>50:status='WALL_TIME_LIMIT';break
        results.append(dict(phase=name,status=status,error=err,steps=n,goal_error_m=float(np.linalg.norm(x[:3]-pl.com-goal)),min_sampled_assumed_clearance_m=mi,interventions=inter,backup_cycles=backup,mean_decision_with_scan_s=float(np.mean(times)) if times else None));print(results[-1],flush=True)
        if status!='PASS':break
        p0=goal
    out=dict(status='OFFLINE_ONLY',gazebo_tested=False,certified=False,scope='Three horizontal flight legs, ideal hover/load resets, synthetic cylinder-only scans at 5Hz and same prediction plant; no grasp/land/contact validation',legs=results);Path(sys.argv[1]).write_text(json.dumps(out,indent=2));print(json.dumps(out,indent=2))
if __name__=='__main__':main()
