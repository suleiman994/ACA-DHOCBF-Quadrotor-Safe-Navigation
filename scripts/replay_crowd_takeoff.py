"""Reproduce corrected immediate constraint and a separate idealized launch test.
No Gazebo required. Synthetic ray generator knows the scene, controller does not.
Not an invariance certificate. Run from FullDynamics root.
"""
import json,threading
from pathlib import Path
from types import SimpleNamespace as S
import numpy as np
from full_model import Plant,design,b,R
from crowd_world import C,centers
from crowd_perception import ScanTracker
from crowd_safety import CrowdFilter
from crowd_launch import launch_preview,launch_check

def main():
    pl=Plant(False);K,P,rho=design(pl);f=CrowdFilter(pl,K,P,rho,C)
    r=json.loads((R/'reference/crowd_failed_takeoff.json').read_text());x=np.array(r['x']);prev=np.array(r['prev']);tracks=np.array(r['tracks']);goal=np.array([-3.5,-1.5,1.5])+pl.com
    nom,di,_=b.nominal('PD',x,goal,np.zeros(3),pl,pl.pars,K,None);path=f.roll(x,nom,di)
    result={'recorded_state_time_s':r['t'],'old_min_residual':r['nominal']['residual'],'new_min_residual':float(min(f.residuals(path,prev,tracks,True,lower=.22)))}
    assert result['new_min_residual']>0
    f.choose(x,prev,nom,di,tracks,'hocbf',False,.22)
    result['recorded_state_immediate_hocbf']='PASS'
    try:f.choose(x,prev,nom,di,tracks,'robust',False,.22);result['recorded_state_full_candidate']='PASS'
    except RuntimeError as e:result['recorded_state_full_candidate']=str(e)
    x=pl.init(np.array([-3.5,-1.5,.227])+pl.com);x[13:]=0.;xp,prev,dt=launch_preview(x,goal,pl,K)
    tr=ScanTracker.__new__(ScanTracker);origin=np.array([-3.5,-1.5,.582]);tr.pose_at=lambda stamp:(origin,np.array([0.,0.,0.,1.]));tr.c=C;tr.lock=threading.Lock();tr.scan=None;tr.tracks=[];tr.next_id=0;tr.last=-1;tr.last_stats={}
    n,v=720,32;a=np.linspace(-np.pi,np.pi,n);e=np.linspace(-.45,.45,v);d=np.c_[np.cos(a),np.sin(a)]
    def observe(t,x):
        nonlocal origin
        origin=x[:3]-pl.com+np.array([0.,0.,.355]);o=centers(t,'crowd')-origin[:2];proj=d@o.T;disc=proj**2-np.sum(o**2,axis=1)+C['cylinder_radius_m']**2
        horizontal=np.where((disc>=0)&(proj>0),proj-np.sqrt(np.maximum(disc,0)),np.inf).min(axis=1)
        ranges=(horizontal[None,:]/np.cos(e[:,None])).ravel();sec=int(t);ns=int(round((t-sec)*1e9));tr.scan=S(count=n,vertical_count=v,ranges=ranges,angle_min=a[0],angle_step=a[1]-a[0],vertical_angle_min=e[0],vertical_angle_step=e[1]-e[0],range_min=.15,header=S(stamp=S(sec=sec,nsec=ns)));return tr.read(t+.001)
    for t in np.arange(2.1,14.1,.1):
        ts=observe(t,x)
        if t>=3.2:
            ok,diag=launch_check(f,xp,prev,ts,0.,goal,'PD')
            if ok:break
    else:raise AssertionError('Synthetic preview did not find launch window')
    result['synthetic_ground_preview_ready_s']=float(t);result['synthetic_launch_delay_s']=dt
    for tt in np.arange(t+.1,t+dt,.1):observe(tt,x)
    t+=dt;x=xp.copy();f=CrowdFilter(pl,K,P,rho,C);stable=0.;nbackup=0
    for k in range(100):
        ts=observe(t,x);nom,di,_=b.nominal('PD',x,goal,np.zeros(3),pl,pl.pars,K,None);ref,di,fb=f.choose(x,prev,nom,di,ts,'robust',False,.22);path=f.roll(x,ref,di);prev=x[:3].copy();x=path[-1];t+=.1;nbackup+=int(fb)
        good=np.linalg.norm(x[:3]-goal)<.07 and np.linalg.norm(x[3:6])<.09;stable=stable+.1 if good else 0.
        if stable>=.6-1e-9:break
    else:raise AssertionError('Synthetic climb failed to settle')
    result.update(synthetic_takeoff='PASS',synthetic_takeoff_completion_s=float(t),synthetic_base_altitude_m=float(x[2]-pl.com[2]),synthetic_backup_executions=nbackup,gazebo_tested=False,mission_tested=False,certified=False)
    print(json.dumps(result,indent=2))
    (R/'CROWD_TAKEOFF_REPLAY_RESULTS.json').write_text(json.dumps(result,indent=2)+'\n')
if __name__=='__main__':main()
