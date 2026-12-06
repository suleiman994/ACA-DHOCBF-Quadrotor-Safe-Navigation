"""Preflight checks only. Ground truth is permitted ONLY inside these offline tests.
This does not certify a trajectory, perception bound, or Gazebo performance.
"""
import json,sys,threading,time
from pathlib import Path
from types import SimpleNamespace as S
import numpy as np
from scipy.spatial.transform import Rotation
from static_world import C,centers,make
from static_planner import StaticPlanner,route_search,clear
from static_perception import ScanTracker
from static_safety import CrowdFilter
from full_model import Plant,design,b
from static_launch import launch_preview,launch_check

def fake_tracker():
    tr=ScanTracker.__new__(ScanTracker);tr.c=C;tr.lock=threading.Lock();tr.scan=None;tr.tracks=[];tr.next_id=0;tr.last=-1;tr.last_stats={};return tr

def scan(tr,p,quat,t,obs):
    # Ideal ray/cylinder intersections, with occlusion by nearest cylinder.
    # No wall/table/ground returns in this offline test. Live Gazebo uses real scans.
    n,v=720,32;a=np.linspace(-np.pi,np.pi,n);e=np.linspace(-.45,.45,v);aa,ee=np.meshgrid(a,e);ray=np.c_[np.cos(ee.ravel())*np.cos(aa.ravel()),np.cos(ee.ravel())*np.sin(aa.ravel()),np.sin(ee.ravel())];r=Rotation.from_quat(quat).apply(ray);d=r[:,:2];rel=obs-p[:2];A=np.sum(d*d,axis=1)[:,None];B=d@rel.T;disc=B*B-A*(np.sum(rel*rel,axis=1)-C['cylinder_radius_m']**2);T=(B-np.sqrt(np.maximum(disc,0)))/np.maximum(A,1e-12);T=np.where((disc>=0)&(T>0)&(p[2]+T*r[:,2,None]>=0)&(p[2]+T*r[:,2,None]<=3.5),T,np.inf);rr=np.min(T,axis=1);sec=int(t);ns=int(round((t-sec)*1e9));tr.pose_at=lambda _: (p,quat);tr.scan=S(count=n,vertical_count=v,ranges=rr,angle_min=a[0],angle_step=a[1]-a[0],vertical_angle_min=e[0],vertical_angle_step=e[1]-e[0],range_min=.15,header=S(stamp=S(sec=sec,nsec=ns)))
    return tr.read(t)

def checks():
    world=make('crowd');o=centers(0,'crowd');assert len(o)==14;assert np.array_equal(o,centers(50,'crowd'));r=np.full(len(o),.825);hard=np.full(len(o),.733);home=np.array([-3.5,-1.5]);a=np.array([-2.4,0]);b0=np.array([2.4,0]);d=np.linalg.norm(o[:,None]-o[None],axis=2)+np.eye(len(o))*1e3;report={'status':'OFFLINE_ONLY','gazebo_tested':False,'certified':False,'cylinders':14,'world':world.name,'min_cylinder_center_spacing_m':float(d.min()),'direct_table_route_blocked':not clear(a,b0,o,np.full(len(o),.64)),'geometric_paths':{}};assert report['direct_table_route_blocked'];assert d.min()>.48
    for label,p,g in [('Home_A',home,a),('A_B',a,b0),('B_Home',b0,home)]:
        q=route_search(p,g,o,r,hard);assert len(q)>1,label
        assert all(clear(s,e,o,r) for s,e in zip(q[:-1],q[1:])),label
        def sd(a,b):
            d=b-a;v=d@d;t=np.clip((o-a)@d/max(v,1e-15),0.,1.);return np.min(np.linalg.norm(a+t[:,None]*d-o,axis=1))
        report['geometric_paths'][label]={'nodes':q.tolist(),'length_m':float(np.sum(np.linalg.norm(np.diff(q,axis=0),axis=1))),'min_center_clearance_m':float(min(sd(s,e) for s,e in zip(q[:-1],q[1:]))-.64)}
    # Scan-only map retention and static classification. No hidden map passed to planner.
    tr=fake_tracker();q=scan(tr,np.array([-3.5,-1.5,1.85]),np.array([0.,0.,0.,1.]),1.,o);assert len(q)>0 and np.all(q[:,2:4]==0) and np.all(q[:,6]==0);ids=set(q[:,7]);assert ids<=set(tr.snapshot(100.)[:,7]);report['static_scan']={'first_tracks':len(q),'retained_after_occlusion':True,'max_nearest_truth_error_m':float(np.max(np.min(np.linalg.norm(q[:,None,:2]-o[None],axis=2),axis=1)))}
    for load in (False,True):
        pl=Plant(load);K,P,rho=design(pl);f=CrowdFilter(pl,K,P,rho,C);x=pl.init(np.r_[a,1.5]+pl.com);prev=x[:3].copy();tracks=np.c_[o,np.zeros((len(o),2)),np.full(len(o),.045),np.zeros((len(o),2)),np.arange(len(o)),np.full(len(o),-1.),np.zeros((len(o),4))];path=f.roll(x,np.zeros(3),False);assert f.valid(path,prev,tracks,True);bad=path.copy();bad[-1,2]=2.2;assert not f.valid(bad,prev,tracks,True);assert f.terminal_check(x,prev,x[:3],tracks,0.,.22);q=f.choose(x,prev,np.zeros(3),False,tracks,'robust',False,.22);assert f.valid(f.roll(x,q[0],q[1]),prev,tracks,True)
        report['loaded' if load else 'unloaded']={'hover_feasible':True,'altitude_rejection':True,'terminal_candidate_compatible':True,'linear_contraction':rho,'nominal_terminal_radius':f.term['r'],'practical_terminal_radius':C['practical_terminal_radius_P']}
    # Approximate grounded launch preview and a separately forced backup step.
    pl=Plant(False);K,P,rho=design(pl);f=CrowdFilter(pl,K,P,rho,C);g=np.array([-3.5,-1.5,1.5])+pl.com;x=pl.init(np.array([-3.5,-1.5,.227])+pl.com);x[13:]=0.;xp,prev,delay=launch_preview(x,g,pl,K,'PD')
    tr=scan(fake_tracker(),np.array([-3.5,-1.5,.227+.355]),np.array([0.,0.,0.,1.]),2.,o);ready,detail=launch_check(f,xp,prev,tr,0.,g,'PD');assert ready,detail
    x=pl.init(g);prev=x[:3].copy();a,di,fb=f.choose(x,prev,np.zeros(3),False,tr,'robust',False,.22);y=f.roll(x,a,di)[-1];q=f.choose(y,x[:3],a,di,tr,'robust',True,.22);assert q[2] and f.valid(f.roll(y,q[0],q[1]),x[:3],tr,True)
    report['launch_and_backup']={'grounded_preview':True,'approximate_launch_delay_s':delay,'forced_backup_step_feasible':True,'scope':'isolated model test, not actual Gazebo'}
    return report

if __name__=='__main__':
    q=checks();print(json.dumps(q,indent=2));
    if len(sys.argv)>1:Path(sys.argv[1]).write_text(json.dumps(q,indent=2))
