"""Offline checks only: no Gazebo runtime evidence or robust certificate."""
import json,sys,math,threading
from pathlib import Path
from types import SimpleNamespace as S
import numpy as np
from crowd_world import C,layout,centers,make,R
from crowd_planner import waypoint,visible
from crowd_perception import ScanTracker
from crowd_safety import CrowdFilter
from full_model import Plant,design

def synthetic_tracker():
    tracker=ScanTracker.__new__(ScanTracker);tracker.pose_at=lambda stamp:(np.array([0.,0.,1.5]),np.array([0.,0.,0.,1.]));tracker.c=C;tracker.lock=threading.Lock();tracker.scan=None;tracker.tracks=[];tracker.next_id=0;tracker.last=-1;tracker.last_stats={}
    n,v=720,32;a=np.linspace(-np.pi,np.pi,n);e=np.linspace(-.45,.45,v);d=np.c_[np.cos(a),np.sin(a)];cent=np.array([2.,.3]);proj=d@cent;disc=proj**2-cent@cent+C['cylinder_radius_m']**2;horizontal=np.where((disc>=0)&(proj>0),proj-np.sqrt(np.maximum(disc,0)),np.inf);ranges=(horizontal[None,:]/np.cos(e[:,None])).ravel();
    tracker.scan=S(count=n,vertical_count=v,ranges=ranges,angle_min=a[0],angle_step=a[1]-a[0],vertical_angle_min=e[0],vertical_angle_step=e[1]-e[0],range_min=.15,header=S(stamp=S(sec=1,nsec=0)),world_pose=S(position=S(x=0.,y=0.,z=1.5),orientation=S(x=0.,y=0.,z=0.,w=1.)))
    q=tracker.read(1.0);assert len(q)>=1;err=float(np.min(np.linalg.norm(q[:,:2]-cent,axis=1)));assert err<.08,err;return err,len(q)

def main():
    report={'status':'OFFLINE_ONLY','gazebo_tested':False,'certified':False,'worlds':{}}
    for scenario in ('crowd','stress','outage','near_start','initial_recovery'):
        p=make(scenario);st,mo=layout(scenario);vmax=max(np.linalg.norm(m['amplitude'])*m['omega'] for m in mo);amax=max(np.linalg.norm(m['amplitude'])*m['omega']**2 for m in mo);assert vmax<=C['max_obstacle_speed_mps'] and amax<=C['max_obstacle_accel_mps2']
        pairs=[];goalpaths=0;total=0
        for t in np.linspace(0,40,21):
            o=centers(float(t),scenario);d=np.linalg.norm(o[:,None]-o[None],axis=2);d+=np.eye(len(o))*1e3;pairs.append(float(d.min()));
            if scenario=='crowd':
                for a,g in (([-3.5,-1.5,1.5],[-2.4,0,1.5]),([-2.4,0,1.5],[2.4,0,1.5]),([2.4,0,1.5],[-3.5,-1.5,1.5])):
                    w=waypoint(np.array(a),np.array(g),o,.14);total+=1;goalpaths+=int(np.linalg.norm(w[:2]-np.array(a)[:2])>.05)
        assert min(pairs)>2*C['cylinder_radius_m'],(scenario,min(pairs))
        report['worlds'][scenario]=dict(max_prescribed_speed=vmax,max_prescribed_acceleration=amax,min_sampled_obstacle_center_spacing=min(pairs),first_waypoint_available=goalpaths,first_waypoint_trials=total,xml=str(p.name))
    err,n=synthetic_tracker();report['synthetic_lidar']={'center_error_m':err,'tracks':n}
    pl=Plant(False);K,P,rho=design(pl);f=CrowdFilter(pl,K,P,rho,C);x=pl.init(np.array([-2.4,0.,1.5]));prev=x[:3].copy();empty=np.empty((0,8));path=f.roll(x,np.zeros(3),False);assert f.valid(path,prev,empty,True);bad=path.copy();bad[-1,2]=2.2;assert not f.valid(bad,prev,empty,True);bad=path.copy();bad[-1,2]=.10;assert not f.valid(bad,prev,empty,True)
    far=np.array([[0.,0.,0.,0.,.045,0.,0.,0.]])
    assert f.valid(path,prev,far,True)
    q=f.choose(x,prev,np.zeros(3),False,empty,'robust',False,.22);assert len(q)==3
    z=f.nonlinear(x,prev,np.zeros(3),False,empty,.22);assert len(z)==3
    report['full_state_filter']={'hover_barrier':'PASS','altitude_rejections':'PASS','nominal_backup_candidate':'PASS','nonlinear_optimizer_smoke':'PASS','state_dimensions':17,'motor_inputs':4,'linear_contraction':float(rho)}
    # Check algebra of the robust terminal sufficient condition; not actual validated bounds.
    r=C['practical_terminal_radius_P'];eta=C['terminal_assumed_contraction'];w=C['terminal_assumed_disturbance_P'];report['terminal_conditional_budget']={'radius':r,'assumed_eta':eta,'assumed_w':w,'allowed_w':(1-eta)*r,'arithmetic_condition':eta*r+w<=r,'verified_on_gazebo':False,'previous_wall_observed_error_reference':.1251}
    text=json.dumps(report,indent=2);print(text)
    if len(sys.argv)>1:Path(sys.argv[1]).write_text(text)
if __name__=='__main__':main()
