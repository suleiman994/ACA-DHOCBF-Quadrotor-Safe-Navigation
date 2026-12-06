"""Focused numerical checks of V5 additions. Not a proof or a Gazebo test."""
import json,time
import numpy as np
from crowd_world import C
from crowd_timeplan import TimePlanner,edge_ok
from crowd_safety import CrowdFilter
from full_model import Plant,design,b

def main():
    planner=TimePlanner(C)
    p=np.array([-2.,0.,1.5]);g=np.array([2.,0.,1.5])
    static=np.array([[0.,0.,0.,0.,.045,0.,0.,1.,-1.,0.,0.,0.,0.]])
    q=planner.update(p,g,static,0.);route=planner.route
    assert planner.last_status=='TIMED_GOAL_ROUTE' and np.linalg.norm(route[-1]-g[:2])<1e-8
    assert np.max(abs(route[:,1]))>.7
    obs=planner.predictions(static);rr=np.array([.64+.14+.045]);hh=np.array([.64+.045])
    assert all(edge_ok(route[i],route[i+1],obs[i],obs[i+1],rr,hh) for i in range(len(route)-1))
    moving=static.copy();moving[0,3]=.45;moving[0,6]=1;moving[0,8:]=[0.,-.02,.02,-1.2,1.2]
    planner=TimePlanner(C);q=planner.update(p,g,moving,0.);r2=planner.route
    assert planner.last_status in ('DIRECT_TIMED_ROUTE','TIMED_GOAL_ROUTE')
    assert np.linalg.norm(r2[-1]-g[:2])<1e-8
    assert not np.allclose(planner.predictions(moving)[0],planner.predictions(moving)[2])
    # Regression: a committed 1.5 s wait must not restart every 0.5 s.
    committed=TimePlanner(C);empty=np.empty((0,13));p0=np.array([-2.,0.,1.5]);g0=np.array([0.,0.,1.5])
    committed.route=np.array([[-2.,0.],[-2.,0.],[-2.,0.],[-2.,0.],[-1.75,0.],[-1.5,0.],[-1.25,0.]])
    committed.goal=g0.copy();committed.t0=10.;committed.plan_count=1;committed.kind='TIMED_FRONTIER'
    for t in (10.,10.5,11.,11.4):
        w=committed.update(p0,g0,empty,t);assert committed.waiting and np.allclose(w,p0) and committed.t0==10. and committed.plan_count==1
    w=committed.update(p0,g0,empty,11.5);assert not committed.waiting and w[0]>p0[0] and committed.t0==10. and committed.plan_count==1
    assert committed.references(11.5,12).shape==(12,2)
    # Invalidated near-term forecast must cause replanning; never silently retain an obstructed edge.
    obstacle=np.array([[-1.5,0.,0.,0.,.045,0.,0.,1.,-1.,0.,0.,0.,0.]])
    committed.update(p0,g0,obstacle,11.6);assert committed.plan_count==2 and committed.last_reason=='UPDATED_FORECAST'
    pl=Plant(False);K,P,rho=design(pl);f=CrowdFilter(pl,K,P,rho,C);x=pl.init(np.array([-2.4,0.,1.5]));prev=x[:3].copy();empty=np.empty((0,13))
    f.goal=x[:3]+[.45,0.,0.];f.route=np.array([f.goal[:2]]);f.diagnostics=[]
    q=f.progress_opt(x,prev,np.zeros(3),False,empty,.22);assert q is not None
    a,di,fb=q;assert not fb and not di and f.valid(f.roll(x,a,di),prev,empty,True)
    stored=len(f.backup_sequence);assert stored>=2
    y=f.roll(x,a,di)[-1];q2=f.choose(y,x[:3],a,di,empty,'robust',True,.22);assert q2[2];assert len(f.backup_sequence)==stored-1
    assert f.tube_valid(f.roll(y,q2[0],q2[1]),x[:3],empty,lower=.22)
    print(json.dumps(dict(status='OFFLINE_ONLY',committed_wait_regression=True,forecast_invalidation_regression=True,optimization_horizon_s=1.2,static_route_nodes=len(route),moving_route_nodes=len(r2),all_static_edges_checked=True,optimization_prefix_verified=True,stored_suffix_steps=stored,forced_backup_consumed_one=True,certified=False,gazebo_tested=False),indent=2))
if __name__=='__main__':main()
