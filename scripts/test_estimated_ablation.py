"""Offline checks only; no Gazebo, no claim about live transport or mission success."""
import json,sys
from pathlib import Path
import numpy as np
from estimated_state import Fusion,enu
from estimated_geometry import SurfaceMap,Planner
from estimated_scenarios import scene,distance,make,A,B
from estimated_filter import Filter
from full_model import Plant,design
from static_world import CONTROL

def run():
    f=Fusion(42);p0=np.array([-3.5,-1.5,.227]);f.imu(0,[0,0,0],[0,0,9.81],[0,0,0,1]);f.nav(0,p0,np.zeros(3))
    for k in range(1,1501):
        t=k*.004;f.imu(t,[0,0,0],[0,0,9.81],[0,0,0,1])
        if k%10==0:f.nav(t,p0+np.array([.2*t,0,0]),[.2,0,0])
    assert np.linalg.norm(f.s[:3]-(p0+[1.2,0,0]))<.035
    assert np.min(np.linalg.eigvalsh(f.P))>0
    assert np.linalg.norm(enu(47.397742,8.545594,488))<1e-9
    f.motor(np.full(4,800.),.02);assert np.all((f.mot>0)&(f.mot<800))
    r=dict(gazebo_tested=False,synthetic_fusion_position_error_m=float(np.linalg.norm(f.s[:3]-(p0+[1.2,0,0]))),scenarios={},filter={})
    for name in ['S0','S1','S2','S3','S4']:
        s=scene(name);m=SurfaceMap()
        for typ,x,y,a,b in s['obstacles']:
            if typ=='circle':th=np.linspace(0,2*np.pi,180,endpoint=False);z=np.c_[x+a*np.cos(th),y+a*np.sin(th)]
            else:
                xx=np.linspace(x-a/2,x+a/2,max(2,int(a/.02)));yy=np.linspace(y-b/2,y+b/2,max(2,int(b/.02)));z=np.r_[np.c_[xx,np.full(len(xx),y-b/2)],np.c_[xx,np.full(len(xx),y+b/2)],np.c_[np.full(len(yy),x-a/2),yy],np.c_[np.full(len(yy),x+a/2),yy]]
            m.add(z)
        h=np.array(s['home']);d0=float(distance(h,s['obstacles'])-.4);paths=[]
        for p,g in [(h,A),(A,B),(B,h)]:
            route=Planner().search(p,g,m,.53)
            if len(route)<2:paths.append(None);continue
            cc=min(float(np.min(distance(np.linspace(a,b,100),s['obstacles'])-.4)) for a,b in zip(route[:-1],route[1:]));paths.append(dict(length_m=float(np.sum(np.linalg.norm(np.diff(route,axis=0),axis=1))),min_clearance_m=cc))
        r['scenarios'][name]=dict(home=s['home'],obstacles=len(s['obstacles']),home_clearance_m=d0,direct_AB_blocked=bool(np.min(distance(np.linspace(A,B,400),s['obstacles']))<.4),paths=paths)
        assert d0>0 and all(z is not None and z['min_clearance_m']>0 for z in paths),(name,paths)
        make(name)
    c=dict(CONTROL,est_position_bound_m=.015,map_error_assumption_m=.045)
    for loaded in (False,True):
        pl=Plant(loaded);K,P,rho=design(pl);m=SurfaceMap();m.add(np.c_[np.full(100,1.2),np.linspace(-1,1,100)]);x=pl.init(np.array([0.,0.,1.5]));tr=np.empty((0,13));z={}
        for mode in ['distance','tightened','full','full_nlp']:
            sf=Filter(pl,K,P,rho,c,mode);sf.map=m;p=sf.roll(x,np.zeros(3),False);assert sf.valid(p,x[:3],tr,True);ref,di,b=sf.choose(x,x[:3],np.zeros(3),False,tr,mode,False,.22);assert sf.valid(sf.roll(x,ref,di),x[:3],tr,True);z[mode]=dict(min_residual=float(np.min(sf.residuals(p,x[:3],tr,True))),backup_horizon=sf.last_horizon)
            if mode in ('full','full_nlp'):
                ref,di,b=sf.choose(x,x[:3],np.zeros(3),False,tr,mode,True,.22);assert b
            q=p.copy();q[-1,0]=1.15;assert not sf.valid(q,x[:3],tr,True)
        r['filter'][str(loaded)]=z
    print(json.dumps(r,indent=2));Path(sys.argv[1] if len(sys.argv)>1 else 'ESTIMATED_PREFLIGHT.json').write_text(json.dumps(r,indent=2))
if __name__=='__main__':run()
