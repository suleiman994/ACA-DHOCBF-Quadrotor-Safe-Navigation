"""Offline tests; not Gazebo evidence."""
import sys,json
from pathlib import Path
import numpy as np
from wall_framework import *
q=np.array([[x,y] for x in np.linspace(-.1,.1,9) for y in np.linspace(-4.425,1.4,300)])
cover=float(np.max(np.min(np.linalg.norm(q[:,None,:]-WALL[None,:,:],axis=2),axis=1)));assert cover<.3
obs=np.array([[0.,0.]]);p=np.array([.71,0.]);prev=np.array([.75,0.,1.5]);path=np.zeros((6,17));path[:,:2]=np.column_stack([np.linspace(.71,.66,6),np.zeros(6)]);assert not check(path,prev,obs,np.r_[p,1.5],2.3953)
paths=[]
for start,goal in [([-3.5,-1.5],[-2.4,0]),([-2.4,0],[2.4,0]),([2.4,0],[-3.5,-1.5])]:
    p=np.r_[start,1.5];g=np.r_[goal,1.5];pp=[p.tolist()]
    for _ in range(40):
        w=waypoint(p,g,OBS,.14)
        if np.linalg.norm(w-p)<1e-7:break
        assert visible(p[:2],w[:2],OBS,.84);pp.append(w.tolist());p=w
        if np.linalg.norm(p-g)<1e-8:break
    assert np.linalg.norm(p-g)<1e-8,(start,goal,pp);paths.append(pp)
results=[];rng=np.random.default_rng(42)
for load in (False,True):
    pl=Plant(load);K,P,rho=design(pl);t=terminal_design(pl,K,P,rho);L=t['L'];g=np.array([-2.4,0.,1.5]);x=pl.init(g);known=OBS[np.linalg.norm(OBS-x[:2],axis=1)<=RS];assert backup_plan(x,x[:3],g,known,x[:3],pl.pars,pl.hover,K,L,t['r'],t['dp'])==0
    rp=CFG['practical_terminal_radius_P'];rr=[];viol=0
    for i in range(200):
        d=rng.normal(size=16);d=d/np.linalg.norm(d)*rp*rng.uniform(.2,1);z=np.linalg.solve(L,d);y=b.fromxi(z,g,pl.hover);u=pl.hover-100*K@z
        assert np.all(u>=0) and np.all(u<=1000)
        for j in range(20):y=pl.step(y,u)
        r1=np.linalg.norm(L@b.xi(y,g,pl.hover));rr.append(float(r1/np.linalg.norm(d)));viol+=int(r1>rp)
    results.append(dict(loaded=load,rho_linear=rho,nominal_radius_P=t['r'],nominal_position_radius_m=t['dp'],conditional_max_weighted_disturbance=(1-t['nominal_contraction'])*t['r'],practical_radius_P=rp,practical_samples=200,practical_sample_exits=viol,max_sampled_ratio=max(rr)))
# Closed-loop loaded leg replay in exact nominal predictor; deliberately compare failure modes.
replays=[]
for mode,scen in [('nominal','wall'),('nominal','stress'),('hocbf','stress'),('backup','stress'),('backup','outage')]:
    pl=Plant(True);K,P,rho=design(pl);g=np.array([2.4,0.,1.5]);x=pl.init(np.array([-2.4,0.,1.5])+pl.com);seen=np.zeros(len(OBS),bool);prev=x[:3].copy();sf=Filter(pl,K,P,rho);mins=100.;inj=None;inter=fbn=0;last=None;status='timeout'
    for k in range(500):
        seen|=np.linalg.norm(OBS-x[:2],axis=1)<=RS;known=OBS[seen];p=x[:3]-b.rot(x[6:10])@pl.com;w=waypoint(p,g,known,.02 if scen=='stress' else .14);a,di,_=b.nominal('PD',x,w+pl.com,np.zeros(3),pl,pl.pars,K,None)
        if scen=='stress' and inj is None and seen[3:].any() and np.min(np.linalg.norm(OBS[3:][seen[3:]]-x[:2],axis=1))<1.45:inj=k
        if inj is not None and k-inj<20:
            oo=OBS[3:][seen[3:]];o=oo[np.argmin(np.linalg.norm(oo-x[:2],axis=1))];v=o-x[:2];a=np.r_[2*v/max(np.linalg.norm(v),1e-9),np.clip(2.2*(1.5+pl.com[2]-x[2])-2.2*x[5],-2,2)];di=False
        force=scen=='outage' and 20<=k<140
        if force and last is not None:a,di=last
        else:last=(a.copy(),di)
        try:ref,direct,fb=sf.choose(x,prev,a,di,known,mode,force)
        except RuntimeError as e:status=str(e);break
        inter+=int(fb or direct!=di or np.linalg.norm(ref-a)>1e-9);fbn+=int(fb);path=sf.predict(x,ref,direct);prev=x[:3].copy();x=path[-1];mins=min(mins,clearance(p)[0]);
        if min(np.linalg.norm(OBS-p[:2],axis=1)-RADI-.4)<0:status='envelope abort';break
        if np.linalg.norm(p-g)<.07 and np.linalg.norm(x[3:6])<.09 and not force:status='goal';break
    replays.append(dict(mode=mode,scenario=scen,status=status,outer_steps=k+1,interventions=inter,backup_cycles=fbn,min_sampled_geometry_clearance_m=mins,stress_start_step=inj))
out=dict(status='PASS_OFFLINE_ONLY',wall_cover_max_distance=cover,full_map_geometric_paths=paths,terminal=results,loaded_leg_nominal_replays=replays,scope='No Gazebo evidence; practical set sampling is not certification.')
if len(sys.argv)>1:Path(sys.argv[1]).write_text(json.dumps(out,indent=2))
print(json.dumps(out,indent=2))
