import json
import numpy as np
from cylinder_candidate import *
from full_model import R
rows=[]
for load in (False,True):
    pl=Plant(load);K,P,rho=design(pl);term=terminal_design(pl,K,P,rho);x=pl.init(np.array([0.,0.,1.5]));obs=np.array([[.95,0.]])
    assert term and term['nominal_contraction']<1
    assert backup(x,x[:3],x[:3],obs,x[:3],pl,K,term)[0]
    f=SafetyFilter(pl,K,P,rho,x);a,d,fb=f.choose(x,np.zeros(3),False,obs);assert not fb
    for _ in range(120):
        a,d,fb=f.choose(x,np.zeros(3),False,obs,forced=True);assert fb
        old=x.copy();x=b.rollout(x,a,d,pl.pars,pl.hover,K)[0][-1];f.update_history(old)
    assert np.linalg.norm(x[:3]-np.array([0,0,1.5]))<1e-8
    rows.append(dict(loaded=load,r=term['r'],position_radius=term['dp'],nominal_contraction=term['nominal_contraction'],forced_hover_cycles=120,scope='nominal rigid-model equilibrium test only; not Gazebo or moving backup recovery'))
(R/'reference/candidate_lqr/cylinder_offline.json').write_text(json.dumps(rows,indent=2));print(json.dumps(rows,indent=2))
