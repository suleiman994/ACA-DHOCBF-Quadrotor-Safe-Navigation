from pathlib import Path
import json,xml.etree.ElementTree as E
import numpy as np
from full_model import Plant,design,controller,b,R
out=R/'reference'/'candidate_lqr';out.mkdir(exist_ok=True);results=[]
for mode in (False,True):
 p=Plant(mode);K,P,rho=design(p);x=p.init(np.array([0.,0.,1.5]));assert np.linalg.norm(p.B@p.hover**2-np.array([p.m*9.81,0,0,0]))<1e-9
 assert np.max(abs(b.rhs(x,p.hover,*p.pars[:4])))<1e-8
 for c in ('PD','PID','LQR','MPC','NMPC'):
  u,*_=controller(c,x,np.array([.1,0,1.5]),np.zeros(3),p,K);assert len(u)==4 and np.all((u>=0)&(u<=1000))
 np.savez(out/f'candidate_{int(mode)}.npz',K=K,P=P,rho=rho,hover=p.hover,B=p.B,J=p.J,com=p.com,m=p.m)
 results.append(dict(loaded=mode,mass=p.m,hover=p.hover.tolist(),linear_mode_contraction=rho,linear_modes_contract=bool(rho<1),nonlinear_gazebo_certificate=False))
for f in (R/'worlds').glob('*.sdf'):E.parse(f)
(out/'summary.json').write_text(json.dumps(results,indent=2));print(json.dumps(results,indent=2));print('Offline full-state controller checks passed. No Gazebo compilation or runtime evidence.')
