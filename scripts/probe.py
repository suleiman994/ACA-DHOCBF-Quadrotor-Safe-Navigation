import argparse,csv,json,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from full_model import Plant,design,controller,b
from gz_backend import Backend
p=argparse.ArgumentParser();p.add_argument('--loaded',action='store_true');p.add_argument('--out',required=True);p.add_argument('--controller',choices=['PD','PID','LQR','MPC','NMPC'],default='PD');args=p.parse_args()
out=Path(args.out);out.mkdir(parents=True,exist_ok=False);pl=Plant(args.loaded);K,P,rho=design(pl);be=Backend(pl);rows=[];error='';status='FAIL';I=np.zeros(3);warm=None
try:
    x=be.initialize();g=x[:3].copy();g[2]=1.5+pl.com[2];g0=g.copy()
    # Airborne spawn and rotor spin-up are startup transient, not a certified initial condition.
    for k in range(500):
        t=be.t;g=g0.copy()
        if k>=150:g[1]+=.25
        if k>=300:g[1]-=.25
        start=time.perf_counter();u,a,d,warm=controller(args.controller,x,g,I,pl,K,warm);calc=time.perf_counter()-start
        y=x.copy()
        for _ in range(20):y=pl.step(y,u)
        z=be.step(u);ang=(Rotation.from_quat(y[6:10]).inv()*Rotation.from_quat(z[6:10])).magnitude();e=np.r_[np.linalg.norm(y[:3]-z[:3]),np.linalg.norm(y[3:6]-z[3:6]),ang,np.linalg.norm(y[10:13]-z[10:13]),np.max(abs(y[13:17]-z[13:17]))]
        zz=b.xi(z,g,pl.hover);rows.append([be.t,*g,*z,*u,*e,float(zz@P@zz),calc]);x=z
        I=np.clip(I+.02*(g-x[:3]),-1.5,1.5)
        if x[2]<.75 or np.linalg.norm(x[:3]-g0)>1 or np.linalg.norm(x[10:13])>4:raise RuntimeError('Probe envelope exceeded; simulation paused')
    status='COMPLETED_UNCERTIFIED'
except Exception as ex:error=str(ex);print(error,flush=True)
finally:
    cols='t,gx,gy,gz,px,py,pz,vx,vy,vz,qx,qy,qz,qw,wx,wy,wz,omega0,omega1,omega2,omega3,u0,u1,u2,u3,err_p,err_v,err_R,err_w,err_motor,V,compute_s'
    np.savetxt(out/'probe.csv',np.array(rows).reshape(-1,len(cols.split(','))),delimiter=',',header=cols,comments='')
    a=np.array(rows);s=dict(status=status,error=error,loaded=args.loaded,controller=args.controller,samples=len(rows),model='candidate full-state rigid aggregate; no rotor drag',rho_linear=rho,hover_radps=pl.hover.tolist(),max_prediction_errors=a[:,25:30].max(axis=0).tolist() if len(rows) else None,certified=False)
    (out/'summary.json').write_text(json.dumps(s,indent=2));print(json.dumps(s,indent=2))
if status=='FAIL':raise SystemExit(2)
