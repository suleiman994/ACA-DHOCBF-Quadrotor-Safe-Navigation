from pathlib import Path
import argparse, json, csv
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import lsq_linear
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parent
P=json.loads((ROOT/'profile.json').read_text())
G=P['g']; E3=np.array([0.,0.,1.]); KP=np.array([2.0,2.0,3.0]); KV=np.array([2.8,2.8,3.2])
KR=np.array([5.,5.,1.6]); KW=np.array([.65,.65,.3])
LO=np.array([-2.,-2.,-2.]); HI=np.array([2.,2.,2.])
LAM=2.; DT_CTL=.01; OBS=np.array([0.,0.,1.5]); D=.70

def unit(v): return v/np.linalg.norm(v)
def vee(M): return np.array([M[2,1],M[0,2],M[1,0]])
def qmul(a,b):
    # scalar-last Hamilton product; body rates on right
    return np.r_[a[3]*b[:3]+b[3]*a[:3]+np.cross(a[:3],b[:3]), a[3]*b[3]-a[:3]@b[:3]]
def cross(a,b):
    return np.array([a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]])
class Plant:
    def __init__(self,loaded=False):
        self.m=P['mass']+loaded*P['payload_mass']; self.J=np.array(P['J']); self.loaded=loaded
        if loaded:
            a,b,c=P['payload_dimensions']; self.J+=P['payload_mass']/12*np.diag([b*b+c*c,a*a+c*c,a*a+b*b])
        self.Jinv=np.linalg.inv(self.J)
        xy=P['rotor_projection']*np.array(P['rotor_order_assumed'])-np.array(P['com'])[:2]
        kf=P['kf']; km=P['km']; self.B=np.vstack([np.full(4,kf),kf*xy[:,1],-kf*xy[:,0],km*np.array(P['yaw_signs_assumed'])]); self.Binv=np.linalg.inv(self.B)
        self.max2=P['omega_max']**2
        self.hover=np.sqrt(self.Binv@np.r_[self.m*G,0,0,0])
    def init(self,p): return np.r_[p,np.zeros(3),[0.,0.,0.,1.],np.zeros(3),self.hover]
    def alloc(self,T,tau):
        wrench=np.r_[T,tau]; s=self.Binv@wrench
        if np.any(s<0) or np.any(s>self.max2):
            # dimensionless wrench weighting; yaw given lower priority
            W=np.diag([1.,4.,4.,5.]); s=lsq_linear(W@self.B*self.max2,W@wrench,bounds=(0,1),tol=1e-10).x*self.max2
        return np.sqrt(np.clip(s,0,self.max2))
    def actual_acc(self,x):
        return Rotation.from_quat(x[6:10]).as_matrix()[:,2]*(self.B[0]@(x[13:17]**2))/self.m-G*E3
    def f(self,x,cmd):
        p,v,q,w,o=x[:3],x[3:6],x[6:10],x[10:13],x[13:17]
        T,*tau=self.B@(o**2); R=Rotation.from_quat(q).as_matrix()
        return np.r_[v,T/self.m*R[:,2]-G*E3,.5*qmul(q,np.r_[w,0.]),self.Jinv@(tau-cross(w,self.J@w)),(cmd-o)/np.where(cmd>=o,P['tau_up'],P['tau_down'])]
    def step(self,x,cmd,dt):
        k1=self.f(x,cmd); k2=self.f(x+dt/2*k1,cmd); k3=self.f(x+dt/2*k2,cmd); k4=self.f(x+dt*k3,cmd)
        y=x+dt/6*(k1+2*k2+2*k3+k4); y[6:10]/=np.linalg.norm(y[6:10]); return y
    def ctrl(self,x,u):
        R=Rotation.from_quat(x[6:10]).as_matrix(); w=x[10:13]
        F=self.m*(u+G*E3); b3=unit(F); b2=unit(cross(b3,np.array([1.,0.,0.]))); Rd=np.column_stack((cross(b2,b3),b2,b3))
        eR=.5*vee(Rd.T@R-R.T@Rd)
        tau=-KR*eR-KW*w+cross(w,self.J@w)
        return self.alloc(max(0.,F@R[:,2]),tau)

def smooth(t,T):
    s=np.clip(t/T,0,1); return 10*s**3-15*s**4+6*s**5,(30*s**2-60*s**3+30*s**4)/T,(60*s-180*s**2+120*s**3)/T**2

def ref(kind,t):
    if kind.startswith('hover'): return np.array([0.,0.,1.]),np.zeros(3),np.zeros(3)
    if kind=='circle':
        s,ds,dds=smooth(t,12.); a=2*np.pi*s; da=2*np.pi*ds; dda=2*np.pi*dds
        p=np.array([np.cos(a),np.sin(a),1.5]); v=np.array([-np.sin(a),np.cos(a),0])*da; acc=np.array([-np.cos(a),-np.sin(a),0])*da**2+np.array([-np.sin(a),np.cos(a),0])*dda
        return p,v,acc
    if kind=='climb': start,end,T=np.array([0.,0.,1.]),np.array([0.,0.,2.]),4.
    elif kind=='horizontal': start,end,T=np.array([0.,0.,1.5]),np.array([3.,1.,1.5]),6.
    else: start,end,T=np.array([-2.,.48,1.5]),np.array([2.,.48,1.5]),7.
    s,ds,dds=smooth(t,T); d=end-start; return start+d*s,d*ds,d*dds

def barrier(p,v,u):
    r=p-OBS; h=r@r-D**2; dh=2*r@v
    return h,dh+LAM*h,2*v@v+2*r@u+2*LAM*dh+LAM**2*h

def qp_box(u0,p,v):
    # Exact Euclidean projection onto a box intersected with ONE halfspace.
    # KKT: u(lambda)=clip(u0+lambda*a); solve scalar monotone equation.
    r=p-OBS; a=2*r; b=-(2*v@v+4*LAM*r@v+LAM**2*(r@r-D**2))
    u=np.clip(u0,LO,HI)
    if a@u>=b-1e-10: return u,True
    extreme=np.where(a>=0,HI,LO)
    if a@extreme<b-1e-10: return extreme,False # diagnostic only, NOT safe fallback
    left,right=0.,1.
    while a@np.clip(u0+right*a,LO,HI)<b-1e-10 and right<1e12: right*=2
    for _ in range(44):
        mid=(left+right)/2
        if a@np.clip(u0+mid*a,LO,HI)>=b: right=mid
        else: left=mid
    return np.clip(u0+right*a,LO,HI),True

CASES=[('E00_hover','hover',False,False,False,5.),('E01_loaded_hover','hover_loaded',True,False,False,5.),('E02_climb','climb',False,False,False,8.),('E03_horizontal','horizontal',False,False,False,10.),('E04_circle','circle',False,False,False,16.),('E05a_nominal_obstacle','obstacle',False,False,False,14.),('E05b_reduced_HOCBF','obstacle',False,True,True,14.),('E05c_full_HOCBF','obstacle',False,True,False,14.)]

def simulate(case,dt):
    name,kind,loaded,safe,reduced,T=case; pl=Plant(loaded); x=pl.init(ref(kind,0)[0]); rows=[]; ns=round(DT_CTL/dt)
    for k in range(round(T/DT_CTL)):
        t=k*DT_CTL; pd,vd,ad=ref(kind,t); u0=ad-KP*(x[:3]-pd)-KV*(x[3:6]-vd)
        u,ok=qp_box(u0,x[:3],x[3:6]) if safe else (np.clip(u0,LO,HI),True)
        cmd=pl.ctrl(x,u) if not reduced else None
        # Log actual plant safety at EACH integration substep (not only control ticks).
        for j in range(ns):
            tj=t+j*dt; pr,_,_=ref(kind,tj); acc=u if reduced else pl.actual_acc(x)
            if kind=='obstacle': h,psi1,psi2=barrier(x[:3],x[3:6],acc); residual=barrier(x[:3],x[3:6],u)[2]; clearance=np.linalg.norm(x[:3]-OBS)-D
            else: h=psi1=psi2=residual=clearance=np.nan
            rows.append(np.r_[tj,x[:3],pr,x[3:6],u,acc,x[13:17] if not reduced else np.full(4,np.nan),h,psi1,psi2,residual,clearance,float(ok),np.linalg.norm(u-np.clip(u0,LO,HI)),float(np.any(cmd>=P['omega_max']-1e-3) or np.any(cmd<=1e-3)) if not reduced else np.nan])
            if reduced: x[:3]+=dt*x[3:6]+.5*dt**2*u; x[3:6]+=dt*u
            else: x=pl.step(x,cmd,dt)
    # terminal sample at exact endpoint
    a=np.array(rows); pd=ref(kind,T)[0]; err=np.linalg.norm(a[:,1:4]-a[:,4:7],axis=1)
    obs=kind=='obstacle'; hmin=float(min(np.min(a[:,20]),barrier(x[:3],x[3:6],u)[0])) if obs else None
    # positions and barriers indexed by named columns below
    result=dict(case=name,model='double_integrator' if reduced else 'full_nonlinear',mass_kg=pl.m,rmse_m=float(np.sqrt(np.mean(err**2))),max_error_m=float(err.max()),final_error_m=float(np.linalg.norm(x[:3]-pd)),acc_rmse_mps2=float(np.sqrt(np.mean(np.sum((a[:,13:16]-a[:,10:13])**2,axis=1)))),min_h_m2=hmin,min_clearance_m=float(min(a[:,24].min(),np.linalg.norm(x[:3]-OBS)-D)) if obs else None,min_actual_psi2=float(a[:,22].min()) if obs else None,min_command_psi2_at_ticks=float(a[::ns,23].min()) if obs else None,actual_psi2_violation_pct=float(100*np.mean(a[:,22]<-1e-6)) if obs else None,feasible_pct=float(100*np.mean(a[::ns,25])),intervention_pct=float(100*np.mean(a[::ns,26]>1e-6)),motor_saturation_pct=float(100*np.mean(a[::ns,27])) if not reduced else None,goal_reached=bool(np.linalg.norm(x[:3]-pd)<.10),sampled_clearance_pass=bool(hmin>=-1e-8) if obs else None)
    return a,result

COLS='t,px,py,pz,refx,refy,refz,vx,vy,vz,ux,uy,uz,ax,ay,az,omega1,omega2,omega3,omega4,h,psi1,psi2_actual,psi2_command,clearance,qp_feasible,intervention,motor_command_saturated'

def plots(data,out):
    fig,ax=plt.subplots(figsize=(8,4.5))
    for name,a in data.items():
        if 'obstacle' not in name and 'HOCBF' not in name: ax.plot(a[:,0],np.linalg.norm(a[:,1:4]-a[:,4:7],axis=1),label=name)
    ax.set(xlabel='Time [s]',ylabel='Position error [m]',title='Phase 0 | nominal tracking'); ax.legend(fontsize=8); ax.grid(alpha=.3); fig.tight_layout(); fig.savefig(out/'tracking.png',dpi=180); plt.close(fig)
    fig,ax=plt.subplots(figsize=(7,5))
    for name,a in data.items():
        if 'E05' in name: ax.plot(a[:,1],a[:,2],label=name)
    ax.add_patch(plt.Circle(OBS[:2],D,fill=False,linestyle='--',color='black',label='Safety sphere at z=1.5 m')); ax.set(xlabel='x [m]',ylabel='y [m]',title='Single obstacle | horizontal projection',aspect='equal'); ax.grid(alpha=.3); ax.legend(fontsize=8); fig.tight_layout(); fig.savefig(out/'obstacle_paths.png',dpi=180); plt.close(fig)
    fig,ax=plt.subplots(figsize=(8,4.5))
    for name,a in data.items():
        if 'E05' in name: ax.plot(a[:,0],a[:,24],label=name)
    ax.axhline(0,color='black',ls='--'); ax.set(xlabel='Time [s]',ylabel='Safety clearance [m]',title='True clearance relative to safety sphere'); ax.grid(alpha=.3); ax.legend(fontsize=8); fig.tight_layout(); fig.savefig(out/'clearance.png',dpi=180); plt.close(fig)
    fig,ax=plt.subplots(figsize=(8,4.5))
    a=data['E05c_full_HOCBF']; ax.plot(a[:,0],a[:,22],label='Actual acceleration'); ax.plot(a[:,0],a[:,23],label='Virtual command'); ax.axhline(0,color='black',ls='--'); ax.set(xlabel='Time [s]',ylabel='HOCBF residual [m²/s²]',title='Full plant | actual vs virtual HOCBF residual'); ax.legend(); ax.grid(alpha=.3); fig.tight_layout(); fig.savefig(out/'barrier_residual.png',dpi=180); plt.close(fig)

def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--dt',type=float,default=.0025); ap.add_argument('--out',type=Path,default=ROOT/'results'); args=ap.parse_args(); dt=args.dt
    if dt<=0 or not np.isclose(round(DT_CTL/dt)*dt,DT_CTL): raise ValueError('dt must divide 0.01 s')
    out=args.out; out.mkdir(parents=True,exist_ok=True); data={}; metrics=[]
    for case in CASES:
        a,m=simulate(case,dt); data[case[0]]=a; metrics.append(m); np.savetxt(out/(case[0]+'.csv'),a,delimiter=',',header=COLS,comments='',fmt='%.9g'); print(case[0], 'RMSE',round(m['rmse_m'],5),'min clearance',m['min_clearance_m'],'goal',m['goal_reached'],flush=True)
    with (out/'summary.csv').open('w',newline='') as f:
        wr=csv.DictWriter(f,fieldnames=list(metrics[0])); wr.writeheader(); wr.writerows(metrics)
    facts={}
    for loaded in (False,True):
        pl=Plant(loaded); facts[str(loaded)]={'mass_kg':pl.m,'hover_speeds_rad_s':pl.hover.tolist(),'hover_wrench':(pl.B@(pl.hover**2)).tolist(),'inertia_eigenvalues':np.linalg.eigvalsh(pl.J).tolist(),'allocation_rank':int(np.linalg.matrix_rank(pl.B)),'thrust_weight':4*P['kf']*P['omega_max']**2/(pl.m*G),'max_vertical_acceleration_mps2':4*P['kf']*P['omega_max']**2/pl.m-G,'hover_dynamics_max_abs':float(np.max(np.abs(pl.f(pl.init([0,0,1]),pl.hover))))}
    (out/'physical_checks.json').write_text(json.dumps(facts,indent=2)); (out/'config.json').write_text(json.dumps({'dt':dt,'control_dt':DT_CTL,'KP':KP.tolist(),'KV':KV.tolist(),'KR':KR.tolist(),'KW':KW.tolist(),'u_min':LO.tolist(),'u_max':HI.tolist(),'lambda1':LAM,'lambda2':LAM,'obstacle_center':OBS.tolist(),'safety_radius':D},indent=2)); plots(data,out)
if __name__=='__main__': main()
