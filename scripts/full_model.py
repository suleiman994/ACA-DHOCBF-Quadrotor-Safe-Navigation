"""Candidate rigid aggregate model. Original controller code is imported unchanged.
Not an exact model of native Gazebo motor drag, rotor joint dynamics or grasp reset.
"""
from pathlib import Path
import sys,json,itertools
import numpy as np
from scipy.linalg import expm,solve_discrete_are,eigh,cholesky
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'comparison'))
import benchmark as b
A=json.loads((R/'reference/mass_audit.json').read_text())
G=9.81; DT=.02
ROTOR=np.array([[.174,-.174,.06],[-.174,.174,.06],[.174,.174,.06],[-.174,-.174,.06]])
SIGN=np.array([-1,-1,1,1]) # reaction torque opposite CCW/CW, native rotor index order
class Plant:
    def __init__(self,loaded=False):
        self.loaded=loaded;d=A['loaded_assumed' if loaded else 'unloaded'];self.m=d['mass_kg'];self.com=np.array(d['com_base_link_m']);self.J=np.array(d['inertia_about_com_kg_m2']);self.Jinv=np.linalg.inv(self.J)
        r=ROTOR-self.com;kf=A['motor']['k_f'];km=A['motor']['k_m'];self.B=np.vstack([np.full(4,kf),kf*r[:,1],-kf*r[:,0],km*SIGN]);self.Binv=np.linalg.inv(self.B);self.hover=np.sqrt(self.Binv@np.array([self.m*G,0,0,0]));self.pars=b.params(self)
    def to_com(self,raw):
        x=np.array(raw,float);R=b.rot(x[6:10]);x[:3]+=R@self.com;x[3:6]+=R@np.cross(x[10:13],self.com);x[13:17]=abs(x[13:17]);return x
    def step(self,x,u,dt=.001):return b.step(x,u,*self.pars[:4],dt)
    def init(self,p):return np.r_[p,np.zeros(3),0.,0.,0.,1.,np.zeros(3),self.hover]

def matrices(pl):
    h=pl.hover;ms=[]
    for ts in itertools.product([.0125,.025],repeat=4):
        A=np.zeros((16,16));B=np.zeros((16,4));A[:3,3:6]=np.eye(3);A[3,7]=G;A[4,6]=-G;A[5,12:]=pl.B[0]*2*h*100/pl.m;A[6:9,9:12]=np.eye(3);A[9:12,12:]=pl.Jinv@pl.B[1:]@np.diag(2*h*100);A[12:,12:]=-np.diag(1/np.array(ts));B[12:]=np.diag(1/np.array(ts));E=expm(np.block([[A,B],[np.zeros((4,20))]])*DT);ms.append((E[:16,:16],E[:16,16:]))
    return ms

def design(pl):
    ms=matrices(pl);old=np.load(R/'comparison/results'/f'lqr_tuned_{int(pl.loaded)}.npz');j,r,wm=old['design'];A,B=ms[int(j)];Q=np.diag([8,8,12,4,4,5,5,5,1,.8,.8,.5,wm,wm,wm,wm]);Rr=np.eye(4)*r;P=solve_discrete_are(A,B,Q,Rr);K=np.linalg.solve(Rr+B.T@P@B,B.T@P@A);rho=max(float(np.sqrt(eigh((a-bb@K).T@P@(a-bb@K),P,eigvals_only=True)[-1])) for a,bb in ms)
    return K,P,rho

def controller(name,x,g,I,pl,K,warm=None):
    a,d,warm=b.nominal(name,x,g,I,pl,pl.pars,K,warm);cmd=np.clip(pl.hover-100*K@b.xi(x,a,pl.hover),0,1000) if d else b.ctrl(x,a,*[pl.m,pl.J,pl.Binv]);return cmd,a,d,warm
