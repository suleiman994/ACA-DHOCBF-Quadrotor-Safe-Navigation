"""PROPOSED cylinder extension of frozen V1, offline nominal-model only.
No Gazebo certificate; never used automatically by the commissioning probe.
Conservative common radius 0.70 = max cylinder radius 0.30 + assumed UAV envelope 0.40.
Ideal horizontal center-range detector. No occlusion or sensor error; walls/tables outside this barrier.
"""
import numpy as np
from scipy.linalg import cholesky
from full_model import b,Plant,design,matrices
import backup_mission as bm

def project(x):
    y=x.copy();y[...,2]=0;return y

def waypoint(x,goal,known,margin=.14):
    # Known is an N x 2 array of centers returned by ideal perception only.
    obs=np.column_stack([known,np.zeros(len(known))]);w=b.waypoint(project(x[:3]),project(goal),obs,margin);w[2]=goal[2];return w

def check(path,prev,known,origin,m):
    obs=np.column_stack([known,np.zeros(len(known))]);return bm.check(project(path),project(prev),obs,project(origin),m)

def terminal_design(pl,K,P,rho):
    # Same local rigid-model remainder construction as original V1. Not native Gazebo dynamics.
    if rho>=1:return None
    import itertools
    L=cholesky(P);Li=np.linalg.inv(L);lo,hi=np.linalg.eigvalsh(P)[[0,-1]];h=pl.hover;modes=[]
    for ts in itertools.product([.0125,.025],repeat=4):
        A=np.zeros((16,16));B=np.zeros((16,4));A[:3,3:6]=np.eye(3);A[3,7]=9.81;A[4,6]=-9.81;A[5,12:]=pl.B[0]*2*h*100/pl.m;A[6:9,9:12]=np.eye(3);A[9:12,12:]=pl.Jinv@pl.B[1:]@np.diag(2*h*100);A[12:,12:]=-np.diag(1/np.array(ts));B[12:]=np.diag(1/np.array(ts));modes.append((A,B))
    a=max(np.linalg.eigvalsh((L@A@Li+(L@A@Li).T)/2)[-1] for A,B in modes);f=max(np.linalg.norm(L@B@K@Li,2) for A,B in modes);H=.02;E=np.exp(max(0,a)*H);M=E*(1+f*H)
    Lt=np.linalg.norm(pl.B[0]*2*h*100/pl.m);cv=9.81+Lt/2+pl.B[0,0]*1e4/pl.m;cw=np.linalg.norm(pl.Jinv@pl.B[1:],2)*1e4+np.linalg.norm(pl.Jinv,2)*np.linalg.norm(pl.J,2);c=np.sqrt(cv**2+cw**2+.375**2);C=4*M*M*np.sqrt(hi)*c/lo*H*E
    slack=min(h.min(),1000-h.max());gain=max(100*np.max(np.linalg.norm(K@Li,axis=1)),100*np.max(np.linalg.norm(Li[12:],axis=1)));r=min((1-rho)/(2*C),np.sqrt(lo)/(4*M),slack/(2*gain));dp=np.linalg.norm(Li[:3],2)*r
    return dict(L=L,r=float(r),dp=float(dp),nominal_contraction=float(rho+C*r),C=float(C))

def backup(x,prev,target,known,origin,pl,K,term):
    if term is None:return False,0
    if np.linalg.norm(target[:2]-origin[:2])>2.4-.84:return False,0
    if len(known) and np.min(np.linalg.norm(known-target[:2],axis=1))<.84:return False,0
    y=x.copy();old=prev.copy()
    for k in range(150):
        if np.linalg.norm(term['L']@b.xi(y,target,pl.hover))<=term['r'] and np.linalg.norm(old-target)<=term['dp']:return True,k
        path,_=b.rollout(y,target,True,pl.pars,pl.hover,K)
        if not check(path,old,known,origin,pl.m):return False,k
        old=y[:3].copy();y=path[-1].copy()
    return False,150

class SafetyFilter:
    """Original accept/reject plus stored LQR logic. Actual mismatch causes rejection, not safety claim."""
    def __init__(self,pl,K,P,rho,x):
        self.pl=pl;self.K=K;self.term=terminal_design(pl,K,P,rho);self.prev=x[:3].copy();self.target=None;self.origin=None;self.known0=None
    def choose(self,x,a,direct,known,mode='backup',forced=False):
        pl=self.pl;K=self.K;prev=self.prev
        if mode=='nominal':return a,direct,False
        if not forced:
            br=np.clip(-2.2*x[3:6],-2,2);candidates=[(a,direct),(br,False)]
            if mode=='hocbf':
                candidates.extend([(np.zeros(3),False),(np.clip(-5*x[3:6],-2,2),False),(x[:3].copy(),True)])
                for th in np.linspace(0,2*np.pi,12,endpoint=False):candidates.append((np.clip(br+np.array([1.5*np.cos(th),1.5*np.sin(th),0]),-2,2),False))
            for ac,d in candidates:
                path,_=b.rollout(x,ac,d,pl.pars,pl.hover,K)
                if not check(path,prev,known,x[:3],pl.m):continue
                if mode=='hocbf':return ac,d,False
                end=path[-1];v=end[3:6]
                for target in (end[:3]+.2*v,end[:3],end[:3]-.2*v):
                    if backup(end,x[:3],target,known,x[:3],pl,K,self.term)[0]:
                        self.target=target.copy();self.origin=x[:3].copy();self.known0=known.copy();return ac,d,False
        if mode!='backup' or self.target is None:raise RuntimeError('No certified nominal-model backup; do not advance simulation')
        path,_=b.rollout(x,self.target,True,pl.pars,pl.hover,K)
        if not check(path,prev,known,x[:3],pl.m) or not check(path,prev,self.known0,self.origin,pl.m):raise RuntimeError('Stored nominal-model backup invalidated; do not advance simulation')
        return self.target.copy(),True,True
    def update_history(self,x_before):self.prev=x_before[:3].copy()
