"""Persistent spatial visibility graph; static cylinder class, scan-only map.
Planning uses per-track padding and exact segment/disk checks, not ground truth.
The static geometry is not a guarantee of dynamic reachability.
"""
import numpy as np
from scipy.sparse.csgraph import dijkstra
LO=np.array([-4.20,-3.80]); HI=np.array([4.20,3.80])

def clear(a,b,obs,rad):
    if not len(obs):return True
    d=b-a;v=d@d
    q=np.clip((obs-a)@d/max(v,1e-15),0.,1.)
    return bool(np.all(np.linalg.norm(a+q[:,None]*d-obs,axis=1)>=rad-1e-8))

def route_search(p,g,obs,rad,hard):
    # Only the initial edge may escape a soft planning buffer, never the hard one.
    near=np.linalg.norm(obs-p,axis=1)<rad-1e-8
    def start_ok(q):
        return clear(p,q,obs,rad) or (near.any() and np.all((p-obs[near])@(q-p)>=-1e-9) and clear(p,q,obs,np.where(near,hard,rad)))
    if np.any(g<LO) or np.any(g>HI):return np.empty((0,2))
    if start_ok(g):return np.array([p,g])
    nodes=[p,g];nang=24
    for o,r in zip(obs,rad):
        for a in np.linspace(0,2*np.pi,nang,endpoint=False):
            q=o+(r/np.cos(np.pi/nang)+.025)*np.array([np.cos(a),np.sin(a)])
            if np.all(q>=LO) and np.all(q<=HI) and np.all(np.linalg.norm(obs-q,axis=1)>=rad):nodes.append(q)
    nodes=np.array(nodes);n=len(nodes);mat=np.zeros((n,n))
    # Vectorized edges from each node; avoids O(n^2) Python calls.
    for i in range(n-1):
        a=nodes[i];b=nodes[i+1:];d=b-a;den=np.sum(d*d,axis=1);ok=den>1e-12
        if len(obs):
            dif=obs-a;frac=np.clip((d@dif.T)/np.maximum(den[:,None],1e-15),0,1)
            dist=np.linalg.norm(a[None,None,:]+frac[:,:,None]*d[:,None,:]-obs[None,:,:],axis=2)
            ok &= np.all(dist>=rad-1e-8,axis=1)
        if i==0:ok=np.array([start_ok(q) for q in b]) & (den>1e-12)
        mat[i,i+1:]=np.where(ok,np.sqrt(den),0.)
    dist,pr=dijkstra(mat+mat.T,directed=False,indices=0,return_predecessors=True)
    if not np.isfinite(dist[1]):return np.empty((0,2))
    ids=[1];i=1
    while i!=0:i=int(pr[i]);ids.append(i)
    return nodes[ids[::-1]]

class StaticPlanner:
    def __init__(self,c):
        self.c=c;self.route=None;self.goal=None;self.t0=0.;self.plan_count=0;self.cursor=0;self.waiting=False;self.last_status='NEW';self.last_reason='NEW';self.last_map=None;self.p=None
    def update(self,p,g,tr,t,margin=None):
        p=np.asarray(p,float);g=np.asarray(g,float);self.p=p[:2].copy();obs=tr[:,:2]
        hard=self.c['cylinder_radius_m']+self.c['uav_envelope_m']+tr[:,4]+self.c['assumed_position_tube_m']+self.c['assumed_interstep_position_error_m']+.015
        rad=self.c['cylinder_radius_m']+self.c['uav_envelope_m']+tr[:,4]+(self.c['planner_margin_m'] if margin is None else margin)
        rad=np.maximum(rad,hard+.015)
        reason=None
        if self.goal is None or np.linalg.norm(g-self.goal)>1e-8 or self.route is None:reason='NEW_GOAL'
        elif self.last_map is None or self.last_map.shape!=tr[:,[0,1,4,7]].shape or not np.allclose(self.last_map,tr[:,[0,1,4,7]],atol=1e-6):reason='MAP_UPDATE'
        elif len(self.route)<2:reason='NO_ROUTE_RETRY' if t-self.t0>=1. else None
        else:
            while self.cursor+1<len(self.route)-1 and np.linalg.norm(p[:2]-self.route[self.cursor+1])<.14:self.cursor+=1
            # Skip a waypoint only if the entire shortcut is clear.
            for j in range(len(self.route)-1,self.cursor+1,-1):
                if clear(p[:2],self.route[j],obs,rad):self.cursor=j-1;break
            q=self.route[min(self.cursor+1,len(self.route)-1)]
            if not clear(p[:2],q,obs,rad):
                near=np.linalg.norm(obs-p[:2],axis=1)<rad-1e-8
                if not (near.any() and np.all((p[:2]-obs[near])@(q-p[:2])>=-1e-9) and clear(p[:2],q,obs,np.where(near,hard,rad))):reason='EDGE_INVALID'
        if reason:
            self.goal=g.copy();self.last_map=tr[:,[0,1,4,7]].copy();self.t0=float(t);self.plan_count+=1;self.last_reason=reason;self.cursor=0
            self.route=route_search(p[:2],g[:2],obs,rad,hard)
            if len(self.route)<2:self.route=p[None,:2].copy()
        self.waiting=bool(len(self.route)<2);self.last_status='NO_STATIC_ROUTE' if self.waiting else 'STATIC_ROUTE'
        return np.r_[self.route[min(self.cursor+1,len(self.route)-1)],g[2]]
    def suffix(self,t):return self.route[self.cursor+1:].copy()
    def references(self,t,n,dt=.1):
        # Track a spatial path at a nominal 0.55m/s, not an expiring time schedule.
        pts=np.vstack([self.p,self.suffix(t)]);out=[];q=pts[0].copy();i=1
        for _ in range(n):
            step=.55*dt
            while i<len(pts):
                d=pts[i]-q;l=np.linalg.norm(d)
                if l<=step:q=pts[i].copy();step-=l;i+=1
                else:q=q+step*d/l;break
            out.append(q.copy())
        return np.array(out)
