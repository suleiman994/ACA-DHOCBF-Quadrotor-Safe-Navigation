"""Space-time reference planner. Nominal prediction only, never a safety certificate.
Uses scan tracks, known room bounds and speed limits, not world geometry.
"""
import numpy as np
from numba import njit
from crowd_planner import LO, HI

@njit(cache=True)
def edge_ok(p,q,a,b,r,hard):
    for i in range(len(a)):
        x0=p[0]-a[i,0];x1=p[1]-a[i,1];d0=q[0]-b[i,0]-x0;d1=q[1]-b[i,1]-x1
        dd=d0*d0+d1*d1;dot=x0*d0+x1*d1
        s=0. if dd<1e-12 else max(0.,min(1.,-dot/dd))
        v0=x0+s*d0;v1=x1+s*d1;dist=np.sqrt(v0*v0+v1*v1);initial=np.sqrt(x0*x0+x1*x1)
        if dist<r[i]-1e-8:
            # Permit escape from the planning buffer, not from the hard envelope.
            if initial>=r[i] or dist<hard[i]-1e-8 or dot< -1e-9:return False
    return True

@njit(cache=True)
def search(p,g,xy,centers,r,hard,nx,ny,dt,h):
    # Finite-horizon dynamic programming: time increases on every edge (including wait).
    # A goal can be reached at any layer; otherwise choose best reachable frontier.
    n=len(xy);H=len(centers)-1
    cost=np.full((H+1,n),np.inf);parent=np.full((H+1,n),-1,np.int32)
    for i in range(n):
        if np.linalg.norm(xy[i]-p)<=.42 and edge_ok(p,xy[i],centers[0],centers[1],r,hard):
            cost[1,i]=np.linalg.norm(xy[i]-p)+.04
    best_i=-1;best_k=-1;best=np.inf;goal_i=-1;goal_k=-1
    for k in range(1,H):
        for i in range(n):
            if not np.isfinite(cost[k,i]):continue
            q=xy[i];d=np.linalg.norm(q-g)
            # Goal proximity and a verified last segment at the appropriate time.
            if d<=.36 and edge_ok(q,g,centers[k],centers[k+1],r,hard):
                val=cost[k,i]+d+.04
                if goal_i<0 or val<best:goal_i=i;goal_k=k;best=val
            if goal_i<0:
                val=d+ .12*cost[k,i]+.008*k
                if val<best:best=val;best_i=i;best_k=k
            if goal_i>=0 and cost[k,i]>best:continue
            ix=i//ny;iy=i%ny
            for dx in range(-1,2):
                for dy in range(-1,2):
                    jx=ix+dx;jy=iy+dy
                    if jx<0 or jx>=nx or jy<0 or jy>=ny:continue
                    j=jx*ny+jy;nd=cost[k,i]+np.sqrt((xy[j,0]-q[0])**2+(xy[j,1]-q[1])**2)+.04
                    if nd>=cost[k+1,j]:continue
                    if edge_ok(q,xy[j],centers[k],centers[k+1],r,hard):cost[k+1,j]=nd;parent[k+1,j]=i
        # Prefer earliest feasible goal, not a future route that waits indefinitely.
        if goal_i>=0:break
    if goal_i>=0:best_i=goal_i;best_k=goal_k
    if best_i<0:return np.empty((0,2)),False
    route=np.empty((best_k+1+(1 if goal_i>=0 else 0),2));route[0]=p
    if goal_i>=0:route[-1]=g
    i=best_i
    for k in range(best_k,0,-1):
        route[k]=xy[i];i=parent[k,i]
    return route,goal_i>=0

class TimePlanner:
    def __init__(self,c):
        self.c=c; self.dt=.5;self.step=.25;self.horizon=36
        gx=np.linspace(LO[0],HI[0],int(np.ceil((HI[0]-LO[0])/self.step))+1)
        gy=np.linspace(LO[1],HI[1],int(np.ceil((HI[1]-LO[1])/self.step))+1)
        xx,yy=np.meshgrid(gx,gy,indexing='ij');self.xy=np.c_[xx.ravel(),yy.ravel()];self.nx=len(gx);self.ny=len(gy)
        self.route=None;self.t0=-np.inf;self.last_status='NEW';self.plan_count=0;self.goal=None;self.waiting=False;self.cursor=0;self.last_reason='NEW';self.kind='NEW'
    def predictions(self,tr):
        # Nominal extrapolation only. For an inferred line, reflect at inferred interval endpoints.
        # These forecasts are never passed to the safety filter as certified bounds.
        ts=np.arange(self.horizon+1)*self.dt;pos=tr[None,:,:2]+ts[:,None,None]*tr[None,:,2:4]
        for i,o in enumerate(tr):
            if len(o)>=13 and o[8]>=0:
                ax=int(o[8]);lo,hi=o[11:13];pos[:,i,ax]=np.clip(o[ax],o[9],o[10]);width=hi-lo
                if width>1e-6:
                    q=np.mod(pos[:,i,1-ax]-lo,2*width);pos[:,i,1-ax]=lo+np.minimum(q,2*width-q)
                else:pos[:,i,1-ax]=lo
        return np.ascontiguousarray(pos)
    def sample(self,t):
        a=np.clip((t-self.t0)/self.dt,0,len(self.route)-1);i=int(a);j=min(i+1,len(self.route)-1)
        return (1-(a-i))*self.route[i]+(a-i)*self.route[j]
    def suffix(self,t):
        i=min(len(self.route)-1,max(0,int((t-self.t0)/self.dt)))
        # Only expose the contiguous moving prefix, not waypoints after a scheduled wait.
        j=i+1
        while j<len(self.route) and np.linalg.norm(self.route[j]-self.route[j-1])>=.025:j+=1
        return self.route[i+1:j].copy()
    def references(self,t,n,dt=.1):
        return np.array([self.sample(t+(j+1)*dt) for j in range(n)])
    def update(self,p,g,tr,t,margin=None):
        p=np.asarray(p,float);g=np.asarray(g,float);tr=np.asarray(tr,float);cc=self.predictions(tr)
        hard=self.c['cylinder_radius_m']+self.c['uav_envelope_m'];m=self.c['planner_margin_m'] if margin is None else margin
        rr=np.full(len(tr),hard+m)+tr[:,4];hh=np.full(len(tr),hard)+tr[:,4]
        reason=None
        if self.route is None or self.goal is None or np.linalg.norm(g-self.goal)>1e-8:reason='NEW_GOAL'
        elif t>=self.t0+(len(self.route)-1)*self.dt-1e-8:reason='ROUTE_EXPIRED'
        elif np.linalg.norm(p[:2]-self.sample(t))>.55:reason='TRACKING_DEVIATION'
        else:
            a=p[:2]
            for j in range(4):
                q=self.sample(t+(j+1)*self.dt)
                if not edge_ok(a,q,cc[j],cc[j+1],rr,hh):reason='UPDATED_FORECAST';break
                a=q
        if reason is not None:
            self.t0=t;self.goal=g.copy();self.plan_count+=1;self.last_reason=reason
            distance=np.linalg.norm(g[:2]-p[:2]);n=max(1,int(np.ceil(distance/.34)))
            direct=np.linspace(p[:2],g[:2],n+1)
            if n<=self.horizon and np.all(g[:2]>=LO) and np.all(g[:2]<=HI) and all(edge_ok(direct[i],direct[i+1],cc[i],cc[i+1],rr,hh) for i in range(n)):
                self.route=direct;self.kind='DIRECT_TIMED_ROUTE'
            else:
                self.route,ok=search(p[:2],g[:2],self.xy,cc,rr,hh,self.nx,self.ny,self.dt,self.step)
                self.kind='TIMED_GOAL_ROUTE' if ok else ('TIMED_FRONTIER' if len(self.route)>1 else 'NO_TIMED_ROUTE')
                if not len(self.route):self.route=p[None,:2].copy()
        i=min(len(self.route)-1,max(0,int((t-self.t0+1e-8)/self.dt)));self.cursor=i
        self.waiting=(i+1>=len(self.route) or np.linalg.norm(self.route[i+1]-self.route[i])<.025)
        if self.waiting:
            q=self.route[i].copy();self.last_status='TIMED_WAIT' if i+1<len(self.route) else 'NO_TIMED_ROUTE'
        else:
            q=self.route[i+1].copy();self.last_status=self.kind
            d=q-self.route[i]
            if i+2<len(self.route):
                e=self.route[i+2]-q
                if np.linalg.norm(e)>.025 and d@e>=.92*np.linalg.norm(d)*np.linalg.norm(e) and np.linalg.norm(self.route[i+2]-p[:2])<=.75:
                    mid=(p[:2]+self.route[i+2])/2
                    if edge_ok(p[:2],mid,cc[0],cc[1],rr,hh) and edge_ok(mid,self.route[i+2],cc[1],cc[2],rr,hh):q=self.route[i+2].copy()
        return np.r_[q,g[2]]
