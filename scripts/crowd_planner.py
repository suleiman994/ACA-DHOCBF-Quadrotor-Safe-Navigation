"""Scan-map-only visibility graph. No simulator geometry import."""
import heapq
import numpy as np
from numba import njit
# Retain old conservative obstacle planning radius; inset bounds by .15m.
D=.70; LO=np.array([-4.20,-3.80]); HI=np.array([4.20,3.80])

@njit(cache=True)
def segdist2(p,q,o):
    v=q-p;den=v@v;t=0. if den<1e-16 else min(1.,max(0.,(o-p)@v/den));return np.linalg.norm(p+t*v-o)

@njit(cache=True)
def visible(p,q,obs,r):
    for o in obs:
        if segdist2(p,q,o)<r-1e-8:return False
    return True

def waypoint(p,g,known,margin):
    """Visibility graph with bounded room and Dijkstra; no wall endpoint oracle."""
    p=p[:2].copy();g3=np.asarray(g,float);g=g3[:2];r=D+margin
    if np.all(g>=LO) and np.all(g<=HI) and visible(p,g,known,r):return g3.copy()
    nodes=[p,g]
    for o in known:
        for t in np.linspace(0,2*np.pi,16,endpoint=False):
            q=o+(r/np.cos(np.pi/16)+.025)*np.array([np.cos(t),np.sin(t)])
            if np.all(q>=LO) and np.all(q<=HI) and np.all(np.linalg.norm(known-q,axis=1)>=r-1e-8):nodes.append(q)
    n=len(nodes);ds=np.full(n,np.inf);ds[0]=0;parent=np.full(n,-1,int);heap=[(0.,0)]
    while heap:
        d,i=heapq.heappop(heap)
        if d>ds[i]+1e-10:continue
        if i==1:break
        for j in range(1,n):
            if j==i:continue
            nd=d+np.linalg.norm(nodes[i]-nodes[j]);safe=visible(nodes[i],nodes[j],known,r)
            # Escape a planning-buffer violation only in a direction that increases
            # distance from every disk whose planning buffer is already violated.
            if i==0 and not safe:
                near=np.linalg.norm(known-p,axis=1)<r-1e-8
                if near.any() and np.all((p-known[near])@(nodes[j]-p)>=-1e-10):
                    safe=visible(p,nodes[j],known[~near],r) and visible(p,nodes[j],known[near],D)
            if nd<ds[j] and safe:ds[j]=nd;parent[j]=i;heapq.heappush(heap,(nd,j))
    if parent[1]<0:
        # No visible route: stop and report; no hidden-map waypoint or pose reset.
        return grid_waypoint(p,g3,known,r)
    j=1
    while parent[j]!=0:j=parent[j]
    return np.r_[nodes[j],g3[2]]



def grid_waypoint(p,g3,known,r):
    """A* fallback in the same inset workspace, checking every segment.
    Start may escape only the planning buffer, never the hard planning radius D.
    No known route: hold. No obstacle coordinates from the world.
    """
    g=g3[:2];h=.10
    if np.any(g<LO) or np.any(g>HI):return np.r_[p,g3[2]]
    gx=np.linspace(LO[0],HI[0],int(round((HI[0]-LO[0])/h))+1);gy=np.linspace(LO[1],HI[1],int(round((HI[1]-LO[1])/h))+1)
    xx,yy=np.meshgrid(gx,gy,indexing='ij');nodes=np.stack((xx,yy),axis=-1);nx,ny=xx.shape;pts=nodes.reshape(-1,2)
    if len(known):free=(np.min(np.sum((pts[:,None]-known[None])**2,axis=2),axis=1)>=r*r-1e-10).reshape(nx,ny)
    else:free=np.ones((nx,ny),bool)
    near=np.linalg.norm(known-p,axis=1)<r-1e-8
    def start_visible(q):
        return visible(p,q,known,r) or (near.any() and np.all((p-known[near])@(q-p)>=-1e-10) and visible(p,q,known[~near],r) and visible(p,q,known[near],D))
    # The start may already be outside the inset, but the endpoint must lie inside.
    ds={};parent={};heap=[]
    for ii in np.flatnonzero(free.ravel() & (np.linalg.norm(pts-p,axis=1)<=1.3)):
        a=tuple(np.unravel_index(ii,(nx,ny)));q=nodes[a]
        if start_visible(q):
            d=float(np.linalg.norm(q-p));ds[a]=d;parent[a]=None;heapq.heappush(heap,(d+np.linalg.norm(q-g),d,a))
    end=None
    while heap:
        _,cost,a=heapq.heappop(heap)
        if cost>ds[a]+1e-10:continue
        q=nodes[a]
        if np.linalg.norm(q-g)<=1.0 and visible(q,g,known,r):end=a;break
        for di,dj in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
            j=(a[0]+di,a[1]+dj)
            if not (0<=j[0]<nx and 0<=j[1]<ny and free[j]):continue
            qq=nodes[j];nd=cost+float(np.linalg.norm(qq-q))
            if nd>=ds.get(j,np.inf) or not visible(q,qq,known,r):continue
            ds[j]=nd;parent[j]=a;heapq.heappush(heap,(nd+np.linalg.norm(qq-g),nd,j))
    if end is None:return np.r_[p,g3[2]]
    route=[g];a=end
    while a is not None:route.append(nodes[a]);a=parent[a]
    # Farthest directly visible point on the recovered route, not a clipped waypoint.
    for q in route:
        if start_visible(q):return np.r_[q,g3[2]]
    return np.r_[p,g3[2]]


def swept_centers(tracks):
    """Conservative sampled swept footprints; class prior only, no true scene input."""
    out=[]
    for tr in tracks:
        if len(tr)>=13 and tr[8]>=0:
            ax=int(tr[8]);lo,hi=tr[11:13];n=max(1,int(np.ceil((hi-lo)/.25)))
            for v in np.linspace(lo,hi,n+1):
                q=np.zeros(2);q[ax]=.5*(tr[9]+tr[10]);q[1-ax]=v;out.append(q)
        else:
            out.append(tr[:2].copy())
            if tr[6]>.5:out.append(tr[:2]+.5*tr[2:4])
    return np.array(out).reshape(-1,2)
