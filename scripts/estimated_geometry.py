"""Common scan map/planner. Occupied endpoint cover, NOT certified free space."""
import time,threading,heapq
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
RES=.04; GRID=.06; LO=np.array([-4.20,-3.80]); HI=np.array([4.20,3.80]); HALF=RES/np.sqrt(2)
class SurfaceMap:
    def __init__(self):self.cells=set();self.points=np.empty((0,2));self.tree=None;self.version=0
    def add(self,points):
        cells=set(map(tuple,np.rint(np.asarray(points).reshape(-1,2)/RES).astype(int)));n=len(self.cells);self.cells.update(cells)
        if len(self.cells)!=n:self.points=np.array(sorted(self.cells),float)*RES;self.tree=cKDTree(self.points);self.version+=1
    def distance(self,p):
        p=np.asarray(p,float);return np.full(p.shape[:-1],20.) if self.tree is None else np.maximum(0.,self.tree.query(p)[0]-HALF)
    def segment(self,a,b,margin):
        n=max(1,int(np.ceil(np.linalg.norm(b-a)/.02)));s=a+np.linspace(0,1,n+1)[:,None]*(b-a);return bool(np.min(self.distance(s))>=margin+np.linalg.norm(b-a)/(2*n)-1e-9)
    def nearest(self,p):return None if self.tree is None else self.points[self.tree.query(p)[1]]
class Lidar:
    def __init__(self,node,pose):
        from gz.msgs10.laserscan_pb2 import LaserScan
        self.lock=threading.Lock();self.msg=None;self.last=-1.;self.map=SurfaceMap();self.pose=pose
        if not node.subscribe(LaserScan,'/research/lidar3d',self.cb):raise RuntimeError('LIDAR_INFRA: subscribe refused')
    def cb(self,m):
        with self.lock:self.msg=m
    def read(self,t):
        end=time.monotonic()+1.2
        while True:
            with self.lock:m=self.msg
            if m is not None:
                stamp=m.header.stamp.sec+1e-9*m.header.stamp.nsec
                if -.01<=t-stamp<=.22:break
            if time.monotonic()>end:raise RuntimeError('LIDAR_INFRA: scan absent/stale')
            time.sleep(.004)
        if stamp<=self.last+1e-9:return self.map
        self.last=stamp;n=int(m.count);v=int(m.vertical_count);r=np.asarray(m.ranges,float);a,e=np.meshgrid(m.angle_min+np.arange(n)*m.angle_step,m.vertical_angle_min+np.arange(v)*m.vertical_angle_step);a=a.ravel();e=e.ravel();ok=np.isfinite(r)&(r>=max(.15,m.range_min))&(r<=3.5);r=r[ok];a=a[ok];e=e[ok]
        local=np.c_[r*np.cos(e)*np.cos(a),r*np.cos(e)*np.sin(a),r*np.sin(e)];o,q=self.pose(stamp);p=Rotation.from_quat(q).apply(local)+o
        # Known fixture geometry (not obstacle positions). Keep elevated returns;
        # exclude floor, room walls handled separately, and task tabletop/pedestal.
        keep=(p[:,2]>.18)&(p[:,2]<3.48)&(abs(p[:,0])<4.83)&(abs(p[:,1])<4.33)
        for f in ([-2.4,0.],[2.4,0.]):keep&=~((abs(p[:,0]-f[0])<.57)&(abs(p[:,1]-f[1])<.47)&(p[:,2]<.93))
        self.map.add(p[keep,:2]);return self.map
class Planner:
    def __init__(self):self.route=None;self.version=-1;self.goal=None;self.t=-1.;self.status='NEW';self.cursor=0
    def search(self,p,g,m,margin=.53):
        if m.segment(p,g,margin):return np.array([p,g])
        xx=np.arange(LO[0],HI[0]+1e-9,GRID);yy=np.arange(LO[1],HI[1]+1e-9,GRID);X,Y=np.meshgrid(xx,yy,indexing='ij');pts=np.stack([X,Y],-1);free=m.distance(pts)>=margin+GRID/2;shape=free.shape
        # connect start and goal to nearby valid nodes by actual segment checks.
        flat=pts.reshape(-1,2);idx=lambda p:np.argsort(np.linalg.norm(flat-p,axis=1))[:40];start=[];end=set()
        hard=.4+.025+.008+.045
        for x in idx(p):
            ij=np.unravel_index(x,shape)
            if free[ij] and m.segment(p,pts[ij],max(hard,min(margin,float(m.distance(p))-.015))):start.append(ij)
        for x in idx(g):
            ij=np.unravel_index(x,shape)
            if free[ij] and m.segment(pts[ij],g,margin):end.add(ij)
        if not start or not end:return np.empty((0,2))
        cost={i:float(np.linalg.norm(pts[i]-p)) for i in start};parent={i:None for i in start};heap=[(c+np.linalg.norm(pts[i]-g),c,i) for i,c in cost.items()];heapq.heapify(heap);found=None
        while heap:
            _,c,i=heapq.heappop(heap)
            if c>cost[i]+1e-9:continue
            if i in end:found=i;break
            for di,dj in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
                j=(i[0]+di,i[1]+dj)
                if not(0<=j[0]<shape[0] and 0<=j[1]<shape[1] and free[j]):continue
                if di and dj and not(free[i[0]+di,i[1]] and free[i[0],i[1]+dj]):continue
                cc=c+GRID*np.hypot(di,dj)
                if cc<cost.get(j,np.inf):cost[j]=cc;parent[j]=i;heapq.heappush(heap,(cc+np.linalg.norm(pts[j]-g),cc,j))
        if found is None:return np.empty((0,2))
        q=[];i=found
        while i is not None:q.append(pts[i]);i=parent[i]
        raw=np.vstack([p,q[::-1],g]);route=[p];i=0
        while i<len(raw)-1:
            j=len(raw)-1
            while j>i+1 and not m.segment(raw[i],raw[j],margin):j-=1
            route.append(raw[j]);i=j
        return np.array(route)
    def update(self,p,g,m,t):
        p=np.asarray(p);g=np.asarray(g);margin=.53
        change=self.route is None or self.goal is None or np.linalg.norm(g-self.goal)>1e-8
        if not change and len(self.route)>1:
            while self.cursor<len(self.route)-2 and np.linalg.norm(p[:2]-self.route[self.cursor+1])<.15:self.cursor+=1
            for j in range(len(self.route)-1,self.cursor+1,-1):
                if m.segment(p[:2],self.route[j],margin):self.cursor=j-1;break
            change=not m.segment(p[:2],self.route[self.cursor+1],max(.478,min(margin,float(m.distance(p[:2]))-.015)))
        elif not change:change=t-self.t>=.5 or m.version!=self.version
        if change:
            self.route=self.search(p[:2],g[:2],m,margin);self.cursor=0;self.goal=g.copy();self.version=m.version;self.t=t
        self.status='ROUTE' if len(self.route)>1 else 'NO_ROUTE';return np.r_[self.route[self.cursor+1] if len(self.route)>1 else p[:2],g[2]]
