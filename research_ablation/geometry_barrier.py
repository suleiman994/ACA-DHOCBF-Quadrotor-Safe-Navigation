"""Geometry-independent distance barrier, offline reference implementation.
No Gazebo integration. All obstacle covers or certified free cells are inputs;
this module does not certify free space from sensor returns.
"""
import numpy as np
from dataclasses import dataclass

@dataclass(frozen=True)
class Circle:
    center: tuple
    radius: float
    def __post_init__(self):
        if self.radius < 0 or len(self.center)!=2: raise ValueError('invalid circle')
    def distance(self,p):
        return max(0.,float(np.linalg.norm(np.asarray(p)-self.center))-self.radius)

@dataclass(frozen=True)
class Box:
    lo: tuple
    hi: tuple
    def __post_init__(self):
        if np.any(np.asarray(self.hi)<=self.lo): raise ValueError('invalid box')
    def distance(self,p):
        p=np.asarray(p);return float(np.linalg.norm(np.maximum(0.,np.maximum(np.asarray(self.lo)-p,p-np.asarray(self.hi)))))

class Polygon:
    """Simple closed polygon (vertices in boundary order, no self intersections)."""
    def __init__(self,vertices):
        self.v=np.array(vertices,float)
        if self.v.ndim!=2 or self.v.shape[1]!=2 or len(self.v)<3:raise ValueError('invalid polygon')
    def distance(self,p):
        p=np.asarray(p,float);a=self.v;b=np.roll(a,-1,axis=0);d=b-a
        t=np.clip(np.sum((p-a)*d,axis=1)/np.maximum(np.sum(d*d,axis=1),1e-30),0,1)
        dist=float(np.min(np.linalg.norm(a+t[:,None]*d-p,axis=1)))
        if dist<1e-12:return 0.
        inside=False
        for aa,bb in zip(a,b):
            if (aa[1]>p[1])!=(bb[1]>p[1]):
                x=aa[0]+(p[1]-aa[1])*(bb[0]-aa[0])/(bb[1]-aa[1]);inside^=bool(p[0]<x)
        return 0. if inside else dist

class ObstacleCover:
    """Closed forbidden-set union including exterior of rectangular workspace.
    Cover must contain every true obstacle for safety interpretation.
    """
    def __init__(self,lo,hi,objects):
        self.lo=np.array(lo,float);self.hi=np.array(hi,float);self.objects=tuple(objects)
        if np.any(self.hi<=self.lo):raise ValueError('invalid workspace')
    def distance(self,p):
        p=np.asarray(p,float);boundary=max(0.,float(np.min(np.r_[p-self.lo,self.hi-p])))
        return min([boundary]+[o.distance(p) for o in self.objects])

class CertifiedGrid:
    """Distance to union of all non-certified cells and the exterior.
    Free mask is an external certificate, NOT an occupancy probability threshold.
    Exact (up to floating point) point-to-closed-square distances.
    """
    def __init__(self,origin,resolution,free):
        self.lo=np.array(origin,float);self.res=float(resolution);self.free=np.array(free,bool,copy=True)
        if self.free.ndim!=2 or self.res<=0:raise ValueError('invalid grid')
        self.free.setflags(write=False);self.hi=self.lo+self.res*np.array(self.free.shape)
        self.blo=self.lo+self.res*np.argwhere(~self.free);self.bhi=self.blo+self.res
    def distance(self,p):
        p=np.asarray(p,float);d=max(0.,float(np.min(np.r_[p-self.lo,self.hi-p])))
        if len(self.blo):d=min(d,float(np.min(np.linalg.norm(np.maximum(0.,np.maximum(self.blo-p,p-self.bhi)),axis=1))))
        return d
    def extends(self,old):
        return bool(self.res==old.res and np.array_equal(self.lo,old.lo) and self.free.shape==old.free.shape and np.all(~old.free|self.free))

def barrier(scene,p,r=.4):
    return scene.distance(np.asarray(p)[:2])-r

def robust_residuals(scene,points,errors,r=.4,rho1=.35,rho2=.35):
    """Frozen scene, order [previous,current,next], independent position bounds.
    Conservative component-wise interval arithmetic using 1-Lipschitz distance.
    """
    h=np.array([barrier(scene,p,r) for p in points]);e=np.asarray(errors,float)
    if h.shape!=(3,) or e.shape!=(3,) or np.any(e<0) or not (0<rho1<1 and 0<rho2<1):raise ValueError('invalid history/errors')
    A=np.array([[0,1,0],[-rho1,1,0],[rho1*rho2,-rho1-rho2,1.]])
    return A@h-np.abs(A)@e

def segment_lower(scene,a,b,r=.4,subdivisions=8,position_error=0.,curve_error=0.):
    """1-Lipschitz midpoint bound for entire segment, minus tracking and arc errors."""
    a=np.asarray(a,float)[:2];b=np.asarray(b,float)[:2]
    if subdivisions<1 or position_error<0 or curve_error<0:raise ValueError('invalid bounds')
    length=np.linalg.norm(b-a);mid=[a+(i+.5)/subdivisions*(b-a) for i in range(subdivisions)]
    return min(barrier(scene,p,r) for p in mid)-length/(2*subdivisions)-position_error-curve_error

def terminal_history_lower(scene,target,position_radius,r=.4,rho1=.35,rho2=.35):
    """Sufficient geometric DHOCBF compatibility for all three positions in ball.
    Does NOT certify LQR nonlinear invariance or actuator limits.
    """
    return robust_residuals(scene,[target]*3,[position_radius]*3,r,rho1,rho2)
