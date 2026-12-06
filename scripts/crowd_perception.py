"""Scan-only perception. No import of crowd_world; no scene coordinates passed in.
Cylinder radius is a class prior, not obstacle locations. Imperfect cluster fits are logged.
"""
import math, time, threading
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares, linear_sum_assignment
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

class ScanTracker:
    def __init__(self, node, cfg, pose_at):
        from gz.msgs10.laserscan_pb2 import LaserScan
        self.pose_at=pose_at;self.c=cfg;self.lock=threading.Lock();self.scan=None;self.tracks=[];self.next_id=0;self.last=-1;self.last_stats={}
        if not node.subscribe(LaserScan,'/research/lidar3d',self.cb):raise RuntimeError('LIDAR_INFRA: subscription refused')
    def cb(self,m):
        with self.lock:self.scan=m
    def read(self,t,wait=.7):
        end=time.monotonic()+wait
        while True:
            with self.lock:m=self.scan
            if m is not None:
                stamp=m.header.stamp.sec+1e-9*m.header.stamp.nsec
                if -.02<=t-stamp<=self.c['scan_max_age_s']:break
            if time.monotonic()>end:raise RuntimeError('LIDAR_INFRA: scan absent or stale')
            time.sleep(.005)
        if stamp<=self.last+1e-9:return self.snapshot(t)
        self.last=stamp
        n=int(m.count);v=int(m.vertical_count);rr=np.array(m.ranges,float)
        if n<2 or v<1 or rr.size!=n*v:raise RuntimeError(f'LIDAR_INFRA: malformed scan {n}x{v}, {rr.size}')
        # Gazebo LaserScan rows are vertical channels, columns horizontal bearings.
        a=m.angle_min+np.arange(n)*m.angle_step;e=m.vertical_angle_min+np.arange(v)*m.vertical_angle_step
        aa,ee=np.meshgrid(a,e);a=aa.ravel();e=ee.ravel();mask=np.isfinite(rr)&(rr>=max(.15,m.range_min))&(rr<=self.c['detection_range_m'])
        rr=rr[mask];a=a[mask];e=e[mask];local=np.c_[rr*np.cos(e)*np.cos(a),rr*np.cos(e)*np.sin(a),rr*np.sin(e)]
        # Gazebo saved scans report the sensor-local pose, not the composed world pose.
        # The fixed mount is resolved from SDF and the base pose at the scan timestamp.
        origin,quat=self.pose_at(stamp)
        origin=np.asarray(origin,float);quat=np.asarray(quat,float)
        if not np.isfinite(origin).all() or np.linalg.norm(quat)<.9:raise RuntimeError('LIDAR_INFRA: invalid sensor world pose')
        pts=Rotation.from_quat(quat).apply(local)+origin
        # Known floor, room and task fixtures; not unknown cylinder positions.
        keep=(pts[:,2]>.18)&(pts[:,2]<3.48)&(np.abs(pts[:,0])<4.88)&(np.abs(pts[:,1])<4.38)
        for table in (np.array([-2.4,0]),np.array([2.4,0])):
            keep&=~((np.max(np.abs(pts[:,:2]-table),axis=1)<.50)&(pts[:,2]<.87))
        pts=pts[keep,:2]
        if len(pts):
            _,ii=np.unique(np.round(pts/.035).astype(int),axis=0,return_index=True);pts=pts[ii]
        detections=[];rad=self.c['cylinder_radius_m']
        if len(pts)>=4:
            pairs=cKDTree(pts).query_pairs(.14,output_type='ndarray');npt=len(pts)
            graph=coo_matrix((np.ones(len(pairs)*2), (np.r_[pairs[:,0],pairs[:,1]],np.r_[pairs[:,1],pairs[:,0]])),shape=(npt,npt)).tocsr() if len(pairs) else coo_matrix((npt,npt)).tocsr()
            _,labels=connected_components(graph,directed=False)
            for lab in np.unique(labels):
                z=pts[labels==lab]
                if len(z)<4:continue
                mean=z.mean(0);direction=mean-origin[:2];direction/=max(np.linalg.norm(direction),1e-9)
                guess=mean+rad*direction
                if np.max(np.ptp(z,axis=0))>2*rad+.18:
                    # Unmodelled surface: keep conservative local cover points rather than erase it.
                    for zz in z[::max(1,len(z)//8)]:detections.append((zz.copy(),.18,False))
                    continue
                fit=least_squares(lambda x:np.linalg.norm(z-x,axis=1)-rad,guess,bounds=(guess-.45,guess+.45),max_nfev=25)
                residual=float(np.sqrt(np.mean(fit.fun**2)))
                if residual<.045 and np.linalg.norm(fit.x-mean)<.34:detections.append((fit.x.copy(),max(.015,residual),True))
                else:detections.append((guess,.18,False))
        # Nearest-neighbour association; static/dynamic label is empirical, not certified.
        assigned=set();matched=set()
        if self.tracks and detections:
            expected=np.array([z['p']+z['v']*min(.5,max(0.,stamp-z['t'])) for z in self.tracks]);obs=np.array([z[0] for z in detections]);cost=np.linalg.norm(expected[:,None]-obs[None],axis=2);# A learned swept corridor remains in the map through occlusion.
            # Reacquire by consistent corridor membership, not extrapolated stale center alone.
            for i,tr in enumerate(self.tracks):
                strip=self.motion_strip(tr)
                if strip[0]<0 or stamp-tr['t']<=.5:continue
                ax=int(strip[0]);other=1-ax
                for j,(pp,er,fit) in enumerate(detections):
                    if not fit:continue
                    c=max(0.,strip[1]-pp[ax],pp[ax]-strip[2]);a=max(0.,strip[3]-pp[other],pp[other]-strip[4])
                    if c<=.06 and a<=.06:cost[i,j]=min(cost[i,j],.12+c+a)
            ii,jj=linear_sum_assignment(cost)
            for i,j in zip(ii,jj):
                if cost[i,j]>.38:continue
                tr=self.tracks[i];p,err,fit=detections[j];dt=stamp-tr['t'];vraw=(p-tr['p'])/max(dt,.05);speed=np.linalg.norm(vraw);vraw*=min(1.,self.c['max_obstacle_speed_mps']/max(speed,1e-9));tr['v']=.60*tr['v']+.40*vraw;tr['p']=p;tr['t']=stamp;tr['err']=err;tr['hits']+=1;tr['excursion']=max(tr.get('excursion',0.),float(np.linalg.norm(p-tr['anchor'])));tr['dynamic']=bool(tr['dynamic'] or np.linalg.norm(tr['v'])>.065 or tr['excursion']>.045);tr['fit']=fit;tr.setdefault("motion_samples",[]).append((p.copy(),err,fit,stamp));tr["motion_samples"]=tr["motion_samples"][-600:];assigned.add(j);matched.add(i)
        for j,(p,err,fit) in enumerate(detections):
            if j not in assigned:
                self.tracks.append(dict(id=self.next_id,p=p,v=np.zeros(2),t=stamp,err=err,hits=1,dynamic=False,fit=fit,first=stamp,anchor=p.copy(),excursion=0.,motion_samples=[(p.copy(),err,fit,stamp)]));self.next_id+=1
        # Retain established stationary tracks; prune stale unconfirmed/moving tracks.
        # This is an engineering tracker; pruning is not a certified free-space proof.
        self.tracks=[z for z in self.tracks if stamp-z['t']< (30. if self.stationary_candidate(z) else 1.2) or self.motion_strip(z)[0]>=0]
        self.last_stats=dict(stamp=stamp,points=int(len(pts)),detections=len(detections),tracks=len(self.tracks));return self.snapshot(t)
    def stationary_candidate(self,z):
        # A conditional class hypothesis, never a proof of future stationarity.
        return bool(z['fit'] and not z['dynamic'] and z['hits']>=7 and z['t']-z['first']>=.9 and z['excursion']<=.045)
    def motion_strip(self,z):
        # Explicit experiment prior: translating cylinders stay on a fixed world-axis line.
        # No positions, amplitudes, periods or phases from the world generator.
        # An observation-consistent hypothesis is NOT a proof of this future motion model.
        samples=z.get('motion_samples',[])
        if not z['dynamic'] or len(samples)<10 or not all(a[2] and a[1]<=.045 for a in samples):return (-1.,0.,0.,0.,0.)
        p=np.asarray([a[0] for a in samples]);span=np.ptp(p,axis=0);axis=int(np.argmin(span))
        if span[1-axis]<.25 or span[axis]>.075:return (-1.,0.,0.,0.,0.)
        # Intersection of measurement intervals under the fixed-axis assumption.
        e=np.asarray([max(self.c['assumed_center_error_m'],a[1]) for a in samples]);lo=float(np.max(p[:,axis]-e));hi=float(np.min(p[:,axis]+e))
        if lo>hi:return (-1.,0.,0.,0.,0.)
        # The maximum excursion diameter is a disclosed class prior, not the scene's track center or phase.
        # Every past observation bounds the entire future interval under this assumption.
        diameter=self.c.get('assumed_max_motion_excursion_m',2.30)
        along=p[:,1-axis];alo=float(np.max(along-e)-diameter);ahi=float(np.min(along+e)+diameter)
        if alo>ahi:return (-1.,0.,0.,0.,0.)
        # Conditional bounded-frequency sinusoidal motion class. A grid cell is enclosed
        # by a Lipschitz-in-frequency remainder; retain ALL measurement-consistent cells.
        # No true center, amplitude, frequency or phase is passed to the estimator.
        if len(samples)>=20 and samples[-1][3]-samples[0][3]>=4.0:
            cache=z.get('sweep_cache')
            if cache is None or cache[0]!=axis or samples[-1][3]-cache[1]>=1.0:
                ids=np.unique(np.linspace(0,len(samples)-1,min(len(samples),40)).astype(int));tt=np.asarray([samples[i][3] for i in ids]);tt-=.5*(tt[0]+tt[-1]);y=along[ids];E=e[ids]+.020
                grid=np.linspace(.25,.70,181);half=(grid[1]-grid[0])/2;Amax=diameter/2
                Mat=np.stack((np.ones((len(grid),len(tt))),np.sin(grid[:,None]*tt),np.cos(grid[:,None]*tt)),axis=2)
                Inv=np.linalg.pinv(Mat);theta=np.einsum('fij,j->fi',Inv,y);fit=np.einsum('fij,fj->fi',Mat,theta)
                err=E+Amax*half*np.abs(tt);res=fit-y;ok=np.linalg.norm(res,axis=1)<=np.linalg.norm(err)+1e-8
                # Componentwise interval for parameter estimation error: |A^+e|.
                bound=np.einsum('fij,j->fi',np.abs(Inv),err);amp=np.minimum(Amax,np.linalg.norm(theta[:,1:],axis=1)+np.linalg.norm(bound[:,1:],axis=1));l=theta[:,0]-bound[:,0]-amp-.020;h=theta[:,0]+bound[:,0]+amp+.020
                if np.any(ok):cache=(axis,samples[-1][3],float(np.min(l[ok])),float(np.max(h[ok])))
                else:cache=(axis,samples[-1][3],-np.inf,np.inf)
                z['sweep_cache']=cache
            alo=max(alo,cache[2]);ahi=min(ahi,cache[3])
            if alo>ahi:return (-1.,0.,0.,0.,0.)
        return (float(axis),lo,hi,alo,ahi)
    def snapshot(self,t):
        a=[]
        for z in self.tracks:
            age=max(0.,t-z['t']);stationary=self.stationary_candidate(z);v=np.zeros(2) if stationary else z['v'];p=z['p']+v*min(age,1.2);a.append([*p,*v,max(self.c['assumed_center_error_m'],z['err']),age,float(not stationary),float(z['id']),*self.motion_strip(z)])
        return np.array(a,float).reshape(-1,13)
