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
        # Known task fixtures, not a prior obstacle map. Include the actual SDF
        # tabletop faces (x half-width .50, y .40, z .70--.75) and pedestal.
        # A 2 cm association tolerance covers range/pose sampling at the face.
        # Never discard all points in a vertical column over a table.
        pad=.02
        for table in (np.array([-2.4,0]),np.array([2.4,0])):
            d=np.abs(pts[:,:2]-table)
            top=(d[:,0]<=.50+pad)&(d[:,1]<=.40+pad)&(pts[:,2]>=.70-pad)&(pts[:,2]<=.75+pad)
            pedestal=(d[:,0]<=.225+pad)&(d[:,1]<=.225+pad)&(pts[:,2]>=-pad)&(pts[:,2]<=.70+pad)
            keep &= ~(top|pedestal)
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
        # All obstacles are STATIC by experimental assumption. Retain every mapped
        # object through occlusion. Fixed center hypotheses avoid moving-map jitter.
        # Association is empirical, not a verified map-consistency certificate.
        assigned=set()
        if self.tracks and detections:
            obs=np.array([z[0] for z in detections]);known=np.array([z['p'] for z in self.tracks]);cost=np.linalg.norm(known[:,None]-obs[None],axis=2)
            ii,jj=linear_sum_assignment(cost)
            for i,j in zip(ii,jj):
                if cost[i,j]>.30:continue
                tr=self.tracks[i];p,err,fit=detections[j]
                # Keep first fitted center; a later good fit may upgrade a surface-only hypothesis.
                if fit and not tr['fit']:
                    tr['p']=p.copy();tr['err']=max(self.c['assumed_center_error_m'],err);tr['fit']=True
                elif fit and tr['fit']:
                    # Never silently accept inconsistent fit: increase assumed cover if needed.
                    tr['err']=max(tr['err'],float(np.linalg.norm(p-tr['p']))+err)
                tr['t']=stamp;tr['hits']+=1;assigned.add(j)
        for j,(p,err,fit) in enumerate(detections):
            if j not in assigned:
                self.tracks.append(dict(id=self.next_id,p=p.copy(),t=stamp,err=max(self.c['assumed_center_error_m'],err),hits=1,fit=fit));self.next_id+=1
        self.last_stats=dict(stamp=stamp,points=int(len(pts)),detections=len(detections),tracks=len(self.tracks));return self.snapshot(t)
    def snapshot(self,t):
        return np.array([[*z['p'],0.,0.,z['err'],max(0.,t-z['t']),0.,float(z['id']),-1.,0.,0.,0.,0.] for z in self.tracks],float).reshape(-1,13)
