"""Native IMU+NavSat fusion. No true state input. NavSat is a simulation-only positioning aid indoors."""
import math, time, threading, csv, json, os
from collections import deque
import numpy as np
from scipy.spatial.transform import Rotation
G=np.array([0.,0.,-9.81]); LAT0=47.397742; LON0=8.545594; ALT0=488.
def enu(lat,lon,alt):
    # WGS84 ECEF -> tangent ENU; world heading is zero.
    def ecef(la,lo,h):
        a=6378137.;e2=6.69437999014e-3;la,lo=np.deg2rad([la,lo]);N=a/np.sqrt(1-e2*np.sin(la)**2)
        return np.array([(N+h)*np.cos(la)*np.cos(lo),(N+h)*np.cos(la)*np.sin(lo),(N*(1-e2)+h)*np.sin(la)])
    a,b=np.deg2rad([LAT0,LON0]);T=np.array([[-np.sin(b),np.cos(b),0],[-np.sin(a)*np.cos(b),-np.sin(a)*np.sin(b),np.cos(a)],[np.cos(a)*np.cos(b),np.cos(a)*np.sin(b),np.sin(a)]])
    return T@(ecef(lat,lon,alt)-ecef(LAT0,LON0,ALT0))
# The simulation clock, not wall time or the ground truth, defines the test.
PROFILES = ('nominal', 'unknown', 'known')
START_S, END_S = 20.0, 30.0
LOW_SIGMA_M, HIGH_SIGMA_M = .01, .05

def position_noise(t, profile):
    if profile not in PROFILES: raise ValueError('Unknown noise profile: '+profile)
    injected = HIGH_SIGMA_M if profile != 'nominal' and START_S <= t < END_S else LOW_SIGMA_M
    assumed = injected if profile == 'known' else LOW_SIGMA_M
    return injected, assumed

class Fusion:
    def __init__(self,seed=42,profile=None):
        self.profile=profile if profile is not None else os.environ.get("ACA_TV_PROFILE","unknown")
        if self.profile not in PROFILES: raise ValueError(self.profile)
        self.last_noise=None
        self.rng=np.random.default_rng(seed);self.s=np.zeros(9);self.P=np.diag([.03**2]*3+[.06**2]*3+[.08**2]*3);self.rot=Rotation.identity();self.omega=np.zeros(3);self.mot=np.zeros(4);self.t=None;self.ready=False;self.last_nav=-np.inf;self.last_imu=-np.inf;self.acc=np.zeros(3);self.nis=[];self.n_nav=0;self.n_imu=0;self.nav_recent=deque(maxlen=40);self.imu_recent=deque(maxlen=400);self.calibration=None
    def predict(self,t):
        if self.t is None:self.t=t;return
        dt=t-self.t
        if dt< -1e-8:raise RuntimeError('ESTIMATOR: out-of-order sample')
        if dt<=0:return
        F=np.eye(9);F[:3,3:6]=dt*np.eye(3);F[:3,6:]=-.5*dt*dt*np.eye(3);F[3:6,6:]=-dt*np.eye(3)
        B=np.vstack([.5*dt*dt*np.eye(3),dt*np.eye(3),np.zeros((3,3))]);self.s=F@self.s+B@self.acc;self.P=F@self.P@F.T+B@(.18**2*np.eye(3))@B.T+np.diag([1e-10]*6+[.015**2*dt]*3)
        self.rot=self.rot*Rotation.from_rotvec(self.omega*dt);self.t=t
    def imu(self,t,w,f,q):
        self.predict(t);self.omega=np.asarray(w);meas=Rotation.from_quat(q)*Rotation.from_rotvec(self.rng.normal(0,.003,3));self.rot=self.rot*Rotation.from_rotvec(.12*(self.rot.inv()*meas).as_rotvec());self.acc=self.rot.apply(f)+G;self.last_imu=t;self.n_imu+=1;self.imu_recent.append((t,self.acc.copy(),self.omega.copy()))
    def nav(self,t,p,v):
        self.predict(t)
        sigma, assumed = position_noise(t,self.profile)
        raw=np.r_[p,v]
        z=raw+self.rng.normal(0,[sigma]*3+[.025]*3)
        H=np.c_[np.eye(6),np.zeros((6,3))];Rm=np.diag([assumed**2]*3+[.025**2]*3)
        self.last_noise=dict(profile=self.profile,position_sigma_injected_m=sigma,position_sigma_assumed_m=assumed,velocity_sigma_mps=.025,added_noise=(z-raw).tolist(),degradation_active=bool(sigma==HIGH_SIGMA_M))
        self.nav_recent.append((t,z.copy()))
        if not self.ready:self.s[:6]=z;self.ready=True
        else:
            e=z-H@self.s;S=H@self.P@H.T+Rm;K=np.linalg.solve(S,H@self.P).T;self.nis.append(float(e@np.linalg.solve(S,e)));self.s+=K@e;I=np.eye(9)-K@H;self.P=I@self.P@I.T+K@Rm@K.T
        self.last_nav=t;self.n_nav+=1
    def stationary_initialize(self):
        # Only called once, with motors commanded off during the known startup phase.
        # No ground-truth pose, velocity, or contact input. Gate on measured stationarity.
        nav=[(t,z) for t,z in self.nav_recent if t>=self.t-.65]
        imu=[(t,a,w) for t,a,w in self.imu_recent if t>=self.t-.65]
        if len(nav)<12 or len(imu)<100 or nav[-1][0]-nav[0][0]<.45 or imu[-1][0]-imu[0][0]<.45:
            raise RuntimeError('ESTIMATOR: insufficient stationary calibration samples')
        z=np.array([v for _,v in nav]); acc=np.array([a for _,a,_ in imu]); w=np.array([w for _,_,w in imu]);p=np.median(z[:,:3],axis=0);bias=np.median(acc,axis=0)
        stats=dict(t=float(self.t),nav_samples=len(nav),imu_samples=len(imu),max_nav_speed=float(np.max(np.linalg.norm(z[:,3:],axis=1))),max_nav_position_deviation=float(np.max(np.linalg.norm(z[:,:3]-p,axis=1))),max_gyro=float(np.max(np.linalg.norm(w,axis=1))),median_world_acceleration_norm=float(np.linalg.norm(bias)),max_acceleration_deviation=float(np.max(np.linalg.norm(acc-bias,axis=1))),old_state=self.s.tolist(),pre_calibration_nis_mean=float(np.mean(self.nis)) if self.nis else None)
        if stats['max_nav_speed']>.16 or stats['max_nav_position_deviation']>.07 or stats['max_gyro']>.12 or stats['median_world_acceleration_norm']>.5 or stats['max_acceleration_deviation']>1.5:
            raise RuntimeError('ESTIMATOR: stationary calibration gate rejected '+json.dumps(stats))
        self.s=np.r_[p,np.zeros(3),bias];self.P=np.diag([.01**2]*3+[.04**2]*3+[.08**2]*3);self.nis=[]
        stats.update(new_state=self.s.tolist(),covariance_diagonal=np.diag(self.P).tolist());self.calibration=stats
        return stats
    def motor(self,u,dt):
        tau=np.where(np.asarray(u)>self.mot,.0125,.025);self.mot=np.asarray(u)+(self.mot-np.asarray(u))*np.exp(-dt/tau)
    def state(self,pl):
        if not self.ready:raise RuntimeError('ESTIMATOR: no NavSat fix')
        return pl.to_com(np.r_[self.s[:6],self.rot.as_quat(),self.omega,self.mot])
class Sensors:
    def __init__(self,node,seed,trace_path=None):
        from gz.msgs10.imu_pb2 import IMU
        from gz.msgs10.navsat_pb2 import NavSat
        self.f=Fusion(seed);self.lock=threading.Lock();self.q=deque();self.last={};self.processed={};self.node=node;self.trace=open(trace_path,"w",buffering=1) if trace_path is not None else None
        for cls,topic,typ in [(IMU,'/research/est/imu','imu'),(NavSat,'/research/est/navsat','nav')]:
            if not node.subscribe(cls,topic,lambda m,k=typ:self.cb(k,m)):raise RuntimeError('ESTIMATOR: subscription refused '+topic)
    def cb(self,k,m):
        t=m.header.stamp.sec+1e-9*m.header.stamp.nsec
        with self.lock:
            self.q.append((t,k,m));self.last[k]=max(t,self.last.get(k,-np.inf))
    def advance(self,t,u,dt,pl,initial=False):
        end=time.monotonic()+2.
        while True:
            with self.lock:ok=self.last.get('imu',-np.inf)>=math.floor((t+1e-8)/.004)*.004-.006 and self.last.get('nav',-np.inf)>=math.floor((t+1e-8)/.04)*.04-.006
            if ok:break
            if time.monotonic()>end:raise RuntimeError('ESTIMATOR: missing/stale IMU or NavSat; check gz topic -l and timestamps')
            time.sleep(.002)
        with self.lock:
            rows=sorted([r for r in self.q if r[0]<=t+1e-9],key=lambda r:r[0]);self.q=deque(r for r in self.q if r[0]>t+1e-9)
        # A late packet already behind filter time is dropped, not applied at wrong time.
        for stamp,k,m in rows:
            if stamp<=self.processed.get(k,-np.inf) or (self.f.t is not None and stamp<self.f.t-1e-9):continue
            self.processed[k]=stamp
            if k=='imu':
                w=m.angular_velocity;f=m.linear_acceleration;q=m.orientation;ww=[w.x,w.y,w.z];ff=[f.x,f.y,f.z];qq=[q.x,q.y,q.z,q.w];self.f.imu(stamp,ww,ff,qq);row=dict(t=stamp,type=k,gyro=ww,specific_force=ff,quaternion=qq)
            else:
                pp=enu(m.latitude_deg,m.longitude_deg,m.altitude);vv=[m.velocity_east,m.velocity_north,m.velocity_up];self.f.nav(stamp,pp,vv);row=dict(t=stamp,type=k,position_enu=pp.tolist(),velocity_enu=vv,measurement_with_added_noise=self.f.nav_recent[-1][1].tolist(),nis=self.f.nis[-1] if self.f.nis else None,**self.f.last_noise)
            if self.trace is not None:
                row.update(state=self.f.s.tolist(),world_acceleration=self.f.acc.tolist(),P_diagonal=np.diag(self.f.P).tolist());self.trace.write(json.dumps(row)+'\n')
        self.f.predict(t);self.f.motor(u,dt)
        if t-self.f.last_nav>.15 or t-self.f.last_imu>.04:raise RuntimeError('ESTIMATOR: processed sensor age exceeded')
        return self.f.state(pl)
