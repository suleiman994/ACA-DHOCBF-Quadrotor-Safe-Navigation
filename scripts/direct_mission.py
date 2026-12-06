"""Gazebo-only full-state nominal commissioning. No PX4, no pose resets, no safety certificate.
Uses existing full_model, cylinder geometry, original nominal controller and native motors.
"""
import argparse,csv,json,time,threading
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from full_model import Plant,design,controller,b,R
from cylinder_candidate import waypoint
from gz_backend import Backend
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_plugin_v_pb2 import EntityPlugin_V
# GROUNDED_START_FIX_20261201
SCENE=json.loads((R/'reference/cylinder_scene.json').read_text())
HOME=np.array(SCENE['home']); A=np.array(SCENE['pickup']); B=np.array(SCENE['place']); OBS=np.array([[o['x'],o['y']] for o in SCENE['obstacles']]); RAD=np.array([o['radius'] for o in SCENE['obstacles']]); DT=.02

def base(x,pl):return x[:3]-b.rot(x[6:10])@pl.com

def tilt(x):return float(np.arccos(np.clip(b.rot(x[6:10])[2,2],-1,1)))

class Mission:
    def __init__(self,out,name):
        self.out=Path(out);self.out.mkdir(parents=True,exist_ok=False);self.name=name
        self.models=[]
        for load in (False,True):
            p=Plant(load);K,P,rho=design(p);self.models.append((p,K,P,rho))
        self.pl,self.K,self.P,self.rho=self.models[0];self.be=Backend(self.pl);self.lock=threading.Lock();self.obj=None;self.stamp=-1.;self.joint=None;self.jseq=0;self.drone_entity=None;self.grasp_plugin_requested=False
        if not self.be.node.subscribe(Pose_V,'/world/research_pickup/dynamic_pose/info',self.pose_cb):raise RuntimeError('payload pose subscription failed')
        if not self.be.node.subscribe(StringMsg,'/research/grasp/state',self.joint_cb):raise RuntimeError('joint subscription failed')
        self.attach=self.be.node.advertise('/research/grasp/attach',Empty);self.detach=self.be.node.advertise('/research/grasp/detach',Empty)
        self.f=(self.out/'flight.csv').open('w',newline='');self.csv=csv.writer(self.f)
        self.csv.writerow(['t','phase','loaded_model','base_x','base_y','base_z','px','py','pz','vx','vy','vz','qx','qy','qz','qw','wx','wy','wz','omega0','omega1','omega2','omega3','u0','u1','u2','u3','goal_x','goal_y','goal_z','wp_x','wp_y','wp_z','payload_x','payload_y','payload_z','joint','sampled_clearance_m','err_p','err_v','err_R','err_w','err_motor','compute_s','contact_or_transition'])
        self.events=[];self.phase='INITIAL';self.x=None;self.u=np.zeros(4);self.goal=np.full(3,np.nan);self.wp=self.goal.copy();self.seen=np.zeros(len(OBS),bool);self.I=np.zeros(3);self.warm=None;self.min_clear=float('inf');self.maxerr=np.zeros(5);self.n=0;self.ref=np.full(3,np.nan);self.start=None
    def pose_cb(self,msg):
        for p in msg.pose:
            if p.name=='x500_research':
                with self.lock:self.drone_entity=int(p.id)
            if p.name=='payload':
                with self.lock:self.obj=np.array([p.position.x,p.position.y,p.position.z]);self.stamp=msg.header.stamp.sec+1e-9*msg.header.stamp.nsec
    def joint_cb(self,msg):
        with self.lock:self.joint=msg.data;self.jseq+=1
    def payload(self):
        end=time.monotonic()+2
        while time.monotonic()<end:
            with self.lock:
                if self.obj is not None and self.stamp>=self.be.t-.12:return self.obj.copy(),self.joint,self.jseq
            time.sleep(.005)
        raise RuntimeError('Payload pose missing/stale; simulation paused')
    def event(self,name,g=None):
        self.phase=name;self.goal=np.array(g if g is not None else [np.nan]*3);self.wp=self.goal.copy();self.I[:]=0;self.warm=None
        p,j,_=self.payload();d=dict(phase=name,t=self.be.t,base=base(self.x,self.pl).tolist(),payload=p.tolist(),joint=j,goal=None if g is None else list(map(float,g)))
        self.events.append(d);print(name,d['goal'] or '',flush=True)
    def switch(self,load):
        # Read unchanged physical state and only change its aggregate COM coordinates.
        raw=self.be.state();assert raw is not None
        self.pl,self.K,self.P,self.rho=self.models[int(load)];self.be.pl=self.pl;self.x=self.pl.to_com(raw[4:]);self.I[:]=0;self.warm=None
    def step(self,u,compute=0.,contact=False):
        u=np.asarray(u,float);old=self.x.copy();y=old.copy()
        if not contact:
            for _ in range(20):y=self.pl.step(y,u)
        self.x=self.be.step(u);self.u=u.copy();p=base(self.x,self.pl);obj,j,_=self.payload()
        err=np.full(5,np.nan)
        if not contact:
            ang=(Rotation.from_quat(y[6:10]).inv()*Rotation.from_quat(self.x[6:10])).magnitude()
            err=np.r_[np.linalg.norm(y[:3]-self.x[:3]),np.linalg.norm(y[3:6]-self.x[3:6]),ang,np.linalg.norm(y[10:13]-self.x[10:13]),np.max(abs(y[13:17]-self.x[13:17]))];self.maxerr=np.maximum(self.maxerr,err)
        # All obstacle centers are used for post-step evaluation ONLY, never to choose a waypoint.
        clear=float(np.min(np.linalg.norm(OBS-p[:2],axis=1)-RAD-.40));self.min_clear=min(self.min_clear,clear);self.n+=1
        self.csv.writerow([self.be.t,self.phase,int(self.pl.loaded),*p,*self.x,*u,*self.goal,*self.wp,*obj,j or 'unknown',clear,*err,compute,int(contact)])
        if self.n%5==0:self.f.flush()
        if clear<0:raise RuntimeError('Sampled assumed obstacle envelope violated; simulation paused')
        if p[2]<.12 or p[2]>2.2 or tilt(self.x)>.65 or np.linalg.norm(self.x[10:13])>5 or np.any(abs(p[:2])>4.4):raise RuntimeError('Commissioning flight envelope exceeded; simulation paused')
    def target(self,g,plan=False,contact=False):
        p=base(self.x,self.pl);new=(np.linalg.norm(OBS-p[:2],axis=1)<=2.4)&~self.seen
        for i in np.flatnonzero(new):print('DISCOVERED',SCENE['obstacles'][i]['name'],flush=True)
        self.seen|=new
        # Plan at 10 Hz, not at 50 Hz. Original waypoint generator, conservative 0.70 m common radius.
        if not plan:self.wp=np.asarray(g,float).copy()
        elif self.ref is None or self.n%5==0 or np.linalg.norm(p-self.wp)<.2 or new.any():self.wp=waypoint(np.r_[p,np.zeros(14)],np.asarray(g,float),OBS[self.seen])
        # Reference coordinates are base_link; original controller state coordinates are COM.
        g_com=self.wp+self.pl.com
        start=time.perf_counter()
        if self.n%5==0 or self.ref is None or not np.all(np.isfinite(self.ref)):
            self.u0,self.ref,self.direct,self.warm=controller(self.name,self.x,g_com,self.I,self.pl,self.K,self.warm)
        # Original cascade recomputes attitude/motor commands at 20 ms; nominal decision held 100 ms.
        u=np.clip(self.pl.hover-100*self.K@b.xi(self.x,self.ref,self.pl.hover),0,1000) if self.direct else b.ctrl(self.x,self.ref,self.pl.m,self.pl.J,self.pl.Binv)
        self.step(u,time.perf_counter()-start,contact)
        if self.name=='PID':self.I=np.clip(self.I+DT*(g_com-self.x[:3]),-1.5,1.5)
    def goto(self,name,g,plan=False,tol=.07,timeout=90,hold=.6,contact=False):
        self.event(name,g);self.ref=None;stable=0;start=self.be.t;last_print=start
        while self.be.t-start<timeout:
            self.target(g,plan,contact);p=base(self.x,self.pl)
            good=np.linalg.norm(p-g)<tol and np.linalg.norm(self.x[3:6])<.09 and tilt(self.x)<.12
            stable=stable+DT if good else 0
            if stable>=hold:return
            if self.be.t-last_print>=5:
                print(f'  {name}: t={self.be.t:.1f}, position error={np.linalg.norm(p-g):.3f} m, z={p[2]:.3f}',flush=True);last_print=self.be.t
        raise RuntimeError('Goal timeout: '+name)
    def grasp(self,attach,g=None):
        desired='attached' if attach else 'detached';pub=self.attach if attach else self.detach
        _,j,seq=self.payload();start=self.be.t
        if j==desired:return
        first_attach=attach and not self.grasp_plugin_requested
        if first_attach:
            # Native Harmonic joint attaches at first update. Load it only after
            # the existing physical proximity check at Table A succeeds.
            with self.lock: entity=self.drone_entity
            if not entity:raise RuntimeError('X500 model entity ID unavailable; no joint loaded')
            req=EntityPlugin_V();req.entity.id=entity
            plugin=req.plugins.add();plugin.filename='gz-sim-detachable-joint-system'
            plugin.name='gz::sim::systems::DetachableJoint'
            plugin.innerxml=('<parent_link>vacuum_link</parent_link><child_model>payload</child_model>'
                '<child_link>link</child_link><attach_topic>/research/grasp/attach</attach_topic>'
                '<detach_topic>/research/grasp/detach</detach_topic>'
                '<output_topic>/research/grasp/state</output_topic>')
            if not self.be.request('/world/research_pickup/entity/system/add',req,Boolean).data:
                raise RuntimeError('Native detachable joint load request rejected')
            self.grasp_plugin_requested=True
            print('Native grasp joint requested at pickup; waiting for attached acknowledgement',flush=True)
        while self.be.t-start<3:
            if not first_attach:pub.publish(Empty())
            time.sleep(.025)
            # During joint reset, do not score free-flight model error.
            if g is None:self.step(np.zeros(4),contact=True)
            else:self.target(g,False,True)
            _,j,n=self.payload()
            if j==desired and n>seq:print('Joint confirmed:',j,flush=True);return
        raise RuntimeError('No joint acknowledgement: '+desired)
    def hold(self,g,duration):
        self.ref=None
        for _ in range(round(duration/DT)):self.target(g,False,True)
    def run(self):
        # The native joint must be absent at spawn, not merely requested detached.
        import xml.etree.ElementTree as ET
        world=ET.parse(R/'worlds/direct_mission.sdf')
        if any('detachable-joint' in p.get('filename','') for p in world.iter('plugin')):
            raise RuntimeError('Initial grasp joint still in mission world; stop before flight')
        self.x=self.be.initialize();self.start=self.be.t
        if self.be.t>.01:raise RuntimeError(f'World not fresh: simulation time {self.be.t:.6f} s')
        print('INITIAL BASE ENU:',base(self.x,self.pl).tolist(),flush=True)
        # The joint does not exist yet, so detached is a construction state,
        # not a fabricated message acknowledgement. Attach requires a real ACK.
        with self.lock:self.joint='detached'
        for _ in range(5):self.x=self.be.step(np.zeros(4))
        p=base(self.x,self.pl);print('START BASE ENU:',p.tolist(),flush=True)
        self.event('PREPARE_UNLOADED')
        for _ in range(100):self.step(np.zeros(4),contact=True)
        obj,j,_=self.payload();p=base(self.x,self.pl)
        print('GROUND SETTLED:',p.tolist(),'payload:',obj.tolist(),'velocity:',self.x[3:6].tolist(),flush=True)
        if (np.linalg.norm(p[:2]-HOME)>.15 or not .18<=p[2]<=.32 or
                np.linalg.norm(self.x[3:6])>.08 or tilt(self.x)>.12 or np.max(self.x[13:17])>5):
            raise RuntimeError(f'Grounded home check failed: base={p.tolist()}, velocity={self.x[3:6].tolist()}, tilt={tilt(self.x):.5f}')
        if j!='detached' or np.linalg.norm(obj[:2]-A)>.10 or abs(obj[2]-.775)>.04:raise RuntimeError('Payload not settled on Table A: '+str(obj.tolist()))
        zhome=p[2]
        self.goto('TAKEOFF',np.r_[HOME,1.5],contact=True)
        self.goto('FLY_TO_PICKUP',np.r_[A,1.5],True)
        obj,_,_=self.payload();g=np.r_[obj[:2],obj[2]+.225+.02]
        self.goto('DESCEND_PICKUP',g,tol=.025,hold=1.)
        p=base(self.x,self.pl);obj,_,_=self.payload();gap=p[2]-obj[2]-.225
        if np.linalg.norm(p[:2]-obj[:2])>.045 or not (-.005<=gap<=.065):raise RuntimeError('Pickup proximity check failed')
        self.event('ATTACH',g);self.grasp(True,g);self.switch(True)
        self.goto('ASCEND_LOADED',np.r_[A,1.5]);obj,j,_=self.payload();p=base(self.x,self.pl)
        if j!='attached' or obj[2]<1 or np.linalg.norm(obj[:2]-p[:2])>.15 or not .17<p[2]-obj[2]<.32:raise RuntimeError('Payload not following drone')
        self.goto('FLY_TO_PLACE_LOADED',np.r_[B,1.5],True);obj,j,_=self.payload();p=base(self.x,self.pl)
        if j!='attached' or obj[2]<1:raise RuntimeError('Payload lost in flight')
        offset=p-obj;self.events.append(dict(phase='MEASURED_ATTACHMENT_OFFSET',t=self.be.t,base_minus_payload=offset.tolist(),note='Nominal loaded model assumes centered payload at -0.225 m; no automatic inertia change'))
        drop=np.r_[B,.805]+offset;self.goto('DESCEND_PLACE',drop,tol=.025,hold=1.)
        obj,_,_=self.payload()
        if np.linalg.norm(obj[:2]-B)>.08 or not .005<=obj[2]-.775<=.065:raise RuntimeError('Placement proximity check failed')
        self.event('RELEASE_ON_TABLE_B',drop);self.grasp(False,drop);self.switch(False);self.hold(drop,2.)
        obj,j,_=self.payload()
        if j!='detached' or np.linalg.norm(obj[:2]-B)>.12 or abs(obj[2]-.775)>.025:raise RuntimeError('Payload did not settle on Table B')
        self.goto('ASCEND_UNLOADED',np.r_[B,1.5]);self.goto('RETURN_HOME',np.r_[HOME,1.5],True)
        self.goto('DESCEND_HOME',np.r_[HOME,max(.45,zhome+.2)],tol=.05)
        # Contact/ground phase is deliberately outside free-flight prediction; gently command below rest height.
        self.event('LAND',np.r_[HOME,zhome-.04]);self.ref=None;start=self.be.t;stable=0.
        while self.be.t-start<20:
            self.target(self.goal,False,True);p=base(self.x,self.pl)
            stable=stable+DT if p[2]<zhome+.025 and np.linalg.norm(self.x[3:6])<.08 and np.linalg.norm(p[:2]-HOME)<.15 else 0.
            if stable>.5:break
        else:raise RuntimeError('Ground landing not confirmed')
        for _ in range(100):self.step(np.zeros(4),contact=True)
        p=base(self.x,self.pl);obj,j,_=self.payload()
        if np.linalg.norm(p[:2]-HOME)>.20 or p[2]>.40 or np.max(self.x[13:17])>5 or j!='detached' or np.linalg.norm(obj[:2]-B)>.12 or abs(obj[2]-.775)>.025:raise RuntimeError('Final home / placement / motors-off check failed')
        self.event('COMPLETE')
    def finish(self,status,error):
        self.f.close();s=dict(status=status,error=error,controller=self.name,interface='direct native motor speeds; original full-state nominal cascade',planner='Visibility Graph + Dijkstra, ideal local detection',safety_filter='not applied',certified=False,last_phase=self.phase,samples=self.n,duration_s=None if self.start is None else self.be.t-self.start,minimum_sampled_assumed_clearance_m=self.min_clear if self.n else None,max_free_flight_one_step_errors=self.maxerr.tolist() if self.n else None,events=self.events)
        (self.out/'summary.json').write_text(json.dumps(s,indent=2));print(json.dumps(s,indent=2),flush=True)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--out',required=True);p.add_argument('--controller',choices=['PD','PID','LQR','MPC','NMPC'],default='PD');a=p.parse_args();m=Mission(a.out,a.controller)
    try:m.run()
    except (Exception,KeyboardInterrupt) as e:m.finish('FAIL',str(e) or 'Interrupted');raise SystemExit(2)
    else:m.finish('MISSION_COMPLETED_UNCERTIFIED','')
