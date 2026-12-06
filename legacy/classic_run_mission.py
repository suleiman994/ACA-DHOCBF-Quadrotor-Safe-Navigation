#!/usr/bin/env python3
"""V1 controller on a Gazebo lockstep backend, or exact frozen Python backend for tests."""
import argparse,csv,json,math,socket,sys,time,traceback
from pathlib import Path
import numpy as np
from scipy.linalg import cholesky
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'comparison'))
import benchmark as b
import backup_mission as bm

class GazeboBackend:
    def __init__(self,port):
        self.s=socket.create_connection(('127.0.0.1',port),timeout=30);self.f=self.s.makefile('rb');self.t,self.loaded,self.mass,self.x=self.state()
    def ask(self,msg,tag):
        self.s.sendall((msg+'\n').encode());line=self.f.readline(2**20)
        if not line:raise RuntimeError('Bridge disconnected')
        v=line.decode().split();
        if not v or v[0]!=tag:raise RuntimeError(f'Bridge response: {line[:200]!r}')
        return v[1:]
    def state(self):
        a=np.array(self.ask('STATE','STATE'),float);assert len(a)==20;return a[0],int(a[1]),a[2],a[3:]
    def observe(self):
        a=self.ask('OBS','OBS');v=np.array(a[1:],float).reshape(-1,3);assert len(v)==int(a[0]);return v
    def step(self,cmd):
        a=np.array(self.ask('STEP '+' '.join(f'{v:.17g}' for v in cmd),'STEP'),float);states=a[2:].reshape(-1,17)
        if len(states)!=int(a[1]) or not np.isclose(a[0]-self.t,.02,atol=1e-8):raise RuntimeError('Lockstep clock mismatch')
        self.t=a[0];self.x=states[-1].copy();return states
    def load(self,n):
        a=self.ask(f'LOAD {int(n)}','LOAD');self.loaded=int(a[0]);self.mass=float(a[1]);assert self.loaded==int(n)
        if abs(self.mass-b.Plant(n).m)>1e-9:raise RuntimeError('Gazebo mass mismatch')
    def close(self):self.f.close();self.s.close()

class PythonBackend:
    def __init__(self,meta):
        self.obs=np.array(meta['obstacle_centers']).reshape(-1,3);self.pl=b.Plant(False);self.x=self.pl.init(meta['home']);self.t=0.;self.loaded=0;self.mass=self.pl.m
    def observe(self):return self.obs[np.linalg.norm(self.obs-self.x[:3],axis=1)<=2.4]
    def step(self,cmd):
        r=[]
        for _ in range(4):self.x=b.step(self.x,cmd,*b.params(self.pl)[:4],.005);r.append(self.x.copy())
        self.t+=.02;return np.array(r)
    def load(self,n):self.loaded=int(n);self.pl=b.Plant(n);self.mass=self.pl.m
    def close(self):pass

def get_models():
    models=[]
    for load in (False,True):
        pl=b.Plant(load);d=np.load(b.ROOT/'results'/f'lqr_tuned_{int(load)}.npz');K=d['K'];P=d['P'];c=bm.CERT[int(load)];models.append((pl,b.params(pl),K,P,cholesky(P),c['r'],c['position_radius_m']))
    return models

def merge_known(known,obs):
    return np.unique(np.concatenate((known,obs),axis=0),axis=0)
def motors(x,a,direct,pl,pars,K):
    return np.clip(pl.hover-100*K@b.xi(x,a,pl.hover),0,1000) if direct else b.ctrl(x,a,pars[0],pars[1],pars[4])
def clearance(x,obs):return float(np.min(np.linalg.norm(obs-x[:3],axis=1)-.7)) if len(obs) else math.inf

def observed_psi2(old,x,y,obs):
    if not len(obs):return math.nan
    h=lambda v:np.sum((v[:3]-obs)**2,axis=1)-.49
    return float(np.min(h(y)-1.2*h(x)+.3575*h(old)))

class Telemetry:
    def __init__(self,enabled):
        self.enabled=enabled
        if enabled:
            import rclpy
            from nav_msgs.msg import Odometry
            from std_msgs.msg import Float64MultiArray,Int32
            self.rclpy=rclpy;self.Odometry=Odometry;self.Array=Float64MultiArray;self.Int32=Int32;rclpy.init();self.node=rclpy.create_node('x500_v1_telemetry');self.odom=self.node.create_publisher(Odometry,'/x500/ground_truth',10);self.motor=self.node.create_publisher(Float64MultiArray,'/x500/motor_command',10);self.phase=self.node.create_publisher(Int32,'/x500/phase',10)
    def pub(self,x,u,k,t):
        if not self.enabled:return
        m=self.Odometry();m.header.frame_id='world';m.child_frame_id='x500_com';ns=round(t*1e9);m.header.stamp.sec=ns//10**9;m.header.stamp.nanosec=ns%10**9
        m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z=map(float,x[:3]);m.pose.pose.orientation.x,m.pose.pose.orientation.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w=map(float,x[6:10]);m.twist.twist.linear.x,m.twist.twist.linear.y,m.twist.twist.linear.z=map(float,b.rot(x[6:10]).T@x[3:6]);m.twist.twist.angular.x,m.twist.twist.angular.y,m.twist.twist.angular.z=map(float,x[10:13]);self.odom.publish(m);self.motor.publish(self.Array(data=u.tolist()));self.phase.publish(self.Int32(data=k));self.rclpy.spin_once(self.node,timeout_sec=0.)
    def close(self):
        if self.enabled:self.node.destroy_node();self.rclpy.shutdown()

def run(args):
    meta=json.loads((ROOT/'worlds'/f'{args.scene}.json').read_text());oracle=np.array(meta['obstacle_centers']).reshape(-1,3) # evaluator ONLY, never supplied to planner/filter
    models=get_models();pl,pars,K,P,L,r,dp=models[0]
    out=Path(args.out);out.mkdir(parents=True,exist_ok=False)
    (out/'config.json').write_text(json.dumps({**vars(args),'world_metadata':meta,'control_dt':.1,'inner_dt':.02,'motor_prediction_dt':.005},indent=2))
    backend=GazeboBackend(args.port) if args.backend=='gazebo' else PythonBackend(meta);tele=Telemetry(args.ros2)
    x=backend.x.copy();prev=x[:3].copy();wp=b.GOALS[0].copy();known=np.empty((0,3));stored=x[:3].copy();origin=x[:3].copy();known0=known.copy();phase=0;I=np.zeros(3);warm=None;rows=[];dense=[];phase_events=[];status='timeout';accepted_count=0;inter=0;fall=0;forced=0;switch_wait=0;near=clearance(x,oracle);reason='';term=0
    safe=args.mode!='nominal';use_backup=args.mode=='backup'
    if abs(backend.t)>1e-8 or backend.loaded or np.linalg.norm(x-pl.init(meta['home']))>1e-6:backend.close();tele.close();raise RuntimeError('Fresh world required; restart gzserver for each run')
    def summary():
        return dict(scene=args.scene,controller=args.controller,mode=args.mode,backend=args.backend,margin=args.margin,status=status,reason=reason,phases=phase,time_s=backend.t,min_clearance_m=near if math.isfinite(near) else None,interventions=inter,backup_cycles=fall,forced_cycles=forced,terminal_ticks=term,switch_wait=switch_wait,accepted_count=accepted_count,mean_ms=float(np.mean([z[15] for z in rows])) if rows else None,deadline_misses=sum(z[15]>100 for z in rows),max_motor=float(max((max(z[14:18]) for z in dense),default=0)))
    try:
        # Compile Numba before wall-clock measurement; same controller and certificate as Python V1.
        b.rollout(x,np.zeros(3),False,pars,pl.hover,K);b.visible(x[:3],wp,known,.725);bm.backup(x,prev,stored,known0,origin,pars,pl.hover,K,L,r,dp);b.nominal(args.controller,x,wp,I,pl,pars,K,None);b.cert(b.rollout(x,np.zeros(3),False,pars,pl.hover,K)[0],prev,known,pl.m)
        for k in range(round(args.timeout/.1)):
            t=backend.t;start=time.perf_counter();known=merge_known(known,backend.observe());g=b.GOALS[phase]
            if k%5==0 or np.linalg.norm(x[:3]-wp)<.2 or not b.visible(x[:3],wp,known,.725):wp=b.waypoint(x[:3],g,known,args.margin)
            force=args.force_duration>0 and args.force_start<=t+1e-8<args.force_start+args.force_duration;forced+=int(force)
            a,di,warm=b.nominal(args.controller,x,wp,I,pl,pars,K,warm);accepted=False;is_backup=False;chosen=a;direct=di;pred=None
            if not safe:
                pred=b.rollout(x,a,di,pars,pl.hover,K)[0];accepted=True
            elif not force:
                candidates=[(a,di),(np.clip(-2.2*x[3:6],-2,2),False)]
                if not use_backup:
                    v=x[3:6];br=np.clip(-3*v,-2,2)
                    candidates=[(a,di),(br,False),(np.zeros(3),False),(np.clip(-5*v,-2,2),False),(x[:3].copy(),True)]
                    for theta in np.linspace(0,2*np.pi,12,endpoint=False):candidates.append((np.clip(br+np.array([1.5*np.cos(theta),1.5*np.sin(theta),0]),-2,2),False))
                for ac,d in candidates:
                    path,_=b.rollout(x,ac,d,pars,pl.hover,K)
                    if not (bm.check(path,prev,known,x[:3],pl.m) if use_backup else b.cert(path,prev,known,pl.m)[0]):continue
                    if not use_backup:accepted=True;chosen=ac;direct=d;pred=path;break
                    end=path[-1];v=end[3:6]
                    for target in [end[:3]+.20*v,end[:3],end[:3]-.20*v]:
                        ok,n=bm.backup(end,x[:3],target,known,x[:3],pars,pl.hover,K,L,r,dp)
                        if ok:
                            accepted=True;chosen=ac;direct=d;pred=path;stored=target.copy();origin=x[:3].copy();known0=known.copy();break
                    if accepted:break
            if accepted:accepted_count+=1;inter+=int(np.linalg.norm(chosen-a)>1e-9 or direct!=di)
            else:
                if not use_backup:status='infeasible';reason='No admissible command';break
                term+=int(np.linalg.norm(L@b.xi(x,stored,pl.hover))<=r and np.linalg.norm(prev-stored)<=dp)
                chosen=stored.copy();direct=True;pred=b.rollout(x,chosen,True,pars,pl.hover,K)[0];is_backup=True;fall+=1
                # Re-certify from actual state: mismatch can invalidate the old certificate.
                if not bm.check(pred,prev,known0,origin,pl.m) or not bm.check(pred,prev,known,x[:3],pl.m):status='certificate_failure';reason='Actual-state backup recheck failed; simulator paused';break
            calc=(time.perf_counter()-start)*1e3;old=x.copy();min_tick=clearance(x,oracle);max_pred_err=0.;max_motor_cmd=0.
            for j in range(5):
                u=motors(x,chosen,direct,pl,pars,K);max_motor_cmd=max(max_motor_cmd,float(u.max()));states=backend.step(u);x=states[-1].copy();max_pred_err=max(max_pred_err,float(np.linalg.norm(x[:3]-pred[j+1,:3])))
                for i,s in enumerate(states):
                    d=clearance(s,oracle);min_tick=min(min_tick,d);dense.append([backend.t-.02+(i+1)*.02/len(states),*s,phase,int(backend.loaded),d,*u]);
                tele.pub(x,u,phase,backend.t)
                # Evaluator termination only, equivalent to Python benchmark; no oracle feedback into control.
                if min_tick<0:status='safety_violation';reason='Negative proxy clearance (offline evaluator stop)';break
                if x[2]<.14-1e-5:status='ground_contact_proxy';reason='COM below central-body ground radius';break
            near=min(near,min_tick);actual_res=observed_psi2(prev,old,x,known);prev=old[:3].copy();rows.append([backend.t,*x[:3],*x[3:6],phase,min_tick,int(is_backup),int(force),int(accepted),actual_res,max_pred_err,max_motor_cmd,calc,len(known),int(backend.loaded),float(np.linalg.norm(x[:3]-g)),float(np.linalg.norm(x[3:6]))])
            if status not in ('timeout',):break
            if not force and np.linalg.norm(x[:3]-g)<.07 and np.linalg.norm(x[3:6])<.09:
                if phase in (2,5):
                    new=models[int(phase==2)];np1,npars,nK,nP,nL,nr,ndp=new
                    if use_backup and not bm.backup(x,prev,x[:3].copy(),known,x[:3],npars,np1.hover,nK,nL,nr,ndp)[0]:switch_wait+=1;continue
                    backend.load(phase==2);pl,pars,K,P,L,r,dp=new;stored=x[:3].copy();origin=x[:3].copy();known0=known.copy()
                phase_events.append(dict(phase=phase,time_s=backend.t,goal_error_m=float(np.linalg.norm(x[:3]-g)),loaded=int(backend.loaded)));phase+=1;I[:]=0;warm=None
                print(f'Phase {phase}/9 complete at {backend.t:.2f}s',flush=True)
                if phase>=9:status='success';break
                wp=b.waypoint(x[:3],b.GOALS[phase],known,args.margin)
            elif args.controller=='PID' and accepted and (use_backup or (np.linalg.norm(chosen-a)<=1e-9 and direct==di)):I=np.clip(I+.1*(wp-x[:3]),-1.5,1.5)
    except Exception as exc:status='execution_error';reason=str(exc);traceback.print_exc()
    finally:
        cols='t,x,y,z,vx,vy,vz,phase,clearance,fallback,forced,accepted,psi2_actual,prediction_error_m,max_motor_command,time_ms,detected_count,loaded,goal_error_m,speed_mps'
        np.savetxt(out/'ticks.csv',np.array(rows).reshape(-1,20),delimiter=',',header=cols,comments='')
        np.savetxt(out/'physics.csv',np.array(dense).reshape(-1,25),delimiter=',',header='t,x,y,z,vx,vy,vz,qx,qy,qz,qw,wx,wy,wz,omega1,omega2,omega3,omega4,phase,loaded,clearance,cmd1,cmd2,cmd3,cmd4',comments='')
        (out/'phase_events.json').write_text(json.dumps(phase_events,indent=2));s=summary();(out/'summary.json').write_text(json.dumps(s,indent=2));print(json.dumps(s,indent=2));backend.close();tele.close()
    return 0 if status=='success' else 2
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--scene',choices=['empty','single','three','five'],default='three');p.add_argument('--controller',choices=['PD','PID','LQR','MPC','NMPC'],default='PD');p.add_argument('--mode',choices=['nominal','hocbf','backup'],default='backup');p.add_argument('--backend',choices=['gazebo','python'],default='gazebo');p.add_argument('--port',type=int,default=18765);p.add_argument('--margin',type=float,default=.14);p.add_argument('--timeout',type=float,default=90);p.add_argument('--force-start',type=float,default=12);p.add_argument('--force-duration',type=float,default=0);p.add_argument('--ros2',action='store_true');p.add_argument('--out',required=True);sys.exit(run(p.parse_args()))
