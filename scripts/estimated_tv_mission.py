"""Gazebo native sensors -> estimated state -> common planner -> selected filter -> motors.
Truth state is stored in self.truth_x and used only for evaluation / abort, never commands.
"""
import csv,json,time,threading
from collections import deque
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
import direct_mission as dm
from full_model import b
from static_world import CONTROL
from static_perception import ScanTracker
from estimated_tv_state import Sensors
from estimated_geometry import Lidar,Planner
from estimated_filter import Filter, MAP_RHO1, MAP_RHO2
from estimated_aca import ACAFilter, position_allowance, RISK, WINDOW, ATTITUDE_BOUND_RAD, ACA_MODES
from estimated_scenarios import scene,distance,A,B
C=dict(CONTROL,est_position_bound_m=.015,map_error_assumption_m=.045)
DT=.02;TS=.1
class Mission(dm.Mission):
    def __init__(self,args):
        super().__init__(args.out,'PD');self.mode=args.mode;self.scenario=args.scenario;self.sc=scene(args.scenario);self.home=np.array(self.sc['home']);self.sensors=Sensors(self.be.node,args.seed,self.out/'raw_sensor_trace.jsonl');self.hist=deque(maxlen=80);self.truth_hist=deque(maxlen=80);self.lidar=Lidar(self.be.node,self.pose_at);self.old=ScanTracker(self.be.node,C,self.pose_at) if self.mode=='original' else None
        self.aca_history=deque(maxlen=80);self.aca_current=None;self.aca_prev=None;self.aca_rows=[];self.aca_decisions=[];self.aca_f=(self.out/'aca_samples.jsonl').open('w') if self.mode in ACA_MODES else None;self.filter=None;self.planner=Planner();self.block=None;self.prev=None;self.truth_prev=None;self.truth_x=None;self.count=dict(decisions=0,completed_decisions=0,interventions=0,backup_cycles=0,forced_cycles=0,injected_cycles=0,filter_rejections=0,nominal_rejections=0,recovery_rejections=0,deadline_misses=0,negative_residuals=0,sampled_violations=0,terminal_transitions=0,terminal_exits=0,backup_episodes=0,recovery_successes=0,estimate_bound_exceedances=0,model_position_bound_exceedances=0,nlp_successes=0,nlp_attempts=0,nlp_accepted=0);self.dev=0.;self.min_obstacle=float('inf');self.esterr=[];self.times=[];self.backup_active=False;self.backup_start=None;self.recovery_times=[];self.episode_recovered=False;self.prev_nom=None;self.phase_t=0.;self.interrupt_start=None;self.contact_count=0;self.contact_pending=[];self.contact_messages=0;self.last_contact={};self.failure_kind=None;self.mapver=-1;self.last_scan_saved=-1.;self.history_valid=False
        self.est_state_file=(self.out/'estimated_state.csv').open('w',newline='');self.est_state_writer=csv.writer(self.est_state_file);self.est_state_writer.writerow(['t','phase','loaded','px','py','pz','vx','vy','vz','qx','qy','qz','qw','wx','wy','wz','omega0','omega1','omega2','omega3']);self.ef=(self.out/'estimation.csv').open('w',newline='');self.ew=csv.writer(self.ef);self.ew.writerow(['t','phase','pos_error_m','vel_error_mps','att_error_rad','rate_error_radps','rotor_error_radps','sigma_px','sigma_py','sigma_pz','nav_count','imu_count','nav_age_s','imu_age_s','estimator_wall_s'])
        self.sf=(self.out/'decisions.csv').open('w',newline='');self.sw=csv.DictWriter(self.sf,fieldnames=['t','phase','mode','map_version','planner_status','nominal_ok','selected_ok','min_predicted_residual','true_distance_psi2','true_altitude_psi2_min','true_workspace_psi2_min','true_clearance_m','backup','forced','injected','intervention','candidate_rejections','recovery_rejections','recovery_horizon','terminal_before','terminal_after','V_before','V_after','compute_s','motor_deviation','prediction_pos_error_m','history_valid','error']);self.sw.writeheader()
        self.df=(self.out/'decision_inputs.jsonl').open('w');(self.out/'maps').mkdir();(self.out/'lidar_samples').mkdir();self.contact_f=(self.out/'contacts.csv').open('w',newline='');self.contact_w=csv.writer(self.contact_f);self.contact_w.writerow(['t','a','b'])
        from gz.msgs10.contacts_pb2 import Contacts
        for i in range(len(self.sc['obstacles'])):
            if not self.be.node.subscribe(Contacts,f'/research/est/contact/est_obs_{i}',self.contact_cb):print('Contact subscription refused',i,flush=True)
    def contact_cb(self,msg):
        with self.lock:
            self.contact_messages+=1
            for c in msg.contact:
                a=str(getattr(c.collision1,'name',c.collision1));d=str(getattr(c.collision2,'name',c.collision2))
                if 'x500_research' in a+' '+d or 'payload' in a+' '+d:self.contact_pending.append((a,d))
    def append_history(self):
        # base position and orientation from estimator, NOT native state service
        self.hist.append((self.be.t,dm.base(self.x,self.pl).copy(),self.x[6:10].copy(),bool(self.pl.loaded)));self.truth_hist.append((self.be.t,self.truth_x[:3].copy(),bool(self.pl.loaded)))
        if self.mode in ACA_MODES and self.sensors.f.calibration is not None:
            self.aca_current=position_allowance(self.sensors.f.P,self.sensors.f.nis,self.pl.com,self.mode)
            self.aca_history.append((self.be.t,self.aca_current,bool(self.pl.loaded)))
    def pose_at(self,t):
        rows=list(self.hist);tt=np.array([r[0] for r in rows]);j=int(np.searchsorted(tt,t));
        if j==0 or j==len(rows):
            r=rows[0 if j==0 else -1]
            if abs(r[0]-t)>.025:raise RuntimeError('LIDAR_INFRA: missing estimated pose history')
            p,q=r[1:3]
        else:
            a,d=rows[j-1],rows[j];w=(t-a[0])/(d[0]-a[0]);p=(1-w)*a[1]+w*d[1];q=Slerp([0,1],Rotation.from_quat([a[2],d[2]]))([w]).as_quat()[0]
        return p+Rotation.from_quat(q).apply([0,0,.355]),q
    def init_sensors(self):
        self.truth_x=self.be.initialize()
        # Allow native sensors to publish; no state-service values passed to the estimator.
        for _ in range(10):self.truth_x=self.be.step(np.zeros(4))
        self.x=self.sensors.advance(self.be.t,np.zeros(4),.2,self.pl,True);self.append_history();self.start=self.be.t
        with self.lock:self.joint='detached'
        print('ESTIMATOR_READY',self.be.t,dm.base(self.x,self.pl).tolist(),flush=True)
    def event(self,name,g=None):
        self.phase=name;self.goal=np.array(g if g is not None else [np.nan]*3);self.wp=self.goal.copy();self.block=None;self.filter=None;self.prev=None;self.truth_prev=None;self.planner=Planner();self.phase_t=self.be.t;self.prev_nom=None;self.interrupt_start=None;self.warm=None;self.backup_active=False
        obj,j,_=self.payload();self.events.append(dict(phase=name,t=self.be.t,base=dm.base(self.truth_x,self.pl).tolist(),estimated_base=dm.base(self.x,self.pl).tolist(),payload=obj.tolist(),joint=j,goal=None if g is None else list(map(float,g))));print(name,self.goal.tolist() if g is not None else '',flush=True)
    def switch(self,load):
        self.pl,self.K,self.P,self.rho=self.models[int(load)];self.be.pl=self.pl;self.x=self.sensors.f.state(self.pl);raw=self.be.state();self.truth_x=self.pl.to_com(raw[4:]);self.block=None;self.filter=None;self.prev=None;self.truth_prev=None;self.warm=None
    def clearance(self,x,contact=False):
        obs=float(distance(x[:2],self.sc['obstacles'])-.4);room=float(np.min(np.r_[x[:2]-[-4.925,-4.425],[4.925,4.425]-x[:2]])-.4);ceil=C['ceiling_com_z_m']-x[2];floor=x[2]-C['floor_free_flight_com_z_m'] if not contact else np.inf;return obs,min(obs,room,ceil,floor)
    def step(self,u,compute=0.,contact=False):
        u=np.asarray(u,float);old=self.x.copy();oldtruth=self.truth_x.copy();pred=oldtruth.copy()
        if not contact:
            for _ in range(20):pred=self.pl.step(pred,u)
        self.truth_x=self.be.step(u);est_start=time.perf_counter();self.x=self.sensors.advance(self.be.t,u,DT,self.pl);est_time=time.perf_counter()-est_start;self.append_history();self.u=u.copy();p=dm.base(self.truth_x,self.pl);obj,j,_=self.payload();f=self.sensors.f
        e=np.r_[np.linalg.norm(self.x[:3]-self.truth_x[:3]),np.linalg.norm(self.x[3:6]-self.truth_x[3:6]),(Rotation.from_quat(self.x[6:10]).inv()*Rotation.from_quat(self.truth_x[6:10])).magnitude(),np.linalg.norm(self.x[10:13]-self.truth_x[10:13]),np.max(abs(self.x[13:]-self.truth_x[13:]))];self.esterr.append(e);self.est_state_writer.writerow([self.be.t,self.phase,int(self.pl.loaded),*self.x]);self.count['estimate_bound_exceedances']+=int(e[0]>C['est_position_bound_m']);self.ew.writerow([self.be.t,self.phase,*e,*np.sqrt(np.diag(f.P)[:3]),f.n_nav,f.n_imu,self.be.t-f.last_nav,self.be.t-f.last_imu,est_time]);err=np.full(5,np.nan)
        if self.mode in ACA_MODES and self.aca_current is not None:
            a=self.aca_current
            row=dict(t=self.be.t,phase=self.phase,**a.as_dict(),actual_error_m=float(e[0]),exceeded=bool(e[0]>a.radius))
            self.aca_rows.append(row);self.aca_f.write(json.dumps(row)+'\n');self.aca_f.flush()
        if not contact:
            err=np.r_[np.linalg.norm(pred[:3]-self.truth_x[:3]),np.linalg.norm(pred[3:6]-self.truth_x[3:6]),(Rotation.from_quat(pred[6:10]).inv()*Rotation.from_quat(self.truth_x[6:10])).magnitude(),np.linalg.norm(pred[10:13]-self.truth_x[10:13]),np.max(abs(pred[13:]-self.truth_x[13:]))];self.maxerr=np.maximum(self.maxerr,err)
        obs,c=self.clearance(self.truth_x,contact);self.min_clear=min(self.min_clear,c);self.min_obstacle=min(self.min_obstacle,obs);self.n+=1;self.csv.writerow([self.be.t,self.phase,int(self.pl.loaded),*p,*self.truth_x,*u,*self.goal,*self.wp,*obj,j or 'unknown',c,*err,compute,int(contact)])
        if self.n%5==0:self.f.flush();self.ef.flush();self.est_state_file.flush()
        with self.lock:contacts=self.contact_pending[:];self.contact_pending.clear()
        for a,d in contacts:
            key=tuple(sorted((a,d)));self.contact_count+=int(self.be.t-self.last_contact.get(key,-100)>.2);self.last_contact[key]=self.be.t;self.contact_w.writerow([self.be.t,a,d])
        if contacts:self.contact_f.flush();self.failure_kind='physical_contact';raise RuntimeError('PHYSICAL_CONTACT_REPORTED')
        if c<0:self.count['sampled_violations']+=1;self.failure_kind='sampled_safety_violation';raise RuntimeError('SAMPLED_SAFETY_ENVELOPE_VIOLATION')
        if p[2]<.12 or p[2]>2.2 or dm.tilt(self.truth_x)>.65 or np.linalg.norm(self.truth_x[10:13])>5 or np.any(abs(p[:2])>4.4):self.failure_kind='flight_envelope';raise RuntimeError('Commissioning flight envelope exceeded')
    def target(self,g,plan=False,contact=False):
        start=time.perf_counter();p=dm.base(self.x,self.pl);free=not contact or (self.phase=='TAKEOFF' and p[2]>.40) or (self.phase=='LAND' and p[2]>.36)
        # All methods share contact transition policy; no formal free-flight claim there.
        if not free:
            self.block=None;self.wp=np.asarray(g,float);_,ref,di,self.warm=dm.controller('PD',self.x,self.wp+self.pl.com,self.I,self.pl,self.K,self.warm);u=np.clip(self.pl.hover-100*self.K@b.xi(self.x,ref,self.pl.hover),0,1000) if di else b.ctrl(self.x,ref,self.pl.m,self.pl.J,self.pl.Binv);self.step(u,time.perf_counter()-start,True);return
        lower=C['floor_free_flight_com_z_m']
        if self.filter is None:
            self.filter=ACAFilter(self.pl,self.K,self.P,self.rho,C,self.mode) if self.mode in ACA_MODES else Filter(self.pl,self.K,self.P,self.rho,C,self.mode);self.prev=self.x[:3].copy();self.truth_prev=self.truth_x[:3].copy()
            # Actual previous estimated sample when available; reset across mode/phase boundary is logged by record.
            # History for position uses base samples with current COM transform, no truth.
            self.history_valid=False
            if self.mode in ACA_MODES:self.aca_prev=self.aca_current
            if len(self.hist)>=6:
                t,pp,qq,loaded=list(self.hist)[-6];tt,pt,tl=list(self.truth_hist)[-6]
                if abs(t-(self.be.t-.1))<.011 and loaded==bool(self.pl.loaded) and tl==loaded:
                    self.prev=pp+Rotation.from_quat(qq).apply(self.pl.com);self.truth_prev=pt.copy();self.history_valid=True
                    if self.mode in ACA_MODES:
                        matches=[a for ts,a,ld in self.aca_history if abs(ts-t)<1e-8 and ld==loaded]
                        if not matches:raise RuntimeError('ACA: missing synchronized history allowance')
                        self.aca_prev=matches[-1]
        if self.block is None:
            m=self.lidar.read(self.be.t);
            if self.lidar.last-self.last_scan_saved>=.499:
                with self.lidar.lock:msg=self.lidar.msg
                if msg is not None:
                    stamp=msg.header.stamp.sec+1e-9*msg.header.stamp.nsec;origin,quat=self.pose_at(stamp);np.savez_compressed(self.out/'lidar_samples'/f'scan_{stamp:.3f}.npz',ranges=np.array(msg.ranges,dtype=np.float32),count=int(msg.count),vertical_count=int(msg.vertical_count),angles=np.array([msg.angle_min,msg.angle_step,msg.vertical_angle_min,msg.vertical_angle_step]),estimated_world_pose=np.r_[origin,quat],stamp=stamp);self.last_scan_saved=stamp
            tr=self.old.read(self.be.t) if self.old is not None else np.empty((0,13));self.filter.map=m;self.count['decisions']+=1
            if m.version!=self.mapver:np.savez_compressed(self.out/'maps'/f'map_{m.version:05d}.npz',points=m.points);self.mapver=m.version
            self.wp=self.planner.update(p,np.asarray(g),m,self.be.t) if plan else np.asarray(g,float);self.filter.goal=self.wp+self.pl.com if plan else None
            _,nom,di,self.warm=dm.controller('PD',self.x,self.wp+self.pl.com,self.I,self.pl,self.K,self.warm);forced=False;injected=False;elapsed=self.be.t-self.phase_t
            # Same held nominal command for every mode during an interruption. Full switches to stored backup.
            if self.phase=='FLY_TO_PLACE_LOADED' and self.sc['event']=='outage' and 2<=elapsed<10:
                forced=True
                if self.prev_nom is not None:nom,di=self.prev_nom[0].copy(),self.prev_nom[1]
            else:self.prev_nom=(nom.copy(),di)
            if self.phase=='FLY_TO_PLACE_LOADED' and self.sc['event']=='unsafe' and len(m.points):
                near=m.nearest(self.x[:2]);delta=near-self.x[:2]
                if self.interrupt_start is None and elapsed>=1 and np.linalg.norm(delta)<1.15:self.interrupt_start=self.be.t
                if self.interrupt_start is not None and self.be.t-self.interrupt_start<2:nom=np.r_[2*delta/max(np.linalg.norm(delta),1e-9),np.clip(2.2*(g[2]+self.pl.com[2]-self.x[2])-2.2*self.x[5],-2,2)];di=False;injected=True
            self.count['forced_cycles']+=int(forced);self.count['injected_cycles']+=int(injected)
            if self.mode in ACA_MODES:
                # A new payload model changes the COM lever arm; recompute at decision time.
                self.aca_current=position_allowance(self.sensors.f.P,self.sensors.f.nis,self.pl.com,self.mode)
                if not self.history_valid:self.aca_prev=self.aca_current
                aca_info=self.filter.set_allowances(self.aca_current,self.aca_prev)
                self.aca_decisions.append(aca_info)
            else:aca_info=None
            x0=self.x.copy();prev=self.prev.copy();path=self.filter.roll(x0,nom,di) if self.mode!='planner' else None;nomok=self.filter.valid(path,prev,tr,True,lower=lower) if path is not None else None;self.count['nominal_rejections']+=int(nomok is False)
            if aca_info is not None:
                aca_info['nominal_fixed_residual']=float(np.min(Filter.residuals(self.filter,path,prev,tr,True,lower=lower)))
                aca_info['nominal_aca_residual']=float(np.min(self.filter.residuals(path,prev,tr,True,lower=lower)))
            rec=dict(t=self.be.t,phase=self.phase,mode=self.mode,map_version=m.version,planner_status=self.planner.status if plan else 'DIRECT',nominal_ok=None if nomok is None else int(nomok),history_valid=int(self.history_valid),forced=int(forced),injected=int(injected))
            self.df.write(json.dumps(dict(**rec,x=x0.tolist(),prev=prev.tolist(),nominal=nom.tolist(),nominal_direct=bool(di),tracks=tr.tolist(),loaded=bool(self.pl.loaded),goal=self.wp.tolist(),aca=aca_info))+'\n');self.df.flush()
            opt_before=self.filter.optimization_attempts
            try:ref,direct,backup=self.filter.choose(x0,prev,nom,di,tr,self.mode,forced,lower)
            except RuntimeError as exc:
                self.count['nlp_attempts']+=self.filter.optimization_attempts-opt_before;self.count['filter_rejections']+=1;self.count['recovery_rejections']+=self.filter.recovery_rejects;self.failure_kind='algorithm_no_solution';self.sw.writerow(dict(**rec,candidate_rejections=self.filter.rejects,recovery_rejections=self.filter.recovery_rejects,compute_s=time.perf_counter()-start,error=str(exc)));self.sf.flush();(self.out/'failure_filter_details.json').write_text(json.dumps(dict(t=self.be.t,candidate_rejections=self.filter.rejects,recovery_rejections=self.filter.recovery_rejects,terminal_position_radius_m=float(self.filter.dp),diagnostics=self.filter.diagnostics),indent=2));raise
            self.count['nlp_attempts']+=self.filter.optimization_attempts-opt_before
            self.count['nlp_accepted']+=int(any(q.get('stage')=='progress_nlp_verified' for q in self.filter.diagnostics))
            pred=self.filter.roll(x0,ref,direct) if self.mode!='planner' else None;res=float(np.min(self.filter.residuals(pred,prev,tr,True,lower=lower))) if self.mode!='planner' else None;changed=bool(backup or direct!=di or np.linalg.norm(ref-nom)>1e-9);self.count['interventions']+=int(changed);self.count['backup_cycles']+=int(backup);self.count['recovery_rejections']+=self.filter.recovery_rejects;self.count['nlp_successes']+=int(self.filter.last_nlp)
            if backup and not self.backup_active:self.backup_active=True;self.backup_start=self.be.t;self.episode_recovered=False;self.count['backup_episodes']+=1
            if not backup:self.backup_active=False
            tar=None if self.filter.target is None else self.filter.target.copy();L=self.filter.term['L'];v0=None if tar is None else float(np.linalg.norm(L@b.xi(self.truth_x,tar,self.pl.hover))**2)
            self.block=dict(rec=rec,x=x0,truth=self.truth_x.copy(),truthprev=self.truth_prev.copy(),ref=ref,direct=direct,backup=backup,nom=nom.copy(),nomdi=di,changed=changed,pred=pred,res=res,tar=tar,V=v0,n=0,compute=0.,dev=0.,ep=0.,recovery_horizon=self.filter.last_horizon,rej=self.filter.rejects,rrej=self.filter.recovery_rejects,aca_start=self.aca_current)
        q=self.block;u=np.clip(self.pl.hover-100*self.K@b.xi(self.x,q['ref'],self.pl.hover),0,1000) if q['direct'] else b.ctrl(self.x,q['ref'],self.pl.m,self.pl.J,self.pl.Binv);un=np.clip(self.pl.hover-100*self.K@b.xi(self.x,q['nom'],self.pl.hover),0,1000) if q['nomdi'] else b.ctrl(self.x,q['nom'],self.pl.m,self.pl.J,self.pl.Binv);dev=DT*float(np.sum((u-un)**2));q['dev']+=dev;self.dev+=dev;ct=time.perf_counter()-start;q['compute']+=ct;self.step(u,ct,False);q['n']+=1
        if q['pred'] is not None:
            ep=float(np.linalg.norm(self.truth_x[:3]-q['pred'][q['n'],:3]));q['ep']=max(q['ep'],ep);self.count['model_position_bound_exceedances']+=int(ep>C['assumed_position_tube_m'])
        if q['n']==5:
            self.count['completed_decisions']+=1;self.count['deadline_misses']+=int(q['compute']>.1);self.times.append(q['compute']);h=lambda x:float(distance(x[:2],self.sc['obstacles'])-.4);psi=h(self.truth_x)-(MAP_RHO1+MAP_RHO2)*h(q['truth'])+MAP_RHO1*MAP_RHO2*h(q['truthprev']) if self.history_valid else None;self.count['negative_residuals']+=int(psi is not None and psi< -1e-8);Vn=None if q['tar'] is None else float(np.linalg.norm(self.filter.term['L']@b.xi(self.truth_x,q['tar'],self.pl.hover))**2);before=q['V'] is not None and q['V']<=.25**2;after=Vn is not None and Vn<=.25**2
            if q['backup'] and q['direct'] and np.allclose(q['ref'],q['tar']) and before:self.count['terminal_transitions']+=1;self.count['terminal_exits']+=int(not after)
            if q['backup'] and after and not self.episode_recovered:self.episode_recovered=True;self.count['recovery_successes']+=1;self.recovery_times.append(self.be.t-self.backup_start)
            ah=lambda x:np.array([x[2]-lower,C['ceiling_com_z_m']-x[2]]);wh=lambda x:np.r_[x[:2]-[-4.35,-3.95],np.array([4.35,3.95])-x[:2]];ap=float(np.min(ah(self.truth_x)-.7*ah(q['truth'])+.1225*ah(q['truthprev']))) if self.history_valid else None;wpsi=float(np.min(wh(self.truth_x)-.7*wh(q['truth'])+.1225*wh(q['truthprev']))) if self.history_valid else None
            self.sw.writerow(dict(**q['rec'],selected_ok=None if q['res'] is None else int(q['res']>=-1e-8),min_predicted_residual=q['res'],true_distance_psi2=psi,true_altitude_psi2_min=ap,true_workspace_psi2_min=wpsi,true_clearance_m=h(self.truth_x),backup=int(q['backup']),intervention=int(q['changed']),candidate_rejections=q['rej'],recovery_rejections=q['rrej'],recovery_horizon=q['recovery_horizon'],terminal_before=int(before),terminal_after=int(after),V_before=q['V'],V_after=Vn,compute_s=q['compute'],motor_deviation=q['dev'],prediction_pos_error_m=q['ep'] if q['pred'] is not None else None,error=''));self.sf.flush();self.prev=q['x'][:3].copy();self.truth_prev=q['truth'][:3].copy();self.history_valid=True;self.block=None
            if self.mode in ACA_MODES:self.aca_prev=q['aca_start']
    def goto(self,name,g,plan=False,tol=.07,timeout=100,hold=.6,contact=False):
        self.event(name,g);start=self.be.t;last=start;stable=0.;motion_t=start;motion_p=dm.base(self.x,self.pl)[:2].copy()
        while self.be.t-start<timeout:
            self.target(g,plan,contact);p=dm.base(self.x,self.pl);good=np.linalg.norm(p-g)<tol and np.linalg.norm(self.x[3:6])<.09 and dm.tilt(self.x)<.12;stable=stable+DT if good else 0.
            if stable>=hold and self.block is None:return
            if plan and np.linalg.norm(p[:2]-motion_p)>=.05:motion_p=p[:2].copy();motion_t=self.be.t
            if plan and self.be.t-motion_t>=25 and np.linalg.norm(p[:2]-g[:2])>.15:self.failure_kind='deadlock';raise RuntimeError('SAFE_NO_PROGRESS_TIMEOUT')
            if self.be.t-last>=5:print(name,'t=',round(self.be.t,2),'error=',round(float(np.linalg.norm(p-g)),3),'backup=',self.count['backup_cycles'],'map=',len(self.lidar.map.points),flush=True);last=self.be.t
        self.failure_kind='goal_timeout';raise RuntimeError('Goal timeout '+name)
    def grasp_checked(self,attach,g):
        # The native joint API can attach at arbitrary range. Verify contact with
        # known task fixture using estimated position, plus physical evaluation-only abort.
        # Payload GT is not used to calculate a waypoint or adjust controller.
        obj,_,_=self.payload();p=dm.base(self.truth_x,self.pl)
        if np.linalg.norm(p[:2]-obj[:2])>.075 or not -.025<=p[2]-obj[2]-.225<=.08:self.failure_kind='grasp_geometry';raise RuntimeError('EVALUATOR: grasp/release proximity not met')
        self.grasp(attach,g)
    def run(self):
        self.init_sensors();self.event('PREPARE_UNLOADED')
        for _ in range(100):self.step(np.zeros(4),contact=True)
        # Reinitialize only the estimator after sensor-confirmed stationary startup.
        calibration=self.sensors.f.stationary_initialize();self.calibration_index=len(self.esterr);(self.out/'startup_calibration.json').write_text(json.dumps(calibration,indent=2));self.x=self.sensors.f.state(self.pl)
        self.hist.clear();self.truth_hist.clear();self.append_history()
        print('ESTIMATOR_CALIBRATED',json.dumps(calibration),flush=True)
        # Rebuild pose history under the corrected estimator before LiDAR mapping.
        for _ in range(25):self.step(np.zeros(4),contact=True)
        zhome=float(dm.base(self.x,self.pl)[2]);self.lidar.read(self.be.t)
        self.goto('TAKEOFF',np.r_[self.home,1.5],contact=True);self.goto('FLY_TO_PICKUP',np.r_[A,1.5],True)
        # Fixed task geometry; no simulator payload position in command generation.
        g=np.r_[A,1.02];self.goto('DESCEND_PICKUP',g,tol=.035,hold=1.);self.event('ATTACH',g);self.grasp_checked(True,g);self.switch(True)
        self.goto('ASCEND_LOADED',np.r_[A,1.5]);self.goto('FLY_TO_PLACE_LOADED',np.r_[B,1.5],True)
        g=np.r_[B,1.04];self.goto('DESCEND_PLACE',g,tol=.035,hold=1.);self.event('RELEASE_ON_TABLE_B',g);self.grasp_checked(False,g);self.switch(False);self.hold(g,2.)
        self.goto('ASCEND_UNLOADED',np.r_[B,1.5]);self.goto('RETURN_HOME',np.r_[self.home,1.5],True);self.goto('DESCEND_HOME',np.r_[self.home,max(.45,zhome+.2)],tol=.05);self.event('LAND',np.r_[self.home,zhome-.04]);start=self.be.t;stable=0.
        while self.be.t-start<20:
            self.target(self.goal,False,True);p=dm.base(self.x,self.pl);stable=stable+DT if p[2]<zhome+.035 and np.linalg.norm(self.x[3:6])<.1 and np.linalg.norm(p[:2]-self.home)<.15 else 0.
            if stable>.5:break
        else:raise RuntimeError('Landing not confirmed')
        for _ in range(100):self.step(np.zeros(4),contact=True)
        p=dm.base(self.truth_x,self.pl);obj,j,_=self.payload()
        if np.linalg.norm(p[:2]-self.home)>.20 or p[2]>.40 or j!='detached' or np.linalg.norm(obj[:2]-B)>.12 or abs(obj[2]-.775)>.025:self.failure_kind='mission_evaluation';raise RuntimeError('Final independent ground-truth evaluation failed')
        self.event('COMPLETE')
    def finish(self,status,error):
        for f in (self.ef,self.est_state_file,self.sf,self.df,self.contact_f,self.sensors.trace,self.aca_f):
            if f is not None:f.close()
        super().finish(status,error);p=self.out/'summary.json';s=json.loads(p.read_text());a=np.asarray(self.esterr);f=self.sensors.f
        s['max_free_flight_one_step_errors']=self.maxerr.tolist() if self.n else None;s.update(planner='common LiDAR surface grid + A*; geometry unknown',safety_filter=self.mode,mode=self.mode,scenario=self.scenario,home=self.home.tolist(),estimator='native IMU+NavSat, attitude complementary filter, 9-state KF, motor model; no controller ground-truth state',groundtruth='post-step evaluation and abort only; clock/ack use bridge',certified=False,minimum_obstacle_clearance_m=self.min_obstacle if self.n else None,physical_collision_count=self.contact_count if self.contact_messages else None,physical_contact_message_count=self.contact_messages,estimation_rmse=np.sqrt(np.mean(a*a,axis=0)).tolist() if len(a) else None,estimation_max=np.max(a,axis=0).tolist() if len(a) else None,nav_measurements=f.n_nav,imu_measurements=f.n_imu,nis_mean=float(np.mean(f.nis)) if f.nis else None,failure_kind=self.failure_kind,mean_compute_s=float(np.mean(self.times)) if self.times else None,p95_compute_s=float(np.quantile(self.times,.95)) if self.times else None,max_compute_s=max(self.times) if self.times else None,motor_deviation_integral=self.dev,recovery_times_s=self.recovery_times,**self.count);s['map_rho1']=MAP_RHO1;s['map_rho2']=MAP_RHO2;s['legacy_rho1']=C['rho1'];s['legacy_rho2']=C['rho2'];s['startup_calibration']=f.calibration;post=a[getattr(self,'calibration_index',len(a)):] ;s['post_calibration_samples']=len(post);s['post_calibration_rmse']=np.sqrt(np.mean(post*post,axis=0)).tolist() if len(post) else None;s['post_calibration_position_max_m']=float(np.max(post[:,0])) if len(post) else None;s['post_calibration_bound_exceedances']=int(np.sum(post[:,0]>C['est_position_bound_m'])) if len(post) else None;s['nis_mean_post_calibration']=float(np.mean(f.nis)) if f.calibration is not None and f.nis else None;p.write_text(json.dumps(s,indent=2,allow_nan=False))
        if self.mode in ACA_MODES:
            r=self.aca_rows;d=self.aca_decisions;rad=np.array([a['radius_m'] for a in r]);dec=np.array([a['current']['radius_m'] for a in d]);future=np.array([a['future_m'] for a in d])
            def stats(x):return dict(min=float(x.min()),mean=float(x.mean()),max=float(x.max())) if len(x) else None
            s['aca']=dict(scope='obstacle distance barrier and obstacle terminal screening only',pointwise_nominal_risk=RISK,nis_window=WINDOW,attitude_bound_assumption_rad=ATTITUDE_BOUND_RAD,samples=len(r),sample_radius_m=stats(rad),decision_radius_m=stats(dec),decision_future_m=stats(future),sample_exceedances=sum(a['exceeded'] for a in r),decision_radius_below_v3_fraction=float(np.mean(dec<.015)) if len(dec) else None,mean_beta=float(np.mean([a['beta'] for a in r])) if r else None,certified=False)
            p.write_text(json.dumps(s,indent=2,allow_nan=False))
