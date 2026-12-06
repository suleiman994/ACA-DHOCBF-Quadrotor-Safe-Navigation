"""Crowd research candidate, using successful direct-motor mission and real scan input.
No hidden obstacle positions in planner/filter. Evaluator is separate and may stop simulator.
"""
import csv,json,time,math
from collections import deque
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from full_model import A as MASS_AUDIT
from full_model import b,R
from static_world import centers,layout,C,CONTROL
from static_perception import ScanTracker
from static_safety import CrowdFilter
from static_launch import launch_preview,launch_check
from crowd_planner import waypoint,swept_centers
from static_planner import StaticPlanner
import direct_mission as dm
from gz.msgs10.pose_v_pb2 import Pose_V

D=C['cylinder_radius_m']+C['uav_envelope_m'];DT=.02;TS=.1
PHASES=('FLY_TO_PICKUP','FLY_TO_PLACE_LOADED','RETURN_HOME')
class TakeoffPilotComplete(Exception):pass

class CrowdMission(dm.Mission):
    def __init__(self,args):
        super().__init__(args.out,args.controller);self.takeoff_only=getattr(args,"takeoff_only",False);self.mode=args.mode;self.scenario=args.scenario;self.tracker=ScanTracker(self.be.node,CONTROL,self.lidar_pose_at);self.sf=None;self.prev=None;self.block=None;self.tick=0;self.last_nom=None;self.phase_t=0.;self.injection=None;self.poses={};self.motion_measurements=0;self.motion_error=0.;self.scan_rows=0
        self.min_clear=float('inf');self.min_room=float('inf');self.max_z=-np.inf;self.min_z=np.inf;self.init_violations=0;self.actual_negative=0;self.phys_collision_available=False;self.history=deque(maxlen=30);self.prev_valid=False;self.contact_messages=0;self.contact_events=0;self.contact_last={};self.contact_pending=[];self.tube_p_max=0.;self.tube_P_max=0.;self.motor_deviation_integral=0.;self.last_saved_scan=-1.
        self.diag=(self.out/'filter_diagnostics.jsonl').open('w')
        self.counts=dict(decisions=0,interventions=0,backup_cycles=0,forced_cycles=0,injected_cycles=0,terminal_membership_cycles=0,practical_terminal_cycles=0,practical_terminal_exits=0,actual_negative_residuals=0,filter_rejections=0,nominal_rejections=0,deadline_misses=0,nlp_success=0,scan_samples=0,initial_recovery_cycles=0,tube_position_exceedances=0,tube_state_exceedances=0,history_resets=0)
        self.sc=(self.out/'safety.csv').open('w',newline='');self.sw=csv.DictWriter(self.sc,fieldnames=['t','phase','loaded','decision','backup','forced','injected','intervention','nominal_check','predicted_check','actual_h_min','actual_psi2_min','predicted_min_residual','terminal_member','practical_member','practical_next_member','V','V_next','practical_r2','backup_horizon_steps','compute_s','scan_age_s','track_count','actual_altitude_psi2_min','actual_altitude_h_min','history_reset','max_position_tube_error_m','max_full_state_tube_error_P','tube_position_ok','tube_state_ok','nlp_solver_success','nominal_motor_deviation_integral','error']);self.sw.writeheader()
        self.cl=(self.out/'crowd_clearance.csv').open('w',newline='');self.cw=csv.writer(self.cl);self.cw.writerow(['t','phase','cylinder_clearance_m','room_clearance_m','ceiling_clearance_m','min_clearance_m','geometry_source'])
        self.tr=(self.out/'lidar_tracks.csv').open('w',newline='');self.tw=csv.writer(self.tr);self.tw.writerow(['t','scan_t','id','cx','cy','vx','vy','center_error_assumed','age','moving_or_unconfirmed','points','detections','strip_normal_axis','strip_low','strip_high','sweep_low','sweep_high'])
        self.tfile=(self.out/'terminal_inner.csv').open('w',newline='');self.tiw=csv.writer(self.tfile);self.tiw.writerow(['t','phase','backup','V_before','V_after','weighted_error','conditional_disturbance_budget','inside_nominal_before','inside_nominal_after','inside_practical_before','inside_practical_after'])
        self.ot=(self.out/'obstacle_truth.csv').open('w',newline='');self.ow=csv.writer(self.ot);self.ow.writerow(['t','id','x','y','source'])
        self.be.node.subscribe(Pose_V,'/world/research_pickup/pose/info',self.truth_cb)
        self.cf=(self.out/'physical_contacts.csv').open('w',newline='');self.cfw=csv.writer(self.cf);self.cfw.writerow(['t','collision1','collision2'])
        try:
            from gz.msgs10.contacts_pb2 import Contacts
            for name in [f'static_{i}' for i in range(len(C['static']))]+[f'moving_{i}' for i in range(len(C['moving']))]:
                self.be.node.subscribe(Contacts,f'/research/crowd/contact/{name}',self.contact_cb)
            self.phys_collision_available=True
        except Exception as e:print('Optional contact telemetry unavailable:',e,flush=True)
        (self.out/'lidar_samples').mkdir(exist_ok=True)
    def contact_cb(self,msg):
        with self.lock:
            self.contact_messages+=1
            for c in msg.contact:
                a=str(getattr(c.collision1,'name',c.collision1));d=str(getattr(c.collision2,'name',c.collision2))
                if 'x500_research' in a+' '+d or 'payload' in a+' '+d:
                    self.contact_pending.append((a,d))
    def truth_cb(self,msg):
        t=msg.header.stamp.sec+1e-9*msg.header.stamp.nsec
        with self.lock:
            for p in msg.pose:
                if p.name.startswith(('static_','moving_')) and '::' not in p.name:self.poses[p.name]=(t,np.array([p.position.x,p.position.y]))
    def truth(self,t):
        # Evaluation only. No call to this routine in perception, planner or safety decisions.
        expected=centers(t,self.scenario);st,mo=layout(self.scenario);a=expected.copy();src='prescribed_schedule'
        with self.lock:poses=self.poses.copy()
        ok=True
        for i in range(len(mo)):
            q=poses.get('moving_'+str(i))
            if q is None or abs(q[0]-t)>.15:ok=False;continue
            a[len(st)+i]=q[1];self.motion_error=max(self.motion_error,float(np.linalg.norm(q[1]-expected[len(st)+i])));self.motion_measurements+=1
        if mo and ok:src='pose_topic'
        return a,src
    def event(self,name,g=None):
        self.block=None;self.prev=None;self.sf=None;self.timeplan=StaticPlanner(CONTROL);self.tick=0;self.phase_t=self.be.t;self.last_nom=None;self.injection=None;self.ref=None
        super().event(name,g)
    def step(self,u,compute=0.,contact=False):
        # Original state propagation and native motor bridge; evaluation uses moving geometry.
        u=np.asarray(u,float);old=self.x.copy();y=old.copy()
        if not contact:
            for _ in range(20):y=self.pl.step(y,u)
        self.x=self.be.step(u);self.u=u.copy();self.history.append((self.be.t,self.x.copy(),bool(self.pl.loaded)));p=dm.base(self.x,self.pl);obj,j,_=self.payload();err=np.full(5,np.nan)
        if not contact:
            ang=(Rotation.from_quat(y[6:10]).inv()*Rotation.from_quat(self.x[6:10])).magnitude();err=np.r_[np.linalg.norm(y[:3]-self.x[:3]),np.linalg.norm(y[3:6]-self.x[3:6]),ang,np.linalg.norm(y[10:13]-self.x[10:13]),np.max(abs(y[13:17]-self.x[13:17]))];self.maxerr=np.maximum(self.maxerr,err)
        if self.block is not None and self.block['backup']:
            tar=self.block['target'];term=self.sf.term;L=term['L'];v0=float(np.linalg.norm(L@b.xi(old,tar,self.pl.hover))**2);v1=float(np.linalg.norm(L@b.xi(self.x,tar,self.pl.hover))**2);wr=float(np.linalg.norm(L@(b.xi(self.x,tar,self.pl.hover)-b.xi(y,tar,self.pl.hover))));nr=term['r']**2;pr=C['practical_terminal_radius_P']**2
            self.tiw.writerow([self.be.t,self.phase,1,v0,v1,wr,(1-C['terminal_assumed_contraction'])*C['practical_terminal_radius_P'],int(v0<=nr),int(v1<=nr),int(v0<=pr),int(v1<=pr)]);self.tfile.flush()
        obs,src=self.truth(self.be.t);clear=float(np.min(np.linalg.norm(obs-self.x[:2],axis=1)-D));room=float(np.min(np.r_[self.x[:2]-[-4.925,-4.425],np.array([4.925,4.425])-self.x[:2]])-.4);ceil=C['ceiling_com_z_m']-self.x[2];c=min(clear,room,ceil,self.x[2]-C['floor_free_flight_com_z_m'] if not contact else float('inf'))
        self.min_clear=min(self.min_clear,c);self.min_room=min(self.min_room,room);self.max_z=max(self.max_z,p[2]);self.min_z=min(self.min_z,p[2]);self.n+=1
        self.csv.writerow([self.be.t,self.phase,int(self.pl.loaded),*p,*self.x,*u,*self.goal,*self.wp,*obj,j or 'unknown',c,*err,compute,int(contact)])
        self.cw.writerow([self.be.t,self.phase,clear,room,ceil,c,src]);
        if self.n%5==0:
            for i,o in enumerate(obs):self.ow.writerow([self.be.t,i,*o,src])
            self.f.flush();self.cl.flush();self.ot.flush()
        with self.lock:contacts=self.contact_pending[:];self.contact_pending.clear()
        for a,d in contacts:
            key=tuple(sorted((a,d)));last=self.contact_last.get(key,-100.);self.contact_events+=int(self.be.t-last>.2);self.contact_last[key]=self.be.t;self.cfw.writerow([self.be.t,a,d])
        if contacts:self.cf.flush();raise RuntimeError('PHYSICAL_CONTACT_REPORTED: cylinder vs UAV/payload')
        if c<0:
            if self.phase in ('PREPARE_UNLOADED','INITIAL_RECOVERY') and self.scenario=='initial_recovery' and np.max(u)<5:self.init_violations+=1
            else:raise RuntimeError('SAMPLED_SAFETY_ENVELOPE_VIOLATION: simulator stopped; not necessarily collision')
        if p[2]<.12 or p[2]>2.2 or dm.tilt(self.x)>.65 or np.linalg.norm(self.x[10:13])>5 or np.any(abs(p[:2])>4.4):raise RuntimeError('Commissioning flight envelope exceeded; simulator stopped')
    def lidar_pose_at(self,stamp):
        # Interpolate recorded base poses; never use a current pose for an old scan.
        rows=list(self.history)
        if not rows:raise RuntimeError('LIDAR_INFRA: no timestamped base pose')
        def base_pose(row):
            t,x,loaded=row;rot=Rotation.from_quat(x[6:10]);com=np.asarray(MASS_AUDIT['loaded_assumed' if loaded else 'unloaded']['com_base_link_m']);return x[:3]-rot.apply(com),rot
        times=np.array([r[0] for r in rows]);j=int(np.searchsorted(times,stamp))
        if j==0 or j==len(rows):
            row=rows[0 if j==0 else -1]
            if abs(row[0]-stamp)>.011:raise RuntimeError(f'LIDAR_INFRA: pose timestamp not covered: {stamp:.3f}')
            pos,rot=base_pose(row)
        else:
            a,b=rows[j-1],rows[j];pa,ra=base_pose(a);pb,rb=base_pose(b)
            if b[0]-a[0]>.041:raise RuntimeError('LIDAR_INFRA: pose history gap')
            w=(stamp-a[0])/(b[0]-a[0]);pos=(1-w)*pa+w*pb;rot=Slerp([0.,1.],Rotation.from_quat([ra.as_quat(),rb.as_quat()]))([w])[0]
        # SDF: lidar3d_link at z=.32 relative to base_link; sensor at z=.035 relative to link.
        return pos+rot.apply([0.,0.,.355]),rot.as_quat()
    def read_tracks(self):
        tracks=self.tracker.read(self.be.t);stat=self.tracker.last_stats;self.counts['scan_samples']+=1
        for tr in tracks:self.tw.writerow([self.be.t,stat.get('stamp'),tr[7],*tr[:7],stat.get('points'),stat.get('detections'),*tr[8:13]])
        self.tr.flush()
        if self.tracker.last-self.last_saved_scan>=(.099 if self.phase in ("INITIAL_RECOVERY","TAKEOFF") else .999):
            with self.tracker.lock:msg=self.tracker.scan
            if msg is not None:
                p=msg.world_pose.position;q=msg.world_pose.orientation
                np.savez_compressed(self.out/'lidar_samples'/f'scan_{self.tracker.last:.3f}.npz',ranges=np.array(msg.ranges,dtype=np.float32),count=int(msg.count),vertical_count=int(msg.vertical_count),angles=np.array([msg.angle_min,msg.angle_step,msg.vertical_angle_min,msg.vertical_angle_step]),pose=np.array([p.x,p.y,p.z,q.x,q.y,q.z,q.w]),resolved_world_pose=np.r_[self.lidar_pose_at(self.tracker.last)[0],self.lidar_pose_at(self.tracker.last)[1]],stamp=self.tracker.last)
                self.last_saved_scan=self.tracker.last
        return tracks
    def target(self,g,plan=False,contact=False):
        # Ground contact/grasp transition remains outside free-flight certification.
        # During takeoff, engage barrier once clear of ground; during LAND monitor only.
        free=(not contact or (self.phase=='TAKEOFF' and dm.base(self.x,self.pl)[2]>.40) or (self.phase=='LAND' and dm.base(self.x,self.pl)[2]>.36))
        if not free:
            self.block=None
            if self.phase=="TAKEOFF" and (self.ref is None or self.n%5==0):self.read_tracks()
            if self.ref is None or self.n%5==0 or not np.all(np.isfinite(self.ref)):
                self.wp=np.asarray(g,float);_,self.ref,self.direct,self.warm=dm.controller(self.name,self.x,self.wp+self.pl.com,self.I,self.pl,self.K,self.warm)
            u=np.clip(self.pl.hover-100*self.K@b.xi(self.x,self.ref,self.pl.hover),0,1000) if self.direct else b.ctrl(self.x,self.ref,self.pl.m,self.pl.J,self.pl.Binv);self.step(u,0.,True);return
        start=time.perf_counter();lower=C['floor_free_flight_com_z_m'];p=dm.base(self.x,self.pl)
        if self.sf is None:
            self.sf=CrowdFilter(self.pl,self.K,self.P,self.rho,CONTROL);hist=[(abs(t-(self.be.t-.1)),x) for t,x,loaded in self.history if loaded==bool(self.pl.loaded)]
            nearest=min(hist,key=lambda z:z[0]) if hist else None;self.prev_valid=bool(nearest is not None and nearest[0]<.011);self.prev=nearest[1][:3].copy() if self.prev_valid else self.x[:3].copy();self.counts['history_resets']+=int(not self.prev_valid)
        if self.block is None:
            tracks=self.read_tracks();self.counts['decisions']+=1
            if plan:
                # Range-limited map derived exclusively from scans. Include short-horizon moving occupancy.
                # Only use recent, confirmed or conservatively inflated estimates; no true map access.
                self.wp=self.timeplan.update(p,np.asarray(g),tracks,self.be.t,C['planner_margin_m'] if self.scenario!='stress' else .035)
                self.diag.write(json.dumps(dict(stage='time_plan',t=self.be.t,phase=self.phase,status=self.timeplan.last_status,plan_count=self.timeplan.plan_count,plan_start=self.timeplan.t0,cursor=self.timeplan.cursor,waiting=bool(self.timeplan.waiting),replan_reason=self.timeplan.last_reason,wp=self.wp.tolist(),route=self.timeplan.route.tolist()))+'\n')
            else:self.wp=np.asarray(g,float)
            _,nom,direct,self.warm=dm.controller(self.name,self.x,self.wp+self.pl.com,self.I,self.pl,self.K,self.warm)
            elapsed=self.be.t-self.phase_t;loaded=self.phase=='FLY_TO_PLACE_LOADED';forced=loaded and self.scenario=='outage' and 2-1e-8<=elapsed<14-1e-8
            injected=False
            if loaded and self.scenario=='stress' and len(tracks):
                nearest=tracks[np.argmin(np.linalg.norm(tracks[:,:2]-self.x[:2],axis=1))]
                if self.injection is None and np.linalg.norm(nearest[:2]-self.x[:2])<1.45:self.injection=self.be.t
                if self.injection is not None and self.be.t-self.injection<2:
                    q=nearest[:2]-self.x[:2];nom=np.r_[2*q/max(np.linalg.norm(q),1e-9),np.clip(2.2*(1.5+self.pl.com[2]-self.x[2])-2.2*self.x[5],-2,2)];direct=False;injected=True
            if forced and self.last_nom is not None:nom,direct=self.last_nom[0].copy(),self.last_nom[1]
            else:self.last_nom=(nom.copy(),direct)
            self.counts['forced_cycles']+=int(forced);self.counts['injected_cycles']+=int(injected)
            x0=self.x.copy();prev=self.prev.copy();path=self.sf.roll(x0,nom,direct);nomok=self.sf.valid(path,prev,tracks,True,lower=lower);self.counts['nominal_rejections']+=int(not nomok)
            if not nomok:
                self.diag.write(json.dumps(dict(stage='nominal_shadow_rejection',t=self.be.t,phase=self.phase,scan_t=self.tracker.last,nominal=self.sf.describe(path,prev,tracks,True,lower=lower),x=x0.tolist(),prev=prev.tolist(),tracks=tracks.tolist()))+'\n');self.diag.flush()
            self.sf.goal=(self.wp+self.pl.com).copy() if plan else None
            self.sf.planned_wait=bool(plan and self.timeplan.waiting)
            self.sf.route=self.timeplan.suffix(self.be.t)+self.pl.com[:2] if plan and self.timeplan.route is not None and not self.sf.planned_wait else None
            self.sf.timed_refs=np.c_[self.timeplan.references(self.be.t,12)+self.pl.com[:2],np.full(12,self.wp[2]+self.pl.com[2])] if plan and self.timeplan.route is not None else None
            try:ref,di,fb=self.sf.choose(x0,prev,nom,direct,tracks,self.mode,forced,lower)
            except Exception as e:
                self.diag.write(json.dumps(dict(t=self.be.t,phase=self.phase,error=str(e),nominal=self.sf.describe(path,prev,tracks,True,lower=lower),search=self.sf.diagnostics,x=x0.tolist(),prev=prev.tolist(),tracks=tracks.tolist()))+'\n');self.diag.flush();print('FILTER_DIAGNOSTIC:',json.dumps(self.sf.diagnostics),flush=True)
                self.counts['filter_rejections']+=1;self.log(decision=1,forced=int(forced),injected=int(injected),nominal_check=int(nomok),compute_s=time.perf_counter()-start,error=str(e),track_count=len(tracks));raise
            pred=self.sf.roll(x0,ref,di);res=float(np.min(self.sf.tube_residuals(pred,prev,tracks,lower=lower) if fb else self.sf.residuals(pred,prev,tracks,self.mode in ('robust','hocbf','nmpc_dhocbf'),lower=lower)));changed=bool(fb or di!=direct or np.linalg.norm(ref-nom)>1e-9);self.counts['interventions']+=int(changed);self.counts['backup_cycles']+=int(fb);self.counts['nlp_success']+=int(self.sf.last_nlp)
            if changed or not nomok or (plan and np.linalg.norm(self.wp[:2]-p[:2])<.025 and np.linalg.norm(np.asarray(g)[:2]-p[:2])>.15):
                self.diag.write(json.dumps(dict(stage='selected_action',t=self.be.t,phase=self.phase,wp=self.wp.tolist(),nominal=nom.tolist(),selected=ref.tolist(),selected_direct=bool(di),backup=bool(fb),target=None if self.sf.target is None else self.sf.target.tolist(),search=self.sf.diagnostics))+'\n');self.diag.flush()
            tar=self.sf.target;L=self.sf.term['L'];r=C['practical_terminal_radius_P'];V=None if tar is None else float(np.linalg.norm(L@b.xi(x0,tar,self.pl.hover))**2);pm=bool(V is not None and V<=r*r);nm=bool(V is not None and V<=self.sf.term['r']**2)
            self.counts['practical_terminal_cycles']+=int(pm and fb);self.counts['terminal_membership_cycles']+=int(nm and fb)
            self.block=dict(x0=x0,prev=prev,tracks=tracks,ref=ref,direct=di,backup=fb,forced=forced,injected=injected,changed=changed,nomok=nomok,res=res,target=None if tar is None else tar.copy(),V=V,pm=pm,nm=nm,n=0,compute=0.,start_t=self.be.t,horizon=self.sf.last_horizon,pred=pred,nom=nom.copy(),nom_direct=direct,tube_p=0.,tube_P=0.,motor_dev=0.,history_valid=self.prev_valid,nlp_success=int(self.sf.last_nlp))
        q=self.block;u=np.clip(self.pl.hover-100*self.K@b.xi(self.x,q['ref'],self.pl.hover),0,1000) if q['direct'] else b.ctrl(self.x,q['ref'],self.pl.m,self.pl.J,self.pl.Binv);ct=time.perf_counter()-start;q['compute']+=ct
        unom=np.clip(self.pl.hover-100*self.K@b.xi(self.x,q['nom'],self.pl.hover),0,1000) if q['nom_direct'] else b.ctrl(self.x,q['nom'],self.pl.m,self.pl.J,self.pl.Binv);dev=float(DT*np.sum((u-unom)**2));q['motor_dev']+=dev;self.motor_deviation_integral+=dev
        self.step(u,ct,False);q['n']+=1
        yp=q['pred'][q['n']];ep=float(np.linalg.norm(self.x[:3]-yp[:3]));eP=float(np.linalg.norm(self.sf.term['L']@(b.xi(self.x,q['x0'][:3],self.pl.hover)-b.xi(yp,q['x0'][:3],self.pl.hover))));q['tube_p']=max(q['tube_p'],ep);q['tube_P']=max(q['tube_P'],eP);self.tube_p_max=max(self.tube_p_max,ep);self.tube_P_max=max(self.tube_P_max,eP);self.counts['tube_position_exceedances']+=int(ep>C['assumed_position_tube_m']);self.counts['tube_state_exceedances']+=int(eP>C['assumed_full_state_tube_P'])
        if self.name=='PID' and not q['changed']:self.I=np.clip(self.I+DT*(self.wp+self.pl.com-self.x[:3]),-1.5,1.5)
        if q['n']==5:
            # Ground-truth residual for time-varying prescribed cylinders: post-step evaluation only.
            t=q['start_t'];o0=centers(t,self.scenario);op=centers(t-.1,self.scenario);o1=centers(t+.1,self.scenario);h=lambda p,o:np.sum((p[:2]-o)**2,axis=1)-D*D
            h0=h(q['x0'],o0);hp=h(q['prev'],op);h1=h(self.x,o1);res=float(np.min(h1-(C["rho1"]+C["rho2"])*h0+C["rho1"]*C["rho2"]*hp)) if q['history_valid'] else None;hh=float(np.min(h1));tar=q['target'];Vn=None if tar is None else float(np.linalg.norm(self.sf.term['L']@b.xi(self.x,tar,self.pl.hover))**2);pn=bool(Vn is not None and Vn<=C['practical_terminal_radius_P']**2);self.counts['practical_terminal_exits']+=int(q['backup'] and q['pm'] and not pn);self.counts['actual_negative_residuals']+=int(res is not None and res< -1e-8);self.counts['deadline_misses']+=int(q['compute']>.1)
            ah=np.array([self.x[2]-lower,C['ceiling_com_z_m']-self.x[2]]);ah0=np.array([q['x0'][2]-lower,C['ceiling_com_z_m']-q['x0'][2]]);ahp=np.array([q['prev'][2]-lower,C['ceiling_com_z_m']-q['prev'][2]]);ares=float(np.min(ah-.70*ah0+.1225*ahp)) if q['history_valid'] else None
            self.log(decision=1,backup=int(q['backup']),forced=int(q['forced']),injected=int(q['injected']),intervention=int(q['changed']),nominal_check=int(q['nomok']),predicted_check=int(q['res']>=-1e-8),actual_h_min=hh,actual_psi2_min=res,predicted_min_residual=q['res'],terminal_member=int(q['nm']),practical_member=int(q['pm']),practical_next_member=int(pn),V=q['V'],V_next=Vn,practical_r2=C['practical_terminal_radius_P']**2,backup_horizon_steps=q['horizon'],compute_s=q['compute'],scan_age_s=self.be.t-self.tracker.last,track_count=len(q['tracks']),actual_altitude_psi2_min=ares,actual_altitude_h_min=float(np.min(ah)),history_reset=int(not q['history_valid']),max_position_tube_error_m=q['tube_p'],max_full_state_tube_error_P=q['tube_P'],tube_position_ok=int(q['tube_p']<=C['assumed_position_tube_m']),tube_state_ok=int(q['tube_P']<=C['assumed_full_state_tube_P']),nlp_solver_success=q['nlp_success'],nominal_motor_deviation_integral=q['motor_dev'],error='')
            self.prev=q['x0'][:3].copy();self.prev_valid=True;self.block=None
    def log(self,**kw):self.sw.writerow(dict(t=self.be.t,phase=self.phase,loaded=int(self.pl.loaded),**kw));self.sc.flush()
    def goto(self,name,g,plan=False,tol=.07,timeout=90,hold=.6,contact=False):
        if name=='TAKEOFF':
            self.event('INITIAL_RECOVERY',g);start=self.be.t;preview_sf=CrowdFilter(self.pl,self.K,self.P,self.rho,CONTROL)
            xp,pp,delay=launch_preview(self.x,np.asarray(g)+self.pl.com,self.pl,self.K,self.name)
            while True:
                tr=self.read_tracks();margin=np.min(np.linalg.norm(tr[:,:2]-self.x[:2],axis=1)-D-tr[:,4]) if len(tr) else float('-inf')
                elapsed=self.be.t-start;ready=False;detail={}
                if elapsed>=1.2 and margin>.10 and self.be.t-self.tracker.last<=.12:
                    if self.mode=='robust':
                        # Commissioning heuristic: preview engagement state against CURRENT scan.
                        # No fake future measurement. Actual handoff must be independently verified.
                        ready,detail=launch_check(preview_sf,xp,pp,tr,0.,np.asarray(g)+self.pl.com,self.name)
                    else:ready=True
                    self.diag.write(json.dumps(dict(stage='ground_launch_preview',t=self.be.t,ready=ready,model_launch_delay=delay,**detail))+'\n');self.diag.flush()
                if ready:print('LAUNCH_READY (preview only):',json.dumps(detail),flush=True);break
                if elapsed>12:raise RuntimeError('NO_FEASIBLE_LAUNCH_WINDOW: grounded, preview rejected')
                for _ in range(5):self.step(np.zeros(4),contact=True)
                self.counts['initial_recovery_cycles']+=1
        self.event(name,g);self.ref=None;stable=0.;start=self.be.t;last=start;motion_t=start;motion_p=dm.base(self.x,self.pl)[:2].copy()
        while self.be.t-start<timeout+35:
            self.target(g,plan,contact);p=dm.base(self.x,self.pl);good=np.linalg.norm(p-g)<tol and np.linalg.norm(self.x[3:6])<.09 and dm.tilt(self.x)<.12;stable=stable+DT if good else 0.
            done=not(name=='FLY_TO_PLACE_LOADED' and self.scenario=='outage') or self.counts['forced_cycles']>=120
            if stable>=hold and self.block is None and done:
                if name=='TAKEOFF' and self.takeoff_only:
                    self.event('TAKEOFF_PILOT_COMPLETE',g);raise TakeoffPilotComplete()
                return
            if plan:
                if np.linalg.norm(p[:2]-motion_p)>=.05:motion_p=p[:2].copy();motion_t=self.be.t
                if self.be.t-motion_t>=25 and self.block is None and np.linalg.norm(p[:2]-np.asarray(g)[:2])>.15:
                    self.diag.write(json.dumps(dict(stage='no_progress_timeout',t=self.be.t,phase=name,base=p.tolist(),wp=self.wp.tolist(),last_motion_t=motion_t))+'\n');self.diag.flush()
                    raise RuntimeError('SAFE_NO_PROGRESS_TIMEOUT: 25s without 0.05m horizontal displacement; simulation only')
            if self.be.t-last>=5:print(f'{name}: t={self.be.t:.1f}, error={np.linalg.norm(p-g):.3f}, backup={self.counts["backup_cycles"]}',flush=True);last=self.be.t
        raise RuntimeError('Goal timeout: '+name)
    def run(self):
        try:super().run()
        except TakeoffPilotComplete:
            print('TAKEOFF PILOT ONLY — no pick/place mission claim',flush=True)
    def finish(self,status,error):
        for f in (self.sc,self.cl,self.tr,self.ot,self.tfile,self.cf,self.diag):f.close()
        super().finish(status,error);p=self.out/'summary.json';s=json.loads(p.read_text());s.update(mode=self.mode,scenario=self.scenario,planner='LiDAR scan-only persistent static visibility graph; no true scene supplied',safety_filter='conditional DHOCBF throughout checked nonlinear prefix and stored recovery policy suffix; no robust certificate',takeoff_only=self.takeoff_only,obstacle_rho=[C['rho1'],C['rho2']],backup_safety_test='DHOCBF + geometric constraints on all checked blocks',stationary_class='known static class; unknown positions',certified=False,minimum_geometry_clearance_m=self.min_clear if self.n else None,minimum_room_clearance_m=self.min_room if self.n else None,max_base_z_m=float(self.max_z) if self.n else None,min_base_z_m=float(self.min_z) if self.n else None,initial_envelope_violation_samples=self.init_violations,moving_pose_measurements=self.motion_measurements,moving_pose_max_schedule_error_m=self.motion_error if self.motion_measurements else None,physical_collision_count=self.contact_events if self.contact_messages>0 else None,physical_contact_message_count=self.contact_messages,physical_contact_scope="cylinders only; zero requires contact telemetry; grouped reports within 0.2s",max_position_tube_error_m=self.tube_p_max,max_full_state_tube_error_P=self.tube_P_max,nominal_motor_deviation_integral=self.motor_deviation_integral,**self.counts);p.write_text(json.dumps(s,indent=2,allow_nan=False))

def make_mission(args):return CrowdMission(args)
