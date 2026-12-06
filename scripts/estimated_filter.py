"""Matched ablations: common candidates; optional robust distance, recovery and NLP."""
import numpy as np
from static_safety import CrowdFilter, inequalities
from full_model import b
# For map clearance .53-.40-.045=.085 m and E=.04 m,
# stationary robust psi2 requires rho <= .186. Choose .15 for margin.
MAP_RHO1=MAP_RHO2=.15
MODES=('planner','original','distance','tightened','full','full_nlp')
class Filter(CrowdFilter):
    def __init__(self,pl,K,P,rho,cfg,mode):super().__init__(pl,K,P,rho,cfg);self.mode=mode;self.map=None;self.rejects=0;self.recovery_rejects=0
    def residuals(self,path,prev,tracks,robust,t0=0.,lower=None):
        if self.mode=='original':return super().residuals(path,prev,tracks,True,t0,lower)
        c=self.c;lower=c['floor_free_flight_com_z_m'] if lower is None else lower
        # shared old altitude/workspace constraints, plus assumed state estimation error
        v=super().residuals(path,prev,np.empty((0,13)),True,t0,lower)
        e_est=c['est_position_bound_m'];e_pred=c['assumed_position_tube_m'];e_map=c['map_error_assumption_m'];tight=self.mode in ('tightened','full','full_nlp');ep=e_est+e_pred if tight else 0.;em=e_map if tight else 0.;e0=e_est+(e_pred if t0>=.1-1e-8 else 0.) if tight else 0.;eh=e_est+(e_pred if t0>=.2-1e-8 else 0.) if tight else 0.
        h=self.map.distance(np.vstack([prev[:2],path[:,:2]]))-.4-em
        # Fixed snapshot across history and prediction; robust error applied at all three samples.
        r1=MAP_RHO1;r2=MAP_RHO2;res=[h[1]-e0,h[1]-r1*h[0]-e0-r1*eh,h[-1]-(r1+r2)*h[1]+r1*r2*h[0]-ep-(r1+r2)*e0-r1*r2*eh]
        d=np.linalg.norm(np.diff(path[:,:2],axis=0),axis=1);mid=(path[1:,:2]+path[:-1,:2])/2
        # Lipschitz bound on entire chord, using midpoint + half chord length.
        chord=self.map.distance(mid)-.4-em-ep-d/2-c['assumed_interstep_position_error_m']-.0013
        # Add estimation allowance to legacy linear workspace/altitude residuals.
        return np.r_[v-e_est*(1+r1+r2+r1*r2),res,h[1]-e0,h[2:]-ep,chord]
    def describe(self,path,prev,tracks,robust,t0=0.,lower=None):
        v=self.residuals(path,prev,tracks,robust,t0,lower);return dict(residual=float(np.min(v)),violations=int(np.sum(v< -1e-8)),constraint_index=int(np.argmin(v)))
    def terminal_check(self,x,prev,target,tracks,t,lower):
        if not super().terminal_check(x,prev,target,np.empty((0,13)),t,lower):return False
        ep=self.c['est_position_bound_m']+self.c['assumed_position_tube_m']+self.c['map_error_assumption_m'];r1=MAP_RHO1;r2=MAP_RHO2;h=float(self.map.distance(target[:2])-.4);padding=self.c['map_error_assumption_m']+(1+r1+r2+r1*r2)*self.dp/((1-r1)*(1-r2));return bool(h>=max(padding,self.dp+ep+self.c['assumed_interstep_position_error_m']))
    def targets(self,end,tracks,lower):
        p=end[:3];v=end[3:6];near=self.map.nearest(p[:2]);ts=[p+q*v for q in (.2,0.,-.2,.1,.3)]
        if near is not None:
            w=p[:2]-near;w/=max(np.linalg.norm(w),1e-9);ts.extend(p+.2*v+np.r_[a*w,0.] for a in (.06,.12,.24))
        for q in ts:yield np.clip(q,[-4.30,-3.90,lower+.10],[4.30,3.90,self.c['ceiling_com_z_m']-.10])
    def choose(self,x,prev,nom,direct,tracks,mode,forced,lower):
        self.last_horizon=None;self.last_nlp=False;self.diagnostics=[];self.decision_index+=1;self.rejects=0;self.recovery_rejects=0
        if self.mode=='planner':return nom,direct,False
        full=self.mode in ('full','full_nlp');br=np.clip(-2.2*x[3:6],-2,2);cand=[(nom,direct),(br,False),(np.clip(-5*x[3:6],-2,2),False),(np.zeros(3),False),(x[:3].copy(),True)]+[(np.clip(br+np.r_[1.5*np.cos(th),1.5*np.sin(th),0.],-2,2),False) for th in np.linspace(0,2*np.pi,12,endpoint=False)]
        if not forced or not full:
            for a,di in cand:
                path=self.roll(x,a,di)
                if not self.valid(path,prev,tracks,True,lower=lower):self.rejects+=1;continue
                if not full:return a,di,False
                if self.mode=='full_nlp' and self.goal is not None and self.decision_index-self.last_optimization_index>=5:
                    d=self.goal[:2]-x[:2];adv=(path[-1,:2]-x[:2]+.2*path[-1,3:5])@d/max(np.linalg.norm(d),1e-9)
                    if np.linalg.norm(d)>.15 and adv<.008:
                        self.last_optimization_index=self.decision_index;opt=self.progress_opt(x,prev,nom,direct,tracks,lower)
                        if opt is not None:return opt
                for tar in self.targets(path[-1],tracks,lower):
                    n=self.recover(path[-1],x[:3],tar,tracks,lower,.1)
                    if n>=0:self.target=tar.copy();self.last_horizon=n;self.backup_sequence=list(self.recovery_sequence);return a,di,False
                self.recovery_rejects+=1
        if not full:
            if forced:raise RuntimeError('NOMINAL_COMMAND_INTERRUPTION_NO_BACKUP')
            raise RuntimeError('NO_ADMISSIBLE_CONTROL')
        if self.target is None:raise RuntimeError('NO_ADMISSIBLE_CONTROL_OR_STORED_BACKUP')
        # Revalidate old recovery policy against updated estimated geometry and state.
        y=x.copy();old=prev.copy();seq=list(self.backup_sequence);ok=True
        for j,(a,di) in enumerate(seq):
            path=self.roll(y,a,di)
            if not self.tube_valid(path,old,tracks,j*.1,lower):ok=False;break
            old=y[:3].copy();y=path[-1]
        if ok and seq and self.terminal_check(y,old,self.target,tracks,len(seq)*.1,lower):
            a,di=seq.pop(0);self.backup_sequence=seq;self.last_horizon=len(seq);return a,di,True
        path=self.roll(x,self.target,True)
        if not self.tube_valid(path,prev,tracks,lower=lower):raise RuntimeError('STORED_BACKUP_INVALIDATED')
        n=self.recover(path[-1],x[:3],self.target,tracks,lower,.1)
        if n<0:raise RuntimeError('BACKUP_REVALIDATION_FAILED')
        self.backup_sequence=list(self.recovery_sequence);self.last_horizon=n;return self.target.copy(),True,True
