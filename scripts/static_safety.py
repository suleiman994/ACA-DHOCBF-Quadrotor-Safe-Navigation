"""Full-state predictive barrier and recovery filter. Robust design is conditional.
No certified tube or terminal set on Gazebo; numeric assumptions are explicit.
"""
import numpy as np
from scipy.optimize import minimize
from numba import njit
from full_model import b
from cylinder_candidate import terminal_design

@njit(cache=True)
def correlated_lower(ds,ts,coeff,d,E,W,ao,ep,dt,t0):
    # Shared center and velocity error at decision time; bounded acceleration remainder.
    c0=0.;c1=0.;c2=0.;a0=np.zeros(2);a1=np.zeros(2);h=0.;loss=0.
    for j in range(len(coeff)):
        c=coeff[j];t=ts[j];v=ds[j];c0+=c;c1+=c*t;c2+=c*t*t;a0+=c*v;a1+=c*t*v;h+=c*(v@v-d*d)
        R=.5*ao*t*t+(ep if t+t0>=dt-1e-8 else 0.)
        loss+=abs(c)*(2*(np.linalg.norm(v)+E+abs(t)*W)*R+R*R)
    return h-2*E*np.linalg.norm(a0)-2*W*np.linalg.norm(a1)+min(0.,c0)*E*E+min(0.,c2)*W*W-2*E*W*abs(c1)-loss

@njit(cache=True)
def inequalities(path,prev,tracks,robust,lo,hi,d,ep,ev,ao,t0,upper,lower,dt=.1,rho1o=.35,rho2o=.35,vmax=.45,inter=.008):
    vals=[]
    for o in tracks:
        p=o[:2];v=o[2:4];mov=o[6];age=o[5];err=o[4] if robust else 0.
        # snapshot extrapolates only up to 1.2s. Treat dynamic/unconfirmed tracks conservatively.
        aa=mov*ao if robust else 0.;ww=mov*ev if robust else 0.;speed=np.linalg.norm(v)
        E=err+min(ww*age+.5*aa*age*age,mov*(vmax+speed)*age)+mov*speed*max(0.,age-1.2) if robust else 0.
        W=min(ww+aa*age,mov*(vmax+speed)) if robust else 0.
        ts=np.array([-dt,0.,dt]);ds=np.empty((3,2))
        ds[0]=prev[:2]-p-v*(t0+ts[0]);ds[1]=path[0,:2]-p-v*t0;ds[2]=path[-1,:2]-p-v*(t0+ts[2]);Et=E+min(W*t0+.5*aa*t0*t0,mov*(vmax+speed)*t0);Wt=min(W+aa*t0,mov*(vmax+speed))
        if robust and len(o)>=13 and o[8]>=0 and age>.22:
            # Stale, recognized mover: static barrier on conservative swept rectangle.
            # Its distance lower bound does not depend on stale velocity estimates.
            ax=int(o[8]);h=np.empty(3);errh=np.zeros(3)
            for jj in range(3):
                pos=prev if jj==0 else (path[0,:3] if jj==1 else path[-1,:3]);cross=max(0.,o[9]-pos[ax],pos[ax]-o[10]);along=max(0.,o[11]-pos[1-ax],pos[1-ax]-o[12]);dist=np.sqrt(cross*cross+along*along);h[jj]=dist*dist-d*d
                if jj==2 or t0+ts[jj]>=dt-1e-8:errh[jj]=2*dist*ep+ep*ep
            vals.append(h[1]-errh[1]);vals.append(h[1]-rho1o*h[0]-errh[1]-rho1o*errh[0]);vals.append(h[2]-(rho1o+rho2o)*h[1]+rho1o*rho2o*h[0]-errh[2]-(rho1o+rho2o)*errh[1]-rho1o*rho2o*errh[0])
        else:
            vals.append(correlated_lower(ds,ts,np.array([0.,1.,0.]),d,Et,Wt,aa,ep if robust else 0.,dt,t0))
            vals.append(correlated_lower(ds,ts,np.array([-rho1o,1.,0.]),d,Et,Wt,aa,ep if robust else 0.,dt,t0))
            vals.append(correlated_lower(ds,ts,np.array([rho1o*rho2o,-rho1o-rho2o,1.]),d,Et,Wt,aa,ep if robust else 0.,dt,t0))
        for j in range(len(path)):
            t=t0+j*.02;rad=E+min(W*t+.5*aa*t*t,mov*(vmax+speed)*t) if robust else 0.
            dist=np.linalg.norm(path[j,:2]-p-v*t)-rad
            if robust and len(o)>=11 and o[8]>=0:
                ax=int(o[8]);z=path[j,ax];dist=max(dist,o[9]-z,z-o[10])
                if len(o)>=13:
                    cross=max(0.,o[9]-z,z-o[10]);along=path[j,1-ax];alongd=max(0.,o[11]-along,along-o[12]);dist=max(dist,np.sqrt(cross*cross+alongd*alongd))
            vals.append(dist-d-((ep if t>1e-8 else 0.) if robust else 0.))
            if j>0:
                a=path[j-1,:2]-p-v*(t-.02);bb=path[j,:2]-p-v*t;dv=bb-a;den=dv@dv;frac=0. if den<1e-15 else min(1.,max(0.,-a@dv/den))
                dist=np.linalg.norm(a+frac*dv)-rad
                if robust and len(o)>=11 and o[8]>=0:
                    ax=int(o[8]);slo=min(path[j-1,ax],path[j,ax]);shi=max(path[j-1,ax],path[j,ax]);dist=max(dist,o[9]-shi,slo-o[10])
                    if len(o)>=13:
                        cross=max(0.,o[9]-shi,slo-o[10]);alo=min(path[j-1,1-ax],path[j,1-ax]);ahi=max(path[j-1,1-ax],path[j,1-ax]);alongd=max(0.,o[11]-ahi,alo-o[12]);dist=max(dist,np.sqrt(cross*cross+alongd*alongd))
                vals.append(dist-d-(ep+inter if robust else 0.)-.0013)
    # Altitude and workspace HOCBF. Lower bound phase-specific; upper COM bound.
    for axis in range(3):
        for sign in (1.,-1.):
            limit=(lo[axis] if sign==1 else hi[axis]) if axis<2 else (lower if sign==1 else upper)
            p0=sign*(path[0,axis]-limit);p1=sign*(path[-1,axis]-limit);hp=sign*(prev[axis]-limit)
            r=ep if robust else 0.
            # Independent predicted position errors: measured history is exact in V1.
            # Workspace and altitude use the same recurrence as obstacles in V4.
            rho1=.35;rho2=.35
            r0=r if t0>=dt-1e-8 else 0.;rp=r if t0>=2*dt-1e-8 else 0.
            vals.append(p0-r0);vals.append(p0-rho1*hp-r0-rho1*rp)
            vals.append(p1-(rho1+rho2)*p0+rho1*rho2*hp-r-(rho1+rho2)*r0-rho1*rho2*rp)
            for j in range(len(path)):vals.append(sign*(path[j,axis]-limit)-r-(inter if robust else 0.)-.0013)
    return np.array(vals)

class CrowdFilter:
    def __init__(self,pl,K,P,rho,cfg):
        self.pl=pl;self.K=K;self.P=P;self.c=cfg;self.term=terminal_design(pl,K,P,rho);self.target=None;self.last_horizon=None;self.last_reason='';self.last_nlp=False;self.last_plan=None;self.diagnostics=[];self.goal=None;self.route=None;self.timed_refs=None;self.planned_wait=False;self.backup_sequence=[];self.recovery_sequence=[];self.optimization_attempts=0;self.decision_index=0;self.last_optimization_index=-100;self.Li=np.linalg.inv(self.term["L"]);self.dp=np.linalg.norm(self.Li[:3],2)*cfg["practical_terminal_radius_P"]
    def roll(self,x,a,direct):return b.rollout(x,a,direct,self.pl.pars,self.pl.hover,self.K)[0]
    def residuals(self,path,prev,tracks,robust,t0=0.,lower=None):
        c=self.c;return inequalities(path,prev,tracks,robust,np.array([-4.35,-3.95]),np.array([4.35,3.95]),c['cylinder_radius_m']+c['uav_envelope_m'],c['assumed_position_tube_m'],c['assumed_velocity_error_mps'],c['max_obstacle_accel_mps2'],t0,c['ceiling_com_z_m'],c['floor_free_flight_com_z_m'] if lower is None else lower,rho1o=c['rho1'],rho2o=c['rho2'],vmax=c['max_obstacle_speed_mps'],inter=c['assumed_interstep_position_error_m'])
    def describe(self,path,prev,tracks,robust,t0=0.,lower=None):
        v=self.residuals(path,prev,tracks,robust,t0,lower);m=len(path);n=3+2*m-1;labels=[]
        for tr in tracks:labels.extend([f'track_{int(tr[7])}:h',f'track_{int(tr[7])}:psi1',f'track_{int(tr[7])}:psi2']+[f'track_{int(tr[7])}:clearance_or_chord']*(2*m-1))
        for axis in ('x','y','z'):
            for sign in ('lower','upper'):labels.extend([f'{axis}_{sign}:h',f'{axis}_{sign}:psi1',f'{axis}_{sign}:psi2']+[f'{axis}_{sign}:substep']*m)
        assert len(labels)==len(v)
        j=int(np.argmin(v));return dict(constraint=labels[j],residual=float(v[j]),prediction_offset_s=float(t0),violations=int(np.sum(v< -1e-8)))
    def valid(self,path,prev,tracks,robust,t0=0.,lower=None):return bool(np.min(self.residuals(path,prev,tracks,robust,t0,lower))>=-1e-8)
    def tube_residuals(self,path,prev,tracks,t0=0.,lower=None):
        # Static pilot: use same DHOCBF and geometric conditions for BOTH branches.
        return self.residuals(path,prev,tracks,True,t0,lower)
    def tube_valid(self,path,prev,tracks,t0=0.,lower=None):
        return bool(np.min(self.tube_residuals(path,prev,tracks,t0,lower))>=-1e-8)
    def terminal_check(self,x,prev,target,tracks,t,lower):
        c=self.c;r=c['practical_terminal_radius_P'];L=self.term['L'];Li=self.Li;dp=self.dp;z=b.xi(x,target,self.pl.hover)
        if np.linalg.norm(L@z)+c['assumed_full_state_tube_P']>r or np.linalg.norm(prev-target)+c['assumed_position_tube_m']>dp+c['assumed_position_tube_m']:return False
        # Assumed one-inner-step robust contraction inequality; not a measured bound.
        if c['terminal_assumed_contraction']*r+c['terminal_assumed_disturbance_P']>r:return False
        # Sufficient workspace/altitude history compatibility for all positions
        # within dp of the terminal reference (actual current and previous samples).
        # This does not certify obstacle invariance or the nonlinear tube.
        r1=r2=.35;ep=c['assumed_position_tube_m']; inter=c['assumed_interstep_position_error_m']
        padding=max(dp+ep+inter+.0013,(dp*(1+r1)+0.)/(1-r1), (dp*(1+r1+r2+r1*r2)+ep)/((1-r1)*(1-r2)))
        if np.any(target[:2]-padding<[-4.35,-3.95]) or np.any(target[:2]+padding>[4.35,3.95]) or target[2]-padding<lower or target[2]+padding>c['ceiling_com_z_m']:return False
        if np.any(self.pl.hover-100*np.linalg.norm(self.K@Li,axis=1)*r<0) or np.any(self.pl.hover+100*np.linalg.norm(self.K@Li,axis=1)*r>1000):return False
        # Finite dwell only. Conservative continuous-segment check under the assumed motion bounds.
        for tr in tracks:
            vel=tr[2:4];age=tr[5];mov=tr[6];err=tr[4];speed=np.linalg.norm(vel)
            E=err+mov*min(c['assumed_velocity_error_mps']*age+.5*c['max_obstacle_accel_mps2']*age**2,(c['max_obstacle_speed_mps']+speed)*age)+mov*speed*max(0.,age-1.2)
            W=mov*min(c['assumed_velocity_error_mps']+c['max_obstacle_accel_mps2']*age,c['max_obstacle_speed_mps']+speed)
            tt=t+c['terminal_check_dwell_s'];margin=E+min(W*tt+.5*mov*c['max_obstacle_accel_mps2']*tt**2,mov*(c['max_obstacle_speed_mps']+speed)*tt)
            a=tr[:2]+vel*t-target[:2];dv=vel*(tt-t);den=dv@dv;frac=0. if den<1e-15 else np.clip(-a@dv/den,0,1)
            dist=np.linalg.norm(a+frac*dv)-margin
            if len(tr)>=11 and tr[8]>=0:
                ax=int(tr[8]);cross=max(0.,tr[9]-target[ax],target[ax]-tr[10]);alongd=max(0.,tr[11]-target[1-ax],target[1-ax]-tr[12]) if len(tr)>=13 else 0.
                # For inferred movers, insist on clearance from the entire assumed swept set,
                # not just a 0.5-s dwell. Unresolved tracks retain the old finite-dwell check.
                dist=np.hypot(cross,alongd)
            if dist<c['cylinder_radius_m']+c['uav_envelope_m']+dp+c['assumed_position_tube_m']+c['assumed_interstep_position_error_m']:return False
            # Use the SAME true fixed center in all history samples. For any
            # d in [max(0, ||target-c_hat||-E), ||target-c_hat||+E],
            # h in [(d-dp)^2-D^2,(d+dp)^2-D^2] when d>=dp.
            # Minimize the resulting convex quadratic for each recurrence.
            dc=np.linalg.norm(tr[:2]-target[:2]);dlo=max(0.,dc-tr[4]);dhi=dc+tr[4];D=c['cylinder_radius_m']+c['uav_envelope_m'];r1=c['rho1'];r2=c['rho2']
            if dlo<dp+D:return False
            for A,B in ((1.,r1),(1.+r1*r2,r1+r2)):
                dstar=np.clip((A+B)*dp/(A-B),dlo,dhi)
                if A*((dstar-dp)**2-D*D)-B*((dstar+dp)**2-D*D)<0:return False
        return True
    def recover(self,x,prev,target,tracks,lower,offset=0.):
        y=x.copy();old=prev.copy();self.recovery_sequence=[]
        for k in range(self.c['backup_horizon_steps']+1):
            if self.terminal_check(y,old,target,tracks,offset+k*.1,lower):return k
            if k==self.c['backup_horizon_steps']:break
            path=self.roll(y,target,True)
            if not self.tube_valid(path,old,tracks,offset+k*.1,lower):
                if len(self.diagnostics)<60:self.diagnostics.append(dict(stage="backup_tube_rollout",prediction_offset_s=offset+k*.1,min_tube_residual=float(np.min(self.tube_residuals(path,old,tracks,offset+k*.1,lower)))))
                return -1
            self.recovery_sequence.append((target.copy(),True));old=y[:3].copy();y=path[-1]
        if len(self.diagnostics)<60:self.diagnostics.append(dict(stage="terminal_not_reached",horizon=self.c["backup_horizon_steps"]))
        return -1
    def nonlinear(self,x,prev,nom,direct,tracks,lower):
        # Actual optimization baseline: 3 full nonlinear prediction blocks, 9 acceleration decision variables.
        # Same inner attitude/motor mapping and motor clipping as all other controllers.
        a0=np.clip(-2.2*x[3:6],-2,2) if direct else np.clip(nom,-2,2);N=self.c['optimization_horizon_steps']
        def con(w):
            y=x.copy();old=prev.copy();res=[]
            for j,a in enumerate(w.reshape(N,3)):
                path=self.roll(y,a,False);res.extend(self.residuals(path,old,tracks,True,j*.1,lower));old=y[:3].copy();y=path[-1]
            return np.array(res)
        def cost(w):
            a=w.reshape(N,3);return float(np.sum((a-a0)**2)+.1*np.sum(np.diff(a,axis=0)**2))
        z=minimize(cost,np.tile(a0,N),method='SLSQP',bounds=[(-2,2)]*(3*N),constraints=[dict(type='ineq',fun=con)],options=dict(maxiter=25,ftol=1e-6))
        self.last_nlp=bool(z.success)
        if np.isfinite(z.x).all() and min(con(z.x))>=-1e-7:return z.x[:3],False,False
        raise RuntimeError('NLP_NO_VERIFIED_FEASIBLE_ITERATE')
    def targets(self,end,tracks,lower):
        p=end[:3];v=end[3:6];c=self.c
        # Short stopping references, then modest retreat away from nearby scan tracks.
        ts=[p+q*v for q in (.2,0.,-.2,.1,.3)]
        if len(tracks):
            near=tracks[np.argsort(np.linalg.norm(tracks[:,:2]-p[:2],axis=1))[:2],:2];d=p[:2]-near;w=np.sum(d/np.maximum(np.linalg.norm(d,axis=1)[:,None],.1)**2,axis=0);w/=max(np.linalg.norm(w),1e-9)
            ts.extend(p+.2*v+np.r_[q*w,0.] for q in (.06,.12,.24))
        for t in ts:
            yield np.clip(t,[-4.30,-3.90,lower+.10],[4.30,3.90,c['ceiling_com_z_m']-.10])
    def choose(self,x,prev,nom,direct,tracks,mode,forced,lower):
        self.last_horizon=None;self.last_nlp=False;self.diagnostics=[];self.decision_index+=1
        if mode=='nominal':return nom,direct,False
        if mode=='nmpc_dhocbf' and not forced:return self.nonlinear(x,prev,nom,direct,tracks,lower)
        # Same held nominal is provided to all variants. Non-backup filters may still search.
        if not forced or mode!='robust':
            br=np.clip(-2.2*x[3:6],-2,2);candidates=[(nom,direct),(br,False),(np.clip(-5*x[3:6],-2,2),False),(np.zeros(3),False),(x[:3].copy(),True)]
            for th in np.linspace(0,2*np.pi,12,endpoint=False):candidates.append((np.clip(br+np.array([1.5*np.cos(th),1.5*np.sin(th),0]),-2,2),False))
            # For horizontal navigation, prefer a verified progressing reference over hover.
            # Keep the nominal command first to retain nominal-controller compatibility.
            if mode=='robust' and self.goal is not None and not self.planned_wait:
                delta=self.goal-x[:3];delta[2]=0.;dist=np.linalg.norm(delta)
                if dist>.025:
                    direction=delta/dist
                    for step in (.45,.25,.12):
                        tar=x[:3]+min(step,dist)*direction;tar[2]=self.goal[2]
                        candidates.append((tar,True))
                    if self.route is not None:
                        for point in self.route[:4]:
                            tar=np.r_[point,self.goal[2]];d=tar-x[:3];d[2]=0.
                            if np.linalg.norm(d)>.06:
                                candidates.append((x[:3]+d*min(1.,.65/np.linalg.norm(d)),True))
                    for frac in (.5,.25):
                        if not direct:candidates.append((frac*nom+(1-frac)*br,False))
                    paths=[self.roll(x,a,di) for a,di in candidates]
                    def score(j):
                        end=paths[j][-1];return float((end[:3]-x[:3])@direction+.16*(end[3:6]@direction))
                    ids=[0]+sorted(range(1,len(candidates)),key=score,reverse=True)
                    candidates=[candidates[j] for j in ids]
            attempted_opt=False
            for a,di in candidates:
                path=self.roll(x,a,di)
                if not self.valid(path,prev,tracks,True,lower=lower):
                    if len(self.diagnostics)<60:self.diagnostics.append(dict(stage='immediate',**self.describe(path,prev,tracks,True,lower=lower)))
                    continue
                if mode=='hocbf':return a,di,False
                end=path[-1];v=end[3:6]
                # If first-step progress is negligible, try a short constrained nonlinear
                # horizon before settling for a stationary candidate. An NLP iterate is
                # accepted only after an independent feasibility and recovery check.
                if self.goal is not None and not self.planned_wait and not attempted_opt:
                    delta=self.goal[:2]-x[:2];length=np.linalg.norm(delta)
                    advance=float((end[:2]-x[:2]+.20*end[3:5])@delta/max(length,1e-9))
                    if length>.15 and advance<.008 and self.decision_index-self.last_optimization_index>=5:
                        attempted_opt=True;self.last_optimization_index=self.decision_index
                        opt=self.progress_opt(x,prev,nom,direct,tracks,lower)
                        if opt is not None:return opt
                recovery_targets=list(self.targets(end,tracks,lower))
                if self.goal is not None and di:
                    # A progressing LQR reference is itself a recovery policy candidate.
                    recovery_targets.insert(0,a.copy())
                if self.route is not None and self.goal is not None and not self.planned_wait:
                    for pt in self.route[:3]:
                        tar=np.r_[pt,self.goal[2]]
                        if np.linalg.norm(tar-end[:3])<=.8:recovery_targets.append(tar)
                for tar in recovery_targets:
                    n=self.recover(end,x[:3],tar,tracks,lower,.1)
                    if n>=0:
                        self.target=tar.copy();self.last_horizon=n;self.backup_sequence=list(self.recovery_sequence)
                        return a,di,False
        if mode!='robust' or self.target is None:raise RuntimeError('NO_ADMISSIBLE_CONTROL_OR_STORED_BACKUP')
        # A stored sequence is a *candidate* fallback, not a robust certificate.
        # Revalidate the complete remaining sequence from the measured state and
        # latest tracks. If invalid, reconstruct a checked LQR tail or report failure.
        y=x.copy();old=prev.copy();seq=list(self.backup_sequence);ok=True
        for j,(a,di) in enumerate(seq):
            path=self.roll(y,a,di)
            if not self.tube_valid(path,old,tracks,j*.1,lower):ok=False;break
            old=y[:3].copy();y=path[-1]
        if ok and seq and self.terminal_check(y,old,self.target,tracks,len(seq)*.1,lower):
            a,di=seq.pop(0);self.backup_sequence=seq;self.last_horizon=len(seq);return a,di,True
        path=self.roll(x,self.target,True)
        if not self.tube_valid(path,prev,tracks,lower=lower):raise RuntimeError('STORED_BACKUP_INVALIDATED')
        n=self.recover(x,prev,self.target,tracks,lower)
        if n<0:raise RuntimeError('BACKUP_REVALIDATION_FAILED')
        # Even when already terminal, check the actual first backup step and a
        # continuation from its endpoint (finite-dwell terminal is not invariant).
        if n==0:
            n=self.recover(path[-1],x[:3],self.target,tracks,lower,.1)
            if n<0:raise RuntimeError('TERMINAL_CONTINUATION_FAILED')
            self.backup_sequence=list(self.recovery_sequence)
        else:self.backup_sequence=list(self.recovery_sequence[1:])
        self.last_horizon=len(self.backup_sequence);return self.target.copy(),True,True

    def progress_opt(self,x,prev,nom,direct,tracks,lower):
        """Small nonlinear progress search + separately checked terminal tail.
        SLSQP is a local heuristic; no claim of global feasibility or optimality.
        Every prefix and recovery block checks DHOCBF and geometric containment.
        """
        self.optimization_attempts+=1;N=12;blocks=4;repeat=N//blocks;g=self.goal.copy()
        # 1.2 s prediction, four independent 0.3 s acceleration blocks.
        refs=np.tile(g,(N,1)) if self.timed_refs is None else np.asarray(self.timed_refs,float)
        if refs.shape!=(N,3):raise ValueError('Expected 12 timed references')
        def expand(w):return np.repeat(w.reshape(blocks,3),repeat,axis=0)
        a0=np.clip(-2.2*x[3:6],-2,2) if direct else np.clip(nom,-2,2)
        def evaluate(w):
            y=x.copy();old=prev.copy();res=[];cost=0.
            for j,a in enumerate(expand(w)):
                path=self.roll(y,a,False);res.extend(self.residuals(path,old,tracks,True,j*.1,lower) if j==0 else self.tube_residuals(path,old,tracks,j*.1,lower));old=y[:3].copy();y=path[-1]
                error=y[:3]-refs[j];cost+=float(error@error+.025*((a-a0)@(a-a0)))
            desired=np.clip((refs[-1]-y[:3])*1.2,-.6,.6);vel=y[3:6]-desired
            return cost+2.*float(vel@vel),np.asarray(res),y,old
        # Avoid duplicate cost/constraint rollouts at identical SLSQP iterates.
        cache=[None,None]
        def ev(w):
            if cache[0] is None or not np.array_equal(w,cache[0]):cache[:]=[w.copy(),evaluate(w)]
            return cache[1]
        z=minimize(lambda w:ev(w)[0],np.tile(a0,blocks),method='SLSQP',bounds=[(-2,2)]*(3*blocks),constraints=[dict(type='ineq',fun=lambda w:ev(w)[1])],options=dict(maxiter=8,ftol=1e-5))
        if not np.isfinite(z.x).all():return None
        _,res,y,old=evaluate(z.x)
        if np.min(res)<-1e-8:return None
        direction=g[:2]-x[:2];advance=float((y[:2]-x[:2]+.20*y[3:5])@direction/max(np.linalg.norm(direction),1e-9))
        if advance<.01:return None
        for tar in self.targets(y,tracks,lower):
            n=self.recover(y,old,tar,tracks,lower,N*.1)
            if n>=0:
                self.target=tar.copy();self.backup_sequence=[(a.copy(),False) for a in expand(z.x)[1:]]+list(self.recovery_sequence);self.last_horizon=len(self.backup_sequence);self.last_nlp=bool(z.success)
                self.diagnostics.append(dict(stage='progress_nlp_verified',prefix_steps=N,control_blocks=blocks,solver_success=bool(z.success),min_prefix_residual=float(np.min(res)),advance=advance,tail_steps=n))
                return z.x[:3].copy(),False,False
        return None
