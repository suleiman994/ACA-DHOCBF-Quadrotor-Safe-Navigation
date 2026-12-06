"""Wall V1 extension. No PX4, no reduced dynamics, no certified Gazebo claim.
A1-A9 and conditional proofs: WALL_THEORY.md. See wall_config.json for fixed choices.
"""
import csv, json, math, time, heapq
from pathlib import Path
import numpy as np
from full_model import b, Plant, design, R
from cylinder_candidate import terminal_design
from numba import njit

CFG=json.loads((R/'wall_config.json').read_text())
D=.70; RS=2.4; DT=.02; TS=.1
PHASES=('FLY_TO_PICKUP','FLY_TO_PLACE_LOADED','RETURN_HOME')
Y=np.linspace(-4.30,1.30,17)
WALL=np.column_stack([np.zeros(len(Y)),Y]); WALL_RAD=.30
CYL=np.array([[-3.,-.82],[0.,0.],[1.1,-.33]])
RAD=np.array([.22,.30,.25]); OBS=np.vstack([CYL,WALL]); RADI=np.r_[RAD,np.full(len(WALL),WALL_RAD)]
# All cover disks are returned only after their centers enter the ideal detector.
# Rectangular workspace known a priori; obstacle map is not supplied to planner.
LO=np.array([-4.35,-3.95]); HI=np.array([4.35,3.95])

def project(x):return np.r_[x[:2],0.]
def h(x,obs):return np.sum((obs-x[:2])**2,axis=1)-D**2

def clearance(p):
    xy=p[:2]; rect=np.maximum(np.maximum(np.array([-.10,-4.425])-xy,xy-np.array([.10,1.4])),0.)
    wall=float(np.linalg.norm(rect)-.40)
    cylinders=float(np.min(np.linalg.norm(CYL-xy,axis=1)-RAD-.40))
    room=float(np.min(np.r_[xy-np.array([-4.925,-4.425]),np.array([4.925,4.425])-xy])-.40)
    return min(wall,cylinders,room),wall,cylinders,room

@njit(cache=True)
def segdist2(p,q,o):
    v=q-p;den=v@v;t=0. if den<1e-16 else min(1.,max(0.,(o-p)@v/den));return np.linalg.norm(p+t*v-o)

@njit(cache=True)
def visible(p,q,obs,r):
    for o in obs:
        if segdist2(p,q,o)<r-1e-8:return False
    return True

def waypoint(p,g,known,margin):
    """Visibility graph with bounded room and Dijkstra; no wall endpoint oracle."""
    p=p[:2].copy();g3=np.asarray(g,float);g=g3[:2];r=D+margin
    if visible(p,g,known,r):return g3.copy()
    nodes=[p,g]
    for o in known:
        for t in np.linspace(0,2*np.pi,16,endpoint=False):
            q=o+(r/np.cos(np.pi/16)+.025)*np.array([np.cos(t),np.sin(t)])
            if np.all(q>=LO) and np.all(q<=HI) and np.all(np.linalg.norm(known-q,axis=1)>=r-1e-8):nodes.append(q)
    n=len(nodes);ds=np.full(n,np.inf);ds[0]=0;parent=np.full(n,-1,int);heap=[(0.,0)]
    while heap:
        d,i=heapq.heappop(heap)
        if d>ds[i]+1e-10:continue
        if i==1:break
        for j in range(1,n):
            if j==i:continue
            nd=d+np.linalg.norm(nodes[i]-nodes[j]);safe=visible(nodes[i],nodes[j],known,r)
            # Escape a planning-buffer violation only in a direction that increases
            # distance from every disk whose planning buffer is already violated.
            if i==0 and not safe:
                near=np.linalg.norm(known-p,axis=1)<r-1e-8
                if near.any() and np.all((p-known[near])@(nodes[j]-p)>=-1e-10):
                    safe=visible(p,nodes[j],known[~near],r) and visible(p,nodes[j],known[near],D)
            if nd<ds[j] and safe:ds[j]=nd;parent[j]=i;heapq.heappush(heap,(nd,j))
    if parent[1]<0:
        # No visible route: stop and report; no hidden-map waypoint or pose reset.
        return np.r_[p,g3[2]]
    j=1
    while parent[j]!=0:j=parent[j]
    return np.r_[nodes[j],g3[2]]

@njit(cache=True)
def unknown_min(p,q,prev,origin,order):
    # Complete square over all unknown centers outside the detection disk.
    if order==1:
        a=.35;v=p-.65*prev;c=p@p-.65*(prev@prev)-a*D**2
    else:
        a=.1575;v=q-1.2*p+.3575*prev;c=q@q-1.2*(p@p)+.3575*(prev@prev)-a*D**2
    return c-v@v/a+a*max(0.,RS-np.linalg.norm(v/a-origin))**2

@njit(cache=True)
def check(path,prev,known,origin,m):
    """Nominal sampled barrier and chord checks; no validated error tube."""
    p=path[0,:2];q=path[-1,:2];prev=prev[:2];origin=origin[:2];delta=(9.81+34.19432/m)*DT**2/8
    for o in known:
        h0=(p-o)@(p-o)-D**2;hp=(prev-o)@(prev-o)-D**2;h1=(q-o)@(q-o)-D**2
        if h0<0 or h0-.65*hp < -1e-9 or h1-1.2*h0+.3575*hp < -1e-9:return False
        for j in range(5):
            if segdist2(path[j,:2],path[j+1,:2],o)<D+delta:return False
    if unknown_min(p,q,prev,origin,1)<-1e-9 or unknown_min(p,q,prev,origin,2)<-1e-9:return False
    for j in range(6):
        pp=path[j,:2]
        if np.linalg.norm(pp-origin)>RS-D-delta:return False
        if np.any(pp<LO+delta) or np.any(pp>HI-delta):return False
    return True

@njit(cache=True)
def terminal_geometry(target,known,origin,dp):
    # Conservative history inequalities for every center. Unknown centers are
    # at least RS-||target-origin|| away. The bound grows monotonically past d*. 
    if np.any(target[:2]-dp<LO) or np.any(target[:2]+dp>HI):return False
    for j in range(len(known)+1):
        d=np.linalg.norm(known[j]-target[:2]) if j<len(known) else RS-np.linalg.norm(target[:2]-origin[:2])
        if d<D+dp:return False
        l=(d-dp)**2-D**2;u=(d+dp)**2-D**2
        if l-.65*u<0 or 1.3575*l-1.2*u<0:return False
        if d< (2.5575/.1575)*dp:return False # monotonic lower bound for unseen centers
    return True

@njit(cache=True)
def backup_plan(x,prev,target,known,origin,pars,hover,K,L,r,dp):
    if not terminal_geometry(target,known,origin,dp):return -1
    y=x.copy();old=prev.copy()
    for k in range(151):
        if np.linalg.norm(L@b.xi(y,target,hover))<=r and np.linalg.norm(old-target)<=dp:return k
        if k==150:break
        path,_=b.rollout(y,target,True,pars,hover,K)
        if not check(path,old,known,origin,pars[0]):return -1
        old=y[:3].copy();y=path[-1].copy()
    return -1

class Filter:
    def __init__(self,pl,K,P,rho):
        self.pl=pl;self.K=K;self.P=P;self.term=terminal_design(pl,K,P,rho);self.target=None;self.origin=None;self.known=None
        self.last_horizon=None
    def predict(self,x,ref,direct):return b.rollout(x,ref,direct,self.pl.pars,self.pl.hover,self.K)[0]
    def choose(self,x,prev,nom,direct,known,mode,outage):
        self.last_horizon=None
        if mode=='nominal':return nom,direct,False
        if not(outage and mode=='backup'):
            br=np.clip(-2.2*x[3:6],-2,2);candidates=[(nom,direct),(br,False),(np.clip(-5*x[3:6],-2,2),False),(np.zeros(3),False),(x[:3].copy(),True)]
            for th in np.linspace(0,2*np.pi,12,endpoint=False):candidates.append((np.clip(br+np.array([1.5*np.cos(th),1.5*np.sin(th),0]),-2,2),False))
            for a,di in candidates:
                path=self.predict(x,a,di)
                if not check(path,prev,known,x[:3],self.pl.m):continue
                if mode=='hocbf':return a,di,False
                end=path[-1];v=end[3:6];t=self.term
                if t is None:continue
                for target in (end[:3]+.2*v,end[:3],end[:3]-.2*v):
                    n=backup_plan(end,x[:3],target,known,x[:3],self.pl.pars,self.pl.hover,self.K,t['L'],t['r'],t['dp'])
                    if n>=0:
                        self.target=target.copy();self.origin=x[:3].copy();self.known=known.copy();self.last_horizon=n;return a,di,False
        if mode!='backup' or self.target is None:raise RuntimeError('SAFETY_REJECTION: no admissible action / stored backup')
        path=self.predict(x,self.target,True)
        if not check(path,prev,known,x[:3],self.pl.m) or not check(path,prev,self.known,self.origin,self.pl.m):raise RuntimeError('SAFETY_REJECTION: stored nominal backup invalidated')
        # Revalidate the *remaining* backup from measured state, rather than assert
        # shift feasibility despite Gazebo mismatch. Failure is retained as evidence.
        t=self.term;n=backup_plan(x,prev,self.target,known,self.origin,self.pl.pars,self.pl.hover,self.K,t['L'],t['r'],t['dp'])
        if n<0:raise RuntimeError('SAFETY_REJECTION: measured state cannot revalidate remaining nominal backup')
        self.last_horizon=n;return self.target.copy(),True,True

# Runtime class imported lazily; offline tests do not need Gazebo Python bindings.
def make_mission(args):
    import direct_mission as dm
    dm.OBS=OBS.copy();dm.RAD=RADI.copy();dm.SCENE=dict(dm.SCENE,obstacles=[dict(name=f'cylinder_{i+1}' if i<3 else f'wall_disk_{i-3:02d}',x=float(o[0]),y=float(o[1]),radius=float(RADI[i])) for i,o in enumerate(OBS)])
    class WallMission(dm.Mission):
        def __init__(self):
            super().__init__(args.out,args.controller);self.mode=args.mode;self.scenario=args.scenario;self.margin=.02 if self.scenario=='stress' else .14
            self.block=None;self.tick=0;self.sf=None;self.prev=None;self.injection_start=None;self.last_nom=None;self.phase_t=0.;self.min_geom=float('inf');self.min_wall=float('inf');self.counts=dict(decisions=0,interventions=0,backup_cycles=0,forced_cycles=0,injected_cycles=0,terminal_membership_cycles=0,practical_terminal_cycles=0,practical_terminal_exits=0,actual_negative_residuals=0,filter_rejections=0,nominal_rejections=0)
            self.sfile=(self.out/'safety.csv').open('w',newline='');self.sw=csv.DictWriter(self.sfile,fieldnames=['t','phase','loaded','decision','backup','forced','injected','intervention','nominal_check','predicted_check','actual_h_min','actual_psi1_min','actual_psi2_min','actual_all_cylinders_psi2_min','predicted_psi2_min','unknown_psi2_min','terminal_member','V','V_next','terminal_r2','practical_r2','practical_member','practical_next_member','practical_geometry_ok','backup_horizon_steps','weighted_20ms_error_max','compute_s','error']);self.sw.writeheader()
            self.tfile=(self.out/'terminal_inner.csv').open('w',newline='');self.tw=csv.writer(self.tfile);self.tw.writerow(['t','phase','backup','target_x','target_y','target_z','V_before','V_after','nominal_r2','practical_r2','weighted_error','conditional_disturbance_budget','inside_nominal_before','inside_nominal_after','inside_practical_before','inside_practical_after']);self.gfile=(self.out/'wall_clearance.csv').open('w',newline='');self.gw=csv.writer(self.gfile);self.gw.writerow(['t','phase','geometry_clearance_m','wall_clearance_m','cylinder_clearance_m','room_clearance_m'])
        def event(self,name,g=None):
            self.block=None;self.tick=0;self.sf=None;self.prev=None;self.last_nom=None;self.injection_start=None;self.phase_t=self.be.t
            super().event(name,g)
        def step(self,u,compute=0.,contact=False):
            old=self.x.copy();pred=old.copy()
            if self.block is not None:
                for _ in range(20):pred=self.pl.step(pred,u)
            try:super().step(u,compute,contact)
            finally:
                p=dm.base(self.x,self.pl);c=clearance(p);self.min_geom=min(self.min_geom,c[0]);self.min_wall=min(self.min_wall,c[1]);self.gw.writerow([self.be.t,self.phase,*c]);self.gfile.flush()
            if self.block is not None:
                L=self.sf.term['L'];target=self.block['target'];target=old[:3] if target is None else target
                e=np.linalg.norm(L@(b.xi(self.x,target,self.pl.hover)-b.xi(pred,target,self.pl.hover)));self.block['weighted']=max(self.block['weighted'],float(e))
                if self.block['fb']:
                    t=self.sf.term;v0=float(np.linalg.norm(L@b.xi(old,target,self.pl.hover))**2);v1=float(np.linalg.norm(L@b.xi(self.x,target,self.pl.hover))**2);nr=t['r']**2;pr=CFG['practical_terminal_radius_P']**2
                    self.tw.writerow([self.be.t,self.phase,1,*target,v0,v1,nr,pr,e,(1-t['nominal_contraction'])*t['r'],int(v0<=nr),int(v1<=nr),int(v0<=pr),int(v1<=pr)]);self.tfile.flush()
            if c[0]<0:raise RuntimeError('SAMPLED_GEOMETRY_ENVELOPE_VIOLATION: paused')
        def log(self,**kw):self.sw.writerow(dict(t=self.be.t,phase=self.phase,loaded=int(self.pl.loaded),**kw));self.sfile.flush()
        def target(self,g,plan=False,contact=False):
            if not plan or self.phase not in PHASES or contact:return super().target(g,plan,contact)
            # Identical scheduling and PID update for all three modes.
            if self.sf is None:self.sf=Filter(self.pl,self.K,self.P,self.rho);self.prev=self.x[:3].copy()
            p=dm.base(self.x,self.pl);st=time.perf_counter()
            if self.block is None:
                # COM-centered detector and HOCBF use same coordinates; base for waypoint.
                new=(np.linalg.norm(OBS-self.x[:2],axis=1)<=RS)&~self.seen
                for i in np.flatnonzero(new):print('DISCOVERED',dm.SCENE['obstacles'][i]['name'],flush=True)
                self.seen|=new;known=OBS[self.seen].copy();self.wp=waypoint(p,np.asarray(g),known,self.margin);g_com=self.wp+self.pl.com
                _,nom,di,self.warm=dm.controller(self.name,self.x,g_com,self.I,self.pl,self.K,self.warm)
                # Explicit, predeclared fault challenge, not attributed to nominal PD.
                loaded_phase=self.phase=='FLY_TO_PLACE_LOADED';elapsed=self.be.t-self.phase_t;forced=loaded_phase and self.scenario in ('outage','recovery') and 2-1e-8<=elapsed<(22 if self.scenario=='recovery' else 14)-1e-8
                if loaded_phase and self.scenario=='stress' and self.injection_start is None and np.any(self.seen[3:]):
                    d=np.min(np.linalg.norm(OBS[3:][self.seen[3:]]-self.x[:2],axis=1))
                    if d<1.45:self.injection_start=self.tick;print('STRESS: injected wall-directed virtual acceleration',flush=True)
                injected=self.injection_start is not None and self.tick-self.injection_start<100 # 2 seconds, 50 Hz tick
                if injected:
                    w=OBS[3:][self.seen[3:]];o=w[np.argmin(np.linalg.norm(w-self.x[:2],axis=1))];v=o-self.x[:2];nom=np.r_[2*v/max(np.linalg.norm(v),1e-9),np.clip(2.2*(1.5+self.pl.com[2]-self.x[2])-2.2*self.x[5],-2,2)];di=False
                if forced and self.last_nom is not None:nom,di=self.last_nom[0].copy(),self.last_nom[1]
                else:self.last_nom=(nom.copy(),di)
                x0=self.x.copy();prev=self.prev.copy();self.counts['decisions']+=1;self.counts['forced_cycles']+=int(forced);self.counts['injected_cycles']+=int(injected)
                pred0=self.sf.predict(x0,nom,di);nomok=bool(check(pred0,prev,known,x0[:3],self.pl.m));self.counts['nominal_rejections']+=int(not nomok)
                try:ref,direct,fb=self.sf.choose(x0,prev,nom,di,known,self.mode,forced)
                except Exception as e:
                    self.counts['filter_rejections']+=1;self.log(decision=1,forced=int(forced),injected=int(injected),nominal_check=int(nomok),predicted_check=0,compute_s=time.perf_counter()-st,error=str(e));raise
                pred=self.sf.predict(x0,ref,direct);ok=bool(check(pred,prev,known,x0[:3],self.pl.m));changed=bool(fb or direct!=di or np.linalg.norm(ref-nom)>1e-9)
                self.counts['interventions']+=int(changed);self.counts['backup_cycles']+=int(fb);t=self.sf.term;tar=self.sf.target
                V=None if tar is None else float(np.linalg.norm(t['L']@b.xi(x0,tar,self.pl.hover))**2)
                rr=CFG['practical_terminal_radius_P'];dp=float(np.linalg.norm(np.linalg.inv(t['L'])[:3],2)*rr)
                member=bool(V is not None and V<=t['r']**2 and np.linalg.norm(prev-tar)<=t['dp']);practical=bool(V is not None and V<=rr**2 and np.linalg.norm(prev-tar)<=dp)
                geom=bool(tar is not None and terminal_geometry(tar,known,x0[:3],dp))
                self.counts['terminal_membership_cycles']+=int(member and fb);self.counts['practical_terminal_cycles']+=int(practical and fb)
                self.block=dict(x0=x0,prev=prev,known=known,ref=ref,direct=direct,fb=fb,forced=forced,injected=injected,changed=changed,nomok=nomok,ok=ok,pred=pred,V=V,member=member,practical=practical,geom=geom,dp=dp,target=None if tar is None else tar.copy(),horizon=self.sf.last_horizon,compute=0.,weighted=0.)
                self.ref=ref;self.direct=direct
            q=self.block;u=np.clip(self.pl.hover-100*self.K@b.xi(self.x,q['ref'],self.pl.hover),0,1000) if q['direct'] else b.ctrl(self.x,q['ref'],self.pl.m,self.pl.J,self.pl.Binv)
            ct=time.perf_counter()-st;q['compute']+=ct;self.step(u,ct,False);self.tick+=1
            if self.name=='PID' and not q['changed']:self.I=np.clip(self.I+DT*(self.wp+self.pl.com-self.x[:3]),-1.5,1.5)
            if self.tick%5==0:
                x0=q['x0'];prev=q['prev'];known=q['known'];pred=q['pred'];t=self.sf.term;tar=q['target'];rr=CFG['practical_terminal_radius_P']
                def vals(o,y):
                    if not len(o):return None,None,None
                    h0,hp,h1=h(x0,o),h(prev,o),h(y,o);return float(h1.min()),float((h0-.65*hp).min()),float((h1-1.2*h0+.3575*hp).min())
                hh,p1,p2=vals(known,self.x);_,_,allres=vals(OBS,self.x);_,_,predres=vals(known,pred[-1]);vn=None if tar is None else float(np.linalg.norm(t['L']@b.xi(self.x,tar,self.pl.hover))**2);pn=bool(vn is not None and vn<=rr**2 and np.linalg.norm(x0[:3]-tar)<=q['dp']);self.counts['practical_terminal_exits']+=int(q['fb'] and q['practical'] and not pn)
                self.log(decision=1,backup=int(q['fb']),forced=int(q['forced']),injected=int(q['injected']),intervention=int(q['changed']),nominal_check=int(q['nomok']),predicted_check=int(q['ok']),actual_h_min=hh,actual_psi1_min=p1,actual_psi2_min=p2,actual_all_cylinders_psi2_min=allres,predicted_psi2_min=predres,unknown_psi2_min=float(unknown_min(x0[:2],self.x[:2],prev[:2],x0[:2],2)),terminal_member=int(q['member']),V=q['V'],V_next=vn,terminal_r2=t['r']**2,practical_r2=rr**2,practical_member=int(q['practical']),practical_next_member=int(pn),practical_geometry_ok=int(q['geom']),backup_horizon_steps=q['horizon'],weighted_20ms_error_max=q['weighted'],compute_s=q['compute'],error='')
                self.prev=x0[:3].copy();self.block=None
                if any(v is not None and v < -1e-8 for v in (hh,p1,p2,allres)):
                    self.counts['actual_negative_residuals']+=1
                    if self.mode!='nominal':raise RuntimeError('MEASURED_HOCBF_VIOLATION: paused at sample boundary')
        def goto(self,name,g,plan=False,tol=.07,timeout=90,hold=.6,contact=False):
            if not plan or name not in PHASES:return super().goto(name,g,plan,tol,timeout,hold,contact)
            self.event(name,g);self.ref=None;stable=0.;start=self.be.t;last=start
            while self.be.t-start<timeout+40:
                self.target(g,plan,contact);p=dm.base(self.x,self.pl);good=np.linalg.norm(p-g)<tol and np.linalg.norm(self.x[3:6])<.09 and dm.tilt(self.x)<.12;stable=stable+DT if good else 0.
                done=not(name=='FLY_TO_PLACE_LOADED' and self.scenario in ('outage','recovery')) or self.counts['forced_cycles']>=(200 if self.scenario=='recovery' else 120)
                if stable>=hold and self.block is None and done:return
                if self.be.t-last>=5:print(f'{name}: t={self.be.t:.1f}, error={np.linalg.norm(p-g):.3f}, backup={self.counts["backup_cycles"]}',flush=True);last=self.be.t
            raise RuntimeError('Goal timeout: '+name)
        def finish(self,status,error):
            self.sfile.close();self.gfile.close();self.tfile.close();super().finish(status,error);f=self.out/'summary.json';s=json.loads(f.read_text());s.update(mode=self.mode,scenario=self.scenario,planning_margin_m=self.margin,safety_filter='wall nominal-model HOCBF / stored full-state LQR candidate; horizontal flight only; uncertified',minimum_geometry_clearance_m=self.min_geom if np.isfinite(self.min_geom) else None,minimum_wall_clearance_m=self.min_wall if np.isfinite(self.min_wall) else None,**self.counts);f.write_text(json.dumps(s,indent=2));
    return WallMission()
