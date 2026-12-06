import sys,time,csv,json,itertools,heapq
from pathlib import Path
import numpy as np
from scipy.linalg import expm,solve_discrete_are,eigh
from scipy.optimize import minimize,lsq_linear
from numba import njit
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT.parent/'validation'))
from reference_plant import Plant,G
D=.7; RS=2.4; TS=.1; INNER=.02
@njit(cache=True)
def cross(a,b):return np.array([a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]])
@njit(cache=True)
def rot(q):
 a,b,c,d=q/np.sqrt(q@q);return np.array([[1-2*(b*b+c*c),2*(a*b-c*d),2*(a*c+b*d)],[2*(a*b+c*d),1-2*(a*a+c*c),2*(b*c-a*d)],[2*(a*c-b*d),2*(b*c+a*d),1-2*(a*a+b*b)]])
@njit(cache=True)
def rhs(x,u,m,J,Ji,B):
 q=x[6:10];w=x[10:13];o=x[13:17];z=B@(o*o);dx=np.empty(17);dx[:3]=x[3:6];dx[3:6]=z[0]/m*rot(q)[:,2];dx[5]-=9.81;dx[6:9]=.5*(q[3]*w+cross(q[:3],w));dx[9]=-.5*(q[:3]@w);dx[10:13]=Ji@(z[1:]-cross(w,J@w));dx[13:17]=(u-o)/np.where(u>=o,.0125,.025);return dx
@njit(cache=True)
def step(x,u,m,J,Ji,B,dt):
 a=rhs(x,u,m,J,Ji,B);b=rhs(x+dt/2*a,u,m,J,Ji,B);c=rhs(x+dt/2*b,u,m,J,Ji,B);d=rhs(x+dt*c,u,m,J,Ji,B);y=x+dt/6*(a+2*b+2*c+d);y[6:10]/=np.sqrt(y[6:10]@y[6:10]);return y
@njit(cache=True)
def ctrl(x,a,m,J,Bi):
 R=rot(x[6:10]);F=m*(a+np.array([0.,0.,9.81]));b3=F/np.linalg.norm(F);b2=cross(b3,np.array([1.,0.,0.]));b2/=np.linalg.norm(b2);b1=cross(b2,b3);Rd=np.column_stack((b1,b2,b3));E=Rd.T@R-R.T@Rd;er=.5*np.array([E[2,1],E[0,2],E[1,0]]);w=x[10:13];tau=-np.array([5.,5.,1.6])*er-np.array([.65,.65,.3])*w+cross(w,J@w);return np.sqrt(np.minimum(np.maximum(Bi@np.array([max(0.,F@R[:,2]),tau[0],tau[1],tau[2]]),0.),1e6))
@njit(cache=True)
def xi(x,g,h):
 q=x[6:10];sg=1. if q[3]>=0 else -1.;return np.concatenate((x[:3]-g,x[3:6],2*sg*q[:3],x[10:13],(x[13:17]-h)/100))
@njit(cache=True)
def fromxi(z,g,h):
 qv=z[6:9]/2;return np.concatenate((z[:3]+g,z[3:6],qv,np.array([np.sqrt(max(0.,1-qv@qv))]),z[9:12],h+100*z[12:16]))
@njit(cache=True)
def rollout(x,a,direct,pars,h,K):
 m,J,Ji,B,Bi=pars;y=x.copy();out=np.empty((6,17));out[0]=x;mx=0.
 for j in range(5):
  cmd=np.minimum(np.maximum(h-100*(K@xi(y,a,h)),0.),1000.) if direct else ctrl(y,a,m,J,Bi);mx=max(mx,np.max(cmd))
  for l in range(4):y=step(y,cmd,m,J,Ji,B,.005)
  out[j+1]=y
 return out,mx
@njit(cache=True)
def nlcost(w,x,g,vd,pars,h,K):
 y=x.copy();cost=0.
 for j in range(6):
  a=w[:3] if j<3 else w[3:];y=rollout(y,a,False,pars,h,K)[0][-1];e=y[:3]-g;ev=y[3:6]-vd;cost+=2*(e@e)+2*(ev@ev)+.15*(a@a)
 return cost
@njit(cache=True)
def segdist(a,b,o):
 d=b-a;den=d@d;s=0. if den<1e-16 else min(1.,max(0.,(o-a)@d/den));return np.linalg.norm(a+s*d-o)
@njit(cache=True)
def visible(a,b,obs,r):
 for o in obs:
  if segdist(a,b,o)<r-1e-8:return False
 return True
@njit(cache=True)
def cert(path,prev,obs,m):
 p=path[0,:3];q=path[-1,:3];delta=(9.81+34.19432/m)*.02**2/8;res=1e9
 for o in obs:
  h0=np.sum((p-o)**2)-D**2;hp=np.sum((prev-o)**2)-D**2;h1=np.sum((q-o)**2)-D**2;r=h1-1.2*h0+.3575*hp;res=min(res,r)
  if h0<0 or h0-.65*hp < -1e-8 or r < -1e-8:return False,res
  for j in range(5):
   if segdist(path[j,:3],path[j+1,:3],o)<D+delta:return False,res
 aa=.1575;bb=q-1.2*p+.3575*prev;cc=q@q-1.2*(p@p)+.3575*(prev@prev)-aa*D**2;rr=cc-bb@bb/aa+aa*max(0.,RS-np.linalg.norm(bb/aa-p))**2
 if rr<0:return False,min(res,rr)
 for j in range(6):
  if np.linalg.norm(path[j,:3]-p)>RS-D-delta:return False,min(res,rr)
 return True,min(res,rr)
def params(pl):return (pl.m,pl.J,pl.Jinv,pl.B,pl.Binv)
def lqr(pl):
 modes=[];h=pl.hover
 for ts in itertools.product([.0125,.025],repeat=4):
  A=np.zeros((16,16));B=np.zeros((16,4));A[:3,3:6]=np.eye(3);A[3,7]=G;A[4,6]=-G;A[5,12:]=pl.B[0]*2*h*100/pl.m;A[6:9,9:12]=np.eye(3);A[9:12,12:]=pl.Jinv@pl.B[1:]@np.diag(2*h*100);A[12:,12:]=-np.diag(1/np.array(ts));B[12:]=np.diag(1/np.array(ts));E=expm(np.block([[A,B],[np.zeros((4,20))]])*INNER);modes.append((E[:16,:16],E[:16,16:]))
 A,B=modes[-1];Q=np.diag([8,8,12,4,4,5,5,5,1,.8,.8,.5,.08,.08,.08,.08]);R=np.eye(4)*.6;P=solve_discrete_are(A,B,Q,R);K=np.linalg.solve(R+B.T@P@B,B.T@P@A);cs=[a-b@K for a,b in modes];rs=[float(np.sqrt(eigh(c.T@P@c,P,eigvals_only=True)[-1])) for c in cs];return K,P,rs,cs

def waypoint(p,g,obs,margin):
 r=D+margin
 if visible(p,g,obs,r):return g
 z=g[2];nodes=[p.copy(),g.copy()]
 for o in obs:
  dz=abs(o[2]-z)
  if dz>=r:continue
  rad=np.sqrt(r*r-dz*dz)/np.cos(np.pi/16)+.025
  for t in np.linspace(0,2*np.pi,16,endpoint=False):
   q=np.array([o[0]+rad*np.cos(t),o[1]+rad*np.sin(t),z]);
   if all(np.linalg.norm(q-v)>=r-1e-8 for v in obs):nodes.append(q)
 n=len(nodes);dist=np.full(n,np.inf);dist[0]=0;parent=np.full(n,-1,int);heap=[(0.,0)]
 while heap:
  d,i=heapq.heappop(heap)
  if d>dist[i]+1e-10:continue
  if i==1:break
  for j in range(1,n):
   if j==i:continue
   nd=d+np.linalg.norm(nodes[j]-nodes[i])
   if nd<dist[j] and visible(nodes[i],nodes[j],obs,r):dist[j]=nd;parent[j]=i;heapq.heappush(heap,(nd,j))
 if parent[1]<0:
  if len(obs):
   o=min(obs,key=lambda o:np.linalg.norm(p-o));a=p-o;a[2]=0
   if np.linalg.norm(a)>1e-8:return p+.25*a/np.linalg.norm(a)
  return p.copy()
 j=1
 while parent[j]!=0:j=parent[j]
 return nodes[j]
def clipnorm(a,m):return a*min(1.,m/max(np.linalg.norm(a),1e-10))
def nominal(name,x,g,I,pl,pars,K,warm):
 e=g-x[:3];vd=clipnorm(1.2*e,.85);u=np.clip(2.2*(vd-x[3:6]),-2,2)
 if name=='PD':return u,False,warm
 if name=='PID':return np.clip(u+.1*I,-2,2),False,warm
 if name=='LQR':return x[:3]+clipnorm(e,.45),True,warm
 if name=='MPC':
  a0=u;f=lambda xx,aa:rollout(xx,aa,False,pars,pl.hover,K)[0][-1];y=f(x,a0);A=np.empty((17,17));B=np.empty((17,3));eps=1e-4
  for j in range(17):
   dx=np.zeros(17);dx[j]=eps if j<13 else .01;A[:,j]=(f(x+dx,a0)-f(x-dx,a0))/(2*dx[j])
  for j in range(3):
   da=np.eye(3)[j]*eps;B[:,j]=(f(x,a0+da)-f(x,a0-da))/(2*eps)
  v=x.copy();H=np.zeros((17,6));rows=[];targets=[];target=np.r_[g,vd]
  for j in range(6):
   v=y+A@(v-x)-B@a0;H=A@H;H[:,(0 if j<3 else 3):(3 if j<3 else 6)]+=B;rows.append(np.sqrt(2.)*H[:6]);targets.append(np.sqrt(2.)*(target-v[:6]))
  rows.append(np.sqrt(.45)*np.eye(6));targets.append(np.zeros(6));w=lsq_linear(np.vstack(rows),np.concatenate(targets),bounds=(-2,2)).x;return w[:3],False,w
 opt=minimize(nlcost,np.tile(u,2) if warm is None else warm,args=(x,g,vd,pars,pl.hover,K),method='L-BFGS-B',bounds=[(-2,2)]*6,options={'maxiter':8,'ftol':1e-5,'eps':1e-4});return opt.x[:3],False,opt.x
SCENES={'three':np.array([[0.,0.,1.5],[.3,1.25,1.5],[-1.,-1.5,1.5]]),'five':np.array([[-.9,0.,1.5],[.5,.25,1.5],[1.1,-1.1,1.5],[-.8,1.35,1.5],[.65,1.65,1.5]])}
GOALS=np.array([[-3.5,-1.5,1.5],[-2.4,0,1.5],[-2.4,0,.35],[-2.4,0,1.5],[2.4,0,1.5],[2.4,0,.35],[2.4,0,1.5],[-3.5,-1.5,1.5],[-3.5,-1.5,.35]])
def mission(name,scene,safe,models,out,margin=.14):
 obs=SCENES[scene];seen=np.zeros(len(obs),bool);pl,pars,K,P=models[0];x=pl.init([-3.5,-1.5,.35]);prev=x[:3].copy();phase=0;I=np.zeros(3);warm=None;rows=[];inter=0;fail=0;near=1e9;tim=[];rmin=1e9;status='timeout';mx=0;wp=GOALS[0];sat=0
 for k in range(750):
  t=k*TS;start=time.perf_counter();seen|=np.linalg.norm(obs-x[:3],axis=1)<=RS;known=obs[seen];g=GOALS[phase]
  if k%5==0 or np.linalg.norm(x[:3]-wp)<.20 or not visible(x[:3],wp,known,D+.025):wp=waypoint(x[:3],g,known,margin)
  a,direct,warm=nominal(name,x,wp,I,pl,pars,K,warm);path,cm=rollout(x,a,direct,pars,pl.hover,K);accepted=True;used=False;res=np.nan
  if safe:
   accepted,res=cert(path,prev,known,pl.m)
   if not accepted:
    v=x[3:6];br=np.clip(-3*v,-2,2);cand=[(br,False),(np.zeros(3),False),(np.clip(-5*v,-2,2),False),(x[:3].copy(),True)]
    for th in np.linspace(0,2*np.pi,12,endpoint=False):cand.append((np.clip(br+np.array([1.5*np.cos(th),1.5*np.sin(th),0]),-2,2),False))
    for ac,di in cand:
     pp,cc=rollout(x,ac,di,pars,pl.hover,K);ok,rr=cert(pp,prev,known,pl.m)
     if ok:path,cm,res=pp,cc,rr;accepted=True;used=True;inter+=1;break
   if not accepted:fail+=1;status='infeasible';break
   rmin=min(rmin,res)
  clear=min(np.linalg.norm(path[j,:3]-o)-D for j in range(6) for o in obs);near=min(near,clear);mx=max(mx,float(path[:,13:17].max()));sat+=int(cm>=999.999);tim.append((time.perf_counter()-start)*1000);prev=x[:3].copy();x=path[-1];rows.append([t+.1,*x[:3],*x[3:6],phase,clear,res,int(used),tim[-1],mx])
  if clear<0:status='safety_violation';break
  if name=='PID' and not used:I=np.clip(I+.1*(wp-x[:3]),-1.5,1.5)
  if np.linalg.norm(x[:3]-g)<.07 and np.linalg.norm(x[3:6])<.09:
   phase+=1;I[:]=0;warm=None
   if phase>=9:status='success';break
   if phase in [3,6]:pl,pars,K,P=models[int(phase==3)]
   wp=waypoint(x[:3],GOALS[phase],known,margin)
 tag=f'{scene}_{name}'+('_HOCBF' if safe else '');np.savetxt(out/(tag+'.csv'),np.array(rows),delimiter=',',header='t,x,y,z,vx,vy,vz,phase,clearance,psi2,intervention,time_ms,max_motor',comments='');return dict(scene=scene,controller=name+(' + HOCBF' if safe else ''),status=status,phases=phase,time_s=round((k+1)*TS,3),min_clearance_m=near,interventions=inter,filter_failures=fail,max_motor=mx,saturated_ticks=sat,mean_ms=float(np.mean(tim)) if tim else None,p95_ms=float(np.percentile(tim,95)) if tim else None,deadline_misses=sum(t>100 for t in tim),min_psi2=rmin if safe else None)
def main():
 out=ROOT/'results';out.mkdir(exist_ok=True);models=[];facts={}
 for load in [False,True]:
  pl=Plant(load);K,P,rs,cs=lqr(pl);models.append((pl,params(pl),K,P));facts[str(load)]={'max_mode_rho':max(rs),'min_mode_rho':min(rs),'K':K.tolist(),'P':P.tolist(),'nominal_spectral_radius':float(max(abs(np.linalg.eigvals(cs[-1]))))}
 (out/'lqr_linear.json').write_text(json.dumps(facts,indent=2));print('LQR',[(k,v['max_mode_rho']) for k,v in facts.items()],flush=True)
 pl,pars,K,P=models[0];x=pl.init([0.,0.,1.5]);pp=rollout(x,np.zeros(3),False,pars,pl.hover,K)[0];cert(pp,x[:3],np.empty((0,3)),pl.m);nlcost(np.zeros(6),x,x[:3],np.zeros(3),pars,pl.hover,K)
 scenes=sys.argv[1:] or list(SCENES);cases=[(s,c,b) for s in scenes for c in ['PD','PID','LQR','MPC','NMPC'] for b in [True,False]]
 fn=out/('summary_'+scenes[0]+'.csv')
 for i,(s,c,b) in enumerate(cases):
  r=mission(c,s,b,models,out);print(r,flush=True)
  with fn.open('a' if i else 'w',newline='') as f:
   w=csv.DictWriter(f,fieldnames=list(r));
   if i==0:w.writeheader()
   w.writerow(r)
if __name__=='__main__':main()
