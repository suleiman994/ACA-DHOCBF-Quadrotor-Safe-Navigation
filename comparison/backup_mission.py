import benchmark as b
import numpy as np, json,csv,time
from numba import njit
from scipy.linalg import cholesky
ROOT=b.ROOT/'results';CERT=json.loads((ROOT/'terminal_certificate.json').read_text())
@njit(cache=True)
def check(path,prev,obs,origin,m):
 p=path[0,:3];q=path[-1,:3];delta=(9.81+34.19432/m)*.02**2/8
 for o in obs:
  h0=np.sum((p-o)**2)-.49;hp=np.sum((prev-o)**2)-.49;h1=np.sum((q-o)**2)-.49
  if h0<0 or h0-.65*hp < -1e-9 or h1-1.2*h0+.3575*hp < -1e-9:return False
  for j in range(5):
   if b.segdist(path[j,:3],path[j+1,:3],o)<.7+delta:return False
 aa=.1575;bb=q-1.2*p+.3575*prev;cc=q@q-1.2*(p@p)+.3575*(prev@prev)-aa*.49;rr=cc-bb@bb/aa+aa*max(0.,2.4-np.linalg.norm(bb/aa-origin))**2
 if rr<0:return False
 for j in range(6):
  if np.linalg.norm(path[j,:3]-origin)>2.4-.7-delta:return False
 return True
@njit(cache=True)
def backup(x,prev,g,obs,origin,pars,h,K,L,r,dp):
 if np.linalg.norm(g-origin)>2.4-.72:return False,0
 for o in obs:
  if np.linalg.norm(g-o)<.72:return False,0
 y=x.copy();old=prev.copy()
 for k in range(150):
  if np.linalg.norm(L@b.xi(y,g,h))<=r and np.linalg.norm(old-g)<=dp:return True,k
  path,mx=b.rollout(y,g,True,pars,h,K)
  if not check(path,old,obs,origin,pars[0]):return False,k
  old=y[:3].copy();y=path[-1].copy()
 return False,150

def run(scene,margin,forced,models,controller="PD",duration=5):
 obs=b.SCENES[scene];seen=np.zeros(len(obs),bool);pl,pars,K,P,L,r,dp=models[0];x=pl.init([-3.5,-1.5,.35]);prev=x[:3].copy();phase=0;wp=b.GOALS[0];stored=x[:3].copy();origin=x[:3].copy();known0=np.empty((0,3));rows=[];inter=0;forced_cycles=0;fallback=0;switch_wait=0;near=1e9;maxmotor=0;tim=[];status='timeout';nplan=[];I=np.zeros(3);warm=None;terminal_ticks=0
 assert backup(x,prev,stored,known0,origin,pars,pl.hover,K,L,r,dp)[0]
 for k in range(900):
  t=k*.1;st=time.perf_counter();seen|=np.linalg.norm(obs-x[:3],axis=1)<=2.4;known=obs[seen];g=b.GOALS[phase]
  if k%5==0 or np.linalg.norm(x[:3]-wp)<.2 or not b.visible(x[:3],wp,known,.725):wp=b.waypoint(x[:3],g,known,margin)
  force=forced and 12<=t<12+duration;forced_cycles+=int(force);a,di,warm=b.nominal(controller,x,wp,I,pl,pars,K,warm);accepted=False
  if not force:
   candidates=[(a,di), (np.clip(-2.2*x[3:6],-2,2),False)]
   for ac,d in candidates:
    path,cm=b.rollout(x,ac,d,pars,pl.hover,K)
    if not check(path,prev,known,x[:3],pl.m):continue
    end=path[-1];v=end[3:6]
    # candidate hover location based only on current and predicted state, no hidden obstacle geometry
    for target in [end[:3]+.20*v,end[:3],end[:3]-.2*v]:
     ok,n=backup(end,x[:3],target,known,x[:3],pars,pl.hover,K,L,r,dp)
     if ok:
      accepted=True;stored=target.copy();origin=x[:3].copy();known0=known.copy();nplan.append(n);inter+=int(np.linalg.norm(ac-a)>1e-9);break
    if accepted:break
  if not accepted:
   terminal_ticks+=int(np.linalg.norm(L@b.xi(x,stored,pl.hover))<=r and np.linalg.norm(prev-stored)<=dp);path,cm=b.rollout(x,stored,True,pars,pl.hover,K);fallback+=1
   # checks against current and original map; don't proceed if numerical consistency fails
   if not check(path,prev,known0,origin,pl.m):status='certificate_failure';break
  clear=min(np.linalg.norm(path[j,:3]-o)-.7 for j in range(6) for o in obs);near=min(near,clear);maxmotor=max(maxmotor,float(path[:,13:17].max()));prev=x[:3].copy();x=path[-1].copy();tim.append((time.perf_counter()-st)*1000);rows.append([t+.1,*x[:3],phase,clear,int(not accepted),int(force),tim[-1]])
  if clear<0:status='safety_violation';break
  if controller=='PID' and accepted:I=np.clip(I+.1*(wp-x[:3]),-1.5,1.5)
  if not force and np.linalg.norm(x[:3]-g)<.07 and np.linalg.norm(x[3:6])<.09:
   if phase in (2,5):
    new=models[int(phase==2)];np1,npars,nK,nP,nL,nr,ndp=new;ok,n=backup(x,prev,x[:3].copy(),known,x[:3],npars,np1.hover,nK,nL,nr,ndp)
    if not ok:switch_wait+=1;continue
    pl,pars,K,P,L,r,dp=new;stored=x[:3].copy();origin=x[:3].copy();known0=known.copy()
   phase+=1;I[:]=0;warm=None
   if phase>=9:status='success';break
   wp=b.waypoint(x[:3],b.GOALS[phase],known,margin)
 tag=f'{scene}_{controller}_m{margin}_forced{forced}_d{duration}';np.savetxt(ROOT/(tag+'_backup.csv'),np.array(rows),delimiter=',',header='t,x,y,z,phase,clearance,fallback,forced,time_ms',comments='');res=dict(scene=scene,controller=controller,margin=margin,forced=forced,duration=duration,terminal_ticks=terminal_ticks,status=status,phases=phase,time_s=(k+1)*.1,min_clearance_m=near,backup_cycles=fallback,forced_cycles=forced_cycles,interventions=inter,mean_ms=float(np.mean(tim)),max_ms=max(tim),deadline_misses=sum(v>100 for v in tim),max_motor=maxmotor,mean_backup_horizon_s=float(np.mean(nplan))*.1 if nplan else None,switch_wait=switch_wait);print(res,flush=True);return res
if __name__=='__main__':
 models=[]
 for load in (False,True):
  pl=b.Plant(load);d=np.load(ROOT/f'lqr_tuned_{int(load)}.npz');K=d['K'];P=d['P'];c=CERT[int(load)];models.append((pl,b.params(pl),K,P,cholesky(P),c['r'],c['position_radius_m']))
 res=[]
 cases=[(s,.14,False,c,5) for s in ('three','five') for c in ('PD','PID','LQR','MPC','NMPC')]+[("three",.02,False,c,5) for c in ('PD','PID','LQR','MPC','NMPC')]+[("three",.14,True,"PD",12)]
 for s,m,f,c,d in cases:
  res.append(run(s,m,f,models,c,d));(ROOT/'integrated_summary.json').write_text(json.dumps(res,indent=2))
