"""Paired offline one-step ablation, not a Gazebo or recursive-feasibility test."""
from pathlib import Path
import sys,json,csv
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'scripts'))
from full_model import Plant,design
from static_safety import CrowdFilter,inequalities
from geometry_barrier import Circle,Box,ObstacleCover
OUT=Path(__file__).parent/'results';OUT.mkdir(exist_ok=True)
c=json.loads((ROOT/'static_crowd_config.json').read_text());r=c['uav_envelope_m'];E=c['assumed_center_error_m'];ep=c['assumed_position_tube_m'];inter=c['assumed_interstep_position_error_m'];lo=np.array([-4.35,-3.95]);hi=-lo
METHODS=['fixed_circle','cover_circles','distance_nominal','distance_robust','distance_cover_robust']
SCENES={'original_circle':([Circle((0,0),.24)],.24),'small_circle':([Circle((0,0),.12)],.12),'large_circle':([Circle((0,0),.50)],.50),'wall':([Box((-.12,-1.4),(.12,1.4))],.12),'box':([Box((-.55,-.45),(.55,.45))],.55),'mixed':([Box((-.12,-1.4),(.12,1.4)),Circle((.4,1.1),.32)],.12)}
def enclosing(o):
 if isinstance(o,Circle):return np.array(o.center),o.radius
 a=np.array(o.lo);b=np.array(o.hi);return (a+b)/2,np.linalg.norm(b-a)/2

def dist_batch(scene,p):
 p=np.asarray(p)[...,:2];d=np.maximum(0,np.min(np.concatenate([p-scene.lo,scene.hi-p],axis=-1),axis=-1))
 for o in scene.objects:
  v=np.maximum(0,np.linalg.norm(p-o.center,axis=-1)-o.radius) if isinstance(o,Circle) else np.linalg.norm(np.maximum(0,np.maximum(np.array(o.lo)-p,p-np.array(o.hi))),axis=-1)
  d=np.minimum(d,v)
 return d-r
A=np.array([[0,1,0],[-.35,1,0],[.1225,-.7,1.]])
def new_valid(scene,path,prev,robust):
 e=np.array([E,E,E+ep]) if robust else np.zeros(3)
 h=dist_batch(scene,np.vstack([prev,path[0,:3],path[-1,:3]]));res=A@h-np.abs(A)@e
 a=path[:-1,:2];b=path[1:,:2];delta=b-a
 mid=a[:,None,:]+(np.arange(8)[None,:,None]+.5)/8*delta[:,None,:]
 seg=dist_batch(scene,mid)-np.linalg.norm(delta,axis=1)[:,None]/16-(E+ep+inter+.0013 if robust else .0013)
 return min(res.min(),seg.min())>=-1e-8

def legacy_valid(path,prev,objects,cover):
 for o in objects:
  p,rad=enclosing(o);D=r+(rad if cover else .24)
  tr=np.array([[*p,0.,0.,E,0.,0.,0.,-1.,0.,0.,0.,0.]])
  v=inequalities(path,prev,tr,True,lo,hi,D,ep,0.,0.,0.,c['ceiling_com_z_m'],.22,rho1o=.35,rho2o=.35,vmax=0.,inter=inter)
  if v.min() < -1e-8:return False
 return True

def candidates(x):
 nom=np.array([-2.,0.,0.]);br=np.clip(-2.2*x[3:6],-2,2)
 return [(nom,False),(br,False),(np.clip(-5*x[3:6],-2,2),False),(np.zeros(3),False),(x[:3].copy(),True)]+[(np.clip(br+np.array([1.5*np.cos(th),1.5*np.sin(th),0]),-2,2),False) for th in np.linspace(0,2*np.pi,12,endpoint=False)]
def checks(f,scene,path,prev):
 if not f.valid(path,prev,np.empty((0,13)),True,lower=.22):return [False]*5
 return [legacy_valid(path,prev,scene.objects,False),legacy_valid(path,prev,scene.objects,True),new_valid(scene,path,prev,False),new_valid(scene,path,prev,True),new_valid(ObstacleCover(lo,hi,[Circle(tuple(enclosing(o)[0]),enclosing(o)[1]) for o in scene.objects]),path,prev,True)]
def measure(scene,path,stress):
 p=path[:,:2].copy()
 if stress:p[:,0]-=E+np.linspace(0,ep,len(p))
 return float(np.min(dist_batch(scene,p)))
def writecsv(name,rows):
 with (OUT/name).open('w',newline='') as h:w=csv.DictWriter(h,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def main():
 rows=[];summ=[]
 for loaded in (False,True):
  pl=Plant(loaded);K,P,rho=design(pl);f=CrowdFilter(pl,K,P,rho,c)
  for name,(objects,right) in SCENES.items():
   scene=ObstacleCover(lo,hi,objects)
   for d in np.linspace(.0,.75,16):
    for v in np.linspace(0,1.2,13):
     x=pl.init(np.array([right+r+d,0.,1.5]));x[3]=-v;prev=x[:3]+[v*.1,0.,0.]
     paths=[f.roll(x,a,di) for a,di in candidates(x)];ok=np.array([checks(f,scene,p,prev) for p in paths]);clear=np.array([measure(scene,p,False) for p in paths]);stress=np.array([measure(scene,p,True) for p in paths]);initial_safe=float(dist_batch(scene,x[:2]-[E,0]))>=-1e-9
     for i,m in enumerate(METHODS):
      ids=np.flatnonzero(ok[:,i]);j=int(ids[0]) if len(ids) else -1
      rows.append(dict(scene=name,loaded=int(loaded),clearance_m=d,approach_mps=v,method=m,initial_stress_safe=int(initial_safe),accepted_count=len(ids),selected_index=j,selected_clearance_m=clear[j] if j>=0 else '',selected_stress_clearance_m=stress[j] if j>=0 else '',unsafe_accepted=int(np.sum(ok[:,i]&(clear< -1e-8))),stress_unsafe_accepted=int(np.sum(ok[:,i]&(stress< -1e-8))) if initial_safe else 0))
   print(loaded,name,flush=True)
 for name in SCENES:
  for m in METHODS:
   rr=[a for a in rows if a['scene']==name and a['method']==m];sel=[a for a in rr if a['selected_index']>=0];ss=[a for a in sel if a['initial_stress_safe']];summ.append(dict(scene=name,method=m,states=len(rr),accepted_states=len(sel),accepted_candidates=sum(a['accepted_count'] for a in rr),unsafe_selected=sum(a['selected_clearance_m']< -1e-8 for a in sel),unsafe_candidates=sum(a['unsafe_accepted'] for a in rr),stress_initial_safe_states=sum(a['initial_stress_safe'] for a in rr),stress_selected=len(ss),stress_unsafe_selected=sum(a['selected_stress_clearance_m']< -1e-8 for a in ss),stress_unsafe_candidates=sum(a['stress_unsafe_accepted'] for a in rr),nominal_selected=sum(a['selected_index']==0 for a in sel),min_selected_clearance=min((a['selected_clearance_m'] for a in sel),default=None)))
 writecsv('state_results.csv',rows);writecsv('summary.csv',summ)
if __name__=='__main__':main()
