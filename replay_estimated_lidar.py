"""Replay existing actual Gazebo scans with logged pose; optional artificial pose perturbation.
Does not validate live estimator, not a closed-loop simulation.
"""
import argparse,json,sys,threading
from pathlib import Path
from types import SimpleNamespace as N
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parent;sys.path.insert(0,str(ROOT/'scripts'))
from estimated_geometry import Lidar,SurfaceMap,Planner
from estimated_scenarios import A,B,scene,distance
p=argparse.ArgumentParser();p.add_argument('scan_directory');p.add_argument('--out',default='ESTIMATED_LIDAR_REPLAY.json');a=p.parse_args();files=sorted(Path(a.scan_directory).glob('*.npz'));assert files,'No stored LiDAR scans';out={}
for noisy in (False,True):
    rng=np.random.default_rng(42);l=Lidar.__new__(Lidar);l.lock=threading.Lock();l.last=-1.;l.map=SurfaceMap()
    for file in files:
        d=np.load(file);t=float(d['stamp']);p0=d['resolved_world_pose'].copy()
        if noisy:p0[:3]+=rng.normal(0,.01,3);p0[3:]=(Rotation.from_quat(p0[3:])*Rotation.from_rotvec(rng.normal(0,.003,3))).as_quat()
        l.pose=lambda stamp,p0=p0:(p0[:3],p0[3:]);ang=d['angles'];sec=int(t);nsec=round((t-sec)*1e9);l.msg=N(header=N(stamp=N(sec=sec,nsec=nsec)),count=int(d['count']),vertical_count=int(d['vertical_count']),ranges=d['ranges'],angle_min=float(ang[0]),angle_step=float(ang[1]),vertical_angle_min=float(ang[2]),vertical_angle_step=float(ang[3]),range_min=.15);l.read(t)
    s=scene('S0');home=np.array(s['home']);paths=[]
    for x,y in [(home,A),(A,B),(B,home)]:
        r=Planner().search(x,y,l.map,.53);paths.append(dict(found=bool(len(r)>1),length_m=float(np.sum(np.linalg.norm(np.diff(r,axis=0),axis=1))) if len(r)>1 else None,min_true_clearance_m=min(float(np.min(distance(np.linspace(q,w,100),s['obstacles'])-.4)) for q,w in zip(r[:-1],r[1:])) if len(r)>1 else None))
    out['synthetically_perturbed_pose' if noisy else 'recorded_pose']=dict(scans=len(files),occupied_cells=len(l.map.points),paths=paths)
Path(a.out).write_text(json.dumps(out,indent=2));print(json.dumps(out,indent=2))
