"""Replay archived actual Gazebo scans; evaluation truth is used only after fitting."""
import sys, zipfile, io, json, threading, importlib.util
from pathlib import Path
from types import SimpleNamespace as S
import numpy as np
from static_perception import ScanTracker
from static_planner import route_search

def replay(path,cfg,tracker_cls=ScanTracker):
    tr=tracker_cls.__new__(tracker_cls);tr.c=cfg;tr.lock=threading.Lock();tr.scan=None;tr.tracks=[];tr.next_id=0;tr.last=-1;tr.last_stats={}
    with zipfile.ZipFile(path) as z:
        names=sorted((n for n in z.namelist() if '/lidar_samples/' in n and n.endswith('.npz')),key=lambda n:float(Path(n).stem.split('_')[-1]))
        for name in names:
            with np.load(io.BytesIO(z.read(name))) as a:
                p=a['resolved_world_pose'];t=float(a['stamp']);n=int(a['count']);v=int(a['vertical_count']);angles=a['angles'];sec=int(t);ns=int(round((t-sec)*1e9));tr.pose_at=lambda _: (p[:3],p[3:]);tr.scan=S(count=n,vertical_count=v,ranges=a['ranges'],angle_min=angles[0],angle_step=angles[1],vertical_angle_min=angles[2],vertical_angle_step=angles[3],range_min=.15,header=S(stamp=S(sec=sec,nsec=ns)));tr.read(t)
    tracks=tr.snapshot(t);o=tracks[:,:2];err=tracks[:,4];hard=cfg['cylinder_radius_m']+cfg['uav_envelope_m']+err+cfg['assumed_position_tube_m']+cfg['assumed_interstep_position_error_m']+.015;rad=np.maximum(cfg['cylinder_radius_m']+cfg['uav_envelope_m']+err+cfg['planner_margin_m'],hard+.015)
    p0=np.array([-1.0570090076568368,-.6774799171582436]);g=np.array([2.4,0.]);route=route_search(p0,g,o,rad,hard)
    truth=np.asarray(cfg['static']);nearest=np.min(np.linalg.norm(o[:,None]-truth[None],axis=2),axis=1) if len(o) else np.array([])
    return dict(scans=len(names),tracks=len(o),centers=o.tolist(),nearest_truth_error_m=nearest.tolist(),goal_min_center_distance_m=float(np.min(np.linalg.norm(o-g,axis=1))),route_found=bool(len(route)>1),route=route.tolist())
if __name__=='__main__':
    c=json.loads((Path(__file__).resolve().parents[1]/'static_crowd_config.json').read_text());r=replay(sys.argv[1],c);print(json.dumps(r,indent=2))
