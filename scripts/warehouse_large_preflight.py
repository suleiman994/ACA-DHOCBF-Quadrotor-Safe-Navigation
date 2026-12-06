"""Offline full-surface geometry test only; never used by the mission."""
import json,sys
from pathlib import Path
import numpy as np
from warehouse_large_scene import scene,metadata,NAME,base
from estimated_geometry import SurfaceMap,Planner

def check():
    sc=scene(NAME);m=SurfaceMap();points=[]
    for typ,x,y,w,d in sc['obstacles']:
        assert typ=='box'
        nx=int(np.ceil(w/.01))+1;ny=int(np.ceil(d/.01))+1
        for dx in (-w/2,w/2):points.extend(np.c_[np.full(ny,x+dx),np.linspace(y-d/2,y+d/2,ny)])
        for dy in (-d/2,d/2):points.extend(np.c_[np.linspace(x-w/2,x+w/2,nx),np.full(nx,y+dy)])
    m.add(points);ret=[]
    for label,a,b in [('home_to_pickup',sc['home'],base.A),('pickup_to_place',base.A,base.B),('place_to_home',base.B,sc['home'])]:
        q=Planner().search(np.array(a),np.array(b),m)
        if len(q)<2:raise RuntimeError('Geometric preflight: no route '+label)
        lengths=np.linalg.norm(np.diff(q,axis=0),axis=1)
        samples=np.vstack([np.linspace(a,b,max(2,int(np.ceil(l/.005))+1)) for a,b,l in zip(q[:-1],q[1:],lengths)])
        ret.append(dict(leg=label,route=q.tolist(),path_length_m=float(lengths.sum()),minimum_surface_map_distance_m=float(m.distance(samples).min()),minimum_true_obstacle_distance_m=float(base.distance(samples,sc['obstacles']).min())))
    return dict(**metadata(),offline_routes=ret,qualification='Geometry only; complete synthetic obstacle surface map, not a flight result or proof of online feasibility.')
if __name__=='__main__':
    r=check();print(json.dumps(r,indent=2))
    if len(sys.argv)>1:Path(sys.argv[1]).write_text(json.dumps(r,indent=2))
