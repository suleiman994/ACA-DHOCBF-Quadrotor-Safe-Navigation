"""SWH: warehouse geometry only. Existing mission, estimation and control unchanged."""
import json, xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from warehouse_large_scope import install as install_scope, HOME, PICKUP, PLACE, HALF, DX, DY
install_scope()
import estimated_scenarios as base
NAME='SWHL'
# Staggered loaded racks and pallet blocks, all dimensions in metres.
ITEMS=[('west_upper_rack',-4.25,1.65,1.05,4.0,'rack'),
       ('west_lower_rack',-3.6,-3.65,1.25,2.45,'rack'),
       ('middle_upper_rack',-.6,3.25,1.15,3.5,'rack'),
       ('middle_lower_rack',.5,-2.05,1.15,4.45,'rack'),
       ('east_upper_rack',3.65,2.6,1.15,3.9,'rack'),
       ('east_lower_rack',4.25,-2.9,1.15,2.7,'rack'),
       ('north_cartons',-2.35,4.85,1.5,.75,'cartons'),
       ('south_cartons',-1.4,-4.85,1.2,.8,'cartons'),
       ('east_pallet_stack',6.2,-.65,1.4,1.15,'cartons'),
       ('west_pallet_stack',-5.85,-.5,.85,1.25,'cartons'),
       ('north_east_cartons',5.7,4.95,1.25,.6,'cartons')]
# Full-height packed storage blocks: exact collision/visible outer footprint.
# No gaps or overflight in this 2.5-D experiment; preserve 3.5 m height from S0.
HEIGHT=3.5
_original_scene=base.scene
_original_make=base.make

def scene(name):
    if name!=NAME:return _original_scene(name)
    return dict(name=NAME,home=list(HOME),obstacles=[base.box(x,y,w,d) for _,x,y,w,d,_ in ITEMS],event='none')

def tile(link,name,x,y,z,w,d,h,rgba):
    v=ET.SubElement(link,'visual',name=name)
    ET.SubElement(v,'pose').text=f'{x:.8f} {y:.8f} {z:.8f} 0 0 0'
    ET.SubElement(ET.SubElement(ET.SubElement(v,'geometry'),'box'),'size').text=f'{w:.8f} {d:.8f} {h:.8f}'
    mat=ET.SubElement(v,'material');ET.SubElement(mat,'ambient').text=rgba;ET.SubElement(mat,'diffuse').text=rgba

def decorate(link,w,d,kind):
    # Partition each solid box into flush visual boxes; collision remains the
    # original solid prism. LiDAR sees the same outside envelope, not fake holes.
    for v in list(link.findall('visual')):link.remove(v)
    long_y=d>=w; length=d if long_y else w; depth=w if long_y else d
    n=max(2,round(length/.70)); levels=5 if kind=='rack' else 6
    beam=.075 if kind=='rack' else .022; upright=.055 if kind=='rack' else .015
    palette=['0.62 0.40 0.21 1','0.80 0.62 0.38 1','0.69 0.51 0.31 1','0.86 0.73 0.52 1']
    steel='0.13 0.25 0.42 1' if kind=='rack' else '0.39 0.25 0.14 1'
    cross='0.90 0.38 0.08 1' if kind=='rack' else '0.44 0.30 0.17 1'
    # Full-height vertical posts and alternating shelf/cardboard cells.
    def part(name,u,z,l,h,color):
        tile(link,name,0 if long_y else u,u if long_y else 0,z,depth if long_y else l,l if long_y else depth,h,color)
    cell=(length-(n+1)*upright)/n; level=(HEIGHT-(levels+1)*beam)/levels
    for i in range(n+1):part(f'post_{i}',-length/2+upright/2+i*(cell+upright),0,upright,HEIGHT,steel)
    for i in range(n):
        u=-length/2+upright+cell/2+i*(cell+upright)
        for j in range(levels+1):part(f'beam_{i}_{j}',u,-HEIGHT/2+beam/2+j*(level+beam),cell,beam,cross)
        for j in range(levels):part(f'load_{i}_{j}',u,-HEIGHT/2+beam+level/2+j*(level+beam),cell,level,palette[(i+2*j)%len(palette)])

def relocate_and_expand(world):
    # Keep fixture height, collision geometry, names, joint plugin and payload dynamics.
    def pose(el):
        p=el.find('pose')
        if p is None:raise RuntimeError('Missing top-level pose for '+el.get('name','?'))
        v=list(map(float,p.text.split()))
        if len(v)!=6 or p.get('relative_to') not in (None,'world','__world__'):
            raise RuntimeError('Unsupported world pose '+el.get('name','?'))
        return p,v
    def setpose(p,v):p.text=' '.join(f'{x:.10g}' for x in v)
    models=world.findall('model');payload=world.find("model[@name='payload']")
    if payload is None:raise RuntimeError('Payload model missing')
    for prefix,old,new in [('pickup',(-2.4,0.),PICKUP),('placement',(2.4,0.),PLACE)]:
        # Both independently positioned models belong to the same station.
        for suffix in ('tabletop','pedestal'):
            name=f'{prefix}_{suffix}'
            m=world.find(f"model[@name='{name}']")
            if m is None:raise RuntimeError('Missing physical station component: '+name)
            p,v=pose(m)
            if np.linalg.norm(np.array(v[:2])-old)>.10:
                raise RuntimeError('Unexpected original station pose: '+name)
            v[0]+=new[0]-old[0];v[1]+=new[1]-old[1];setpose(p,v)
            if np.linalg.norm(np.array(list(map(float,p.text.split()))[:2])-new)>.10:
                raise RuntimeError('Station relocation failed: '+name)
    p,v=pose(payload)
    if np.linalg.norm(np.array(v[:2])-[-2.4,0.])>.10:raise RuntimeError('Unexpected original payload pose')
    v[0]+=PICKUP[0]+2.4;v[1]+=PICKUP[1];setpose(p,v)
    walls=[m for m in models if m.get('name','').startswith('wall_')]
    if len(walls)!=4:raise RuntimeError(f'Expected four original walls, found {len(walls)}')
    faces=set()
    for m in walls:
        p,v=pose(m);axis=int(abs(v[1])>abs(v[0]));cross=1-axis;sgn=1 if v[axis]>0 else -1
        if abs(v[axis])<4 or abs(v[cross])>.25 or abs(v[5])>1e-8:raise RuntimeError('Unexpected original wall geometry: '+m.get('name'))
        sizes=m.findall('.//box/size')
        if not sizes:raise RuntimeError('Wall missing box geometry')
        for z in sizes:
            a=list(map(float,z.text.split()))
            if a[cross]<5 or a[axis]>.5:raise RuntimeError('Unexpected wall orientation/dimensions')
            if abs(abs(v[axis])-a[axis]/2-(4.925,4.425)[axis])>.12:raise RuntimeError('Unexpected original inner wall face')
            a[cross]+=2*(DX,DY)[cross];z.text=' '.join(f'{x:.10g}' for x in a)
        v[axis]+=sgn*(DX,DY)[axis];setpose(p,v);faces.add((axis,sgn))
    if len(faces)!=4:raise RuntimeError('Room walls are not four distinct faces')
    # Expand a finite ground-plane visual/box if the source uses one.
    for m in models:
        if not any(k in m.get('name','').lower() for k in ('ground','floor')):continue
        for z in m.findall('.//plane/size')+m.findall('.//box/size'):
            a=list(map(float,z.text.split()));a[0]=max(a[0],17.);a[1]=max(a[1],13.);z.text=' '.join(f'{x:.10g}' for x in a)

def make(name):
    path=_original_make(name)
    if name!=NAME:return path
    tree=ET.parse(path);world=tree.find('world')
    relocate_and_expand(world)
    for i,(label,x,y,w,d,kind) in enumerate(ITEMS):
        m=world.find(f"model[@name='est_obs_{i}']");assert m is not None
        decorate(m.find('link'),w,d,kind)
    tree.write(path,encoding='utf-8',xml_declaration=True)
    return path

def install():
    base.scene=scene;base.make=make

def metadata():
    return dict(scenario=NAME,home=HOME,pickup=base.A.tolist(),place=base.B.tolist(),height_m=HEIGHT,room_half_extent_m=list(HALF),room_dimensions_m=[2*x for x in HALF],workspace_half_extent_m=[7.425,5.525],items=[dict(name=n,x=x,y=y,width=w,depth=d,appearance=k) for n,x,y,w,d,k in ITEMS],planner_clearance_m=.53,planner_grid_m=.06,map_grid_m=.04,geometry_note='Loaded rack and carton stack solid-prism approximation. No obstacle truth provided to navigation.')
