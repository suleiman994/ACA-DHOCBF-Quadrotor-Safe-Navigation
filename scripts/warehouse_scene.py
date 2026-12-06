"""SWH: warehouse geometry only. Existing mission, estimation and control unchanged."""
import json, xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import estimated_scenarios as base
NAME='SWH'
HOME=[-3.65,-1.65]
# name, x, y, width (x), depth (y), appearance
ITEMS=[('central_loaded_rack',0,.65,.85,3.10,'rack'),
       ('south_loaded_rack',.25,-2.95,.85,1.40,'rack'),
       ('west_loaded_rack',-3.55,1.90,.75,2.70,'rack'),
       ('east_loaded_rack',3.55,1.90,.75,2.70,'rack'),
       ('southwest_carton_stack',-2.65,-3.0,1.70,.80,'cartons'),
       ('southeast_carton_stack',2.70,-3.0,1.50,.80,'cartons'),
       ('north_pallet_stack',0.10,3.45,1.10,.50,'cartons')]
# Full-height packed storage blocks: exact collision/visible outer footprint.
# No gaps or overflight in this 2.5-D experiment; preserve 3.5 m height from S0.
HEIGHT=3.5
_original_scene=base.scene
_original_make=base.make

def scene(name):
    if name!=NAME:return _original_scene(name)
    return dict(name=NAME,home=HOME.copy(),obstacles=[base.box(x,y,w,d) for _,x,y,w,d,_ in ITEMS],event='none')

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

def make(name):
    path=_original_make(name)
    if name!=NAME:return path
    tree=ET.parse(path);world=tree.find('world')
    for i,(label,x,y,w,d,kind) in enumerate(ITEMS):
        m=world.find(f"model[@name='est_obs_{i}']");assert m is not None
        decorate(m.find('link'),w,d,kind)
    tree.write(path,encoding='utf-8',xml_declaration=True)
    return path

def install():
    base.scene=scene;base.make=make

def metadata():
    return dict(scenario=NAME,home=HOME,pickup=base.A.tolist(),place=base.B.tolist(),height_m=HEIGHT,items=[dict(name=n,x=x,y=y,width=w,depth=d,appearance=k) for n,x,y,w,d,k in ITEMS],planner_clearance_m=.53,planner_grid_m=.06,map_grid_m=.04,geometry_note='Loaded rack and carton stack solid-prism approximation. No obstacle truth provided to navigation.')
