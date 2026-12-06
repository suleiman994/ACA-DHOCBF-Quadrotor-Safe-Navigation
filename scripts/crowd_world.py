"""Create isolated crowd model and worlds. Geometry is evaluator-only, never read by planner."""
import json, math, shutil, xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
R=Path(__file__).resolve().parents[1]; C=json.loads((R/'crowd_config.json').read_text())
def layout(scenario):
    st=np.array(C['static'],float); movers=[dict(x) for x in C['moving']]
    if scenario=='near_start':
        # Start inside conservative planning buffer but outside nominal physical envelope.
        movers[2]=dict(center=[-3.5,-2.19],amplitude=[0,-.38],omega=.40,phase=0.)
    if scenario=='initial_recovery':
        # Initially violates inflated envelope, not intentionally intersecting physical rotor.
        movers[2]=dict(center=[-3.5,-2.09],amplitude=[0,-.48],omega=.40,phase=0.)
    return st,movers

def centers(t,scenario):
    st,mo=layout(scenario);return np.vstack((st,[np.array(m['center'])+np.array(m['amplitude'])*math.sin(m['omega']*t+m['phase']) for m in mo]))

def make(scenario):
    src=R/'models/x500_research'; dst=R/'models/x500_crowd';dst.mkdir(exist_ok=True)
    # preserve model links, mass and motor plugins; only disable added lidar noise.
    tree=ET.parse(src/'model.sdf');model=tree.find('model');s=model.find(".//sensor[@name='lidar3d']");noise=s.find('lidar/noise');noise.find('stddev').text='0';
    tree.write(dst/'model.sdf',encoding='utf-8',xml_declaration=True)
    shutil.copy2(src/'model.config',dst/'model.config')
    tree=ET.parse(R/'worlds/direct_mission.sdf');w=tree.find('world')
    assert not any('detachable-joint' in p.get('filename','') for p in tree.iter('plugin'))
    for inc in w.findall('include'):
        if inc.findtext('uri')=='model://x500_research':inc.find('uri').text='model://x500_crowd'
    for m in list(w.findall('model')):
        if m.get('name','').startswith('cylinder_'):w.remove(m)
        if m.get('name','').startswith('wall_'):
            pose=list(map(float,m.findtext('pose').split()));pose[2]=1.75;m.find('pose').text=' '.join(map(str,pose))
            for size in m.findall('.//box/size'):
                a=size.text.split();a[2]='3.5';size.text=' '.join(a)
    st,mo=layout(scenario); pts=centers(0,scenario)
    for i,p in enumerate(pts):
        dynamic=i>=len(st); name=('moving_' if dynamic else 'static_')+str(i if not dynamic else i-len(st));m=ET.SubElement(w,'model',name=name);ET.SubElement(m,'static').text='true';ET.SubElement(m,'pose').text=f'{p[0]} {p[1]} 1.75 0 0 0';l=ET.SubElement(m,'link',name='link')
        for typ in ['collision','visual']:
            e=ET.SubElement(l,typ,name=typ);c=ET.SubElement(ET.SubElement(e,'geometry'),'cylinder');ET.SubElement(c,'radius').text=str(C['cylinder_radius_m']);ET.SubElement(c,'length').text='3.5'
            if typ=='visual':
                mat=ET.SubElement(e,'material');col='0.85 0.18 0.10 1' if dynamic else '0.15 0.40 0.82 1';ET.SubElement(mat,'ambient').text=col;ET.SubElement(mat,'diffuse').text=col
        sensor=ET.SubElement(l,'sensor',name='contact_sensor',type='contact');ET.SubElement(sensor,'always_on').text='true';ET.SubElement(sensor,'update_rate').text='50';ET.SubElement(sensor,'topic').text=f'/research/crowd/contact/{name}';ET.SubElement(ET.SubElement(sensor,'contact'),'collision').text='collision'
        if dynamic:
            o=mo[i-len(st)];p=ET.SubElement(m,'plugin',filename='libx500_crowd_motion.so',name='x500::CrowdMotion')
            for k,v in dict(cx=o['center'][0],cy=o['center'][1],ax=o['amplitude'][0],ay=o['amplitude'][1],omega=o['omega'],phase=o['phase']).items():ET.SubElement(p,k).text=str(v)
    path=R/'worlds'/f'direct_crowd_{scenario}.sdf';tree.write(path,encoding='utf-8',xml_declaration=True);return path
if __name__=='__main__':
    for s in ('crowd','stress','outage','near_start','initial_recovery'):print(make(s))
