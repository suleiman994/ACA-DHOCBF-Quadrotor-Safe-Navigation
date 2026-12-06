"""Create isolated crowd model and worlds. Geometry is evaluator-only, never read by planner."""
import json, math, shutil, xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
R=Path(__file__).resolve().parents[1]; C=json.loads((R/'static_crowd_config.json').read_text())
CONTROL={k:v for k,v in C.items() if k not in ('static','moving')}
def layout(scenario):
    st=np.array(C['static'],float); movers=[]
    if len(st)!=14 or C['moving']:raise ValueError('Expected exactly 14 static cylinders')
    if scenario!='crowd':raise ValueError('Static pilot only')
    return st,movers

def centers(t,scenario):
    st,mo=layout(scenario);return st.copy()

def make(scenario):
    src=R/'models/x500_research'; dst=R/'models/x500_static_crowd';dst.mkdir(exist_ok=True)
    # preserve model links, mass and motor plugins; only disable added lidar noise.
    tree=ET.parse(src/'model.sdf');model=tree.find('model');s=model.find(".//sensor[@name='lidar3d']");noise=s.find('lidar/noise');noise.find('stddev').text='0';
    tree.write(dst/'model.sdf',encoding='utf-8',xml_declaration=True)
    shutil.copy2(src/'model.config',dst/'model.config')
    tree=ET.parse(R/'worlds/direct_mission.sdf');w=tree.find('world')
    assert not any('detachable-joint' in p.get('filename','') for p in tree.iter('plugin'))
    for inc in w.findall('include'):
        if inc.findtext('uri')=='model://x500_research':inc.find('uri').text='model://x500_static_crowd'
    for m in list(w.findall('model')):
        if m.get('name','').startswith('cylinder_'):w.remove(m)
        if m.get('name','').startswith('wall_'):
            pose=list(map(float,m.findtext('pose').split()));pose[2]=1.75;m.find('pose').text=' '.join(map(str,pose))
            for size in m.findall('.//box/size'):
                a=size.text.split();a[2]='3.5';size.text=' '.join(a)
    st,mo=layout(scenario); pts=centers(0,scenario)
    for i,p in enumerate(pts):
        name=f'static_{i}';m=ET.SubElement(w,'model',name=name);ET.SubElement(m,'static').text='true';ET.SubElement(m,'pose').text=f'{p[0]} {p[1]} 1.75 0 0 0';l=ET.SubElement(m,'link',name='link')
        for typ in ['collision','visual']:
            e=ET.SubElement(l,typ,name=typ);c=ET.SubElement(ET.SubElement(e,'geometry'),'cylinder');ET.SubElement(c,'radius').text=str(C['cylinder_radius_m']);ET.SubElement(c,'length').text='3.5'
            if typ=='visual':
                mat=ET.SubElement(e,'material');col='0.15 0.40 0.82 1';ET.SubElement(mat,'ambient').text=col;ET.SubElement(mat,'diffuse').text=col
        sensor=ET.SubElement(l,'sensor',name='contact_sensor',type='contact');ET.SubElement(sensor,'always_on').text='true';ET.SubElement(sensor,'update_rate').text='50';ET.SubElement(sensor,'topic').text=f'/research/crowd/contact/{name}';ET.SubElement(ET.SubElement(sensor,'contact'),'collision').text='collision'
    path=R/'worlds'/f'direct_static_crowd_{scenario}.sdf';tree.write(path,encoding='utf-8',xml_declaration=True);return path
if __name__=='__main__':print(make('crowd'))
