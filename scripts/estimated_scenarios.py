"""World geometry is available to builder/evaluator only; no obstacle data enters controller."""
import json, xml.etree.ElementTree as ET, shutil, os
from pathlib import Path
import numpy as np
R=Path(__file__).resolve().parents[1]
A=np.array([-2.4,0.]); B=np.array([2.4,0.])
BASE=[[-3.05,-.72],[-3.65,1.15],[-1.35,1.55],[-1.05,-2.55],[.1,2.85],[.15,-2.05],[1.65,1.55],[3.28,.95],[3.25,-1.42],[2.,-2.85],[-.75,.1],[.95,0.],[-3.25,-2.4],[2.5,2.8]]
def circ(x,y,r=.24):return ['circle',x,y,r,0.]
def box(x,y,w,h):return ['box',x,y,w,h]
def scene(name):
    if name=='S0':home=[-3.5,-1.5];obs=[circ(*p) for p in BASE];event='none'
    elif name=='S1':
        home=[-3.6,2.65];obs=[circ(x,y,r) for (x,y),r in zip([[-3.2,1.15],[-3.75,-.85],[-1.45,1.65],[-1.25,-2.65],[.1,2.8],[.1,-2.1],[1.5,1.7],[3.35,1.05],[3.35,-1.65],[2.1,-3.0],[-.65,.05],[1.0,.05],[-3.35,-2.7],[2.6,2.85]],[.20,.3,.32,.22,.35,.27,.20,.28,.32,.24,.38,.30,.18,.23])];event='none'
    elif name=='S2':
        home=[-3.65,-2.8];obs=[box(-.25,.05,.35,2.35),box(1.25,1.75,1.5,.32),box(-1.7,-2.75,1.2,.3),box(3.3,-1.5,.35,1.3),circ(-3.15,-.65,.28),circ(-3.4,1.4,.32),circ(-1.4,1.75,.22),circ(.4,-2.45,.24),circ(1.6,-2.8,.25),circ(3.35,1.25,.24),circ(-.4,3.1,.27),circ(2.65,2.85,.25)];event='none'
    elif name=='S3':
        home=[-3.55,2.85];obs=[box(-.15,.1,.35,2.1),box(1.35,-2.55,1.3,.30),circ(-3.1,.95,.25),circ(-3.2,-1.45,.27),circ(-1.5,-1.55,.28),circ(-1.3,1.8,.26),circ(.1,2.85,.27),circ(1.25,1.55,.3),circ(3.3,.95,.22),circ(3.25,-1.5,.24),circ(-3.15,-3.0,.24),circ(.35,-2.5,.23)];event='unsafe'
    elif name=='S4':
        home=[-3.6,-2.75];obs=[box(.15,.15,.32,2.2),box(2.25,2.25,1.65,.32),circ(-3.15,-.8,.25),circ(-3.2,1.15,.3),circ(-1.5,1.65,.24),circ(-1.2,-2.5,.22),circ(.1,2.8,.30),circ(1.6,-2.45,.26),circ(3.3,.95,.24),circ(3.35,-1.55,.25),circ(1.15,1.65,.24),circ(-3.4,2.9,.22)];event='outage'
    else:raise ValueError(name)
    return dict(name=name,home=home,obstacles=obs,event=event)

def distance(p,obs):
    p=np.asarray(p,float);ret=np.full(p.shape[:-1],np.inf)
    for typ,x,y,a,b in obs:
        q=p-np.array([x,y]);d=np.linalg.norm(q,axis=-1)-a if typ=='circle' else np.linalg.norm(np.maximum(abs(q)-np.array([a,b])/2,0),axis=-1)+np.minimum(np.max(abs(q)-np.array([a,b])/2,axis=-1),0)
        ret=np.minimum(ret,d)
    return ret

def make(name):
    s=scene(name);src=R/'models/x500_research';dst=R/'models/x500_est_ablation';dst.mkdir(exist_ok=True)
    # Overlay official model chain to assign explicit sensor topics without editing PX4.
    official=Path(os.environ.get('PX4_DIR',str(Path.home()/'PX4-Autopilot')))/'Tools/simulation/gz/models'
    if 'X500_OFFICIAL_MODELS' in os.environ:official=Path(os.environ['X500_OFFICIAL_MODELS'])
    for old,new,dependency in [('x500_base','x500_est_base',None),('x500','x500_est_motor',('x500_base','x500_est_base')),('x500_depth','x500_est_depth',('x500','x500_est_motor'))]:
        src2=official/old;dst2=R/'models'/new;dst2.mkdir(exist_ok=True)
        t=ET.parse(src2/'model.sdf')
        if dependency:
            for uri in t.findall('.//include/uri'):
                if uri.text in (dependency[0],'model://'+dependency[0]):uri.text='model://'+dependency[1]
        else:
            for kind,topic,rate in [('imu','/research/est/imu',250),('navsat','/research/est/navsat',25)]:
                sens=t.find(f".//sensor[@type='{kind}']")
                if sens is None:raise RuntimeError('Missing native '+kind+' sensor')
                e=sens.find('topic')
                if e is None:e=ET.SubElement(sens,'topic')
                e.text=topic;sens.find('update_rate').text=str(rate)
        t.write(dst2/'model.sdf',encoding='utf-8',xml_declaration=True);shutil.copy2(src2/'model.config',dst2/'model.config')
    tree=ET.parse(src/'model.sdf');tree.find('.//include/uri').text='model://x500_est_depth';noise=tree.find(".//sensor[@name='lidar3d']/lidar/noise/stddev")
    if noise is not None:noise.text='0.005'
    tree.write(dst/'model.sdf',encoding='utf-8',xml_declaration=True);shutil.copy2(src/'model.config',dst/'model.config')
    tree=ET.parse(R/'worlds/direct_mission.sdf');w=tree.find('world')
    for inc in w.findall('include'):
        if inc.findtext('uri')=='model://x500_research':
            inc.find('uri').text='model://x500_est_ablation';inc.find('pose').text=f'{s["home"][0]} {s["home"][1]} .24 0 0 0'
    for m in list(w.findall('model')):
        if m.get('name','').startswith('cylinder_'):w.remove(m)
        elif m.get('name','').startswith('wall_'):
            pose=m.findtext('pose').split();pose[2]='1.75';m.find('pose').text=' '.join(pose)
            for size in m.findall('.//box/size'):
                a=size.text.split();a[2]='3.5';size.text=' '.join(a)
    for i,(typ,x,y,a,b) in enumerate(s['obstacles']):
        n=f'est_obs_{i}';m=ET.SubElement(w,'model',name=n);ET.SubElement(m,'static').text='true';ET.SubElement(m,'pose').text=f'{x} {y} 1.75 0 0 0';l=ET.SubElement(m,'link',name='link')
        for kind in ('visual','collision'):
            e=ET.SubElement(l,kind,name=kind);g=ET.SubElement(e,'geometry')
            if typ=='circle':z=ET.SubElement(g,'cylinder');ET.SubElement(z,'radius').text=str(a);ET.SubElement(z,'length').text='3.5'
            else:ET.SubElement(ET.SubElement(g,'box'),'size').text=f'{a} {b} 3.5'
            if kind=='visual':mat=ET.SubElement(e,'material');ET.SubElement(mat,'ambient').text='0.15 0.40 0.82 1';ET.SubElement(mat,'diffuse').text='0.15 0.40 0.82 1'
        c=ET.SubElement(l,'sensor',name='contact_sensor',type='contact');ET.SubElement(c,'always_on').text='true';ET.SubElement(c,'update_rate').text='50';ET.SubElement(c,'topic').text=f'/research/est/contact/{n}';ET.SubElement(ET.SubElement(c,'contact'),'collision').text='collision'
    path=R/'worlds'/f'est_ablation_{name}.sdf';tree.write(path,encoding='utf-8',xml_declaration=True);return path
