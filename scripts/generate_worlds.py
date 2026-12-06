from pathlib import Path
import xml.etree.ElementTree as E
import copy
R=Path(__file__).resolve().parents[1]
source=R/'worlds/pickup_cylinders.sdf'
# Fixed payload probe variant only; mission retains actual detachable object.
t=E.parse(R/'models/x500_research/model.sdf');m=t.getroot().find('model');m.set('name','x500_research_loaded')
base=E.parse(source).getroot().find('world');link=copy.deepcopy(base.find("model[@name='payload']/link"));link.set('name','probe_payload_link');pose=E.Element('pose',relative_to='base_link');pose.text='0 0 -0.225 0 0 0';link.insert(0,pose);m.append(link)
j=E.SubElement(m,'joint',name='probe_payload_fixed',type='fixed');E.SubElement(j,'parent').text='base_link';E.SubElement(j,'child').text='probe_payload_link'
d=R/'models/x500_research_loaded';d.mkdir(exist_ok=True);E.indent(t,space='  ');t.write(d/'model.sdf',encoding='utf-8',xml_declaration=True)
(d/'model.config').write_text('<?xml version="1.0"?><model><name>x500_research_loaded</name><version>1.0</version><sdf version="1.9">model.sdf</sdf></model>')
for mode in ('unloaded','loaded','mission'):
    t=E.parse(source);w=t.getroot().find('world');w.set('name','research_pickup');w.find('physics/max_step_size').text='0.001'
    drone=w.find("include[name='x500_research']")
    bridge=E.Element('plugin',filename='libx500_full_bridge.so',name='x500::FullBridge');drone.insert(0,bridge)
    if mode!='mission':
        drone.remove(drone.find('plugin[@name="gz::sim::systems::DetachableJoint"]'))
        drone.find('pose').text='-3.5 -1.5 1.5 0 0 0'
        w.remove(w.find("model[@name='payload']"))
        if mode=='loaded':drone.find('uri').text='model://x500_research_loaded'
    E.indent(t,space='  ');t.write(R/'worlds'/f'direct_{mode}.sdf',encoding='utf-8',xml_declaration=True)
