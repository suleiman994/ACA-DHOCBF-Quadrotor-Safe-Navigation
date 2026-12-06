"""Scenario-only import overlay. Original source files remain untouched.
Each exact replacement is required; unknown source revisions fail closed.
"""
import importlib.abc,importlib.util,sys,hashlib,json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
HOME=(-6.5,4.2); PICKUP=(-5.8,-3.9); PLACE=(6.4,3.8)
HALF=(8.,6.); DX=3.075; DY=1.575
# Existing wall-to-workspace offsets preserved. These are environment parameters.
PAIRS={
 'estimated_geometry': [
 ('[-4.20,-3.80]','[-7.275,-5.375]'),('[4.20,3.80]','[7.275,5.375]'),
 ('abs(p[:,0])<4.83','abs(p[:,0])<7.905'),('abs(p[:,1])<4.33','abs(p[:,1])<5.905'),
 ('([-2.4,0.],[2.4,0.])',f'({list(PICKUP)},{list(PLACE)})')],
 'estimated_mission': [
 ('[-4.925,-4.425]','[-8.,-6.]'),('[4.925,4.425]','[8.,6.]'),
 ('abs(p[:2])>4.4','abs(p[:2])>np.array([7.475,5.975])'),
 ('[-4.35,-3.95]','[-7.425,-5.525]'),('[4.35,3.95]','[7.425,5.525]')],
 'estimated_filter': [
 ('[-4.30,-3.90,','[-7.375,-5.475,'),('[4.30,3.90,','[7.375,5.475,')],
 'static_safety': [
 ('[-4.35,-3.95]','[-7.425,-5.525]'),('[4.35,3.95]','[7.425,5.525]'),
 ('[-4.30,-3.90,','[-7.375,-5.475,'),('[4.30,3.90,','[7.375,5.475,')],
 'estimated_scenarios': [('A=np.array([-2.4,0.]); B=np.array([2.4,0.])',f'A=np.array({list(PICKUP)}); B=np.array({list(PLACE)})')],
}
COUNTS={'estimated_geometry':[1,1,1,1,1],'estimated_mission':[1,1,1,1,1], 'estimated_filter':[1,1], 'static_safety':[2,2,1,1], 'estimated_scenarios':[1]}
def transformed(name,raw):
    for (old,new),n in zip(PAIRS[name],COUNTS[name]):
        if raw.count(old)!=n:raise RuntimeError(f'Unexpected baseline {name}: {old!r}, expected {n}, found {raw.count(old)}')
        raw=raw.replace(old,new)
    compile(raw,name+'.py','exec');return raw
class Loader(importlib.abc.Loader):
    def __init__(self,name,path):self.name=name;self.path=path
    def create_module(self,spec):return None
    def exec_module(self,module):exec(compile(transformed(self.name,self.path.read_text()),str(self.path),'exec'),module.__dict__)
class Finder(importlib.abc.MetaPathFinder):
    def find_spec(self,fullname,path=None,target=None):
        if fullname not in PAIRS:return None
        p=ROOT/'scripts'/f'{fullname}.py';return importlib.util.spec_from_file_location(fullname,p,loader=Loader(fullname,p))
def install():
    if any(isinstance(f,Finder) for f in sys.meta_path):return
    bad=set(PAIRS)&set(sys.modules)
    if bad:raise RuntimeError('Install large-world scope before importing '+str(bad))
    sys.meta_path.insert(0,Finder())
def audit():
    manifest=json.loads((ROOT/'WAREHOUSE_LARGE_BASELINE_MANIFEST.json').read_text());ret={}
    for name in PAIRS:
        rel=f'scripts/{name}.py';p=ROOT/rel;data=p.read_bytes();h=hashlib.sha256(data).hexdigest()
        if h!=manifest[rel]:raise RuntimeError('Baseline source mismatch: '+rel)
        new=transformed(name,data.decode());ret[rel]={'original_sha256':h,'effective_sha256':hashlib.sha256(new.encode()).hexdigest(),'replacements':PAIRS[name]}
    return ret
