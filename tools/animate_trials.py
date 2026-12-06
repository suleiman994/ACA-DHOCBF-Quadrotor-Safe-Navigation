#!/usr/bin/env python3
"""Generate GIFs from actual logged COM trajectories; no synthetic flight. Requires numpy and Pillow."""
import argparse,csv,io,json,zipfile,re
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw,ImageFont
MODES=['planner','distance','tightened','full','full_nlp','cov_only','nis_only','aca_no_recovery','aca_no_nlp','aca_dhocbf']
ROOT=Path(__file__).resolve().parents[1]; COLORS=['#1769aa','#e07616','#18834c']; FONT=ImageFont.load_default()
def read_trials(path):
    with zipfile.ZipFile(path) as z:
        trials={}
        for name in sorted(z.namelist()):
            if not name.endswith('/mission/flight.csv') or 'archived_' in name:continue
            m=re.search(r'/(?:S0|SWHL)_([a-z_]+)_r(\d+)/mission/flight\.csv$',name)
            if not m:continue
            mode,rep=m.group(1),int(m.group(2))
            if mode not in MODES:continue
            rows=list(csv.DictReader(io.TextIOWrapper(z.open(name))))
            if not rows:continue
            a=np.array([[float(r[k]) for k in ['t','px','py','pz']] for r in rows]); a=a[np.isfinite(a).all(axis=1)]
            if len(a):trials.setdefault(mode,[]).append((41+rep,a,str(json.loads(z.read(name.replace('flight.csv','summary.json'))).get('status','unknown'))))
        return trials

def render(group,g,scenario,mode,out):
    W,H=700,500; L,B=g['room_dimensions_m']; scale=min((W-40)/L,(H-150)/B);ox=W/2;oy=45+(H-150)/2
    def xy(x,y):return (int(ox+x*scale),int(oy-y*scale))
    base=Image.new('RGB',(W,H),'white');d=ImageDraw.Draw(base);d.rectangle([xy(-L/2,B/2),xy(L/2,-B/2)],outline='#475569',width=2)
    for o in g['items']:
        x,y=o['x'],o['y']
        if 'radius' in o:
            r=o['radius'];d.ellipse([xy(x-r,y+r),xy(x+r,y-r)],fill='#bac5ce',outline='#667788')
        else:
            a,b=o['width']/2,o['depth']/2;d.rectangle([xy(x-a,y+b),xy(x+a,y-b)],fill='#bac5ce',outline='#667788')
    for key,label in [('home','H'),('pickup','P'),('place','D')]:
        a,b=xy(*g[key]);d.rectangle((a-4,b-4,a+4,b+4),fill='black');d.text((a+6,b-7),label,fill='black',font=FONT)
    d.text((15,10),f'{scenario} | A{MODES.index(mode)} {mode}',fill='#13283f',font=FONT);d.text((15,25),'Actual COM traces | H: home, P: pickup, D: delivery',fill='#475569',font=FONT)
    end=max(a[-1,0] for _,a,_ in group);start=min(a[0,0] for _,a,_ in group);times=np.linspace(start,end,45)
    traces=[(seed,a,status,[xy(x,y) for x,y in a[:,1:3]]) for seed,a,status in group];frames=[]
    for t in times:
        im=base.copy();dd=ImageDraw.Draw(im);dd.text((15,H-90),f'Simulation time: {t:.1f} s | accelerated top-view playback',font=FONT,fill='black')
        for j,(seed,a,status,pts) in enumerate(traces):
            c=COLORS[j%3];n=int(np.searchsorted(a[:,0],t,side='right'))
            if n>0:
                keep=list(range(0,n,max(1,n//400)))+[n-1]
                if len(keep)>1:dd.line([pts[k] for k in keep],fill=c,width=2)
                x,y=pts[n-1];dd.ellipse((x-4,y-4,x+4,y+4),fill=c,outline='white')
                if t>=a[-1,0] and 'FAIL' in status.upper():dd.line((x-6,y-6,x+6,y+6),fill='black',width=2);dd.line((x-6,y+6,x+6,y-6),fill='black',width=2)
            state='recorded end' if t>=a[-1,0] else 'in progress';dd.text((15,H-68+j*16),f'Seed {seed}: {state}; final: {status}',font=FONT,fill=c)
        frames.append(im.convert('P',palette=Image.Palette.ADAPTIVE,colors=32))
    dest=out/f'{scenario}_A{MODES.index(mode)}_{mode}.gif';frames[0].save(dest,save_all=True,append_images=frames[1:],duration=160,loop=0,optimize=True);return dest

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--s0');p.add_argument('--warehouse');p.add_argument('--tv');p.add_argument('--output',default=str(ROOT/'animations'));a=p.parse_args();out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
    for scenario,archive,geo in [('S0',a.s0,'S0_geometry.json'),('Warehouse_V2',a.warehouse,'Warehouse_V2_geometry.json'),('TV',a.tv,'S0_geometry.json')]:
        if not archive:continue
        g=json.loads((ROOT/'documentation'/geo).read_text());trials=read_trials(archive)
        for mode,group in sorted(trials.items(),key=lambda x:MODES.index(x[0])):print(render(group,g,scenario,mode,out),flush=True)
        print(f'{scenario}: {sum(map(len,trials.values()))} logged runs, {len(trials)} GIFs',flush=True)
if __name__=='__main__':main()
