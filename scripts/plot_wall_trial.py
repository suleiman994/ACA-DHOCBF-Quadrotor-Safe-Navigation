import sys,csv,json
from pathlib import Path
import numpy as np
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle,Circle
from wall_framework import CYL,RAD
r=Path(sys.argv[1]);a=list(csv.DictReader((r/'flight.csv').open()));s=json.loads((r/'summary.json').read_text());label=f"{s['controller']} | {s['mode']} | {s['scenario']} | {s['status']}"
if not a:raise SystemExit(0)
def v(k):return np.array([float(z[k]) for z in a])
t=v('t')-v('t')[0];fig,ax=plt.subplots(figsize=(10,7));ax.add_patch(Rectangle((-.1,-4.425),.2,5.825,color='saddlebrown',alpha=.7))
for o,d in zip(CYL,RAD):ax.add_patch(Circle(o,d,color='gray',alpha=.6));ax.add_patch(Circle(o,d+.4,fill=False,linestyle='--',edgecolor='gray'))
ax.plot(v('base_x'),v('base_y'),label='Drone');ax.plot(v('payload_x'),v('payload_y'),label='Payload');ax.set(xlabel='East [m]',ylabel='North [m]',title=label,aspect='equal',xlim=(-5,5),ylim=(-4.5,4.5));ax.legend();ax.grid();fig.tight_layout();fig.savefig(r/'wall_path.png',dpi=150);plt.close(fig)
for name,cols,y in [('altitude',['base_z','payload_z'],'Altitude [m]'),('motors',['u0','u1','u2','u3'],'Motor speed [rad/s]'),('cover_clearance',['sampled_clearance_m'],'Assumed cover clearance [m]')]:
    fig,ax=plt.subplots(figsize=(10,4))
    for k in cols:ax.plot(t,v(k),label=k)
    ax.set(xlabel='Simulation time [s]',ylabel=y,title=label);ax.legend();ax.grid();fig.tight_layout();fig.savefig(r/(name+'.png'),dpi=140);plt.close(fig)
for fname,fields,scale in [('wall_clearance.csv',['geometry_clearance_m','wall_clearance_m','room_clearance_m'],'linear'),('safety.csv',['actual_psi2_min','predicted_psi2_min'],'linear'),('safety.csv',['V','V_next','terminal_r2','practical_r2'],'log'),('safety.csv',['backup','forced','injected','intervention'],'linear')]:
    f=r/fname
    if not f.exists():continue
    z=list(csv.DictReader(f.open()))
    if not z:continue
    fig,ax=plt.subplots(figsize=(10,4))
    for k in fields:
        x=[float(q['t'])-v('t')[0] for q in z if q.get(k) not in ('',None)];y=[float(q[k]) for q in z if q.get(k) not in ('',None)];ax.plot(x,y,label=k)
    ax.set(xlabel='Simulation time [s]',title=label,yscale=scale);ax.legend();ax.grid();fig.tight_layout();fig.savefig(r/(fields[0]+'.png'),dpi=140);plt.close(fig)
