import sys,csv,json
from pathlib import Path
import numpy as np
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
r=Path(sys.argv[1]);a=list(csv.DictReader((r/'flight.csv').open()));s=json.loads((r/'summary.json').read_text());label=f"{s['controller']} | {s['mode']} | {s['scenario']} | {s['status']}"
if not a:raise SystemExit(0)
def v(k):return np.array([float(z[k]) for z in a])
t=v('t')-v('t')[0];fig,ax=plt.subplots(figsize=(10,7));o=list(csv.DictReader((r/'obstacle_truth.csv').open()))
for i in sorted({int(q['id']) for q in o}):
    zz=[q for q in o if int(q['id'])==i];xx=np.array([[float(q['x']),float(q['y'])] for q in zz]);col='tab:blue' if i<10 else 'tab:red';ax.add_patch(plt.Circle(xx[0],.24,color=col,alpha=.6));ax.plot(xx[:,0],xx[:,1],color=col,alpha=.5,linestyle='--')
ax.plot(v('base_x'),v('base_y'),label='Drone',color='black');ax.plot(v('payload_x'),v('payload_y'),label='Payload',color='tab:green');ax.set(xlabel='East [m]',ylabel='North [m]',title=label,aspect='equal',xlim=(-5,5),ylim=(-4.5,4.5));ax.legend();ax.grid();fig.tight_layout();fig.savefig(r/'crowd_path.png',dpi=150);plt.close(fig)
for name,cols,y in [('altitude',['base_z','payload_z'],'Altitude [m]'),('motors',['u0','u1','u2','u3'],'Motor speed [rad/s]'),('clearance',['sampled_clearance_m'],'Sampled envelope clearance [m]')]:
    fig,ax=plt.subplots(figsize=(10,4))
    for k in cols:ax.plot(t,v(k),label=k)
    ax.set(xlabel='Simulation time [s]',ylabel=y,title=label);ax.legend();ax.grid();fig.tight_layout();fig.savefig(r/(name+'.png'),dpi=140);plt.close(fig)
for fname,fields,scale in [('crowd_clearance.csv',['cylinder_clearance_m','room_clearance_m','ceiling_clearance_m'],'linear'),('safety.csv',['actual_psi2_min','predicted_min_residual'],'linear'),('safety.csv',['V','V_next','practical_r2'],'log'),('safety.csv',['backup','forced','injected','intervention'],'linear')]:
    f=r/fname
    if not f.exists():continue
    z=list(csv.DictReader(f.open()))
    if not z:continue
    fig,ax=plt.subplots(figsize=(10,4))
    for k in fields:
        x=[float(q['t'])-v('t')[0] for q in z if q.get(k) not in ('',None)];y=[float(q[k]) for q in z if q.get(k) not in ('',None)];ax.plot(x,y,label=k)
    ax.set(xlabel='Simulation time [s]',title=label,yscale=scale);ax.legend();ax.grid();fig.tight_layout();fig.savefig(r/(fields[0]+'.png'),dpi=140);plt.close(fig)
