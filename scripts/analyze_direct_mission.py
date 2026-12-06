import sys,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
r=Path(sys.argv[1]);a=np.atleast_1d(np.genfromtxt(r/'flight.csv',delimiter=',',names=True,dtype=None,encoding='utf-8'));s=json.loads((r/'summary.json').read_text());label=s['controller']+' + Visibility Graph + Dijkstra (direct motors)'
if not len(a):raise SystemExit('No recorded samples')
t=a['t']-a['t'][0]
fig,ax=plt.subplots(figsize=(9,6));ax.plot(a['base_x'],a['base_y'],label='X500 base');ax.plot(a['payload_x'],a['payload_y'],label='Payload');scene=json.loads((Path(__file__).resolve().parents[1]/'reference/cylinder_scene.json').read_text())
for o in scene['obstacles']:
    ax.add_patch(plt.Circle((o['x'],o['y']),o['radius'],fill=True,alpha=.3));ax.add_patch(plt.Circle((o['x'],o['y']),o['radius']+.4,fill=False,linestyle='--'))
for k in ('home','pickup','place'):
    x,y=scene[k];ax.scatter(x,y,marker='x');ax.annotate(k,(x,y))
ax.set(xlabel='East [m]',ylabel='North [m]',title=label,aspect='equal');ax.legend();ax.grid();fig.tight_layout();fig.savefig(r/'path.png',dpi=150);plt.close(fig)
for name,cols,y in [('altitude',['base_z','payload_z'],'Altitude [m]'),('clearance',['sampled_clearance_m'],'Sampled assumed clearance [m]'),('motors',['omega0','omega1','omega2','omega3','u0','u1','u2','u3'],'Motor speed [rad/s]'),('prediction_position',['err_p'],'One-step error [m]')]:
    fig,ax=plt.subplots(figsize=(9,4))
    for c in cols:ax.plot(t,a[c],label=c)
    ax.set(xlabel='Simulation time [s]',ylabel=y,title=label);ax.legend(ncol=2);ax.grid();fig.tight_layout();fig.savefig(r/(name+'.png'),dpi=150);plt.close(fig)
print('Saved figures:',r)
