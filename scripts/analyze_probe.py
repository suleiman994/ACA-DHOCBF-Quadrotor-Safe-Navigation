import sys,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
root=Path(sys.argv[1]);summary={}
for mode in ('unloaded','loaded'):
    p=root/mode;summary[mode]=json.loads((p/'summary.json').read_text());a=np.genfromtxt(p/'probe.csv',delimiter=',',names=True)
    if not a.size:continue
    for cols,name,y in [(['pz','gz'],'altitude','Altitude [m]'),(['omega0','omega1','omega2','omega3','u0','u1','u2','u3'],'motors','Rotor speed [rad/s]'),(['err_p'],'position_error','One-step position error [m]'),(['err_v'],'velocity_error','One-step velocity error [m/s]'),(['err_R'],'attitude_error','Attitude error [rad]'),(['err_w'],'angular_velocity_error','Angular velocity error [rad/s]'),(['err_motor'],'motor_error','Maximum motor error [rad/s]')]:
        fig,ax=plt.subplots(figsize=(8,4));
        for c in cols:ax.plot(a['t'],a[c],label=c)
        ax.set(xlabel='Simulation time [s]',ylabel=y,title=mode+' | '+name.replace('_',' '));ax.legend();ax.grid(alpha=.3);fig.tight_layout();fig.savefig(p/(name+'.png'),dpi=150);plt.close(fig)
(root/'probe_comparison.json').write_text(json.dumps(summary,indent=2));print('Saved',root/'probe_comparison.json')
