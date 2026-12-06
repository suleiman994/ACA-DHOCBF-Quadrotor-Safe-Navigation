import sys,csv,json
from pathlib import Path
import numpy as np
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle,Rectangle
ROOT=Path(__file__).resolve().parent;sys.path.insert(0,str(ROOT/'scripts'))
from estimated_scenarios import scene,A,B
root=Path(sys.argv[1]);out=root/'analysis';out.mkdir(exist_ok=True)
for d in root.glob('S*_r*'):
    if '.archived_' in d.name or not (d/'mission/summary.json').exists():continue
    s=json.loads((d/'mission/summary.json').read_text());f=d/'mission/flight.csv';e=d/'mission/estimation.csv'
    if not f.exists():continue
    rows=list(csv.DictReader(f.open()));
    if not rows:continue
    def vals(k):return np.array([float(r[k]) for r in rows])
    fig,ax=plt.subplots(figsize=(8,7));sc=scene(s['scenario'])
    for typ,x,y,a,b in sc['obstacles']:
        ax.add_patch(Circle((x,y),a,alpha=.35) if typ=='circle' else Rectangle((x-a/2,y-b/2),a,b,alpha=.35))
    ax.plot(vals('base_x'),vals('base_y'),label='Ground truth (evaluation)');ax.scatter(*sc['home'],label='Home');ax.scatter([A[0],B[0]],[A[1],B[1]],label='A/B');ax.set_aspect('equal');ax.set_xlim(-5,5);ax.set_ylim(-4.5,4.5);ax.legend();ax.set_xlabel('x [m]');ax.set_ylabel('y [m]');ax.set_title(d.name);fig.tight_layout();fig.savefig(out/(d.name+'_path.png'),dpi=160);plt.close(fig)
    fig,ax=plt.subplots(figsize=(9,4));ax.plot(vals('t'),vals('sampled_clearance_m'));ax.axhline(0,linestyle='--');ax.set_xlabel('t [s]');ax.set_ylabel('Minimum envelope clearance [m]');fig.tight_layout();fig.savefig(out/(d.name+'_clearance.png'),dpi=160);plt.close(fig)
    if e.exists():
        z=list(csv.DictReader(e.open()));
        if z:
            fig,ax=plt.subplots(figsize=(9,4));ax.plot([float(r['t']) for r in z],[float(r['pos_error_m']) for r in z]);ax.axhline(.015,linestyle='--',label='Assumed bound');ax.set_xlabel('t [s]');ax.set_ylabel('Position error [m]');ax.legend();fig.tight_layout();fig.savefig(out/(d.name+'_estimate.png'),dpi=160);plt.close(fig)
