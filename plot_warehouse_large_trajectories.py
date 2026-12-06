"""Recorded trajectories; offline route preview is separate. 3D optional."""
import sys,json,csv
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
root=Path(sys.argv[1]);out=root/'analysis';out.mkdir(exist_ok=True)
g=json.loads((root/'warehouse_geometry.json').read_text());modes=['planner','distance','tightened','full','full_nlp','cov_only','nis_only','aca_no_recovery','aca_no_nlp','aca_dhocbf']
def floor(ax):
    for it in g['items']:
        x,y,w,d=[it[k] for k in ('x','y','width','depth')];ax.add_patch(Rectangle((x-w/2,y-d/2),w,d,alpha=.35));ax.text(x,y,it['name'].replace('_loaded_rack',' rack').replace('_carton_stack',' cartons').replace('_',' '),ha='center',va='center',fontsize=7,rotation=90 if d>w else 0)
    for name in ('home','pickup','place'):
        p=g[name];ax.scatter(*p,marker='s');ax.annotate(name,tuple(p),xytext=(5,5),textcoords='offset points',fontsize=8)
    ax.set(xlim=(-g['room_half_extent_m'][0],g['room_half_extent_m'][0]),ylim=(-g['room_half_extent_m'][1],g['room_half_extent_m'][1]),xlabel='x [m]',ylabel='y [m]',aspect='equal');ax.grid(alpha=.2)
def data(p):
    with p.open() as f:r=list(csv.DictReader(f))
    return np.array([[float(q[k]) for k in ('px','py','pz')] for q in r])
trials=[]
for d in sorted(root.glob('SWHL_*_r*')):
    if '.archived_' in d.name or not (d/'runner.json').exists() or not (d/'mission/flight.csv').exists():continue
    m=json.loads((d/'runner.json').read_text());p=data(d/'mission/flight.csv')
    if len(p) and not m.get('infrastructure_failure',True):trials.append((m,p))
for i,mode in enumerate(modes):
    fig,ax=plt.subplots(figsize=(9,8));floor(ax)
    for m,p in trials:
        if m['mode']!=mode:continue
        ax.plot(p[:,0],p[:,1],label=f"seed {m['seed']}")
        if m['status']!='MISSION_COMPLETED_UNCERTIFIED':ax.scatter(*p[-1,:2],marker='x',s=80)
    ax.set_title(f'A{i} — {mode} | recorded COM trajectory');h,l=ax.get_legend_handles_labels()
    if h:ax.legend()
    fig.tight_layout();fig.savefig(out/f'trajectory_A{i}.png',dpi=160);plt.close(fig)
for seed in sorted({m['seed'] for m,p in trials}):
    fig,ax=plt.subplots(figsize=(10,8));floor(ax)
    for m,p in trials:
        if m['seed']!=seed:continue
        ax.plot(p[:,0],p[:,1],label='A'+str(modes.index(m['mode'])))
        if m['status']!='MISSION_COMPLETED_UNCERTIFIED':ax.scatter(*p[-1,:2],marker='x',s=60)
    ax.legend(ncol=2);ax.set_title(f'All variants — seed {seed}');fig.tight_layout();fig.savefig(out/f'trajectory_seed_{seed}.png',dpi=160);plt.close(fig)
try:
    from mpl_toolkits.mplot3d import Axes3D
    for i,mode in enumerate(modes):
        fig=plt.figure(figsize=(9,7));ax=fig.add_subplot(111,projection='3d')
        for m,p in trials:
            if m['mode']==mode:ax.plot(*p.T,label=f"seed {m['seed']}")
        ax.set(xlabel='x [m]',ylabel='y [m]',zlabel='z [m]',title=f'A{i} — recorded 3D trajectory');h,l=ax.get_legend_handles_labels()
        if h:ax.legend()
        fig.tight_layout();fig.savefig(out/f'trajectory_3D_A{i}.png',dpi=150);plt.close(fig)
except (ImportError,ValueError,AttributeError) as e: print('Optional 3D unavailable; all raw trajectories preserved:',e)
