"""Model-based commissioning launch preview, not a hybrid contact certificate.
No scene/map import. Ground constraint is an approximate unilateral contact projection.
"""
import numpy as np
from full_model import b
from static_safety import CrowdFilter

def launch_preview(x,goal,pl,K,controller='PD'):
    y=x.copy();z_ground=y[2];hist=[y.copy()];ref=None;warm=None;di=False
    for k in range(100):
        if k%5==0:
            ref,di,warm=b.nominal(controller,y,goal,np.zeros(3),pl,pl.pars,K,warm)
        u=np.clip(pl.hover-100*K@b.xi(y,ref,pl.hover),0,1000) if di else b.ctrl(y,ref,pl.m,pl.J,pl.Binv)
        for _ in range(20):
            y=pl.step(y,u)
            if y[2]<z_ground:y[2]=z_ground;y[5]=max(0.,y[5])
        hist.append(y.copy())
        if (y[:3]-b.rot(y[6:10])@pl.com)[2]>.40:
            prev=hist[max(0,len(hist)-6)][:3].copy()
            return y,prev,(k+1)*.02
    raise RuntimeError('LAUNCH_PREVIEW_NO_LIFTOFF')

def aged_tracks(tracks,dt):
    # No fictitious future scan: enlarge age and extrapolate from the last observation.
    tr=tracks.copy()
    if len(tr):
        tr[:,:2]+=tr[:,2:4]*(np.minimum(1.2,tr[:,5]+dt)-np.minimum(1.2,tr[:,5]))[:,None]
        tr[:,5]+=dt
    return tr

def launch_check(sf,x,prev,tracks,dt,goal,controller):
    tr=aged_tracks(tracks,dt)
    nom,di,_=b.nominal(controller,x,goal,np.zeros(3),sf.pl,sf.pl.pars,sf.K,None)
    try:
        q=sf.choose(x,prev,nom,di,tr,'robust',False,sf.c['floor_free_flight_com_z_m'])
        return True,dict(horizon_steps=sf.last_horizon,reference=q[0].tolist(),target=sf.target.tolist(),preview_delay_s=dt,track_count=len(tr),unconfirmed_or_moving=int(np.sum(tr[:,6])))
    except RuntimeError as e:
        return False,dict(error=str(e),preview_delay_s=dt,track_count=len(tr),unconfirmed_or_moving=int(np.sum(tr[:,6])),diagnostics=sf.diagnostics[:8])
