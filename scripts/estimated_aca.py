"""ACA-DHOCBF pilot: covariance/innovation-based position allowance.
Only obstacle barrier and obstacle terminal screening change from V3.
No certified predictive tube, no mission-level probability guarantee.
"""
from dataclasses import dataclass, replace
import numpy as np
from scipy.stats import chi2
from estimated_filter import Filter, MAP_RHO1, MAP_RHO2
from static_safety import CrowdFilter

RISK = .01                 # pointwise nominal confidence level, not mission risk
WINDOW = 25                # most recent post-calibration NavSat innovations
ATTITUDE_BOUND_RAD = .01   # assumed COM lever-arm rotation error bound
QUANTILE = float(chi2.ppf(1-RISK, 3))

@dataclass(frozen=True)
class Allowance:
    radius: float
    beta: float
    anis: float
    sigma_max: float
    n: int
    lever: float

    def as_dict(self):
        return dict(radius_m=self.radius, beta=self.beta, anis=self.anis,
                    sigma_max_m=self.sigma_max, nis_count=self.n,
                    com_lever_allowance_m=self.lever)

ACA_MODES = ("cov_only", "nis_only", "aca_no_recovery", "aca_no_nlp", "aca_dhocbf")

def position_allowance(P, nis, com, mode="aca_dhocbf"):
    """No ground truth, no upper clipping, no re-use of startup NIS."""
    P = np.asarray(P, dtype=float)
    if P.shape != (9,9) or not np.isfinite(P).all():
        raise ValueError('ACA: invalid covariance')
    eig = np.linalg.eigvalsh((P[:3,:3]+P[:3,:3].T)/2)
    if eig[0] < -1e-12 or eig[-1] <= 0:
        raise ValueError('ACA: invalid position covariance spectrum')
    z = np.asarray(nis[-WINDOW:], dtype=float)
    if not np.isfinite(z).all() or (z < 0).any():
        raise ValueError('ACA: invalid NIS')
    anis = float(z.mean()) if len(z) else 6.
    beta = float(np.sqrt(max(1., anis/6.)))
    sigma = float(np.sqrt(eig[-1]))
    lever = float(2*np.linalg.norm(com)*np.sin(ATTITUDE_BOUND_RAD/2))
    a = Allowance(beta*np.sqrt(QUANTILE)*sigma+lever,beta,anis,sigma,len(z),lever)
    if mode == 'cov_only':
        return replace(a, radius=np.sqrt(QUANTILE)*sigma+lever, beta=1.)
    if mode == 'nis_only':
        return replace(a, radius=.015*beta, lever=0.)
    if mode not in ACA_MODES: raise ValueError('Unknown ACA mode: '+mode)
    return a

def map_residuals(surface, path, prev, e0, eh, ep, em, inter):
    r1,r2=MAP_RHO1,MAP_RHO2
    h=surface.distance(np.vstack([prev[:2],path[:,:2]]))-.4-em
    res=[h[1]-e0,h[1]-r1*h[0]-e0-r1*eh,
         h[-1]-(r1+r2)*h[1]+r1*r2*h[0]-ep-(r1+r2)*e0-r1*r2*eh]
    d=np.linalg.norm(np.diff(path[:,:2],axis=0),axis=1)
    mid=(path[1:,:2]+path[:-1,:2])/2
    chord=surface.distance(mid)-.4-em-ep-d/2-inter-.0013
    return np.r_[res,h[1]-e0,h[2:]-ep,chord]

class ACAFilter(Filter):
    def __init__(self, pl, K, P, rho, cfg, mode="aca_dhocbf"):
        # Inherit EXACTLY the V3 full_nlp selection, optimization and backup logic.
        if mode not in ACA_MODES: raise ValueError(mode)
        super().__init__(pl,K,P,rho,cfg,{'aca_no_recovery':'tightened','aca_no_nlp':'full'}.get(mode,'full_nlp'))
        self.aca_mode=mode
        self.allowances=None
    def set_allowances(self, current, previous):
        # Frozen per safety decision; do not update during a solver evaluation.
        future=max(current.radius,previous.radius)+self.c['assumed_position_tube_m']
        self.allowances=(current.radius,previous.radius,future)
        return dict(current=current.as_dict(),previous=previous.as_dict(),future_m=future)
    def residuals(self,path,prev,tracks,robust,t0=0.,lower=None):
        if self.allowances is None:raise RuntimeError('ACA: missing decision uncertainty')
        c=self.c;lower=c['floor_free_flight_com_z_m'] if lower is None else lower
        cur,his,ep=self.allowances
        e0=ep if t0>=.1-1e-8 else cur
        eh=ep if t0>=.2-1e-8 else (cur if t0>=.1-1e-8 else his)
        # For a matched pilot, retain V3 workspace/altitude checks unchanged.
        v=CrowdFilter.residuals(self,path,prev,np.empty((0,13)),True,t0,lower)
        v=v-c['est_position_bound_m']*(1+MAP_RHO1)*(1+MAP_RHO2)
        return np.r_[v,map_residuals(self.map,path,prev,e0,eh,ep,c['map_error_assumption_m'],c['assumed_interstep_position_error_m'])]
    def terminal_check(self,x,prev,target,tracks,t,lower):
        if not CrowdFilter.terminal_check(self,x,prev,target,np.empty((0,13)),t,lower):return False
        if self.allowances is None:raise RuntimeError('ACA: missing decision uncertainty')
        c=self.c;ep=self.allowances[2]+c['map_error_assumption_m'];r1,r2=MAP_RHO1,MAP_RHO2
        h=float(self.map.distance(target[:2])-.4)
        padding=c['map_error_assumption_m']+(1+r1)*(1+r2)*self.dp/((1-r1)*(1-r2))
        return bool(h>=max(padding,self.dp+ep+c['assumed_interstep_position_error_m']))
