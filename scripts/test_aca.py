"""Offline tests for ACA, optionally replay recorded V3 decisions (no Gazebo)."""
import sys,csv,json,bisect
from pathlib import Path
import numpy as np
from estimated_aca import ACAFilter,Allowance,position_allowance, map_residuals
from estimated_filter import Filter
from estimated_geometry import SurfaceMap
from full_model import Plant,design
from static_world import CONTROL
C=dict(CONTROL,est_position_bound_m=.015,map_error_assumption_m=.045)

def main():
    p=Plant();K,P,r=design(p);a=ACAFilter(p,K,P,r,C);f=Filter(p,K,P,r,C,'full_nlp');m=SurfaceMap();m.add([[1,0],[1,1]]);a.map=f.map=m
    fixed=Allowance(.015,1.,6.,0.,25,0.);a.set_allowances(fixed,fixed)
    x=p.init([0,0,1.]);path=f.roll(x,np.zeros(3),False);tracks=np.empty((0,13));prev=x[:3]
    for t in (0.,.1,.2,1.2,6.):np.testing.assert_allclose(a.residuals(path,prev,tracks,True,t),f.residuals(path,prev,tracks,True,t),atol=1e-12)
    small=position_allowance(np.eye(9)*.003**2,[6.]*25,p.com);large=position_allowance(np.eye(9)*.003**2,[24.]*25,p.com)
    assert large.beta==2 and small.beta==1 and large.radius>small.radius
    assert position_allowance(np.eye(9)*.006**2,[6.]*25,p.com).radius>small.radius
    a.set_allowances(small,small);rs=a.residuals(path,prev,tracks,True);a.set_allowances(large,large);rl=a.residuals(path,prev,tracks,True);assert np.all(rl<=rs+1e-12)
    print('PASS: fixed-limit equivalence, covariance scaling, NIS inflation, tightening monotonicity')
    if len(sys.argv)<2:return
    d=Path(sys.argv[1]);cal=json.loads((d/'startup_calibration.json').read_text())['t'];nav=[(q['t'],q['nis']) for q in map(json.loads,(d/'raw_sensor_trace.jsonl').open()) if q['type']=='nav' and q['t']>cal+1e-8 and q['nis'] is not None];nt=[t for t,_ in nav];nv=[v for _,v in nav];est=list(csv.DictReader((d/'estimation.csv').open()));et=np.array([float(q['t']) for q in est]);
    def at(t,pl):
        i=int(np.argmin(abs(et-t)));assert abs(et[i]-t)<.011
        row=est[i];j=bisect.bisect_right(nt,et[i]+1e-8)
        # The V3 isotropic, axis-separable KF has diagonal position covariance.
        sig=np.array([float(row[k]) for k in ['sigma_px','sigma_py','sigma_pz']]);cov=np.diag(np.r_[sig**2,np.ones(6)]);return position_allowance(cov,nv[max(0,j-25):j],pl.com)
    models={};maps={};records=[];recovery=[]
    for i,q in enumerate(map(json.loads,(d/'decision_inputs.jsonl').open())):
        ld=bool(q['loaded']);
        if ld not in models:
            pl=Plant(ld);K,P,rho=design(pl);models[ld]=(pl,Filter(pl,K,P,rho,C,'full_nlp'),ACAFilter(pl,K,P,rho,C))
        pl,f,a=models[ld];v=q['map_version'];
        if v not in maps:
            m=SurfaceMap();m.add(np.load(d/'maps'/f'map_{v:05d}.npz')['points']);maps[v]=m
        f.map=a.map=maps[v];cur=at(q['t'],pl);his=at(q['t']-.1,pl) if q['history_valid'] else cur;a.set_allowances(cur,his)
        x=np.array(q['x']);prev=np.array(q['prev']);nom=np.array(q['nominal']);di=q['nominal_direct'];path=f.roll(x,nom,di);rf=float(min(f.residuals(path,prev,tracks,True)));ra=float(min(a.residuals(path,prev,tracks,True)));records.append((cur.radius,rf,ra))
        if i%50==0:
            a.goal=None # isolate direct screening and recovery, no NLP in this replay
            try:a.choose(x,prev,nom,di,tracks,'full_nlp',False,C['floor_free_flight_com_z_m']);recovery.append(True)
            except RuntimeError:recovery.append(False)
    z=np.array(records);print(json.dumps(dict(recorded_decisions=len(z),radius_min_m=float(z[:,0].min()),radius_mean_m=float(z[:,0].mean()),radius_max_m=float(z[:,0].max()),fraction_below_fixed=float(np.mean(z[:,0]<.015)),fixed_nominal_pass=int(np.sum(z[:,1]>=-1e-8)),aca_nominal_pass=int(np.sum(z[:,2]>=-1e-8)),replayed_recovery_pass=sum(recovery),replayed_recovery_checks=len(recovery)),indent=2))
if __name__=='__main__':main()
