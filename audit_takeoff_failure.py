#!/usr/bin/env python3
"""Replay exact failed logged estimated state and map using installed project models.
No Gazebo, no ground truth control, no changes to any safety threshold.
"""
import argparse, json, sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'scripts'))
from full_model import Plant,design,b
from estimated_filter import Filter, MAP_RHO1, MAP_RHO2
from estimated_geometry import SurfaceMap
from static_world import CONTROL

class AuditedFilter(Filter):
    def terminal_check(self,x,prev,target,tracks,t,lower):
        c=self.c; r=c['practical_terminal_radius_P']; dp=self.dp; L=self.term['L']; Li=self.Li
        z=b.xi(x,target,self.pl.hover); weighted=float(np.linalg.norm(L@z)); hist=float(np.linalg.norm(prev-target)); ep=c['assumed_position_tube_m']; inter=c['assumed_interstep_position_error_m']; r1=r2=.35
        pad=max(dp+ep+inter+.0013,dp*(1+r1)/(1-r1),(dp*(1+r1+r2+r1*r2)+ep)/((1-r1)*(1-r2)))
        mr1,mr2=MAP_RHO1,MAP_RHO2
        map_pad=max(c['map_error_assumption_m']+(1+mr1+mr2+mr1*mr2)*dp/((1-mr1)*(1-mr2)),dp+c['est_position_bound_m']+ep+c['map_error_assumption_m']+inter)
        margins={'weighted_state':r-c['assumed_full_state_tube_P']-weighted,'history':dp-hist,'contraction':r-(c['terminal_assumed_contraction']*r+c['terminal_assumed_disturbance_P']),'workspace_altitude':float(min(np.min(target[:2]-pad-np.array([-4.35,-3.95])),np.min(np.array([4.35,3.95])-target[:2]-pad),target[2]-pad-lower,c['ceiling_com_z_m']-target[2]-pad)),'motor':float(min(np.min(self.pl.hover-100*np.linalg.norm(self.K@Li,axis=1)*r),np.min(1000-self.pl.hover-100*np.linalg.norm(self.K@Li,axis=1)*r))),'map':float(self.map.distance(target[:2])-.4-map_pad)}
        ok=super().terminal_check(x,prev,target,tracks,t,lower)
        self.audit_checks.append(dict(t=float(t),ok=bool(ok),margins=margins,weighted_state=weighted))
        return ok

def main():
    p=argparse.ArgumentParser();p.add_argument('mission',type=Path);a=p.parse_args();d=json.loads((a.mission/'decision_inputs.jsonl').read_text().splitlines()[-1]);x=np.array(d['x']);prev=np.array(d['prev']);nom=np.array(d['nominal']);tr=np.array(d['tracks']).reshape(-1,13);lower=CONTROL['floor_free_flight_com_z_m'];m=SurfaceMap();m.add(np.load(a.mission/'maps'/f"map_{d['map_version']:05d}.npz")['points']);pl=Plant(d['loaded']);K,P,rho=design(pl);cfg=dict(CONTROL,est_position_bound_m=.015,map_error_assumption_m=.045)
    if len(tr):raise RuntimeError('This audit is for logged surface-map modes only.')
    out=dict(t=d['t'],phase=d['phase'],map_distance_m=float(m.distance(x[:2])),modes={})
    for mode in ('distance','tightened','full','full_nlp'):
        f=AuditedFilter(pl,K,P,rho,cfg,mode);f.map=m;f.audit_checks=[];f.goal=None if d['phase']=='TAKEOFF' else np.array(d['goal'])+pl.com
        path=f.roll(x,nom,d['nominal_direct']); res=f.residuals(path,prev,tr,True,lower=lower)
        result=dict(nominal_min_residual=float(np.min(res)),nominal_admissible=bool(np.min(res)>=-1e-8),terminal_position_radius_m=float(f.dp))
        try:
            ref,di,bk=f.choose(x,prev,nom,d['nominal_direct'],tr,mode,False,lower);result.update(accepted=True,selected=ref.tolist(),backup=bool(bk))
        except RuntimeError as e:result.update(accepted=False,error=str(e))
        result.update(candidate_rejections=f.rejects,recovery_rejections=f.recovery_rejects,diagnostics=f.diagnostics)
        if f.audit_checks:
            result['terminal_checks']=len(f.audit_checks);result['terminal_accepted']=sum(r['ok'] for r in f.audit_checks);result['terminal_failed_condition_counts']={k:int(sum(r['margins'][k]<0 for r in f.audit_checks)) for k in f.audit_checks[0]['margins']};result['best_weighted_state_check']=min(f.audit_checks,key=lambda r:r['weighted_state']);result['best_margin_by_condition']={k:max(r['margins'][k] for r in f.audit_checks) for k in f.audit_checks[0]['margins']}
        out['modes'][mode]=result
        print(mode,'nominal_residual=',result['nominal_min_residual'],'accepted=',result['accepted'],'candidate_rejections=',f.rejects,'recovery_rejections=',f.recovery_rejects,'terminal_failures=',result.get('terminal_failed_condition_counts'),flush=True)
    dest=a.mission/'takeoff_failure_audit.json';dest.write_text(json.dumps(out,indent=2,allow_nan=False));print('Saved',dest)
if __name__=='__main__':main()
