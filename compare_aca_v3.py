#!/usr/bin/env python3
"""Single paired pilot, descriptive comparison only; no statistical claims."""
import csv,json,sys
from pathlib import Path
import numpy as np

def get(root,mode):
    d=Path(root)/f'S0_{mode}_r01'/'mission'
    s=json.loads((d/'summary.json').read_text());r=json.loads((d.parent/'runner.json').read_text())
    rows=list(csv.DictReader((d/'decisions.csv').open()));vals=lambda k:[float(q[k]) for q in rows if q.get(k) not in (None,'')];m=lambda k:min(vals(k),default=None)
    n=s['decisions'];nc=s['completed_decisions'];p=s.get('post_calibration_rmse') or [None]*5
    def ratio(a,b):return a/b if b else None
    b=s.get('aca');return dict(status=s['status'],error=s['error'],seed=r['seed'],infrastructure_failure=r['infrastructure_failure'],duration_s=s['duration_s'],obstacle_clearance_m=s['minimum_obstacle_clearance_m'],overall_clearance_m=s['minimum_sampled_assumed_clearance_m'],sampled_violations=s['sampled_violations'],position_rmse_post_m=p[0],position_max_post_m=s.get('post_calibration_position_max_m'),nis_mean=s.get('nis_mean_post_calibration'),uncertainty_radius_mean_m=b['decision_radius_m']['mean'] if b and b['decision_radius_m'] else (.015 if not b else None),uncertainty_radius_max_m=b['decision_radius_m']['max'] if b and b['decision_radius_m'] else (.015 if not b else None),uncertainty_bound_exceedances=b['sample_exceedances'] if b else s['post_calibration_bound_exceedances'],uncertainty_samples=b['samples'] if b else s['post_calibration_samples'],min_predicted_residual=m('min_predicted_residual'),min_true_distance_psi2=m('true_distance_psi2'),nominal_rejections=s['nominal_rejections'],recovery_rejections=s['recovery_rejections'],filter_rejections=s['filter_rejections'],interventions=s['interventions'],intervention_rate=ratio(s['interventions'],n),backup_cycles=s['backup_cycles'],mean_compute_s=s['mean_compute_s'],max_compute_s=s['max_compute_s'],deadline_miss_rate=ratio(s['deadline_misses'],nc),adaptive=b)

def main():
    old=Path(sys.argv[1]);new=Path(sys.argv[2]);base=get(old,'full_nlp');aca=get(new,'aca_dhocbf');out=new/'analysis';out.mkdir(exist_ok=True)
    result=dict(note='One S0 run per method, same requested seed; not a statistical or formal safety claim. Scope is obstacle tightening only.',fixed_v3=base,aca=aca)
    (out/'ACA_V3_COMPARISON.json').write_text(json.dumps(result,indent=2,allow_nan=False))
    with (out/'ACA_V3_COMPARISON.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['metric','fixed_v3','aca']);w.writerows([k,base[k],aca[k]] for k in base if k!='adaptive')
    print('\n===== FIXED V3 vs ACA-DHOCBF =====')
    for k in ['status','duration_s','obstacle_clearance_m','uncertainty_radius_mean_m','uncertainty_bound_exceedances','uncertainty_samples','min_predicted_residual','nominal_rejections','recovery_rejections','filter_rejections','interventions','backup_cycles','sampled_violations','deadline_miss_rate']:
        print(f'{k:35s} {str(base[k]):24s} {aca[k]}')
    p=new/'S0_aca_dhocbf_r01'/'mission'/'aca_samples.jsonl'
    if p.exists():
        z=list(map(json.loads,p.open()))
        if z:
            import matplotlib;matplotlib.use('Agg');import matplotlib.pyplot as plt
            fig,ax=plt.subplots(figsize=(9,4));t=[q['t'] for q in z];ax.plot(t,[1000*q['radius_m'] for q in z],label='ACA allowance');ax.plot(t,[1000*q['actual_error_m'] for q in z],label='Actual COM position error',alpha=.7);ax.axhline(15,ls='--',label='V3 fixed allowance');ax.set(xlabel='Simulation time (s)',ylabel='Position error / allowance (mm)');ax.grid(alpha=.25);ax.legend();fig.tight_layout();fig.savefig(out/'ACA_allowance.png',dpi=160);plt.close(fig)
if __name__=='__main__':main()
