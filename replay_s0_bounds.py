#!/usr/bin/env python3
"""Offline same-trajectory four-way allowance ablation; no new flight."""
import csv,json,sys
from pathlib import Path
import numpy as np
from scipy.stats import chi2
p=Path(sys.argv[1]);samples=[json.loads(l) for l in (p/'aca_samples.jsonl').open()];dec=[json.loads(l)['aca']['current'] for l in (p/'decision_inputs.jsonl').open()];q=float(chi2.ppf(.99,3))
def radius(z,mode):
    b=np.sqrt(max(1,z['anis']/6));r=np.sqrt(q)*z['sigma_max_m'];c=z['com_lever_allowance_m'];return {'fixed':.015,'cov_only':r+c,'nis_only':.015*b,'aca':b*r+c}[mode]
rows=[]
for mode in ['fixed','cov_only','nis_only','aca']:
    r=np.array([radius(z,mode) for z in samples]);d=np.array([radius(z,mode) for z in dec]);e=np.array([z['actual_error_m'] for z in samples]);rows.append(dict(mode=mode,samples=len(r),decisions=len(d),mean_decision_radius_mm=1000*d.mean(),max_sample_radius_mm=1000*r.max(),exceedances=int(np.sum(e>r)),coverage=float(np.mean(e<=r))))
with open(sys.argv[2],'w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
print(*rows,sep='\n')
