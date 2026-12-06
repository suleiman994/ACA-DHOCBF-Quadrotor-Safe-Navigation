import zipfile,json,numpy as np,pandas as pd, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from pathlib import Path
import sys
z=zipfile.ZipFile(sys.argv[1] if len(sys.argv)>1 else '/mnt/data/warehouse_joined.zip'); root='runs/ACA_WAREHOUSE_LARGE_V2_ABLATION/'; out=Path(__file__).parent
modes=['planner','distance','tightened','full','full_nlp','cov_only','nis_only','aca_no_recovery','aca_no_nlp','aca_dhocbf']; nav=['FLY_TO_PICKUP','FLY_TO_PLACE_LOADED','RETURN_HOME']; G=json.load(z.open(root+'warehouse_geometry.json')); F={}; D={}; A={}; rows=[]; phases=[]; replay=[]; comparisons=[]; eventrows=[]
def rms(a):return np.sqrt(np.mean(np.asarray(a)**2))
def path(f):return np.linalg.norm(np.diff(f[['px','py','pz']].to_numpy(),axis=0),axis=1).sum()
for i,m in enumerate(modes):
 for rep in range(1,4):
  id=f'A{i}';seed=41+rep;p=root+f'SWHL_{m}_r{rep:02d}/mission/';s=json.load(z.open(p+'summary.json')); f=pd.read_csv(z.open(p+'flight.csv'));d=pd.read_csv(z.open(p+'decisions.csv'));e=pd.read_csv(z.open(p+'estimation.csv'));e=e[e.t>s['startup_calibration']['t']+1e-8]; F[id,seed]=f;D[id,seed]=d; a=None; rad=np.nan;tight=np.nan; rb=np.full(len(e),np.nan); err=e.pos_error_m.to_numpy(); navi=d.phase.isin(nav); ss=s.get('aca',{}); u=f[['u0','u1','u2','u3']].to_numpy(); post=e.phase.isin(nav)
  if i>=5:
   a=pd.read_json(z.open(p+'aca_samples.jsonl'),lines=True);A[id,seed]=a;rb=a.radius_m.to_numpy();err=a.actual_error_m.to_numpy();rad=ss['decision_radius_m']['mean']*1000
   records=[json.loads(line) for line in z.open(p+'decision_inputs.jsonl')]; rec=[r for r in records if 'aca' in r]; tightarr=np.array([r['aca']['future_m']+.30*r['aca']['current']['radius_m']+.0225*r['aca']['previous']['radius_m'] for r in rec]);tight=tightarr.mean()*1000
   if i==9:
    for r in rec:
     c=r['aca']; x=c['nominal_fixed_residual']; y=c['nominal_aca_residual'];
     if x is not None and y is not None: comparisons.append(dict(seed=seed,t=r['t'],phase=r['phase'],fixed=x,aca=y,delta=y-x,tightening_mm=1000*(c['future_m']+.30*c['current']['radius_m']+.0225*c['previous']['radius_m'])))
    for scope,mask in [('all',np.ones(len(a),bool)),('navigation',a.phase.isin(nav)),('loaded',a.phase.eq('FLY_TO_PLACE_LOADED'))]:
     aa=a[mask]; rr=np.sqrt(11.34486673)*aa.sigma_max_m
     for name,b in [('Fixed',np.full(len(aa),.015)),('Covariance',rr+aa.com_lever_allowance_m),('NIS',.015*aa.beta),('ACA',aa.radius_m)]:
      ex=aa.actual_error_m-np.asarray(b);replay.append(dict(seed=seed,scope=scope,method=name,n=len(aa),exceed=int((ex>0).sum()),coverage=100*(ex<=0).mean(),mean_bound_mm=1000*np.mean(b),max_exceed_mm=1000*max(0,ex.max())))
  elif i>=2: rb=np.full(len(e),.015);rad=15.;tight=44.8375
  covered=np.isfinite(rb); exceed=int(np.sum(err[covered]>rb[covered])) if covered.any() else np.nan
  rows.append(dict(id=id,mode=m,seed=seed,success=int(s['status'].startswith('MISSION_COMPLETED')),status=s['status'],error=s['error'],last_phase=s['last_phase'],duration_s=s['duration_s'],obstacle_clearance_m=s['minimum_obstacle_clearance_m'],overall_clearance_m=s['minimum_sampled_assumed_clearance_m'],sampled_violations=s['sampled_violations'],physical_contacts=s['physical_collision_count'],contact_messages=s['physical_contact_message_count'],decisions=s['decisions'],completed_decisions=len(d),path_m=path(f),path_xy_m=np.linalg.norm(np.diff(f[['px','py']].to_numpy(),axis=0),axis=1).sum(),post_pos_rmse_mm=1000*s['post_calibration_rmse'][0],post_pos_max_mm=1000*s['post_calibration_position_max_m'],post_vel_rmse=s['post_calibration_rmse'][1],post_att_rmse_deg=np.degrees(s['post_calibration_rmse'][2]),nav_pos_rmse_mm=1000*rms(e.loc[post,'pos_error_m']),nis=s['nis_mean_post_calibration'],radius_mean_mm=rad,tightening_mm=tight,bound_samples=int(covered.sum()) if covered.any() else np.nan,bound_exceedances=exceed,coverage=100*(1-exceed/covered.sum()) if covered.any() else np.nan,sample_radius_mean_mm=1000*np.nanmean(rb) if covered.any() else np.nan,sample_radius_max_mm=1000*np.nanmax(rb) if covered.any() else np.nan,exceed_max_mm=1000*max(0,np.max(err[covered]-rb[covered])) if covered.any() else np.nan,beta=ss.get('mean_beta',np.nan),min_predicted_residual=d.min_predicted_residual.min(),min_true_distance_psi2=d.true_distance_psi2.min(),min_alt_psi=d.true_altitude_psi2_min.min(),min_ws_psi=d.true_workspace_psi2_min.min(),negative_true_obs=int((d.true_distance_psi2<0).sum()),negative_pred=int((d.min_predicted_residual<0).sum()),nominal_rejections=s['nominal_rejections'],filter_failures=int(s['status']=='FAIL'),interventions=s['interventions'],intervention_rate=100*s['interventions']/s['decisions'],nav_interventions=int(d.loc[navi,'intervention'].sum()),recovery_rejections=s['recovery_rejections'],nav_recovery_rejections=int(d.loc[navi,'recovery_rejections'].sum()),recorded_recovery_rejections=int(d.recovery_rejections.sum()),candidate_rejections=int(d.candidate_rejections.sum()),backup_cycles=s['backup_cycles'],rec_horizon_s=.1*d.recovery_horizon.mean(),nlp_attempts=s['nlp_attempts'],nlp_accepted=s['nlp_accepted'],nlp_solver_successes=s['nlp_successes'],mean_compute_ms=1000*s['mean_compute_s'],p95_ms=1000*s['p95_compute_s'],max_ms=1000*s['max_compute_s'],deadline_misses=s['deadline_misses'],deadline_miss_rate=100*s['deadline_misses']/s['decisions'],motor_dev=s['motor_deviation_integral'],motor_variation=np.sum(np.diff(u,axis=0)**2),pred_error_max_mm=1000*d.prediction_pos_error_m.max(),pred_exceedances=int((d.prediction_pos_error_m>.025).sum()),no_route=int(d.planner_status.eq('NO_ROUTE').sum())))
  for ph,ff in f.groupby('phase',sort=False):
   dd=d[d.phase==ph];ee=e[e.phase==ph];phases.append(dict(id=id,seed=seed,phase=ph,duration_s=ff.t.max()-ff.t.min(),path_m=path(ff),min_sampled_clearance_m=ff.sampled_clearance_m.min(),pos_rmse_mm=1000*rms(ee.pos_error_m),interventions=dd.intervention.sum(),recovery_rejections=dd.recovery_rejections.sum(),min_predicted_residual=dd.min_predicted_residual.min(),min_true_distance_psi2=dd.true_distance_psi2.min(),no_route=dd.planner_status.eq('NO_ROUTE').sum()))
  for ev in s['events']:eventrows.append(dict(id=id,seed=seed,phase=ev['phase'],t=ev['t'],base=ev['base'],payload=ev['payload'],joint=ev['joint']))
T=pd.DataFrame(rows);P=pd.DataFrame(phases);R=pd.DataFrame(replay);C=pd.DataFrame(comparisons);E=pd.DataFrame(eventrows);T.to_csv(out/'all_trial_metrics.csv',index=False);P.to_csv(out/'phase_metrics.csv',index=False);R.to_csv(out/'uncertainty_replay.csv',index=False);C.to_csv(out/'same_state_residuals.csv',index=False);E.to_csv(out/'mission_events.csv',index=False)
M=T.groupby('id').mean(numeric_only=True);M.to_csv(out/'mean_metrics.csv');T.groupby('id')[T.select_dtypes('number').columns].agg(['mean','std','min','max']).to_csv(out/'aggregate_metrics.csv'); S0=pd.read_csv(out/'S0_reference_metrics.csv'); S0['radius_mean_mm']=1000*S0.radius_mean_m;S0['coverage']=100*S0.coverage if S0.coverage.max()<=1.001 else S0.coverage;S0['intervention_rate']=100*S0.intervention_rate if S0.intervention_rate.max()<1 else S0.intervention_rate;S0['deadline_miss_rate']=100*S0.deadline_miss_rate if S0.deadline_miss_rate.max()<1 else S0.deadline_miss_rate; common=['success','duration_s','obstacle_clearance_m','path_m','coverage','radius_mean_mm','tightening_mm','mean_compute_ms','deadline_miss_rate','post_pos_rmse_mm','recovery_rejections'];pd.concat({'S0':S0.groupby('id')[common].mean(),'SWHL':M[common]}).to_csv(out/'generalization.csv')
def save(fig,name):fig.tight_layout();fig.savefig(out/name,dpi=160,bbox_inches='tight');plt.close(fig)
def base(ax):
 for o in G['items']:ax.add_patch(Rectangle((o['x']-o['width']/2,o['y']-o['depth']/2),o['width'],o['depth'],facecolor='#bcbcbc',edgecolor='#666666',alpha=.7))
 for k,marker in [('home','s'),('pickup','^'),('place','D')]:ax.scatter(*G[k],marker=marker,s=35,label=k,zorder=5)
 ax.set(xlim=(-8,8),ylim=(-6,6),aspect='equal',xlabel='x (m)',ylabel='y (m)');ax.grid(alpha=.2)
fig,axs=plt.subplots(2,5,figsize=(23,9));
for i,ax in enumerate(axs.flat):
 id=f'A{i}';base(ax)
 for seed in [42,43,44]:
  f=F[id,seed];ax.plot(f.px,f.py,label=str(seed),lw=1.1)
 ax.set_title(id+' '+modes[i]);ax.legend(fontsize=6,ncol=2)
save(fig,'all_30_trajectories.png')
for i in range(10):
 id=f'A{i}';fig,ax=plt.subplots(figsize=(8,6));base(ax)
 for seed in [42,43,44]:
  f=F[id,seed];ax.plot(f.px,f.py,label=f'Seed {seed}');
  if not T[(T.id==id)&(T.seed==seed)].success.iloc[0]:ax.scatter(f.px.iloc[-1],f.py.iloc[-1],marker='x',s=100)
 ax.legend(ncol=2);ax.set_title(id+' '+modes[i]);save(fig,f'trajectory_{id}.png')
 fig=plt.figure(figsize=(9,7));ax=fig.add_subplot(111,projection='3d')
 for seed in [42,43,44]:
  f=F[id,seed];ax.plot(f.px,f.py,f.pz,label=f'Seed {seed}')
 ax.set(xlabel='x (m)',ylabel='y (m)',zlabel='z (m)',title=id+' 3D trajectory',zlim=(0,3.5));ax.legend();save(fig,f'trajectory_3D_{id}.png')
for col,title in [('obstacle_clearance_m','Minimum obstacle clearance (m)'),('tightening_mm','Mean obstacle DHOCBF tightening (mm)'),('coverage','Empirical bound coverage (%)'),('mean_compute_ms','Mean computation time (ms)'),('recovery_rejections','Recovery rejections per trial'),('duration_s','Recorded duration (s; includes failed run)'),('path_m','Recorded trajectory length (m)'),('post_pos_rmse_mm','Post-calibration position RMSE (mm)')]:
 fig,ax=plt.subplots(figsize=(9,4));ax.bar(M.index,M[col]);
 for i,id in enumerate(M.index):
  vv=T[T.id==id][col].dropna();ax.scatter([i]*len(vv),vv,s=17,c='black',zorder=3)
 ax.set(ylabel=title);ax.grid(axis='y',alpha=.25);save(fig,col+'.png')
for seed in [42,43,44]:
 a=A['A9',seed];d=D['A9',seed];f=F['A9',seed];fig,ax=plt.subplots(figsize=(11,4));ax.plot(a.t,1000*a.actual_error_m,label='Actual error');ax.plot(a.t,1000*a.radius_m,label='ACA');ax.plot(a.t,1000*(np.sqrt(11.34486673)*a.sigma_max_m+a.com_lever_allowance_m),label='Covariance only');ax.axhline(15,ls='--',label='Fixed');ax.legend();ax.set(xlabel='Time (s)',ylabel='mm',title=f'A9 seed {seed} uncertainty');save(fig,f'uncertainty_{seed}.png')
 fig,ax=plt.subplots(figsize=(11,4));ax.plot(d.t,d.true_distance_psi2,label='Actual obstacle DHOCBF');ax.plot(d.t,d.min_predicted_residual,label='Combined predicted residual');ax.axhline(0,ls='--');ax.legend();ax.set(xlabel='Time (s)',ylabel='Residual (m)',title=f'A9 seed {seed}');save(fig,f'barrier_{seed}.png')
 fig,ax=plt.subplots(figsize=(11,4));ax.plot(a.t,a.anis,label='Window mean NIS');ax.axhline(6,ls='--');ax.set(xlabel='Time (s)',ylabel='NIS',title=f'A9 seed {seed}');ax.legend();save(fig,f'NIS_{seed}.png')
 fig,ax=plt.subplots(figsize=(11,4));ax.plot(a.t,a.beta);ax.set(xlabel='Time (s)',ylabel='Beta',title=f'A9 seed {seed}');save(fig,f'beta_{seed}.png')
fig,ax=plt.subplots(figsize=(10,4));
for seed in [42,43,44]:
 c=C[C.seed==seed];ax.plot(c.t,1000*c.delta,label=f'Seed {seed}')
ax.set(xlabel='Time (s)',ylabel='ACA minus fixed residual (mm)',title='Same state, same nominal command: combined residual difference');ax.legend();save(fig,'same_state_delta.png')
print(M[['duration_s','path_m','obstacle_clearance_m','coverage','radius_mean_mm','tightening_mm','recovery_rejections','nav_recovery_rejections','interventions','nav_interventions','mean_compute_ms','deadline_miss_rate','min_predicted_residual','min_true_distance_psi2','post_pos_rmse_mm','no_route']].round(4).to_string());print('SUMS\n',T.groupby('id')[['bound_samples','bound_exceedances','backup_cycles','nlp_attempts','nlp_accepted','nlp_solver_successes','recovery_rejections','recorded_recovery_rejections','nav_recovery_rejections','candidate_rejections','nominal_rejections','pred_exceedances','deadline_misses','negative_true_obs','negative_pred']].sum(min_count=1).to_string());print('REPLAY\n',R.groupby(['scope','method']).agg({'n':'sum','exceed':'sum','mean_bound_mm':'mean','max_exceed_mm':'max'}).to_string());print('RESIDUAL',len(C),(C.delta>1e-9).sum(),(C.delta<-1e-9).sum(),((C.fixed<0)&(C.aca>=0)).sum(),C.delta.mean());print('A9 details\n',T[T.id=='A9'].to_string(index=False))
