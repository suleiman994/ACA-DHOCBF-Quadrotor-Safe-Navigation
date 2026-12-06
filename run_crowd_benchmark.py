#!/usr/bin/env python3
"""Crowd experimental batch; common scheduling and full-state native motor commands.
No PX4 or QGC. New world and experimental safety integration; original plant/controllers preserved.
"""
import argparse, csv, hashlib, json, os, signal, subprocess, sys, time
from pathlib import Path
ROOT=Path(__file__).resolve().parent
if not (ROOT/'scripts/direct_mission.py').exists(): ROOT=Path.cwd()
NAMES=('PD','PID','LQR','MPC','NMPC')
CASES=[('PD','robust','crowd'),('MPC','robust','crowd'),('NMPC','robust','crowd'),
       ('PD','nominal','stress'),('PD','hocbf','stress'),('PD','nmpc_dhocbf','stress'),('PD','robust','stress'),
       ('PD','hocbf','outage'),('PD','robust','outage'),('PD','robust','near_start'),('PD','robust','initial_recovery')]
PHASES=('FLY_TO_PICKUP','FLY_TO_PLACE_LOADED','RETURN_HOME')

def dump(p,d):
    tmp=p.with_suffix('.tmp');tmp.write_text(json.dumps(d,indent=2,allow_nan=False));tmp.replace(p)

def worker(a):
    sys.path.insert(0,str(ROOT/'scripts'))
    os.environ.setdefault('PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION','python')
    from crowd_framework import make_mission
    m=make_mission(a)
    try:m.run()
    except (Exception,KeyboardInterrupt) as e:m.finish('FAIL',str(e) or 'Interrupted');return 2
    else:m.finish('TAKEOFF_PILOT_COMPLETED_UNCERTIFIED' if a.takeoff_only else 'MISSION_COMPLETED_UNCERTIFIED','');return 0

def preflight():
    sys.path.insert(0,str(ROOT/'scripts'))
    from crowd_world import make
    for f in ('scripts/direct_mission.py','scripts/full_model.py','scripts/cylinder_candidate.py','scripts/gz_backend.py','build/libx500_full_bridge.so','worlds/direct_mission.sdf','.venv/bin/python','crowd_plugin/build/libx500_crowd_motion.so'):
        if not (ROOT/f).is_file():raise RuntimeError('Missing '+f+'; use successful FullDynamics folder and run run_crowd.sh')
    if 'GROUNDED_START_FIX_20261201' not in (ROOT/'scripts/direct_mission.py').read_text():raise RuntimeError('Grounded-start repair missing')
    for scenario in sorted({c[2] for c in CASES}):make(scenario)
    print('WORLD: 10 blue static + 4 red moving cylinders, height 3.5 m; LiDAR scan-only controller.',flush=True)

def stop(p):
    if p is None:return
    for sig in (signal.SIGTERM,signal.SIGKILL):
        try:os.killpg(p.pid,sig)
        except ProcessLookupError:break
        try:p.wait(timeout=8)
        except subprocess.TimeoutExpired:continue
        # parent might exit before its children; ensure process group is gone
        try:os.killpg(p.pid,0)
        except ProcessLookupError:break
    try:p.wait(timeout=2)
    except subprocess.TimeoutExpired:pass

def summarize(out):
    import math
    rows=[]
    for d in sorted(out.glob('*_r*')):
        if not d.is_dir() or ".archived_" in d.name:continue
        f=d/'mission/summary.json';r=d/'runner.json'
        if not f.exists() and not r.exists():continue
        s=json.loads(f.read_text()) if f.exists() else {}; meta=json.loads(r.read_text()) if r.exists() else {}
        ev={e['phase']:e for e in s.get('events',[])};end=ev.get('COMPLETE',{});p=end.get('base');obj=end.get('payload')
        row=dict(trial=d.name,controller=meta.get('controller',s.get('controller')),mode=meta.get('mode'),scenario=meta.get('scenario'),status=s.get('status','INFRA_FAIL'),last_phase=s.get('last_phase'),error=s.get('error') or meta.get('error',''),duration_s=s.get('duration_s'),samples=s.get('samples'),min_sampled_clearance_m=s.get('minimum_sampled_assumed_clearance_m'),home_error_xy_m=math.hypot(p[0]+3.5,p[1]+1.5) if p else None,placement_error_xy_m=math.hypot(obj[0]-2.4,obj[1]) if obj else None)
        for k,v in zip(('max_err_p_m','max_err_v_mps','max_err_R_rad','max_err_w_radps','max_err_motor_radps'),s.get('max_free_flight_one_step_errors') or []):row[k]=v
        for k in ('decisions','interventions','backup_cycles','forced_cycles','terminal_membership_cycles','actual_negative_residuals','filter_rejections','injected_cycles','practical_terminal_cycles','practical_terminal_exits','nominal_rejections','minimum_geometry_clearance_m','minimum_wall_clearance_m','deadline_misses','nlp_success','scan_samples','initial_recovery_cycles','initial_envelope_violation_samples','max_base_z_m','min_base_z_m','moving_pose_measurements','moving_pose_max_schedule_error_m','physical_collision_count','physical_contact_message_count','max_position_tube_error_m','max_full_state_tube_error_P','tube_position_exceedances','tube_state_exceedances','nominal_motor_deviation_integral','history_resets'):row[k]=s.get(k)
        if s.get('decisions'):
            row.update(intervention_frequency_pct=100*s['interventions']/s['decisions'],backup_frequency_pct=100*s['backup_cycles']/s['decisions'],nominal_rejection_frequency_pct=100*s['nominal_rejections']/s['decisions'])
        f=d/'mission/flight.csv'
        if f.exists():
            path=0.;last=None;ts=[];motor=0.;energy=0.;lastt=None
            for z in csv.DictReader(f.open()):
                p=[float(z[k]) for k in ('base_x','base_y','base_z')];t=float(z['t']);u=[float(z[f'u{i}']) for i in range(4)]
                if last is not None:path+=math.dist(p,last);energy+=sum(x*x for x in u)*(t-lastt)
                last=p;lastt=t;motor=max(motor,*u);ts.append(float(z['compute_s']))
            row.update(path_length_m=path,max_command_radps=motor,motor_squared_integral=energy,mean_inner_compute_ms=1000*sum(ts)/len(ts) if ts else None)
            with f.open() as fl:row['sampled_cover_violation_count']=sum(float(q['sampled_clearance_m'])<0 for q in csv.DictReader(fl))
        f=d/'mission/safety.csv'
        if f.exists():
            zz=list(csv.DictReader(f.open()));v=[float(x['actual_psi2_min']) for x in zz if x['actual_psi2_min'] not in ('',None)];ct=[float(x['compute_s']) for x in zz if x['compute_s'] not in ('',None)];row.update(min_actual_psi2=min(v) if v else None,mean_filter_cycle_ms=1000*sum(ct)/len(ct) if ct else None,filter_cycles_over_100ms=sum(x>.1 for x in ct),min_actual_altitude_psi2=min([float(q['actual_altitude_psi2_min']) for q in zz if q.get('actual_altitude_psi2_min') not in ('',None)],default=None))
        if f.exists():
            ww=[float(x['weighted_20ms_error_max']) for x in zz if x.get('weighted_20ms_error_max') not in ('',None)]
            row['observed_max_weighted_error_20ms']=max(ww) if ww else None
            row['practical_dwell_s']=.1*sum(x.get('backup')=='1' and x.get('practical_member')=='1' for x in zz)
            row['terminal_dwell_s']=.1*sum(x.get('backup')=='1' and x.get('terminal_member')=='1' for x in zz)
        f=d/'mission/terminal_inner.csv'
        if f.exists():
            zz=list(csv.DictReader(f.open()));row['terminal_inner_samples']=len(zz)
            if zz:
                row['observed_max_weighted_error_20ms']=max(float(q['weighted_error']) for q in zz)
                row['terminal_inner_nominal_exits']=sum(q['inside_nominal_before']=='1' and q['inside_nominal_after']=='0' for q in zz)
                row['terminal_inner_practical_exits']=sum(q['inside_practical_before']=='1' and q['inside_practical_after']=='0' for q in zz)
                row['observed_error_over_conditional_budget_count']=sum(float(q['weighted_error'])>float(q['conditional_disturbance_budget']) for q in zz)
        row['infrastructure_failure']=bool(meta.get('infrastructure_failure',True))
        rows.append(row)
    dest=out/'analysis';dest.mkdir(exist_ok=True);keys=list(dict.fromkeys(k for row in rows for k in row))
    if rows:
        with (dest/'trials.csv').open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows(rows)
        dump(dest/'trials.json',rows)
        groups=[]
        for key in sorted({(str(r['controller']),str(r['mode']),str(r['scenario'])) for r in rows}):
            rs=[r for r in rows if (str(r['controller']),str(r['mode']),str(r['scenario']))==key];ok=[r for r in rs if r['status']=='MISSION_COMPLETED_UNCERTIFIED'];valid=[r for r in rs if not r['infrastructure_failure']];g=dict(controller=key[0],mode=key[1],scenario=key[2],attempts=len(rs),valid_attempts=len(valid),completed=len(ok),completion_fraction=len(ok)/len(valid) if valid else None)
            for k in ('duration_s','path_length_m','min_sampled_clearance_m','placement_error_xy_m','home_error_xy_m','mean_inner_compute_ms','minimum_geometry_clearance_m','minimum_wall_clearance_m','intervention_frequency_pct','backup_frequency_pct','practical_terminal_cycles'):
                vv=[r[k] for r in ok if r.get(k) is not None];g['completed_mean_'+k]=sum(vv)/len(vv) if vv else None
                vv=[r[k] for r in valid if r.get(k) is not None];g['all_valid_mean_'+k]=sum(vv)/len(vv) if vv else None
            groups.append(g)
        with (dest/'comparison.csv').open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(groups[0]));w.writeheader();w.writerows(groups)
        try:
            import matplotlib;matplotlib.use('Agg');import matplotlib.pyplot as plt
            for k in ('duration_s','min_sampled_clearance_m','path_length_m','mean_inner_compute_ms','backup_cycles','terminal_membership_cycles','practical_terminal_cycles','minimum_geometry_clearance_m','intervention_frequency_pct','backup_frequency_pct','max_position_tube_error_m','max_full_state_tube_error_P','filter_rejections','deadline_misses'):
                rr=[r for r in rows if r.get(k) is not None];fig,ax=plt.subplots(figsize=(12,5));ax.bar(range(len(rr)),[r[k] for r in rr],color=['tab:blue' if r['status']=='MISSION_COMPLETED_UNCERTIFIED' else 'tab:red' for r in rr]);ax.set_xticks(range(len(rr)),[r['trial'] for r in rr],rotation=65,ha='right');ax.set_ylabel(k);ax.set_title('Blue: completed; red: incomplete (not comparable as completed missions)');fig.tight_layout();fig.savefig(dest/(k+'.png'),dpi=140);plt.close(fig)
        except Exception as e:print('Plot warning:',e,flush=True)
    print('Results:',dest,flush=True)

def run(a):
    preflight();out=Path(a.out).resolve();out.mkdir(parents=True,exist_ok=True);env=os.environ.copy();env['GZ_PARTITION']='X500_FULL_V1';env['PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION']='python'
    py=str(ROOT/'.venv/bin/python');script=str(Path(__file__).resolve());cases=CASES if a.suite=='all' else [c for c in CASES if c[2]=='stress'] if a.suite=='stress' else [('PD','hocbf','crowd')] if a.suite=='pilot_hocbf' else [('PD','nominal','crowd')] if a.suite=='pilot_nominal' else [CASES[0]]
    if a.dry_run:
        for c in cases:print(c)
        return 0
    if subprocess.run(['gz','service','-l'],env=env,capture_output=True,text=True,timeout=10).stdout.find('/x500_v1/state')>=0:raise RuntimeError('Old Gazebo world detected. Close it first (Ctrl+C).')
    files=['scripts/direct_mission.py','scripts/cylinder_candidate.py','scripts/full_model.py','comparison/benchmark.py','comparison/backup_mission.py','reference/mass_audit.json','crowd_config.json','scripts/crowd_world.py','scripts/crowd_perception.py','scripts/crowd_planner.py','scripts/crowd_timeplan.py','scripts/test_v5.py','scripts/crowd_safety.py','scripts/crowd_framework.py','scripts/crowd_launch.py','scripts/test_crowd.py','run_crowd_benchmark.py','build/libx500_full_bridge.so','crowd_plugin/motion.cc','crowd_plugin/build/libx500_crowd_motion.so','models/x500_crowd/model.sdf']+[f'worlds/direct_crowd_{s}.sdf' for s in sorted({c[2] for c in CASES})]
    manifest={f:hashlib.sha256((ROOT/f).read_bytes()).hexdigest() for f in files};mf=out/'manifest.json'
    if mf.exists() and json.loads(mf.read_text())!=manifest:raise RuntimeError('Source files changed; choose a new output directory')
    dump(mf,manifest)
    subprocess.run([py,'scripts/test_crowd.py',str(out/'offline_checks.json')],cwd=ROOT,env=env,check=True)
    with (out/'v5_focused_checks.json').open('w') as f:
        subprocess.run([py,'scripts/test_v5.py'],cwd=ROOT,env=env,stdout=f,check=True)
    for rep in range(1,a.repeats+1):
        for name,mode,scenario in cases:
            tag=f'{scenario}_{name}_{mode}'+('_takeoff' if a.suite=='pilot_takeoff' else '')+f'_r{rep:02d}';d=out/tag
            if (d/'runner.json').exists() and not json.loads((d/'runner.json').read_text()).get('infrastructure_failure',True):print('SKIP',tag,flush=True);continue
            if d.exists():d.rename(out/(tag+'.archived_'+str(time.time_ns())))
            d.mkdir();meta=dict(controller=name,mode=mode,scenario=scenario,infrastructure_failure=True);gz=None;child=None
            print('START',tag,flush=True)
            try:
                with (d/'gazebo.log').open('w') as gl:
                    gz=subprocess.Popen(['bash','-c','set -e; source scripts/env.sh; export GZ_SIM_SYSTEM_PLUGIN_PATH="$ROOT/build:$ROOT/crowd_plugin/build${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"; exec gz sim -v 3 "$ROOT/worlds/direct_crowd_'+scenario+'.sdf"'],cwd=ROOT,env=env,stdout=gl,stderr=subprocess.STDOUT,start_new_session=True)
                    ready=False
                    for _ in range(90):
                        if gz.poll() is not None:raise RuntimeError('Gazebo exited before bridge ready')
                        try:ready='/x500_v1/state' in subprocess.run(['gz','service','-l'],env=env,capture_output=True,text=True,timeout=4).stdout.splitlines()
                        except subprocess.TimeoutExpired:ready=False
                        if ready:break
                        time.sleep(.5)
                    if not ready:raise RuntimeError('Bridge not ready')
                    cmd=[py,'-u',script,'--worker','--out',str(d/'mission'),'--controller',name,'--mode',mode,'--scenario',scenario]
                    if a.suite=='pilot_takeoff':cmd.append('--takeoff-only')
                    with (d/'mission.log').open('w') as ml:
                        child=subprocess.Popen(cmd,cwd=ROOT,env=env,stdout=ml,stderr=subprocess.STDOUT,start_new_session=True)
                        deadline=time.monotonic()+a.wall_timeout
                        with (d/'mission.log').open('r',errors='replace') as live:
                            while child.poll() is None:
                                for line in live:
                                    if line.startswith(('TAKEOFF','FLY_','DESCEND','ATTACH','ASCEND','RETURN','RELEASE','LAND','COMPLETE','DISCOVERED','GROUND SETTLED','LAUNCH_READY','Joint confirmed','STRESS','FILTER_DIAGNOSTIC:')):print('  '+line.rstrip(),flush=True)
                                if time.monotonic()>deadline:raise RuntimeError('Worker wall timeout; inspect mission.log')
                                time.sleep(.4)
                        rc=child.returncode
                    f=d/'mission/summary.json'
                    if not f.exists():raise RuntimeError('Worker did not produce summary; inspect mission.log')
                    s=json.loads(f.read_text());err=s.get('error','');infra=bool(s.get('samples',0)==0 and s.get('status')=='FAIL' and not any(k in err.lower() for k in ('backup','hocbf','prediction check')) or any(k in err.lower() for k in ('lidar_infra','service failed','acknowledgement','clock or actuator','payload pose missing','motor input rejected','step rejected')))
                    meta.update(status=s.get('status'),exit_code=rc,error=err,infrastructure_failure=infra)
                    if (d/'mission/flight.csv').exists() and s.get('samples',0):
                        try:
                            subprocess.run([py,'scripts/plot_crowd_trial.py',str(d/'mission')],cwd=ROOT,env=env,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,timeout=90)
                        except Exception as e:meta['plot_warning']=str(e)
            except KeyboardInterrupt:meta['error']='Interrupted';raise
            except Exception as e:meta['error']=str(e)
            finally:
                stop(child);stop(gz);dump(d/'runner.json',meta);summarize(out)
            print('END',tag,meta.get('status','INFRA_FAIL'),meta.get('error',''),flush=True)
            if meta['infrastructure_failure']:raise RuntimeError('Infrastructure failure; resume same command after checking '+str(d))
    return 0

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--out',required=True);p.add_argument('--suite',choices=['all','stress','pilot','pilot_hocbf','pilot_nominal','pilot_takeoff'],default='all');p.add_argument('--repeats',type=int,default=1);p.add_argument('--wall-timeout',type=int,default=3600);p.add_argument('--dry-run',action='store_true');p.add_argument('--takeoff-only',action='store_true',help=argparse.SUPPRESS);p.add_argument('--worker',action='store_true',help=argparse.SUPPRESS);p.add_argument('--controller',choices=NAMES,default='PD');p.add_argument('--mode',choices=['nominal','hocbf','nmpc_dhocbf','robust'],default='nominal');p.add_argument('--scenario',choices=['crowd','stress','outage','near_start','initial_recovery'],default='crowd');a=p.parse_args();os.chdir(ROOT);raise SystemExit(worker(a) if a.worker else run(a))
