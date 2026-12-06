#!/usr/bin/env python3
"""Paired Gazebo experiment runner. No PX4. One fresh world per method/scenario/repetition."""
import argparse,csv,json,os,signal,subprocess,sys,time,hashlib
from pathlib import Path
ROOT=Path(__file__).resolve().parent;sys.path.insert(0,str(ROOT/'scripts'));os.environ.setdefault('PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION','python');os.environ['GZ_PARTITION']='X500_FULL_V1'
MODES=['planner','original','distance','tightened','full','full_nlp'];SCENARIOS=['S0','S1','S2','S3','S4']
ABLATION_MODES=['full_nlp','cov_only','nis_only','aca_dhocbf']
def save(p,x):p.write_text(json.dumps(x,indent=2,allow_nan=False))
def stop(p):
    if p is None:return
    for sig in (signal.SIGTERM,signal.SIGKILL):
        try:os.killpg(p.pid,sig)
        except ProcessLookupError:return
        try:p.wait(timeout=5)
        except subprocess.TimeoutExpired:pass

def worker(a):
    from estimated_tv_mission import Mission
    m=Mission(a)
    try:m.run()
    except (Exception,KeyboardInterrupt) as e:m.finish('FAIL',str(e));return 2
    else:m.finish('MISSION_COMPLETED_UNCERTIFIED','');return 0

def run(a):
    from estimated_scenarios import make
    out=Path(a.out).resolve();out.mkdir(parents=True,exist_ok=True);scenarios=['S0'] if a.suite=='s0_ablation' else ([a.scenario] if a.suite=='pilot' else SCENARIOS);modes=ABLATION_MODES if a.suite=='s0_ablation' else ([a.mode] if a.suite=='pilot' else MODES)
    for s in scenarios:make(s)
    # Fail rather than silently compare changed controllers or geometry.
    expected=json.loads((ROOT/'TV_BASELINE_MANIFEST.json').read_text())
    mismatches=[name for name,digest in expected.items() if not (ROOT/name).is_file() or hashlib.sha256((ROOT/name).read_bytes()).hexdigest()!=digest]
    if mismatches:raise RuntimeError('S0 baseline source mismatch: '+', '.join(mismatches))
    files=[*ROOT.glob('scripts/estimated_*.py'),ROOT/'scripts/static_safety.py',ROOT/'scripts/static_perception.py',ROOT/'scripts/gz_backend.py',ROOT/'scripts/direct_mission.py',ROOT/'scripts/full_model.py',ROOT/'comparison/benchmark.py',ROOT/'reference/mass_audit.json',ROOT/'run_estimated_ablation.py',ROOT/'run_aca_tv_experiment.py',ROOT/'TV_BASELINE_MANIFEST.json',ROOT/'analyze_estimated_ablation.py',ROOT/'audit_estimated_recoverability.py',ROOT/'plot_estimated_trial.py',ROOT/'replay_estimated_lidar.py',ROOT/'static_crowd_config.json',*map(lambda x:ROOT/'models'/x/'model.sdf',['x500_est_ablation','x500_est_base','x500_est_motor','x500_est_depth']),*map(lambda s:ROOT/'worlds'/f'est_ablation_{s}.sdf',scenarios)]
    manifest={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files};mf=out/'manifest.json'
    manifest['noise_profile']=a.profile
    if mf.exists() and json.loads(mf.read_text())!=manifest:raise RuntimeError('Source or scenario changed; use a fresh output folder')
    save(mf,manifest)
    if a.dry_run:
        for s in scenarios:
            for m in modes:print(s,m,'repeats',a.repeats)
        return 0
    if not (ROOT/'build/libx500_full_bridge.so').exists():raise RuntimeError('Use existing successful FullDynamics directory with built bridge')
    if '/x500_v1/state' in subprocess.run(['gz','service','-l'],capture_output=True,text=True,timeout=10).stdout.splitlines():raise RuntimeError('Existing Gazebo world detected. Close it first.')
    for i in range(a.repeats):
        seed=a.seed+i
        for s in scenarios:
            for m in modes:
                tag=f'{s}_{m}_r{i+1:02d}';d=out/tag;meta=dict(scenario=s,mode=m,seed=seed,noise_profile=a.profile,infrastructure_failure=True);gz=child=None
                if (d/'runner.json').exists() and not json.loads((d/'runner.json').read_text()).get('infrastructure_failure',True):print('SKIP',tag,flush=True);continue
                if d.exists():d.rename(out/(tag+'.archived_'+str(time.time_ns())))
                d.mkdir();print('START',tag,flush=True)
                try:
                    env=os.environ.copy();env['GZ_SIM_SYSTEM_PLUGIN_PATH']=str(ROOT/'build')+':'+env.get('GZ_SIM_SYSTEM_PLUGIN_PATH','');env['OPENBLAS_NUM_THREADS']='1';env['OMP_NUM_THREADS']='1'
                    with (d/'gazebo.log').open('w') as gl:
                        gz=subprocess.Popen(['gz','sim','-v','3',str(ROOT/'worlds'/f'est_ablation_{s}.sdf')],cwd=ROOT,env=env,stdout=gl,stderr=subprocess.STDOUT,start_new_session=True)
                        for j in range(90):
                            if gz.poll() is not None:raise RuntimeError('Gazebo exited')
                            try:ready='/x500_v1/state' in subprocess.run(['gz','service','-l'],capture_output=True,text=True,env=env,timeout=4).stdout.splitlines()
                            except subprocess.TimeoutExpired:ready=False
                            if ready:break
                            time.sleep(.5)
                        else:raise RuntimeError('Bridge not ready')
                        with (d/'topics_before_step.txt').open('w') as f:subprocess.run(['gz','topic','-l'],stdout=f,env=env,timeout=10)
                        cmd=[sys.executable,'-u',str(Path(__file__).resolve()),'--worker','--out',str(d/'mission'),'--mode',m,'--scenario',s,'--seed',str(seed),'--profile',a.profile]
                        with (d/'mission.log').open('w') as f:child=subprocess.Popen(cmd,cwd=ROOT,env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
                        deadline=time.monotonic()+a.wall_timeout
                        with (d/'mission.log').open('r',errors='replace') as f:
                            while child.poll() is None:
                                for line in f:
                                    if line.startswith(('ESTIMATOR_READY','TAKEOFF','FLY_','DESCEND','ATTACH','ASCEND','RETURN','RELEASE','LAND','COMPLETE','Joint confirmed','PREPARE')):print('  '+line.rstrip(),flush=True)
                                if time.monotonic()>deadline:raise RuntimeError('Worker wall timeout')
                                time.sleep(.3)
                            for line in f:
                                if line.startswith(('COMPLETE','LAND','RETURN')):print('  '+line.rstrip(),flush=True)
                        summ=d/'mission/summary.json'
                        if not summ.exists():raise RuntimeError('Worker failed before summary; inspect mission.log')
                        x=json.loads(summ.read_text());err=x.get('error','');infra=any(z in err.lower() for z in ['estimator:','lidar_infra','service failed','payload pose missing','clock or actuator','acknowledgement','step rejected','motor input rejected']) or not x.get('samples');meta.update(status=x['status'],error=err,exit_code=child.returncode,infrastructure_failure=bool(infra))
                except KeyboardInterrupt:meta['error']='Interrupted';raise
                except Exception as e:meta['error']=str(e)
                finally:stop(child);stop(gz);save(d/'runner.json',meta);subprocess.run([sys.executable,str(ROOT/'analyze_estimated_ablation.py'),str(out)],cwd=ROOT,check=False)
                print('END',tag,meta.get('status','INFRA_FAIL'),meta.get('error',''),flush=True)
                if meta['infrastructure_failure']:raise RuntimeError('Infrastructure issue; inspect '+str(d)+' and resume same command')
    return 0
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--out',required=True);p.add_argument('--profile',choices=['unknown','known','nominal'],default='unknown');p.add_argument('--suite',choices=['pilot','matrix','s0_ablation'],default='pilot');p.add_argument('--scenario',choices=SCENARIOS,default='S0');p.add_argument('--mode',choices=list(dict.fromkeys(MODES+ABLATION_MODES)),default='full_nlp');p.add_argument('--seed',type=int,default=42);p.add_argument('--repeats',type=int,default=1);p.add_argument('--wall-timeout',type=int,default=3600);p.add_argument('--dry-run',action='store_true');p.add_argument('--worker',action='store_true',help=argparse.SUPPRESS);a=p.parse_args();os.environ['ACA_TV_PROFILE']=a.profile;os.chdir(ROOT);raise SystemExit(worker(a) if a.worker else run(a))
