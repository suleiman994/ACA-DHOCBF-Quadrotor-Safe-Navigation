#!/usr/bin/env python3
"""Paired Gazebo experiment runner. No PX4. One fresh world per method/scenario/repetition."""
import argparse,csv,json,os,signal,subprocess,sys,time,hashlib
from pathlib import Path
ROOT=Path(__file__).resolve().parent;sys.path.insert(0,str(ROOT/'scripts'));os.environ.setdefault('PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION','python');os.environ['GZ_PARTITION']='X500_FULL_V1'
MODES=['planner','original','distance','tightened','full','full_nlp'];SCENARIOS=['S0','S1','S2','S3','S4']
from warehouse_large_scene import install, metadata, NAME
from warehouse_large_scope import audit
install()
ABLATION_MODES=['planner','distance','tightened','full','full_nlp','cov_only','nis_only','aca_no_recovery','aca_no_nlp','aca_dhocbf']
def save(p,x):p.write_text(json.dumps(x,indent=2,allow_nan=False))
def stop(p):
    if p is None:return
    for sig in (signal.SIGTERM,signal.SIGKILL):
        try:os.killpg(p.pid,sig)
        except ProcessLookupError:return
        try:p.wait(timeout=5)
        except subprocess.TimeoutExpired:pass

def worker(a):
    from estimated_mission import Mission
    m=Mission(a)
    try:m.run()
    except (Exception,KeyboardInterrupt) as e:m.finish('FAIL',str(e));return 2
    else:m.finish('MISSION_COMPLETED_UNCERTIFIED','');return 0

def run(a):
    from estimated_scenarios import make
    out=Path(a.out).resolve();out.mkdir(parents=True,exist_ok=True);scenarios=[NAME];modes=ABLATION_MODES if a.mode is None else [a.mode]
    expected=json.loads((ROOT/'WAREHOUSE_LARGE_BASELINE_MANIFEST.json').read_text())
    def verify(include_models):
        mismatches=[]
        for rel,h in expected.items():
            if rel.startswith('worlds/') or (rel.startswith('models/') and not include_models):continue
            f=ROOT/rel
            if not f.is_file() or hashlib.sha256(f.read_bytes()).hexdigest()!=h:mismatches.append(rel)
        if mismatches:raise RuntimeError('Original S0 ablation source mismatch; no trials started: '+', '.join(mismatches))
    verify(False)
    effective=audit()
    for s in scenarios:make(s)
    verify(True)
    # Record all sources actually used, independent of unused TV scripts.
    paths=[rel for rel in expected if not rel.startswith('worlds/')]+['scripts/warehouse_large_scene.py','scripts/warehouse_large_scope.py','run_warehouse_large_ablation.py','WAREHOUSE_LARGE_BASELINE_MANIFEST.json','worlds/direct_mission.sdf','models/x500_research/model.sdf',f'worlds/est_ablation_{NAME}.sdf']
    manifest={rel:hashlib.sha256((ROOT/rel).read_bytes()).hexdigest() for rel in paths};mf=out/'manifest.json'
    if mf.exists() and json.loads(mf.read_text())!=manifest:raise RuntimeError('Source or scenario changed; use a fresh output folder')
    save(mf,manifest);save(out/'effective_geometry_overlay.json',effective);save(out/'warehouse_geometry.json',metadata());save(out/'baseline_manifest.json',expected)
    import shutil
    shutil.copy2(ROOT/'worlds'/f'est_ablation_{NAME}.sdf',out/'warehouse_world.sdf')
    print('PRE-TV BASELINE HASH VERIFICATION PASS',flush=True)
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
                tag=f'{s}_{m}_r{i+1:02d}';d=out/tag;meta=dict(scenario=s,mode=m,seed=seed,infrastructure_failure=True);gz=child=None
                if (d/'runner.json').exists() and not json.loads((d/'runner.json').read_text()).get('infrastructure_failure',True):
                    old=json.loads((d/'runner.json').read_text())
                    if old['seed']!=seed or old['mode']!=m or old['scenario']!=s:raise RuntimeError('Resume configuration mismatch: '+tag)
                    print('SKIP',tag,flush=True);continue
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
                        cmd=[sys.executable,'-u',str(Path(__file__).resolve()),'--worker','--out',str(d/'mission'),'--mode',m,'--scenario',s,'--seed',str(seed)]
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
                finally:stop(child);stop(gz);save(d/'runner.json',meta)
                print('END',tag,meta.get('status','INFRA_FAIL'),meta.get('error',''),flush=True)
                if meta['infrastructure_failure']:raise RuntimeError('Infrastructure issue; inspect '+str(d)+' and resume same command')
    return 0
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--out',required=True);p.add_argument('--scenario',choices=[NAME],default=NAME);p.add_argument('--mode',choices=ABLATION_MODES,default=None);p.add_argument('--seed',type=int,default=42);p.add_argument('--repeats',type=int,default=1);p.add_argument('--wall-timeout',type=int,default=3600);p.add_argument('--dry-run',action='store_true');p.add_argument('--worker',action='store_true',help=argparse.SUPPRESS);a=p.parse_args();os.chdir(ROOT);raise SystemExit(worker(a) if a.worker else run(a))
