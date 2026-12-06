"""Read successful mission directory or archived run extracted to disk."""
import argparse,csv,json
from pathlib import Path

def run(d):
    d=Path(d);s=json.loads((d/'summary.json').read_text());rows=list(csv.DictReader((d/'safety.csv').open()));flight=list(csv.DictReader((d/'flight.csv').open()));terminal=list(csv.DictReader((d/'terminal_inner.csv').open()));completed=[r for r in rows if r['compute_s'] and not r['error']];n=s['decisions'];nterm=sum(int(r['inside_practical_before']) for r in terminal if int(r['backup']));exits=sum(int(r['inside_practical_before']) and not int(r['inside_practical_after']) for r in terminal if int(r['backup']));neg=sum(float(r['sampled_clearance_m'])<0 for r in flight);miss=sum(float(r['compute_s'])>.1 for r in completed)
    out=dict(status=s['status'],mission_duration_s=s['duration_s'],flight_samples=len(flight),minimum_sampled_clearance_m=min(float(r['sampled_clearance_m']) for r in flight),negative_clearance_samples=neg,sampled_safety_violation_trial_rate=float(neg>0),physical_collision_count=s['physical_collision_count'],started_decisions=n,completed_decisions=len(completed),filter_rejections=s['filter_rejections'],observed_filter_failure_rate=s['filter_rejections']/n,interventions=s['interventions'],intervention_frequency=s['interventions']/n,intervention_magnitude_rad2_per_s=s['nominal_motor_deviation_integral'],backup_cycles=s['backup_cycles'],recovery_success_rate=None,recovery_time_s=None,terminal_transitions=nterm,terminal_violation_rate=exits/nterm if nterm else None,deadline_misses=miss,deadline_miss_rate=miss/len(completed),mission_success_rate=float(s['status'].startswith('MISSION_COMPLETED')),deadlock_rate=float('NO_PROGRESS' in s['error']),recoverable_region_ratio=None,tube_state_exceedances=s['tube_state_exceedances'],max_full_state_tube_error_P=s['max_full_state_tube_error_P'])
    # Recovery rate/time need episode-level event logging; not estimated from backup cycle count.
    return out
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('mission_dir');p.add_argument('--output');a=p.parse_args();out=json.dumps(run(a.mission_dir),indent=2);print(out)
    if a.output:Path(a.output).write_text(out+'\n')
