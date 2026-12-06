CROWD RRF commissioning repair — not a research benchmark release

Existing working directory: ~/Downloads/X500_V1_FullDynamics
Unzip this archive in that directory. Original C++ plugin, worlds, full_model.py,
comparison/benchmark.py, plant, controller gains, obstacle speeds, cylinder positions,
tracking/obstacle uncertainty settings, motor interface and previous runs are unchanged.

Step 1: run one PD nominal mission with corrected LiDAR:
  bash run_crowd.sh --out runs/CROWD_REPAIR_PILOT --suite pilot_nominal --repeats 1
This is a perception/planning commissioning run, NOT a safety certificate.
The nominal controller does not enforce HOCBF; the original evaluator still aborts
on sampled envelope violation. The safety filter is evaluated in shadow mode and
rejections are logged in mission/filter_diagnostics.jsonl.
Do NOT run all 11 cases. Do NOT run the robust pilot until the obstacle feasibility
problem is addressed. The corrected takeoff state remains rejected in the
oracle-only debug test due to moving obstacle DHOCBF, even with altitude fixed.

Changes:
1. Actual saved LaserScan.world_pose = [0,0,.035,0,0,0,1], not a world transform.
   Compose timestamped base pose and fixed SDF mount: .32+.035=.355 m in base z.
   Interpolate base pose with SLERP and reject missing timestamp coverage.
   Raw scan pose retained in saved NPZ, resolved_world_pose additionally saved.
2. Altitude-only rho1=rho2=.35, independent of obstacle/workspace .65/.55.
   psi2 = h_next-.70 h_now+.1225 h_prev. At future predicted steps, subtract
   error terms for each uncertain state (measured history has zero state error).
   At equilibrium, full independent-error margin = 1.8225*.033=.0601425 m;
   psi2=.4225*h, so h>=.1423491124 m from either altitude boundary.
   This is a conditional feasibility calculation, NOT evidence that actual error
   is bounded by .033 m. A future step may still be infeasible.
3. Diagnostic labels for the worst immediate / recovery constraint, plus
   full state and tracks; log nominal shadow violations even when no filter is used.
4. Explicit one-case pilot modes; the normal suite is unchanged.

OFFLINE_REPAIR_CHECKS.json: existing offline tests rerun on repaired code.
FAILURE_REPLAY.json: six raw scans reprocessed using nearest saved base pose,
with maximum time difference 1 ms; nearest prescribed center comparison is
only a precision indicator, not evidence of complete detection or a certified bound.
The actual failed takeoff state was tested using the unchanged full-state model,
with no obstacles and with oracle centers/velocities for diagnostics ONLY.
The oracle test rejects the action; no claim that full robust mission is fixed.
The original simulation and raw failures remain intact.

No Gazebo installation is available in the test container. Runtime integration,
physical contact telemetry, tracking through occlusion, backup feasibility, terminal
invariance and robust recursive feasibility remain unverified.
