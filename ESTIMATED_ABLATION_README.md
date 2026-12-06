# X500 estimated-state Gazebo ablation (commissioning candidate)

**Status:** Python syntax, offline synthetic sensor-fusion unit test, geometry preflight, selected nonlinear filter / backup tests passed. No Gazebo binary is available in the build environment; native transport, sensor convention, timing and full mission have NOT been tested there. Do not treat the preflight JSON as flight results. The previous successful static baseline is untouched. This overlay requires that project and its fixture fix.

## Execution (one terminal)

```bash
cd ~/Downloads/X500_V1_FullDynamics
unzip -o ~/Downloads/X500_Estimated_Gazebo_Ablation.zip
bash run_estimated_ablation.sh --out runs/EST_ABLATION_PILOT --suite pilot --scenario S0 --mode full_nlp
```

If S0 pilot succeeds and sensor errors/CBF logs are acceptable, commission S2 independently:

```bash
bash run_estimated_ablation.sh --out runs/EST_ABLATION_MIXED_PILOT --suite pilot --scenario S2 --mode full_nlp
```

Then matrix (5 scenarios x 6 modes x repetitions); fresh world per attempt, no simultaneous worlds:

```bash
bash run_estimated_ablation.sh --out runs/EST_ABLATION_MATRIX --suite matrix --repeats 3
.venv/bin/python plot_estimated_trial.py runs/EST_ABLATION_MATRIX
OPENBLAS_NUM_THREADS=1 .venv/bin/python audit_estimated_recoverability.py runs/EST_ABLATION_MATRIX --stride 20
```

`--dry-run` generates worlds and lists matrix, no Gazebo. For optional unit test: `.venv/bin/python scripts/test_estimated_ablation.py`. The runner pauses Gazebo and uses native 1 ms steps; do not click Play. All modes use direct motor commands; no PX4/QGC. `--repeats` repeats the estimator noise seed (42+i), but Gazebo's internal sensor/physics RNG is not explicitly controlled; log and report this limitation. On infrastructure failure runner stops rather than reporting a method failure. Resuming the identical command skips completed valid attempts, archives infrastructure failures. Use new output folder if source changed. Sensor topics `/research/est/imu`, `/research/est/navsat`, `/research/lidar3d`. If estimator stale, inspect `mission.log`, `gazebo.log`, `topics_before_step.txt`; check Gazebo topic list during run. No fallback to simulator truth is permitted.

## Scenario and method matrix

S0 original 14-cylinder scene, original Home; S1 14 cylinders of varying radii and new Home; S2 mixed 12 tall boxes/walls/cylinders and new Home; S3 mixed 12 obstacles and 2 s state-dependent unsafe nominal acceleration injection (if triggered); S4 mixed 12 obstacles and 8 s held nominal input interruption (if reached). A/B and payload unchanged, 3.5 m obstacle height. All 15 horizontal legs pass oracle geometry preflight; not a proof of dynamic feasibility or online map coverage. Record actual injected/forced cycles, never interpret untriggered stress as a passed stress trial. Controller sees task fixture and workspace geometry, but not obstacle truth. Ground truth monitor aborts on envelope violation, physical collision or invalid grasp geometry; no correction/replanning from truth. Payload pose and physical mission completion evaluated by independent monitor; pickup/release commands use fixed task fixture positions, not payload pose feedback. Native detachable joint ACK is used to change mass mode.

| mode | shared PD / estimated state / surface planner | obstacle barrier | recovery | NLP |
|---|---|---|---|---|
| planner | yes | none | no | no |
| original | yes | legacy radius 0.24 m, original scan tracker, legacy tightening | no | no |
| distance | yes | surface distance | no | no |
| tightened | yes | surface distance + assumed error bounds | no | no |
| full | yes | same as tightened | stored LQR recovery | no |
| full_nlp | yes | same as tightened | stored LQR recovery | conditional 1.2 s nonlinear prefix |

Original vs distance is a joint change of perception representation and obstacle constraint, not pure algebra; original is out of domain on mixed shapes. All share the same surface-map A* planner to avoid confounding planner choice. Original uses the successful fixture-fixed `ScanTracker` for its barrier. `distance` vs `tightened` isolates added horizontal tightening. `tightened` vs `full` isolates recovery screening with identical 17 reference candidates on normal cycles. `full` vs `full_nlp` isolates optional nonlinear progress optimization. Held nominal reference is provided to all methods in S4, full methods intentionally switch to stored recovery during interruption while one-step variants still filter the held reference. This is a policy-design comparison, not equal-input open-loop simulation. In S3 injection uses nearest LiDAR surface (not true map) and trigger is state-dependent, so compare actual exposure. Keep controller parameters fixed; do not retune per scenario.

## Estimator and math

Official x500 sensor chain copied into new model folders to set explicit topics without modifying PX4. Native IMU 250 Hz (official Gaussian gyro/acceleration noise), NavSat 25 Hz (changed from 30 Hz for 40 ms timing alignment), LiDAR 10 Hz (5 mm added SDF range noise). NavSat readings converted WGS84 ECEF to ENU with world origin fixed at 47.397742, 8.545594, 488 m and heading 0. Reproducible additional measurement noise: 1 cm position, 0.025 m/s velocity; IMU orientation measurement receives 0.003 rad perturbation. **NavSat is a simulated absolute positioning aid inside an indoor-looking world; this is NOT GPS-denied indoor validation.** Real indoor estimator requires VIO/LiDAR-inertial/UWB or equivalent. Native IMU quaternion is a simulated orientation observation, not a raw-inertial-only attitude solution. Model rotor speeds are estimated from commands (not measured). No simulator state service data enters the estimated state, planner or filter. Native state bridge used for clock/ack and evaluation only.

State s=[p_base,v_base,b_a] (9-D), attitude complementary correction, gyro propagation, motor first-order model, resulting 17-component full-state estimate with unit quaternion. Let f be measured specific force, R(q) rotation to world, a=R(q)f+g. With world acceleration bias b_a:

- p+ = p + dt v + (dt²/2)(a-b_a); v+ = v+dt(a-b_a); b_a+=b_a.
- P+ = F P Fᵀ + Q; y=[p_nav,v_nav]; H=[I6,0]; K=P Hᵀ(HPHᵀ+R)^-1; s←s+K(y-Hs); Joseph covariance update.
- q propagated by exponential of gyro; correction `R←R exp(0.12 log(R^-1 R_imu))`. `Omega+=u+(Omega-u) exp(-dt/tau)` with tau up/down from previous model.
- p_COM=p_base+R c_COM; v_COM=v_base+R(omega cross c_COM). Timestamped estimated base poses transform LiDAR scans. Logs include estimator RMSE, covariance diagonal, NIS, sensor counts/ages and assumed bound exceedances. Covariance does not imply a deterministic error bound.

## Shape-independent barrier

Surface returns projected into xy after excluding known floor/room and task fixture points. Persistent occupied cells of 0.04 m resolution, conservative circumscribed disk radius resolution/sqrt(2), exact nearest-center query. Distance to disk union d_M(p)=max(0,min_i ||p-c_i||-res/sqrt(2)). This is **an observed surface cover**, not conservative coverage of the whole unknown occupied set; unknown is not certified free. Planner uses 0.06 m A* grid, common margin 0.53 m to observed surface cover, plus grid/segment discretization margins; different from old cylinder visibility planner and applied to every mode. UAV radius remains 0.40 m. Obstacle heights fixed to 3.5 m so planar navigation appropriate. For tightened versions define h_M=d_M(p)-0.40-0.045 (map padding), and use fixed map during three history/prediction values. With position-estimation allowance 0.015 m, predicted evolution allowance 0.025 m, define E0,Eprev as 0.015 for measured estimates, add 0.025 when predicting them; Efuture=0.040 m. At each block check

`h_k-E0 >=0`, `h_k-rho1*h_prev-E0-rho1*Eprev >=0`,
`h_next-(rho1+rho2)*h_k+rho1*rho2*h_prev-Efuture-(rho1+rho2)*E0-rho1*rho2*Eprev>=0`.

rho1=rho2=0.35. Distance kernel 1-Lipschitz. For each 20 ms predicted chord midpoint m, require d_M(m)-0.40-map_padding-Efuture-||delta_p||/2-0.008-0.0013>=0. Original altitude/workspace HOCBF retained, with additional assumed estimation allowance in distance modes; map/position and interstep bounds NOT validated. Surface misses, occlusion and map updates may invalidate recovery; revalidate stored policy on each use. History resets at mass transition/phase without timestamped sample are flagged and excluded from true residual statistics; not a formal hybrid safety claim. Takeoff/landing contact phases remain monitored but outside free-flight theorem.

Full-model prediction uses original 17-state dynamics, motor constraints 0-1000 rad/s, safety update 0.1 s, inner command 0.02 s, recovery horizon 6 s, practical terminal r_P=0.25 (NOT certified), original 1.2 s conditional progress NLP. Terminal geometry compatibility uses 4.31361 times terminal position radius plus map padding, and predicted terminal membership allowance; nonlinear invariance and robust recursive feasibility still unproven. No formal safety guarantee for unobserved obstacles, joint transitions, or unvalidated error bounds.

## Metrics and outputs

`analysis/trials.csv` per attempt, `analysis/comparison.csv` scenario/mode grouped means and denominators, charts; `mission/flight.csv` actual state for evaluation, `estimation.csv`, `decisions.csv`, `decision_inputs.jsonl`, surface map snapshots, sampled raw LiDAR, contacts and summary. Record min sampled envelope and obstacle clearances; violation indicator counts observed breaches or obstacle contact; no contact data means physical contact count unknown. Loss-of-feasibility is algorithmic failure per initiated filter decision, not true infeasible optimization. Recovery success is fraction of contiguous backup episodes entering practical P-set; recovery time is to first entry; terminal violation is exits among checked terminal LQR transitions, NOT formal invariance. Backup-free trajectories have N/A for these metrics. Mission/deadlock rates denominator valid attempts. Deadline rate completed filter/decision blocks with computation >0.1 s; timing includes Python/map/log overhead and first-use initialization but excludes Gazebo stepping and separate estimator wall time (recorded separately). It is not hard real-time scheduling evidence. Region volume cannot be obtained from a flight; `audit_estimated_recoverability.py` provides paired encountered-state candidate-found ratios on subsampled logged states using the same map/estimate/candidates, not a global feasible-region volume. `plot_estimated_trial.py` plots evaluation trajectories, clearance and position error. Stop on violations, no continuing into collision; compute all outcomes with censoring disclosed. Only after real runs can we assess incremental benefit. No fabricated results.

## Preflight

`ESTIMATED_PREFLIGHT.json` produced from original plant and official-model SDF archive, with analytic obstacle surfaces (not LiDAR) and synthetic fusion measurements. Filter test checks hover feasibility, crossing rejection and forced fallback in unloaded/loaded mode. No live transport, no Gazebo execution, no complete flight validation. Scenario oracle paths may differ from actual scan-only paths. No claim of novelty or certificates.

Additional replay: `ESTIMATED_LIDAR_REPLAY.json` replays 85 saved real Gazebo LiDAR scans from the successful S0 baseline, using their recorded resolved world pose and a separate run with independent artificial pose perturbations (1 cm translation std, 0.003 rad rotation std). All three geometric legs were found in both cases; minimum oracle clearance across legs 0.1630 m and 0.1726 m respectively. This uses the final accumulated map, NOT online estimation, NOT a closed-loop flight. Replay: `.venv/bin/python replay_estimated_lidar.py runs/STATIC_CROWD_V1_FIX/crowd_PD_robust_r01/mission/lidar_samples`. `estimated_state.csv` contains estimated 17-component state at inner loop samples; decisions also include true obstacle, altitude, and workspace residuals for evaluation.
