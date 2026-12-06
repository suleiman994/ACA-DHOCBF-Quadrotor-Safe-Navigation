# ACA-DHOCBF — X500 quadrotor safe navigation under state-estimation uncertainty

Research baseline V1 for continued development, comparison and reproducibility. This repository preserves the pre-time-varying-noise controller, the cylindrical S0 and corrected large-warehouse V2 evaluations, and supplementary time-varying-noise experiments. It contains engineering documentation, algorithms, simulator assets, evaluation data, and visualizations; it does not contain the manuscript.

![System architecture](figures/architecture.png)

## Research question

How can state-estimation uncertainty be incorporated into discrete-time high-order control barrier constraints while reducing unnecessary tightening? The implemented ACA allowance combines a covariance-derived nominal confidence radius and a normalized innovation squared (NIS) inflation factor. The estimator, nominal PD, A* planner, physical plant, safety-filter architecture, and recovery logic are shared between the matched ablations. The method is not a claim of unconditional safety or first-ever use of covariance/NIS in CBFs.

## Platform and architecture

![X500 model](figures/quadrotor.png)

Native Gazebo Harmonic (Sim 8) X500 model, with 0.1 kg detachable payload, nonlinear rigid-body predictor, native motor command interface, IMU/NavSat fusion, online LiDAR surface mapping, A*, cascaded PD reference, DHOCBF safety screening, optional LQR recovery and nonlinear progress search. Native Gazebo dynamics differ from the nominal predictor. Gazebo is synchronously stepped; this is not a real-time deployment guarantee. NavSat is a simulated positioning aid indoors; this does not demonstrate indoor GPS availability. Ground truth is reserved for evaluation/independent mission and abort checks, not the navigation input.

| Quantity | Setting |
|---|---|
| Nominal unloaded / loaded mass | 2.3953077 / 2.4953077 kg |
| Rotor thrust coefficient | 8.54858e-6 N/(rad/s)^2 |
| Rotor reaction moment coefficient | 1.3677728e-7 Nm/(rad/s)^2 |
| Rotor maximum speed | 1000 rad/s |
| Motor lag (up/down) | 0.0125 / 0.025 s |
| Gazebo integration / RK4 prediction | 0.001 / 0.005 s |
| Inner / safety update interval | 0.02 / 0.10 s |
| IMU / NavSat / LiDAR | 250 / 25 / 10 Hz |
| NavSat position / velocity injected STD | 0.010 m / 0.025 m/s per axis |
| IMU orientation perturbation STD | 0.003 rad |
| LiDAR configured range STD | 0.005 m (if native noise element exists) |
| Map / planner grid | 0.04 / 0.06 m |
| Planner clearance / geometric UAV radius | 0.53 / 0.40 m |
| Fixed map / position / prediction allowance | 0.045 / 0.015 / 0.025 m |
| Obstacle DHOCBF coefficients | 0.15, 0.15 |
| NIS window / nominal confidence | 25 innovations / 99% pointwise |
| Recovery / NLP horizon | 6 / 1.2 s |

The exact inertia matrices, COM offsets, link masses and motor constants are in [mass_audit.json](documentation/mass_audit.json); [configuration details](documentation/Parameters.md), [mathematical formulation](theory/Framework.md), and [proof notes](theory/Mathematical_Proofs.md) distinguish assumptions from guarantees.

## Mathematical core

The position covariance block is $P_{p,k}=P_k[0:3,0:3]$. With innovation $\nu_k$ and innovation covariance $S_k$:

$$r_k=\sqrt{\chi^2_{3,0.99}\lambda_{\max}(P_{p,k})},\qquad \eta_k=\nu_k^T S_k^{-1}\nu_k.$$

$$\beta_k=\sqrt{\max(1,\overline{\eta}_k/6)},\qquad \epsilon_k=\beta_k r_k+2\|c\|\sin(0.01/2).$$

For a fixed surface-map snapshot, $\hat h_k=d_{\mathcal M}(\hat p_k)-0.40-0.045$. For the obstacle DHOCBF, $E_{k-1}=\epsilon_{k-1}$, $E_k=\epsilon_k$, and $E_{k+1}=\max(\epsilon_k,\epsilon_{k-1})+0.025$:

$$\underline{\psi}_{2,k+1}=\hat h_{k+1}-0.30\hat h_k+0.0225\hat h_{k-1}-E_{k+1}-0.30E_k-0.0225E_{k-1}\ge0.$$

The filter uses a nonlinear rollout and validates candidate references, not an unconstrained closed-form CBF-QP. The adaptive law adjusts the obstacle safety allowance and obstacle terminal screening; it does not adjust KF gains, $Q$, $R$, the CBF decay parameters, or LiDAR map error. A valid error box implies a robust barrier lower bound; forward invariance additionally requires feasible controls, compatible map updates and valid initial conditions. See [proof notes](theory/Mathematical_Proofs.md).

## Environments

| Setting | S0 | Large warehouse V2 (SWHL) |
|---|---|---|
| Interior | 9.85 × 8.85 m | 16 × 12 m |
| Obstacles | 14 cylinders, r = 0.24 m | 6 loaded rack + 5 carton/pallet prisms |
| Obstacle height | 3.5 m | 3.5 m |
| Home | (-3.5,-1.5) | (-6.5,4.2) |
| Pickup | (-2.4,0) | (-5.8,-3.9) |
| Placement | (2.4,0) | (6.4,3.8) |
| Cruise base height | 1.5 m | 1.5 m |
| Trials | 30 | 30 |

![Cylindrical environment](figures/S0_layout.png)
![Corrected warehouse geometry](figures/SWHL_layout.png)

Task: stationary estimator calibration → takeoff → fly to pickup → descend and attach → ascend with load → navigate to placement → descend and release → ascend → return home → land. Geometry is provided to the builder/evaluator only; navigation uses discovered surfaces. Warehouse fixture coordinates and workspace extents change with environment, not controller gains. Old warehouse station-placement debugging results are not part of the primary evaluation. See exact [S0 geometry](documentation/S0_geometry.json), [warehouse geometry](documentation/Warehouse_V2_geometry.json), and [station correction](documentation/Warehouse_V2_station_fix.txt).

## Ablation protocol

Ten matched controller modes, seeds 42, 43, 44 (Python sensor-noise seeds; not a guarantee of deterministic native Gazebo scheduling). Three repeats per mode per environment.

| ID | Mode | Obstacle allowance | Recovery | NLP |
|---|---|---|---|---|
| A0 | planner | none; no safety filter | no | no |
| A1 | distance | nominal obstacle distance | no | no |
| A2 | tightened | fixed robust | no | no |
| A3 | full | fixed robust | yes | no |
| A4 | full_nlp | fixed robust | yes | yes |
| A5 | cov_only | covariance, beta=1 | yes | yes |
| A6 | nis_only | 15 mm × beta | yes | yes |
| A7 | aca_no_recovery | ACA | no | no |
| A8 | aca_no_nlp | ACA | yes | no |
| A9 | aca_dhocbf | ACA | yes | yes |

A1/A2 jointly change the obstacle map, state and prediction allowances; this is not a one-factor isolation of each allowance. A7/A8/A9 isolate recovery and conditional NLP within ACA. All variants share the state estimator. Supplementary TV runs compare A4/A5/A6/A9, with injected NavSat position STD 10 → 50 → 10 mm over 20–30 s while KF R remains nominal. They are not pooled with the two primary stationary-noise datasets.

## Results

| Proposed A9 metric | S0 | Warehouse V2 |
|---|---:|---:|
| Mission success | 3/3 | 3/3 |
| Mean mission time | 57.04 s | 97.10 s |
| Mean 3D path | 21.49 m | 53.26 m |
| Mean minimum obstacle clearance | 20.41 cm | 16.85 cm |
| Mean position allowance | 10.57 mm | 10.51 mm |
| Empirical error coverage | 99.55% | 99.12% |
| Mean obstacle tightening reduction vs A4 | 12.67% | 12.86% |
| Sampled geometric violations | 0 | 0 |

S0: 30/30 missions completed. Warehouse: 29/30 completed (A3 seed 43 failed during final landing). Most baselines also completed without sampled violations; no superiority in mission success or collision avoidance is established. Same-trajectory replay shows ACA improves error coverage compared with covariance alone while retaining a smaller average allowance than the fixed comparator. No strict nominal-input acceptance witness was observed in the primary study. TV: A4/A5 completed 3/3 each, A6 0/3, A9 1/3, with recovery failures rather than recorded geometric violations. These negative results are preserved as supplementary findings, not hidden or used to retune the frozen baseline.

### Trajectories and animated playback

![S0 proposed playback](animations/S0_A9_aca_dhocbf.gif)
![Warehouse proposed playback](animations/Warehouse_V2_A9_aca_dhocbf.gif)

Each GIF overlays the three actual recorded COM trajectories for a controller. Playback is accelerated; it is not a Gazebo screen recording. All modes, including failed trials, are retained. [Animations](animations/), [S0 analysis](results/S0/), [warehouse analysis](results/Warehouse_V2/), [TV analysis](results/Time_Varying_Noise/) and [cross-scenario audit tables](results/audit/) contain figures, metric tables and analysis files. The static 3D plots represent logged flight paths. [Metric definitions](documentation/Metrics.md) explain the denominators and unavailable measurements.

## Reproduction on Ubuntu

Preserve the original project structure. The runner scripts are overlays on the full X500 project, not a standalone package installed by pip. The original `.venv` and external PX4 native model dependencies need to be restored locally. Gazebo Harmonic, Python 3.10, NumPy, SciPy, Gazebo transport/message bindings, and the native model resources are required. Use the actual `scripts/env.sh` and existing dependency/setup instructions; do not silently replace a dependency or controller file. Verify third-party licenses before redistribution. `PX4_DIR` (or `X500_OFFICIAL_MODELS`) must locate the external PX4 model tree. Do not start another Gazebo instance when running the batch scripts.

From the repository root in an initialized environment:

```bash
source scripts/env.sh
bash run_aca_s0_ablation.sh 3
bash run_warehouse_large_v2_ablation.sh 3
# Supplementary, not part of the primary nominal-noise study:
bash run_aca_tv_noise.sh 3
```

The S0 and corrected warehouse scripts generate separate `runs/` directories; raw ZIPs are archived before optional 3D plotting in the corrected warehouse runner. The existing scripts verify source hashes and policy equivalence. Preserve the original models, worlds, config files, mass audit, manifests and environment setup. `results/audit/source_hash_audit.csv` records source-file checks from the reported experiments. Original experiment archives should be provided as Release assets, not committed through normal Git. No raw archive is implied to be uploaded until verified on GitHub.

To regenerate animations (after installing numpy and Pillow in a separate suitable Python environment):

```bash
python3 tools/animate_trials.py --s0 /path/to/S0_RESULTS.zip --warehouse /path/to/WAREHOUSE_V2_RESULTS.zip --tv /path/to/TV_RESULTS.zip
```

## Limitations and research status

- Conditional Gaussian confidence coverage is pointwise; the NIS rule does not prove covariance correction under misspecification. Observed bound exceedances are retained.
- Partial LiDAR surface maps and constant 45-mm map allowance do not certify unknown/occluded obstacles. Native sensor noise and all prediction/terminal bounds are not established globally.
- Obstacle invariance is conditional and at sampled states; separate intersample conditions are necessary. Legacy altitude/workspace tightening has a 7.5-mm coefficient discrepancy retained for experimental comparability.
- Practical LQR terminal screening and backup revalidation are not a general recursive-feasibility proof. Landing/grasp transitions are outside the free-flight obstacle theorem.
- Contacts were not reliably measured; zero sampled geometric violations are not verified zero physical contacts. No hard real-time guarantee (maximum compute time exceeds 100 ms). Three trials per mode and two environments do not establish broad statistical generalization.
- No paper, manuscript source, or publication license is included by this documentation supplement. Source and third-party asset redistribution rights must be checked by the repository owner.

## Preservation policy

Keep the primary algorithm and experiment settings frozen for future comparisons. Keep negative and failed results. Record any later change to dynamics, sensing, geometry, uncertainty, controller or numerical tolerances in a new version, not by replacing the baseline silently. Raw logs contain flight, decisions, sensor records and maps; large data should be versioned as Release assets with checksums. The included plots and CSV files are derived data, not a replacement for raw logs. See [experiment protocol](documentation/S0_Protocol.md) and [original warehouse protocol](documentation/Warehouse_Protocol_original.md).
