# SWH – Warehouse generalization ablation (pre-TV)

Use the existing working `~/Downloads/X500_V1_FullDynamics` project in which the 30 S0 trials ran. No installation of a new simulator or changes to the controller are required. The patch does not overwrite any of the existing source files. It adds a separate scenario builder and runner. It rebuilds the four existing generated sensor-model overlays using the original builder and verifies their exact S0 SHA-256 hashes before running.

```
cd ~/Downloads/X500_V1_FullDynamics
unzip -o ~/Downloads/X500_ACA_WAREHOUSE_ABLATION.zip
bash run_warehouse_ablation.sh 3
```

One terminal. Close any previously running Gazebo instance first. Seeds 42, 43, 44; all ten original modes A0–A9; 30 independent fresh-world trials. An algorithm failure is a result and is kept. Infrastructure failures stop the runner; inspect the console and trial log and repeat the same command to resume without rerunning completed trials. Output: `runs/ACA_WAREHOUSE_ABLATION`; upload `~/Downloads/X500_ACA_WAREHOUSE_ABLATION_RESULTS.zip`. Raw results are zipped before optional figures; 3D import failures cannot destroy results. The new world `worlds/est_ablation_SWH.sdf` and its geometry are included in the archive. No time-varying noise scripts are used. Original S0 code and models must match the hashes from the completed S0 ablation results. If there is a mismatch, do not bypass the check; restore the original baseline first.

## Geometry and mission
SWH is a custom warehouse with four loaded storage racks and three stacked-carton/pallet storage blocks, no cylindrical obstacles. Existing room walls, mission tables, payload and pickup/place coordinates remain untouched. Home changes to (-3.65,-1.65) m. The nominal mission is takeoff, fly to pickup, pick the same 100 g payload, fly loaded to placement, release, return home and land. A central rack blocks direct pickup-to-place travel. The clear southern cross aisle has width 1.35 m, above the original planner's 1.06 m nominal clearance threshold. All obstacle collision shapes are exact rectangular prisms of height 3.5 m, with flush visual tiles depicting fully packed rack beams/posts/cartons. This is a warehouse-style 2.5D abstraction, not an open mesh of empty shelving; no overflight or under-rack motion is intended. Physical tables and payload are retained from the original world. No external downloaded assets are required.

## Controls and mathematics
All original A0–A9 variants, state estimator, Gaussian injection, dynamics, safety radii, margins, barrier coefficients, NLP and recovery implementation remain byte-identical to the pre-TV S0 reference. Existing ground-truth evaluator and abort remain identical in all modes. Warehouse obstacle coordinates enter the world generator and evaluator only; the controller continues to use online LiDAR and estimated state. No proof assumptions are strengthened or guarantees added. Preserve the conditional proofs and report limitations rather than redefining the proposed method.

## Checks performed
`WAREHOUSE_GEOMETRY_PREFLIGHT.json`: original A* with complete synthetic quantized obstacle surfaces, offline only, shows geometric routes for all three navigation legs. Not a flight trace, and not a proof of online mapping or closed-loop feasibility. Visual partition bounding boxes/volume checked numerically. Python compilation and shell syntax verified. The local environment does not have the user's Gazebo/PX4 installation; the actual generated world and full 30-run simulation have not been executed here. The runner verifies all source hashes and generated model hashes against the real S0 reference before the first trial. It also runs the original ACA numerical ablation tests. Existing mission contact telemetry limitations remain.

## Analysis
Report all variants, failure categories, all 30 trajectories, actual safety envelope clearance, CBF residuals, coverage/violations, uncertainty tightening, interventions, recovery, mission completion/time/path, computation and NLP diagnostics. Distinguish empirical safety from the common ground-truth abort, and incomplete trajectories from successful mission time/path. Report absent contact data as unknown, and non-applicable metrics as missing. Compare to S0 without tuning on SWH. SWH is one new environment, so generalization evidence is limited to the evaluated layouts, not all warehouses. TV data are retained separately as a later stress test.
