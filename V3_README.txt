X500 V3: map-barrier feasibility correction, on top of installed Startup V2.

Install in existing X500_V1_FullDynamics directory. No Gazebo world, sensor, LQR,
error bounds, physical radius, map resolution, or prediction/recovery horizon changes.
Only the map distance DHOCBF coefficients for B2-B5 change: rho1=rho2=.15.
Legacy altitude/workspace constraints and B1 cylinder controller retain .35.
The common evaluator distance residual is updated to .15 for all six modes, so do
not pool V1/V2 residual statistics with V3. Re-run all variants for final results.

Design: nominal planner map distance .53 m, UAV radius .40 m, map allowance .045 m
=> h_ref=.085 m. Future per-sample distance error E=.015+.025=.04 m. A constant
predicted h needs (1-rho)^2*h >= (1+rho)^2*E for robust second-level residual.
Thus rho <= (sqrt(h/E)-1)/(sqrt(h/E)+1) = .1863 approx. Choose .15.
This is a weaker decay constraint, not a reduction of physical safety radius or
assumed errors. It is a sufficient static screening condition, not a guarantee of
feasibility along all trajectories. All robust recovery checks remain enabled.

Offline results: both saved failed states replayed using uploaded full_model and
benchmark functions, recorded maps, estimated state and nominal command. B2-B5
accepted. B4/B5 found 6-step recovery. Nominal-model V2 takeoff completed in 26
blocks with frozen map, no new sensor errors and the same prediction model as
plant. Missing unused standalone reference_plant / backup_mission imports were
stubbed for local offline replay only; no stubs included in the patch. No live
Gazebo execution or full mission validation. No certificate of invariance or
recursive feasibility; previously assumed error bounds still need validation.

Run from existing project directory:
  bash run_estimated_ablation.sh --out runs/EST_ABLATION_V3 --suite pilot --scenario S0 --mode full_nlp
