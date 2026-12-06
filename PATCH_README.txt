X500 startup commissioning patch (not a validated flight release).
1. Keep old trial. Extract this archive in X500_V1_FullDynamics.
2. Run .venv/bin/python audit_takeoff_failure.py runs/EST_ABLATION_PILOT/S0_full_nlp_r01/mission
   This audit replays the old logged estimated state on the existing full-model dependencies. The JSON is saved inside the old trial mission folder. No Gazebo required.
3. Run .venv/bin/python scripts/test_stationary_startup.py
4. Run bash run_estimated_ablation.sh --out runs/EST_ABLATION_STARTUP_V2 --suite pilot --scenario S0 --mode full_nlp
   New folder required because source manifest changes. Do not run matrix yet.
5. Inspect summary.json, startup_calibration.json, raw_sensor_trace.jsonl, failure_filter_details.json (if filter failed), and takeoff_failure_audit.json from original trial.
Changes: sensor-only startup reset after measured stationarity (gated); reset bias using stationary world acceleration; collect raw processed IMU/NavSat; preserve old full-run error metrics and add post-calibration metrics; preserve all CBF and recovery constraints; record rejection counts even on exception. The startup gate is an engineering assumption and its thresholds are not a safety proof. Does not correct sensor extrinsics or unknown native noise. No true state supplied to control. The existing Gazebo bridge, benchmark.py, cylinder_candidate.py, and reference data are required for full audit and live test. Neither live Gazebo nor actual-model audit was executed in the assistant environment.
