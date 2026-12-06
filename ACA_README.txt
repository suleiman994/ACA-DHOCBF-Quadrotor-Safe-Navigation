ACA-DHOCBF — proposed S0 pilot on the successful V3 project.

Install in X500_V1_FullDynamics. Run: bash run_aca_pilot.sh
No PX4 or manual Gazebo launch. One S0 trial, seed 42 (same requested seed as V3).
The original V3 full_nlp mode is still available; existing V3 runs are untouched.

Change: adaptive position estimation allowance ONLY in obstacle distance barrier and
obstacle terminal screening. Keep the V3 rho=.15, planner, PD, map margin=.045 m,
prediction allowance=.025 m, LQR, terminal radius, NLP and legacy workspace/altitude
constraints unchanged. The latter retain their pre-existing limitations.

Pp = P[:3,:3]; ANIS = mean(last 25 post-calibration NavSat NIS values), 6 if none.
beta = sqrt(max(1, ANIS/6)); epsilon = beta*sqrt(chi2_3(.99)*lambda_max(Pp))
+ 2*norm(COM_offset)*sin(.01/2). The .01 rad lever-arm angle is assumed.
No upper cap: increased uncertainty is not silently discarded.
At each safety decision freeze epsilon_current, epsilon_history and
E_future = max(epsilon_current,epsilon_history)+.025 m for all predicted positions.
The latter is an assumed tube, not a propagated/certified covariance over the horizon.
For actual history use its recorded sensor-only radius; for predicted history use
E_future. Recheck stored backup against the newest bound and map every decision.
The 99% is a nominal per-estimate confidence level under conditional Gaussian
calibration; ANIS inflation is a heuristic, not a guaranteed calibration correction.
The conditional barrier argument requires every error bound, map coverage, the
initial barrier conditions, and feasibility of each step. No unconditional or
mission-level chance guarantee; no certified recursive feasibility.

Outputs: aca_samples.jsonl (sensor-only radius, actual error for evaluation only),
decision_inputs.jsonl (current/history/future allowances and paired nominal residuals),
summary.json (ACA stats), analysis/ACA_V3_COMPARISON.{json,csv}, ACA_allowance.png.
The comparison is descriptive, not statistical (one trial each).

Offline test: .venv/bin/python scripts/test_aca.py runs/EST_ABLATION_V3/S0_full_nlp_r01/mission
The archive contains only the new/modified pilot files, not Gazebo or the base project.
