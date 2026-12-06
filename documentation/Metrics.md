# Evaluation metrics and interpretation

Data are recorded at inner flight samples or safety decisions. The actual logged COM coordinates are used only for evaluation. Aggregate per-controller means and dispersion use three independent mission runs, with failed trials retained and missing data not converted to zero. Reference `results/audit/all_60_trials.csv`, `aggregate_all_metrics.csv`, `phase_metrics.csv`, the scenario-specific CSVs and analysis scripts for exact denominators and field definitions.

| Metric | Definition | Interpretation |
|---|---|---|
| Mission completion | completed trials / attempted algorithm trials | Full mission, including landing; not proof of safety |
| Duration | final minus initial simulation time | Failed runs are truncated |
| 3D path length | sum of Euclidean increments of true COM position | Failed runs are truncated |
| Minimum obstacle clearance | minimum geometric surface distance minus 0.40 m envelope | Sampled independent geometry, not physical contacts |
| Sampled safety violations | count of logged negative clearance or specified safety checks | Separate from actual physical collision |
| Position RMSE | sqrt(mean of squared Euclidean estimation error) | Post-calibration; phase-specific navigation errors also available |
| Maximum error | max norm of position estimation error | Distinguish true error from bound |
| Empirical coverage | 100 × count(error norm ≤ computed radius) / eligible samples | Not a mission-level confidence probability |
| Bound exceedance | count(error norm > radius) | Max exceedance = max(0,error-radius) |
| Mean allowance | arithmetic mean of computed radius, either at decisions or all eligible samples | Compare like denominators |
| NIS | innovation transpose × inverse innovation covariance × innovation | Nominal expected value 6 |
| Obstacle tightening | E_next + 0.30 E_current + 0.0225 E_previous | Fixed: 44.8375 mm; decision-time mean |
| Tightening reduction | 100 × (1 - mean ACA tightening / mean fixed tightening) | Not the same as radius reduction |
| Barrier residual | recorded actual or tightened predicted residual | Combined minimum may be governed by unaffected constraints |
| Same-state comparison | ACA minus fixed residual at identical state/map/reference | No claim of equal closed-loop trajectories |
| Recovery rejections | rejected candidate recovery checks | Not a count of unique flight failures |
| Backup cycles | logged selected backup decisions/cycles | See summary fields |
| Feasibility loss | algorithm filter failure / decision or trial count, as labelled | Do not treat infrastructure failures as algorithm failures |
| Intervention rate | interventions / completed decisions | Changes from nominal command |
| NLP acceptance | accepted independently checked prefixes / attempts | Solver convergence is separately recorded |
| Computation mean/P95/max | distribution of logged decision compute times | 100 ms deadline; synchronous sim |
| Deadline misses | count(compute time > 0.1 s) / eligible decisions | Not evidence of physical missed actuation |

Unobserved physical contacts, all-candidate acceptance ratios and full terminal residuals are not reconstructed from missing data. Same-trajectory uncertainty replay is an offline contrast, separate from independent closed-loop ablation. TV comparisons require accounting for truncation of failed trajectories. Prediction error against a 25 mm assumed padding does not by itself certify a full nonlinear prediction tube.
