# Stage 2 — Geometry-independent safety kernel (offline)

## Scope
Preserves the successful static-cylinder baseline. No production controller, planner, environment, LQR, or Gazebo files are changed. The new kernel is an offline reference, not an integrated flight release. `audit_metrics.py` reproduces the successful-run metrics; `null` denotes an unmeasured quantity. The previous 416-point feasibility slice gives 214/416 candidate recoveries (51.44%); among the 384 initially admissible cases, 214/384 (55.73%); among 272 one-step feasible cases, 214/272 (78.68%). These are discrete library-search statistics, not certified volumes or whole-state-space probabilities.

## Geometry
For a fixed closed forbidden cover B containing the true planar obstacle set and workspace exterior, define h_B(p)=dist(p,B)-r, r=0.4 m. It is safe for an enclosing disk of radius r when h_B>=0 (tangency allowed; require positive margin for strict separation). Applicable to vertically extruded obstacles throughout the flight height band; separate altitude/fixture/contact constraints remain necessary. Distance to a nonempty closed set is 1-Lipschitz by the triangle inequality. `ObstacleCover` supports circles with independent radii, rectangles and simple polygons; `CertifiedGrid` includes all non-certified cells and the exterior in B. A cell must be independently certified wholly free before marking it free. A point cloud or one ray alone does not prove this. No true geometry may enter an eventual online controller. Synthetic geometry is used only in tests.

## Discrete barrier and error bounds
Use fixed B for the full history [k-1,k,k+1]. For errors ||p_j-p_hat_j||<=e_j, the true h_j is in [h_hat_j-e_j,h_hat_j+e_j]. Define matrix A with rows (0,1,0), (-rho1,1,0), (rho1*rho2,-rho1-rho2,1). Then A h >= A h_hat - |A| e componentwise. For rho1=rho2=0.35, the third lower bound is h_hat_next-0.7*h_hat_now+0.1225*h_hat_prev-e_next-0.7*e_now-0.1225*e_prev. Checking only lower bounds for all h in the signed recurrence is unsound. With initial h and psi1 nonnegative and psi2 nonnegative each step, psi1_next>=rho2*psi1 and h_next>=rho1*h; induction gives sampled safety. This is a conditional sufficient constraint, not a guarantee of feasible control. Its numerical units are meters, not the original squared-distance units.

## Intersample
Subdivide a predicted segment into m equal pieces. For each midpoint q, every point on that piece lies within length/(2m) of q. Thus min h(q)-length/(2m)-e_position-e_curve is a lower bound over the actual continuous segment if the position and curvature bounds hold. The curvature term may be A_max*dt^2/8 for a bounded-acceleration trajectory relative to its true endpoint chord. Bounds must be validated for the actual plant; use correct time step. `segment_lower` implements this inequality.

## Terminal geometric compatibility
For a fixed reference p_f, if all three history positions are in a ball of radius delta about p_f, sufficient conditions are h_f>=delta, (1-rho1)h_f >= (1+rho1)delta, and (1-rho1)(1-rho2)h_f >= (1+rho1+rho2+rho1*rho2)delta. For rho1=rho2=.35 the last coefficient ratio is 4.313609... (1.8225/.4225). Position radius must be derived from an invariant full-state tube (including intersample motion) and augmented history. These inequalities do not establish terminal dynamics invariance. Input constraints, altitude, contact transitions and load modes require separate proof.

## Information consistency and recursive feasibility
If every certified free cell remains truly free in a static environment, monotone expansion F_old subset F_new implies distance to the forbidden cover cannot decrease. However the DHOCBF recurrence has a negative current coefficient; a change in map can lower psi2 even if h increases. Store the barrier version with the feasible policy/tube. Continue to use the old map witness (known safe) until a new policy with all history constraints evaluated consistently on the new map is verified. This provides an information-consistency mechanism under correct monotone certificates, not proof that an arbitrary LiDAR mapper satisfies them. For nominal recursive feasibility, shift a feasible stored policy and append invariant terminal feedback. For robust recursive feasibility, shift a robust tube satisfying all constraints for all disturbances and append robust terminal feedback. No certified plant-wide error set or practical invariant terminal set is available yet. No claim of novelty is made.

## Tests and run
From project root after unzipping:

```
.venv/bin/python research_geometry/audit_metrics.py runs/STATIC_CROWD_V1_FIX/crowd_PD_robust_r01/mission
cd research_geometry
../.venv/bin/python test_geometry.py
```

Tested in container with Python/NumPy: exact mixed-geometry examples; 2,000 random interval checks; 300 segment checks (sampled comparison); 500 synthetic certified-grid checks. Numerical checks are not formal floating-point certificates. No Gazebo trial was executed.

## Next integration gates
1. Validate a conservative LiDAR free-space certificate (sensor coverage, occlusion, pose and range error, minimum obstacle feature size; unknown is blocked). Verify geometry-dependent clearance for all obstacles and fixtures independently.
2. Couple planner and DHOCBF to the same versioned map; handle goal/fixture contacts separately. Keep original cylinder baseline unchanged.
3. Verify terminal contraction for full nonlinear sampled LQR, both load modes; validate local and path-wide uncertainty bounds; account for deadlines. Existing observed weighted error violates assumed bound, so robust certification remains open.
4. Compare PD+planner vs one-step DHOCBF vs proposed recovery policy using identical initial conditions, maps and actuator limits. Include near-wall approach velocity, nominal interruption, forced unsafe nominal, new map discovery, and boundary tests. Use paired repeats, independent ground-truth safety evaluation, and log recovery episodes and solver failures separately.
5. Implement literature benchmarks after fixing definitions and assumptions; do not treat published results on different plants as direct comparisons.
