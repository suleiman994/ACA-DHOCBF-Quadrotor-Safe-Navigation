# Crowd commissioning revision: takeoff only

**Status:** not a completed research framework. The original Gazebo result is a filter rejection at 2.641 s, not a crash. This revision isolates the launch problem and retains the original room, cylinder positions/motions, native motors, full nonlinear plant, nominal controllers, safety envelope, altitude bounds, and 0.1/0.02 s sampling. Do not mix results with previous configurations. Do not run the full benchmark yet.

## Recorded failure

The attached replay fixture is the first `nominal_shadow_rejection` record from the uploaded CROWD_FULL_PILOT. Track 1 at (-3.04936,-0.71910) corresponds (evaluation only) to the fixed cylinder at (-3.05,-0.72). Its observed distance from the COM is 0.89910 m and the radius sum is 0.64 m. Only two scan timestamps were processed; all six tracks were classified moving/unconfirmed. All 17 candidate immediate checks failed. The nominal residual was -0.0793824 m^2. The logged rejection computation was 0.12113 s. No backup candidate was executed or terminal member observed. No physical contact telemetry was received; do not infer zero collisions from missing telemetry.

## Changes

1. Replace independent time-sample obstacle center/velocity error bounds by a common center error and a common velocity error, plus independent bounded acceleration remainder and predicted robot position error. Position-tube and intersample errors are kept separate. Obstacle DHOCBF factors are explicitly changed from (0.65,0.55) to (0.35,0.35); altitude gains are unchanged from the commissioning fix. The actual residual logger uses the new factors. Neither physical clearance nor model-error margins are reduced. Different factors define different admissible sets and cannot be used to compare against historical runs without re-running the baselines.
2. Collect ground scans for at least 1.2 s; a stationary candidate requires >=7 fitted measurements over >=0.9 s and observed excursion <=0.045 m. Evidence of movement sets a sticky dynamic label. A stationary label remains an empirical class hypothesis, not a proof of future motion. No true obstacle coordinates are used for classification.
3. Nominal acceptance checks DHOCBF. Backup rollouts check direct tightened geometric clearance (including chords and altitude/workspace constraints), not every DHOCBF recurrence. The latter is sufficient, not necessary, for nonnegative physical clearance; a backup step is evaluated against the geometric check and the actual DHOCBF residual is still recorded separately. This is a change in methodology, not a formal robust recursive-feasibility proof. A return to nominal requires a fresh DHOCBF check. LQR equilibrium reference search is modestly extended. Terminal dwell is tested over a full segment, but only for a finite 0.5 s dwell.
4. The ground launch preview uses a full-model approximate unilateral-contact projection, followed by a check of the predicted handoff state against the **current** measured scan. It is a launch readiness heuristic, not a forecast guarantee. The actual handoff is re-checked with fresh LiDAR. An aged-track preview using no future observations found no feasible launch window in the tested synthetic interval. Waiting on the ground is logged separately. No hidden future scan is fed into the live controller. If the preview fails for 12 s, the test terminates without launch. During the contact part of takeoff the tracker continues updating; no hybrid contact certificate is claimed.

## Conditional lower-bound derivation

Let d_j = p_hat_j-o_hat_j, t_j be the local time relative to the center of the three-sample stencil, and let r_j be the relative-position remainder after common errors e,w. Suppose ||e||<=E, ||w||<=W, ||r_j||<=R_j. Then true relative positions are d_j-e-t_j w-r_j. For coefficients c_j (h, psi1 or psi2), define C_l=sum_j c_j t_j^l and A_l=sum_j c_j t_j^l d_j. A sufficient lower bound on sum_j c_j (||d_j-e-t_j w-r_j||^2-D^2) is

```
nominal - 2 E ||A_0|| - 2 W ||A_1||
+ min(0,C_0) E^2 + min(0,C_2) W^2 - 2 E W |C_1|
- sum_j |c_j| [2 (||d_j||+E+|t_j| W) R_j + R_j^2].
```

This follows by expansion, Cauchy-Schwarz, and bounding each remainder term. With bounded acceleration `R_j` includes 0.5 a_max t_j^2 and the assumed position-tube error for future robot states. E,W are propagated using acceleration and speed bounds. For rho1=rho2=.35, psi2=h_next-.70*h+.1225*h_prev. If h and psi1 are initially nonnegative and the true psi2 remains nonnegative, sampled invariance follows inductively. The error bounds, track association and class hypotheses must be valid for the bound to apply.

## What was actually tested

* Recorded state replay: corrected immediate DHOCBF residual +0.0553166; immediate check passes, full candidate still rejects the exact unconfirmed six-track state. A search over 1680 additional candidate/ref combinations did not find a valid backup on that exact recorded state; this is not a proof of infeasibility over all possible policies.
* Simplified offline sensor generator: cylinders rendered as ray intersections (no Gazebo, no tables/wall return model, identity orientation during launch); track data delivered through the scan-only tracker. Approximate contact launch preview becomes ready at 10.4 s, first free-flight entry after 0.54 s, settled at 13.54 s, base altitude 1.55515 m, no actual backup execution. `scripts/replay_crowd_takeoff.py` reproduces this test and recorded replay.
* A subsequent offline navigation attempt with synthetic scans showed no progress from Home through t=33.64 s. Therefore no full-mission pass is claimed and no full benchmark is recommended. The nominal filter can prefer braking/hover indefinitely while retaining a finite recoverability option. Robust safety does not imply liveness.
* Standard existing offline tests passed. Gazebo integration NOT tested in this environment.

## One Gazebo test only

Close any existing Gazebo. In FullDynamics root, extract this archive then run:

```
bash run_crowd.sh --out runs/CROWD_TAKEOFF_CHECK --suite pilot_takeoff --repeats 1
```

This runs PD + correlated DHOCBF + candidate LQR geometric backup checks. It stops after the takeoff settles (or rejects) and reports `TAKEOFF_PILOT_COMPLETED_UNCERTIFIED`, not mission completion. Gazebo is closed by the runner after the test. If no feasible window exists, the UAV remains grounded and the diagnostic records the rejection. Any later actual handoff rejection is a failed pilot, not a successful recovery. No physical flight deployment.

## Remaining research blockers

A practical terminal ellipsoid cannot be called robust invariant until its contraction and disturbance bound are validated and an infinite-horizon refuge (or controlled-invariant terminal policy in the augmented robot/obstacle state) is established. Bounds on obstacle speed/acceleration alone do not imply that arbitrary moving cylinders will never enter a hover location. Information consistency, occlusion, stale tracks and unknown-obstacle coverage, multi-step model error, hybrid ground/grasp transitions, and real-time deadline handling remain open. The assumed terminal error 0.0015 P-norm is unvalidated and previous observed error 0.1251 exceeds its sufficient budget. A genuine solution needs a different terminal/recovery design and progress mechanism, not another random adjustment. A known structural motion-corridor prior or protected refuge is one possible additional assumption, which must be agreed and disclosed before use. The present revision does not add such a prior.
