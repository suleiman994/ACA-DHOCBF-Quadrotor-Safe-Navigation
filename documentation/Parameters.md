# Frozen pre-TV configuration

This is a technical baseline for the S0 and corrected SWHL V2 runs. Geometry differs; uncertainty settings and controller parameters do not. Inspect native SDF and implementation files for exact asset-specific settings. `mass_audit.json` is the nominal rigid-body mass audit; its original 30 Hz NavSat entry predates the experiment overlay that sets NavSat to 25 Hz.

| Model / component | Value / definition |
|---|---|
| State | 17 stored components: COM position, velocity, unit quaternion, body angular velocity, 4 rotor speeds; 16 local DOF |
| Rotor coordinates relative to base (m) | (0.174,-0.174,0.06), (-0.174,0.174,0.06), (0.174,0.174,0.06), (-0.174,-0.174,0.06) |
| Rotor reaction signs | -1,-1,+1,+1 |
| Gravity | 9.81 m/s² |
| Loaded / unloaded mass, inertia, COM | `mass_audit.json` (nominal, centered rigid 0.1 kg load) |
| Inner / safety / RK4 / native step | 0.02 / 0.1 / 0.005 / 0.001 s |
| PD velocity reference | sat norm at 0.85 m/s of 1.2 × position error |
| PD acceleration reference | component clipping of 2.2 × velocity error to ±2 m/s² |
| Position estimator | 9-state linear KF of position, velocity, world-frame acceleration bias |
| Initial covariance | diag(0.03² I3, 0.06² I3, 0.08² I3) before startup calibration |
| KF process tuning | acceleration 0.18 m/s²; bias RW coefficient 0.015; numerical floor 1e-10 on first six states |
| Measurement R | diag(0.01² I3,0.025² I3) |
| Attitude fusion | SO(3) rotation propagation; correction gain 0.12; orientation perturbation STD 0.003 rad |
| Sensor rates | IMU 250 Hz; NavSat 25 Hz; LiDAR 10 Hz |
| LiDAR usable range | 0.15–3.5 m; configured range STD 0.005 m where noise element exists |
| Map / A* | 0.04 / 0.06 m grid; 8-connected; 0.53 m planner clearance; approximately 0.02 m segment checks |
| Workspace COM half extents | S0 (4.35,3.95) m; SWHL (7.425,5.525) m |
| A* search half extents | S0 (4.20,3.80) m; SWHL (7.275,5.375) m |
| Altitude COM bounds | 0.22–1.95 m in free flight |
| Obstacle / legacy altitude-workspace decay | (0.15,0.15) / (0.35,0.35) |
| UAV radius / map / fixed estimate / prediction | 0.40 / 0.045 / 0.015 / 0.025 m |
| Inter-sample + chord padding | 0.008 + 0.0013 m |
| ACA pointwise confidence / NIS window | 0.99 / 25 innovations; 6 measurement dimensions |
| COM rotation allowance | 0.01 rad assumed |
| Nominal candidate set | 17 nonlinear rollouts per safety decision when needed |
| LQR state | 16-component local hover error, rotor error divided by 100 |
| Recovery horizon | 60 × 0.1 s; practical weighted radius 0.25, allowance 0.05 |
| Assumed contraction and disturbance | 0.99 / 0.0015 in weighted norm; not certified |
| NLP | 12 × 0.1 s; four 3-step control blocks; SLSQP maxiter 8; ftol 1e-5; constraint tolerance 1e-8 |
| Mission cruise / pickup / placement base altitude | 1.5 / 1.02 / 1.04 m |
| Trial seeds | 42,43,44 |

See `results/audit/lqr_reconstructed.json` for reconstructed numerical gains and Riccati matrices, `results/audit/*manifest.json` for the exact archived experimental manifests, `documentation/S0_geometry.json` and `documentation/Warehouse_V2_geometry.json` for actual environment geometry. The full code and local native models are the implementation authority.
