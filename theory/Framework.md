# Mathematical formulation

## Physical predictor

Let $p,v,q,\omega,\Omega$ denote COM position, velocity, unit quaternion, body angular rate and four rotor speeds. $R=R(q)$, $e_3=(0,0,1)^T$.

$$\dot p=v,\quad m\dot v=R e_3\sum_i k_f\Omega_i^2-mg e_3,\quad \dot R=R[\omega]_\times.$$

$$J\dot\omega=\tau-\omega\times J\omega,\quad \dot\Omega_i=(u_i-\Omega_i)/\tau_i.$$

For rotor location $r_i$ relative to COM, torque is $\sum_i r_i\times(k_f\Omega_i^2 e_3)+s_i k_m\Omega_i^2e_3$. Nominal motor lag switches between 0.0125 and 0.025 s. RK4 with quaternion renormalization predicts trajectories. This rigid model approximates native Gazebo; motor drag, attachment transitions and contact need not match exactly. The nominal reference is $v_d=\mathrm{sat}_{0.85}(1.2(g_w-\hat p))$, $a_d=\mathrm{clip}(2.2(v_d-\hat v),-2,2)$ componentwise for acceleration. The existing geometric attitude/motor allocation cascade maps the reference to rotor commands.

## State estimator

Attitude is estimated separately on SO(3); measured specific force is rotated into the world frame and combined with gravity. Conditional on the calculated acceleration input, the translational state $s=[p_b,v_b,b_a]^T$ has linear dynamics. With sensor interval $T$:

$$F=\begin{bmatrix}I&TI&-T^2I/2\\0&I&-TI\\0&0&I\end{bmatrix},\quad B=\begin{bmatrix}T^2I/2\\TI\\0\end{bmatrix},\quad H=[I_6\;0].$$

$$\hat s^-=F\hat s+B a,\quad P^-=FPF^T+Q,\quad Q=B(0.18^2 I)B^T+\mathrm{diag}(10^{-10}I_6,0.015^2 T I_3).$$

$$\nu=z-H\hat s^-,\; S=HP^-H^T+R,\; K=P^-H^TS^{-1},\quad \hat s^+=\hat s^-+K\nu.$$

$$P^+=(I-KH)P^-(I-KH)^T+KRK^T.$$

This is not a linearization of the full quadrotor plant and does not propagate full attitude-position cross-covariance. Base state is converted to COM using the mass-mode lever arm.

## Uncertainty and robust barrier

A correctly calibrated conditional Gaussian position error has squared Mahalanobis norm chi-square with 3 degrees of freedom. The Rayleigh bound gives $\|e\|^2\le\lambda_{\max}(P_p)e^TP_p^{-1}e$, so the enclosing nominal 99% radius is $r=\sqrt{11.34486673\lambda_{\max}(P_p)}$. The rolling NIS mean over 25 innovations gives $\beta=\sqrt{\max(1,\bar\eta/6)}$, and the COM radius is $\epsilon=\beta r+2\|c\|\sin(0.01/2)$. This inflation is a heuristic consistency response, not a calibrated guarantee for incorrect covariance.

LiDAR endpoints projected into XY are quantized to surface cells. $d_{\mathcal M}(p)=\max(0,\min_i\|p_{xy}-c_i\|-0.04/\sqrt2)$ is 1-Lipschitz. $\hat h=d_{\mathcal M}(\hat p)-0.40-0.045$. For $\rho_1=\rho_2=0.15$, define $\psi_{1,k}=h_k-\rho_1 h_{k-1}$ and $\psi_{2,k+1}=\psi_{1,k+1}-\rho_2\psi_{1,k}$. Expanding gives $h_{k+1}-0.30h_k+0.0225h_{k-1}$. Using $|h_j-\hat h_j|\le E_j$ and the triangle inequality yields the sufficient tightened condition:

$$\hat h_{k+1}-0.30\hat h_k+0.0225\hat h_{k-1}-E_{k+1}-0.30E_k-0.0225E_{k-1}\ge0.$$

Here $E_{k+1}=\max(\epsilon_k,\epsilon_{k-1})+0.025$. The margin is held fixed during a solver evaluation. If the error assumptions hold, the true second-level residual is nonnegative. With $h_0\ge0$, $\psi_{1,0}\ge0$, feasible controls and compatible map snapshots, induction yields $\psi_{1,k+1}\ge\rho_2\psi_{1,k}\ge0$ and $h_{k+1}\ge\rho_1h_k\ge0$. Physical obstacle coverage and intersample movement bounds are separate assumptions. For the same nominal candidate, fixed-minus-adaptive tightening equals the improvement in obstacle residual; monotone admissible-set inclusion requires all relevant ACA margins no larger than their fixed counterparts. No strict improvement follows without a witness candidate.

## Recovery and NLP

Linearize the hover dynamics in a 16-dimensional local error $\xi=[p-p_r,v,e_\theta,\omega,(\Omega-\Omega_h)/100]$. Discrete LQR solves the DARE, with $K=(R+B^TP_LB)^{-1}B^TP_LA$, and the local motor correction is $-100 K\xi$. A recovery rollout checks the nonlinear predictor and terminal screen. For $P_L=L^TL$, the weighted terminal ball implies position radius $r_P\|S_p L^{-1}\|_2$, where $S_p$ selects position. The assumed weighted contraction condition $\lambda r_P+\bar w\le r_P$ is only sufficient if contraction and disturbance estimates hold; the implemented 0.99, 0.25, 0.0015 values satisfy the arithmetic but do not prove the nonlinear set is invariant. Stored backup revalidation can fail after estimation/map updates.

When predicted progress is small, the optional SLSQP uses 12 safety blocks over 1.2 s and 4 piecewise constant acceleration vectors. The search minimizes tracking, reference acceleration deviation and terminal velocity error, subject to prediction, input and safety checks. The accepted prefix is independently checked with recovery. Solver success and accepted prefix are different metrics. See implementation `scripts/estimated_filter.py`, `scripts/estimated_aca.py` and `scripts/full_model.py` for exact objective and policy.

## Proof status

See [Mathematical_Proofs.md](Mathematical_Proofs.md). Conditional confidence ball, robust lower bound, sampled invariance and monotonicity are analytical results under stated assumptions. The actual nonlinear recursive feasibility, mission-level probability, map coverage and native physical contact safety are not certified. Legacy altitude/workspace tightening uses an inconsistent obstacle coefficient, retained as an explicit limitation rather than retroactively changing the study.
