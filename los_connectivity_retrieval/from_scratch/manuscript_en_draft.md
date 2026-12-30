# Communication-Free Opportunistic Multi-Robot Retrieval With Witness-Relaxed Line-of-Sight Connectivity Control

## Abstract

Opportunistic retrieval of scattered mobile robots in radio-denied environments requires a leader robot to sweep a workspace, activate waiting teammates upon visual contact, and guide the growing multi-hop team back to a recovery zone using only local line-of-sight (LOS) measurements. Existing connectivity controllers typically rely on wireless graph state exchange, prescribed geometric formations, stored spanning-tree parent pointers, or axle-center nonholonomic projections that stall when obstacle gradients act orthogonal to robot headings. This paper develops a four-module traditional control architecture in which only the leader may access a static occupancy map offline for route planning, whereas all followers remain strictly map-free, wireless-communication-free, formation-free, and parent-tree-free. First, an edge-local noise-regularized uniform robust exact differentiator (URED) estimates relative neighbor velocities from noisy range-bearing measurements without inter-robot packet transmission. Second, a scale-invariant stateless Smooth LoS-Gabriel (LGG) graph reconstruction evaluates dimensionless distance-occlusion edge stress and smoothly relaxes high-stress diagonal chords whenever a locally certified two-hop witness provides a lower-stress relay. Third, a protrusion-gated visibility-pivot transport law steers followers around nonconvex doorway corners without map access while coupling LGG weights into witness-relaxed control barrier functions (CBFs). Fourth, a near-identity look-ahead offset-point diffeomorphism maps unicycle linear and angular velocities onto a full-rank planar control vector inside a unified two-dimensional convex CBF quadratic program (CBF-QP), paired with path-locked leader speed pacing. Under explicit standing assumptions A1--A8, we establish exact connected-component equivalence between the physical LOS graph and the stateless Smooth LGG subgraph, forward invariance of un-relaxed critical LOS bridges and physical collision margins, finite-time opportunistic activation, and common-Lyapunov switching-Laplacian input-to-state stability (ISS) into a compact recovery neighborhood. Multi-seed differential-drive simulations across an open workspace ($n=20$ seeds, 6 followers), a nonconvex obstacle stress scene ($n=20$ seeds, 6 followers), and a full-scale $30\,\mathrm{m}\times 22\,\mathrm{m}$ mapped multi-room office ($n=10$ seeds, 7 followers) achieve 100.0% follower discovery, 100.0% return-phase physical and Smooth LGG connectivity, and strictly positive robot-wall and inter-robot safety margins across all 50 primary benchmark episodes, with zero-slack 2-D CBF-QP feasibility averaging 100.0%, 98.97%, and 86.04%, respectively, whereas an unconstrained transport-only comparator loses 100.0% of return-phase connectivity in the mapped office. Scope conditions, conditional QP feasibility diagnostics, and hardware transfer limitations are reported explicitly.

## Index Terms

Communication-free multi-robot systems, line-of-sight connectivity, stateless graph reconstruction, control barrier functions, nonholonomic mobile robots, opportunistic retrieval.

![Closed-loop information flow of the proposed four-module communication-free retrieval architecture. Only leader $0$ accesses a static map offline; followers $1,\dots,N_f$ execute purely local noisy LOS sensing, noise-matched URED relative velocity estimation, stateless Smooth LoS-Gabriel (LGG) weight evaluation, visibility-pivot transport, and witness-relaxed 2-D diffeomorphic offset-point CBF-QP realization.](results/connectivity_architecture.pdf){width=0.98\linewidth}

## I. Introduction

Search, inspection, and asset-recovery missions in subterranean tunnels, indoor facilities, or electromagnetically contested zones frequently exhibit both communication denial and severe information asymmetry. A single mission-capable leader robot may possess an offline floorplan to patrol a large structure and return to an extraction zone, whereas dormant or stranded follower robots distributed at unknown locations possess neither wireless transceivers nor environmental maps. In such radio-silent deployments, a follower can detect and coordinate with nearby teammates solely when an unobstructed optical or range-bearing line-of-sight (LOS) ray connects them. Executing multi-robot retrieval therefore hinges on assembling, reshaping, and preserving a leader-rooted multi-hop LOS network dynamically as teammates are discovered and guided through narrow corridors and $90^\circ$ doorway turns.

Preserving multi-hop LOS connectivity during nonconvex indoor retrieval exposes four coupled control bottlenecks that are rarely addressed simultaneously in existing literature:

1. *Topological chord lock-in around nonconvex corners:* Potential-field and barrier-based connectivity controllers that enforce hard range and visibility bounds on every initially active edge [@l01; @l02; @l03; @l06; @l26; @liang2026visibility] trap the team when turning around pillars or room partitions. A diagonal visual chord across a corner rapidly loses obstacle clearance even when an intermediate relay robot already forms a safe two-hop bridge around the corner. Conversely, discrete spanning-tree or mobile-access-point switching rules [@l04; @l05; @l07; @l08] require packet-level handshake protocols, topology memory, and anti-cycle arbitration incompatible with zero-communication sensing.
2. *Communication-free relative velocity estimation under sensor noise:* Second-order damping and barrier Lie derivatives require relative neighbor velocities, yet radio silence precludes velocity broadcasts. Classical sliding-mode differentiators [@cruz2011uniform] amplify discrete-time range-bearing noise into high-frequency chattering if sign-regularization thresholds are mismatched to the sensor noise floor.
3. *Map-free follower corner trapping:* Standard Laplacian consensus pulls followers along straight Euclidean chords toward visible neighbors. Around $90^\circ$ doorway jambs, Euclidean attraction points directly through solid walls, pinning map-free followers against wall pockets or stalling them behind the leader.
4. *Nonholonomic axle-center CBF singularity:* Imposing spatial barrier derivatives directly on a differential-drive axle center $\dot p_i = v_i[\cos\theta_i,\sin\theta_i]^{\mathsf T}$ collapses the instantaneous control authority onto a one-dimensional heading ray. Whenever an obstacle or LOS-clearance gradient becomes nearly orthogonal to $\theta_i$, the scalar speed coefficient $(\nabla_{p_i} h)^{\mathsf T} t_i \to 0$, inducing artificial QP infeasibility and abrupt braking even though rotational steering $\omega_i$ could immediately rotate the robot clear of the boundary.

This paper resolves these four bottlenecks within a unified, purely traditional closed-loop architecture (Fig. 1) requiring zero wireless communication, zero follower maps, zero prescribed geometric formation offsets, zero stored parent pointers, and zero reinforcement-learning policies in the control loop. Each active robot estimates neighbor motion locally via a noise-matched semi-implicit URED observer and computes scale-invariant $C^1$ Smooth LoS-Gabriel (LGG) weights over its active visible neighborhood. Rather than treating graph sparsification and barrier safety as competing layers, we embed the continuous LGG weights directly into *witness-relaxed CBFs* whose relaxation slack $M_a(1-w_{ij})$ vanishes identically on un-relaxed critical bridges ($w_{ij}=1$) while smoothly releasing redundant diagonal chords ($w_{ij}\to 0$) once a lower-stress two-hop relay is locally certified. To navigate nonconvex indoor geometry with differential-drive vehicles, a protrusion-gated visibility-pivot transport law bends nominal attraction around occluding doorway tips, and a near-identity look-ahead offset-point diffeomorphism $q_i = p_i + \ell t_i$ ($\det M(\theta_i)=\ell>0$) realizes all obstacle, inter-robot, range, and $C^\infty$ log-sum-exp LOS-clearance barriers simultaneously in a two-dimensional $(v_i,\omega_i)$ convex QP.

The main contributions of this work are fourfold:

1. *Asymmetric-information opportunistic LOS retrieval formulation:* We formalize radio-silent multi-robot discovery, multi-hop corner transport, and recovery under strict follower map/communication denial without prescribed formations or parent trees (Section III).
2. *Stateless Smooth LoS-Gabriel reconstruction and witness-relaxed CBF coupling:* We design a scale-invariant $C^1$ two-hop witness weighting rule over a $C^\infty$ log-sum-exp segment-clearance field and couple it with witness-relaxed CBFs and protrusion-gated visibility-pivot transport, eliminating corner chord deadlock without discrete tree switching (Sections IV and V-A--B).
3. *Full-rank diffeomorphic 2-D CBF-QP and conditional switching-ISS theory:* Using a look-ahead offset-point diffeomorphism and path-locked leader CBF pacing, we eliminate the 1-D axle-center heading singularity and establish 1-Lipschitz axle-margin transfer, exact component equivalence, critical-bridge forward invariance, finite-time activation, and common-Lyapunov switching-Laplacian ISS under explicit assumptions A1--A8 (Sections V-C--D, VI, and Appendix A).
4. *Reproducible multi-scene empirical audit:* Across 50 primary multi-seed episodes spanning open space ($n=20$), sparse nonconvex obstacles ($n=20$), and a full-scale $30\,\mathrm{m}\times 22\,\mathrm{m}$ mapped office floorplan ($n=10$), plus noise, team-size, topology-switching, and edge-dropout ablations, we report complete distributions, zero-collision safety margins, and honest conditional QP feasibility diagnostics (Sections VII and VIII).

## II. Related Work

### A. Algebraic and Graph-Theoretic Connectivity Control

Distributed connectivity maintenance has been extensively investigated via algebraic connectivity ($\lambda_2$) gradient controllers [@l01; @l21], navigation-function and potential-field barriers [@l02; @l03; @l06; @l10], intermittently connected or mobile-access-point scheduling [@l04; @l05], event-triggered USV formations [@l08], mixed multi-task graph control [@l09], induced-subgraph integrity preservation [@l07], and uncertainty-aware decentralized maintenance [@l23]. While foundational, algebraic-connectivity estimators and discrete tree-switching protocols generally require multi-hop packet exchange or preserve a fixed initial edge set, causing severe over-constraint when nonconvex walls occlude direct chords.

### B. Line-of-Sight Visibility and Relay Deployment Networks

Obstacle-aware visual connectivity has been addressed in real-time LOS relay deployment (RELINK) [@l20], LOS bi-connectivity control [@l22], expedition relay chains (CARA) [@l24], simultaneous deployment and tracking [@l25], adaptive leader-follower obstacle avoidance [@l26], networked formation obstacle avoidance [@l27], and leader-steered rigid visibility formations [@liang2026visibility]. However, existing visibility controllers either enforce rigid inter-agent formation geometry [@l26; @l27; @liang2026visibility]—which cannot squeeze dynamic teams through single-file $0.52\text{--}0.70\,\mathrm{m}$ office doorways—or rely on shared occupancy maps and explicit relay-role assignment [@l20; @l24].

\begin{table*}[!t]
\centering
\caption{Structural Comparison With Representative Multi-Robot Connectivity and Visibility Control Paradigms}
\label{tab:literature_gap}
\footnotesize
\setlength{\tabcolsep}{4.8pt}
\begin{tabular}{@{}lcccccc@{}}
\toprule
Paradigm / Representative Works & Wireless-Free & Map-Free Followers & Formation-Free & Parent-Tree-Free & LOS Occlusion-Aware & Full-Rank Nonhol. QP \\
\midrule
Algebraic / potential connectivity \cite{l01,l02,l03,l06,l21} & No & Yes & Partial & Yes & No & No \\
Tree / intermittent scheduling \cite{l04,l05,l07,l08} & No & Partial & Yes & No & No & No \\
Mapped LOS relay deployment \cite{l20,l22,l24,l25} & No & No & Yes & No & Yes & No \\
Rigid visibility formation + URED \cite{l26,l27,liang2026visibility} & Yes & Yes & No & No & Yes & No \\
Reactive / CBF collision avoidance \cite{l11,l14,l18,l28,l29,l30} & Partial & Yes & Yes & Yes & No & Partial \\
\textbf{Proposed Four-Module Architecture} & \textbf{Yes} & \textbf{Yes} & \textbf{Yes} & \textbf{Yes} & \textbf{Yes ($C^\infty$ LSE)} & \textbf{Yes ($\det M=\ell>0$)} \\
\bottomrule
\end{tabular}
\end{table*}

### C. Communication-Free Relative Sensing and Collision Avoidance

Decentralized navigation using purely local relative sensing includes reciprocal-orientation and reactive collision avoidance [@l11; @l12; @l13; @l16; @l17], buffered uncertainty-aware Voronoi cells [@l14], learned communication-sparse avoidance [@l15], nonholonomic deadlock-free navigation (MCCA) [@l18], and cooperative belief-space planning [@l19]. Although effective for collision-free transit, purely repulsive or Voronoi-based schemes do not maintain a globally connected multi-hop LOS chain back to an exploring leader. For unmeasured neighbor velocities, Cruz-Zavala et al. [@cruz2011uniform] introduced the uniform robust exact differentiator (URED), recently leveraged for bearing-rigid visibility formations [@liang2026visibility]; here we design a noise-matched semi-implicit edge-local URED tailored to discrete-time range-bearing LOS edges with intermittent activation.

### D. Control Barrier Functions and Constrained Safety Realization

Distributed and nonsmooth CBF formulations [@l28; @l29; @l30; @l31] synthesize minimally invasive safety filters via convex quadratic programming. Recent safe reinforcement-learning frameworks combine learned policies with robust, neural, probabilistic, or disturbance-observer CBFs [@l32; @l33; @l34; @l35; @l36; @l37]. Rather than delegating corner negotiation to a black-box policy whose closed-loop stability cannot be analytically certified across unseen floorplans, our architecture keeps the entire closed loop analytical and traditional, resolving topological chord release and nonholonomic realizability directly inside the geometric CBF-QP structure (Table I).

![Four-stage evolution of physical LOS chords (gray dotted) versus retained Smooth LoS-Gabriel relay edges (emerald solid) in the nonconvex obstacle scene (Seed 0). High-stress diagonal chords across obstacle corners are smoothly relaxed once two-hop corner relays establish lower-stress bridges.](results/connectivity_topology_snapshots.pdf){width=0.98\linewidth}

## III. System Model and Problem Formulation

### A. Differential-Drive Kinematics and Asymmetric Information

Consider a finite team $\mathcal V = \{0,1,\dots,N_f\}$ consisting of one leader ($i=0$) and $N_f < \infty$ initially stationary followers operating in a planar workspace $\mathcal W\subset\mathbb R^2$ containing static closed obstacles $\mathcal O\subset\mathcal W$. Each robot $i\in\mathcal V$ is a circular differential-drive vehicle of physical radius $r_{\mathrm{body}}>0$ with axle-center position $p_i=[x_i,y_i]^{\mathsf T}\in\mathbb R^2$, heading $\theta_i\in\mathbb S^1$, forward linear speed $v_i$, and angular rate $\omega_i$:
\[
\begin{aligned}
\dot p_i &= v_i t_i(\theta_i) + d_{p,i}(t), \qquad \dot\theta_i = \omega_i,\\
t_i(\theta_i) &= [\cos\theta_i,\sin\theta_i]^{\mathsf T}, \qquad n_i(\theta_i) = [-\sin\theta_i,\cos\theta_i]^{\mathsf T},
\end{aligned}
\tag{1}
\]
subject to actuator box bounds $v_i\in[v_{\min},v_{\max}]$ ($v_{\min}<0<v_{\max}$), $|\omega_i|\le\omega_{\max}$, and matched planar plant perturbation $\|d_{p,i}(t)\|_2\le\bar d_p$. Left and right wheel angular speeds $(\omega_{L,i},\omega_{R,i})$ map bijectively from $(v_i,\omega_i)$ via wheel radius $r_w$ and axle track $b$:
\[
\omega_{R,i} = \frac{2v_i + b\omega_i}{2r_w}, \qquad \omega_{L,i} = \frac{2v_i - b\omega_i}{2r_w}.
\tag{2}
\]

**Asymmetric Map and Zero-Communication Boundary:** No wireless channel exists among robots; no robot transmits poses, velocities, edge weights, or tree pointers. Leader $0$ may access a static occupancy grid offline prior to mission start to compute an obstacle-feasible patrol polyline $\Gamma_c$ and return polyline $\Gamma_r$ terminating inside a recovery zone $\mathcal R_{\mathrm{rec}}\subset\mathcal W\setminus\mathcal O$. Followers $1,\dots,N_f$ have zero access to the map, $\Gamma_c$, or $\Gamma_r$, relying exclusively on onboard odometry, local obstacle range scans within radius $R_s + r_{\mathrm{probe}}$, and noisy relative LOS measurements to visible teammates.

### B. Smooth $C^\infty$ LOS Segment Geometry and Physical Graph

Let $d_{\mathrm{obs}}(x)$ denote the signed Euclidean distance from $x\in\mathbb R^2$ to obstacle boundaries $\partial\mathcal O$. For any pair $(a,b)\in\mathbb R^2\times\mathbb R^2$, the exact physical ray clearance is $c^{\mathrm{phys}}(a,b)=\min_{\tau\in[0,1]} d_{\mathrm{obs}}((1-\tau)a+\tau b)$. Because $\min_{\tau}$ is nonsmooth when multiple obstacle corners compete and coarse ray sampling tunnels through thin indoor partitions, robot $i$ evaluates $K_c = \max(16,\lceil\|b-a\|_2/\Delta s\rceil)$ interior quadrature points $s_k = (1-\tau_k)a + \tau_k b$ ($\tau_k = \frac{k}{K_c+1}$, $\Delta s = 0.04\,\mathrm{m}$) within its local scan disk $\mathcal B_{R_s+r_{\mathrm{probe}}}(p_i)$ using the $C^\infty$ log-sum-exp smooth minimum:
\[
\tilde c(a,b) = -\frac{1}{\beta_c}\ln\sum_{k=1}^{K_c}\exp\bigl(-\beta_c\,d_{\mathrm{obs}}(s_k)\bigr)
\le \min_{1\le k\le K_c} d_{\mathrm{obs}}(s_k),
\tag{3}
\]
with sharpness $\beta_c>0$. Defining softmin weights $\sigma_k = \exp(-\beta_c d_{\mathrm{obs}}(s_k))/\sum_{r=1}^{K_c}\exp(-\beta_c d_{\mathrm{obs}}(s_r))$, the analytical endpoint Jacobians are exact same-sign convex combinations of local obstacle normals:
\[
\begin{aligned}
\nabla_a \tilde c(a,b) &= \sum_{k=1}^{K_c}\sigma_k(1-\tau_k)\nabla d_{\mathrm{obs}}(s_k),\\
\nabla_b \tilde c(a,b) &= \sum_{k=1}^{K_c}\sigma_k\tau_k\nabla d_{\mathrm{obs}}(s_k),
\end{aligned}
\tag{4}
\]
along with the soft-closest occlusion point $q^c(a,b)=\sum_{k=1}^{K_c}\sigma_k s_k$ and unit normal $n^c(a,b)$ pointing into free space. Notice that translating both endpoints toward free space increases $\tilde c(a,b)$ at *both* endpoints simultaneously.

Let $\mathcal V_a(t)\subseteq\mathcal V$ denote the active vertex set at time $t$ (initially $\mathcal V_a(0)=\{0\}$), and let $d_{ij}(t)=\|p_i(t)-p_j(t)\|_2$. With sensing radius $R_s$, minimum ray clearance $c_{\min}$, and safety margins $(\delta_r,\delta_\ell)$, the certified physical LOS graph is $G_{\mathrm{LOS}}(t)=(\mathcal V_a(t),\mathcal E_{\mathrm{LOS}}(t))$, where
\[
(i,j)\in\mathcal E_{\mathrm{LOS}}(t) \Longleftrightarrow
\begin{cases}
d_{ij}(t) \le R_s - \delta_r,\\
c_{ij}^{\mathrm{phys}}(t) \ge c_{\min} + \delta_\ell.
\end{cases}
\tag{5}
\]
Whenever $(i,j)$ is visible ($d_{ij}\le R_s$, $c_{ij}^{\mathrm{phys}}\ge c_{\min}$), robot $i$ measures noisy relative position $\check r_{ij} = (p_j - p_i) + \epsilon_{ij}$ and noisy segment clearance $\widehat c_{ij} = \tilde c(p_i,p_j) + e_{c,ij}$. Waiting follower $q\notin\mathcal V_a(t)$ transitions irreversibly to `ACTIVE` upon observing at least one active teammate $j\in\mathcal V_a(t)$ satisfying (5) over one sampling interval $\Delta t$.

### C. Mission Objectives and Standing Assumptions

Given $(\Gamma_c,\Gamma_r)$, the control architecture aims to: 1) activate every discoverable follower in finite time; 2) preserve global connectivity of $G_{\mathrm{LOS}}(t)$ to leader $0$ without prescribed formations or parent pointers; 3) maintain physical robot-obstacle clearance $d_{\mathrm{obs}}(p_i)\ge r_{\mathrm{body}}+\delta_o$ and inter-robot separation $\|p_i-p_k\|_2\ge 2r_{\mathrm{body}}+\delta_c$; and 4) transport all activated followers around nonconvex obstacles into a compact neighborhood of $p_0^\star\in\mathcal R_{\mathrm{rec}}$. Our formal analysis relies on explicit standing assumptions:

- **A1 (Reference Regularity & Speed Headroom):** $(\Gamma_c,\Gamma_r)$ are piecewise $C^2$ with bounded curvature and nominal leader speed $\bar v_0 \le \eta_v v_{\max}$ ($\eta_v\in(0,1)$), reserving positive follower speed headroom $(1-\eta_v)v_{\max}$.
- **A2 (Asymmetric Map Feasibility):** $(\Gamma_c,\Gamma_r)$ maintain obstacle clearance $\ge r_{\mathrm{body}}+\delta_o$; followers receive no map or wireless data.
- **A3 (Bounded Sensing & Observer Errors):** Measurement errors satisfy $\|\epsilon_{ij}\|\le\bar\epsilon$, $|e_{c,ij}|\le\bar e_c$, and barrier derivative errors $|e_{\dot h}|\le\bar e_{\dot h}$; relative accelerations satisfy $\|a_{ij}\|\le L$, yielding uniformly ultimately bounded observer errors $(\bar e_r,\bar e_s)$ and edge-stress error $|\widehat s_{ij}^{(i)}-s_{ij}^{\mathrm{true}}|\le\bar\sigma_s$.
- **A4 (Swept Buffered Discovery Set):** Each discoverable follower $q$ has a nonempty $\ell$-buffered LOS discovery region $\mathcal D_q=\{x:\|x-p_q\|_2\le R_s-\delta_r-\ell,\ c^{\mathrm{phys}}(x,p_q)\ge c_{\min}+\delta_\ell+\ell\}$ occupied by at least one active teammate for duration $\ge\Delta t$.
- **A5 (Zero-Slack 2-D Offset-Point QP Feasibility):** On every interval for which formal forward invariance is claimed, the 2-D offset-point CBF-QP admits a zero-slack solution ($\varepsilon_i=0$) within the actuator image, and threat obstacles enter the scan horizon prior to the braking boundary.
- **A6 (Non-Zeno Switching & Uniform Pinned Spectrum):** Gains satisfy $k_p>0,k_v\ge 0,\beta_0\ge 1$. Activation and support changes are non-Zeno with positive dwell time, and every symmetrized follower-pinned Laplacian $H(t)=(L_f(t)+\beta_0 D_0(t))\otimes I_2$ obeys $0<\underline\lambda I\preceq H(t)\preceq\overline\lambda I$.
- **A7 (Certified Local Two-Hop Witness Margin):** Candidate witness bridges $(m,j)$ evaluated locally by robot $i$ over active visible neighbors $\mathcal N_i^a(t)$ enforce conservative range/clearance margins $(\delta_r^{\mathrm{wit}}\ge 2\bar e_r,\ \delta_\ell^{\mathrm{wit}}\ge 2\bar e_c)$ and stress hysteresis $\delta_s > 2\bar\sigma_s + \kappa^{-1}\ln 2$.
- **A8 (Small-Gain Directed-Weight Asymmetry):** Directed Laplacian perturbation $\Delta H(t)=\widehat H(t)-H(t)$ satisfies $\|\Delta H(t)\|_2\le\bar\ell$ with $r=k_v\|M^{-1}\|_2\bar\ell < 1$ and $k_p\chi_{\bar\ell}\bar\ell < k_p\underline\lambda/(1+k_v\overline\lambda)$, where $M=I+k_v H$ and $\chi_{\bar\ell}=\frac{\|M^{-1}\|_2}{1-r}(1+k_v\|M^{-1}H\|_2)$.

## IV. Noise-Matched Local URED Observer and Stateless Smooth LoS-Gabriel Reconstruction

### A. Module 1: Edge-Local Noise-Regularized Semi-Implicit URED

For each visible neighbor $j\in\mathcal N_i(t)$, robot $i$ maintains a local state $(\widehat r_{ij},\widehat s_{ij})\in\mathbb R^2\times\mathbb R^2$ estimating $r_{ij}=p_j-p_i$ and $s_{ij}^{\mathrm{vel}}=\dot p_j-\dot p_i$ without wireless velocity exchange. Let $\tilde e_{ij} = \widehat r_{ij}-\check r_{ij}$ denote the componentwise innovation. Adapting the homogeneous + super-linear URED structure [@cruz2011uniform] to discrete sampling $\Delta t$ with noise-matched regularization $\epsilon_{\mathrm{reg}} > 3\sigma_m$, define componentwise ($\alpha\in\{x,y\}$):
\[
\begin{aligned}
\Phi_1(z_\alpha) &= \bigl(|z_\alpha|^{1/2}+\mu|z_\alpha|^{3/2}\bigr)\frac{z_\alpha}{\sqrt{z_\alpha^2+\epsilon_{\mathrm{reg}}^2}},\\
\Phi_2(z_\alpha) &= \left(\frac12 + 2\mu|z_\alpha| + \frac32\mu^2 z_\alpha^2\right)\frac{z_\alpha}{\sqrt{z_\alpha^2+\epsilon_{\mathrm{reg}}^2}},
\end{aligned}
\tag{6}
\]
with semi-implicit symplectic discrete update and physical velocity saturation $\bar s_{\max}=2v_{\max}+0.25$:
\[
\begin{aligned}
\widehat s_{ij}^{\,-} &= \operatorname{sat}_{\bar s_{\max}}\!\bigl(\widehat s_{ij}(t_k) - \Delta t\,k_{d2}\Phi_2(\tilde e_{ij}(t_k))\bigr),\\
\widehat r_{ij}(t_{k+1}) &= \widehat r_{ij}(t_k) + \Delta t\bigl(-k_{d1}\Phi_1(\tilde e_{ij}(t_k)) + \widehat s_{ij}^{\,-}\bigr).
\end{aligned}
\tag{7}
\]
Matching $\epsilon_{\mathrm{reg}}$ above the $3\sigma_m$ sensor floor places steady-state innovations inside a linear high-gain boundary layer rather than chattering across $\operatorname{sign}(\tilde e_{ij})$, while newly visible edges initialize $\widehat r_{ij}=\check r_{ij}$ and $\widehat s_{ij}=0$.

### B. Module 2: Scale-Invariant Stateless Smooth LoS-Gabriel Graph

To make two-hop witness relaxation invariant across open workspaces ($R_s=1.95\,\mathrm{m}$) and large indoor buildings ($R_s=2.80\,\mathrm{m}$), normalize range by the effective certified radius $R_{\mathrm{ref}}=R_s-\delta_r$ and define the dimensionless distance-occlusion stress over active visible neighbors $\mathcal N_i^a(t)=\{j\in\mathcal V_a(t)\setminus\{i\}:(i,j)\in\mathcal E_{\mathrm{LOS}}^{\mathrm{meas}}(t)\}$:
\[
\begin{aligned}
s_{ij} &= \operatorname{smax}_\kappa\!\left(
\frac{\widehat d_{ij}}{R_{\mathrm{ref}}},
\frac{[c_{\mathrm{ref}}-\widehat c_{ij}]_+}{c_{\mathrm{ref}}-c_{\min}}
\right) + \eta_s\frac{\widehat d_{ij}}{R_{\mathrm{ref}}},\\
\operatorname{smax}_\kappa(a,b) &= \kappa^{-1}\ln\bigl(e^{\kappa a}+e^{\kappa b}\bigr),
\end{aligned}
\tag{8}
\]
where $\widehat d_{ij}=\|\widehat r_{ij}\|_2$, $c_{\mathrm{ref}}>c_{\min}$ is the soft occlusion reference clearance, and $\eta_s>0$ breaks open-space ties cleanly by Euclidean length.

For each candidate active witness $m\in\mathcal N_i^a(t)\setminus\{j\}$, robot $i$ reconstructs the bridge segment $(\widehat p_m^{(i)},\widehat p_j^{(i)})=(p_i+\widehat r_{im},p_i+\widehat r_{ij})$ strictly within its own local scan disk $\mathcal B_{R_s+r_{\mathrm{probe}}}(p_i)$. If $\|\widehat r_{im}-\widehat r_{ij}\|_2 \le R_s-\delta_r^{\mathrm{wit}}$ and local smooth bridge clearance $\tilde c_i(\widehat p_m^{(i)},\widehat p_j^{(i)})\ge c_{\min}+\delta_\ell^{\mathrm{wit}}$, robot $i$ evaluates local bridge stress $s_{imj}^{\mathrm{br}}=\operatorname{smax}_\kappa(s_{im},s_{mj}^{(i)})$. Using the $C^1$ cubic Hermite smoothstep $S(z)=z_c^2(3-2z_c)$ with $z_c=\operatorname{clip}_{[0,1]}(z)$, the stateless directed weight $w_{ij}\in[0,1]$ is
\[
\begin{aligned}
\phi_{ijm} &= S\!\left(\frac{s_{ij}-s_{imj}^{\mathrm{br}}-\delta_s}{\tau_s}\right)
S\!\left(\frac{s_{\mathrm{safe}}-s_{imj}^{\mathrm{br}}}{\tau_s}\right),\\
w_{ij} &= \chi_{ij}\prod_{m\in\mathcal N_i^a(t)\setminus\{j\}}\bigl(1-\phi_{ijm}\bigr),
\end{aligned}
\tag{9}
\]
where $\chi_{ij}=S((R_s-\widehat d_{ij})/\delta_r)S((\widehat c_{ij}-c_{\min})/\delta_\ell)$ equals $1$ on the certified interior. Because $\operatorname{smax}_\kappa(s_{im},s_{mj}^{(i)})\ge s_{im}\ge s_{ij^\star}$ for $j^\star\in\arg\min_{j\in\mathcal N_i^a} s_{ij}$, $\phi_{ij^\star m}=0$ holds identically for all $m$, so every active robot retains at least one unit-weight incident edge *smoothly without any discontinuous `argmin` override*. The symmetrized analysis graph is $G_{\mathrm{LGG}}(t)=(\mathcal V_a(t),\mathcal E_{\mathrm{LGG}}(t))$ with $\mathcal E_{\mathrm{LGG}}(t)=\{(i,j)\in\mathcal E_{\mathrm{LOS}}(t):\bar w_{ij}=\frac12(w_{ij}+w_{ji})>0\}$ (Fig. 2).

## V. Visibility-Pivot Transport and Witness-Relaxed Diffeomorphic CBF-QP

### A. Module 3: Protrusion-Gated Visibility-Pivot Nominal Transport

Pure Laplacian consensus pulls follower $i$ straight toward neighbor $j$, colliding with protruding doorway jambs when $(p_i,p_j)$ grazes an obstacle corner. Crucially, we distinguish a genuine *intervening nonconvex corner* from two robots merely traveling parallel to a flat corridor wall via the protrusion depth $\Delta c_{ij}^{\mathrm{ncvx}} = \min(d_{\mathrm{obs}}(p_i),d_{\mathrm{obs}}(p_j)) - \widehat c_{ij}$. Only when $\widehat c_{ij} < c_{\mathrm{piv}}$ and $\Delta c_{ij}^{\mathrm{ncvx}} > \delta_{\mathrm{ncvx}}$ does an obstacle protrude into the interior of segment $(p_i,p_j)$. Under this gate, define smooth blend $\alpha_{ij}^{\mathrm{piv}} = S((c_{\mathrm{piv}}-\widehat c_{ij})/(c_{\mathrm{piv}}-c_{\min}))\,S((\Delta c_{ij}^{\mathrm{ncvx}}-\delta_{\mathrm{ncvx}})/0.08)$ and local doorway visibility pivot
\[
\begin{aligned}
p_{ij}^{\mathrm{vis}} &= q_{ij}^c + r_{\mathrm{piv}} n_{ij}^c + r_{\mathrm{tan}} t_{ij}^c,\\
p_{ij}^{\mathrm{tar}} &= (1-\alpha_{ij}^{\mathrm{piv}})\widehat p_j^{(i)} + \alpha_{ij}^{\mathrm{piv}} p_{ij}^{\mathrm{vis}},
\end{aligned}
\tag{10}
\]
where $t_{ij}^c$ is the unit wall tangent at $q_{ij}^c$ oriented from $p_i$ toward $\widehat p_j^{(i)}$, guiding follower $i$ out and around the doorway tip before closing range to $j$. With leader pinning multiplier $\beta_{ij}=\beta_0\ge 1$ if $j=0$ ($\beta_{ij}=1$ otherwise), effective weight $\tilde w_{ij}=\beta_{ij}w_{ij}$, degree normalization $\bar d_i = \max(1,\sum_{j\in\mathcal N_i^a}\tilde w_{ij})$, free-cohesion deadband $\psi_{\mathrm{free}}(r)=\max(0,\|r\|_2-d_{\mathrm{free}})\frac{r}{\|r\|_2}$ (disabled toward $p_{ij}^{\mathrm{vis}}$ while pivoting), and short-range repulsion $u_i^{\mathrm{sep}}$, the map-free nominal planar velocity for follower $i$ is
\[
u_i^{\mathrm{nom}} = \frac{1}{\bar d_i}\sum_{j\in\mathcal N_i^a}\tilde w_{ij}\Bigl(
k_p\psi_{\mathrm{free}}\bigl(p_{ij}^{\mathrm{tar}}-p_i\bigr)
+ k_v\bigl(\widehat v_j^{(i)}-\nu_i\bigr)
\Bigr) + u_i^{\mathrm{sep}},
\tag{11}
\]
where $\nu_i=v_i t_i(\theta_i)$ and $\widehat v_j^{(i)}=\nu_i+\widehat s_{ij}$.

### B. Witness-Relaxed Control Barrier Functions

Enforcing hard range and LOS-clearance CBFs on all visible neighbors $\mathcal N_i^a(t)$ re-introduces topological chord lock-in, because an edge with $w_{ij}\to 0$ would still be prevented from crossing $R_s-\delta_r$ or $c_{\min}+\delta_\ell$. Conversely, dropping CBFs abruptly at a binary threshold induces control discontinuities. We couple Module 2 and Module 4 via *witness-relaxed CBF inequalities* for $a\in\{r,\ell\}$:
\[
\dot{\widehat h}_{ij}^a + \gamma_a \widehat h_{ij}^a \ge \delta_{\mathrm{rob}}^a - M_a(1 - w_{ij}),
\tag{12}
\]
where $\delta_{\mathrm{rob}}^a = \gamma_a\bar e_h^a + \bar e_{\dot h}^a \ge 0$ accounts for bounded estimation residuals and $M_a>0$ is the relaxation slope. When $(i,j)$ is an un-relaxed critical bridge ($w_{ij}=1$), $M_a(1-w_{ij})=0$ vanishes identically, locking the edge inside its certified physical LOS set. As a lower-stress two-hop witness certifies a bypass ($w_{ij}\to 0$), the right-hand side relaxes to $-M_a$, allowing the redundant diagonal chord to peel away smoothly around the obstacle corner without QP infeasibility.

### C. Module 4: Near-Identity Diffeomorphic 2-D Offset-Point CBF-QP

To eliminate the 1-D axle-center heading singularity, define a look-ahead control point at small offset $\ell>0$ ($\ell = 0.07\,\mathrm{m} < r_{\mathrm{body}}$) along the body axis:
\[
\begin{aligned}
q_i &= p_i + \ell t_i(\theta_i),\\
\dot q_i &= v_i t_i(\theta_i) + \ell\omega_i n_i(\theta_i) = M(\theta_i)\begin{bmatrix}v_i\\\omega_i\end{bmatrix} =: \mu_i,
\end{aligned}
\tag{13}
\]
where $M(\theta_i)=[t_i(\theta_i),\ \ell n_i(\theta_i)]\in\mathbb R^{2\times 2}$ has constant determinant $\det M(\theta_i)=\ell > 0$ for *every* heading $\theta_i\in\mathbb S^1$, and exact inverse $[v_i,\omega_i]^{\mathsf T}=M(\theta_i)^{-1}\mu_i=[t_i^{\mathsf T}\mu_i,\ \ell^{-1}n_i^{\mathsf T}\mu_i]^{\mathsf T}$. Every spatial gradient $\nabla_{q_i} h$ now maps onto a full-rank 2-D half-space in $(v_i,\omega_i)$: lateral obstacle or doorway-occlusion gradients automatically command angular steering $\omega_i$ simultaneously with longitudinal pacing $v_i$.

To ensure that barrier satisfaction at $q_i$ rigorously certifies physical safety at the true axle center $p_i$, all four barrier families at $q_i$ incorporate an explicit $\ell$-Lipschitz buffer:
\[
\begin{aligned}
h_i^{\mathrm{obs}}(q_i) &= d_{\mathrm{obs}}(q_i) - (r_{\mathrm{body}}+\delta_o+\ell),\\
h_{ik}^{\mathrm{col}}(q_i,p_k) &= \|q_i-p_k\|_2 - (2r_{\mathrm{body}}+\delta_c+\ell),\\
h_{ij}^r(q_i,p_j) &= (R_s-\delta_r-\ell) - \|q_i-p_j\|_2,\\
h_{ij}^\ell(q_i,p_j) &= \tilde c(q_i,p_j) - (c_{\min}+\delta_\ell+\ell).
\end{aligned}
\tag{14}
\]
Let $\mu_i^{\mathrm{nom}} = M(\theta_i)[v_i^{\mathrm{nom}},\omega_i^{\mathrm{nom}}]^{\mathsf T}$ denote the actuator-consistent nominal offset velocity constructed from $u_i^{\mathrm{nom}}$. Writing $\mu_i = M(\theta_i)[v_i,\omega_i]^{\mathsf T}$, each active follower solves the 2-D strictly convex box-constrained CBF-QP in $(v_i,\omega_i)$:
\[
\begin{aligned}
\min_{v_i,\omega_i,\varepsilon_i}\quad & \frac12\bigl\|\mu_i - \mu_i^{\mathrm{nom}}\bigr\|_2^2 + \frac12\rho_\varepsilon\|\varepsilon_i\|_2^2\\
\text{s.t.}\quad
& (\nabla_{q_i} h_i^{\mathrm{obs}})^{\mathsf T}\mu_i \ge -\gamma_o h_i^{\mathrm{obs}} - \varepsilon_i^{\mathrm{obs}},\\
& (\nabla_{q_i} h_{ik}^{\mathrm{col}})^{\mathsf T}\mu_i + (\nabla_{p_k} h_{ik}^{\mathrm{col}})^{\mathsf T}\widehat v_k^{(i)} \ge -\gamma_c h_{ik}^{\mathrm{col}} - \varepsilon_{ik}^{\mathrm{col}},\\
& (\nabla_{q_i} h_{ij}^a)^{\mathsf T}\mu_i + (\nabla_{p_j} h_{ij}^a)^{\mathsf T}\widehat v_j^{(i)} \ge -\gamma_a h_{ij}^a\\
&\qquad\qquad\qquad - M_a(1-w_{ij}) - \varepsilon_{ij}^a,\quad a\in\{r,\ell\},\\
& v_i\in[v_{\min},v_{\max}],\qquad |\omega_i|\le\omega_{\max},
\end{aligned}
\tag{15}
\]
solved analytically in microseconds via active-set polygon enumeration when zero-slack feasible ($\varepsilon_i=0$), falling back to a damped $2\times 2$ Newton step on the smooth penalized objective only when constraints conflict.

### D. Path-Locked Leader Pacing and Bottleneck-First Offline Planning

In narrow indoor corridors, allowing lateral CBF forces to deflect the leader's steering angle $\omega_0$ pushes the leader off the medial axis into recessed doorway alcoves. Leader $0$ therefore locks its steering $\omega_0=\omega_{\mathrm{path}}$ onto its obstacle-safe reference polyline $(\Gamma_c,\Gamma_r)$ and paces its forward speed $v_0^*\in[0,v_{0,\mathrm{nom}}]$ via a 1-D tangential CBF projection enforcing witness-relaxed range and LOS-clearance inequalities toward adjacent trailing followers ($\tau_{\mathrm{lead}}<0.35$) whose edges have no alternate lower-stress witness ($w_{0j}\ge 0.25$). Offline on mapped buildings, `leader_global_plan` orders room visit anchors in *clearance-monotone bottleneck-first* order—sweeping narrow single-file wings ($0.52\text{--}0.70\,\mathrm{m}$) early while the active chain is short, and wide multi-lane halls later—using clearance-penalized A* polylines separated into outbound patrol $\Gamma_c$ and inbound return $\Gamma_r$.

## VI. Theoretical Analysis

We now state the formal properties of the four-module closed loop under standing assumptions A1--A8; complete proofs incorporating all generalized-gradient and bounded-perturbation details are given in Appendix A.

**Lemma 1 (Stateless Minimum-Stress Active-Edge Retention).** *For any active robot $i\in\mathcal V_a(t)$ with $\mathcal N_i^a(t)\neq\emptyset$, let $j^\star\in\arg\min_{j\in\mathcal N_i^a(t)} s_{ij}$ in (8). Then $\phi_{ij^\star m}=0$ for every $m\in\mathcal N_i^a(t)\setminus\{j^\star\}$, yielding $w_{ij^\star}=\chi_{ij^\star}$ ($=1$ on the certified LOS interior) continuously without any discontinuous `argmin` branch.*

**Theorem 1 (Connected-Component Equivalence Under Stateless Chord Relaxation).** *Under A3 and A7, define the mutually un-relaxed core $\mathcal E_{\mathrm{core}}(t)=\{(i,j)\in\mathcal E_{\mathrm{LOS}}(t):\min(w_{ij}(t),w_{ji}(t))>0\}$ and the reconstructed graph $\mathcal E_{\mathrm{LGG}}(t)=\{(i,j)\in\mathcal E_{\mathrm{LOS}}(t):\bar w_{ij}(t)>0\}$. Then at every time $t$,*
\[
\operatorname{Comp}\bigl(G_{\mathrm{core}}(t)\bigr)
= \operatorname{Comp}\bigl(G_{\mathrm{LGG}}(t)\bigr)
= \operatorname{Comp}\bigl(G_{\mathrm{LOS}}(t)\bigr).
\tag{16}
\]

**Lemma 2 (Diffeomorphic Offset-Point Full-Rank Control and 1-Lipschitz Margin Transfer).** *For any $\ell>0$ and $\theta_i\in\mathbb S^1$, $M(\theta_i)$ in (13) satisfies $\det M(\theta_i)=\ell>0$. Moreover, nonnegativity of the $\ell$-buffered barriers (14) at $q_i=p_i+\ell t_i$ implies true axle-center safety margins $d_{\mathrm{obs}}(p_i)\ge r_{\mathrm{body}}+\delta_o$, $\|p_i-p_k\|_2\ge 2r_{\mathrm{body}}+\delta_c$, $\|p_i-p_j\|_2\le R_s-\delta_r$, and physical segment clearance $c_{ij}^{\mathrm{phys}}(p_i,p_j)\ge c_{\min}+\delta_\ell-\Delta_{\mathrm{quad}}$ ($\Delta_{\mathrm{quad}}\le \Delta s/2 \le 0.02\,\mathrm{m}<\delta_\ell$).*

**Theorem 2 (Global LOS Connectivity and Physical Collision Safety Under Witness-Relaxed CBFs).** *Suppose $G_{\mathrm{LOS}}(t_0)$ is leader-connected and A1--A7 hold on $[t_0,T]$. Then: 1) every active robot maintains $d_{\mathrm{obs}}(p_i(t))\ge r_{\mathrm{body}}+\delta_o$ and $\|p_i(t)-p_k(t)\|_2\ge 2r_{\mathrm{body}}+\delta_c$; 2) every un-relaxed bridge edge ($w_{ij}=w_{ji}=1$) satisfies $M_a(1-w_{ij})=0$ and remains forward invariant in $\mathcal E_{\mathrm{LOS}}$, whereas any edge with $w_{ij}<1$ can exit $\mathcal E_{\mathrm{LOS}}$ only while a strictly lower-true-stress two-hop bridge already connects its endpoints; 3) every discoverable waiting follower activates within $[t_q^\star,t_q^\star+\Delta t]$ and attaches via at least one unit-weight edge; and 4) $G_{\mathrm{LOS}}(t)$ and $G_{\mathrm{LGG}}(t)$ remain globally leader-connected for all $t\in[t_0,T]$.*

**Theorem 3 (Common-Lyapunov Switching-Laplacian ISS and Practical Recovery).** *Stack active follower errors as $e(t)=p_f(t)-(\mathbf 1_{n_a}\otimes I_2)p_0(t)$ on any fixed-active-set interval $[t_k,t_{k+1})$. Absorbing the bounded free-cohesion ball $d_{\mathrm{free}}$, bounded doorway pivot offset (10), short-range separation, URED observer residuals (A3), and 2-D CBF-QP realization residual into $\eta(t)$ ($\|\eta(t)\|_2\le\bar\eta$), the closed-loop error satisfies $(I+k_v\widehat H(t))\dot e = -k_p\widehat H(t)e - (\mathbf 1_{n_a}\otimes I_2)\nu_0(t) + \eta(t)$. Under A6 and A8, the topology-independent Euclidean Lyapunov function $V(e)=\frac12\|e\|_2^2$ satisfies $\dot V \le -a_\Delta V + \frac{b_\Delta^2}{2a_\Delta}\|\eta - (\mathbf 1_{n_a}\otimes I_2)\nu_0\|_2^2$ with positive contraction rate $a_\Delta = \frac{k_p\underline\lambda}{1+k_v\overline\lambda}-k_p\chi_{\bar\ell}\bar\ell > 0$ and $b_\Delta = \frac{\|M^{-1}\|_2}{1-r}$, yielding across arbitrary admissible topology switches:*
\[
\begin{aligned}
\|e(t)\|_2 &\le e^{-a_\Delta(t-t_k)/2}\|e(t_k)\|_2\\
&\quad + \frac{2b_\Delta}{a_\Delta}\sup_{\tau\in[t_k,t]}\Bigl(\sqrt{n_a}\,\|\nu_0(\tau)\|_2+\|\eta(\tau)\|_2\Bigr),
\end{aligned}
\tag{17}
\]
*with at most $N_f$ finite activation resets $\|e(t_k^+)\|_2^2\le\|e(t_k^-)\|_2^2+\bar e_{\mathrm{act}}^2$. Once the leader halts at $p_0^\star\in\mathcal R_{\mathrm{rec}}$ ($\nu_0(t)\equiv 0$), $\limsup_{t\to\infty}\|e(t)\|_2 \le R_{\mathrm{ISS}} := \frac{2b_\Delta}{a_\Delta}\bar\eta$.*

## VII. Experimental Protocol

All empirical evaluations use our deterministic differential-drive simulator (`src/connectivity_retrieval_sim.py`, `src/los_scene_sim.py`, `src/mission_scene.py`) seeded independently via `numpy.random.default_rng(seed)`. Across all scenes, physical and controller parameters are held fixed at $r_{\mathrm{body}}=0.10\,\mathrm{m}$, $r_w=0.05\,\mathrm{m}$, $b=0.22\,\mathrm{m}$, $\ell=0.07\,\mathrm{m}$, $\omega_{\max}=2.20\,\mathrm{rad/s}$, $v_{\min}=-0.18\,\mathrm{m/s}$, $\delta_r=0.14\,\mathrm{m}$, $c_{\min}=0.080\,\mathrm{m}$, $\delta_\ell=0.025\,\mathrm{m}$, $\delta_o=0.040\,\mathrm{m}$ (certified center-to-wall threshold $0.140\,\mathrm{m}$), $\delta_c=0.040\,\mathrm{m}$, $\beta_c=22.0\,\mathrm{m}^{-1}$, URED parameters $(k_{d1},k_{d2},\mu,\epsilon_{\mathrm{reg}})=(2.6,2.4,0.15,0.022\,\mathrm{m})$ under baseline Gaussian measurement noise $\sigma_m=0.004\,\mathrm{m}$, Smooth LGG parameters $(c_{\mathrm{ref}},\kappa,\eta_s,\delta_s,\tau_s,s_{\mathrm{safe}})=(0.21\,\mathrm{m},10.0,0.06,0.045,0.040,1.35)$, Visibility-Pivot parameters $(k_p,k_v,\beta_0,d_{\mathrm{free}},c_{\mathrm{piv}},\delta_{\mathrm{ncvx}},r_{\mathrm{piv}},r_{\mathrm{tan}})=(1.20,0.42,2.0,0.38\,\mathrm{m},0.24\,\mathrm{m},0.06\,\mathrm{m},0.25\,\mathrm{m},0.22\,\mathrm{m})$, and CBF-QP parameters $(\gamma_r,\gamma_\ell,\gamma_o,\gamma_c,M_r,M_\ell,\rho_\varepsilon)=(1.8,2.6,2.8,2.8,1.60,1.10,260.0)$.

Three primary multi-seed scenes and four diagnostic suites are evaluated:
1. *Open-Region Benchmark ($n=20$ seeds per controller):* $1\text{ leader} + 6\text{ scattered followers}$ in $[-3,3]^2\,\mathrm{m}$, $R_s=1.95\,\mathrm{m}$, $v_{\max}=0.76\,\mathrm{m/s}$, $\bar v_0=0.45\,\mathrm{m/s}$, $\Delta t=0.10\,\mathrm{s}$ (plus a high-rate $\Delta t=0.04\,\mathrm{s}$ verification), $45\,\mathrm{s}$ patrol, and $90\,\mathrm{s}$ total horizon, comparing the proposed complete controller against the unconstrained `transport_only` baseline (identical URED observer, Smooth LGG weights, and nominal transport without CBF-QP or leader CBF pacing).
2. *Sparse Nonconvex Obstacle Stress Scene ($n=20$ seeds):* Four rectangular pillars forming narrow interior passages around 6 scattered followers ($R_s=1.95\,\mathrm{m}$, $\Delta t=0.10\,\mathrm{s}$, $T=90\,\mathrm{s}$).
3. *Full-Scale Mapped Office Building ($n=10$ seeds per controller):* A $30.0\,\mathrm{m}\times 22.0\,\mathrm{m}$ ($0.05\,\mathrm{m/cell}$) occupancy floorplan extracted from a Gazebo indoor office world containing 7 followers scattered across enclosed rooms and single-file doorways as narrow as $0.52\text{--}0.70\,\mathrm{m}$, with $R_s=2.80\,\mathrm{m}$, $v_{\max}=0.84\,\mathrm{m/s}$, $\bar v_0=0.54\,\mathrm{m/s}$ ($\eta_v=0.643$), $\Delta t=0.12\,\mathrm{s}$, $255\,\mathrm{s}$ patrol ($97.1\,\mathrm{m}$), and $400\,\mathrm{s}$ total horizon ($17.7\,\mathrm{m}$ return + recovery dwell at $(-10.0,-8.0)\,\mathrm{m}$).
4. *Sensitivity and Ablation Suites:* Local sensor-noise scaling $\kappa_\epsilon\in\{0,1,2,3\}$ ($n=5$ seeds each), follower count $N_f\in\{2,3,4,5,6\}$ ($n=5$ seeds each), Smooth LGG ($\tau_s=0.04$) versus Margin-Gated Binary LGG ($\tau_s\to 0^+$) switching ablation in nonconvex obstacles ($n=5$ seeds each), exogenous 5-second redundant-edge dropout on $[50,55]\,\mathrm{s}$ ($n=10$ seeds), and a 900-frame trajectory-level verification of Theorem 1 (`validate_lgg_component_equivalence.py`).

\begin{table*}[!t]
\centering
\caption{Primary Multi-Scene Retrieval Benchmark Summary (Mean $\pm$ Sample SD [Min, Max] Across Independent Seeds)}
\label{tab:primary_benchmarks}
\footnotesize
\setlength{\tabcolsep}{4.0pt}
\begin{tabular}{@{}llcccccc@{}}
\toprule
Scene ($n$, $N_f$) & Controller & Discovered & Return Phys. LOS (\%) & Min Wall Body $h_{\min}^{\mathrm{obs}}$ (m) & Min Robot $h_{\min}^{\mathrm{col}}$ (m) & Zero-Slack QP (\%) & Final Recov. Dist. (m) \\
\midrule
Open ($n=20$, $6$) & Proposed Complete & $20/20$ ($6/6$) & $\mathbf{100.0 \pm 0.0}$ & N/A (open) & $\mathbf{+0.1715 \pm 0.0053}$ & $\mathbf{100.00 \pm 0.00}$ & $\mathbf{3.819 \pm 0.137}$ \\
 & & & $[100.0, 100.0]$ & & $[+0.1549, +0.1772]$ & $[100.00, 100.00]$ & $[3.616, 4.082]$ \\
Open ($n=20$, $6$) & Transport-Only & $20/20$ ($6/6$) & $100.0 \pm 0.0$ & N/A (open) & $+0.1185 \pm 0.0032$ & Unconstrained & $4.254 \pm 0.147$ \\
 & & & $[100.0, 100.0]$ & & $[+0.1120, +0.1225]$ & & $[4.135, 4.596]$ \\
\midrule
Nonconvex Obstacles & Proposed Complete & $20/20$ ($6/6$) & $\mathbf{100.0 \pm 0.0}$ & $\mathbf{+0.0631 \pm 0.0021}$ & $\mathbf{+0.1401 \pm 0.0422}$ & $\mathbf{98.97 \pm 0.35}$ & $\mathbf{4.095 \pm 0.131}$ \\
($n=20$, $6$) & & & $[100.0, 100.0]$ & $[+0.0608, +0.0670]$ & $[+0.0781, +0.1794]$ & $[98.11, 99.56]$ & $[3.844, 4.298]$ \\
\midrule
Mapped Office & Proposed Complete & $\mathbf{10/10}$ ($7/7$) & $\mathbf{100.0 \pm 0.0}$ & $\mathbf{+0.0496 \pm 0.0195}$ & $\mathbf{+0.0507 \pm 0.0179}$ & $\mathbf{86.04 \pm 1.63}$ & $\mathbf{4.767 \pm 0.828}$ \\
($n=10$, $7$, $30\times 22\,\mathrm{m}$) & & & $[100.0, 100.0]$ & $[+0.0084, +0.0605]$ & $[+0.0264, +0.0854]$ & $[82.18, 87.79]$ & $[3.708, 6.543]$ \\
Mapped Office & Transport-Only & $10/10$ ($7/7$) & $0.0 \pm 0.0$ & $-0.0842 \pm 0.0132$ & $-0.1981 \pm 0.0604$ & Unconstrained & $23.495 \pm 0.015$ \\
($n=10$, $7$, $30\times 22\,\mathrm{m}$) & & & $[0.0, 0.0]$ & $[-0.1058, -0.0679]$ & $[-0.2294, -0.0278]$ & & $[23.475, 23.521]$ \\
\bottomrule
\end{tabular}
\end{table*}

## VIII. Results and Discussion

### A. Component Equivalence and Open-Region Benchmark ($n=20$)

On the 900-frame open-region trajectory audit, $\operatorname{Comp}(G_{\mathrm{LGG}}(t))=\operatorname{Comp}(G_{\mathrm{LOS}}(t))$ held across $900/900$ frames with zero component discrepancies, directly illustrating Theorem 1. Across the 20-seed open benchmark (Table II, Fig. 3), the proposed complete controller discovered all $6/6$ followers in $20/20$ seeds ($42.03 \pm 0.48\,\mathrm{s}$), maintained $100.0\% \pm 0.0\%$ return-phase physical and Smooth LGG connectivity, and achieved $100.00\% \pm 0.00\%$ zero-slack 2-D CBF-QP feasibility (maximum slack residual $1.39\times 10^{-17}\,\mathrm{m/s}$, numerical zero). Compared with `transport_only`, the 2-D diffeomorphic CBF-QP increased minimum pairwise inter-robot safety margin by $44.6\%$ from $0.1185 \pm 0.0032\,\mathrm{m}$ (descriptive $95\%$ $t$-interval $[0.117,0.120]\,\mathrm{m}$) to $0.1715 \pm 0.0053\,\mathrm{m}$ ($[0.169,0.174]\,\mathrm{m}$) while tightening final recovery radius by $10.2\%$ from $4.254 \pm 0.147\,\mathrm{m}$ ($[4.185,4.323]\,\mathrm{m}$) to $3.819 \pm 0.137\,\mathrm{m}$ ($[3.755,3.883]\,\mathrm{m}$). As shown in Fig. 4, leader-relative RMS tracking error remains uniformly bounded during patrol and return before contracting smoothly once the leader halts, while the noise-matched URED observer maintains a steady-state mean velocity RMSE of $0.0987 \pm 0.0019\,\mathrm{m/s}$ (position RMSE $0.0419 \pm 0.0033\,\mathrm{m}$). High-rate discretization at $\Delta t=0.04\,\mathrm{s}$ ($n=3$) likewise yielded $100.0\%$ connectivity and $100.0\%$ zero-slack QP feasibility.

![Twenty-seed open-region distributions ($n=20$ per controller) for (a) maximum active network diameter and (b) final recovery radius around the leader, showing raw seed outcomes and sample Mean $\pm$ SD.](results/connectivity_open_20seeds_summary.pdf){width=0.95\linewidth}

![Time-domain open-region diagnostics (Seed 0): (a) RMS leader-relative tracking error across patrol ($t\le 45\,\mathrm{s}$), return ($45<t\le 87\,\mathrm{s}$), and stationary recovery dwell ($t>87\,\mathrm{s}$); (b) edge-local URED relative-velocity RMSE.](results/connectivity_convergence_diagnostic.pdf){width=0.95\linewidth}

### B. Sparse Nonconvex Obstacle Stress Benchmark ($n=20$)

In the 20-seed nonconvex obstacle stress scene (Table II, Fig. 5), all $20/20$ episodes discovered all $6/6$ followers ($42.72 \pm 0.62\,\mathrm{s}$) and retained $100.0\% \pm 0.0\%$ return-phase physical and Smooth LGG connectivity, with minimum physical ray clearance $0.0801\,\mathrm{m} > c_{\min}=0.080\,\mathrm{m}$. Crucially, eliminating the 1-D axle-center heading singularity via the 2-D offset-point diffeomorphism yielded **strictly positive physical safety margins across all 20 seeds**: center-to-obstacle clearance averaged $0.2031 \pm 0.0021\,\mathrm{m}$ ($[0.2008,0.2070]\,\mathrm{m}$), corresponding to a derived wall body-clearance margin $h_{\min}^{\mathrm{obs}} = d_{\mathrm{obs}}-0.14\,\mathrm{m}$ of $+0.0631 \pm 0.0021\,\mathrm{m}$ (range $[+0.0608,+0.0670]\,\mathrm{m}$, descriptive $95\%$ $t$-interval $[0.0622,0.0641]\,\mathrm{m}$, zero wall intrusions), and minimum pairwise robot separation margin $+0.0781\,\mathrm{m}$ (zero robot-robot collisions). The 2-D CBF-QP was zero-slack feasible on $98.97\% \pm 0.35\%$ of active steps ($[98.11\%,99.56\%]$, $95\%$ $t$-interval $[98.80\%,99.13\%]$), with brief soft-slack relaxations (mean peak residual $0.0648 \pm 0.0205\,\mathrm{m/s}$, worst seed $0.1152\,\mathrm{m/s}$) occurring only during multi-robot corner congestion without violating physical body buffers.

![Twenty-seed sparse nonconvex obstacle stress diagnostics ($n=20$): (a) minimum wall body-clearance margin above $r_{\mathrm{body}}+\delta_o=0.14\,\mathrm{m}$; (b) minimum pairwise inter-robot margin above $2r_{\mathrm{body}}=0.20\,\mathrm{m}$; (c) zero-slack 2-D CBF-QP feasibility percentage; and (d) peak QP slack residual.](results/connectivity_obstacles_20seeds_summary.pdf){width=0.95\linewidth}

### C. Full-Scale $30\,\mathrm{m}\times 22\,\mathrm{m}$ Mapped Office Multi-Hop Benchmark ($n=10$)

Fig. 6 and Table II report the 10-seed comparative evaluation in the full-scale mapped office floorplan ($N_f=7$ scattered followers across rooms and narrow $0.52\text{--}0.70\,\mathrm{m}$ doorways). Under the strict asymmetric boundary (only leader $0$ uses the static map offline; all 7 followers remain completely map-free and wireless-free), the proposed four-module controller discovered all $7/7$ followers in $10/10$ seeds ($247.04 \pm 3.25\,\mathrm{s}$), sustained **$100.00\% \pm 0.00\%$ physical LOS connectivity throughout both the $255\,\mathrm{s}$ building patrol and the $145\,\mathrm{s}$ return/recovery phase**, and maintained $100.00\% \pm 0.00\%$ Smooth LGG connectivity. Across all 10 seeds, minimum physical LOS clearance remained above $0.08001\,\mathrm{m}$, minimum wall body-clearance margin remained strictly positive at $+0.0496 \pm 0.0195\,\mathrm{m}$ (range $[+0.0084,+0.0605]\,\mathrm{m}$, zero wall collisions), and minimum inter-robot margin remained strictly positive at $+0.0507 \pm 0.0179\,\mathrm{m}$ (range $[+0.0264,+0.0854]\,\mathrm{m}$, zero inter-robot collisions). At $T=400\,\mathrm{s}$, the leader returned within $0.0718 \pm 0.0042\,\mathrm{m}$ of the recovery anchor $(-10.0,-8.0)\,\mathrm{m}$ while compacting the 7-follower multi-hop chain inside a $4.767 \pm 0.828\,\mathrm{m}$ radius (Fig. 6(a)). Zero-slack 2-D QP feasibility averaged $86.04\% \pm 1.63\%$ ($[82.18\%,87.79\%]$), with bounded soft slack ($0.398 \pm 0.070\,\mathrm{m/s}$) absorbing transient geometric squeezes when up to eight robots threaded single-file $0.52\text{--}0.70\,\mathrm{m}$ doorways.

By contrast, when the witness-relaxed 2-D CBF-QP and leader tangential CBF pacing are removed (`transport_only`, retaining the identical URED observer, Smooth LGG graph, and visibility-pivot law), the leader outruns trailing corner relays: patrol connectivity drops to $23.27\% \pm 0.02\%$, return-phase physical and Smooth LGG connectivity collapse to **$0.00\% \pm 0.00\%$ in all 10 seeds**, followers collide with doorway jambs ($h_{\min}^{\mathrm{obs}} = -0.0842 \pm 0.0132\,\mathrm{m}$) and teammates ($h_{\min}^{\mathrm{col}} = -0.1981 \pm 0.0604\,\mathrm{m}$), and stranded robots remain $23.495 \pm 0.015\,\mathrm{m}$ from the recovery zone.

![Full-scale $30\,\mathrm{m}\times 22\,\mathrm{m}$ mapped office retrieval benchmark: (a) Seed-0 spatial trajectories and final retrieved 8-robot Smooth LGG chain (emerald edges) around the recovery zone $(-10,-8)\,\mathrm{m}$; (b) 10-seed task completion, patrol/return LOS connectivity, and zero-slack QP feasibility comparing the proposed complete controller against `transport_only` ($n=10$ each); (c) per-seed minimum certified wall body, robot separation, and LOS excess margins.](results/connectivity_office_retrieval_figure.pdf){width=0.98\linewidth}

### D. Sensitivity Sweeps and Topology / Dropout Ablations

Fig. 7 and Table III summarize the sensitivity and ablation suites:
1. *Sensor-noise robustness:* Scaling range, bearing, and clearance noise from $\kappa_\epsilon=0$ to $\kappa_\epsilon=3$ ($3\sigma_m=0.036\,\mathrm{m}$, $n=5$ seeds per level) preserved $100.0\%$ return connectivity and $100.0\%$ zero-slack QP feasibility across all 20 runs, while mean URED velocity RMSE rose modestly from $0.0985 \pm 0.0019\,\mathrm{m/s}$ ($\kappa_\epsilon=1$) to $0.1250 \pm 0.0014\,\mathrm{m/s}$ ($\kappa_\epsilon=3$), confirming that noise-matched regularization ($\epsilon_{\mathrm{reg}}=0.022\,\mathrm{m}$) suppresses differentiator chattering.
2. *Team-size scalability:* Varying $N_f$ from $2$ to $6$ followers ($n=5$ seeds each) retained $100.0\%$ return physical connectivity and $99.98\%\text{--}100.00\%$ zero-slack QP feasibility, with discovery completion scaling along the patrol sweep from $2.84\,\mathrm{s}$ to $42.22\,\mathrm{s}$ and maximum network diameter growing smoothly from $1.761\,\mathrm{m}$ to $4.133\,\mathrm{m}$.
3. *Smooth vs. Binary LGG ablation:* In nonconvex obstacles ($n=5$ seeds each), because both rules share our noise-matched URED observer and witness hysteresis $\delta_s=0.045$, discrete support transitions over $900$ frames remained low in both variants ($29.4 \pm 1.1$ support crossings at $\bar w>0.05$ and $31.6 \pm 1.1$ edge transitions for Smooth LGG vs. $23.8 \pm 3.0$ crossings at $\bar w>0.5$ and $25.0 \pm 3.5$ transitions for Margin-Gated Binary LGG, both retaining $100.0\%$ connectivity and $\approx 99.0\%$ QP feasibility). Crucially, whereas Binary LGG injects instantaneous $\Delta\bar w\in\{0.5,1.0\}$ weight discontinuities into (11) and (12), Smooth LGG transfers load continuously ($C^1$) and reduces peak network diameter from $4.589 \pm 0.081\,\mathrm{m}$ to $4.325 \pm 0.156\,\mathrm{m}$.
4. *Redundant-edge dropout:* Forcing a 5-second exogenous loss on $[50,55]\,\mathrm{s}$ of an active redundant leader-connected LOS edge across $n=10$ seeds resulted in $10/10$ episodes preserving $100.0\%$ return physical connectivity, $100.0\%$ Smooth LGG connectivity, and $100.0\%$ zero-slack QP feasibility.

![Sensitivity diagnostics ($n=5$ seeds per point, Mean $\pm$ SD): (a) zero-slack QP feasibility and (b) edge-local URED velocity RMSE across observation noise multiplier $\kappa_\epsilon\in[0,3]$; (c) maximum discovery time and (d) maximum network diameter across follower team sizes $N_f\in\{2,\dots,6\}$.](results/connectivity_sweeps_combined.pdf){width=0.95\linewidth}

\begin{table}[!t]
\centering
\caption{Ablation and Diagnostic Suite Summary (Mean $\pm$ Sample SD)}
\label{tab:ablations}
\footnotesize
\setlength{\tabcolsep}{3.6pt}
\begin{tabular}{@{}lcccc@{}}
\toprule
Diagnostic Suite & Return LOS (\%) & QP Feas. (\%) & Key Diagnostic & Value \\
\midrule
Smooth LGG ($\tau_s=0.04$, $n=5$) & $100.0 \pm 0.0$ & $98.91 \pm 0.31$ & Peak diameter (m) & $4.325 \pm 0.156$ \\
Binary LGG ($\tau_s\to 0^+$, $n=5$) & $100.0 \pm 0.0$ & $99.04 \pm 0.21$ & Peak diameter (m) & $4.589 \pm 0.081$ \\
Noise $\kappa_\epsilon=3.0$ ($n=5$) & $100.0 \pm 0.0$ & $100.00 \pm 0.00$ & URED RMSE (m/s) & $0.1250 \pm 0.0014$ \\
Team size $N_f=6$ ($n=5$) & $100.0 \pm 0.0$ & $100.00 \pm 0.00$ & Max diameter (m) & $4.133 \pm 0.047$ \\
5-s Edge Dropout ($n=10$) & $100.0 \pm 0.0$ & $100.00 \pm 0.00$ & Min robot marg. & $+0.171\,\mathrm{m}$ \\
High-rate $\Delta t=0.04\,\mathrm{s}$ ($n=3$) & $100.0 \pm 0.0$ & $100.00 \pm 0.00$ & Min robot marg. & $+0.176\,\mathrm{m}$ \\
\bottomrule
\end{tabular}
\end{table}

## IX. Limitations, Provenance, and Conclusion

### A. Explicit Scope Boundaries and Conditional Feasibility

In accordance with rigorous control-theoretic reporting standards, mathematical conclusions and simulation diagnostics must remain clearly separated:
1. *Conditional QP feasibility vs. formal zero-slack invariance:* Theorems 2 and 3 invoke Assumption A5 (zero-slack 2-D CBF-QP feasibility). While zero-slack feasibility held at $100.00\%$ in open space, it averaged $98.97\%$ in sparse nonconvex obstacles and $86.04\%$ in the $30\,\mathrm{m}\times 22\,\mathrm{m}$ office due to simultaneous wall, inter-robot, and multi-hop LOS constraints inside $0.52\text{--}0.70\,\mathrm{m}$ single-file doorways. Although our conservative $\ell$-buffered margins kept physical wall and inter-robot clearances strictly positive across all 50 multi-seed primary runs (zero collisions), time steps with $\varepsilon_i\neq 0$ step outside Assumption A5 and represent empirical soft-constraint recovery rather than unconditional formal invariance.
2. *Swept-coverage and permanent-severance boundaries:* Activation requires the active team to sweep each waiting follower's buffered discovery set $\mathcal D_q$ (Assumption A4); followers hidden inside unvisited rooms cannot be discovered. Likewise, the 5-second dropout diagnostic tests only *redundant* edge loss; exogenous severance of every LOS bridge to a component cannot be recovered without a map or search replanner.
3. *Sensor and hardware transfer gaps:* The simulator models bounded planar odometry, Gaussian range-bearing/clearance noise, and first-order unicycle kinematics, but omits wheel slip, camera field-of-view occlusion by robot bodies, lighting dropouts, and embedded latency. Hardware validation on physical differential-drive platforms with onboard LiDAR/UWB-free visual tags remains essential future work.

### B. Reproducibility and Procedural Provenance Note

All deterministic simulator modules, parallel multi-seed benchmark scripts, raw CSV/JSON records, SHA-256 file-integrity manifests (`source_hash_manifest.json`), and structured claim/consistency audit registries accompany this study archive, structured using the open procedural verification workflow of Scientific Agent Skills [@kassis2026skills]. Bibliographic DOI records were screened locally; accountable human author sign-off on full-text external citation locators and journal submission declarations remains recorded as pending in `manuscript_manifest.json`.

### C. Conclusion

We have presented a communication-free, map-asymmetric four-module traditional control architecture for opportunistic multi-robot retrieval under strict LOS connectivity constraints. By integrating a noise-matched local URED velocity observer, a scale-invariant stateless Smooth LoS-Gabriel graph reconstruction, protrusion-gated visibility-pivot corner transport, and a full-rank look-ahead offset-point 2-D CBF-QP with witness-relaxed barriers, the proposed method eliminates both topological corner chord lock-in and the 1-D nonholonomic axle-center heading singularity without wireless communication, prescribed formations, or stored spanning trees.

## Appendix A. Mathematical Proofs

### A. Proof of Lemma 1 and Theorem 1

For any $\kappa>0$, $\operatorname{smax}_\kappa(a,b)=\kappa^{-1}\ln(e^{\kappa a}+e^{\kappa b}) > \max(a,b)$. Hence for $j^\star\in\arg\min_{j\in\mathcal N_i^a(t)} s_{ij}$ and any $m\in\mathcal N_i^a(t)\setminus\{j^\star\}$, $s_{imj^\star}^{\mathrm{br}}=\operatorname{smax}_\kappa(s_{im},s_{mj^\star}^{(i)})\ge s_{im}\ge s_{ij^\star}$, which implies $(s_{ij^\star}-s_{imj^\star}^{\mathrm{br}}-\delta_s)/\tau_s \le -\delta_s/\tau_s < 0$. Because $S(z)=0$ for $z\le 0$, $\phi_{ij^\star m}=0$ for all $m$, establishing $w_{ij^\star}=\chi_{ij^\star}$ in Lemma 1.

For Theorem 1, $\mathcal E_{\mathrm{core}}\subseteq\mathcal E_{\mathrm{LGG}}\subseteq\mathcal E_{\mathrm{LOS}}$ implies $\operatorname{Comp}(G_{\mathrm{core}})\subseteq\operatorname{Comp}(G_{\mathrm{LGG}})\subseteq\operatorname{Comp}(G_{\mathrm{LOS}})$. Conversely, sort the finite set $\mathcal E_{\mathrm{rem}}=\mathcal E_{\mathrm{LOS}}(t)\setminus\mathcal E_{\mathrm{core}}(t)$ in non-increasing true geometric stress $s_{e_1}^{\mathrm{true}}\ge\dots\ge s_{e_M}^{\mathrm{true}}$. Any $e=(i,j)\in\mathcal E_{\mathrm{rem}}$ has $\min(w_{ij},w_{ji})=0$ while $\chi_{ij}=\chi_{ji}=1$; without loss of generality $w_{ij}=0$, so at least one witness $m\in\mathcal N_i^a\setminus\{j\}$ saturates $\phi_{ijm}=1$, requiring $\widehat s_{ij}^{(i)}-\widehat s_{imj}^{\mathrm{br},(i)}\ge\delta_s+\tau_s$. By A7 ($\delta_r^{\mathrm{wit}}\ge 2\bar e_r$, $\delta_\ell^{\mathrm{wit}}\ge 2\bar e_c$), both $(i,m)$ and $(m,j)$ belong to $\mathcal E_{\mathrm{LOS}}(t)$, and by A3 ($|\widehat s-s^{\mathrm{true}}|\le\bar\sigma_s$),
\[
\begin{aligned}
\max\bigl(s_{im}^{\mathrm{true}},s_{mj}^{\mathrm{true}}\bigr)
&\le \widehat s_{imj}^{\mathrm{br},(i)} + \bar\sigma_s
\le \widehat s_{ij}^{(i)} - \delta_s - \tau_s + \bar\sigma_s\\
&\le s_{ij}^{\mathrm{true}} - (\delta_s - 2\bar\sigma_s) - \tau_s < s_{ij}^{\mathrm{true}},
\end{aligned}
\tag{18}
\]
since $\delta_s > 2\bar\sigma_s$ under A7. Recursively replacing each removed edge down the finite stress-ordered list strictly decreases true stress and terminates in at most $M$ steps on a path inside $\mathcal E_{\mathrm{core}}(t)$, establishing (16). $\square$

### B. Proof of Lemma 2 and Theorem 2

Differentiating $q_i=p_i+\ell t_i(\theta_i)$ gives $\dot q_i = v_i t_i + \ell\omega_i n_i = M(\theta_i)[v_i,\omega_i]^{\mathsf T}$. Because $\{t_i,n_i\}$ is orthonormal, $\det M(\theta_i)=\ell(\cos^2\theta_i+\sin^2\theta_i)=\ell>0$. Since $\|q_i-p_i\|_2=\ell$ and both $d_{\mathrm{obs}}(\cdot)$ and $\|\cdot\|_2$ are $1$-Lipschitz, $h_i^{\mathrm{obs}}(q_i)\ge 0\implies d_{\mathrm{obs}}(p_i)\ge d_{\mathrm{obs}}(q_i)-\ell\ge r_{\mathrm{body}}+\delta_o$, $h_{ik}^{\mathrm{col}}\ge 0\implies\|p_i-p_k\|_2\ge 2r_{\mathrm{body}}+\delta_c$, and $h_{ij}^r\ge 0\implies\|p_i-p_j\|_2\le R_s-\delta_r$. At each interior quadrature point $\tau_k\in(0,1)$, $\|(1-\tau_k)p_i+\tau_k p_j - ((1-\tau_k)q_i+\tau_k p_j)\|_2=(1-\tau_k)\ell\le\ell$; combining $1$-Lipschitzness of $d_{\mathrm{obs}}$ with (3) yields $\min_k d_{\mathrm{obs}}(s_k^p)\ge\tilde c(q_i,p_j)-\ell\ge c_{\min}+\delta_\ell$, and dense quadrature spacing $\Delta s$ bounds inter-sample deviation by $\Delta_{\mathrm{quad}}\le\Delta s/2$, completing Lemma 2.

Under A3 and A5, zero-slack feasibility of (15) implies $\dot h_i^{\mathrm{obs}}\ge-\gamma_o h_i^{\mathrm{obs}}$ and $\dot h_{ik}^{\mathrm{col}}\ge-\gamma_c h_{ik}^{\mathrm{col}}$, so $h(t)\ge e^{-\gamma(t-t_a)}h(t_a)\ge 0$. For any un-relaxed bridge $(i,j)$ with $w_{ij}=w_{ji}=1$, $M_a(1-w_{ij})=0$ in (15), enforcing $\dot h_{ij}^a+\gamma_a h_{ij}^a\ge 0$ ($a\in\{r,\ell\}$) and preserving $(i,j)\in\mathcal E_{\mathrm{LOS}}$. Conversely, $1-w_{ij}>0$ permits $h_{ij}^a$ to approach zero only while at least one active witness $m$ certifies a lower-stress bridge; by Theorem 1, releasing witness-relaxed chords preserves $\operatorname{Comp}(G_{\mathrm{core}})=\operatorname{Comp}(G_{\mathrm{LOS}})$. Under A4, each discoverable follower activates within one sample $\Delta t$ of $\mathcal D_q$ entry and attaches via a unit-weight edge by Lemma 1; induction over at most $N_f$ activations and non-Zeno switches (A6) establishes global leader-rooted connectivity in Theorem 2. $\square$

### C. Proof of Theorem 3

On any fixed-active-set interval $[t_k,t_{k+1})$, write $\widehat H(t)=H(t)+\Delta H(t)$ with $0<\underline\lambda I\preceq H(t)=H(t)^{\mathsf T}\preceq\overline\lambda I$ (A6) and $\|\Delta H(t)\|_2\le\bar\ell$ (A8). Because $M(t)=I+k_v H(t)$ commutes with $H(t)$ and $\mu\mapsto k_p\mu/(1+k_v\mu)$ is strictly increasing on $[\underline\lambda,\overline\lambda]$, $\lambda_{\min}(k_p M^{-1}H)\ge a_0 := k_p\underline\lambda/(1+k_v\overline\lambda)>0$ and $\|M^{-1}\|_2\le 1$. With $K(t)=k_v\Delta H(t)$ and $r=k_v\|M^{-1}\|_2\bar\ell < 1$ (A8), the Neumann series yields $\|(M+K)^{-1}\|_2\le\|M^{-1}\|_2/(1-r)=b_\Delta$, and the resolvent identity $(M+K)^{-1}-M^{-1}=-(M+K)^{-1}K M^{-1}$ bounds the drift perturbation by
\[
\bigl\|k_p(M+K)^{-1}(H+\Delta H)-k_p M^{-1}H\bigr\|_2 \le k_p\chi_{\bar\ell}\bar\ell,
\tag{19}
\]
leaving $a_\Delta = a_0 - k_p\chi_{\bar\ell}\bar\ell > 0$. Differentiating the topology-independent Lyapunov function $V(e)=\frac12\|e\|_2^2$ (requiring no $\dot H$ derivative) along $\dot e = -k_p(M+K)^{-1}(H+\Delta H)e + (M+K)^{-1}q(t)$ with $q(t)=-(\mathbf 1_{n_a}\otimes I_2)\nu_0(t)+\eta(t)$ gives
\[
\dot V \le -a_\Delta\|e\|_2^2 + b_\Delta\|e\|_2\|q\|_2
\le -a_\Delta V + \frac{b_\Delta^2}{2a_\Delta}\|q\|_2^2.
\tag{20}
\]
Integrating (20) across all non-Zeno weight/support transitions on $[t_k,t]$ and taking square roots yields (17). Each activation at $t_k$ appends one follower within range $R_s-\delta_r$ of $\mathcal V_a(t_k^-)$, contributing $\|e(t_k^+)\|_2^2\le\|e(t_k^-)\|_2^2+\bar e_{\mathrm{act}}^2$ at most $N_f$ times. Once $\nu_0(t)\equiv 0$ at $p_0^\star\in\mathcal R_{\mathrm{rec}}$, $e^{-a_\Delta(t-T_{\mathrm{ret}})/2}\|e(T_{\mathrm{ret}})\|_2\to 0$ exponentially, establishing $\limsup_{t\to\infty}\|e(t)\|_2\le \frac{2b_\Delta}{a_\Delta}\bar\eta$. $\square$

## References
