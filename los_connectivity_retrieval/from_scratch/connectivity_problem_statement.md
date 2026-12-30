# Problem Statement: Communication-Free Opportunistic Multi-Robot Retrieval With Witness-Relaxed LOS Connectivity Control

## 1. Mission Setting and Asymmetric Information Boundary

One leader robot ($i=0$) and $N_f < \infty$ initially stationary follower robots ($i\in\{1,\dots,N_f\}$) operate in a two-dimensional workspace $\mathcal W \subset \mathbb R^2$ populated by static nonconvex obstacles $\mathcal O \subset \mathcal W$. No robot possesses an inter-robot wireless communication channel: neither planned trajectories, control inputs, global coordinates, edge weights, nor parent-child topology assignments are transmitted across robots.

Each robot measures its own planar odometry $(p_i,\theta_i,v_i,\omega_i)$, detects local obstacle boundaries within its onboard range-scan horizon $R_s + r_{\mathrm{probe}}$, and—whenever an unobstructed line-of-sight (LOS) ray exists within sensing radius $R_s$—obtains noisy relative range and bearing measurements $(\widehat\rho_{ij},\widehat\beta_{ij})$ together with local segment clearance estimates $\widehat c_{ij}$ to visible teammates. The leader carries a passive visual/fiducial signature distinguishable under direct LOS.

In mapped indoor deployments (such as the $30\,\mathrm{m}\times 22\,\mathrm{m}$ multi-room office environment), the information structure is strictly asymmetric:
- **Leader ($i=0$)**: May access a static occupancy grid offline prior to departure (`Config.leader_has_global_map = True`) to plan an obstacle-feasible coverage polyline $\Gamma_c$ and return polyline $\Gamma_r$ terminating inside a designated recovery region $\mathcal R_{\mathrm{rec}}$. During online execution, the leader tracks $(\Gamma_c,\Gamma_r)$ and paces its tangential speed using only its own pose and local LOS measurements to adjacent active followers.
- **Followers ($i=1,\dots,N_f$)**: Remain strictly **map-free, communication-free, formation-free, and parent-tree-free**. Followers never access the occupancy map or leader reference path and react exclusively through local odometry, noisy relative LOS observations, and local range scans.

## 2. Physical Active LOS Graph

Let $\mathcal V_a(t)\subseteq\{0,1,\dots,N_f\}$ denote the active robot set containing leader $0$ and all followers activated up to time $t$. With body radius $r_{\mathrm{body}}$, required physical ray clearance $c_{\min}$, and conservative range/clearance buffers $(\delta_r,\delta_\ell)$, the certified physical LOS graph is
\[
G_{\mathrm{LOS}}(t) = \bigl(\mathcal V_a(t),\mathcal E_{\mathrm{LOS}}(t)\bigr),
\]
where an undirected edge $(i,j)$ belongs to $\mathcal E_{\mathrm{LOS}}(t)$ if and only if $i,j\in\mathcal V_a(t)$, $i\neq j$, and
\[
d_{ij}(t) = \|p_i(t)-p_j(t)\|_2 \le R_s - \delta_r,
\qquad
c_{ij}^{\mathrm{phys}}(t) = \min_{\tau\in[0,1]} d_{\mathrm{obs}}\bigl((1-\tau)p_i(t)+\tau p_j(t)\bigr) \ge c_{\min} + \delta_\ell.
\]
Global LOS connectivity requires every $i\in\mathcal V_a(t)$ to admit a path to leader $0$ in $G_{\mathrm{LOS}}(t)$. No geometric formation offsets are prescribed, and edges are permitted to appear, split around nonconvex corners, and release redundant chords dynamically.

## 3. Control Objectives and Explicit Scope Boundaries

Under explicit standing assumptions **A1–A8**, design a purely local, stateless traditional control architecture such that:
1. **Finite-Time Opportunistic Activation**: Every waiting follower whose buffered LOS discovery set $\mathcal D_q$ is swept by at least one active robot for one sampling period transitions to `ACTIVE` in finite time and attaches via at least one unit-weight edge.
2. **Stateless Chord Relaxation With Component Equivalence**: Redundant high-stress LOS chords across obstacle corners are smoothly relaxed whenever a locally certified two-hop witness provides a strictly lower-stress relay, while preserving $\operatorname{Comp}(G_{\mathrm{LGG}}(t)) = \operatorname{Comp}(G_{\mathrm{LOS}}(t))$ without stored spanning-tree pointers.
3. **Witness-Relaxed Nonholonomic Safety & Margin Invariance**: Un-relaxed critical LOS edges ($w_{ij}=1$), robot-obstacle clearances, and inter-robot separations remain forward invariant under differential-drive kinematics without artificial axle-center heading singularities.
4. **Nonconvex Corner Transport**: Leader motion propagates around $90^\circ$ pillars and narrow $0.52\text{--}0.70\,\mathrm{m}$ doorways via local visibility-pivot transport and Switching-Laplacian Input-to-State Stability (ISS).
5. **Practical Multi-Hop Retrieval**: Once the leader halts inside $\mathcal R_{\mathrm{rec}}$, all activated followers converge exponentially into an explicit compact practical recovery neighborhood around $p_0^\star$.

**Scope Exclusions**: No claim is made for followers whose feasible LOS discovery region is never swept by the active team, for time intervals in which simultaneous obstacle/inter-robot/LOS constraints render the local 2-D CBF-QP infeasible without slack, or after exogenous permanent severance of every LOS path to a disconnected component.
