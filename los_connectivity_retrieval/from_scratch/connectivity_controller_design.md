# Formation-Free LOS Connectivity Controller (Four-Module Upgraded Design)

## 1. Kinematics, Diffeomorphic Offset Point, and Local Sensing Model

Each physical vehicle $i\in\{0,1,\dots,N_f\}$ is a differential-drive robot with
axle-center position $p_i=[x_i,y_i]^{\mathsf T}\in\mathbb R^2$, heading
$\theta_i\in(-\pi,\pi]$, forward unit axis
$t_i=[\cos\theta_i,\sin\theta_i]^{\mathsf T}$, and left-normal axis
$n_i^\perp=[-\sin\theta_i,\cos\theta_i]^{\mathsf T}$:
\[
\dot p_i = v_i t_i + d_i,\qquad \dot\theta_i = \omega_i,\qquad \|d_i\|\le \bar d_i,
\]
subject to hard actuator bounds $v_i\in[v_{\min},v_{\max}]$ and
$|\omega_i|\le \omega_{\max}$, with wheel mapping
$\omega_{R,i}=(2v_i+b\omega_i)/(2r_w)$ and
$\omega_{L,i}=(2v_i-b\omega_i)/(2r_w)$.

To eliminate the relative-degree heading singularity of axle-center barrier
constraints ($\nabla_{p_i}h^{\mathsf T}t_i=0$ when a constraint normal is
orthogonal to $t_i$), each follower controls the look-ahead offset reference
point at $0<\ell<r_{\mathrm{body}}$:
\[
q_i = p_i + \ell t_i,\qquad
\dot q_i = v_i t_i + \ell\omega_i n_i^\perp = M(\theta_i)\begin{bmatrix}v_i\\\omega_i\end{bmatrix} = \mu_i\in\mathbb R^2,
\qquad \det M(\theta_i)=\ell>0.
\]
Because $\{t_i,n_i^\perp\}$ is orthonormal, $M(\theta_i)$ is globally
invertible and $\|\mu_i-\mu_i^{\mathrm{nom}}\|_2^2=(v_i-v_i^{\mathrm{nom}})^2+\ell^2(\omega_i-\omega_i^{\mathrm{nom}})^2$.

### Information-Asymmetric Boundary
- **Leader ($i=0$)**: Owns the static occupancy map offline to generate a
  clearance-monotone patrol route $\Gamma_c$ and return route $\Gamma_r$
  (`leader_global_plan`, guarded by `Config.leader_has_global_map = True`),
  satisfying strict actuator speed headroom $\bar v_0\le 0.72\,v_{\max}<v_{\max}$.
- **Followers ($i\in\{1,\dots,N_f\}$)**: Map-free, communication-free, and
  formation-free. Follower $i$ measures only its own odometry, noisy relative
  position $y_{ij}=r_{ij}+\epsilon_{ij}$ ($r_{ij}=p_j-p_i$) to visible robots,
  and local LiDAR obstacle distances strictly inside its sensing disk of radius
  $R_s+r_{\mathrm{probe}}$.

### Module 1: Semi-Implicit Noise-Matched URED Observer & $C^\infty$ Soft-Min Clearance
For every locally visible ordered edge $(i,j)$, robot $i$ runs a semi-implicit,
noise-regularized URED relative-motion observer with innovation
$z_{ij}=\widehat r_{ij}-y_{ij}$ and $\operatorname{sat}_{\varepsilon_o}(z)=z/\sqrt{z^2+\varepsilon_o^2}$:
\[
\begin{aligned}
\widehat s_{ij}^{+} &= \operatorname{proj}_{\|\cdot\|\le\bar s}\!\Bigl(\widehat s_{ij} - \Delta t\,k_{d2}\Phi_2(z_{ij})\Bigr),\\
\widehat r_{ij}^{+} &= \widehat r_{ij} + \Delta t\Bigl(-k_{d1}\Phi_1(z_{ij}) + \widehat s_{ij}^{+}\Bigr),
\end{aligned}
\]
reconstructing $\widehat p_j=p_i+\widehat r_{ij}$ and
$\widehat v_j=v_i+\widehat s_{ij}$ without wireless velocity packets.

Along dense segment samples $s_k(a,b)=(1-\tau_k)a+\tau_k b$ ($\tau_k=k/(M-1)$,
spacing $\Delta s\le 0.06\,\mathrm{m}$) within the local LiDAR disk, let
$(d_k,g_k)=(d_{\mathrm{obs}}(s_k),\nabla d_{\mathrm{obs}}(s_k))$ and
$d_{\min}=\min_k d_k$. The $C^\infty$ soft-minimum clearance
\[
\tilde c(a,b) = -\frac{1}{\beta_c}\ln\sum_{k=0}^{M-1} e^{-\beta_c d_k}
= d_{\min} - \frac{1}{\beta_c}\ln\sum_{k=0}^{M-1} e^{-\beta_c(d_k-d_{\min})}
\]
satisfies the strict smooth lower bound $d_{\min}-\frac{\ln M}{\beta_c}\le\tilde c(a,b)\le d_{\min}$
and yields exact same-sign analytical endpoint Jacobians and soft occlusion
geometry via $\theta_k=e^{-\beta_c(d_k-d_{\min})}/\sum_l e^{-\beta_c(d_l-d_{\min})}$:
\[
\nabla_a\tilde c = \sum_{k=0}^{M-1}\theta_k(1-\tau_k)g_k,\quad
\nabla_b\tilde c = \sum_{k=0}^{M-1}\theta_k\tau_k g_k,\quad
q^c = \sum_{k=0}^{M-1}\theta_k(s_k-d_k g_k),\quad
n^c = \operatorname{unit}\!\left(\sum_{k=0}^{M-1}\theta_k g_k\right).
\]

## 2. Module 2: Stateless $C^1$ Smooth LoS-Gabriel Graph
With scale-invariant reference range $R_{\mathrm{ref}}=R_s-\delta_r$, each
active visible edge $(i,j)$ is assigned smooth distance-occlusion stress
\[
s_{ij} = \operatorname{smax}_\kappa\!\left(
\frac{\widehat d_{ij}}{R_{\mathrm{ref}}},\;
\frac{[c_{\mathrm{ref}}-\widehat c_{ij}]_+}{c_{\mathrm{ref}}-c_{\min}}
\right) + \eta_s\frac{\widehat d_{ij}}{R_{\mathrm{ref}}}.
\]
For any visible active candidate witness $m\in\mathcal N_i^a\setminus\{j\}$
whose reconstructed bridge $(m,j)$ satisfies certified local margins
$\widehat d_{mj}^{(i)}\le R_s-\delta_r^{\mathrm{wit}}$ and
$\widehat c_{mj}^{(i)}\ge c_{\min}+\delta_\ell^{\mathrm{wit}}$, define
$s_{imj}^{\mathrm{br}}=\operatorname{smax}_\kappa(s_{im},s_{mj}^{(i)})$ and
\[
\phi_{ijm} = S\!\left(\frac{s_{ij}-s_{imj}^{\mathrm{br}}-\delta_s}{\tau_s}\right)
S\!\left(\frac{s_{\mathrm{safe}}-s_{imj}^{\mathrm{br}}}{\tau_s}\right),\qquad
w_{ij} = \chi_{ij}\prod_{m\in\mathcal N_i^a\setminus\{j\}}(1-\phi_{ijm})\in[0,1],
\]
where $S(z)=\operatorname{clip}_{[0,1]}(z)^2(3-2\operatorname{clip}_{[0,1]}(z))$.
Because $\operatorname{smax}_\kappa(s_{im},s_{mj}^{(i)})\ge s_{im}\ge s_{ij^\star}$
for $j^\star=\arg\min_{j\in\mathcal N_i^a}s_{ij}$, $\phi_{ij^\star m}\equiv 0$
holds identically without any discontinuous `argmin` override.

## 3. Module 3: Stateless Visibility-Pivot Geodesic Transport
To prevent doorway deadlocks without global maps or stored waypoints, define the
nonconvex corner protrusion depth
$\Delta c_{ij}^{\mathrm{ncvx}}=\min(d_{\mathrm{obs}}(p_i),d_{\mathrm{obs}}(\widehat p_j))-c_{ij}^{\min}$.
Whenever $\Delta c_{ij}^{\mathrm{ncvx}}>\delta_{\mathrm{ncvx}}$ and
$\tilde c_{ij}<c_{\mathrm{piv}}$, a smooth gate $\sigma_{ij}\in[0,1]$ shifts edge
cohesion from direct free-radius attraction
$\psi_{\mathrm{coh}}(\widehat r_{ij})=\max(0,\|\widehat r_{ij}\|-d_{\mathrm{free}})\,\widehat r_{ij}/\|\widehat r_{ij}\|$
toward the corner-clearing tangential-normal visibility pivot:
\[
p_{ij}^{\mathrm{vis}} = q_{ij}^c + r_{\mathrm{piv}} n_{ij}^c + r_{\mathrm{tan}} t_{ij}^c,\qquad
t_{ij}^c = \operatorname{sgn}\!\bigl((\widehat p_j-q_{ij}^c)^{\mathsf T}(n_{ij}^c)^\perp\bigr)(n_{ij}^c)^\perp.
\]
With leader-beacon pinning factor $\beta_0\ge 1$ on $j=0$ and degree
normalization $\tilde w_{ij}=\beta_{ij}w_{ij}/\max(1,\sum_k \beta_{ik}w_{ik})$,
the nominal planar follower velocity is
\[
u_i^{\mathrm{nom}} = k_p\sum_{j\in\mathcal N_i^a}\tilde w_{ij}
\Bigl((1-\sigma_{ij})\psi_{\mathrm{coh}}(\widehat r_{ij})+\sigma_{ij}(p_{ij}^{\mathrm{vis}}-p_i)\Bigr)
+ k_v\sum_{j\in\mathcal N_i^a}\tilde w_{ij}\widehat s_{ij}
+ u_i^{\mathrm{sep}}.
\]

## 4. Module 4: Witness-Relaxed Diffeomorphic 2-D Convex CBF-QP
Nominal planar velocity $u_i^{\mathrm{nom}}$ maps to nonsingular forward-aligning
rates $v_i^{\mathrm{nom}}=\operatorname{clip}(\|u_i^{\mathrm{nom}}\|\max(0,\cos e_{\theta,i}),0,v_{\max})$,
$\omega_i^{\mathrm{nom}}=\operatorname{clip}(k_\theta e_{\theta,i},-\omega_{\max},\omega_{\max})$,
and $\mu_i^{\mathrm{nom}}=M(\theta_i)[v_i^{\mathrm{nom}},\omega_i^{\mathrm{nom}}]^{\mathsf T}$.
Each follower solves the unified 2-D convex QP in $\mu_i=M(\theta_i)[v_i,\omega_i]^{\mathsf T}$:
\[
\begin{aligned}
\min_{\mu_i\in\mathcal U_i(\theta_i),\,\varepsilon_i\ge 0}\quad &
\frac12\|\mu_i-\mu_i^{\mathrm{nom}}\|_2^2
+ \frac12\rho_{\mathrm{safe}}\|\varepsilon_i^{\mathrm{safe}}\|_2^2
+ \frac12\rho_{\mathrm{conn}}\|\varepsilon_i^{\mathrm{conn}}\|_2^2\\
\mathrm{s.t.}\quad &
g_o(q_i)^{\mathsf T}\mu_i + \varepsilon_{i}^{\mathrm{obs}} \ge -\gamma_o h_i^{\mathrm{obs}}(q_i),\\
&(n_{ik}^q)^{\mathsf T}\mu_i + \varepsilon_{ik}^{\mathrm{col}} \ge -\gamma_c h_{ik}^{\mathrm{col}}(q_i,\widehat p_k^{\mathrm{raw}}) + (n_{ik}^q)^{\mathsf T}\widehat v_k,\quad \forall k\in\mathcal N_i^{\mathrm{vis}},\\
&-(n_{ij}^q)^{\mathsf T}\mu_i + \varepsilon_{ij}^{r} \ge -\gamma_r h_{ij}^{r}(q_i,\widehat p_j) - (n_{ij}^q)^{\mathsf T}\widehat v_j - M_r(1-w_{ij}),\quad \forall j\in\mathcal N_i^{\mathrm{LGG}},\\
&(\nabla_{q_i}\tilde c_{ij}^q)^{\mathsf T}\mu_i + \varepsilon_{ij}^{\ell} \ge -\gamma_\ell h_{ij}^{\ell}(q_i,\widehat p_j) - (\nabla_{\widehat p_j}\tilde c_{ij}^q)^{\mathsf T}\widehat v_j - M_\ell(1-w_{ij}),\quad \forall j\in\mathcal N_i^{\mathrm{LGG}},
\end{aligned}
\]
where $\mathcal U_i(\theta_i)=\{\mu_i=v_i t_i+\ell\omega_i n_i^\perp: v_i\in[v_{\min},v_{\max}],\,|\omega_i|\le\omega_{\max}\}$,
$h_i^{\mathrm{obs}}(q_i)=d_{\mathrm{obs}}(q_i)-(r_{\mathrm{body}}+\ell+\delta_o)$,
$h_{ik}^{\mathrm{col}}=d_{ik}^q-(2r_{\mathrm{body}}+\ell+\delta_c)$,
$h_{ij}^r=(R_s-\delta_r-\ell)-d_{ij}^q$, and
$h_{ij}^\ell=\tilde c(q_i,\widehat p_j)-(c_{\min}+\delta_\ell+0.5\ell)$.
Exact active-set polygon enumeration returns the exact zero-slack optimum
($\varepsilon_i=0$) whenever the feasible polygon is nonempty; otherwise the
strongly convex 2-D box relaxation returns the minimum-slack realization and logs
a diagnostic feasibility miss.
