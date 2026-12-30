# Formal Theoretical Analysis for Witness-Relaxed Diffeomorphic LOS Retrieval

## Standing Assumptions (Matched to Section III-F of Manuscript)

* **A1 (Reference Regularity & Actuator Headroom).** The leader patrol and
  return curves $(\Gamma_c,\Gamma_r)$ are piecewise $C^2$ with speed strictly
  bounded below the follower actuator ceiling, $\bar v_0 \le \eta_v v_{\max}$
  for $\eta_v\in(0,1)$ ($\eta_v=0.72$), and bounded acceleration.
* **A2 (Asymmetric Map Boundary).** Leader $0$ may access a static occupancy map
  offline to construct obstacle-feasible references preserving body clearance
  $r_{\mathrm{body}}+\delta_o$. Followers $1,\dots,N_f$ receive no map, route,
  or wireless packet, using only local noisy LOS measurements and local range
  scans within radius $R_s+r_{\mathrm{probe}}$.
* **A3 (Bounded Sensing & Observer Residuals).** Relative-position measurement
  error $\|\epsilon_{ij}\|\le\bar\epsilon$ and clearance measurement error
  $|e_{c,ij}|\le\bar e_c$ are uniformly bounded. Under bounded relative
  acceleration $\|a_{ij}\|\le L$, the noise-regularized semi-implicit URED
  observer yields uniformly ultimately bounded estimation errors
  $\|\tilde r_{ij}(t)\|\le\bar e_r$ and $\|\tilde s_{ij}(t)\|\le\bar e_s$ after
  a finite transient, inducing a bounded edge-stress estimation error
  $|\widehat s_{ij}^{(i)}-s_{ij}^{\mathrm{true}}|\le\bar\sigma_s$.
* **A4 (Swept Discovery Region).** Every follower $q$ claimed as discoverable
  possesses a nonempty buffered LOS discovery set
  $\mathcal D_q=\{x:\|x-p_q\|\le R_s-\delta_r-\ell,\ c(x,p_q)\ge c_{\min}+\delta_\ell+\ell\}$
  entered by at least one active robot for at least one sampling interval.
* **A5 (Zero-Slack Diffeomorphic QP Feasibility).** On every time interval for
  which the formal invariance guarantee is invoked, the 2-D offset-point CBF-QP
  admits a zero-slack solution ($\varepsilon_i=0$) within the actuator rectangle
  $\mathcal U_i(\theta_i)$, and threat obstacles enter the local sensing horizon
  prior to reaching the braking boundary.
* **A6 (Non-Zeno Topology & Uniform Pinned Spectrum).** Activation and support
  transitions are non-Zeno with positive dwell time, and every admissible
  symmetrized follower-pinned Laplacian $H(t)=(L_f(t)+D_0(t))\otimes I_2$ obeys
  $0<\underline\lambda I\preceq H(t)\preceq\overline\lambda I$.
* **A7 (Certified Local Two-Hop Witness Margin).** Candidate two-hop bridges
  $(m,j)$ reconstructed by observer $i$ are certified with conservative margins
  $\delta_r^{\mathrm{wit}}\ge 2\bar e_r$, $\delta_\ell^{\mathrm{wit}}\ge 2\bar e_c$,
  and stress hysteresis $\delta_s > 2\bar\sigma_s + \kappa^{-1}\ln 2$.
* **A8 (Small-Gain Directed-Weight Asymmetry).** The directed Laplacian
  perturbation $\Delta H(t)=\widehat H(t)-H(t)$ obeys $\|\Delta H(t)\|_2\le\bar\ell$
  with $r=k_v\|M^{-1}\|_2\bar\ell<1$ and
  $k_p\chi_{\bar\ell}\bar\ell < k_p\underline\lambda/(1+k_v\overline\lambda)$,
  where $M=I+k_v H$ and $\chi_{\bar\ell}=\frac{\|M^{-1}\|_2}{1-r}(1+k_v\|M^{-1}H\|_2)$.

---

## Lemma 1 (Smooth Minimum-Stress Edge Retention Without Hard Switching)
For any active robot $i$ with $\mathcal N_i^a(t)\neq\emptyset$, let
$j^\star\in\arg\min_{j\in\mathcal N_i^a(t)} s_{ij}$ in robot $i$'s local stress
evaluation. Because $\operatorname{smax}_\kappa(a,b)\ge\max(a,b)$, every
$m\in\mathcal N_i^a(t)\setminus\{j^\star\}$ satisfies
\[
s_{imj^\star}^{\mathrm{br}}=\operatorname{smax}_\kappa\bigl(s_{im},s_{mj^\star}^{(i)}\bigr)
\ge s_{im} \ge s_{ij^\star}
\implies s_{ij^\star}-s_{imj^\star}^{\mathrm{br}}-\delta_s \le -\delta_s < 0.
\]
Hence $\phi_{ij^\star m}=0$ for all $m$, and $w_{ij^\star}=\chi_{ij^\star}=1$ on
the certified interior without requiring any discontinuous `argmin` override.

## Theorem 1 (Noise-Robust No-Communication Component Equivalence)
Under **A3** and **A7**, define the mutually retained un-relaxed core
$\mathcal E_{\mathrm{core}}(t)=\{(i,j)\in\mathcal E_{\mathrm{LOS}}(t): \min(w_{ij},w_{ji})>0\}$
and the reconstructed graph $\mathcal E_{\mathrm{LGG}}(t)=\{(i,j)\in\mathcal E_{\mathrm{LOS}}(t):\bar w_{ij}>0\}$.
Then $\operatorname{Comp}(G_{\mathrm{core}}(t))=\operatorname{Comp}(G_{\mathrm{LGG}}(t))=\operatorname{Comp}(G_{\mathrm{LOS}}(t))$.

**Proof.** Since $\mathcal E_{\mathrm{core}}\subseteq\mathcal E_{\mathrm{LGG}}\subseteq\mathcal E_{\mathrm{LOS}}$,
component partitions refine monotonically in the forward direction. Conversely,
if a certified physical edge $(i,j)\in\mathcal E_{\mathrm{LOS}}$ has $w_{ij}=0$
(or $w_{ji}=0$), at least one witness $m$ at that endpoint satisfies
$\phi_{ijm}=1$, which requires $s_{ij}-s_{imj}^{\mathrm{br}}\ge\delta_s+\tau_s$
and certified local witness margins. By **A3** and **A7**, both $(i,m)$ and
$(m,j)$ belong to the true physical graph $\mathcal E_{\mathrm{LOS}}$, and their
true stresses satisfy
\[
\max\bigl(s_{im}^{\mathrm{true}},s_{mj}^{\mathrm{true}}\bigr)
\le s_{imj}^{\mathrm{br}} + \bar\sigma_s
\le s_{ij} - \delta_s - \tau_s + \bar\sigma_s
\le s_{ij}^{\mathrm{true}} - (\delta_s - 2\bar\sigma_s) - \tau_s
< s_{ij}^{\mathrm{true}}.
\]
Ordering all edges outside $\mathcal E_{\mathrm{core}}$ in non-increasing true
stress $s_{ij}^{\mathrm{true}}$ and recursively replacing each by its strictly
lower-true-stress two-hop bridge terminates in finitely many steps on paths
entirely inside $\mathcal E_{\mathrm{core}}$. $\square$

## Lemma 2 (Diffeomorphic Offset-Point to Axle-Center Margin Transfer)
Let $q_i=p_i+\ell t_i$ with $\|q_i-p_i\|=\ell$. Because the Euclidean norm and
signed obstacle distance $d_{\mathrm{obs}}(\cdot)$ are $1$-Lipschitz, and
$\tilde c(a,b)\le\min_k d_{\mathrm{obs}}(s_k(a,b))$ by construction:
1. $h_i^{\mathrm{obs}}(q_i)\ge 0 \implies d_{\mathrm{obs}}(p_i)\ge d_{\mathrm{obs}}(q_i)-\ell \ge r_{\mathrm{body}}+\delta_o$;
2. $h_{ik}^{\mathrm{col}}(q_i,p_k)\ge 0 \implies \|p_i-p_k\|\ge \|q_i-p_k\|-\ell \ge 2r_{\mathrm{body}}+\delta_c$;
3. $h_{ij}^r(q_i,p_j)\ge 0 \implies \|p_i-p_j\|\le \|q_i-p_j\|+\ell \le R_s-\delta_r$;
4. For every $\tau\in[0,1]$, $\|(1-\tau)p_i+\tau p_j - ((1-\tau)q_i+\tau p_j)\|=(1-\tau)\ell\le\ell$,
   so $\tilde c(q_i,p_j)\ge c_{\min}+\ell$ implies $c_{ij}^{\mathrm{phys}}(p_i,p_j)\ge c_{\min}$
   for all unicycle headings $\theta_i$, while $\dot q_i=M(\theta_i)[v_i,\omega_i]^{\mathsf T}$
   retains full rank $\det M(\theta_i)=\ell>0$.

## Theorem 2 (Global Connectivity & Physical Safety Under Witness-Relaxed CBFs)
Suppose $G_{\mathrm{LOS}}(t_0)$ is leader-connected and **A1–A7** hold. Then:
1. Every un-relaxed critical edge ($w_{ij}=w_{ji}=1$) has $M_a(1-w_{ij})=0$, so
   zero-slack QP feasibility enforces $\dot h_{ij}^a+\gamma_a h_{ij}^a\ge 0$
   ($a\in\{r,\ell\}$), rendering its physical LOS edge forward invariant by
   comparison and Lemma 2.
2. Any edge with $w_{ij}<1$ is relaxed only while a strictly lower-true-stress
   two-hop bridge exists by Theorem 1; an edge can exit $\mathcal E_{\mathrm{LOS}}$
   only after a lower-stress witness chain already connects its endpoints.
3. Every discoverable waiting follower activates within one sampling period of
   entering $\mathcal D_q$ and attaches via at least one unit-weight edge by
   Lemma 1. By induction over finite activations and non-Zeno witness
   transitions, $G_{\mathrm{LOS}}(t)$ and $G_{\mathrm{LGG}}(t)$ remain globally
   leader-connected for all $t\ge t_0$.

## Theorem 3 (Switching ISS Transport & Practical Recovery Neighborhood)
Write the follower tracking error $e=p_f-\mathbf 1 p_0$. Decomposing the
Visibility-Pivot nominal transport law into its linear pinned-Laplacian core
$-k_p\widehat H e - k_v\widehat H\dot e$ plus uniformly bounded terms (the
compact free-cohesion ball $d_{\mathrm{free}}$, bounded doorway pivot offset on
$\tilde c_{ij}<c_{\mathrm{piv}}$, short-range separation $u_i^{\mathrm{sep}}$,
URED observer error, and 2-D CBF-QP realization residual $\mu_i-\mu_i^{\mathrm{nom}}$)
collected in $\eta(t)$ with $\|\eta(t)\|\le\bar\eta$, the closed-loop error
satisfies $(\,I+k_v\widehat H\,)\dot e = -k_p\widehat H e - \mathbf 1\nu_0 + \eta$.
Under **A6** and **A8**, the common Euclidean Lyapunov function
$V(e)=\frac12\|e\|_2^2$ satisfies
\[
\dot V \le -a_{\Delta}\|e\|_2^2 + b_{\Delta}\|e\|_2\bigl(\sqrt{N_f}\,\|\nu_0\|+\|\eta\|\bigr),
\qquad
a_{\Delta}=\frac{k_p\underline\lambda}{1+k_v\overline\lambda}-k_p\chi_{\bar\ell}\bar\ell > 0,
\]
across arbitrary admissible topology switches, yielding the uniform piecewise
ISS bound
\[
\|e(t)\|_2 \le e^{-a_{\Delta}(t-t_k)/2}\|e(t_k)\|_2
+ \frac{2 b_{\Delta}}{a_{\Delta}}\sup_{\tau\in[t_k,t]}\bigl(\sqrt{N_f}\,\|\nu_0(\tau)\|+\|\eta(\tau)\|\bigr),
\]
with at most $N_f$ finite activation resets $\|e^+\|_2^2\le\|e^-\|_2^2+\bar e_{\mathrm{act}}^2$.
Once the leader stops inside the recovery region ($\nu_0(t)\equiv 0$), all
activated followers exponentially enter the explicit compact recovery ball
$\limsup_{t\to\infty}\|e(t)\|_2 \le \frac{2b_{\Delta}}{a_{\Delta}}\bar\eta$. $\square$
