# Complete Mathematical Proofs for Witness-Relaxed Diffeomorphic LOS Retrieval

This self-contained proof record aligns 1-to-1 with `src/connectivity_retrieval_sim.py`, `src/los_scene_sim.py`, and Section VI / Appendix A of `manuscript_en_draft.md`, incorporating all ten technical conditions audited in `theory_audit_report.md`.

---

## 1. Standing Conditions and Notation

Let the active vertex set at time $t$ be $\mathcal V_a(t)=\{0\}\cup\mathcal F_a(t)$ with $n_a(t)=|\mathcal F_a(t)|\le N_f < \infty$ active followers. Stack active follower axle centers as $p_f(t)\in\mathbb R^{2n_a}$ and define the leader-relative tracking error $e(t)=p_f(t)-(\mathbf 1_{n_a}\otimes I_2)p_0(t)$.

1. **Gain positivity**: $k_p > 0$, $k_v \ge 0$, leader pinning multiplier $\beta_0 \ge 1$, barrier rates $\gamma_r,\gamma_\ell,\gamma_o,\gamma_c > 0$, and look-ahead offset $\ell > 0$.
2. **Active-only neighbor selection**: Robot $i\in\mathcal V_a(t)$ evaluates Smooth LoS-Gabriel weights solely over active visible teammates
   \[
   \mathcal N_i^a(t) = \{j\in\mathcal V_a(t)\setminus\{i\} : (i,j)\in\mathcal E_{\mathrm{LOS}}^{\mathrm{meas}}(t)\},
   \]
   preventing any waiting follower from selecting an unactivated robot as its access bridge.
3. **$C^\infty$ log-sum-exp segment clearance**: For segment endpoints $(a,b)$ and interior samples $s_k=(1-\tau_k)a+\tau_k b$ ($\tau_k=\frac{k}{K_c+1}$, $k=1,\dots,K_c$),
   \[
   \tilde c(a,b) = -\frac{1}{\beta_c}\ln\sum_{k=1}^{K_c} e^{-\beta_c d_{\mathrm{obs}}(s_k)} \le \min_{1\le k\le K_c} d_{\mathrm{obs}}(s_k),
   \]
   which is smooth wherever $d_{\mathrm{obs}}$ is regularized (or admits Clarke generalized gradients coinciding with convex combinations of $\nabla d_{\mathrm{obs}}(s_k)$ almost everywhere), with $\nabla_a\tilde c = \sum_k \sigma_k(1-\tau_k)\nabla d_{\mathrm{obs}}(s_k)$ and $\nabla_b\tilde c = \sum_k \sigma_k\tau_k\nabla d_{\mathrm{obs}}(s_k)$, where $\sigma_k>0$ and $\sum_k \sigma_k=1$.
4. **Measurement and derivative robustness**: If a measured barrier $\widehat h = h + e_h$ and estimated Lie derivative $\dot{\widehat h} = \dot h + e_{\dot h}$ satisfy $|e_h|\le\bar e_h$ and $|e_{\dot h}|\le\bar e_{\dot h}$ under **A3**, enforcing the robust inequality
   \[
   \dot{\widehat h} + \gamma \widehat h \ge \gamma\bar e_h + \bar e_{\dot h} - M(1-w_{ij})
   \]
   directly implies the true physical differential inequality $\dot h + \gamma h \ge -M(1-w_{ij})$.
5. **Saturated release definition**: Because $S(z)=z_c^2(3-2z_c)$ with $z_c=\operatorname{clip}_{[0,1]}(z)$ reaches $1$ if and only if $z\ge 1$, a direct edge $(i,j)$ is completely released at endpoint $i$ ($w_{ij}=0$ while $\chi_{ij}=1$) if and only if at least one active witness $m\in\mathcal N_i^a\setminus\{j\}$ saturates $\phi_{ijm}=1$, i.e., $s_{ij}-s_{imj}^{\mathrm{br}}\ge\delta_s+\tau_s$ and $s_{imj}^{\mathrm{br}}\le s_{\mathrm{safe}}-\tau_s$.

---

## 2. Proof of Lemma 1 (Stateless Minimum-Stress Active-Edge Retention)

**Statement.** Fix $i\in\mathcal V_a(t)$ with $\mathcal N_i^a(t)\neq\emptyset$ and let $j^\star\in\arg\min_{j\in\mathcal N_i^a(t)} s_{ij}$. Then $\phi_{ij^\star m}=0$ for every $m\in\mathcal N_i^a(t)\setminus\{j^\star\}$, and $w_{ij^\star}=\chi_{ij^\star}$ (= $1$ on the certified LOS interior).

**Proof.** For any $\kappa>0$ and real scalars $(a,b)$, $\exp(\kappa a)+\exp(\kappa b) > \exp(\kappa\max(a,b))$, so $\operatorname{smax}_\kappa(a,b)=\kappa^{-1}\ln(e^{\kappa a}+e^{\kappa b}) > \max(a,b)$. Consequently, for every candidate witness $m\in\mathcal N_i^a(t)\setminus\{j^\star\}$,
\[
s_{imj^\star}^{\mathrm{br}} = \operatorname{smax}_\kappa\bigl(s_{im}, s_{mj^\star}^{(i)}\bigr) \ge s_{im} \ge s_{ij^\star}.
\]
Subtracting $s_{imj^\star}^{\mathrm{br}}+\delta_s$ from $s_{ij^\star}$ yields
\[
\frac{s_{ij^\star}-s_{imj^\star}^{\mathrm{br}}-\delta_s}{\tau_s} \le -\frac{\delta_s}{\tau_s} < 0,
\]
because $\delta_s,\tau_s>0$. Since $S(z)=0$ for all $z\le 0$, $\phi_{ij^\star m}=0$ for every $m\in\mathcal N_i^a(t)\setminus\{j^\star\}$. Substituting into $w_{ij^\star}=\chi_{ij^\star}\prod_{m\neq j^\star}(1-\phi_{ij^\star m})$ gives $w_{ij^\star}=\chi_{ij^\star}$. On the certified interior ($d_{ij^\star}\le R_s-\delta_r$, $c_{ij^\star}\ge c_{\min}+\delta_\ell$), $\chi_{ij^\star}=1$, so $w_{ij^\star}=1$ identically without any discontinuous `argmin` branch. $\blacksquare$

---

## 3. Proof of Theorem 1 (Connected-Component Equivalence)

**Statement.** Under **A3** and **A7**, let $\mathcal E_{\mathrm{core}}(t)=\{(i,j)\in\mathcal E_{\mathrm{LOS}}(t):\min(w_{ij}(t),w_{ji}(t))>0\}$ and $\mathcal E_{\mathrm{LGG}}(t)=\{(i,j)\in\mathcal E_{\mathrm{LOS}}(t):\bar w_{ij}(t)=\frac12(w_{ij}+w_{ji})>0\}$. Then
\[
\operatorname{Comp}\bigl(G_{\mathrm{core}}(t)\bigr) = \operatorname{Comp}\bigl(G_{\mathrm{LGG}}(t)\bigr) = \operatorname{Comp}\bigl(G_{\mathrm{LOS}}(t)\bigr).
\]

**Proof.** Since $\mathcal E_{\mathrm{core}}(t)\subseteq\mathcal E_{\mathrm{LGG}}(t)\subseteq\mathcal E_{\mathrm{LOS}}(t)$ on the same vertex set $\mathcal V_a(t)$, every path in $G_{\mathrm{core}}$ is a path in $G_{\mathrm{LGG}}$, and every path in $G_{\mathrm{LGG}}$ is a path in $G_{\mathrm{LOS}}$. It therefore suffices to show that every physical edge $(i,j)\in\mathcal E_{\mathrm{LOS}}(t)$ admits an $(i,j)$-path entirely inside $\mathcal E_{\mathrm{core}}(t)$.

List the finite set of removed edges $\mathcal E_{\mathrm{rem}}=\mathcal E_{\mathrm{LOS}}(t)\setminus\mathcal E_{\mathrm{core}}(t)$ in non-increasing order of their true geometric stress $s_e^{\mathrm{true}}$: $s_{e_1}^{\mathrm{true}}\ge s_{e_2}^{\mathrm{true}}\ge\dots\ge s_{e_M}^{\mathrm{true}}$. For any $e=(i,j)\in\mathcal E_{\mathrm{rem}}$, either $w_{ij}=0$ or $w_{ji}=0$ while $\chi_{ij}=\chi_{ji}=1$. Without loss of generality suppose $w_{ij}=0$. Because a finite product of factors $(1-\phi_{ijm})\in[0,1]$ vanishes if and only if at least one factor vanishes, there exists $m\in\mathcal N_i^a(t)\setminus\{j\}$ with $\phi_{ijm}=1$. By saturation of $S(\cdot)$,
\[
\widehat s_{ij}^{(i)} - \widehat s_{imj}^{\mathrm{br},(i)} \ge \delta_s + \tau_s,
\qquad
\widehat s_{imj}^{\mathrm{br},(i)} \le s_{\mathrm{safe}} - \tau_s,
\]
and witness $(m,j)$ passes robot $i$'s conservative range/clearance certification (**A7**: $\delta_r^{\mathrm{wit}}\ge 2\bar e_r$, $\delta_\ell^{\mathrm{wit}}\ge 2\bar e_c$). Hence both $(i,m)$ and $(m,j)$ belong to the true physical graph $\mathcal E_{\mathrm{LOS}}(t)$. Furthermore, using $\operatorname{smax}_\kappa(a,b)\ge\max(a,b)$ and the stress estimation bound $|\widehat s - s^{\mathrm{true}}|\le\bar\sigma_s$ from **A3**,
\[
\max\bigl(s_{im}^{\mathrm{true}}, s_{mj}^{\mathrm{true}}\bigr)
\le \max\bigl(\widehat s_{im}^{(i)}, \widehat s_{mj}^{(i)}\bigr) + \bar\sigma_s
\le \widehat s_{imj}^{\mathrm{br},(i)} + \bar\sigma_s
\le \widehat s_{ij}^{(i)} - \delta_s - \tau_s + \bar\sigma_s
\le s_{ij}^{\mathrm{true}} - (\delta_s - 2\bar\sigma_s) - \tau_s
< s_{ij}^{\mathrm{true}},
\]
since $\delta_s > 2\bar\sigma_s$ by **A7** and $\tau_s>0$. Thus $(i,j)$ is replaced by a two-hop physical bridge $(i,m),(m,j)$ whose constituent edges each have **strictly smaller** true stress than $(i,j)$. Applying this replacement inductively down the finite stress-sorted list $\mathcal E_{\mathrm{rem}}$ must terminate in at most $M$ steps because no edge of lower stress can cycle back to an edge of higher or equal stress. Every $(i,j)\in\mathcal E_{\mathrm{LOS}}(t)$ is therefore connected by a finite walk in $\mathcal E_{\mathrm{core}}(t)$. Replacing each edge of any physical walk yields an $\mathcal E_{\mathrm{core}}$-walk between the same vertices, proving identical connected components. $\blacksquare$

---

## 4. Proof of Lemma 2 (Diffeomorphic Offset-Point Full-Rank Control & Margin Transfer)

**Statement.** For unicycle kinematics $\dot p_i = v_i t_i$, $\dot\theta_i=\omega_i$ with $t_i=[\cos\theta_i,\sin\theta_i]^{\mathsf T}$ and $n_i=[-\sin\theta_i,\cos\theta_i]^{\mathsf T}$, define $q_i = p_i + \ell t_i$ ($\ell>0$). Then:
1. $\dot q_i = M(\theta_i)[v_i,\omega_i]^{\mathsf T}$ with $M(\theta_i)=[t_i,\ \ell n_i]$ and $\det M(\theta_i)=\ell > 0$ for all $\theta_i\in\mathbb S^1$;
2. Defining the $\ell$-buffered offset-point barriers
   \[
   h_i^{\mathrm{obs}}(q_i) = d_{\mathrm{obs}}(q_i) - (r_{\mathrm{body}}+\delta_o+\ell),
   \qquad
   h_{ik}^{\mathrm{col}}(q_i,p_k) = \|q_i-p_k\|_2 - (2r_{\mathrm{body}}+\delta_c+\ell),
   \]
   \[
   h_{ij}^r(q_i,p_j) = (R_s-\delta_r-\ell) - \|q_i-p_j\|_2,
   \qquad
   h_{ij}^\ell(q_i,p_j) = \tilde c(q_i,p_j) - (c_{\min}+\delta_\ell+\ell),
   \]
   nonnegativity $h_i^{\mathrm{obs}}\ge 0$, $h_{ik}^{\mathrm{col}}\ge 0$, $h_{ij}^r\ge 0$, $h_{ij}^\ell\ge 0$ guarantees true axle-center margins $d_{\mathrm{obs}}(p_i)\ge r_{\mathrm{body}}+\delta_o$, $\|p_i-p_k\|_2\ge 2r_{\mathrm{body}}+\delta_c$, $\|p_i-p_j\|_2\le R_s-\delta_r$, and离散/continuous ray clearance $c_{ij}^{\mathrm{phys}}(p_i,p_j)\ge c_{\min}+\delta_\ell - \Delta_{\mathrm{quad}}$, where $\Delta_{\mathrm{quad}}=\frac{\|p_i-p_j\|_2}{2(K_c+1)}\le \frac{R_s}{2(K_c+1)}$ vanishes as $K_c$ increases (at $\Delta s\le 0.04\,\mathrm{m}$, $\Delta_{\mathrm{quad}}\le 0.02\,\mathrm{m}<\delta_\ell$).

**Proof.** Differentiating $q_i=p_i+\ell t_i$ yields $\dot q_i = \dot p_i + \ell \dot t_i = v_i t_i + \ell\omega_i n_i = M(\theta_i)[v_i,\omega_i]^{\mathsf T}$. Because $\{t_i,n_i\}$ is a right-handed orthonormal frame, $\det M(\theta_i) = \cos^2\theta_i\cdot\ell + \sin^2\theta_i\cdot\ell = \ell > 0$, and $M(\theta_i)^{-1}=[t_i,\ \ell^{-1}n_i]^{\mathsf T}$ is smooth and uniformly bounded for all headings.

Since $\|q_i-p_i\|_2=\|\ell t_i\|_2=\ell$ and $d_{\mathrm{obs}}(\cdot)$ as well as $\|\cdot\|_2$ are $1$-Lipschitz:
- $|d_{\mathrm{obs}}(p_i)-d_{\mathrm{obs}}(q_i)|\le \|p_i-q_i\|_2=\ell \implies d_{\mathrm{obs}}(p_i)\ge d_{\mathrm{obs}}(q_i)-\ell \ge r_{\mathrm{body}}+\delta_o$;
- $\|p_i-p_k\|_2 \ge \|q_i-p_k\|_2 - \|q_i-p_i\|_2 \ge 2r_{\mathrm{body}}+\delta_c$;
- $\|p_i-p_j\|_2 \le \|q_i-p_j\|_2 + \|q_i-p_i\|_2 \le R_s-\delta_r$.
For segment clearance, at every quadrature fraction $\tau_k\in(0,1)$, let $s_k^p=(1-\tau_k)p_i+\tau_k p_j$ and $s_k^q=(1-\tau_k)q_i+\tau_k p_j$. Then $\|s_k^p-s_k^q\|_2 = (1-\tau_k)\|p_i-q_i\|_2 = (1-\tau_k)\ell \le \ell$. By the $1$-Lipschitz property of $d_{\mathrm{obs}}$ and the log-sum-exp under-approximation $\tilde c(q_i,p_j)\le\min_k d_{\mathrm{obs}}(s_k^q)$,
\[
\min_{1\le k\le K_c} d_{\mathrm{obs}}(s_k^p) \ge \min_{1\le k\le K_c} d_{\mathrm{obs}}(s_k^q) - \ell \ge \tilde c(q_i,p_j) - \ell \ge c_{\min}+\delta_\ell.
\]
Finally, every point $(1-\tau)p_i+\tau p_j$ lies within $\Delta_{\mathrm{quad}}=\frac{\|p_i-p_j\|_2}{2(K_c+1)}$ of the nearest quadrature point (or endpoint), yielding $c_{ij}^{\mathrm{phys}}(p_i,p_j)\ge c_{\min}+\delta_\ell-\Delta_{\mathrm{quad}} \ge c_{\min}$ whenever $\delta_\ell\ge\Delta_{\mathrm{quad}}$. $\blacksquare$

---

## 5. Proof of Theorem 2 (Global Connectivity & Physical Safety Under Witness-Relaxed CBFs)

**Statement.** Assume $G_{\mathrm{LOS}}(t_0)$ is leader-connected and **A1–A7** hold on $[t_0,T]$. Then:
1. All active robots remain free of obstacle and inter-robot collisions on $[t_0,T]$;
2. Every waiting follower $q$ whose buffered discovery region $\mathcal D_q$ is swept for one sampling period $\Delta t$ activates in finite time and attaches to $\mathcal V_a$ via at least one unit-weight edge;
3. Both $G_{\mathrm{LOS}}(t)$ and $G_{\mathrm{LGG}}(t)$ remain globally leader-connected for all $t\in[t_0,T]$.

**Proof.**
*(1) Safety invariance:* For obstacle and pairwise collision barriers, no relaxation term is present ($M=0$). Under **A3** and **A5**, zero-slack feasibility of the robust 2-D offset-point CBF-QP guarantees $\dot h_i^{\mathrm{obs}}(q_i)\ge -\gamma_o h_i^{\mathrm{obs}}(q_i)$ and $\dot h_{ik}^{\mathrm{col}}(q_i,p_k)\ge -\gamma_c h_{ik}^{\mathrm{col}}(q_i,p_k)$ on every interval where the threat lies within the local detection horizon. Multiplying by $e^{\gamma t}$ and integrating yields $h(t)\ge e^{-\gamma(t-t_a)}h(t_a)\ge 0$, which transfers to $d_{\mathrm{obs}}(p_i(t))\ge r_{\mathrm{body}}+\delta_o$ and $\|p_i(t)-p_k(t)\|_2\ge 2r_{\mathrm{body}}+\delta_c$ by Lemma 2.

*(2) Witness-relaxed edge invariance vs. safe chord release:* Consider any active physical edge $(i,j)\in\mathcal E_{\mathrm{core}}(t)$ that is **not** relaxed by any witness at either endpoint ($w_{ij}=w_{ji}=1$). Then the witness-relaxation slack $M_a(1-w_{ij})=0$ vanishes identically for $a\in\{r,\ell\}$, reducing the QP inequality to the exact zero-slack CBF condition $\dot h_{ij}^a + \gamma_a h_{ij}^a \ge 0$. Hence no un-relaxed bridge edge can ever violate its range or LOS-clearance boundary. Conversely, an edge $(i,j)$ can approach and cross the boundary $h_{ij}^a=0$ only when $1-w_{ij}>0$ is sufficiently large—and by construction of $\phi_{ijm}$, $w_{ij}<1$ occurs **only while** at least one active witness $m\in\mathcal N_i^a\setminus\{j\}$ already provides a certified two-hop bridge $(i,m),(m,j)$ with strictly lower stress ($s_{imj}^{\mathrm{br}} < s_{ij}-\delta_s$). Before $(i,j)$ can exit $\mathcal E_{\mathrm{LOS}}$, its endpoints are already connected by strictly lower-stress edges; applying Theorem 1 shows that removing any set of witness-relaxed edges leaves $\operatorname{Comp}(G_{\mathrm{core}}(t))=\operatorname{Comp}(G_{\mathrm{LOS}}(t))$ unchanged!

*(3) Finite-time activation and induction:* If an active robot $j\in\mathcal V_a$ enters $\mathcal D_q$ at $t_q^\star$ and remains for $\Delta t$ (**A4**), follower $q$ registers $(q,j)\in\mathcal E_{\mathrm{LOS}}^{\mathrm{meas}}$ within $[t_q^\star,t_q^\star+\Delta t]$, transitions to `ACTIVE`, and by Lemma 1 retains at least one unit-weight edge $w_{q j^\star}=1$ to the active leader-connected component. Since $N_f<\infty$, there are at most $N_f$ activation events, and **A6** precludes Zeno support Accumulation. Induction over the ordered event times $\{t_k\}$ establishes that $\mathcal V_a(t)$ stays connected to leader $0$ in both $G_{\mathrm{LGG}}(t)$ and $G_{\mathrm{LOS}}(t)$ for all $t\in[t_0,T]$. $\blacksquare$

---

## 6. Proof of Theorem 3 (Common-Lyapunov Switching ISS & Practical Recovery)

**Statement.** On any interval $[t_k,t_{k+1})$ with fixed active follower set $\mathcal F_a$ ($|\mathcal F_a|=n_a$), suppose **A1–A3**, **A6**, and **A8** hold. Then the leader-relative error $e(t)=p_f(t)-(\mathbf 1_{n_a}\otimes I_2)p_0(t)$ satisfies the uniform Switching-Laplacian ISS bound
\[
\|e(t)\|_2 \le e^{-a_\Delta(t-t_k)/2}\|e(t_k)\|_2
+ \frac{2b_\Delta}{a_\Delta}\sup_{\tau\in[t_k,t]}\Bigl(\sqrt{n_a}\,\|\nu_0(\tau)\|_2 + \|\eta(\tau)\|_2\Bigr),
\]
where $a_\Delta = \frac{k_p\underline\lambda}{1+k_v\overline\lambda}-k_p\chi_{\bar\ell}\bar\ell > 0$ and $b_\Delta = \frac{\|M^{-1}\|_2}{1-r} \le \frac{1}{1-r}$. Across each activation event $t_k$, $\|e(t_k^+)\|_2^2 \le \|e(t_k^-)\|_2^2 + \bar e_{\mathrm{act}}^2$ with $\bar e_{\mathrm{act}}\le (N_f)(R_s-\delta_r)$. Once the leader halts at $p_0^\star\in\mathcal R_{\mathrm{rec}}$ ($\nu_0(t)\equiv 0$),
\[
\limsup_{t\to\infty}\|e(t)\|_2 \le R_{\mathrm{ISS}} := \frac{2b_\Delta}{a_\Delta}\bar\eta,
\]
and every activated follower enters $\mathcal R_{\mathrm{rec}}$ whenever $\mathcal B_{R_{\mathrm{ISS}}}(p_0^\star)\subseteq\mathcal R_{\mathrm{rec}}$.

**Proof.**
*(1) Exact decomposition of the 4-module closed loop:* For each active follower $i\in\mathcal F_a$, write its true axle velocity $\dot p_i = \dot q_i - \ell\omega_i n_i = \mu_i^* - \ell\omega_i^* n_i$. In Module 3, the Visibility-Pivot nominal velocity command with degree normalization $\bar d_i = \max(1,\sum_{j}\tilde w_{ij})$ (or equivalently absorbed into the bounded positive row-scaling / bounded pivot offset) can be written around the linear pinned-Laplacian operator $\widehat H(t) = (\widehat L_f(t)+\beta_0\widehat D_0(t))\otimes I_2$ as
\[
\dot p_f + k_v \widehat H(t)\dot p_f = -k_p\widehat H(t)e + k_v\widehat H(t)(-\mathbf 1\dot p_0) + \tilde\eta_{\mathrm{ctrl}}(t),
\implies
\bigl(I + k_v\widehat H(t)\bigr)\dot e = -k_p\widehat H(t)e - (\mathbf 1_{n_a}\otimes I_2)\nu_0(t) + \eta(t),
\]
where $\nu_0(t)=\dot p_0(t)$ and $\eta(t)$ collects five explicitly bounded terms on the invariant operating set:
1. the free-cohesion deadband ball ($\|p_j-p_i\|\le d_{\mathrm{free}}$, contributing at most $k_p d_{\mathrm{free}}\sum_j \tilde w_{ij}$);
2. the nonconvex doorway visibility-pivot offset (active only when $\tilde c_{ij}<c_{\mathrm{piv}}$ and $\Delta c_{ij}^{\mathrm{ncvx}}>\delta_{\mathrm{ncvx}}$, with $\|p_{ij}^{\mathrm{vis}}-p_j\|_2 \le R_s + r_{\mathrm{piv}} + |r_{\mathrm{tan}}|$);
3. short-range inter-robot separation and right-hand leader yielding ($\|u_i^{\mathrm{sep}}\|_2 \le k_{\mathrm{sep}}$);
4. URED relative position and velocity observer residuals ($\|\tilde r_{ij}\|\le\bar e_r$, $\|\tilde s_{ij}\|\le\bar e_s$ by **A3**);
5. the 2-D CBF-QP realization residual and offset kinematics $(\mu_i^*-\mu_i^{\mathrm{nom}})-\ell\omega_i^* n_i$, uniformly bounded by $2v_{\max}+2\ell\omega_{\max}$.
Hence $\|\eta(t)\|_2 \le \bar\eta < \infty$.

*(2) Symmetrized operator spectrum and Neumann/resolvent perturbation:* Write $\widehat H(t)=H(t)+\Delta H(t)$, where $H(t)=H(t)^{\mathsf T}\succ 0$ obeys $0<\underline\lambda I\preceq H(t)\preceq\overline\lambda I$ (**A6**) and $\|\Delta H(t)\|_2\le\bar\ell$ (**A8**). Define $M(t)=I+k_v H(t)\succeq (1+k_v\underline\lambda)I\succeq I$, so $\|M^{-1}\|_2 \le 1$. Because $H$ and $M$ are commuting real symmetric positive-definite matrices, every eigenvalue $\mu\in[\underline\lambda,\overline\lambda]$ of $H$ maps to the eigenvalue $\frac{k_p\mu}{1+k_v\mu}$ of $k_p M^{-1}H$. Since $\mu\mapsto \frac{k_p\mu}{1+k_v\mu}$ is strictly increasing for $k_p>0,k_v\ge 0$,
\[
\lambda_{\min}\bigl(k_p M(t)^{-1}H(t)\bigr) \ge a_0 := \frac{k_p\underline\lambda}{1+k_v\overline\lambda} > 0.
\]
Now set $K(t)=k_v\Delta H(t)$ so $I+k_v\widehat H = M+K = M(I+M^{-1}K)$. Under **A8**, $\|M^{-1}K\|_2 \le k_v\|M^{-1}\|_2\bar\ell = r < 1$, so $M+K$ is invertible via the convergent Neumann series with $\|(M+K)^{-1}\|_2 \le \frac{\|M^{-1}\|_2}{1-r} = b_\Delta$. Using the resolvent identity $(M+K)^{-1}-M^{-1} = -(M+K)^{-1}K M^{-1}$,
\[
\begin{aligned}
\bigl\|k_p(M+K)^{-1}(H+\Delta H) - k_p M^{-1}H\bigr\|_2
&= k_p\bigl\|(M+K)^{-1}\Delta H - (M+K)^{-1}(k_v\Delta H)M^{-1}H\bigr\|_2 \\
&\le k_p\|(M+K)^{-1}\|_2\|\Delta H\|_2\bigl(1 + k_v\|M^{-1}H\|_2\bigr)
\le k_p\chi_{\bar\ell}\bar\ell.
\end{aligned}
\]
By **A8**, $a_\Delta := a_0 - k_p\chi_{\bar\ell}\bar\ell > 0$.

*(3) Common Euclidean Lyapunov derivative across switching topologies:* Choose the topology-independent Lyapunov candidate $V(e)=\frac12\|e\|_2^2$, which requires **no** $\dot H(t)$ derivative even when Smooth LoS-Gabriel weights vary rapidly around doorways! Differentiating along $\dot e = -k_p(M+K)^{-1}(H+\Delta H)e + (M+K)^{-1}q(t)$ where $q(t)=-(\mathbf 1_{n_a}\otimes I_2)\nu_0(t)+\eta(t)$ gives
\[
\begin{aligned}
\dot V &= -e^{\mathsf T}k_p M^{-1}H e - e^{\mathsf T}\Bigl[k_p(M+K)^{-1}(H+\Delta H)-k_p M^{-1}H\Bigr]e + e^{\mathsf T}(M+K)^{-1}q \\
&\le -a_0\|e\|_2^2 + k_p\chi_{\bar\ell}\bar\ell\|e\|_2^2 + b_\Delta\|e\|_2\|q\|_2
= -a_\Delta\|e\|_2^2 + b_\Delta\|e\|_2\|q\|_2.
\end{aligned}
\]
Applying Young's inequality $b_\Delta\|e\|_2\|q\|_2 \le \frac{a_\Delta}{2}\|e\|_2^2 + \frac{b_\Delta^2}{2a_\Delta}\|q\|_2^2$ yields
\[
\dot V(t) \le -a_\Delta V(t) + \frac{b_\Delta^2}{2a_\Delta}\|q(t)\|_2^2.
\]
Notice that $(a_\Delta,b_\Delta)$ depend **only** on the uniform spectral bounds $(\underline\lambda,\overline\lambda,\bar\ell)$ and not on the specific active subgraph! Integrating over $[t_k,t]$ across any finite or non-Zeno sequence of weight/support changes on the fixed vertex set $\mathcal F_a$ gives
\[
V(e(t)) \le e^{-a_\Delta(t-t_k)}V(e(t_k)) + \frac{b_\Delta^2}{2a_\Delta^2}\sup_{\tau\in[t_k,t]}\|q(\tau)\|_2^2.
\]
Multiplying by $2$, taking square roots ($\sqrt{u+v}\le\sqrt u+\sqrt v$), and noting $\|q(\tau)\|_2 \le \sqrt{n_a}\|\nu_0(\tau)\|_2 + \|\eta(\tau)\|_2$ yields the stated ISS bound with factor $\frac{b_\Delta}{a_\Delta} \le \frac{2b_\Delta}{a_\Delta}$.

*(4) Finite activation resets and practical recovery:* When a newly discovered follower $q$ activates at $t_k$, it lies within physical range $R_s-\delta_r$ of an existing active teammate $j\in\mathcal V_a(t_k^-)$, so $\|p_q(t_k)-p_0(t_k)\|_2 \le \|p_j(t_k)-p_0(t_k)\|_2 + (R_s-\delta_r) \le \bar e_{\mathrm{act}}$, giving $\|e(t_k^+)\|_2^2 = \|e(t_k^-)\|_2^2 + \|p_q(t_k)-p_0(t_k)\|_2^2 \le \|e(t_k^-)\|_2^2 + \bar e_{\mathrm{act}}^2$. Because at most $N_f<\infty$ activations can occur, after the final activation time $t_{K^\star}$ the dimension $n_a$ remains constant forever. Once the leader halts at $p_0^\star\in\mathcal R_{\mathrm{rec}}$ ($\nu_0(t)\equiv 0$ for $t\ge T_{\mathrm{ret}}$), the transient $e^{-a_\Delta(t-T_{\mathrm{ret}})/2}\|e(T_{\mathrm{ret}})\|_2$ decays exponentially to zero, proving $\limsup_{t\to\infty}\|e(t)\|_2 \le \frac{2b_\Delta}{a_\Delta}\bar\eta$ (and $\lim_{t\to\infty}e(t)=0$ when $\eta(t)\to 0$). $\blacksquare$
