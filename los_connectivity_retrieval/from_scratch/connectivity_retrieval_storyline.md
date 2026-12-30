# Problem-to-Evidence Research Storyline (`scientific-writing` Section 4A)

1. **Setting and Need**
   Radio-silent multi-robot search, inspection, and asset retrieval in nonconvex
   indoor facilities require a single patrolling leader (owning an offline static
   floor map) to discover scattered stationary followers and escort them back to a
   recovery zone without wireless communication or pre-assigned team roles.

2. **Unresolved Problem**
   Prior connectivity controllers typically presuppose active teams, packet-based
   graph states, prescribed geometric formations, or stored spanning-tree parent
   pointers. Preserving global line-of-sight (LOS) connectivity on nonholonomic
   differential-drive followers that have no map, no radio channel, and no
   formation slots across nonconvex doorways remains an open integration gap.

3. **Failure Mechanisms**
   - **M1 (Chord Lock-in vs. Binary Chattering):** Enforcing hard invariance on
     every visible edge locks cross-corner chords; binary witness switching under
     noisy local sensing induces discontinuous control jumps.
   - **M2 (Euclidean Consensus Doorway Deadlock):** Pure relative-position
     consensus drags map-free followers into doorway jambs rather than around the
     occluding apex, stalling when the leader pauses for LOS safety.
   - **M3 (Axle-Center CBF Singularity & Differentiation Chatter):** Projecting
     barriers onto axle-center scalar speed ($\dot p_i=v_i t_i$) loses angular
     control authority when constraint normals are orthogonal to $t_i$, while
     unregularized finite-step velocity differentiation amplifies sensor noise.

4. **Research Questions**
   - **RQ1:** Can map-free robots statelessly sparsify redundant LOS chords under
     bounded sensing noise while preserving physical connected components?
   - **RQ2:** How can smooth topology weights continuously relax redundant barrier
     chords while guiding followers around protruding nonconvex corners?
   - **RQ3:** How can range, $C^\infty$ LOS clearance, obstacle, and collision
     constraints be realized without heading singularity on unicycle robots using
     only noisy position measurements?
   - **RQ4:** Under what explicit conditions do global connectivity and practical
     recovery hold, and where does zero-slack local feasibility degrade?

5. **Proposed Four-Module Traditional Method**
   - **Module 1:** Noise-matched semi-implicit edge-local URED observer +
     $C^\infty$ log-sum-exp soft-min segment clearance $\tilde c_{ij}\le c_{ij}^{\mathrm{phys}}$
     with exact same-sign analytical endpoint Jacobians.
   - **Module 2:** Scale-invariant stateless $C^1$ Smooth LoS-Gabriel (LGG)
     weights $w_{ij}\in[0,1]$ coupled directly into **Witness-Relaxed CBFs**
     $\dot h_{ij}^a+\gamma_a h_{ij}^a\ge -M_a(1-w_{ij})$.
   - **Module 3:** **Nonconvex Visibility-Pivot Geodesic Transport** gated by
     positive protrusion depth $\Delta c_{ij}^{\mathrm{ncvx}}>0$, steering
     around doorway tips via $p_{ij}^{\mathrm{vis}}=q_{ij}^c+r_{\mathrm{piv}}n_{ij}^c+r_{\mathrm{tan}}t_{ij}^c$.
   - **Module 4:** **Look-Ahead Diffeomorphism ($q_i=p_i+\ell t_i$) Unified 2-D
     $(v_i,\omega_i)$ Convex CBF-QP** ($\det M(\theta_i)=\ell>0$), paired with
     clearance-monotone leader map patrol and path-locked tangential CBF pacing.

6. **Theory and Mechanism Support**
   - *Lemma 1:* Automatic smooth retention $w_{ij^\star}=1$ of minimum-stress edges.
   - *Theorem 1:* Noise-robust no-communication connected-component equivalence.
   - *Lemma 2 & Theorem 2:* $1$-Lipschitz margin transfer from $q_i$ to $p_i$ and
     inductive global LOS connectivity under activation and witness relaxation.
   - *Theorem 3:* Common-Lyapunov switching ISS bound under bounded directed
     Laplacian asymmetry and practical convergence to the recovery neighborhood.

7. **Empirical Validation**
   Multi-seed differential-drive simulations separating graph equivalence
   (900-frame check), open-region retrieval ($n=20$ seeds, complete vs.
   transport-only), binary vs. smooth topology switching ($n=5$ seeds), noise and
   team-size sweeps ($n=5$ seeds/level), exogenous redundant-edge dropout
   ($n=10$ seeds), nonconvex sparse obstacles ($n=20$ seeds), and full-scale
   mapped Gazebo office building retrieval ($30\,\mathrm{m}\times 22\,\mathrm{m}$,
   $7$ followers, $n=10$ seeds, complete vs. transport-only).

8. **Evidence-Bounded Conclusion and Limitations**
   Formal guarantees are strictly conditional on zero-slack 2-D QP feasibility,
   swept discovery regions, bounded sensing/observer errors, and non-Zeno
   switching. Empirical QP feasibility below $100\%$ in dense obstacle/office
   pinch points is reported transparently alongside peak slack residuals;
   simulation results do not establish physical hardware performance.
