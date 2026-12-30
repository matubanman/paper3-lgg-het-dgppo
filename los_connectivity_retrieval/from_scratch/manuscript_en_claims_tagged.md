# Evidence-Tagged Claim Ledger for Audit CLI Verification

<!-- Generated deterministically by src/build_claims_registry.py for scripts/audit_claims.py -->

Only leader 0 accesses a static occupancy map offline for route planning while all followers remain map-free, wireless-communication-free, formation-free, and parent-tree-free. [claim:C001] [evidence:E101]

Existing connectivity controllers either enforce hard constraints on initial edges or use discrete tree-switching protocols requiring packet handshakes or rigid formations. [claim:C002] [evidence:E001,E002,E003,E004,E005,E006,E026,E038]

Module 1 estimates neighbor relative velocities locally from noisy range-bearing LOS rays using a noise-matched semi-implicit URED differentiator with sign regularization 0.022 m above the 0.004 m sensor noise floor. [claim:C003] [evidence:E039,E101]

Module 2 evaluates dimensionless Smooth LoS-Gabriel weights over a C-infinity log-sum-exp segment-clearance field (sharpness 22.0 m^-1, 0.04 m quadrature spacing) and retains minimum-stress active edges continuously. [claim:C004] [evidence:E101,E102]

Module 3 gates doorway visibility-pivot transport by nonconvex protrusion depth (> 0.06 m below 0.24 m clearance) and couples Smooth LGG weights into witness-relaxed CBFs. [claim:C005] [evidence:E101,E102]

Module 4 maps unicycle inputs onto a look-ahead offset point at l = 0.07 m with constant Jacobian determinant det M = 0.07 > 0 inside a unified 2-D convex CBF-QP. [claim:C006] [evidence:E101,E102]

Across 900 checked frames of the Seed-0 open trajectory, Smooth LoS-Gabriel and physical LOS connected components matched with 0 discrepancies under Theorem 1. [claim:C007] [evidence:E102]

In the 20-seed open benchmark (6 followers), the complete controller achieved 20/20 full discovery (42.03 +- 0.48 s), 100.0% return connectivity, 100.0% zero-slack QP feasibility, 0.1715 +- 0.0053 m minimum robot margin (+44.6% over transport-only 0.1185 +- 0.0032 m), and 3.819 +- 0.137 m final recovery radius (vs. 4.254 +- 0.147 m). [claim:C008] [evidence:E103]

In the 20-seed sparse nonconvex obstacle benchmark (6 followers), all 20/20 runs achieved 100.0% return connectivity and strictly positive wall body clearance (+0.0631 +- 0.0021 m, range +0.0608 to +0.0670 m, 0 collisions) with 98.97% +- 0.35% zero-slack 2-D QP feasibility and 0.0648 +- 0.0205 m/s mean peak slack. [claim:C009] [evidence:E104]

In the 10-seed 30 m x 22 m mapped office benchmark (7 followers), the complete controller achieved 10/10 full discovery (247.04 +- 3.25 s), 100.0% patrol and return LOS connectivity, +0.0496 +- 0.0195 m minimum wall body clearance (min +0.0084 m, 0 collisions), +0.0507 +- 0.0179 m minimum robot margin, 4.767 +- 0.828 m final recovery radius, and 86.04% +- 1.63% zero-slack QP feasibility. [claim:C010] [evidence:E105]

In the 10-seed mapped office benchmark, removing the witness-relaxed 2-D CBF-QP and leader pacing caused transport-only connectivity to drop to 23.27% +- 0.02% during patrol and 0.0% +- 0.0% during return, with wall collisions (-0.0842 m) and stranded followers (23.495 +- 0.015 m). [claim:C011] [evidence:E105]

Across sensor-noise scales 0.0 to 3.0 (5 seeds each) and follower counts 2 to 6 (5 seeds each), return physical connectivity remained 100.0% with 99.98%-100.00% zero-slack QP feasibility and URED velocity RMSE 0.0985 to 0.1250 m/s. [claim:C012] [evidence:E106]

In the 5-seed obstacle topology ablation, Smooth LGG avoided instantaneous binary weight jumps and reduced peak network diameter from 4.589 +- 0.081 m to 4.325 +- 0.156 m while maintaining 100.0% return connectivity; in the 10-seed 5-s redundant-edge dropout test, 10/10 runs preserved 100.0% return connectivity. [claim:C013] [evidence:E106]

Time steps with nonzero QP slack inside 0.52-0.70 m single-file office doorways (13.96% of office steps) step outside Assumption A5 and represent empirical soft-constraint recovery rather than unconditional formal invariance; physical hardware validation remains future work. [claim:C014] [evidence:E101,E104,E105]
