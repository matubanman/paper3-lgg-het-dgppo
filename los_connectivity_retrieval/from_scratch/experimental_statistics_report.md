# Experimental Statistics and Provenance Report

All reported statistics are descriptive summaries across independent deterministic pseudo-random generator seeds (`numpy.random.default_rng(seed)`) on the frozen four-module differential-drive simulator (`src/connectivity_retrieval_sim.py`, `src/los_scene_sim.py`, `src/mission_scene.py`). Sample standard deviations use Bessel's correction ($n-1$), and descriptive $95\%$ $t$-intervals quantify across-seed variability ($\bar x \pm t_{0.975,n-1} s/\sqrt{n}$) without claiming population-level inferential significance.

---

## 1. Open-Region Retrieval Benchmark ($n=20$ Seeds per Controller, $N_f=6$, $\Delta t=0.10\,\mathrm{s}$, $T=90\,\mathrm{s}$)
Source: `results/connectivity_open_20seeds.csv`, `results/connectivity_open_20seeds_summary.json`

| Metric | Proposed Complete ($n=20$) | Transport-Only ($n=20$) | Units / Notes |
|---|---|---|---|
| Full Discovery Episodes | $20/20$ ($100.0\%$) | $20/20$ ($100.0\%$) | All $6$ followers activated |
| Max Discovery Time | $42.03 \pm 0.48$ ($[41.40, 42.60]$) | $38.60 \pm 0.00$ ($[38.60, 38.60]$) | $\mathrm{s}$ |
| Return Physical LOS Connectivity | $100.0 \pm 0.0$ | $100.0 \pm 0.0$ | $\%$ of return frames |
| Return Smooth LGG Connectivity | $100.0 \pm 0.0$ | $100.0 \pm 0.0$ | $\%$ of return frames |
| Min Pairwise Robot Clearance $h_{\min}^{\mathrm{col}}$ | $0.1715 \pm 0.0053$ ($[0.1549, 0.1772]$) | $0.1185 \pm 0.0032$ ($[0.1120, 0.1225]$) | $\mathrm{m}$ above $2r_{\mathrm{body}}$ ($95\%$ $t$-CI $[0.1690, 0.1740]$ vs. $[0.1170, 0.1200]$) |
| Max Network Diameter | $4.173 \pm 0.139$ ($[4.042, 4.443]$) | $4.254 \pm 0.147$ ($[4.135, 4.596]$) | $\mathrm{m}$ ($95\%$ $t$-CI $[4.108, 4.238]$) |
| Final Recovery Max Distance | $3.819 \pm 0.137$ ($[3.616, 4.082]$) | $4.254 \pm 0.147$ ($[4.135, 4.596]$) | $\mathrm{m}$ ($95\%$ $t$-CI $[3.755, 3.883]$ vs. $[4.185, 4.323]$) |
| Zero-Slack 2-D QP Feasibility | $100.00 \pm 0.00$ | $100.00 \pm 0.00$ (unconstrained) | $\%$ of active follower steps |
| Mean URED Velocity RMSE | $0.0987 \pm 0.0019$ | $0.0986 \pm 0.0010$ | $\mathrm{m/s}$ (max position RMSE $0.0419 \pm 0.0033\,\mathrm{m}$) |

---

## 2. Sparse Nonconvex Obstacle Stress Benchmark ($n=20$ Seeds, $N_f=6$, $\Delta t=0.10\,\mathrm{s}$, $T=90\,\mathrm{s}$)
Source: `results/connectivity_obstacles_20seeds.csv`, `results/connectivity_obstacles_20seeds_summary.json`

- **Full Discovery**: $20/20$ seeds ($100.0\%$), max discovery time $42.72 \pm 0.62\,\mathrm{s}$.
- **Return Physical & Smooth LGG Connectivity**: $100.0\% \pm 0.0\%$ across all $20$ seeds; minimum physical LOS ray clearance $0.0801\,\mathrm{m} > c_{\min}=0.080\,\mathrm{m}$.
- **Center-to-Obstacle Distance**: $0.2031 \pm 0.0021\,\mathrm{m}$ (range $[0.2008, 0.2070]\,\mathrm{m}$).
- **Derived Wall Body-Clearance Margin ($d_{\mathrm{obs}} - 0.14\,\mathrm{m}$)**: $+0.0631 \pm 0.0021\,\mathrm{m}$ (range $[+0.0608, +0.0670]\,\mathrm{m}$, descriptive $95\%$ $t$-CI $[0.0622, 0.0641]\,\mathrm{m}$; **zero negative margins and zero obstacle collisions across 20/20 seeds**).
- **Pairwise Inter-Robot Margin ($d_{ij} - 0.20\,\mathrm{m}$)**: $+0.1401\,\mathrm{m}$ mean, minimum $+0.0781\,\mathrm{m}$ (**zero inter-robot collisions**).
- **Zero-Slack 2-D Offset-Point QP Feasibility**: $98.97\% \pm 0.35\%$ (range $[98.11\%, 99.56\%]$, descriptive $95\%$ $t$-CI $[98.80\%, 99.13\%]$); peak slack residual $0.0648 \pm 0.0205\,\mathrm{m/s}$ (worst seed $0.1152\,\mathrm{m/s}$).

---

## 3. Full-Scale Mapped Office Building Benchmark ($n=10$ Seeds per Controller, $30\,\mathrm{m}\times 22\,\mathrm{m}$, $N_f=7$, $\Delta t=0.12\,\mathrm{s}$, $T=400\,\mathrm{s}$)
Source: `results/connectivity_office_10seeds.csv`, `results/connectivity_office_10seeds_summary.json`

| Metric | Proposed Complete ($n=10$) | Transport-Only ($n=10$) | Descriptive $95\%$ $t$-CI (Complete) |
|---|---|---|---|
| Discovered Followers | $7.0 \pm 0.0$ ($10/10$ full) | $7.0 \pm 0.0$ ($10/10$ full) | Exact $7/7$ in every seed |
| Max Discovery Time ($\mathrm{s}$) | $247.04 \pm 3.25$ ($[242.16, 253.20]$) | $163.80 \pm 0.00$ | $[244.72, 249.37]\,\mathrm{s}$ |
| Patrol Physical LOS Connectivity ($\%$) | $100.00 \pm 0.00$ ($[100.0, 100.0]$) | $23.27 \pm 0.02$ ($[23.25, 23.29]$) | Exact $100.0\%$ |
| Return Physical LOS Connectivity ($\%$) | $100.00 \pm 0.00$ ($[100.0, 100.0]$) | $0.00 \pm 0.00$ ($[0.0, 0.0]$) | Exact $100.0\%$ |
| Return Smooth LGG Connectivity ($\%$) | $100.00 \pm 0.00$ ($[100.0, 100.0]$) | $0.00 \pm 0.00$ ($[0.0, 0.0]$) | Exact $100.0\%$ |
| Min Physical LOS Clearance ($\mathrm{m}$) | $0.08003 \pm 0.00003$ ($\ge 0.08001$) | $0.08102 \pm 0.00143$ | $[0.08002, 0.08005]\,\mathrm{m}$ |
| Min Wall Body Clearance $h_{\min}^{\mathrm{obs}}$ ($\mathrm{m}$) | $+0.0496 \pm 0.0195$ ($[+0.0084, +0.0605]$) | $-0.0842 \pm 0.0132$ ($[-0.1058, -0.0679]$) | $[+0.0356, +0.0635]\,\mathrm{m}$ ($0$ collisions) |
| Min Pairwise Robot Margin $h_{\min}^{\mathrm{col}}$ ($\mathrm{m}$) | $+0.0507 \pm 0.0179$ ($[+0.0264, +0.0854]$) | $-0.1981 \pm 0.0604$ ($[-0.2294, -0.0278]$) | $[+0.0379, +0.0635]\,\mathrm{m}$ ($0$ collisions) |
| Zero-Slack 2-D QP Feasibility ($\%$) | $86.04 \pm 1.63$ ($[82.18, 87.79]$) | N/A (unconstrained) | $[84.87, 87.20]\%$ |
| Max QP Slack Residual ($\mathrm{m/s}$) | $0.398 \pm 0.070$ ($[0.271, 0.485]$) | N/A | $[0.347, 0.448]\,\mathrm{m/s}$ |
| Final Recovery Max Distance ($\mathrm{m}$) | $4.767 \pm 0.828$ ($[3.708, 6.543]$) | $23.495 \pm 0.015$ ($[23.475, 23.521]$) | $[4.174, 5.359]\,\mathrm{m}$ |
| Leader Return Accuracy to Start ($\mathrm{m}$) | $0.0718 \pm 0.0042$ ($[0.0657, 0.0777]$) | $0.0709 \pm 0.0000$ | $[0.0688, 0.0747]\,\mathrm{m}$ |

---

## 4. Sensitivity Sweeps and Ablation Diagnostics
- **Sensor-Noise Sweep** (`results/connectivity_noise_sweep_summary.json`, $\kappa_\epsilon \in \{0.0, 1.0, 2.0, 3.0\}$, $n=5$ seeds per scale): $100.0\%$ return physical connectivity and $100.0\%$ zero-slack QP feasibility at every scale; mean URED velocity RMSE scales smoothly from $0.0985 \pm 0.0019\,\mathrm{m/s}$ ($\kappa_\epsilon=1$) to $0.1099 \pm 0.0014\,\mathrm{m/s}$ ($\kappa_\epsilon=2$) and $0.1250 \pm 0.0014\,\mathrm{m/s}$ ($\kappa_\epsilon=3$).
- **Team-Size Scalability Sweep** (`results/connectivity_team_size_sweep_summary.json`, $N_f \in \{2, 3, 4, 5, 6\}$, $n=5$ seeds per size): $100.0\%$ return physical connectivity across all team sizes; QP feasibility $99.98\% \pm 0.05\%$ at $N_f=2$ and $100.00\% \pm 0.00\%$ for $N_f \in \{3,4,5,6\}$; max network diameter grows monotonically from $1.761 \pm 0.007\,\mathrm{m}$ ($N_f=2$) to $4.133 \pm 0.047\,\mathrm{m}$ ($N_f=6$).
- **Topology-Switching Ablation** (`results/connectivity_topology_ablation_summary.json`, $n=5$ obstacle seeds each): With the noise-matched URED observer and witness hysteresis margin $\delta_s$, both Smooth LGG ($\tau_s>0$) and Margin-Gated Binary LGG ($\tau_s\to 0^+$) retain $100.0\%$ return connectivity and suppress chattering ($29.4 \pm 1.1$ support crossings at $\bar w>0.05$ and $31.6 \pm 1.1$ transitions for Smooth vs. $23.8 \pm 3.0$ crossings at $\bar w>0.5$ and $25.0 \pm 3.5$ transitions for Binary over $900$ steps), while Smooth LGG avoids instantaneous $\Delta\bar w\in\{0.5,1.0\}$ command jumps and tightens peak network diameter from $4.589 \pm 0.081\,\mathrm{m}$ (Binary) to $4.325 \pm 0.156\,\mathrm{m}$ (Smooth).
- **Exogenous Redundant-Edge Dropout** (`results/connectivity_edge_dropout_10seeds.csv`, $n=10$ seeds, $5\,\mathrm{s}$ forced dropout on $[50,55]\,\mathrm{s}$): $10/10$ runs applied dropout to an active redundant edge (`(1,4)`, `(0,3)`, or `(0,4)`) and retained $100.0\%$ return physical connectivity, $100.0\%$ Smooth LGG connectivity, and $100.0\%$ zero-slack QP feasibility.
- **High-Rate Discretization Verification** (`results/connectivity_open_3seeds_summary.json`, $n=3$ seeds, $\Delta t=0.04\,\mathrm{s}$): $3/3$ discovered, $100.0\%$ physical and Smooth LGG connectivity, minimum robot clearance $0.1760\,\mathrm{m}$, and $100.0\%$ zero-slack QP feasibility.
