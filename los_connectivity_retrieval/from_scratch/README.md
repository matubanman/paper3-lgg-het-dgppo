# Witness-Relaxed Diffeomorphic LOS Connectivity Control for Communication-Free Opportunistic Multi-Robot Retrieval

This workspace (`from_scratch/`) contains the complete, self-contained simulation engine, multi-seed benchmark suite, publication-grade IEEE Transactions vector figures, evidence/consistency registries, and compiled English & Chinese manuscripts.

## 1. Information Boundary and Four-Module Traditional Control Architecture

- **Leader ($i=0$)**: May access a static occupancy grid offline (`Config.leader_has_global_map = True`) via `leader_global_plan` (`src/mission_scene.py`) to compute clearance-monotone bottleneck-first patrol and return polylines $(\Gamma_c,\Gamma_r)$, while online tracking $(\Gamma_c,\Gamma_r)$ with path-locked steering and 1-D tangential witness-relaxed CBF speed pacing.
- **Followers ($i=1,\dots,N_f$)**: Strictly **map-free, wireless-communication-free, formation-free, and parent-tree-free**, operating exclusively from onboard odometry, local obstacle range scans ($\le R_s + r_{\mathrm{probe}}$), and noisy relative LOS measurements:
  1. **Module 1 (Noise-Matched Semi-Implicit Edge-Local URED Observer)**: Estimates neighbor relative velocities without packet exchange (`update_relative_observer`, $\epsilon_{\mathrm{reg}}=0.022\,\mathrm{m}$).
  2. **Module 2 (Scale-Invariant Stateless Smooth LoS-Gabriel Reconstruction)**: Evaluates dimensionless distance-occlusion stress over a $C^\infty$ log-sum-exp segment-clearance field (`smooth_segment_geometry`) and retains minimum-stress active edges continuously while relaxing redundant corner chords (`compute_lgg_weights`).
  3. **Module 3 (Protrusion-Gated Visibility-Pivot Transport & Witness-Relaxed CBFs)**: Bends nominal attraction around intervening $90^\circ$ doorway corners ($\Delta c_{ij}^{\mathrm{ncvx}} > 0.06\,\mathrm{m}$) and couples Smooth LGG weights into $\dot h_{ij}^a + \gamma_a h_{ij}^a \ge -M_a(1-w_{ij})$.
  4. **Module 4 (Near-Identity Diffeomorphic Look-Ahead Offset-Point 2-D CBF-QP)**: Maps $(v_i,\omega_i)$ onto $q_i = p_i + \ell t_i$ ($\ell=0.07\,\mathrm{m}$, $\det M(\theta_i)=\ell>0$) inside `solve_offset_unicycle_cbf_qp`, eliminating the 1-D axle-center heading singularity.

## 2. Primary Manuscript, Figure, and Registry Artifacts

- **English IEEE Transactions Master**: `manuscript_en_draft.md` $\to$ `manuscript_en_ieee.tex` $\to$ `manuscript_en_ieee_current.pdf` (and `manuscript_en_ieee.pdf` when unlocked), plus single-column `manuscript_en_draft_current.pdf`.
- **Synchronized Chinese Translation**: `manuscript_zh_draft.md` $\to$ `manuscript_zh_draft.tex` $\to$ `manuscript_zh_draft_current.pdf` (and `manuscript_zh_draft.pdf` when unlocked).
- **Complete Mathematical Proofs**: `formal_connectivity_theory.md`, `theorem_proofs_full_draft.md`, `theorem_proofs_full_draft_zh.md`.
- **IEEE Vector Figures (`results/*.pdf` & `.png`)**:
  - `connectivity_architecture.pdf` (Fig. 1, double-column TikZ vector architecture)
  - `connectivity_topology_snapshots.pdf` (Fig. 2, double-column $1\times 4$ nonconvex corner relay evolution)
  - `connectivity_open_20seeds_summary.pdf` (Fig. 3, single-column 20-seed open spread & recovery)
  - `connectivity_convergence_diagnostic.pdf` (Fig. 4, single-column transport/recovery contraction & URED RMSE)
  - `connectivity_obstacles_20seeds_summary.pdf` (Fig. 5, single-column $2\times 2$ 20-seed nonconvex obstacle stress)
  - `connectivity_office_retrieval_figure.pdf` (Fig. 6, double-column $30\,\mathrm{m}\times 22\,\mathrm{m}$ 10-seed mapped office flagship figure)
  - `connectivity_sweeps_combined.pdf` (Fig. 7, single-column $2\times 2$ noise & team-size sensitivity sweeps)
  - Animated previews: `connectivity_retrieval_open.gif`, `connectivity_retrieval_office.gif`.
- **Evidence & Consistency Registries (`scientific-writing` v2.3)**:
  - `references_verified.bib`, `source_manifest.json`, `consistency_manifest.json`, `manuscript_manifest.json`, `claims.csv`, `manuscript_en_claims_tagged.md`, `authorship.json`, `reporting_coverage.json`, `source_hash_manifest.json`.

## 3. Reproducing Benchmarks, Figures, Audits, and PDFs

Run from the workspace root (`c:\Users\86132\Desktop\paper2\paper3`):

```powershell
# 1. Run deterministic benchmark & ablation suite
python from_scratch/src/validate_lgg_component_equivalence.py
python from_scratch/src/run_connectivity_open_20seeds.py
python from_scratch/src/run_obstacle_20seeds.py
python from_scratch/src/run_office_experiment.py
python from_scratch/src/run_connectivity_noise_sweep.py
python from_scratch/src/run_connectivity_team_size_sweep.py
python from_scratch/src/run_topology_switch_counts.py
python from_scratch/src/run_connectivity_edge_dropout.py

# 2. Regenerate all IEEE vector figures and GIFs
python from_scratch/src/make_ieee_publication_figures.py
python from_scratch/src/render_connectivity_gif.py
python from_scratch/src/render_office_gif.py

# 3. Run deterministic numeric & scientific-writing audits
python from_scratch/src/check_manuscript_results.py
python from_scratch/skills/scientific-writing/scripts/validate_manifest.py from_scratch/manuscript_manifest.json --kind manuscript
python from_scratch/skills/scientific-writing/scripts/validate_manifest.py from_scratch/source_manifest.json --kind source
python from_scratch/skills/scientific-writing/scripts/check_references.py from_scratch/source_manifest.json
python from_scratch/skills/scientific-writing/scripts/check_consistency.py from_scratch/consistency_manifest.json
python from_scratch/skills/scientific-writing/scripts/lint_manuscript.py from_scratch/manuscript_en_draft.md
```
