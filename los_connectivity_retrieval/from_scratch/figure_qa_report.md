# Figure QA and Provenance Report

## Scientific Question

Do stateless scale-invariant Smooth LoS-Gabriel chord relaxation, protrusion-gated visibility-pivot transport, and full-rank 2-D diffeomorphic offset-point CBF-QP realization preserve global leader-rooted LOS connectivity and collision-free physical margins across open, nonconvex obstacle, and full-scale $30\,\mathrm{m}\times 22\,\mathrm{m}$ mapped office retrieval missions?

## Figure Inventory and IEEE PDF Express Audit

Every vector PDF master was verified programmatically with `academic-figures_inspector:inspect_pdf_figure` and visually inspected at 300 DPI via PNG rendering:

| Fig. | File Stem | IEEE Width | Fonts / Type-3 Check | Source Code & Data | QA Status |
|---|---|---|---|---|---|
| Fig. 1 | `results/connectivity_architecture.pdf` | Double-col (`7.04 in`, `507.0 pt`) | Vector Type 1 (`type3: []`, `ieee_ok: true`) | TikZ via `compile_tikz_figure`, 4-module spec | Passed visual & font audit |
| Fig. 2 | `results/connectivity_topology_snapshots.pdf` | Double-col (`7.16 in`, `515.5 pt`) | Embedded STIX Type 42 (`type3: []`, `ieee_ok: true`) | `src/make_ieee_publication_figures.py`, obstacle Seed 0 | Passed visual & font audit |
| Fig. 3 | `results/connectivity_open_20seeds_summary.pdf` | Single-col (`3.50 in`, `252.0 pt`) | Embedded STIX Type 42 (`type3: []`, `ieee_ok: true`) | `results/connectivity_open_20seeds.csv` ($n=20\times 2$) | Passed visual & font audit |
| Fig. 4 | `results/connectivity_convergence_diagnostic.pdf` | Single-col (`3.50 in`, `252.0 pt`) | Embedded STIX Type 42 (`type3: []`, `ieee_ok: true`) | Open Seed 0 transport/recovery + URED RMSE | Passed visual & font audit |
| Fig. 5 | `results/connectivity_obstacles_20seeds_summary.pdf` | Single-col (`3.50 in`, `252.0 pt`) | Embedded STIX Type 42 (`type3: []`, `ieee_ok: true`) | `results/connectivity_obstacles_20seeds.csv` ($n=20$) | Passed visual & font audit |
| Fig. 6 | `results/connectivity_office_retrieval_figure.pdf` | Double-col (`7.16 in`, `515.5 pt`) | Embedded STIX Type 42 + 300 DPI map (`type3: []`, `ieee_ok: true`) | `results/connectivity_office_10seeds.csv` ($n=10\times 2$), Seed 0 | Passed visual & font audit |
| Fig. 7 | `results/connectivity_sweeps_combined.pdf` | Single-col (`3.50 in`, `252.0 pt`) | Embedded STIX Type 42 (`type3: []`, `ieee_ok: true`) | `connectivity_noise_sweep.csv`, `connectivity_team_size_sweep.csv` | Passed visual & font audit |

Companion animated qualitative visualizations:
- `results/connectivity_retrieval_open.gif` (`src/render_connectivity_gif.py`, Seed 0 open retrieval)
- `results/connectivity_retrieval_office.gif` (`src/render_office_gif.py`, Seed 0 full-scale $30\,\mathrm{m}\times 22\,\mathrm{m}$ office retrieval, $T=400\,\mathrm{s}$)

## Accessibility and Honesty Checks

- Colorblind-safe high-contrast academic palette (`#0B4F8A` navy, `#C84B4B` crimson, `#1E7B4F` emerald, `#D97706` amber, `#6A4C93` violet) paired with distinct marker shapes (`o`, `^`, `s`, `D`), line styles (`-`, `--`, `-.`, `:`), and bar hatching (`//`).
- Zero deceptive dual y-axes: Fig. 7 uses four dedicated aligned panels with explicit physical units.
- Explicit sample sizes ($n=20$, $n=10$, $n=5$), raw seed distributions, and sample Mean $\pm$ SD error bars.
- Conditional zero-slack QP feasibility ($100.00\%$ open, $98.97\%$ nonconvex obstacles, $86.04\%$ mapped office) and peak slack residuals are plotted alongside physical safety margins.
